//! The seam between the driver's mode logic and how frames reach it: a [`MediaTransport`] opens
//! the depth and colour streams and yields whole [`DecodedFrame`]s. The Wi-Fi transport (HTTP
//! `zx_media.cgi` + packet framing) lives here; a USB transport will deliver already-unframed UVC
//! buffers decoded with [`crate::usb::depth_frame_from_uvc`] (phase 3, on Windows).

use crate::media::{peek_header, wire_record, DecodedFrame, FrameDecoder, FrameHeader, PacketParser};
use crate::quicklz::QuickLzDecompressor;
use crate::streams::StreamSpec;
use futures::StreamExt;
use scancraft_core::ColorCamera;
use scancraft_driver::RawRecorder;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, Instant};
use tokio::sync::Notify;
use tokio::task::JoinHandle;

/// Opens the depth and colour streams of a link and yields whole frames. Implementations run
/// their own read (and, where needed, decode) work off the async runtime and return a task handle
/// that the device aborts to end the stream.
pub(crate) trait MediaTransport: Send + Sync {
    /// Whether this link can stream `spec`; checked before the device is set up, so a mode the
    /// link cannot carry fails at once instead of after the 20 s first-frame wait.
    fn supports(&self, _spec: &StreamSpec) -> Result<(), String> {
        Ok(())
    }

    /// Why no frame came, when the link knows (a USB camera that could not be opened); `None`
    /// keeps the device's generic message.
    fn no_frame_hint(&self) -> Option<String> {
        None
    }

    /// Blocks until every stream reader this link started has ended, at most `limit`; `false` if
    /// one is still running. A stop calls it after aborting the stream task and before it lets
    /// go of the scanner lock: a link whose reader outlives its task (USB: a synchronous read on
    /// its own thread) must not be opened again while that read still holds the camera.
    fn wait_idle(&self, _limit: std::time::Duration) -> bool {
        true
    }

    /// Where the next streams report a reopen of a silent stream
    /// ([`scancraft_driver::StartStage::ReopeningStream`]).
    fn set_progress(&self, _progress: scancraft_driver::Progress) {}

    /// Opens the depth stream for `spec` and delivers each decoded frame to `sink` until the
    /// returned task is aborted, also when nobody takes the frames any more: it then discards them
    /// and calls [`FrameSender::abandoned`]. The task must signal `first_packet` when the first frame arrives,
    /// skip frames while `paused` is set, and push every received packet (in wire framing) to
    /// `recorder` when one is given. It reads the button field of every frame as it arrives
    /// ([`FrameSender::observe_key`], paused or not), before any newest-frame hand-off.
    fn open_depth(
        &self,
        spec: StreamSpec,
        paused: Arc<AtomicBool>,
        first_packet: Arc<Notify>,
        recorder: Option<RawRecorder>,
        sink: FrameSender,
    ) -> JoinHandle<()>;

    /// Opens the RGB stream next to the depth stream, pushing colour frames to `sync`.
    fn open_color(
        &self,
        camera: Option<Arc<ColorCamera>>,
        sync: Arc<crate::color_stream::ColorSync>,
        paused: Arc<AtomicBool>,
        recorder: Option<RawRecorder>,
    ) -> JoinHandle<()>;
}

/// How long a Wi-Fi depth stream may deliver no packet before it is given up, as the USB reader
/// does (`usb::windows`, `GIVE_UP`): longer than the 20 s first-frame wait, so the reconnects the
/// first stream after a boot needs still happen inside it.
const HTTP_GIVE_UP: Duration = Duration::from_secs(30);

/// The HTTP (Wi-Fi) media transport: `zx_media.cgi` streams over reqwest, decoded by
/// [`FrameDecoder`], with the reconnect loop and latest-frame hand-off the driver always used.
pub(crate) struct HttpMedia {
    ip: String,
    progress: Mutex<scancraft_driver::Progress>,
    /// The last connect / HTTP / stall error of the current depth stream ([`MediaTransport::no_frame_hint`]).
    hint: Arc<Mutex<Option<String>>>,
    /// [`HTTP_GIVE_UP`]; shorter in tests.
    give_up: Duration,
}

impl HttpMedia {
    pub fn new(ip: &str) -> Self {
        Self::with_give_up(ip, HTTP_GIVE_UP)
    }

    fn with_give_up(ip: &str, give_up: Duration) -> Self {
        Self { ip: ip.to_string(), progress: Mutex::default(), hint: Arc::default(), give_up }
    }
}

/// Stores `why` as the stream's hint.
fn set_hint(hint: &Mutex<Option<String>>, why: String) {
    if let Ok(mut h) = hint.lock() {
        *h = Some(why);
    }
}

impl MediaTransport for HttpMedia {
    fn no_frame_hint(&self) -> Option<String> {
        self.hint.lock().ok().and_then(|h| h.clone())
    }

    fn open_depth(
        &self,
        spec: StreamSpec,
        paused: Arc<AtomicBool>,
        first_packet: Arc<Notify>,
        mut recorder: Option<RawRecorder>,
        sink: FrameSender,
    ) -> JoinHandle<()> {
        let url = format!("http://{}/cgi-bin/zx_media.cgi?{}", self.ip, spec.media_query);
        let (layout, width, height) = (spec.layout, spec.width, spec.height);
        let progress = self.progress.lock().map(|p| p.clone()).unwrap_or_default();

        // Packet hand-off keeps one packet and a newer one replaces it, so a slow consumer always
        // gets the latest frame (an older one would also have lost its colour partner by then).
        // A replaced packet is counted like a replaced decoded frame.
        let (packet_tx, packet_rx) = latest_packet_slot::<Vec<u8>>(sink.drops());
        let sink = Arc::new(sink);
        let key_sink = Arc::clone(&sink);
        // Decoding runs on its own thread, off the runtime (JPEG-heavy modes block it otherwise).
        std::thread::spawn(move || {
            let mut decoder = FrameDecoder::new(layout, width, height);
            while let Some(packet) = packet_rx.take() {
                match decoder.decode(&packet) {
                    Ok(decoded) => {
                        if !sink.put(decoded) {
                            break;
                        }
                    }
                    Err(e) => log::warn!("POP 4 frame decode: {e}"),
                }
            }
        });

        let hint = Arc::clone(&self.hint);
        if let Ok(mut h) = hint.lock() {
            *h = None;
        }
        let give_up = self.give_up;
        tokio::spawn(async move {
            let client = reqwest::Client::builder().connect_timeout(Duration::from_secs(4)).tcp_nodelay(true).build().unwrap_or_default();
            // A reconnect is reported to the user only while the start still waits for its first frame.
            let mut got_packet = false;
            // The button field is read from every packet before it waits for the decode thread.
            let mut header_qlz = QuickLzDecompressor::new();
            // The stream is given up after `give_up` without a packet: dropping the packet slot
            // ends the decode thread, which closes the frame channel, and the app ends the capture
            // ("the scanner stopped sending frames") instead of waiting forever.
            let mut last_packet = Instant::now();
            let silent_too_long = |last_packet: Instant, hint: &Mutex<Option<String>>| {
                if last_packet.elapsed() < give_up {
                    return false;
                }
                let why = hint.lock().ok().and_then(|h| h.clone()).unwrap_or_else(|| "no packet".into());
                log::warn!("media stream: no frame for {} s, giving up ({why})", give_up.as_secs());
                true
            };
            loop {
                if silent_too_long(last_packet, &hint) {
                    return;
                }
                // Only the give-up deadline limits the wait for the answer (the scanner may hold
                // the headers back until its first frame).
                let left = give_up.saturating_sub(last_packet.elapsed());
                let resp = match tokio::time::timeout(left, client.get(&url).send()).await {
                    Err(_) => {
                        // The give-up deadline cut the wait short: an earlier error is the better hint.
                        if let Ok(mut h) = hint.lock() {
                            h.get_or_insert_with(|| "no answer to the media request (is the scanner still on the network?)".into());
                        }
                        continue;
                    }
                    Ok(sent) => match sent.and_then(|r| r.error_for_status()) {
                        Ok(r) => r,
                        Err(e) => {
                            log::warn!("media stream connect: {e}");
                            set_hint(&hint, http_error_hint(&e));
                            tokio::time::sleep(Duration::from_millis(500)).await;
                            continue;
                        }
                    },
                };
                log::info!("media stream {url}: HTTP {}", resp.status());
                let mut body = resp.bytes_stream();
                let mut parser = PacketParser::default();
                let mut first_logged = false;
                let mut last_touch = Instant::now();
                while let Ok(Some(Ok(chunk))) = tokio::time::timeout(Duration::from_secs(4), body.next()).await {
                    if last_touch.elapsed() > Duration::from_secs(60) {
                        crate::scanner_lock::touch();
                        last_touch = Instant::now();
                    }
                    if !first_logged {
                        first_logged = true;
                        let head: String = chunk.iter().take(32).map(|b| format!("{b:02x}")).collect();
                        log::info!("media stream first chunk: {} bytes, starts {head}", chunk.len());
                    }
                    parser.push(&chunk);
                    while let Some(packet) = parser.next_packet() {
                        got_packet = true;
                        last_packet = Instant::now();
                        first_packet.notify_one();
                        key_sink.observe_key(peek_header(&packet, &mut header_qlz).as_ref());
                        if paused.load(Ordering::Relaxed) {
                            continue;
                        }
                        // Through the writer thread: a slow disk drops records, never the stream.
                        if let Some(rec) = recorder.as_ref() {
                            rec.push(wire_record(&packet));
                        }
                        if !packet_tx.put(packet) {
                            // Nobody takes the frames any more, but the stream may not be cut:
                            // it is read on until its stop.
                            recorder = None;
                            paused.store(true, Ordering::SeqCst);
                            key_sink.abandoned();
                        }
                    }
                }
                log::warn!("media stream stalled, reconnecting");
                set_hint(&hint, "the media stream opened but stopped sending (no data for 4 s)".into());
                if !got_packet {
                    progress.report(scancraft_driver::StartStage::ReopeningStream);
                }
            }
        })
    }

    fn set_progress(&self, progress: scancraft_driver::Progress) {
        if let Ok(mut p) = self.progress.lock() {
            *p = progress;
        }
    }

    fn open_color(
        &self,
        camera: Option<Arc<ColorCamera>>,
        sync: Arc<crate::color_stream::ColorSync>,
        paused: Arc<AtomicBool>,
        recorder: Option<RawRecorder>,
    ) -> JoinHandle<()> {
        crate::color_stream::spawn(self.ip.clone(), camera, sync, paused, recorder)
    }
}

/// What a failed media request says to the user ([`MediaTransport::no_frame_hint`]).
fn http_error_hint(e: &reqwest::Error) -> String {
    if let Some(status) = e.status() {
        format!("the scanner answered the media request with HTTP {status}")
    } else if e.is_timeout() {
        "the scanner did not answer the media request in time (is it still on the network?)".into()
    } else if e.is_connect() {
        "the media connection to the scanner failed (is it still on the network?)".into()
    } else {
        format!("the media request failed: {e}")
    }
}

/// Where a transport delivers whole decoded frames: a newest-frame slot (see [`latest_slot_counted`]),
/// the stream's button watch and the drop counters the transport's own hand-offs report to.
pub(crate) struct FrameSender {
    slot: SlotSender<DecodedFrame>,
    keys: Option<Arc<crate::keys::KeyTap>>,
    drops: Option<Arc<scancraft_driver::FrameDropCounters>>,
    /// Told when nobody takes the frames any more.
    abandoned: Option<Arc<Notify>>,
}

impl FrameSender {
    pub(crate) fn new(slot: SlotSender<DecodedFrame>, keys: Option<Arc<crate::keys::KeyTap>>, drops: Option<Arc<scancraft_driver::FrameDropCounters>>) -> Self {
        Self { slot, keys, drops, abandoned: None }
    }

    pub(crate) fn with_abandoned(mut self, told: Arc<Notify>) -> Self {
        self.abandoned = Some(told);
        self
    }

    /// The transport found that nobody takes the frames any more ([`Self::put`] said `false`). It
    /// keeps reading and discards: cutting the stream can hang the scanner. The device ends it.
    pub(crate) fn abandoned(&self) {
        if let Some(told) = &self.abandoned {
            told.notify_one();
        }
    }

    /// Stores a decoded frame, dropping an unread older one. `false` once the receiver is gone.
    pub(crate) fn put(&self, frame: DecodedFrame) -> bool {
        self.slot.put(frame)
    }

    /// The button field of a frame that just arrived (`None`: no header). Called by the transport
    /// for every frame, paused or not, before any hand-off can replace it.
    pub(crate) fn observe_key(&self, header: Option<&FrameHeader>) {
        if let Some(keys) = &self.keys {
            keys.observe(header.map(|h| h.key), header.map_or(0, |h| h.counter));
        }
    }

    /// The counters a transport's own hand-offs count their replaced items into.
    pub(crate) fn drops(&self) -> Option<Arc<scancraft_driver::FrameDropCounters>> {
        self.drops.clone()
    }
}

/// A one-item hand-off between threads where a newer item replaces an unread older one.
struct SlotState<T> {
    item: Option<T>,
    /// Sender or receiver is gone.
    closed: bool,
}

type Slot<T> = Arc<(Mutex<SlotState<T>>, Condvar)>;

pub(crate) struct SlotSender<T> {
    slot: Slot<T>,
    /// Counts items replaced before the receiver took them (for the capture record), with the
    /// counter they go to.
    replaced: Option<(Arc<scancraft_driver::FrameDropCounters>, fn(&scancraft_driver::FrameDropCounters))>,
}
pub(crate) struct SlotReceiver<T>(Slot<T>);

/// A newest-item slot with a counter for items a newer one replaced before they were taken.
pub(crate) fn latest_slot_counted<T>(replaced: Option<Arc<scancraft_driver::FrameDropCounters>>) -> (SlotSender<T>, SlotReceiver<T>) {
    slot_counting(replaced.map(|c| (c, scancraft_driver::FrameDropCounters::count_latest_replaced as fn(&_))))
}

/// [`latest_slot_counted`] for received packets that wait for a decode thread; a replaced packet counts
/// as [`scancraft_driver::FrameDrops::packet_replaced`].
pub(crate) fn latest_packet_slot<T>(replaced: Option<Arc<scancraft_driver::FrameDropCounters>>) -> (SlotSender<T>, SlotReceiver<T>) {
    slot_counting(replaced.map(|c| (c, scancraft_driver::FrameDropCounters::count_packet_replaced as fn(&_))))
}

fn slot_counting<T>(replaced: Option<(Arc<scancraft_driver::FrameDropCounters>, fn(&scancraft_driver::FrameDropCounters))>) -> (SlotSender<T>, SlotReceiver<T>) {
    let slot: Slot<T> = Arc::new((Mutex::new(SlotState { item: None, closed: false }), Condvar::new()));
    (SlotSender { slot: slot.clone(), replaced }, SlotReceiver(slot))
}

impl<T> SlotSender<T> {
    /// Stores `item`, dropping an unread older one. `false` once the receiver is gone.
    pub(crate) fn put(&self, item: T) -> bool {
        let mut s = self.slot.0.lock().unwrap();
        if s.closed {
            return false;
        }
        if s.item.is_some() {
            if let Some((c, count)) = &self.replaced {
                count(c);
            }
        }
        s.item = Some(item);
        self.slot.1.notify_one();
        true
    }
}

impl<T> SlotReceiver<T> {
    /// Waits for the next item; `None` once the sender is gone.
    pub(crate) fn take(&self) -> Option<T> {
        let mut s = self.0 .0.lock().unwrap();
        loop {
            if let Some(item) = s.item.take() {
                return Some(item);
            }
            if s.closed {
                return None;
            }
            s = self.0 .1.wait(s).unwrap();
        }
    }
}

impl<T> Drop for SlotSender<T> {
    fn drop(&mut self) {
        self.slot.0.lock().unwrap().closed = true;
        self.slot.1.notify_all();
    }
}

impl<T> Drop for SlotReceiver<T> {
    fn drop(&mut self) {
        self.0 .0.lock().unwrap().closed = true;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A decoded frame replaced in the newest-frame slot is counted, not silently lost: the
    /// capture record reports it (`Frames.latest_replaced`).
    #[test]
    fn the_newest_frame_slot_counts_the_frames_it_replaces() {
        let counters = Arc::new(scancraft_driver::FrameDropCounters::default());
        let (tx, rx) = latest_slot_counted::<u32>(Some(Arc::clone(&counters)));
        assert!(tx.put(1));
        assert_eq!(counters.snapshot().latest_replaced, 0, "nothing replaced yet");
        assert!(tx.put(2), "the older frame is dropped, the newer one kept");
        assert_eq!(counters.snapshot().latest_replaced, 1);
        assert_eq!(rx.take(), Some(2), "the newest frame is the one delivered");
        assert!(tx.put(3));
        assert_eq!(counters.snapshot().latest_replaced, 1, "an empty slot replaces nothing");
        drop(rx);
        assert!(!tx.put(4), "the receiver is gone");
        counters.reset();
        assert_eq!(counters.snapshot(), scancraft_driver::FrameDrops::default());
    }

    /// A packet replaced in the Wi-Fi packet slot before decoding counts as `packet_replaced`
    /// (it was lost silently before), not as a replaced decoded frame.
    #[test]
    fn the_packet_slot_counts_the_packets_it_replaces() {
        let counters = Arc::new(scancraft_driver::FrameDropCounters::default());
        let (tx, rx) = latest_packet_slot::<u32>(Some(Arc::clone(&counters)));
        assert!(tx.put(1) && tx.put(2) && tx.put(3));
        assert_eq!(rx.take(), Some(3));
        let s = counters.snapshot();
        assert_eq!((s.packet_replaced, s.latest_replaced), (2, 0));
        counters.reset();
        assert_eq!(counters.snapshot().packet_replaced, 0);
    }

    mod http {
        use super::super::*;
        use crate::media::FrameLayout;
        use scancraft_driver::ScannerKey;
        use tokio::io::{AsyncReadExt, AsyncWriteExt};
        use tokio::net::TcpListener;

        fn spec() -> StreamSpec {
            StreamSpec { output_fmt: 1, display_type: 2, width: 64, height: 16, media_query: "camera_id=21".into(), layout: FrameLayout::IrPair }
        }

        /// A QuickLZ-coded 64x16 IR-pair frame whose header carries `key` and device time `ms`.
        fn frame_packet(key: [u8; 8], ms: u32) -> Vec<u8> {
            let mut raw = vec![30u8; 64 * 16 * 2];
            raw[..4].copy_from_slice(b"abcd");
            raw[8..16].copy_from_slice(&key);
            raw[20..24].copy_from_slice(&ms.to_le_bytes());
            crate::media::wire_record(&::quicklz::compress(&raw, ::quicklz::CompressionLevel::Lvl1))
        }

        /// Serves every connection with `answer(index_of_connection)`: the raw bytes to send
        /// before going silent (the connection stays open).
        async fn server(answer: fn(usize) -> Vec<u8>) -> String {
            let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
            let addr = listener.local_addr().unwrap().to_string();
            tokio::spawn(async move {
                let mut n = 0;
                while let Ok((mut sock, _)) = listener.accept().await {
                    let bytes = answer(n);
                    n += 1;
                    tokio::spawn(async move {
                        let mut head = Vec::new();
                        let mut buf = [0u8; 4096];
                        while !head.windows(4).any(|w| w == b"\r\n\r\n") {
                            match sock.read(&mut buf).await {
                                Ok(0) | Err(_) => return,
                                Ok(k) => head.extend_from_slice(&buf[..k]),
                            }
                        }
                        let _ = sock.write_all(&bytes).await;
                        let _ = sock.flush().await;
                        tokio::time::sleep(Duration::from_secs(120)).await;
                    });
                }
            });
            addr
        }

        const OK: &[u8] = b"HTTP/1.1 200 OK\r\nContent-Type: application/octet-stream\r\nConnection: close\r\n\r\n";

        struct Opened {
            task: JoinHandle<()>,
            frames: SlotReceiver<DecodedFrame>,
            keys: tokio::sync::broadcast::Receiver<ScannerKey>,
            drops: Arc<scancraft_driver::FrameDropCounters>,
            paused: Arc<AtomicBool>,
        }

        fn open(media: &HttpMedia, paused: bool) -> Opened {
            let drops = Arc::new(scancraft_driver::FrameDropCounters::default());
            let (key_tx, keys) = tokio::sync::broadcast::channel(16);
            let tap = Arc::new(crate::keys::KeyTap::new("test".into(), key_tx));
            let (slot, frames) = latest_slot_counted::<DecodedFrame>(Some(Arc::clone(&drops)));
            let sink = FrameSender::new(slot, Some(tap), Some(Arc::clone(&drops)));
            let paused = Arc::new(AtomicBool::new(paused));
            let task = media.open_depth(spec(), Arc::clone(&paused), Arc::new(Notify::new()), None, sink);
            Opened { task, frames, keys, drops, paused }
        }

        /// The button field is read from every packet as it arrives: a press whose down state is
        /// in a single frame reaches the key channel although nobody takes the decoded frames
        /// (every packet but the newest is replaced) and while the stream is paused. The replaced
        /// packets are counted.
        #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
        async fn a_one_frame_press_is_seen_although_its_frame_is_replaced() {
            let addr = server(|_| {
                let mut body = OK.to_vec();
                let up_before = [0x72, 0, 0, 0, 1, 0, 0, 0];
                let down = [0x9e, 1, 0, 0, 2, 0, 0, 0];
                let up = [0x9e, 0, 0, 0, 3, 0, 0, 0];
                for (i, key) in [up_before, up_before, up_before, down, up, up, up].into_iter().enumerate() {
                    body.extend(frame_packet(key, 1000 + 33 * i as u32));
                }
                body
            })
            .await;
            let media = HttpMedia::new(&addr);
            let mut o = open(&media, false);
            let first = tokio::time::timeout(Duration::from_secs(10), o.keys.recv()).await.expect("a key within 10 s").unwrap();
            assert!(first.is_down() && first.code == 0x9e, "{first:?}");
            let second = tokio::time::timeout(Duration::from_secs(10), o.keys.recv()).await.expect("the release").unwrap();
            assert!(!second.is_down() && second.code == 0x9e, "{second:?}");
            // Nobody took a frame: every packet but the newest was replaced, in the packet slot
            // (before decoding) or in the frame slot, and each one is counted.
            let total = |d: scancraft_driver::FrameDrops| d.packet_replaced + d.latest_replaced;
            let deadline = Instant::now() + Duration::from_secs(5);
            while total(o.drops.snapshot()) < 6 && Instant::now() < deadline {
                tokio::time::sleep(Duration::from_millis(20)).await;
            }
            let d = o.drops.snapshot();
            assert_eq!(total(d), 6, "7 packets, the newest frame kept: {d:?}");
            assert!(o.frames.take().is_some());
            o.task.abort();

            // Paused: no frame goes on, the button field is still read.
            let addr = server(|_| {
                let mut body = OK.to_vec();
                for (i, key) in [[0u8; 8], [0; 8], [0x72, 1, 0, 0, 9, 0, 0, 0]].into_iter().enumerate() {
                    body.extend(frame_packet(key, 2000 + 33 * i as u32));
                }
                body
            })
            .await;
            let media = HttpMedia::new(&addr);
            let mut o = open(&media, true);
            let k = tokio::time::timeout(Duration::from_secs(10), o.keys.recv()).await.expect("a key while paused").unwrap();
            assert_eq!((k.code, k.is_down(), k.device_ms), (0x72, true, 2066));
            assert!(o.paused.load(Ordering::Relaxed));
            o.task.abort();
        }

        /// Waits for the stream task to end by itself; the frame slot's sender is dropped then
        /// (`take` returns `None`), which closes the app's frame channel.
        async fn ends_by_itself(o: Opened, within: Duration) {
            tokio::time::timeout(within, o.task).await.expect("the stream task gave up").unwrap();
            let frames = o.frames;
            // A frame decoded before the silence may still wait in the slot; then it closes.
            let closed = tokio::task::spawn_blocking(move || (0..3).any(|_| frames.take().is_none())).await.unwrap();
            assert!(closed, "the frame channel is closed");
        }

        /// A scanner that answers the media request with an HTTP error: the hint names it, and
        /// the stream is given up after the silence limit instead of reconnecting forever.
        #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
        async fn an_http_error_gives_a_hint_and_the_stream_is_given_up() {
            let addr = server(|_| b"HTTP/1.1 503 Service Unavailable\r\nContent-Length: 0\r\n\r\n".to_vec()).await;
            let media = HttpMedia::with_give_up(&addr, Duration::from_millis(1500));
            let o = open(&media, false);
            ends_by_itself(o, Duration::from_secs(10)).await;
            let hint = media.no_frame_hint().expect("a hint");
            assert!(hint.contains("HTTP 503"), "{hint}");
        }

        /// Nothing listens (scanner off or gone): a connection hint, then the stream ends.
        #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
        async fn a_refused_connection_gives_a_hint_and_the_stream_is_given_up() {
            let addr = {
                let l = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
                l.local_addr().unwrap().to_string()
            };
            // A refused connect to a local port takes about 2 s on Windows.
            let media = HttpMedia::with_give_up(&addr, Duration::from_secs(6));
            let o = open(&media, false);
            ends_by_itself(o, Duration::from_secs(20)).await;
            let hint = media.no_frame_hint().expect("a hint");
            assert!(hint.contains("connection to the scanner failed"), "{hint}");
        }

        /// Frames, then silence (scanner switched off mid-capture): the stall reconnects as
        /// before, and once no packet came for the limit the stream ends.
        #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
        async fn a_stream_that_falls_silent_is_given_up() {
            let addr = server(|n| {
                let mut body = OK.to_vec();
                if n == 0 {
                    body.extend(frame_packet([0; 8], 1000));
                }
                body
            })
            .await;
            let media = HttpMedia::with_give_up(&addr, Duration::from_secs(2));
            let o = open(&media, false);
            ends_by_itself(o, Duration::from_secs(20)).await;
            let hint = media.no_frame_hint().expect("a hint");
            assert!(hint.contains("stopped sending"), "{hint}");
        }

        /// The limit is the USB reader's, longer than the 20 s first-frame wait.
        #[test]
        fn the_give_up_limit_is_longer_than_the_first_frame_wait() {
            assert_eq!(HTTP_GIVE_UP, Duration::from_secs(30));
            assert!(HTTP_GIVE_UP > Duration::from_secs(20));
            assert_eq!(HttpMedia::new("x").give_up, HTTP_GIVE_UP);
        }
    }

    #[test]
    fn unsent_frames_are_counted() {
        let counters = scancraft_driver::FrameDropCounters::default();
        counters.count_unsent();
        counters.count_unsent();
        counters.count_latest_replaced();
        let s = counters.snapshot();
        assert_eq!((s.device_unsent, s.latest_replaced), (2, 1));
    }
}
