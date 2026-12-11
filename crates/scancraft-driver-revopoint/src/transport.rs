//! The seam between the driver's mode logic and how frames reach it: a [`MediaTransport`] opens
//! the depth and colour streams and yields whole [`DecodedFrame`]s. The Wi-Fi transport (HTTP
//! `zx_media.cgi` + packet framing) lives here; a USB transport will deliver already-unframed UVC
//! buffers decoded with [`crate::usb::depth_frame_from_uvc`] (phase 3, on Windows).

use crate::media::{wire_record, DecodedFrame, FrameDecoder, PacketParser};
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
    /// returned task is aborted. The task must signal `first_packet` when the first frame arrives,
    /// skip frames while `paused` is set, and push every received packet (in wire framing) to
    /// `recorder` when one is given.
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

/// The HTTP (Wi-Fi) media transport: `zx_media.cgi` streams over reqwest, decoded by
/// [`FrameDecoder`], with the reconnect loop and latest-frame hand-off the driver always used.
pub(crate) struct HttpMedia {
    ip: String,
    progress: Mutex<scancraft_driver::Progress>,
}

impl HttpMedia {
    pub fn new(ip: &str) -> Self {
        Self { ip: ip.to_string(), progress: Mutex::default() }
    }
}

impl MediaTransport for HttpMedia {
    fn open_depth(
        &self,
        spec: StreamSpec,
        paused: Arc<AtomicBool>,
        first_packet: Arc<Notify>,
        recorder: Option<RawRecorder>,
        sink: FrameSender,
    ) -> JoinHandle<()> {
        let url = format!("http://{}/cgi-bin/zx_media.cgi?{}", self.ip, spec.media_query);
        let (layout, width, height) = (spec.layout, spec.width, spec.height);
        let progress = self.progress.lock().map(|p| p.clone()).unwrap_or_default();

        // Packet hand-off keeps one packet and a newer one replaces it, so a slow consumer always
        // gets the latest frame (an older one would also have lost its colour partner by then).
        let (packet_tx, packet_rx) = latest_slot::<Vec<u8>>();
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

        tokio::spawn(async move {
            let client = reqwest::Client::builder().connect_timeout(Duration::from_secs(4)).tcp_nodelay(true).build().unwrap_or_default();
            // A reconnect is reported to the user only while the start still waits for its first frame.
            let mut got_packet = false;
            loop {
                let resp = match client.get(&url).send().await.and_then(|r| r.error_for_status()) {
                    Ok(r) => r,
                    Err(e) => {
                        log::warn!("media stream connect: {e}");
                        tokio::time::sleep(Duration::from_millis(500)).await;
                        continue;
                    }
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
                        first_packet.notify_one();
                        if paused.load(Ordering::Relaxed) {
                            continue;
                        }
                        // Through the writer thread: a slow disk drops records, never the stream.
                        if let Some(rec) = recorder.as_ref() {
                            rec.push(wire_record(&packet));
                        }
                        if !packet_tx.put(packet) {
                            return;
                        }
                    }
                }
                log::warn!("media stream stalled, reconnecting");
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

/// A sender of whole decoded frames (see [`latest_slot`]).
pub(crate) type FrameSender = SlotSender<DecodedFrame>;

/// A one-item hand-off between threads where a newer item replaces an unread older one.
struct SlotState<T> {
    item: Option<T>,
    /// Sender or receiver is gone.
    closed: bool,
}

type Slot<T> = Arc<(Mutex<SlotState<T>>, Condvar)>;

pub(crate) struct SlotSender<T> {
    slot: Slot<T>,
    /// Counts items replaced before the receiver took them (for the capture record).
    replaced: Option<Arc<scancraft_driver::FrameDropCounters>>,
}
pub(crate) struct SlotReceiver<T>(Slot<T>);

pub(crate) fn latest_slot<T>() -> (SlotSender<T>, SlotReceiver<T>) {
    latest_slot_counted(None)
}

/// [`latest_slot`] with a counter for items a newer one replaced before they were taken.
pub(crate) fn latest_slot_counted<T>(replaced: Option<Arc<scancraft_driver::FrameDropCounters>>) -> (SlotSender<T>, SlotReceiver<T>) {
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
            if let Some(c) = &self.replaced {
                c.count_latest_replaced();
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
