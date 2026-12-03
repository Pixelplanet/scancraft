//! The Windows binding of the USB link (phase 3 of `docs/architecture/usb-transport.md`), on
//! Windows' own drivers: Media Foundation for the depth camera's video, `IKsControl::KsProperty`
//! on the UVC extension unit for vendor control. Ported from `examples/usb_probe.rs`, which
//! measured every call used here on a POP 4 (firmware v5.3.99, 2026-12-01).
//!
//! - [`list`] finds the scanners without opening them (the USB serial comes from the composite
//!   parent device, so a scanner in use by another program is still listed).
//! - [`open`] activates one scanner's depth camera and finds its extension unit ([`KsXu`], an
//!   [`XuChannel`]); [`UsbMedia`] streams the same camera through a source reader.
//! - The colour camera (interface 2) sends no frames yet (`2026-12-01-usb-streams.md` §4): the USB
//!   link reports no RGB camera.

use super::frames::{depth_frame_from_uvc, uvc_y16_size};
use super::XuChannel;
use crate::media::wire_record;
use crate::streams::StreamSpec;
use crate::transport::{FrameSender, MediaTransport};
use scancraft_core::ColorCamera;
use scancraft_driver::RawRecorder;
use std::io;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Once};
use std::time::{Duration, Instant};
use tokio::sync::Notify;
use tokio::task::JoinHandle;
use ::windows::core::{Interface, GUID, PCWSTR, PWSTR};
use ::windows::Win32::Devices::DeviceAndDriverInstallation::{CM_Get_Device_IDW, CM_Get_Parent, CM_Locate_DevNodeW, CM_LOCATE_DEVNODE_NORMAL, CR_SUCCESS};
use ::windows::Win32::Media::KernelStreaming::{
    IKsControl, IKsTopologyInfo, KSIDENTIFIER, KSIDENTIFIER_0, KSIDENTIFIER_0_0, KSNODETYPE_DEV_SPECIFIC, KSPROPERTY_TYPE_GET, KSPROPERTY_TYPE_SET,
    KSPROPERTY_TYPE_TOPOLOGY, KSP_NODE,
};
use ::windows::Win32::Media::MediaFoundation::*;
use ::windows::Win32::System::Com::{CoInitializeEx, CoTaskMemFree, COINIT_MULTITHREADED};

/// USB vendor and product id of the POP 4.
pub const VID: u16 = 0x2207;
pub const PID: u16 = 0x110C;
const VID_PID: &str = "vid_2207&pid_110c";
/// The extension unit's property set as `lsusb` prints it, and the same bytes with the first three
/// fields byte-swapped (the probe found the first form on Windows; the second is kept as a fallback).
const XU_SETS: [GUID; 2] = [GUID::from_u128(0xC2211A6D_787E_3C4A_AC06_7E434B676F9A), GUID::from_u128(0x6D1A21C2_7E78_4A3C_AC06_7E434B676F9A)];
const SEL_FIRMWARE: u32 = 6;
/// FOURCC of the depth camera's 16-bit format (`Y16 `).
const FOURCC_Y16: u32 = u32::from_le_bytes(*b"Y16 ");
/// A stream source that delivers nothing for this long is replaced by a fresh one (the depth
/// camera sends a frame every ~80 ms in Full-field HD; the first can take ~4 s after a format
/// change).
const READ_STALL: Duration = Duration::from_secs(8);

/// One POP 4 found on USB.
#[derive(Debug, Clone)]
pub struct UsbScanner {
    /// The device serial (the USB serial number), when Windows could tell it.
    pub serial: Option<String>,
    /// Symbolic link of the depth camera (interface 0).
    depth_link: String,
}

fn ensure_com() {
    thread_local! {
        static COM: () = unsafe {
            // Every thread that calls into Media Foundation / KS joins the multithreaded apartment;
            // S_FALSE (already joined) is fine. The apartment is left at thread exit.
            let _ = CoInitializeEx(None, COINIT_MULTITHREADED);
        };
    }
    COM.with(|_| ());
    static MF: Once = Once::new();
    MF.call_once(|| unsafe {
        // Started once per process and never shut down (cameras may be open on other threads).
        if let Err(e) = MFStartup(MF_VERSION, MFSTARTUP_FULL) {
            log::warn!("MFStartup: {e}");
        }
    });
}

fn io_err(what: &str, e: impl std::fmt::Display) -> io::Error {
    io::Error::other(format!("{what}: {e}"))
}

/// The video-capture sources of every connected POP 4 camera (depth and colour), with their
/// symbolic links (lower case).
fn capture_sources() -> io::Result<Vec<(String, IMFActivate)>> {
    ensure_com();
    unsafe {
        let mut attrs: Option<IMFAttributes> = None;
        MFCreateAttributes(&mut attrs, 1).map_err(|e| io_err("MFCreateAttributes", e))?;
        let attrs = attrs.ok_or_else(|| io_err("MFCreateAttributes", "no attributes"))?;
        attrs.SetGUID(&MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE, &MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_GUID).map_err(|e| io_err("SetGUID", e))?;
        let mut list: *mut Option<IMFActivate> = std::ptr::null_mut();
        let mut count = 0u32;
        MFEnumDeviceSources(&attrs, &mut list, &mut count).map_err(|e| io_err("MFEnumDeviceSources", e))?;
        let mut out = Vec::new();
        for i in 0..count as usize {
            let Some(activate) = (*list.add(i)).take() else { continue };
            let link = string_attr(&activate, &MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_SYMBOLIC_LINK).unwrap_or_default().to_ascii_lowercase();
            if link.contains(VID_PID) {
                out.push((link, activate));
            }
        }
        CoTaskMemFree(Some(list as *const _));
        Ok(out)
    }
}

unsafe fn string_attr(a: &IMFActivate, key: &GUID) -> Option<String> {
    let mut p = PWSTR::null();
    let mut n = 0u32;
    a.GetAllocatedString(key, &mut p, &mut n).ok()?;
    let s = p.to_string().ok();
    CoTaskMemFree(Some(p.0 as *const _));
    s
}

fn is_depth_link(link: &str) -> bool {
    link.contains("&mi_00")
}

/// The device instance id of a camera interface from its symbolic link
/// (`\\?\usb#vid_2207&pid_110c&mi_00#6&...&0&0000#{guid}\global` -> `USB\VID_2207&PID_110C&MI_00\6&...&0&0000`).
fn instance_id(link: &str) -> Option<String> {
    let rest = link.strip_prefix(r"\\?\")?;
    let mut parts = rest.split('#');
    let (bus, hw, inst) = (parts.next()?, parts.next()?, parts.next()?);
    Some(format!("{bus}\\{hw}\\{inst}").to_ascii_uppercase())
}

/// The USB serial of the composite device a camera interface belongs to: the last part of the
/// parent's instance id (`USB\VID_2207&PID_110C\<serial>`).
fn parent_serial(link: &str) -> Option<String> {
    let id = instance_id(link)?;
    let wide: Vec<u16> = id.encode_utf16().chain(std::iter::once(0)).collect();
    unsafe {
        let mut node = 0u32;
        if CM_Locate_DevNodeW(&mut node, PCWSTR(wide.as_ptr()), CM_LOCATE_DEVNODE_NORMAL) != CR_SUCCESS {
            return None;
        }
        let mut parent = 0u32;
        if CM_Get_Parent(&mut parent, node, 0) != CR_SUCCESS {
            return None;
        }
        let mut buf = [0u16; 512];
        if CM_Get_Device_IDW(parent, &mut buf, 0) != CR_SUCCESS {
            return None;
        }
        let len = buf.iter().position(|&c| c == 0).unwrap_or(buf.len());
        let parent_id = String::from_utf16_lossy(&buf[..len]);
        let serial = parent_id.rsplit('\\').next()?.to_string();
        // A device without a serial gets a generated id containing '&'.
        (!serial.is_empty() && !serial.contains('&')).then_some(serial)
    }
}

/// Every POP 4 on USB (blocking; call from a blocking thread). Opens no camera.
pub fn list() -> io::Result<Vec<UsbScanner>> {
    let mut found: Vec<UsbScanner> =
        capture_sources()?.into_iter().filter(|(link, _)| is_depth_link(link)).map(|(link, _)| UsbScanner { serial: parent_serial(&link), depth_link: link }).collect();
    found.sort_by(|a, b| a.depth_link.cmp(&b.depth_link));
    Ok(found)
}

/// A COM pointer used from several threads. Media Foundation sources, source readers and KS
/// controls of a capture device are free-threaded (every user thread joins the MTA first,
/// [`ensure_com`]).
struct Shared<T>(T);
unsafe impl<T> Send for Shared<T> {}
unsafe impl<T> Sync for Shared<T> {}

/// The depth camera's media source, shut down when the last user lets go of it.
struct Source(Shared<IMFMediaSource>);

impl Drop for Source {
    fn drop(&mut self) {
        unsafe {
            let _ = self.0 .0.Shutdown();
        }
    }
}

/// An open POP 4 on USB: its depth camera (video and the extension unit).
pub struct UsbLink {
    source: Arc<Source>,
    /// The depth camera's symbolic link; each stream opens its own source from it.
    link: String,
    pub xu: Arc<KsXu>,
    /// Firmware string from extension-unit selector 6 (`v5.3.99.20261010|v102.0.4.0930`).
    pub firmware: String,
}

/// Opens the scanner with `serial` (the first one found when `None`). Blocking.
pub fn open(serial: Option<&str>) -> io::Result<UsbLink> {
    // Sorted like `list`, so "the first scanner" is the one `list` shows first.
    let mut sources = capture_sources()?;
    sources.sort_by(|a, b| a.0.cmp(&b.0));
    let (link, activate) = sources
        .into_iter()
        .filter(|(link, _)| is_depth_link(link))
        .find(|(link, _)| serial.is_none_or(|s| parent_serial(link).is_some_and(|p| p.eq_ignore_ascii_case(s))))
        .ok_or_else(|| io::Error::new(io::ErrorKind::NotFound, "no POP 4 depth camera on USB (is the scanner plugged in and powered?)"))?;
    let source: IMFMediaSource = unsafe { activate.ActivateObject() }
        .map_err(|e| io_err("opening the depth camera (is Revo Scan or another program using the scanner?)", e))?;
    let source = Arc::new(Source(Shared(source)));
    let xu = Arc::new(KsXu::find(&source.0 .0)?);
    let firmware = xu.firmware().unwrap_or_else(|e| {
        log::warn!("POP 4 on USB: firmware string unreadable: {e}");
        String::new()
    });
    log::info!("POP 4 on USB: {link}, extension unit at KS node {}, firmware {firmware:?}", xu.node);
    Ok(UsbLink { source, link, xu, firmware })
}

impl UsbLink {
    /// The media transport of this link's depth camera.
    pub(crate) fn media(&self) -> UsbMedia {
        UsbMedia { control: self.source.clone(), link: self.link.clone(), hint: Arc::default() }
    }
}

/// The UVC extension unit, reached through the camera's KS topology node.
pub struct KsXu {
    ctl: Shared<IKsControl>,
    node: u32,
    set: GUID,
}

impl KsXu {
    fn find(source: &IMFMediaSource) -> io::Result<KsXu> {
        ensure_com();
        let ctl: IKsControl = source.cast().map_err(|e| io_err("the depth camera has no IKsControl", e))?;
        let topo: IKsTopologyInfo = source.cast().map_err(|e| io_err("the depth camera has no IKsTopologyInfo", e))?;
        let nodes = unsafe { topo.NumNodes() }.map_err(|e| io_err("NumNodes", e))?;
        let mut tried = Vec::new();
        for node in 0..nodes {
            if unsafe { topo.get_NodeType(node) }.ok() != Some(KSNODETYPE_DEV_SPECIFIC) {
                continue;
            }
            for set in XU_SETS {
                let xu = KsXu { ctl: Shared(ctl.clone()), node, set };
                match xu.size(SEL_FIRMWARE) {
                    Ok(_) => return Ok(xu),
                    Err(e) => tried.push(format!("node {node}: {e}")),
                }
            }
        }
        Err(io_err("no extension unit answered", format!("{nodes} KS nodes; {}", tried.join("; "))))
    }

    fn prop(&self, selector: u32, flags: u32) -> KSP_NODE {
        KSP_NODE {
            Property: KSIDENTIFIER { Anonymous: KSIDENTIFIER_0 { Anonymous: KSIDENTIFIER_0_0 { Set: self.set, Id: selector, Flags: flags | KSPROPERTY_TYPE_TOPOLOGY } } },
            NodeId: self.node,
            Reserved: 0,
        }
    }

    /// Size of a control: a GET without a buffer answers "more data" with the size.
    fn size(&self, selector: u32) -> io::Result<usize> {
        ensure_com();
        let p = self.prop(selector, KSPROPERTY_TYPE_GET);
        let mut returned = 0u32;
        let r = unsafe { self.ctl.0.KsProperty(&p.Property, std::mem::size_of::<KSP_NODE>() as u32, std::ptr::null_mut(), 0, &mut returned) };
        match r {
            _ if returned > 0 => Ok(returned as usize),
            Ok(()) => Err(io_err("size query", "0 bytes")),
            Err(e) => Err(io_err("size query", format!("{:#010x} {}", e.code().0, e.message()))),
        }
    }

    /// The firmware string (selector 6), NULs trimmed.
    pub fn firmware(&self) -> io::Result<String> {
        let n = self.size(SEL_FIRMWARE)?;
        let bytes = self.get(SEL_FIRMWARE, n)?;
        Ok(String::from_utf8_lossy(&bytes).trim_end_matches('\0').trim().to_string())
    }
}

impl XuChannel for KsXu {
    fn get(&self, selector: u32, len: usize) -> io::Result<Vec<u8>> {
        ensure_com();
        let p = self.prop(selector, KSPROPERTY_TYPE_GET);
        let mut buf = vec![0u8; len];
        let mut returned = 0u32;
        unsafe { self.ctl.0.KsProperty(&p.Property, std::mem::size_of::<KSP_NODE>() as u32, buf.as_mut_ptr().cast(), len as u32, &mut returned) }
            .map_err(|e| io_err(&format!("extension unit GET {selector}"), e))?;
        buf.truncate(returned as usize);
        Ok(buf)
    }

    fn set(&self, selector: u32, data: &[u8]) -> io::Result<()> {
        // A SET on selectors 4 or 5 disconnected the device in All3DScan's tests.
        if selector == 4 || selector == 5 {
            return Err(io::Error::new(io::ErrorKind::PermissionDenied, "extension-unit selectors 4 and 5 are never written"));
        }
        ensure_com();
        let p = self.prop(selector, KSPROPERTY_TYPE_SET);
        // Right after connecting, the device once refused every SET for a few seconds with
        // ERROR_BAD_LENGTH although the block had the control's size (2026-12-03, the first
        // `mode_check` over USB; a minute later the same commands worked). Retry for a while.
        let deadline = std::time::Instant::now() + SET_RETRY;
        let mut tries = 0u32;
        loop {
            let mut buf = data.to_vec();
            let mut returned = 0u32;
            let r = unsafe { self.ctl.0.KsProperty(&p.Property, std::mem::size_of::<KSP_NODE>() as u32, buf.as_mut_ptr().cast(), buf.len() as u32, &mut returned) };
            match r {
                Ok(()) => {
                    if tries > 0 {
                        log::info!("extension unit SET {selector} accepted after {tries} refusals");
                    }
                    return Ok(());
                }
                Err(e) if e.code().0 as u32 == ERROR_BAD_LENGTH_HRESULT && std::time::Instant::now() < deadline => {
                    if tries == 0 {
                        log::warn!("extension unit SET {selector} refused ({e}); retrying");
                    }
                    tries += 1;
                    std::thread::sleep(Duration::from_millis(100));
                }
                Err(e) => return Err(io_err(&format!("extension unit SET {selector} (after {tries} retries)"), e)),
            }
        }
    }
}

/// `HRESULT_FROM_WIN32(ERROR_BAD_LENGTH)`: how the device's refusal of a SET reaches us.
const ERROR_BAD_LENGTH_HRESULT: u32 = 0x8007_0018;
/// How long a refused SET is retried.
const SET_RETRY: Duration = Duration::from_secs(5);

/// One unframed UVC frame as a recordable packet: a stored (uncompressed) QuickLZ block, so the
/// raw recording has the Wi-Fi wire format and replays through the same [`crate::media::FrameDecoder`].
pub(crate) fn stored_packet(frame: &[u8]) -> Vec<u8> {
    let mut packet = Vec::with_capacity(9 + frame.len());
    // Flags: bit 1 = 9-byte header, bit 0 clear = not compressed.
    packet.push(0x02);
    packet.extend_from_slice(&((9 + frame.len()) as u32).to_le_bytes());
    packet.extend_from_slice(&(frame.len() as u32).to_le_bytes());
    packet.extend_from_slice(frame);
    packet
}

/// The depth camera as a [`MediaTransport`]. Every stream opens its own media source from the
/// camera's symbolic link and shuts it down at the stop; the connection's source ([`UsbLink`])
/// only carries the extension unit. A second source reader on a source an earlier reader used
/// delivered no frame (live, 2026-12-03); librealsense likewise starts each session on a new source.
pub(crate) struct UsbMedia {
    /// Kept alive so the extension unit stays usable while streams come and go.
    #[allow(dead_code)]
    control: Arc<Source>,
    link: String,
    /// Why the depth camera could not be opened for the current stream, if it could not.
    hint: Arc<std::sync::Mutex<Option<String>>>,
}

/// The current stream's source, so a stop can shut it down when a read is stuck.
type StreamSlot = Arc<std::sync::Mutex<Option<Shared<IMFMediaSource>>>>;

/// Ends a depth stream when its task is aborted: tells the reader thread to stop and waits for it
/// (a frame arrives every ~80 ms while the camera sends). The emitters are already off by then
/// ([`crate::device`] `shut_down_stream`), so the camera may have gone quiet and the read keep
/// waiting: after [`STOP_GRACE`] the stream's own source is stopped, which ends the read
/// (`IMFMediaSource::Stop`; `Shutdown` alone did not, live 2026-12-03), and shut down only as a
/// last resort. The connection's source and its extension unit are not touched. The waiting runs
/// on its own thread, never on a runtime worker (the guard is dropped inside the runtime).
struct StopGuard {
    stop: Option<Arc<AtomicBool>>,
    slot: StreamSlot,
    done: Option<std::sync::mpsc::Receiver<()>>,
}

const STOP_GRACE: Duration = Duration::from_millis(400);
/// Pause before a failed or stalled stream source is opened again.
const REOPEN_DELAY: Duration = Duration::from_millis(500);

/// Runs `f` on the stream's current source, if one is open.
fn on_source(slot: &StreamSlot, f: impl FnOnce(&IMFMediaSource)) {
    ensure_com();
    if let Some(src) = slot.lock().unwrap().as_ref() {
        f(&src.0);
    }
}

impl Drop for StopGuard {
    fn drop(&mut self) {
        use std::sync::mpsc::RecvTimeoutError::Timeout;
        let (Some(stop), Some(done)) = (self.stop.take(), self.done.take()) else { return };
        stop.store(true, Ordering::SeqCst);
        let slot = self.slot.clone();
        std::thread::spawn(move || {
            // The reader thread drops its sender when it ends, so "disconnected" means done.
            if let Err(Timeout) = done.recv_timeout(STOP_GRACE) {
                log::debug!("USB depth stream: read still waiting at the stop, stopping its source");
                on_source(&slot, |s| unsafe {
                    let _ = s.Stop();
                });
                if let Err(Timeout) = done.recv_timeout(Duration::from_secs(3)) {
                    log::warn!("USB depth stream: read still waiting 3 s after stopping its source, shutting it down");
                    on_source(&slot, |s| unsafe {
                        let _ = s.Shutdown();
                    });
                    if let Err(Timeout) = done.recv_timeout(Duration::from_secs(2)) {
                        log::warn!("USB depth reader did not end after its source was shut down; leaving it behind");
                    }
                }
            }
        });
    }
}

/// How one stream source ended.
enum Ended {
    Stopped,
    SinkClosed,
    Stalled,
}

/// What a depth stream keeps across the sources it opens.
struct Session {
    width: u32,
    height: u32,
    paused: Arc<AtomicBool>,
    first_packet: Arc<Notify>,
    recorder: Option<RawRecorder>,
    sink: FrameSender,
    last_touch: Instant,
}

impl Session {
    /// Opens a fresh source and reads it until the stream is stopped, the sink is gone, or no frame
    /// arrived for [`READ_STALL`]. A watchdog thread stops the source on a stall, because a
    /// synchronous read on a quiet camera never returns by itself.
    fn run(&mut self, link: &str, slot: &StreamSlot, stop: &AtomicBool) -> io::Result<Ended> {
        let source = UsbMedia::stream_source(link)?;
        let reader = match UsbMedia::reader(&source, self.width, self.height) {
            Ok(r) => r,
            Err(e) => {
                unsafe {
                    let _ = source.Shutdown();
                }
                return Err(e);
            }
        };
        *slot.lock().unwrap() = Some(Shared(source.clone()));
        log::info!("USB depth stream open: Y16 {}x{}", self.width, self.height);

        let started = Instant::now();
        let last_ms = Arc::new(std::sync::atomic::AtomicU64::new(0));
        let (stalled, finished) = (Arc::new(AtomicBool::new(false)), Arc::new(AtomicBool::new(false)));
        let watchdog = {
            let (last_ms, stalled, finished, source) = (last_ms.clone(), stalled.clone(), finished.clone(), Shared(source.clone()));
            std::thread::spawn(move || {
                let source = source;
                while !finished.load(Ordering::SeqCst) {
                    std::thread::sleep(Duration::from_millis(250));
                    let quiet = started.elapsed().saturating_sub(Duration::from_millis(last_ms.load(Ordering::SeqCst)));
                    if quiet > READ_STALL && !finished.load(Ordering::SeqCst) {
                        log::warn!("USB depth stream: no frame for {} s, opening the camera again", READ_STALL.as_secs());
                        stalled.store(true, Ordering::SeqCst);
                        ensure_com();
                        unsafe {
                            let _ = source.0.Stop();
                        }
                        return;
                    }
                }
            })
        };

        let ended = loop {
            if stop.load(Ordering::SeqCst) {
                break Ended::Stopped;
            }
            match read_frame(&reader) {
                Ok(None) => {}
                Ok(Some(frame)) => {
                    last_ms.store(started.elapsed().as_millis() as u64, Ordering::SeqCst);
                    if self.last_touch.elapsed() > Duration::from_secs(60) {
                        crate::scanner_lock::touch();
                        self.last_touch = Instant::now();
                    }
                    self.first_packet.notify_one();
                    if self.paused.load(Ordering::Relaxed) {
                        continue;
                    }
                    if let Some(rec) = self.recorder.as_ref() {
                        rec.push(wire_record(&stored_packet(&frame)));
                    }
                    match depth_frame_from_uvc(self.width, self.height, &frame) {
                        Ok(decoded) => {
                            if !self.sink.put(decoded) {
                                break Ended::SinkClosed;
                            }
                        }
                        Err(e) => log::warn!("USB frame decode: {e}"),
                    }
                }
                Err(e) => {
                    if stop.load(Ordering::SeqCst) {
                        break Ended::Stopped;
                    }
                    if stalled.load(Ordering::SeqCst) {
                        break Ended::Stalled;
                    }
                    log::warn!("USB depth stream: {e}");
                    break Ended::Stalled;
                }
            }
        };
        finished.store(true, Ordering::SeqCst);
        let _ = watchdog.join();
        drop(reader);
        *slot.lock().unwrap() = None;
        unsafe {
            let _ = source.Shutdown();
        }
        Ok(ended)
    }
}

impl UsbMedia {
    /// A new media source on the depth camera, independent of the connection's source.
    fn stream_source(link: &str) -> io::Result<IMFMediaSource> {
        ensure_com();
        unsafe {
            let mut attrs: Option<IMFAttributes> = None;
            MFCreateAttributes(&mut attrs, 2).map_err(|e| io_err("MFCreateAttributes", e))?;
            let attrs = attrs.ok_or_else(|| io_err("MFCreateAttributes", "no attributes"))?;
            attrs.SetGUID(&MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE, &MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_GUID).map_err(|e| io_err("SetGUID", e))?;
            let wide: Vec<u16> = link.encode_utf16().chain(std::iter::once(0)).collect();
            attrs.SetString(&MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_SYMBOLIC_LINK, PCWSTR(wide.as_ptr())).map_err(|e| io_err("SetString", e))?;
            MFCreateDeviceSource(&attrs).map_err(|e| io_err("opening the depth camera for streaming", e))
        }
    }

    /// A source reader on `source` at Y16 `width` x `height`. Releasing the reader shuts the
    /// source down (the default), which ends the stream on the device side too.
    fn reader(source: &IMFMediaSource, width: u32, height: u32) -> io::Result<IMFSourceReader> {
        ensure_com();
        unsafe {
            let reader = MFCreateSourceReaderFromMediaSource(source, None).map_err(|e| io_err("MFCreateSourceReaderFromMediaSource", e))?;
            let stream = MF_SOURCE_READER_FIRST_VIDEO_STREAM.0 as u32;
            for i in 0.. {
                let Ok(mt) = reader.GetNativeMediaType(stream, i) else { break };
                let sub = mt.GetGUID(&MF_MT_SUBTYPE).map(|g| g.data1).unwrap_or(0);
                let wh = mt.GetUINT64(&MF_MT_FRAME_SIZE).unwrap_or(0);
                if sub == FOURCC_Y16 && ((wh >> 32) as u32, wh as u32) == (width, height) {
                    reader.SetCurrentMediaType(stream, None, &mt).map_err(|e| io_err("SetCurrentMediaType", e))?;
                    return Ok(reader);
                }
            }
            Err(io_err("depth camera", format!("offers no Y16 {width}x{height} format")))
        }
    }
}

/// One `ReadSample`: `Ok(None)` for a stream tick without data, `Err` when the stream ended.
fn read_frame(reader: &IMFSourceReader) -> Result<Option<Vec<u8>>, String> {
    let stream = MF_SOURCE_READER_FIRST_VIDEO_STREAM.0 as u32;
    let mut flags = 0u32;
    let mut sample: Option<IMFSample> = None;
    unsafe {
        reader.ReadSample(stream, 0, None, Some(&mut flags), None, Some(&mut sample)).map_err(|e| format!("ReadSample: {e}"))?;
        if flags & (MF_SOURCE_READERF_ERROR.0 as u32 | MF_SOURCE_READERF_ENDOFSTREAM.0 as u32) != 0 {
            return Err(format!("stream ended (flags {flags:#x})"));
        }
        let Some(sample) = sample else { return Ok(None) };
        let buf = sample.ConvertToContiguousBuffer().map_err(|e| format!("buffer: {e}"))?;
        let mut p = std::ptr::null_mut();
        let mut len = 0u32;
        buf.Lock(&mut p, None, Some(&mut len)).map_err(|e| format!("buffer lock: {e}"))?;
        let data = std::slice::from_raw_parts(p, len as usize).to_vec();
        let _ = buf.Unlock();
        Ok((!data.is_empty()).then_some(data))
    }
}

impl MediaTransport for UsbMedia {
    fn supports(&self, spec: &StreamSpec) -> Result<(), String> {
        match uvc_y16_size(spec) {
            Some(_) => Ok(()),
            None => Err(format!("this mode's stream ({:?}, {}x{}) does not run over USB yet; connect over Wi-Fi", spec.layout, spec.width, spec.height)),
        }
    }

    fn open_depth(&self, spec: StreamSpec, paused: Arc<AtomicBool>, first_packet: Arc<Notify>, recorder: Option<RawRecorder>, sink: FrameSender) -> JoinHandle<()> {
        let stop = Arc::new(AtomicBool::new(false));
        let (done_tx, done_rx) = std::sync::mpsc::channel();
        let link = self.link.clone();
        let hint = self.hint.clone();
        *hint.lock().unwrap() = None;
        let slot: StreamSlot = Arc::default();
        let thread_slot = slot.clone();
        let thread_stop = stop.clone();
        std::thread::spawn(move || {
            let _done = done_tx;
            let Some((width, height)) = uvc_y16_size(&spec) else {
                log::error!("USB: no UVC format for {spec:?}");
                return;
            };
            let mut session = Session { width, height, paused, first_packet, recorder, sink, last_touch: Instant::now() };
            // Like the Wi-Fi task's reconnect loop: a source that cannot be opened, or that sends
            // nothing for READ_STALL, is replaced by a fresh one until the stream is stopped.
            while !thread_stop.load(Ordering::SeqCst) {
                match session.run(&link, &thread_slot, &thread_stop) {
                    Ok(Ended::Stopped) | Ok(Ended::SinkClosed) => break,
                    Ok(Ended::Stalled) => {}
                    Err(e) => {
                        log::warn!("USB depth stream: {e}");
                        *hint.lock().unwrap() = Some(e.to_string());
                        std::thread::sleep(REOPEN_DELAY);
                    }
                }
            }
            log::info!("USB depth stream closed");
        });
        let guard = StopGuard { stop: Some(stop), slot, done: Some(done_rx) };
        // The guard is owned by the task's future, so aborting the task (even before its first
        // poll) drops it and ends the stream.
        tokio::spawn(async move {
            let _guard = guard;
            std::future::pending::<()>().await
        })
    }

    fn no_frame_hint(&self) -> Option<String> {
        self.hint.lock().unwrap().clone()
    }

    fn open_color(&self, _camera: Option<Arc<ColorCamera>>, _sync: Arc<crate::color_stream::ColorSync>, _paused: Arc<AtomicBool>, _recorder: Option<RawRecorder>) -> JoinHandle<()> {
        // Not reached: the USB link reports no RGB camera until the colour camera delivers frames.
        log::warn!("colour over USB is not implemented yet");
        tokio::spawn(async {})
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_instance_id_is_read_from_the_symbolic_link() {
        let link = r"\\?\usb#vid_2207&pid_110c&mi_00#6&1a2b3c4d&0&0000#{e5323777-f976-4f5b-9b55-b94699c46e44}\global";
        assert_eq!(instance_id(link).as_deref(), Some(r"USB\VID_2207&PID_110C&MI_00\6&1A2B3C4D&0&0000"));
        assert!(is_depth_link(link));
        assert_eq!(instance_id("not a link"), None);
    }

    #[test]
    fn a_stored_packet_replays_through_the_wifi_decoder() {
        // Recorded USB frames must decode exactly as `depth_frame_from_uvc` decodes them live.
        let px = 640 * 512;
        let mut frame = vec![0u8; 4 * px];
        for (i, b) in frame.iter_mut().enumerate() {
            *b = (i * 7 % 251) as u8;
        }
        let live = depth_frame_from_uvc(640, 1024, &frame).unwrap();
        let mut decoder = crate::media::FrameDecoder::new(crate::media::FrameLayout::DepthIrPair, 640, 512);
        let replayed = decoder.decode(&stored_packet(&frame)).unwrap();
        assert_eq!(replayed.depth.as_ref().unwrap().data, live.depth.as_ref().unwrap().data);
        assert_eq!(replayed.ir_left.data, live.ir_left.data);
        assert_eq!(replayed.ir_right.data, live.ir_right.data);
        // And the recorded bytes split back into that packet.
        let mut parser = crate::media::PacketParser::default();
        parser.push(&wire_record(&stored_packet(&frame)));
        assert_eq!(parser.next_packet().map(|p| p.len()), Some(9 + frame.len()));
    }
}
