//! The Windows binding of the USB link (phase 3 of `docs/architecture/usb-transport.md`), on
//! Windows' own drivers: Media Foundation for the depth camera's video, `IKsControl::KsProperty`
//! on the UVC extension unit for vendor control. Ported from `examples/usb_probe.rs`, which
//! measured every call used here on a POP 4 (firmware v5.3.99, 2026-12-01).
//!
//! - [`list`] reads each `2207:110C` depth camera's native `Y16 ` media types through Media
//!   Foundation (read-only: no streaming, no XU, no HID, no shell) and returns only cameras
//!   classified as a POP 4 ([`super::identify`]).
//! - [`open`] re-checks `Y16 ` media types and read-only XU selector 6 firmware before opening HID
//!   or returning a [`UsbLink`] that can send commands; [`UsbMedia`] streams the same camera
//!   through a source reader.
//! - [`HidCommands`] opens the verified POP 4's HID interface (`MI_04`), which takes shell
//!   commands as Revo's `TRANS_CMD` reports ([`super::hid`]); [`UsbLink::shell`] sends command
//!   blocks there instead of extension-unit selector 7.

use super::frames::{decode_uvc, uvc_format, UvcFormat, FOURCC_Y16};
use super::identify::{self, DepthCandidate, UsbBackend};
use super::shell::{UsbShell, BLOCK};
use super::{hid, CommandSink, XuChannel};
use crate::media::wire_record;
use crate::media::FrameLayout;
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
use ::windows::Win32::Devices::DeviceAndDriverInstallation::{
    CM_Get_Device_IDW, CM_Get_Device_Interface_ListW, CM_Get_Device_Interface_List_SizeW, CM_Get_Parent, CM_Locate_DevNodeW, CM_GET_DEVICE_INTERFACE_LIST_PRESENT,
    CM_LOCATE_DEVNODE_NORMAL, CR_BUFFER_SMALL, CR_SUCCESS,
};
use ::windows::Win32::Devices::HumanInterfaceDevice::{HidD_FreePreparsedData, HidD_GetPreparsedData, HidP_GetCaps, HIDP_CAPS, HIDP_STATUS_SUCCESS, PHIDP_PREPARSED_DATA};
use ::windows::Win32::Foundation::{CloseHandle, ERROR_IO_PENDING, GENERIC_READ, GENERIC_WRITE, HANDLE, WAIT_OBJECT_0};
use ::windows::Win32::Storage::FileSystem::{CreateFileW, WriteFile, FILE_FLAG_OVERLAPPED, FILE_SHARE_READ, FILE_SHARE_WRITE, OPEN_EXISTING};
use ::windows::Win32::System::Threading::{CreateEventW, ResetEvent, WaitForSingleObject};
use ::windows::Win32::System::IO::{CancelIoEx, GetOverlappedResult, OVERLAPPED};
use ::windows::Win32::Media::KernelStreaming::{
    IKsControl, IKsTopologyInfo, KSIDENTIFIER, KSIDENTIFIER_0, KSIDENTIFIER_0_0, KSNODETYPE_DEV_SPECIFIC, KSPROPERTY_TYPE_GET, KSPROPERTY_TYPE_SET,
    KSPROPERTY_TYPE_TOPOLOGY, KSP_NODE,
};
use ::windows::Win32::Media::MediaFoundation::*;
use ::windows::Win32::System::Com::{CoInitializeEx, CoTaskMemFree, COINIT_MULTITHREADED};

/// USB vendor and product id shared by the POP 4 and other Revopoint cameras (e.g. MetroX).
/// Never rely on VID/PID alone: [`list`] and [`open`] verify the camera via [`identify`].
pub const VID: u16 = identify::REVOPOINT_VID;
pub const PID: u16 = identify::REVOPOINT_PID;
const VID_PID: &str = "vid_2207&pid_110c";
/// The extension unit's property set as `lsusb` prints it, and the same bytes with the first three
/// fields byte-swapped (the probe found the first form on Windows; the second is kept as a fallback).
const XU_SETS: [GUID; 2] = [GUID::from_u128(0xC2211A6D_787E_3C4A_AC06_7E434B676F9A), GUID::from_u128(0x6D1A21C2_7E78_4A3C_AC06_7E434B676F9A)];
const SEL_FIRMWARE: u32 = 6;
/// A stream source that delivers nothing for this long is replaced by a fresh one (the depth
/// camera sends a frame every ~80 ms in Full-field HD; the first can take ~4 s after a format
/// change).
const READ_STALL: Duration = Duration::from_secs(8);

/// One verified POP 4 found on USB.
pub use super::identify::ListedPop4 as UsbScanner;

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

/// The device instance id of the parent of the device with instance id `id`.
fn parent_id(id: &str) -> Option<String> {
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
        Some(String::from_utf16_lossy(&buf[..len]))
    }
}

/// The instance id of the composite USB device a camera interface belongs to
/// (`USB\VID_2207&PID_110C\<serial>`).
fn composite_id(link: &str) -> Option<String> {
    parent_id(&instance_id(link)?)
}

/// The USB serial of the composite device a camera interface belongs to: the last part of the
/// parent's instance id (`USB\VID_2207&PID_110C\<serial>`).
fn parent_serial(link: &str) -> Option<String> {
    let parent_id = composite_id(link)?;
    let serial = parent_id.rsplit('\\').next()?.to_string();
    // A device without a serial gets a generated id containing '&'.
    (!serial.is_empty() && !serial.contains('&')).then_some(serial)
}

/// Whether a Media Foundation subtype GUID is the standard FOURCC `Y16 ` subtype
/// (`20363159-0000-0010-8000-00AA00389B71`).
fn is_y16_subtype(g: GUID) -> bool {
    g.data1 == FOURCC_Y16 && g.data2 == 0 && g.data3 == 0x0010 && g.data4 == [0x80, 0, 0, 0xAA, 0, 0x38, 0x9B, 0x71]
}

/// Every `(width, height)` frame size offered by `source` with subtype `Y16 ` (read-only Media
/// Foundation presentation descriptor query; starts no stream and touches no XU or HID).
fn y16_sizes_from_source(source: &IMFMediaSource) -> io::Result<Vec<(u32, u32)>> {
    ensure_com();
    unsafe {
        let pd = source.CreatePresentationDescriptor().map_err(|e| io_err("CreatePresentationDescriptor", e))?;
        let streams = pd.GetStreamDescriptorCount().map_err(|e| io_err("GetStreamDescriptorCount", e))?;
        let mut sizes = Vec::new();
        for s in 0..streams {
            let mut selected = ::windows::core::BOOL(0);
            let mut sd: Option<IMFStreamDescriptor> = None;
            pd.GetStreamDescriptorByIndex(s, &mut selected, &mut sd).map_err(|e| io_err("GetStreamDescriptorByIndex", e))?;
            let Some(sd) = sd else { continue };
            let handler = sd.GetMediaTypeHandler().map_err(|e| io_err("GetMediaTypeHandler", e))?;
            let n = handler.GetMediaTypeCount().map_err(|e| io_err("GetMediaTypeCount", e))?;
            for i in 0..n {
                let Ok(mt) = handler.GetMediaTypeByIndex(i) else { continue };
                let Ok(sub) = mt.GetGUID(&MF_MT_SUBTYPE) else { continue };
                if !is_y16_subtype(sub) {
                    continue;
                }
                if let Ok(wh) = mt.GetUINT64(&MF_MT_FRAME_SIZE) {
                    let (w, h) = ((wh >> 32) as u32, wh as u32);
                    if w > 0 && h > 0 {
                        sizes.push((w, h));
                    }
                }
            }
        }
        Ok(sizes)
    }
}

#[derive(Default)]
struct WindowsUsbBackend {
    rgb_links: std::cell::RefCell<Vec<String>>,
}

impl UsbBackend for WindowsUsbBackend {
    type Handle = IMFActivate;
    type Activated = Arc<Source>;
    type Xu = Arc<KsXu>;
    type Hid = Arc<HidCommands>;

    fn list_depth_candidates(&self) -> io::Result<Vec<DepthCandidate<IMFActivate>>> {
        let sources = capture_sources()?;
        let mut rgb = Vec::new();
        let mut depth = Vec::new();
        for (link, activate) in sources {
            if is_depth_link(&link) {
                depth.push(DepthCandidate {
                    serial: parent_serial(&link),
                    composite_id: composite_id(&link),
                    depth_link: link,
                    handle: activate,
                });
            } else if link.contains("&mi_02") {
                rgb.push(link);
            }
        }
        *self.rgb_links.borrow_mut() = rgb;
        Ok(depth)
    }

    fn probe_y16_sizes(&self, candidate: &DepthCandidate<IMFActivate>) -> io::Result<Vec<(u32, u32)>> {
        let source: IMFMediaSource = unsafe { candidate.handle.ActivateObject() }
            .map_err(|e| io_err("probing the depth camera media types", e))?;
        let source = Source(Shared(source));
        y16_sizes_from_source(&source.0 .0)
    }

    fn activate_depth(&self, candidate: DepthCandidate<IMFActivate>) -> io::Result<(Arc<Source>, Vec<(u32, u32)>)> {
        let source: IMFMediaSource = unsafe { candidate.handle.ActivateObject() }
            .map_err(|e| io_err("opening the depth camera (is Revo Scan or another program using the scanner?)", e))?;
        let source = Arc::new(Source(Shared(source)));
        let sizes = y16_sizes_from_source(&source.0 .0)?;
        Ok((source, sizes))
    }

    fn open_xu_and_read_firmware(&self, activated: &Arc<Source>) -> io::Result<(Arc<KsXu>, String)> {
        let xu = Arc::new(KsXu::find(&activated.0 .0)?);
        let firmware = xu.firmware().unwrap_or_else(|e| {
            log::warn!("2207:110C camera: firmware string (XU selector 6) unreadable: {e}");
            String::new()
        });
        Ok((xu, firmware))
    }

    fn open_hid(&self, composite_id: Option<&str>, sole_device: bool) -> (Option<Arc<HidCommands>>, Option<String>) {
        if std::env::var("SCANCRAFT_USB_COMMANDS").is_ok_and(|v| v.eq_ignore_ascii_case("xu")) {
            log::info!("POP 4 on USB: shell commands over extension-unit selector 7 (SCANCRAFT_USB_COMMANDS=xu)");
            return (None, Some("disabled by SCANCRAFT_USB_COMMANDS=xu".to_string()));
        }
        match HidCommands::open(composite_id, sole_device) {
            Ok(h) => {
                log::info!("POP 4 on USB: shell commands as HID reports ({}-byte output reports), as Revo Scan sends them", h.report_len);
                (Some(Arc::new(h)), None)
            }
            Err(e) => {
                let why = e.to_string();
                log::warn!("POP 4 on USB: HID interface not usable ({why}); shell commands over extension-unit selector 7");
                (None, Some(why))
            }
        }
    }
}

/// Every POP 4 on USB (blocking; call from a blocking thread). Reads each `2207:110C` depth
/// camera's native `Y16 ` media types through Media Foundation (read-only: no streaming, no XU,
/// no HID, no shell) and returns only cameras classified as a POP 4.
pub fn list() -> io::Result<Vec<UsbScanner>> {
    let backend = WindowsUsbBackend::default();
    identify::list_pop4(&backend)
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

/// An open, identity-verified POP 4 on USB: its depth camera (video and the extension unit).
pub struct UsbLink {
    source: Arc<Source>,
    /// The depth camera's symbolic link; each stream opens its own source from it.
    link: String,
    pub xu: Arc<KsXu>,
    /// The scanner's HID interface for shell commands ([`HidCommands`]); `None` when it could not
    /// be opened or `SCANCRAFT_USB_COMMANDS=xu` asks for extension-unit selector 7.
    pub hid: Option<Arc<HidCommands>>,
    /// Reason `hid` is `None`, if it could not be opened (for diagnostics).
    pub hid_error: Option<String>,
    /// Firmware string from extension-unit selector 6 (`v5.3.99.20261010|v102.0.4.0930`).
    pub firmware: String,
    /// The colour camera's symbolic link (interface 2 of the same device), if found.
    rgb_link: Option<String>,
}

/// Opens the verified POP 4 with `serial` (the first verified POP 4 when `None`). Blocking.
/// Re-checks `Y16 ` media types and read-only XU selector 6 firmware **before** opening HID or
/// returning a handle that can send commands.
pub fn open(serial: Option<&str>) -> io::Result<UsbLink> {
    let backend = WindowsUsbBackend::default();
    let opened = identify::open_pop4(&backend, serial)?;
    let link = opened.depth_link;
    log::info!("POP 4 on USB: {link}, extension unit at KS node {}, firmware {:?}", opened.xu.node, opened.firmware);
    // The colour camera of the same verified POP 4: match by composite parent id first, then
    // serial, and fall back to the sole RGB camera only when no other 2207:110C camera is present.
    let rgb_links = backend.rgb_links.into_inner();
    let rgb_link = rgb_links.into_iter().find(|l| {
        if let Some(cid) = opened.composite_id.as_deref() {
            composite_id(l).is_some_and(|c| c.eq_ignore_ascii_case(cid))
        } else if let Some(sn) = opened.serial.as_deref() {
            parent_serial(l).is_some_and(|p| p.eq_ignore_ascii_case(sn))
        } else {
            opened.sole_device
        }
    });
    Ok(UsbLink {
        source: opened.activated,
        link,
        xu: opened.xu,
        hid: opened.hid,
        hid_error: opened.hid_error,
        firmware: opened.firmware,
        rgb_link,
    })
}

impl UsbLink {
    /// The media transport of this link's depth camera.
    pub(crate) fn media(&self) -> UsbMedia {
        UsbMedia {
            control: self.source.clone(),
            link: self.link.clone(),
            rgb_link: self.rgb_link.clone(),
            commands_on_hid: self.commands_on_hid(),
            hint: Hint::default(),
            readers: Readers::default(),
            progress: Default::default(),
        }
    }

    /// Whether shell commands go as HID reports (Revo's route). Without it they go over
    /// extension-unit selector 7, where laser starts wedged the extension unit about one run in
    /// four, so the laser modes are not offered ([`crate::modes::pop4_modes_usb_for`]).
    pub fn commands_on_hid(&self) -> bool {
        self.hid.is_some()
    }

    /// A shell on this link: command blocks as HID reports when the HID interface is open, else
    /// on extension-unit selector 7; file reads through the extension unit's file channel.
    pub fn shell(&self) -> UsbShell<Arc<KsXu>> {
        let shell = UsbShell::new(self.xu.clone());
        match &self.hid {
            Some(h) => shell.with_commands(h.clone()),
            None => shell,
        }
    }

    /// Whether the colour camera was found.
    pub fn has_rgb(&self) -> bool {
        self.rgb_link.is_some()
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
        let started = Instant::now();
        let r = unsafe { self.ctl.0.KsProperty(&p.Property, std::mem::size_of::<KSP_NODE>() as u32, buf.as_mut_ptr().cast(), len as u32, &mut returned) };
        super::log_call_time(&format!("extension unit GET {selector} ({len} bytes)"), started);
        r.map_err(|e| io_err(&format!("extension unit GET {selector}"), e))?;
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
        let started = Instant::now();
        let _timed = CallTimer { what: format!("extension unit SET {selector} ({} bytes)", data.len()), started };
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

/// Logs the time of a blocking call when dropped ([`super::log_call_time`]), whichever way it ends.
struct CallTimer {
    what: String,
    started: Instant,
}

impl Drop for CallTimer {
    fn drop(&mut self) {
        super::log_call_time(&self.what, self.started);
    }
}

/// `GUID_DEVINTERFACE_HID`.
const HID_INTERFACE: GUID = GUID::from_u128(0x4D1E55B2_F16F_11CF_88CB_001111000030);
/// How long one HID report may take to go out (hidapi's `hid_write` in Revo's build waits 5 s).
const HID_WRITE_TIMEOUT: Duration = Duration::from_secs(5);

/// Every present HID device interface path. The list can grow between the size query and the
/// read (a HID device arriving, the scanner's own interfaces right after power-up): retried as
/// Microsoft documents.
fn hid_paths() -> io::Result<Vec<String>> {
    for _ in 0..5 {
        unsafe {
            let mut len = 0u32;
            let r = CM_Get_Device_Interface_List_SizeW(&mut len, &HID_INTERFACE, PCWSTR::null(), CM_GET_DEVICE_INTERFACE_LIST_PRESENT);
            if r != CR_SUCCESS {
                return Err(io_err("listing HID interfaces", format!("CONFIGRET {}", r.0)));
            }
            let mut buf = vec![0u16; len.max(1) as usize];
            let r = CM_Get_Device_Interface_ListW(&HID_INTERFACE, PCWSTR::null(), &mut buf, CM_GET_DEVICE_INTERFACE_LIST_PRESENT);
            if r == CR_BUFFER_SMALL {
                continue;
            }
            if r != CR_SUCCESS {
                return Err(io_err("listing HID interfaces", format!("CONFIGRET {}", r.0)));
            }
            return Ok(buf.split(|&c| c == 0).filter(|s| !s.is_empty()).map(String::from_utf16_lossy).collect());
        }
    }
    Err(io_err("listing HID interfaces", "the list kept changing"))
}

/// The scanner's HID interface (`MI_04`, interrupt OUT `0x01`), opened for Revo's `TRANS_CMD`
/// command reports ([`super::hid`]). Writes only: the reports ask for no response, and nothing
/// else is ever sent to this interface (no probing; `docs/architecture/usb-transport.md` §5).
pub struct HidCommands {
    handle: Shared<HANDLE>,
    /// Manual-reset event for the overlapped write.
    event: Shared<HANDLE>,
    /// Output report length, report id byte included (every report is padded to it).
    pub report_len: usize,
    /// One report at a time, like Revo's command lock.
    mu: std::sync::Mutex<()>,
}

impl HidCommands {
    /// Opens the HID interface of a verified POP 4's composite device `composite` (an instance id
    /// from [`composite_id`]; falls back to the only `2207:110C` HID interface only when
    /// `sole_device` is true, i.e. no other `2207:110C` camera is attached). Private so callers
    /// cannot bypass [`open`]'s identity check. Blocking.
    fn open(composite: Option<&str>, sole_device: bool) -> io::Result<HidCommands> {
        let candidates: Vec<String> = hid_paths()?.into_iter().filter(|p| p.to_ascii_lowercase().contains("vid_2207&pid_110c&mi_04")).collect();
        let path = match composite {
            Some(c) => candidates
                .iter()
                .find(|p| instance_id(p).and_then(|i| parent_id(&i)).and_then(|i| parent_id(&i)).is_some_and(|g| g.eq_ignore_ascii_case(c)))
                .cloned(),
            None if sole_device && candidates.len() == 1 => candidates.first().cloned(),
            None => None,
        }
        .ok_or_else(|| io::Error::new(io::ErrorKind::NotFound, format!("no HID interface of this scanner ({} 2207:110C HID interfaces present)", candidates.len())))?;
        let wide: Vec<u16> = path.encode_utf16().chain(std::iter::once(0)).collect();
        unsafe {
            let handle = CreateFileW(
                PCWSTR(wide.as_ptr()),
                GENERIC_READ.0 | GENERIC_WRITE.0,
                FILE_SHARE_READ | FILE_SHARE_WRITE,
                None,
                OPEN_EXISTING,
                FILE_FLAG_OVERLAPPED,
                None,
            )
            .map_err(|e| io_err("opening the HID interface", e))?;
            let close = |e: io::Error| {
                let _ = CloseHandle(handle);
                e
            };
            let mut pp = PHIDP_PREPARSED_DATA::default();
            if !HidD_GetPreparsedData(handle, &mut pp) {
                return Err(close(io_err("HID interface", "no report descriptor")));
            }
            let mut caps = HIDP_CAPS::default();
            let status = HidP_GetCaps(pp, &mut caps);
            let _ = HidD_FreePreparsedData(pp);
            if status != HIDP_STATUS_SUCCESS {
                return Err(close(io_err("HID interface", format!("HidP_GetCaps {:#x}", status.0))));
            }
            let report_len = caps.OutputReportByteLength as usize;
            // Room for the header and every block the shell sends (shorter than BLOCK, plus NUL).
            if report_len < hid::HEADER + BLOCK {
                return Err(close(io_err("HID interface", format!("output report of {report_len} bytes is too short for a command"))));
            }
            let event = CreateEventW(None, true, false, PCWSTR::null()).map_err(|e| close(io_err("HID write event", e)))?;
            Ok(HidCommands { handle: Shared(handle), event: Shared(event), report_len, mu: std::sync::Mutex::new(()) })
        }
    }
}

impl CommandSink for HidCommands {
    fn send(&self, cmd: &str) -> io::Result<()> {
        self.send_within(cmd, HID_WRITE_TIMEOUT)
    }

    fn send_within(&self, cmd: &str, limit: Duration) -> io::Result<()> {
        let limit = limit.min(HID_WRITE_TIMEOUT);
        let report = hid::trans_cmd_report(cmd, self.report_len)?;
        let _one = self.mu.lock().map_err(|_| io::Error::other("HID command mutex poisoned"))?;
        // Timed from here (after the lock): the write itself, including the wait for the device.
        let _timed = CallTimer { what: format!("HID WriteFile ({} bytes)", report.len()), started: Instant::now() };
        let (handle, event) = (self.handle.0, self.event.0);
        unsafe {
            ResetEvent(event).map_err(|e| io_err("HID write event", e))?;
            let mut ov = OVERLAPPED { hEvent: event, ..Default::default() };
            match WriteFile(handle, Some(&report), None, Some(&mut ov)) {
                Ok(()) => {}
                Err(e) if e.code() == ERROR_IO_PENDING.to_hresult() => {}
                Err(e) => return Err(io_err("HID write", e)),
            }
            if WaitForSingleObject(event, limit.as_millis() as u32) != WAIT_OBJECT_0 {
                // The report buffer must outlive the write: cancel it and wait until it has ended.
                let _ = CancelIoEx(handle, Some(&ov));
                let mut n = 0u32;
                let _ = GetOverlappedResult(handle, &ov, &mut n, true);
                return Err(io::Error::new(io::ErrorKind::TimedOut, format!("HID write not taken within {} ms", limit.as_millis())));
            }
            let mut n = 0u32;
            GetOverlappedResult(handle, &ov, &mut n, false).map_err(|e| io_err("HID write", e))?;
            if n as usize != report.len() {
                return Err(io_err("HID write", format!("{n} of {} bytes written", report.len())));
            }
        }
        Ok(())
    }

    fn route(&self) -> &'static str {
        "HID"
    }
}

impl Drop for HidCommands {
    fn drop(&mut self) {
        unsafe {
            let _ = CloseHandle(self.handle.0);
            let _ = CloseHandle(self.event.0);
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
    rgb_link: Option<String>,
    /// Shell commands go as HID reports (`UsbLink::commands_on_hid`); decides which modes open.
    commands_on_hid: bool,
    /// Why the depth camera could not be opened for the current stream, if it could not.
    hint: Hint,
    /// Reader threads still running (a stopped stream's reader ends up to a few seconds later).
    readers: Readers,
    /// Where a reopen before the first frame is reported.
    progress: std::sync::Mutex<scancraft_driver::Progress>,
}

/// A count of running reader threads that a stop can wait on.
#[derive(Clone, Default)]
struct Readers(Arc<(std::sync::Mutex<usize>, std::sync::Condvar)>);

impl Readers {
    /// Counts one reader until the returned guard is dropped (on its thread, when it ends) or the
    /// stop gives up on it ([`ReaderGuard::release`] through a clone).
    fn enter(&self) -> ReaderGuard {
        *self.0 .0.lock().unwrap() += 1;
        ReaderGuard { readers: self.clone(), counted: Arc::new(AtomicBool::new(true)) }
    }

    /// Waits until no reader runs, at most `limit`; `false` on timeout.
    fn wait_idle(&self, limit: Duration) -> bool {
        let (count, cv) = &*self.0;
        let guard = count.lock().unwrap();
        let (guard, _) = cv.wait_timeout_while(guard, limit, |n| *n > 0).unwrap();
        *guard == 0
    }
}

struct ReaderGuard {
    readers: Readers,
    /// Still counted; whoever clears it first (the thread ending, or the stop giving up on a
    /// read that never returns) takes the reader off the count.
    counted: Arc<AtomicBool>,
}

impl ReaderGuard {
    /// A handle for the stop: lets it take a reader it has given up on off the count, so later
    /// stops do not wait for a thread that may never end.
    fn handle(&self) -> ReaderGuard {
        ReaderGuard { readers: self.readers.clone(), counted: self.counted.clone() }
    }

    fn release(&self) {
        if self.counted.swap(false, Ordering::SeqCst) {
            let (count, cv) = &*self.readers.0;
            *count.lock().unwrap() -= 1;
            cv.notify_all();
        }
    }
}

impl Drop for ReaderGuard {
    fn drop(&mut self) {
        self.release();
    }
}

/// The no-frame hint, tagged with the stream it belongs to: a reader thread of an earlier stream
/// (still ending) must not overwrite the current stream's hint.
#[derive(Clone, Default)]
struct Hint(Arc<std::sync::Mutex<(u64, Option<String>)>>);

impl Hint {
    /// A new stream: clears the hint and returns the stream's generation.
    fn next(&self) -> u64 {
        let mut h = self.0.lock().unwrap();
        h.0 += 1;
        h.1 = None;
        h.0
    }

    /// Sets (or with `None` clears) the hint, only while `generation` is the current stream.
    fn set(&self, generation: u64, why: Option<String>) {
        let mut h = self.0.lock().unwrap();
        if h.0 == generation {
            h.1 = why;
        }
    }

    fn get(&self) -> Option<String> {
        self.0.lock().unwrap().1.clone()
    }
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
    /// The reader's count entry, released here only when the reader is left behind.
    reader: Option<ReaderGuard>,
}

const STOP_GRACE: Duration = Duration::from_millis(400);
/// Pause before a failed or stalled stream source is opened again.
const REOPEN_DELAY: Duration = Duration::from_millis(500);
/// A stream whose camera has sent no frame for this long is ended, whether its sources failed at
/// once or stayed silent: the scanner is unplugged, restarted or held by another program, and
/// reopening forever would only hide that (and, after a replug, stream from an unconfigured
/// scanner whose control channel is gone). Longer than the 20 s a stream start waits for its
/// first frame.
const GIVE_UP: Duration = Duration::from_secs(30);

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
        let reader = self.reader.take();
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
                        log::warn!("USB reader did not end after its source was shut down; leaving it behind");
                        // Off the count: later stops must not wait for a thread that may never end.
                        if let Some(r) = &reader {
                            r.release();
                        }
                    }
                }
            }
        });
    }
}

/// How one stream source ended.
enum Ended {
    Stopped,
    /// The watchdog stopped a source that sent nothing for [`READ_STALL`] (it has waited already).
    Stalled,
    /// A read failed at once (DSP reload after a format switch, another program on the camera, an
    /// unplugged device): the source is opened again only after [`REOPEN_DELAY`].
    Failed(String),
}

/// What a depth stream keeps across the sources it opens.
struct Session {
    format: UvcFormat,
    paused: Arc<AtomicBool>,
    first_packet: Arc<Notify>,
    recorder: Option<RawRecorder>,
    sink: FrameSender,
    last_touch: Instant,
    /// The stream's layout, for decoding the raw planes.
    spec: StreamSpec,
    hint: Hint,
    generation: u64,
    /// When the last frame (or the stream start) was.
    last_frame: Instant,
    /// When this stream start opened its first source.
    stream_start: Instant,
    /// Frames this stream start has received.
    frames: u64,
    /// Sources opened so far for this start.
    sources: u32,
    /// Sources the watchdog stopped for silence before this start's first frame.
    stalls_before_first: u32,
    /// `SCANCRAFT_USB_FIRST_FRAME_WAIT`: hold the watchdog until the first frame, this long.
    first_wait: Option<Duration>,
    /// The first-frame wait is over (its one reopen done): the reopened source is held until the
    /// start gives up ([`super::first_frame_hold`]).
    first_wait_spent: bool,
    progress: scancraft_driver::Progress,
}

impl Session {
    /// Opens a fresh source and reads it until the stream is stopped or no frame
    /// arrived for [`READ_STALL`]. A watchdog thread stops the source on a stall, because a
    /// synchronous read on a quiet camera never returns by itself.
    fn run(&mut self, link: &str, slot: &StreamSlot, stop: &AtomicBool) -> io::Result<Ended> {
        // Open times are logged for every source: at info for a reopen (the 2026-12-09/10 hangs
        // followed a reopen), at debug for the first.
        let reopen = self.sources > 0;
        self.sources += 1;
        let log_open = |what: &str, t: Instant| {
            if reopen {
                log::info!("USB depth stream reopen: {what} took {} ms", t.elapsed().as_millis());
            } else {
                log::debug!("USB depth stream: {what} took {} ms", t.elapsed().as_millis());
            }
        };
        let t = Instant::now();
        let source = UsbMedia::stream_source(link);
        log_open("MFCreateDeviceSource", t);
        let source = source?;
        let t = Instant::now();
        let reader = UsbMedia::reader(&source, self.format);
        log_open("source reader + SetCurrentMediaType", t);
        let reader = match reader {
            Ok(r) => r,
            Err(e) => {
                unsafe {
                    let _ = source.Shutdown();
                }
                return Err(e);
            }
        };
        *slot.lock().unwrap() = Some(Shared(source.clone()));
        self.hint.set(self.generation, None);
        log::info!("USB depth stream open: {} {}x{} (source {} of this start)", fourcc_name(self.format.fourcc), self.format.width, self.format.height, self.sources);

        let started = Instant::now();
        let last_ms = Arc::new(std::sync::atomic::AtomicU64::new(0));
        let got_frame = Arc::new(AtomicBool::new(false));
        let (stalled, finished) = (Arc::new(AtomicBool::new(false)), Arc::new(AtomicBool::new(false)));
        // SCANCRAFT_USB_FIRST_FRAME_WAIT: before this start's first frame the watchdog waits until
        // this moment instead of READ_STALL: the wait (one reopen after it), then, on the reopened
        // source, until after the start itself has given up (no second stop and reopen).
        let reopened = self.first_wait_spent;
        let hold_until = (self.frames == 0)
            .then_some(self.first_wait)
            .flatten()
            .map(|w| self.stream_start + super::first_frame_hold(w, started.saturating_duration_since(self.stream_start), reopened, READ_STALL));
        let watchdog = {
            let (last_ms, stalled, finished, source, got_frame) = (last_ms.clone(), stalled.clone(), finished.clone(), Shared(source.clone()), got_frame.clone());
            std::thread::spawn(move || {
                let source = source;
                while !finished.load(Ordering::SeqCst) {
                    std::thread::sleep(Duration::from_millis(250));
                    let quiet = started.elapsed().saturating_sub(Duration::from_millis(last_ms.load(Ordering::SeqCst)));
                    let silent = match hold_until {
                        Some(until) if !got_frame.load(Ordering::SeqCst) => Instant::now() > until,
                        _ => quiet > READ_STALL,
                    };
                    if silent && !finished.load(Ordering::SeqCst) {
                        if hold_until.is_some() && !got_frame.load(Ordering::SeqCst) {
                            if reopened {
                                log::warn!("USB depth stream: no first frame after the SCANCRAFT_USB_FIRST_FRAME_WAIT reopen either, and the start did not stop the stream; stopping the camera");
                            } else {
                                log::warn!("USB depth stream: no first frame within SCANCRAFT_USB_FIRST_FRAME_WAIT, opening the camera once more");
                            }
                        } else {
                            log::warn!("USB depth stream: no frame for {} s, opening the camera again", READ_STALL.as_secs());
                        }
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
            // Every arm comes back here: a read after the watchdog's Stop may return an empty
            // sample (or even a late frame) instead of an error, and the watchdog has ended.
            if stalled.load(Ordering::SeqCst) {
                break Ended::Stalled;
            }
            match read_frame(&reader) {
                Ok(None) => {}
                Ok(Some(frame)) => {
                    last_ms.store(started.elapsed().as_millis() as u64, Ordering::SeqCst);
                    got_frame.store(true, Ordering::SeqCst);
                    self.last_frame = Instant::now();
                    if self.frames == 0 {
                        // P2 of the 2026-12-11 plan: open -> first frame, and whether the
                        // watchdog had stopped a silent source before it.
                        log::info!(
                            "USB depth stream: first frame {} ms after the start's first open, {} ms after this source opened; source {} of this start, {} watchdog stop(s) before it",
                            self.stream_start.elapsed().as_millis(),
                            started.elapsed().as_millis(),
                            self.sources,
                            self.stalls_before_first
                        );
                    }
                    self.frames += 1;
                    if self.last_touch.elapsed() > Duration::from_secs(60) {
                        crate::scanner_lock::touch();
                        self.last_touch = Instant::now();
                    }
                    self.first_packet.notify_one();
                    // The button field of every frame, paused or not (the in-band header heads
                    // the first plane of every USB layout).
                    self.sink.observe_key(crate::media::parse_header(&frame).as_ref());
                    if self.paused.load(Ordering::Relaxed) {
                        continue;
                    }
                    if let Some(rec) = self.recorder.as_ref() {
                        rec.push(wire_record(&stored_packet(&frame)));
                    }
                    match decode_uvc(&self.spec, &frame) {
                        Ok(decoded) => {
                            if !self.sink.put(decoded) {
                                // Nobody takes the frames any more, but the stream may not be
                                // cut: it is read on until its stop.
                                self.recorder = None;
                                self.paused.store(true, Ordering::SeqCst);
                                self.sink.abandoned();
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
                    break Ended::Failed(e);
                }
            }
        };
        finished.store(true, Ordering::SeqCst);
        let _ = watchdog.join();
        if matches!(ended, Ended::Stalled) && self.frames == 0 {
            self.stalls_before_first += 1;
            if hold_until.is_some() {
                // The one reopen after the first-frame wait: its source is held until the start
                // gives up, and the default watchdog applies after the first frame.
                self.first_wait_spent = true;
            }
        }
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
    fn reader(source: &IMFMediaSource, format: UvcFormat) -> io::Result<IMFSourceReader> {
        let UvcFormat { fourcc, width, height } = format;
        ensure_com();
        unsafe {
            let reader = MFCreateSourceReaderFromMediaSource(source, None).map_err(|e| io_err("MFCreateSourceReaderFromMediaSource", e))?;
            let stream = MF_SOURCE_READER_FIRST_VIDEO_STREAM.0 as u32;
            let (mut types, mut natives) = (Vec::new(), Vec::new());
            for i in 0.. {
                let Ok(mt) = reader.GetNativeMediaType(stream, i) else { break };
                let sub = mt.GetGUID(&MF_MT_SUBTYPE).map(|g| g.data1).unwrap_or(0);
                let wh = mt.GetUINT64(&MF_MT_FRAME_SIZE).unwrap_or(0);
                // MF_MT_FRAME_RATE packs numerator (high 32 bits) / denominator (low 32 bits).
                let rate = mt.GetUINT64(&MF_MT_FRAME_RATE).unwrap_or(0);
                let fps = match rate as u32 {
                    0 => 0.0,
                    den => (rate >> 32) as f32 / den as f32,
                };
                natives.push(super::frames::NativeType { fourcc: sub, width: (wh >> 32) as u32, height: wh as u32, fps });
                types.push(mt);
            }
            let Some(i) = super::frames::pick_native_type(&natives, format) else {
                return Err(io_err("depth camera", format!("offers no {} {width}x{height} format", fourcc_name(fourcc))));
            };
            log::info!("USB depth camera: {} {width}x{height}, native type {i} at a nominal {:.1} fps", fourcc_name(fourcc), natives[i].fps);
            reader.SetCurrentMediaType(stream, None, &types[i]).map_err(|e| io_err("SetCurrentMediaType", e))?;
            Ok(reader)
        }
    }
}

/// Why this link does not open a stream of `layout`: the capability table decides
/// ([`crate::modes::usb_refusal_for`], from `pop4_modes_usb_for`, which depends on the command
/// route); `experimental` (the `SCANCRAFT_EXPERIMENTAL_MODES` switch, as in `start_scan`) opens
/// every layout it knows.
fn refused_over_usb(layout: FrameLayout, commands_on_hid: bool, experimental: bool) -> Option<String> {
    if experimental {
        return None;
    }
    crate::modes::usb_refusal_for(layout, commands_on_hid)
}

/// `MJPG` (the colour camera's JPEG format).
const FOURCC_MJPG: u32 = u32::from_le_bytes(*b"MJPG");

/// A subtype's four characters for messages (`Y16 `, `YUY2`).
fn fourcc_name(fourcc: u32) -> String {
    String::from_utf8_lossy(&fourcc.to_le_bytes()).trim().to_string()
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
        if let Some(why) = refused_over_usb(spec.layout, self.commands_on_hid, crate::modes::experimental_modes()) {
            return Err(why);
        }
        match uvc_format(spec) {
            Some(_) => Ok(()),
            None => Err(format!("this mode's stream ({:?}, {}x{}) does not run over USB yet; connect over Wi-Fi", spec.layout, spec.width, spec.height)),
        }
    }

    fn open_depth(&self, spec: StreamSpec, paused: Arc<AtomicBool>, first_packet: Arc<Notify>, recorder: Option<RawRecorder>, sink: FrameSender) -> JoinHandle<()> {
        let stop = Arc::new(AtomicBool::new(false));
        let (done_tx, done_rx) = std::sync::mpsc::channel();
        let link = self.link.clone();
        let hint = self.hint.clone();
        let generation = hint.next();
        let progress = self.progress.lock().map(|p| p.clone()).unwrap_or_default();
        let slot: StreamSlot = Arc::default();
        let thread_slot = slot.clone();
        let thread_stop = stop.clone();
        // Counted before the thread starts, so a stop right after this call already waits for it.
        let reader = self.readers.enter();
        let stop_reader = reader.handle();
        std::thread::spawn(move || {
            let _reader = reader;
            let _done = done_tx;
            let Some(format) = uvc_format(&spec) else {
                log::error!("USB: no UVC format for {spec:?}");
                return;
            };
            let first_wait = super::first_frame_wait();
            if let Some(w) = first_wait {
                log::info!("SCANCRAFT_USB_FIRST_FRAME_WAIT: no watchdog reopen before the first frame for {:.1} s, then one", w.as_secs_f64());
            }
            // With the first-frame wait the stream ends once the reopened source's hold is over
            // (the start has given up by then, so its stop normally comes first).
            let give_up = first_wait.map_or(GIVE_UP, |w| GIVE_UP.max(super::first_frame_timeout(Some(w)) + READ_STALL));
            let mut session = Session {
                format,
                paused,
                first_packet,
                recorder,
                sink,
                last_touch: Instant::now(),
                spec: spec.clone(),
                hint: hint.clone(),
                generation,
                last_frame: Instant::now(),
                stream_start: Instant::now(),
                frames: 0,
                sources: 0,
                stalls_before_first: 0,
                first_wait,
                first_wait_spent: false,
                progress,
            };
            // Like the Wi-Fi task's reconnect loop: a source that cannot be opened, fails at once
            // or sends nothing for READ_STALL is replaced by a fresh one until the stream is
            // stopped, or until nothing has worked for GIVE_UP (then the stream ends, and the
            // app reports that the scanner stopped sending frames).
            while !thread_stop.load(Ordering::SeqCst) {
                let failure = match session.run(&link, &thread_slot, &thread_stop) {
                    Ok(Ended::Stopped) => break,
                    // The watchdog has waited READ_STALL already: reopen at once.
                    Ok(Ended::Stalled) => {
                        if session.frames == 0 {
                            session.progress.report(scancraft_driver::StartStage::ReopeningStream);
                        }
                        None
                    }
                    Ok(Ended::Failed(e)) => Some(e),
                    Err(e) => Some(e.to_string()),
                };
                // Silent sources (stalls) count as well as failing ones.
                if session.last_frame.elapsed() > give_up {
                    let why = format!("no frame for {} s; ending the stream (scanner unplugged, restarted or used by another program?)", give_up.as_secs());
                    log::error!("USB depth stream: {why}");
                    hint.set(generation, Some(why));
                    break;
                }
                if let Some(e) = failure {
                    log::warn!("USB depth stream: {e}");
                    hint.set(generation, Some(e));
                    // Sleep in small steps so a stop is not held up.
                    let until = Instant::now() + REOPEN_DELAY;
                    while Instant::now() < until && !thread_stop.load(Ordering::SeqCst) {
                        std::thread::sleep(Duration::from_millis(50));
                    }
                }
            }
            log::info!("USB depth stream closed");
        });
        let guard = StopGuard { stop: Some(stop), slot, done: Some(done_rx), reader: Some(stop_reader) };
        // The guard is owned by the task's future, so aborting the task (even before its first
        // poll) drops it and ends the stream.
        tokio::spawn(async move {
            let _guard = guard;
            std::future::pending::<()>().await
        })
    }

    fn no_frame_hint(&self) -> Option<String> {
        self.hint.get()
    }

    fn set_progress(&self, progress: scancraft_driver::Progress) {
        if let Ok(mut p) = self.progress.lock() {
            *p = progress;
        }
    }

    fn wait_idle(&self, limit: Duration) -> bool {
        self.readers.wait_idle(limit)
    }

    /// The colour camera at MJPG 1280x1024, opened after the depth stream (alone it sends
    /// nothing). Each sample is the Wi-Fi packet: a JPEG followed by the u32 device time stamp
    /// (live 2026-12-04), so it goes through the Wi-Fi decoder; the first ones are logged.
    fn open_color(&self, camera: Option<Arc<ColorCamera>>, sync: Arc<crate::color_stream::ColorSync>, paused: Arc<AtomicBool>, recorder: Option<RawRecorder>) -> JoinHandle<()> {
        let Some(link) = self.rgb_link.clone() else {
            log::warn!("USB: no colour camera found on this scanner");
            return tokio::spawn(async {});
        };
        let stop = Arc::new(AtomicBool::new(false));
        let (done_tx, done_rx) = std::sync::mpsc::channel();
        let slot: StreamSlot = Arc::default();
        let (thread_slot, thread_stop) = (slot.clone(), stop.clone());
        let reader_count = self.readers.enter();
        let stop_reader = reader_count.handle();
        std::thread::spawn(move || {
            let _reader = reader_count;
            let _done = done_tx;
            let format = UvcFormat { fourcc: FOURCC_MJPG, width: crate::color_stream::WIDTH, height: crate::color_stream::HEIGHT };
            let source = match UsbMedia::stream_source(&link) {
                Ok(s) => s,
                Err(e) => return log::warn!("USB colour camera: {e}"),
            };
            let reader = match UsbMedia::reader(&source, format) {
                Ok(r) => r,
                Err(e) => {
                    unsafe {
                        let _ = source.Shutdown();
                    }
                    return log::warn!("USB colour camera: {e}");
                }
            };
            *thread_slot.lock().unwrap() = Some(Shared(source.clone()));
            log::info!("USB colour stream open: MJPG {}x{}", format.width, format.height);
            let (mut n, mut described, mut decode_errors) = (0u64, 0, 0u32);
            while !thread_stop.load(Ordering::SeqCst) {
                match read_frame(&reader) {
                    Ok(None) => {}
                    Ok(Some(sample)) => {
                        n += 1;
                        if described < 3 {
                            described += 1;
                            let eoi = sample.windows(2).rposition(|w| w == [0xff, 0xd9]);
                            log::debug!(
                                "USB colour sample {n}: {} bytes, starts {:02x?}, JPEG end at {:?}, last 8 {:02x?}",
                                sample.len(),
                                &sample[..sample.len().min(4)],
                                eoi,
                                &sample[sample.len().saturating_sub(8)..]
                            );
                        }
                        if paused.load(Ordering::Relaxed) {
                            continue;
                        }
                        if let Some(rec) = recorder.as_ref() {
                            rec.push(wire_record(&sample));
                        }
                        match crate::color_stream::decode_packet(&sample, camera.as_ref()) {
                            Ok(frame) => sync.push(frame),
                            Err(e) => {
                                decode_errors += 1;
                                if decode_errors <= 3 {
                                    log::warn!("USB colour frame {n}: {e}");
                                }
                            }
                        }
                    }
                    Err(e) => {
                        if !thread_stop.load(Ordering::SeqCst) {
                            log::warn!("USB colour stream: {e}");
                        }
                        break;
                    }
                }
            }
            drop(reader);
            *thread_slot.lock().unwrap() = None;
            unsafe {
                let _ = source.Shutdown();
            }
            log::info!("USB colour stream closed after {n} samples ({decode_errors} not decoded)");
        });
        let guard = StopGuard { stop: Some(stop), slot, done: Some(done_rx), reader: Some(stop_reader) };
        tokio::spawn(async move {
            let _guard = guard;
            std::future::pending::<()>().await
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_stop_waits_for_the_reader_threads() {
        let readers = Readers::default();
        assert!(readers.wait_idle(Duration::ZERO), "idle with no reader");
        let guard = readers.enter();
        assert!(!readers.wait_idle(Duration::from_millis(20)), "a running reader holds the wait");
        let t = std::thread::spawn(move || {
            std::thread::sleep(Duration::from_millis(50));
            drop(guard);
        });
        assert!(readers.wait_idle(Duration::from_secs(5)), "the wait ends when the reader does");
        t.join().unwrap();

        // A reader the stop gave up on leaves the count once, even if its thread never ends.
        let stuck = readers.enter();
        let handle = stuck.handle();
        handle.release();
        assert!(readers.wait_idle(Duration::ZERO), "released by the stop");
        drop(stuck);
        drop(handle);
        assert!(readers.wait_idle(Duration::ZERO), "and not taken off twice");
        let other = readers.enter();
        assert!(!readers.wait_idle(Duration::ZERO), "the count is still right afterwards");
        drop(other);
    }

    /// The laser streams open over USB without a test switch now (the capability table offers
    /// Cross / Single Line); VCSEL's slot pairs only with the experimental switch.
    #[test]
    fn the_transport_opens_what_the_capability_table_offers() {
        for layout in [FrameLayout::DepthIrPair, FrameLayout::StripeSpeckle, FrameLayout::JpegIrPair, FrameLayout::DotsAndLines] {
            assert_eq!(refused_over_usb(layout, true, false), None, "{layout:?} runs over USB");
        }
        assert!(refused_over_usb(FrameLayout::IrSlotPairs, true, false).is_some(), "VCSEL is not offered over USB");
        assert_eq!(refused_over_usb(FrameLayout::IrSlotPairs, true, true), None, "the experimental switch opens VCSEL for live checks");
    }

    /// Without the HID command route the laser streams are refused, the others still open, and
    /// the experimental switch is the explicit opt-in.
    #[test]
    fn without_the_hid_route_the_transport_refuses_the_laser_streams() {
        for layout in [FrameLayout::JpegIrPair, FrameLayout::DotsAndLines] {
            assert!(refused_over_usb(layout, false, false).is_some(), "{layout:?} without HID");
            assert_eq!(refused_over_usb(layout, false, true), None, "{layout:?} with the experimental switch");
        }
        for layout in [FrameLayout::DepthIrPair, FrameLayout::StripeSpeckle] {
            assert_eq!(refused_over_usb(layout, false, false), None, "{layout:?} without HID");
        }
    }

    #[test]
    fn stored_hybrid_and_laser_packets_replay_through_the_wifi_decoder() {
        // USB recordings hold raw planes; the decoder must not take them for JPEG.
        for (layout, w, h) in [(FrameLayout::StripeSpeckle, 640usize, 512usize), (FrameLayout::JpegIrPair, 1280, 1024), (FrameLayout::DotsAndLines, 1280, 1024)] {
            let mut frame = vec![0u8; w * h * layout.bytes_per_pixel()];
            for (i, b) in frame.iter_mut().enumerate() {
                *b = (i % 13) as u8 + 1;
            }
            let spec = StreamSpec { output_fmt: 0, display_type: 0, width: w as u32, height: h as u32, media_query: String::new(), layout };
            let live = decode_uvc(&spec, &frame).unwrap();
            // As the recorder writes it: magic, length, stored packet; the parser must take it back.
            let packet = stored_packet(&frame);
            let mut wire = crate::media::PACKET_MAGIC.to_vec();
            wire.extend_from_slice(&(packet.len() as u32).to_le_bytes());
            wire.extend_from_slice(&packet);
            let mut parser = crate::media::PacketParser::default();
            parser.push(&wire);
            assert_eq!(parser.next_packet().as_deref(), Some(packet.as_slice()), "{layout:?}: the recorded packet is not parsed back");
            let replayed = crate::media::FrameDecoder::new(layout, w as u32, h as u32).decode(&packet).unwrap();
            assert_eq!(replayed.ir_left.data, live.ir_left.data, "{layout:?}");
            assert_eq!(replayed.ir_right.data, live.ir_right.data, "{layout:?}");
            assert_eq!(replayed.extra_planes.len(), live.extra_planes.len(), "{layout:?}");
        }
    }

    #[test]
    fn a_hint_of_an_earlier_stream_is_ignored() {
        let hint = Hint::default();
        let first = hint.next();
        let second = hint.next();
        hint.set(first, Some("old".into()));
        assert_eq!(hint.get(), None, "a late write of the first stream's thread is dropped");
        hint.set(second, Some("camera busy".into()));
        assert_eq!(hint.get().as_deref(), Some("camera busy"));
        hint.set(second, None);
        assert_eq!(hint.get(), None, "a successful open clears it");
    }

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
        let live = super::super::frames::depth_frame_from_uvc(640, 1024, &frame).unwrap();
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
