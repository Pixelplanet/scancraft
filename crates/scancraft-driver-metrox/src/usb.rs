//! The USB link on Linux: libusb (through `rusb`) on usbfs, the way Sirgio Datum's
//! `metrox_cap.c` drives the scanner.
//!
//! - Interfaces: 0 = depth VideoControl (camera terminal 1, processing unit 2, extension unit 4),
//!   1 = depth VideoStreaming with the isochronous IN endpoint `0x82` (SuperSpeed, 1024 x burst 10
//!   x mult 3 = 30720 bytes per service interval). Both are claimed; `uvcvideo` is detached for the
//!   session and re-attached by libusb when the handle closes.
//! - Stream: UVC probe/commit (Y16 = format 2, frame index = mode, 5 fps), then
//!   `SET_INTERFACE(1, alt 1)`. No vendor command is needed; the first frame arrives 7-9 s later.
//!   Stop: cancel the transfers, wait for them, `SET_INTERFACE(1, alt 0)`.
//! - Why not the kernel's `uvcvideo` + V4L2: on some xHCI controllers every isochronous TD of this
//!   endpoint fails ("not part of TD") and no frame is delivered. Here the transfer ring is ours,
//!   and when callbacks stop for 80 ms the ring is cancelled and resubmitted (the stall
//!   workaround from `metrox_cap.c`).
//! - Controls: only standard UVC GET/SET on the depth function (exposure, gain, auto-exposure
//!   mode set to manual), and on extension unit 4 the read-only file channel (selectors 1/2), the
//!   depth-unit query (selector 14) and a firmware string read (selector 6, GET only). Nothing
//!   else is ever written; the HID interface (4) is not touched.
//!
//! Permissions: the user needs access to the usbfs node (`capture/60-metrox.rules` in Sirgio
//! Datum: `SUBSYSTEM=="usb", ATTRS{idVendor}=="2207", ATTRS{idProduct}=="110c", MODE="0660",
//! TAG+="uaccess"`).

use crate::frame::StreamMode;
use crate::link::{Control, ControlRange, LinkInfo, MetroxLink, RawFrame};
use crate::uvc::{self, PayloadAssembler};
use rusb::ffi;
use rusb::{Context, DeviceHandle, UsbContext};
use std::collections::VecDeque;
use std::io;
use std::os::raw::c_void;
use std::time::{Duration, Instant};

const VC_IF: u8 = 0;
const VS_IF: u8 = 1;
const EP_IN: u8 = 0x82;
/// `wBytesPerInterval` of endpoint 0x82 (1024 x burst 10 x mult 3).
const PACKET_LEN: usize = 30720;
const PACKETS_PER_TRANSFER: usize = 2;
const TRANSFERS: usize = 64;
const STALL: Duration = Duration::from_millis(80);
const CTRL_TIMEOUT: Duration = Duration::from_millis(1000);

const UNIT_CT: u8 = 1;
const UNIT_PU: u8 = 2;
const UNIT_XU: u8 = 4;
const SET_CUR: u8 = 0x01;
const GET_CUR: u8 = 0x81;
const GET_MIN: u8 = 0x82;
const GET_MAX: u8 = 0x83;
const GET_LEN: u8 = 0x85;

/// Upper bound for one file read through the extension unit.
const FILE_CAP: usize = 64 << 20;

fn ioerr(e: rusb::Error) -> io::Error {
    let kind = match e {
        rusb::Error::Access => io::ErrorKind::PermissionDenied,
        rusb::Error::NoDevice | rusb::Error::NotFound => io::ErrorKind::NotFound,
        rusb::Error::Busy => io::ErrorKind::ResourceBusy,
        rusb::Error::Timeout => io::ErrorKind::TimedOut,
        rusb::Error::InvalidParam => io::ErrorKind::InvalidInput,
        _ => io::ErrorKind::Other,
    };
    io::Error::new(kind, e.to_string())
}

/// A MetroX found on the bus (nothing claimed, nothing streamed).
#[derive(Debug, Clone)]
pub struct UsbScanner {
    pub bus: u8,
    pub address: u8,
    /// The USB serial, when the device could be opened to read it (needs usbfs access).
    pub serial: Option<String>,
}

/// Is this 2207:110C device a MetroX (and not a POP 4)? Decided from the Y16 frame sizes in the
/// depth VideoStreaming interface's descriptors; reading descriptors opens nothing.
fn is_metrox(device: &rusb::Device<Context>) -> bool {
    let Ok(config) = device.active_config_descriptor() else { return false };
    config
        .interfaces()
        .flat_map(|i| i.descriptors())
        .filter(|d| d.interface_number() == VS_IF && d.setting_number() == 0)
        .any(|d| uvc::find_y16_format(d.extra()).is_some_and(|f| uvc::is_metrox_y16(&f)))
}

/// Every MetroX on the bus.
pub fn list() -> io::Result<Vec<UsbScanner>> {
    let ctx = Context::new().map_err(ioerr)?;
    let mut out = Vec::new();
    for device in ctx.devices().map_err(ioerr)?.iter() {
        let Ok(desc) = device.device_descriptor() else { continue };
        if (desc.vendor_id(), desc.product_id()) != (crate::VID, crate::PID) || !is_metrox(&device) {
            continue;
        }
        // Reading the serial string descriptor is a standard GET_DESCRIPTOR; nothing is claimed.
        let serial = device.open().ok().and_then(|h| h.read_serial_number_string_ascii(&desc).ok());
        out.push(UsbScanner { bus: device.bus_number(), address: device.address(), serial });
    }
    Ok(out)
}

/// Completed frames and transfer bookkeeping, written by the libusb callback. The callback only
/// runs inside `handle_events` on the thread that owns the link, so plain mutation is enough.
struct StreamState {
    assembler: PayloadAssembler,
    frames: VecDeque<RawFrame>,
    epoch: Instant,
    last_time_ms: u64,
    last_callback: Option<Instant>,
    in_flight: usize,
    stopping: bool,
    no_device: bool,
    errors: u64,
}

struct Transfer(*mut ffi::libusb_transfer);

/// One opened MetroX.
pub struct UsbLink {
    ctx: Context,
    handle: DeviceHandle<Context>,
    info: LinkInfo,
    state: Box<StreamState>,
    transfers: Vec<Transfer>,
    buffers: Vec<Vec<u8>>,
    streaming: bool,
}

// The raw transfer pointers are only touched by the thread that owns the link.
unsafe impl Send for UsbLink {}

extern "system" fn transfer_done(t: *mut ffi::libusb_transfer) {
    unsafe {
        let state = &mut *((*t).user_data as *mut StreamState);
        state.last_callback = Some(Instant::now());
        let status = (*t).status;
        if status == ffi::constants::LIBUSB_TRANSFER_COMPLETED {
            let n = (*t).num_iso_packets as usize;
            let descs = (*t).iso_packet_desc.as_ptr();
            for i in 0..n {
                let d = &*descs.add(i);
                if d.status != ffi::constants::LIBUSB_TRANSFER_COMPLETED {
                    state.errors += 1;
                    continue;
                }
                if d.actual_length == 0 {
                    continue;
                }
                // Packets sit at fixed offsets: every packet has the same `length`.
                let p = std::slice::from_raw_parts((*t).buffer.add(i * PACKET_LEN), d.actual_length as usize);
                for bytes in state.assembler.push(p) {
                    let mut ms = state.epoch.elapsed().as_millis() as u64;
                    if ms <= state.last_time_ms {
                        ms = state.last_time_ms + 1;
                    }
                    state.last_time_ms = ms;
                    state.frames.push_back(RawFrame { bytes, host_time_ms: ms });
                    while state.frames.len() > 4 {
                        state.frames.pop_front(); // a slow reader gets the newest frames
                    }
                }
            }
        } else if status == ffi::constants::LIBUSB_TRANSFER_NO_DEVICE {
            state.no_device = true;
        }
        if !state.stopping && !state.no_device && ffi::libusb_submit_transfer(t) == 0 {
            return;
        }
        state.in_flight -= 1;
    }
}

impl UsbLink {
    /// Opens the MetroX with this USB serial (the first one when `None`) and claims the depth
    /// function's interfaces 0 and 1.
    pub fn open(serial: Option<&str>) -> io::Result<UsbLink> {
        let ctx = Context::new().map_err(ioerr)?;
        let mut chosen = None;
        let mut denied = false;
        for device in ctx.devices().map_err(ioerr)?.iter() {
            let Ok(desc) = device.device_descriptor() else { continue };
            if (desc.vendor_id(), desc.product_id()) != (crate::VID, crate::PID) || !is_metrox(&device) {
                continue;
            }
            let handle = match device.open() {
                Ok(h) => h,
                Err(rusb::Error::Access) => {
                    denied = true;
                    continue;
                }
                Err(e) => return Err(ioerr(e)),
            };
            let sn = handle.read_serial_number_string_ascii(&desc).ok();
            if serial.is_none_or(|s| sn.as_deref().is_some_and(|x| x.eq_ignore_ascii_case(s))) {
                chosen = Some((device, handle, sn));
                break;
            }
        }
        let Some((device, handle, sn)) = chosen else {
            return Err(if denied {
                io::Error::new(
                    io::ErrorKind::PermissionDenied,
                    "a MetroX is plugged in but this user cannot open it: install the udev rule (README.md, Linux)",
                )
            } else {
                io::Error::new(io::ErrorKind::NotFound, "no Revopoint MetroX (2207:110C with the MetroX's Y16 modes) on USB")
            });
        };
        handle.set_auto_detach_kernel_driver(true).map_err(ioerr)?;
        handle.claim_interface(VC_IF).map_err(ioerr)?;
        handle.claim_interface(VS_IF).map_err(ioerr)?;
        let speed = device.speed();
        if !matches!(speed, rusb::Speed::Super | rusb::Speed::SuperPlus) {
            log::warn!("MetroX is on a {speed:?} USB port: it needs SuperSpeed (USB 3) for the depth stream");
        }
        let ports = device.port_numbers().unwrap_or_default();
        let mut link = UsbLink {
            ctx,
            handle,
            info: LinkInfo {
                description: format!(
                    "USB 2207:110C bus {} port {}",
                    device.bus_number(),
                    ports.iter().map(|p| p.to_string()).collect::<Vec<_>>().join(".")
                ),
                serial: sn,
                firmware: None,
            },
            state: Box::new(StreamState {
                assembler: PayloadAssembler::new(0),
                frames: VecDeque::new(),
                epoch: Instant::now(),
                last_time_ms: 0,
                last_callback: None,
                in_flight: 0,
                stopping: false,
                no_device: false,
                errors: 0,
            }),
            transfers: Vec::new(),
            buffers: Vec::new(),
            streaming: false,
        };
        link.info.firmware = link.read_firmware();
        Ok(link)
    }

    fn get(&self, req: u8, unit: u8, selector: u8, buf: &mut [u8]) -> io::Result<usize> {
        self.handle
            .read_control(0xA1, req, (selector as u16) << 8, (unit as u16) << 8 | VC_IF as u16, buf, CTRL_TIMEOUT)
            .map_err(ioerr)
    }

    fn set(&self, unit: u8, selector: u8, buf: &[u8]) -> io::Result<()> {
        let n = self
            .handle
            .write_control(0x21, SET_CUR, (selector as u16) << 8, (unit as u16) << 8 | VC_IF as u16, buf, CTRL_TIMEOUT)
            .map_err(ioerr)?;
        if n != buf.len() {
            return Err(io::Error::other(format!("short control write ({n} of {})", buf.len())));
        }
        Ok(())
    }

    fn xu_len(&self, selector: u8) -> io::Result<usize> {
        let mut b = [0u8; 2];
        if self.get(GET_LEN, UNIT_XU, selector, &mut b)? != 2 {
            return Err(io::Error::other(format!("extension unit selector {selector}: bad GET_LEN")));
        }
        Ok(u16::from_le_bytes(b) as usize)
    }

    /// Extension unit selector 6: a firmware string (GET only). `None` if it does not answer.
    fn read_firmware(&self) -> Option<String> {
        let n = self.xu_len(6).ok().filter(|&n| (1..=64).contains(&n))?;
        let mut b = vec![0u8; n];
        let got = self.get(GET_CUR, UNIT_XU, 6, &mut b).ok()?;
        let s: String = b[..got].iter().take_while(|&&c| c != 0).map(|&c| c as char).collect();
        let s = s.trim().to_string();
        (!s.is_empty() && s.chars().all(|c| c.is_ascii_graphic() || c == ' ')).then_some(s)
    }

    fn ctl(control: Control) -> (u8, u8, usize) {
        match control {
            Control::ExposureUs => (UNIT_CT, 4, 4),
            Control::Gain => (UNIT_PU, 4, 2),
        }
    }

    fn get_u32(&self, req: u8, unit: u8, selector: u8, len: usize) -> io::Result<u32> {
        let mut b = [0u8; 4];
        let n = self.get(req, unit, selector, &mut b[..len])?;
        if n != len {
            return Err(io::Error::other(format!("control {unit}/{selector}: {n} of {len} bytes")));
        }
        Ok(u32::from_le_bytes(b))
    }

    fn free_transfers(&mut self) {
        if self.state.in_flight == 0 {
            for t in self.transfers.drain(..) {
                unsafe { ffi::libusb_free_transfer(t.0) };
            }
            self.buffers.clear();
        } else {
            // Never free memory libusb may still write into: leak it instead (only after a
            // device that stopped answering cancels).
            log::warn!("MetroX: {} transfers did not finish cancelling; leaking them", self.state.in_flight);
            std::mem::forget(std::mem::take(&mut self.transfers));
            std::mem::forget(std::mem::take(&mut self.buffers));
        }
    }

    fn cancel_all(&mut self) {
        for t in &self.transfers {
            unsafe { ffi::libusb_cancel_transfer(t.0) };
        }
    }
}

impl MetroxLink for UsbLink {
    fn info(&self) -> LinkInfo {
        self.info.clone()
    }

    fn read_file(&mut self, path: &str) -> io::Result<Vec<u8>> {
        if self.streaming {
            return Err(io::Error::new(io::ErrorKind::ResourceBusy, "file reads only while not streaming"));
        }
        let n1 = self.xu_len(1)?;
        let n2 = self.xu_len(2)?;
        if n1 > 64 || !(8..=64).contains(&n2) || path.len() + 2 > n1 || path.as_bytes().contains(&0) {
            return Err(io::Error::other(format!("file channel: unexpected sizes {n1}/{n2}")));
        }
        let mut open = vec![0u8; n1];
        open[0] = 1;
        open[1..1 + path.len()].copy_from_slice(path.as_bytes());
        self.set(UNIT_XU, 1, &open)?;
        let mut data = Vec::new();
        let result = (|| -> io::Result<()> {
            let mut b = vec![0u8; n2];
            loop {
                b.fill(0);
                if self.get(GET_CUR, UNIT_XU, 2, &mut b)? != n2 {
                    return Err(io::Error::other("file channel: short read"));
                }
                let n = u32::from_le_bytes(b[..4].try_into().unwrap()) as usize;
                if n == 0 || n > n2 - 4 {
                    return Ok(());
                }
                data.extend_from_slice(&b[4..4 + n]);
                if data.len() > FILE_CAP {
                    return Err(io::Error::other("file channel: file larger than 64 MB"));
                }
            }
        })();
        // Always close the channel, also after an error.
        let _ = self.set(UNIT_XU, 1, &vec![0u8; n1]);
        result?;
        if data.is_empty() {
            return Err(io::Error::new(io::ErrorKind::NotFound, format!("{path}: empty or not on the scanner")));
        }
        Ok(data)
    }

    /// Extension unit selector 14 answers vendor property queries: SET the property id (0x918 =
    /// depth unit), GET the value.
    fn depth_units_per_mm(&mut self) -> io::Result<u32> {
        let n = self.xu_len(14)?;
        if !(4..=64).contains(&n) {
            return Err(io::Error::other(format!("depth unit: selector 14 length {n}")));
        }
        let mut b = vec![0u8; n];
        b[0] = 0x18;
        b[1] = 0x09;
        self.set(UNIT_XU, 14, &b)?;
        b.fill(0);
        if self.get(GET_CUR, UNIT_XU, 14, &mut b)? != n {
            return Err(io::Error::other("depth unit: short read"));
        }
        Ok(u32::from_le_bytes(b[..4].try_into().unwrap()))
    }

    fn control_range(&mut self, control: Control) -> io::Result<ControlRange> {
        let (unit, sel, len) = Self::ctl(control);
        let raw = ControlRange {
            min: self.get_u32(GET_MIN, unit, sel, len)?,
            max: self.get_u32(GET_MAX, unit, sel, len)?,
            current: self.get_u32(GET_CUR, unit, sel, len)?,
        };
        let (range, fallback) = raw.sanitized(control);
        if fallback {
            log::warn!("MetroX: the device reports {} range {}..={}; using {}..={}", control.label(), raw.min, raw.max,
                       range.min, range.max);
        }
        Ok(range)
    }

    fn set_control(&mut self, control: Control, value: u32) -> io::Result<u32> {
        let range = self.control_range(control)?;
        if !range.contains(value) {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                format!("{} {value} outside the device range {}..={}", control.label(), range.min, range.max),
            ));
        }
        if control == Control::ExposureUs {
            // Auto-exposure mode (camera terminal selector 2): 1 = manual.
            let mut m = [0u8; 1];
            if self.get(GET_CUR, UNIT_CT, 2, &mut m).is_ok() && m[0] != 1 {
                self.set(UNIT_CT, 2, &[1])?;
            }
        }
        let (unit, sel, len) = Self::ctl(control);
        self.set(unit, sel, &value.to_le_bytes()[..len])?;
        self.get_u32(GET_CUR, unit, sel, len)
    }

    fn start_stream(&mut self, mode: StreamMode) -> io::Result<()> {
        self.stop_stream()?;
        let mut block = uvc::probe_commit(uvc::Y16_FORMAT_INDEX, mode.index, uvc::FRAME_INTERVAL_5FPS);
        let vs = VS_IF as u16;
        self.handle.write_control(0x21, SET_CUR, 0x0100, vs, &block, Duration::from_secs(2)).map_err(ioerr)?;
        self.handle.read_control(0xA1, GET_CUR, 0x0100, vs, &mut block, Duration::from_secs(2)).map_err(ioerr)?;
        let (max_frame, max_payload) = uvc::probe_sizes(&block);
        log::info!("MetroX probe: format {} frame {} max frame {max_frame} max payload {max_payload}", block[2], block[3]);
        if block[2] != uvc::Y16_FORMAT_INDEX || block[3] != mode.index {
            return Err(io::Error::other(format!("the scanner negotiated format {} frame {}", block[2], block[3])));
        }
        self.handle.write_control(0x21, SET_CUR, 0x0200, vs, &block, Duration::from_secs(2)).map_err(ioerr)?;
        self.handle.set_alternate_setting(VS_IF, 1).map_err(ioerr)?;

        let state = &mut *self.state;
        state.assembler = PayloadAssembler::new(mode.frame_bytes());
        state.frames.clear();
        state.last_callback = None;
        state.stopping = false;
        state.no_device = false;
        let user = state as *mut StreamState as *mut c_void;
        for _ in 0..TRANSFERS {
            let mut buf = vec![0u8; PACKET_LEN * PACKETS_PER_TRANSFER];
            let t = unsafe { ffi::libusb_alloc_transfer(PACKETS_PER_TRANSFER as i32) };
            if t.is_null() {
                break;
            }
            unsafe {
                (*t).dev_handle = self.handle.as_raw();
                (*t).flags = 0;
                (*t).endpoint = EP_IN;
                (*t).transfer_type = ffi::constants::LIBUSB_TRANSFER_TYPE_ISOCHRONOUS;
                (*t).timeout = 0;
                (*t).buffer = buf.as_mut_ptr();
                (*t).length = buf.len() as i32;
                (*t).num_iso_packets = PACKETS_PER_TRANSFER as i32;
                (*t).callback = transfer_done;
                (*t).user_data = user;
                let descs = (*t).iso_packet_desc.as_mut_ptr();
                for i in 0..PACKETS_PER_TRANSFER {
                    (*descs.add(i)).length = PACKET_LEN as u32;
                }
            }
            self.buffers.push(buf);
            self.transfers.push(Transfer(t));
            let r = unsafe { ffi::libusb_submit_transfer(t) };
            if r != 0 {
                log::warn!("MetroX: submitting transfer {} failed ({r})", self.transfers.len());
                break;
            }
            self.state.in_flight += 1;
        }
        self.streaming = true;
        if self.state.in_flight == 0 {
            let _ = self.stop_stream();
            return Err(io::Error::other("no isochronous transfer could be submitted"));
        }
        Ok(())
    }

    fn next_frame(&mut self, timeout: Duration) -> io::Result<Option<RawFrame>> {
        if !self.streaming {
            return Err(io::Error::new(io::ErrorKind::NotConnected, "not streaming"));
        }
        let deadline = Instant::now() + timeout;
        loop {
            if let Some(f) = self.state.frames.pop_front() {
                return Ok(Some(f));
            }
            if self.state.no_device {
                return Err(io::Error::new(io::ErrorKind::NotFound, "the MetroX was unplugged"));
            }
            let now = Instant::now();
            if now >= deadline {
                return Ok(None);
            }
            let wait = (deadline - now).min(Duration::from_millis(20));
            self.ctx.handle_events(Some(wait)).map_err(ioerr)?;
            // The xHCI stall: callbacks stop and never resume. Cancelling the ring resets it; the
            // callbacks resubmit (state.stopping is false).
            if let Some(t) = self.state.last_callback {
                if t.elapsed() > STALL {
                    log::debug!("MetroX: isochronous ring stalled, cancelling and resubmitting");
                    self.state.assembler.reset();
                    self.state.last_callback = Some(Instant::now());
                    self.cancel_all();
                }
            }
        }
    }

    fn stop_stream(&mut self) -> io::Result<()> {
        if !self.streaming {
            return Ok(());
        }
        self.state.stopping = true;
        self.cancel_all();
        let deadline = Instant::now() + Duration::from_secs(2);
        while self.state.in_flight > 0 && Instant::now() < deadline {
            let _ = self.ctx.handle_events(Some(Duration::from_millis(50)));
        }
        self.free_transfers();
        self.state.frames.clear();
        self.streaming = false;
        let r = self.handle.set_alternate_setting(VS_IF, 0).map_err(ioerr);
        if self.state.errors > 0 {
            log::info!("MetroX stream: {} bad isochronous packets, {} dropped frames", self.state.errors, self.state.assembler.dropped());
        }
        r
    }
}

impl Drop for UsbLink {
    fn drop(&mut self) {
        let _ = self.stop_stream();
        let _ = self.handle.release_interface(VS_IF);
        let _ = self.handle.release_interface(VC_IF);
    }
}
