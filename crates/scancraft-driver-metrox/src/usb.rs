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
//! Stream state ownership: everything one stream needs (callback state, transfers, buffers) is
//! one heap allocation owned through a raw pointer (`Box::into_raw`) while its transfers are
//! live. The callbacks write through `user_data` (that pointer) and the link touches the
//! allocation only through the same pointer, never through a `&mut` borrowed from a `Box` - two
//! live mutable paths would be aliasing UB. When a cancel times out, the whole allocation is
//! leaked and the link is marked unusable, so a new stream can never reuse memory that old
//! transfers can still write into.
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
    /// No transfer is left in flight and the stream is not stopping: it cannot deliver any
    /// more, and `next_frame` says so instead of waiting forever.
    dead: bool,
    /// Bad isochronous packets inside completed transfers.
    errors: u64,
    /// Transfer-level failures: a retired transfer with an error status, or a failed resubmit.
    transfer_errors: u64,
}

impl StreamState {
    /// Bookkeeping after a transfer's callback, once a resubmission has been attempted (or
    /// deliberately not). `resubmit` is the result of `libusb_submit_transfer`, `None` when no
    /// resubmission was attempted (stopping, or the device already known gone). Pure logic,
    /// unit-tested without libusb.
    ///
    /// A failed resubmission counts as a transfer-level error and, when its code is
    /// `LIBUSB_ERROR_NO_DEVICE`, marks the device gone - an unplug can surface as transfer
    /// status ERROR with the resubmit returning NO_DEVICE. The transfer then retires; when none
    /// is left in flight the stream is marked dead.
    fn finish_transfer(&mut self, status: i32, resubmit: Option<i32>) {
        match resubmit {
            Some(0) => return, // resubmitted: still in flight
            Some(code) => {
                self.transfer_errors += 1;
                if code == ffi::constants::LIBUSB_ERROR_NO_DEVICE {
                    self.no_device = true;
                }
            }
            None => {
                if status != ffi::constants::LIBUSB_TRANSFER_COMPLETED && status != ffi::constants::LIBUSB_TRANSFER_CANCELLED {
                    self.transfer_errors += 1;
                }
            }
        }
        self.in_flight -= 1;
        if self.in_flight == 0 && !self.stopping {
            self.dead = true;
        }
    }
}

struct Transfer(*mut ffi::libusb_transfer);

/// Everything one stream needs, in one heap allocation. While its transfers are live the
/// allocation is owned through a raw pointer (see the module documentation): the callbacks reach
/// it through `user_data`, the link through `UsbLink::stream`. `Drop` runs only when no transfer
/// is live (a cancel that timed out leaks the whole allocation instead).
struct Stream {
    state: StreamState,
    transfers: Vec<Transfer>,
    /// The transfer buffers, kept alive exactly as long as the transfers that point into them.
    buffers: Vec<Vec<u8>>,
}

impl Drop for Stream {
    fn drop(&mut self) {
        for t in self.transfers.drain(..) {
            unsafe { ffi::libusb_free_transfer(t.0) };
        }
    }
}

/// One opened MetroX.
pub struct UsbLink {
    ctx: Context,
    handle: DeviceHandle<Context>,
    info: LinkInfo,
    /// The live stream, owned through `Box::into_raw`; null when no stream is running. All
    /// access goes through this pointer, never through a reference that outlives a
    /// `handle_events` call (the callbacks write through the same pointer then).
    stream: *mut Stream,
    streaming: bool,
    /// Set when a cancel timed out and the old stream was leaked: no new stream on this link,
    /// because the leaked transfers can still resubmit and write into their old allocation.
    unusable: bool,
}

// The raw transfer pointers are only touched by the thread that owns the link.
unsafe impl Send for UsbLink {}

extern "system" fn transfer_done(t: *mut ffi::libusb_transfer) {
    unsafe {
        let stream = &mut *((*t).user_data as *mut Stream);
        let state = &mut stream.state;
        state.last_callback = Some(Instant::now());
        let status = (*t).status;
        if status == ffi::constants::LIBUSB_TRANSFER_COMPLETED && !(*t).buffer.is_null() {
            // Clamp the counts libusb filled in before trusting them (defensive).
            let n = ((*t).num_iso_packets.max(0) as usize).min(PACKETS_PER_TRANSFER);
            let descs = (*t).iso_packet_desc.as_ptr();
            for i in 0..n {
                let d = &*descs.add(i);
                if d.status != ffi::constants::LIBUSB_TRANSFER_COMPLETED {
                    state.errors += 1;
                    continue;
                }
                // actual_length is unsigned; the clamp bounds it to the packet's own length.
                let len = (d.actual_length as usize).min(PACKET_LEN);
                if len == 0 {
                    continue;
                }
                // Packets sit at fixed offsets: every packet has the same `length`.
                let p = std::slice::from_raw_parts((*t).buffer.add(i * PACKET_LEN), len);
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
        // Resubmit unless stopping or the device is gone; the bookkeeping is pure and tested.
        let resubmit = if !state.stopping && !state.no_device {
            Some(ffi::libusb_submit_transfer(t))
        } else {
            None
        };
        state.finish_transfer(status, resubmit);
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
            stream: std::ptr::null_mut(),
            streaming: false,
            unusable: false,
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

    /// The live stream's state, through the raw pointer. The reference must not be held across
    /// a `handle_events` call: the callbacks write through the same pointer then.
    unsafe fn state(&mut self) -> &mut StreamState {
        debug_assert!(!self.stream.is_null());
        &mut (*self.stream).state
    }

    /// The live stream's transfers, through the raw pointer (same rule as [`UsbLink::state`]).
    unsafe fn transfers(&self) -> &[Transfer] {
        debug_assert!(!self.stream.is_null());
        &(*self.stream).transfers
    }

    fn cancel_all(&mut self) {
        if self.stream.is_null() {
            return;
        }
        // libusb_cancel_transfer never runs the callback (callbacks only run inside
        // handle_events), so the shared slice borrow cannot alias a callback's write.
        for t in unsafe { self.transfers() } {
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
                if n == 0 {
                    return Ok(()); // clean end of file
                }
                if n > n2 - 4 {
                    // A chunk header promising more data than the read can hold is corruption,
                    // not the end of the file.
                    return Err(io::Error::new(
                        io::ErrorKind::InvalidData,
                        format!("file channel: bad chunk header ({n} data bytes in a {n2}-byte read)"),
                    ));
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
        if self.unusable {
            return Err(io::Error::new(
                io::ErrorKind::NotConnected,
                "this link is unusable: a previous stream's transfers did not stop; replug the scanner and reconnect",
            ));
        }
        self.stop_stream()?;
        let mut block = uvc::probe_commit(uvc::Y16_FORMAT_INDEX, mode.index, uvc::FRAME_INTERVAL_5FPS);
        let vs = VS_IF as u16;
        let n = self.handle.write_control(0x21, SET_CUR, 0x0100, vs, &block, Duration::from_secs(2)).map_err(ioerr)?;
        if n != block.len() {
            return Err(io::Error::other(format!("probe: short control write ({n} of {} bytes)", block.len())));
        }
        let n = self.handle.read_control(0xA1, GET_CUR, 0x0100, vs, &mut block, Duration::from_secs(2)).map_err(ioerr)?;
        if n != block.len() {
            return Err(io::Error::other(format!("probe: short control read ({n} of {} bytes)", block.len())));
        }
        let (max_frame, max_payload) = uvc::probe_sizes(&block);
        log::info!("MetroX probe: format {} frame {} max frame {max_frame} max payload {max_payload}", block[2], block[3]);
        if block[2] != uvc::Y16_FORMAT_INDEX || block[3] != mode.index {
            return Err(io::Error::other(format!("the scanner negotiated format {} frame {}", block[2], block[3])));
        }
        let n = self.handle.write_control(0x21, SET_CUR, 0x0200, vs, &block, Duration::from_secs(2)).map_err(ioerr)?;
        if n != block.len() {
            return Err(io::Error::other(format!("commit: short control write ({n} of {} bytes)", block.len())));
        }
        self.handle.set_alternate_setting(VS_IF, 1).map_err(ioerr)?;

        // One allocation for the whole stream. All transfers are built first, unsubmitted; the
        // allocation is then owned through the raw pointer and the transfers are submitted
        // through it, so from the moment a transfer is live the raw pointer is the only way
        // in (no callback can run before the first handle_events call anyway - callbacks only
        // run inside handle_events on this thread).
        let mut stream = Box::new(Stream {
            state: StreamState {
                assembler: PayloadAssembler::new(mode.frame_bytes()),
                frames: VecDeque::new(),
                epoch: Instant::now(),
                last_time_ms: 0,
                last_callback: None,
                in_flight: 0,
                stopping: false,
                no_device: false,
                dead: false,
                errors: 0,
                transfer_errors: 0,
            },
            transfers: Vec::new(),
            buffers: Vec::new(),
        });
        let user = &mut *stream as *mut Stream as *mut c_void;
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
            stream.buffers.push(buf);
            stream.transfers.push(Transfer(t));
        }
        self.stream = Box::into_raw(stream);
        self.streaming = true;
        let count = unsafe { self.transfers() }.len();
        for i in 0..count {
            let t = unsafe { self.transfers() }[i].0;
            let r = unsafe { ffi::libusb_submit_transfer(t) };
            if r != 0 {
                log::warn!("MetroX: submitting transfer {} failed ({r})", i + 1);
                break;
            }
            unsafe { self.state() }.in_flight += 1;
        }
        if unsafe { self.state() }.in_flight == 0 {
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
            // Every access goes through the raw pointer and ends within the statement: no
            // reference into the stream is alive across the handle_events call below, where the
            // callbacks write through the same pointer.
            if let Some(f) = unsafe { self.state() }.frames.pop_front() {
                return Ok(Some(f));
            }
            let (no_device, dead) = {
                let s = unsafe { self.state() };
                (s.no_device, s.dead)
            };
            if no_device {
                return Err(io::Error::new(io::ErrorKind::NotFound, "the MetroX was unplugged"));
            }
            if dead {
                return Err(io::Error::new(
                    io::ErrorKind::NotConnected,
                    "the MetroX stream died: every isochronous transfer is gone",
                ));
            }
            let now = Instant::now();
            if now >= deadline {
                return Ok(None);
            }
            let wait = (deadline - now).min(Duration::from_millis(20));
            self.ctx.handle_events(Some(wait)).map_err(ioerr)?;
            // The xHCI stall: callbacks stop and never resume. Cancelling the ring resets it; the
            // callbacks resubmit (state.stopping is false).
            if let Some(t) = unsafe { self.state() }.last_callback {
                if t.elapsed() > STALL {
                    log::debug!("MetroX: isochronous ring stalled, cancelling and resubmitting");
                    let s = unsafe { self.state() };
                    s.assembler.reset();
                    s.last_callback = Some(Instant::now());
                    self.cancel_all();
                }
            }
        }
    }

    fn stop_stream(&mut self) -> io::Result<()> {
        if !self.streaming {
            return Ok(());
        }
        unsafe { self.state() }.stopping = true;
        self.cancel_all();
        let deadline = Instant::now() + Duration::from_secs(2);
        while unsafe { self.state() }.in_flight > 0 && Instant::now() < deadline {
            let _ = self.ctx.handle_events(Some(Duration::from_millis(50)));
        }
        let (in_flight, errors, transfer_errors, dropped) = {
            let s = unsafe { self.state() };
            (s.in_flight, s.errors, s.transfer_errors, s.assembler.dropped())
        };
        // Detach the allocation from the link either way.
        let stream = std::mem::replace(&mut self.stream, std::ptr::null_mut());
        if in_flight > 0 {
            // Transfers are still live and their callbacks write into this allocation: leak the
            // whole stream (state + transfers + buffers) and mark the link unusable, so no new
            // stream ever reuses memory the old transfers can still write into. `stream` is
            // deliberately not reconstructed into a Box.
            log::warn!(
                "MetroX: {in_flight} transfers did not finish cancelling; leaking the stream, the link is unusable until replug"
            );
            self.unusable = true;
        } else {
            // No transfer is live: reclaim the allocation (Drop frees the libusb transfers).
            unsafe { drop(Box::from_raw(stream)) };
        }
        self.streaming = false;
        let r = self.handle.set_alternate_setting(VS_IF, 0).map_err(ioerr);
        if errors > 0 || transfer_errors > 0 {
            log::info!("MetroX stream: {errors} bad isochronous packets, {transfer_errors} transfer errors, {dropped} dropped frames");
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

#[cfg(test)]
mod tests {
    //! The callback bookkeeping split out of `transfer_done` (`StreamState::finish_transfer`):
    //! pure logic, tested without libusb and without hardware. The libusb paths themselves
    //! (submission, cancellation, the raw-pointer ownership) need a scanner and are reasoned
    //! through in the module documentation.
    use super::*;

    const COMPLETED: i32 = ffi::constants::LIBUSB_TRANSFER_COMPLETED;
    const ERROR: i32 = ffi::constants::LIBUSB_TRANSFER_ERROR;
    const CANCELLED: i32 = ffi::constants::LIBUSB_TRANSFER_CANCELLED;
    const NO_DEVICE: i32 = ffi::constants::LIBUSB_ERROR_NO_DEVICE;

    fn state(in_flight: usize) -> StreamState {
        StreamState {
            assembler: PayloadAssembler::new(100),
            frames: VecDeque::new(),
            epoch: Instant::now(),
            last_time_ms: 0,
            last_callback: None,
            in_flight,
            stopping: false,
            no_device: false,
            dead: false,
            errors: 0,
            transfer_errors: 0,
        }
    }

    #[test]
    fn a_resubmitted_transfer_stays_in_flight() {
        let mut s = state(3);
        s.finish_transfer(COMPLETED, Some(0));
        assert_eq!(s.in_flight, 3);
        assert!(!s.dead && !s.no_device);
        assert_eq!(s.transfer_errors, 0);
    }

    #[test]
    fn an_unplug_that_reports_error_and_fails_the_resubmit_ends_the_stream() {
        // The review's scenario: transfer status ERROR (not NO_DEVICE), resubmit returns
        // LIBUSB_ERROR_NO_DEVICE. Before the fix in_flight reached 0 silently and next_frame
        // kept returning Ok(None) forever.
        let mut s = state(2);
        s.finish_transfer(ERROR, Some(NO_DEVICE));
        assert!(s.no_device, "the resubmit error code says the device is gone");
        assert_eq!(s.transfer_errors, 1);
        assert_eq!(s.in_flight, 1);
        assert!(!s.dead, "one transfer is still in flight");
        s.finish_transfer(ERROR, Some(NO_DEVICE));
        assert_eq!(s.in_flight, 0);
        assert!(s.dead, "no transfer left: the stream cannot deliver any more");
    }

    #[test]
    fn a_failed_resubmit_without_no_device_still_ends_the_stream_when_none_is_left() {
        let mut s = state(1);
        s.finish_transfer(ERROR, Some(ffi::constants::LIBUSB_ERROR_IO));
        assert!(!s.no_device);
        assert!(s.dead);
        assert_eq!(s.transfer_errors, 1);
    }

    #[test]
    fn stopping_retires_transfers_without_flagging_dead_or_errors() {
        let mut s = state(2);
        s.stopping = true;
        s.finish_transfer(CANCELLED, None);
        s.finish_transfer(CANCELLED, None);
        assert_eq!(s.in_flight, 0);
        assert!(!s.dead, "a stopped stream is not a dead one");
        assert_eq!(s.transfer_errors, 0, "cancelling is not an error");
    }

    #[test]
    fn a_retired_transfer_with_an_error_status_counts() {
        let mut s = state(1);
        s.no_device = true; // the callback already flagged it, so no resubmit is attempted
        s.finish_transfer(ffi::constants::LIBUSB_TRANSFER_NO_DEVICE, None);
        assert_eq!(s.transfer_errors, 1);
        assert!(s.dead);
    }
}
