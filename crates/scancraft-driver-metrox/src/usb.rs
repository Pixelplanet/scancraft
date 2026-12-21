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
//! live mutable paths would be aliasing UB. `user_data` is derived from the raw pointer
//! *after* `Box::into_raw`, never from a reborrow of the `Box`: under Stacked Borrows the
//! Box's own later uses (the Vec pushes while the transfers are built) pop such a reborrow's
//! tag, and the callbacks would write through a stale pointer. When a cancel times out, the
//! whole allocation is leaked and the link is marked unusable, so a new stream can never reuse
//! memory that old transfers can still write into; the link then also leaks its libusb handle
//! and context on drop, because libusb_close / libusb_exit with transfers in flight is
//! undefined. The ownership path runs under Miri in the tests (`alloc_stream` with a fake
//! transfer allocator and hand-called callbacks); the libusb calls themselves cannot.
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
use std::mem::ManuallyDrop;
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
    /// `ManuallyDrop` so `Drop` can leak the context when the link is `unusable`: libusb_exit
    /// with transfers still in flight is undefined, and a leaked stream's transfers can still
    /// be live then. Dropped explicitly (after the handle) on the normal path.
    ctx: ManuallyDrop<Context>,
    /// Same as `ctx`: libusb_close with transfers in flight is undefined, so an unusable link
    /// leaks the handle too. Dropped explicitly before the context on the normal path.
    handle: ManuallyDrop<DeviceHandle<Context>>,
    info: LinkInfo,
    /// The live stream, owned through `Box::into_raw`; null when no stream is running. All
    /// access goes through this pointer, never through a reference that outlives a
    /// `handle_events` call (the callbacks write through the same pointer then).
    stream: *mut Stream,
    streaming: bool,
    /// Set when a cancel timed out and the old stream was leaked: no new stream on this link,
    /// because the leaked transfers can still resubmit and write into their old allocation.
    unusable: bool,
    /// The link's host clock: set once in `open` and carried from stream to stream, so
    /// `RawFrame::host_time_ms` keeps increasing across a stop and a new start (a continued
    /// recording never goes back in time).
    epoch: Instant,
    /// The last `host_time_ms` handed out by an earlier stream of this link.
    clock_ms: u64,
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
            // `addr_of!`, not `iso_packet_desc.as_ptr()`: a reference to the zero-length array
            // field would be a zero-size retag whose tag covers no bytes (see `alloc_stream`).
            let descs = std::ptr::addr_of!((*t).iso_packet_desc).cast::<ffi::libusb_iso_packet_descriptor>();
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
            ctx: ManuallyDrop::new(ctx),
            handle: ManuallyDrop::new(handle),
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
            epoch: Instant::now(),
            clock_ms: 0,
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

/// Builds one stream's whole allocation - state, transfers, buffers - unsubmitted, and hands it
/// to a raw pointer that is its only owner from then on (module documentation): the callbacks
/// reach it through each transfer's `user_data`, the link through `UsbLink::stream`.
///
/// The order matters under Stacked Borrows. The transfers are filled while the `Box` is still
/// owned normally, and only then does `Box::into_raw` hand the allocation to the raw pointer;
/// every `user_data` is derived from that final raw pointer. A `user_data` taken earlier, from
/// a reborrow of the `Box`, would have its tag popped by the Box's own later uses (the Vec
/// pushes below) and the callbacks would write through a stale pointer - Miri flags exactly
/// that, and the two ownership tests at the bottom of this file run this function under Miri
/// with fake transfers.
///
/// `alloc_transfer` is the transfer allocator (`libusb_alloc_transfer` in the link, a fake in
/// the tests, because libusb calls cannot run under Miri). Submission is the caller's job.
fn alloc_stream(
    mode: StreamMode,
    epoch: Instant,
    last_time_ms: u64,
    dev_handle: *mut ffi::libusb_device_handle,
    mut alloc_transfer: impl FnMut(i32) -> *mut ffi::libusb_transfer,
) -> *mut Stream {
    let mut stream = Box::new(Stream {
        state: StreamState {
            assembler: PayloadAssembler::new(mode.frame_bytes()),
            frames: VecDeque::new(),
            epoch,
            last_time_ms,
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
    for _ in 0..TRANSFERS {
        let mut buf = vec![0u8; PACKET_LEN * PACKETS_PER_TRANSFER];
        let t = alloc_transfer(PACKETS_PER_TRANSFER as i32);
        if t.is_null() {
            break;
        }
        unsafe {
            (*t).dev_handle = dev_handle;
            (*t).flags = 0;
            (*t).endpoint = EP_IN;
            (*t).transfer_type = ffi::constants::LIBUSB_TRANSFER_TYPE_ISOCHRONOUS;
            (*t).timeout = 0;
            (*t).buffer = buf.as_mut_ptr();
            (*t).length = buf.len() as i32;
            (*t).num_iso_packets = PACKETS_PER_TRANSFER as i32;
            (*t).callback = transfer_done;
            // `addr_of_mut!`, not `iso_packet_desc.as_mut_ptr()`: the field is a zero-length
            // array, so a reference to it is a zero-size retag whose tag covers no bytes -
            // writing the descriptors through it is UB under Stacked Borrows. `addr_of_mut!`
            // keeps the transfer pointer's own tag, which covers the trailing descriptor
            // space the allocator reserved.
            let descs = std::ptr::addr_of_mut!((*t).iso_packet_desc).cast::<ffi::libusb_iso_packet_descriptor>();
            for i in 0..PACKETS_PER_TRANSFER {
                (*descs.add(i)).length = PACKET_LEN as u32;
            }
        }
        stream.buffers.push(buf);
        stream.transfers.push(Transfer(t));
    }
    // The raw pointer becomes the only owner; `user_data` derives from it, never from a
    // reborrow of the `Box` (see the function documentation).
    let raw = Box::into_raw(stream);
    let user = raw as *mut c_void;
    let count = unsafe { (*raw).transfers.len() };
    for i in 0..count {
        let t = unsafe { (&(*raw).transfers)[i].0 };
        unsafe { (*t).user_data = user };
    }
    raw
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
        let unusable = || {
            io::Error::new(
                io::ErrorKind::NotConnected,
                "this link is unusable: a previous stream's transfers did not stop; replug the scanner and reconnect",
            )
        };
        if self.unusable {
            return Err(unusable());
        }
        self.stop_stream()?;
        // The stop above can itself leak a running stream whose cancel timed out: never start a
        // new ring next to transfers that may still be live.
        if self.unusable {
            return Err(unusable());
        }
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

        // One allocation for the whole stream, built unsubmitted and then owned through the raw
        // pointer alone (see `alloc_stream`); the transfers are submitted through it, so from
        // the moment a transfer is live the raw pointer is the only way in (no callback can run
        // before the first handle_events call anyway - callbacks only run inside handle_events
        // on this thread).
        self.stream = alloc_stream(mode, self.epoch, self.clock_ms, self.handle.as_raw(), |n| unsafe { ffi::libusb_alloc_transfer(n) });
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
        let (in_flight, errors, transfer_errors, dropped, last_time_ms) = {
            let s = unsafe { self.state() };
            (s.in_flight, s.errors, s.transfer_errors, s.assembler.dropped(), s.last_time_ms)
        };
        self.clock_ms = self.clock_ms.max(last_time_ms);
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
        if self.unusable {
            // A cancel timed out and the stream was leaked with its transfers possibly still
            // live inside libusb. libusb_close and libusb_exit with transfers in flight are
            // undefined (and releasing an interface with live transfers is not allowed either),
            // so the handle and the context are leaked too; the OS reclaims them when the
            // process exits. Replug the scanner and reconnect.
            log::warn!("MetroX: dropping an unusable link; the USB handle and context are leaked until the process exits");
            return;
        }
        let _ = self.handle.release_interface(VS_IF);
        let _ = self.handle.release_interface(VC_IF);
        // The handle before the context: libusb_close before libusb_exit.
        unsafe {
            ManuallyDrop::drop(&mut self.handle);
            ManuallyDrop::drop(&mut self.ctx);
        }
    }
}

#[cfg(test)]
mod tests {
    //! The callback bookkeeping split out of `transfer_done` (`StreamState::finish_transfer`):
    //! pure logic, tested without libusb and without hardware. The stream ownership scheme is
    //! tested too (the two ownership tests below): `alloc_stream` - the real code `start_stream`
    //! uses - runs with a fake transfer allocator and hand-called callbacks, so Miri checks the
    //! raw-pointer aliasing (Stacked Borrows) without libusb. What still needs a scanner:
    //! submission, cancellation and `handle_events` themselves.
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

    /// A fake `libusb_alloc_transfer` for the ownership tests: zeroed memory with room for the
    /// iso packet descriptors behind the struct, exactly like the real allocator, but from
    /// Rust's allocator so Miri can run the path (libusb calls cannot run under Miri).
    /// `free_all` releases everything, so Miri's leak check stays clean.
    struct FakeTransfers {
        allocs: Vec<(*mut u8, std::alloc::Layout)>,
    }

    impl FakeTransfers {
        fn new() -> Self {
            Self { allocs: Vec::new() }
        }

        fn alloc(&mut self, iso_packets: i32) -> *mut ffi::libusb_transfer {
            let size = std::mem::size_of::<ffi::libusb_transfer>()
                + (iso_packets.max(0) as usize) * std::mem::size_of::<ffi::libusb_iso_packet_descriptor>();
            let layout = std::alloc::Layout::from_size_align(size, std::mem::align_of::<ffi::libusb_transfer>()).unwrap();
            let p = unsafe { std::alloc::alloc_zeroed(layout) };
            assert!(!p.is_null(), "the fake transfer allocation failed");
            self.allocs.push((p, layout));
            p as *mut ffi::libusb_transfer
        }

        unsafe fn free_all(&mut self) {
            for (p, layout) in self.allocs.drain(..) {
                unsafe { std::alloc::dealloc(p, layout) };
            }
        }
    }

    /// A tiny synthetic mode for the ownership tests: the ownership code does not depend on the
    /// frame size, and a small frame keeps the Miri run fast.
    fn tiny_mode() -> StreamMode {
        StreamMode { index: 1, width: 8, height: 8, depth_width: 8, depth_height: 8, ir_pairs: 0, dense: true }
    }

    /// Reclaims a test stream the way `stop_stream` does when no transfer is live - but with
    /// the transfers emptied first: `Drop` frees them through `libusb_free_transfer`, which
    /// cannot run under Miri; the fake allocator's memory goes back through `free_all`.
    unsafe fn reclaim(raw: *mut Stream, fake: &mut FakeTransfers) {
        unsafe { (*raw).transfers.clear() };
        unsafe { drop(Box::from_raw(raw)) };
        unsafe { fake.free_all() };
    }

    /// Review follow-up: the stream ownership scheme itself, under Miri. `alloc_stream` is the
    /// real code; only the transfer allocation is faked. The test then does what the link and
    /// the libusb callbacks do: write the state through the raw pointer, hand-call the stored
    /// callback (which writes through `user_data`), interleaved the way `next_frame` interleaves
    /// link reads with `handle_events`. Under Stacked Borrows a `user_data` reborrowed from the
    /// `Box` before the Vec pushes (the old pattern) has its tag popped by those pushes, and the
    /// first callback write through it is UB - Miri fails this test there (verified by hand
    /// against the old pattern).
    #[test]
    fn stream_ownership_holds_when_the_callback_writes_through_user_data() {
        let mut fake = FakeTransfers::new();
        let raw = alloc_stream(tiny_mode(), Instant::now(), 0, std::ptr::null_mut(), |n| fake.alloc(n));
        let n = unsafe { (*raw).transfers.len() };
        assert_eq!(n, TRANSFERS, "all transfers were built");
        for i in 0..n {
            let t = unsafe { (&(*raw).transfers)[i].0 };
            unsafe {
                assert_eq!((*t).user_data, raw as *mut c_void, "user_data is the one raw pointer");
                assert_eq!((*t).num_iso_packets, PACKETS_PER_TRANSFER as i32);
                assert!(!(*t).buffer.is_null());
            }
        }

        // The link side, the way `start_stream` leaves it and `stop_stream` finds it: transfers
        // in flight, then stopping (stopping = no resubmit, and `libusb_submit_transfer` cannot
        // run under Miri).
        unsafe {
            (*raw).state.in_flight = n;
            (*raw).state.stopping = true;
        }

        // The callback side, hand-called through the stored function pointer, interleaved with
        // link-side reads.
        for i in 0..n {
            let t = unsafe { (&(*raw).transfers)[i].0 };
            unsafe { (*t).status = ffi::constants::LIBUSB_TRANSFER_CANCELLED };
            let before = unsafe { (*raw).state.in_flight };
            unsafe { ((*t).callback)(t) };
            assert_eq!(unsafe { (*raw).state.in_flight }, before - 1);
            assert!(unsafe { (*raw).state.last_callback }.is_some());
        }
        assert_eq!(unsafe { (*raw).state.in_flight }, 0);
        assert!(!unsafe { (*raw).state.dead }, "a stopping stream is not dead");
        assert_eq!(unsafe { (*raw).state.transfer_errors }, 0, "cancelling is not an error");

        unsafe { reclaim(raw, &mut fake) };
    }

    /// The callback's payload path through `user_data`: one hand-built isochronous transfer
    /// carrying a whole (tiny) frame must land in the stream's frame queue - the write the
    /// review's ownership finding is about.
    #[test]
    fn a_hand_called_callback_delivers_a_frame_through_user_data() {
        let t = deliver_one_frame(Instant::now(), 0);
        assert!(t >= 1, "the host clock moved past the epoch");
    }

    /// The host clock belongs to the link, not to one stream: a stream started after an earlier
    /// one (same epoch, the earlier stream's last time) hands out later times, so a continued
    /// recording never goes back in time across a stop and a new start.
    #[test]
    fn a_new_stream_continues_the_links_host_clock() {
        let epoch = Instant::now();
        let first = deliver_one_frame(epoch, 0);
        let second = deliver_one_frame(epoch, first + 5_000);
        assert!(second > first + 5_000, "the second stream's first frame comes after the first stream's last ({first} ms + 5 s), got {second}");
    }

    fn deliver_one_frame(epoch: Instant, last_time_ms: u64) -> u64 {
        let mut fake = FakeTransfers::new();
        let mode = tiny_mode();
        let raw = alloc_stream(mode, epoch, last_time_ms, std::ptr::null_mut(), |n| fake.alloc(n));
        let t = unsafe { (&(*raw).transfers)[0].0 };
        let frame_bytes = mode.frame_bytes();
        let packet_len = 2 + frame_bytes; // UVC header (2 bytes) + the whole frame
        let expected: Vec<u8> = (0..frame_bytes).map(|i| (i % 251) as u8).collect();
        unsafe {
            (*raw).state.in_flight = 1;
            (*raw).state.stopping = true;
            (*t).status = ffi::constants::LIBUSB_TRANSFER_COMPLETED;
            let buf = std::slice::from_raw_parts_mut((*t).buffer, packet_len);
            buf[0] = 2; // header length
            buf[1] = uvc::HEADER_FID | uvc::HEADER_EOF;
            buf[2..].copy_from_slice(&expected);
            let descs = std::ptr::addr_of_mut!((*t).iso_packet_desc).cast::<ffi::libusb_iso_packet_descriptor>();
            (*descs).actual_length = packet_len as u32;
            (*descs).status = ffi::constants::LIBUSB_TRANSFER_COMPLETED;
            (*descs.add(1)).actual_length = 0; // the second packet is empty
        }

        unsafe { ((*t).callback)(t) };

        let frames = unsafe { &(*raw).state.frames };
        assert_eq!(frames.len(), 1, "the callback assembled one frame through user_data");
        assert_eq!(frames[0].bytes, expected, "the frame bytes survive the round trip");
        let host_time_ms = frames[0].host_time_ms;
        assert_eq!(unsafe { (*raw).state.in_flight }, 0, "the stopping transfer retired");
        assert_eq!(unsafe { (*raw).state.errors }, 0);

        unsafe { reclaim(raw, &mut fake) };
        host_time_ms
    }
}
