//! Platform-independent USB link logic (phase 2 of `docs/architecture/usb-transport.md`).
//!
//! The POP 4's vendor control over USB is a UVC extension unit with three primitives used here:
//! selector 7 is a write-only root shell (one NUL-padded ASCII block), and selectors 1/2 form a
//! read-only file channel (`[0x01, path, NUL]` opens, `[len u32 LE, data]` blocks until `len == 0`
//! read it, zeros close). The Windows Media Foundation / KS binding that supplies a concrete
//! [`XuChannel`] and the depth stream is [`windows`] (phase 3, Windows only).
//!
//! On a POP 4, Revo Scan sends shell commands as HID output reports instead of selector 7
//! ([`hid`]); [`UsbShell`] does the same when it is given a [`CommandSink`] (the Windows link opens
//! the scanner's HID interface for it) and falls back to selector 7 only when none could be
//! opened. File reads always use the file channel.
//!
//! On top of that channel this module builds:
//! - [`UsbShell`] — run a shell command (short, or via a script written in pieces) and read a file;
//! - [`UsbControl`] — a [`crate::control::ControlTransport`] that runs every `zx_cmd.cgi` query as
//!   a shell command and reads the answer back through the file channel;
//! - [`frames`] — decoding of the unframed UVC Y16 buffers (the same plane bytes as the Wi-Fi
//!   stream, minus the packet framing and QuickLZ).

mod control;
pub mod frames;
pub mod hid;
pub mod identify;
pub(crate) mod shell;
#[cfg(windows)]
pub mod windows;

pub use control::{live_exposure_switch, UsbControl};
pub use frames::{depth_frame_from_uvc, uvc_format, uvc_y16_size, UvcFormat};
pub use identify::{classify, UsbIdentity};
pub use shell::UsbShell;

use std::io;

/// A token for the temporary / script / result file names one USB shell or control instance
/// writes to `/tmp`: the process id plus a per-process instance counter, so two connections in
/// one process (a reconnect while an old query is still pending on the scanner) never share a
/// file. Files a previous run left behind (a crash, a timeout, a reused process id) are replaced
/// or removed before use.
pub(crate) fn instance_tag() -> String {
    static NEXT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
    format!("{}-{}", std::process::id(), NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed))
}

/// A blocking view of the camera's UVC extension unit. `selector` is the extension-unit control
/// id (1/2 = file channel, 7 = shell); `get` returns up to `len` bytes. Async callers wrap calls
/// in `tokio::task::spawn_blocking`.
pub trait XuChannel: Send + Sync {
    fn get(&self, selector: u32, len: usize) -> io::Result<Vec<u8>>;
    fn set(&self, selector: u32, data: &[u8]) -> io::Result<()>;
}

/// A shared channel (the Windows link keeps one extension unit for the shell and the firmware read).
impl<T: XuChannel + ?Sized> XuChannel for std::sync::Arc<T> {
    fn get(&self, selector: u32, len: usize) -> io::Result<Vec<u8>> {
        (**self).get(selector, len)
    }
    fn set(&self, selector: u32, data: &[u8]) -> io::Result<()> {
        (**self).set(selector, data)
    }
}

/// Where the shell's command blocks go instead of extension-unit selector 7: Revo's HID
/// `TRANS_CMD` reports on a POP 4 ([`hid`]). `send` is blocking and returns once the device took
/// the report; it does not wait for the command to run.
pub trait CommandSink: Send + Sync {
    fn send(&self, cmd: &str) -> io::Result<()>;
    /// [`Self::send`] that calls the transfer off when the device has not taken it within `limit`.
    /// The default waits as long as `send` does.
    fn send_within(&self, cmd: &str, _limit: std::time::Duration) -> io::Result<()> {
        self.send(cmd)
    }
    /// For logs: which route the commands take ("HID").
    fn route(&self) -> &'static str;
}

/// Test switch `SCANCRAFT_USB_FIRST_FRAME_WAIT=<s>` (session plan 2026-12-11, P4): until the first
/// frame of a stream start the USB reader neither stops nor reopens a silent camera (the default
/// reopens after 8 s); after `<s>` without a frame it opens the camera once more and holds that
/// source too until the start has given up ([`first_frame_hold`]: exactly one reopen). After the
/// first frame the default watchdog applies. Off when unset or 0; at most 60 s.
pub fn first_frame_wait() -> Option<std::time::Duration> {
    parse_first_frame_wait(std::env::var("SCANCRAFT_USB_FIRST_FRAME_WAIT").ok().as_deref())
}

/// How long a stream start waits for the first frame: Revo's SDK waits 20 s. With
/// `SCANCRAFT_USB_FIRST_FRAME_WAIT=<s>` the USB reader opens the camera again only after `<s>`
/// without a first frame ([`first_frame_wait`]), so the start waits that long plus 10 s for the
/// frame of the one reopen.
pub(crate) fn first_frame_timeout(usb_first_wait: Option<std::time::Duration>) -> std::time::Duration {
    let base = std::time::Duration::from_secs(20);
    usb_first_wait.map_or(base, |w| base.max(w + std::time::Duration::from_secs(10)))
}

/// `SCANCRAFT_USB_FIRST_FRAME_WAIT` (P4): until when, counted from the stream start, the watchdog
/// holds a silent source before the start's first frame. `opened` is when the source opened (from
/// the stream start), `reopened` whether the one reopen after the wait has happened.
/// - Before the reopen: the wait, but never less than `read_stall` after the source opened (a
///   source that opened late, after failed opens, gets a full stall time, not one watchdog tick).
/// - After the reopen: held until the start has given up ([`first_frame_timeout`]) and
///   `read_stall` more, so the start's own stop ends the stream and there is no second watchdog
///   stop and reopen just before the stop sequence.
pub(crate) fn first_frame_hold(wait: std::time::Duration, opened: std::time::Duration, reopened: bool, read_stall: std::time::Duration) -> std::time::Duration {
    let fresh = opened + read_stall;
    if reopened {
        (first_frame_timeout(Some(wait)) + read_stall).max(fresh)
    } else {
        wait.max(fresh)
    }
}

/// The value of `SCANCRAFT_USB_FIRST_FRAME_WAIT` (whole or decimal seconds) as a wait.
pub(crate) fn parse_first_frame_wait(value: Option<&str>) -> Option<std::time::Duration> {
    let secs: f64 = value?.trim().parse().ok()?;
    (secs.is_finite() && secs > 0.0).then(|| std::time::Duration::from_secs_f64(secs.min(60.0)))
}

/// Logs how long one blocking USB call took: at debug level, and as a warning above 1 s (a slow
/// HID write or extension-unit transfer came before both scanner hangs of 2026-12-09/10).
pub(crate) fn log_call_time(what: &str, started: std::time::Instant) {
    let took = started.elapsed();
    if took > std::time::Duration::from_secs(1) {
        log::warn!("{what} took {} ms", took.as_millis());
    } else {
        log::debug!("{what}: {} ms", took.as_millis());
    }
}

#[cfg(test)]
pub(crate) mod fake;

#[cfg(test)]
mod switch_tests {
    use super::*;
    use std::time::Duration;

    #[test]
    fn the_first_frame_wait_switch_parses_seconds_and_stays_off_otherwise() {
        assert_eq!(parse_first_frame_wait(None), None);
        assert_eq!(parse_first_frame_wait(Some("")), None);
        assert_eq!(parse_first_frame_wait(Some("0")), None);
        assert_eq!(parse_first_frame_wait(Some("-3")), None);
        assert_eq!(parse_first_frame_wait(Some("yes")), None);
        assert_eq!(parse_first_frame_wait(Some("20")), Some(Duration::from_secs(20)));
        assert_eq!(parse_first_frame_wait(Some(" 12.5 ")), Some(Duration::from_millis(12_500)));
        assert_eq!(parse_first_frame_wait(Some("600")), Some(Duration::from_secs(60)), "capped");
    }

    #[test]
    fn the_first_frame_hold_gives_one_reopen_and_no_second_stop_before_the_start_gives_up() {
        let stall = Duration::from_secs(8);
        let s = Duration::from_secs;
        assert_eq!(first_frame_timeout(None), s(20));
        assert_eq!(first_frame_timeout(Some(s(5))), s(20));
        assert_eq!(first_frame_timeout(Some(s(20))), s(30));
        // The first source is held for the wait.
        assert_eq!(first_frame_hold(s(20), Duration::from_millis(300), false, stall), s(20));
        // A source that opened after the deadline (failed opens before it) gets a full stall time.
        assert_eq!(first_frame_hold(s(3), Duration::from_millis(3400), false, stall), Duration::from_millis(11_400));
        // After the one reopen the source is held past the start's own timeout (counted from the
        // trigger mode, later than the stream start), whatever the wait.
        for w in [1, 3, 5, 10, 20, 60] {
            let opened = s(w) + s(2);
            let hold = first_frame_hold(s(w), opened, true, stall);
            assert!(hold >= first_frame_timeout(Some(s(w))) + stall, "wait {w} s: held {hold:?}");
            assert!(hold >= opened + stall);
        }
    }
}

#[cfg(test)]
mod tests {
    //! End-to-end tests of the control transport against an emulated device ([`fake::FakeXu`]).
    //! See `control.rs` for the detailed tests; these cover the full query / download / retry /
    //! long-command / quoting / timeout story through `Control` itself.

    use super::control::UsbControl;
    use super::fake::FakeXu;
    use super::shell::UsbShell;
    use crate::control::Control;
    use scancraft_driver::DriverError;

    async fn control(answers: &[(&str, &str)]) -> (Control, FakeXu) {
        let xu = FakeXu::new();
        for (q, a) in answers {
            xu.set_answer(q, a);
        }
        let shell = UsbShell::with_piece_delay(xu.clone(), std::time::Duration::ZERO);
        (Control::with_transport(UsbControl::new(shell), "usb"), xu)
    }

    #[tokio::test]
    async fn a_query_returns_the_canned_answer() {
        let (ctl, _) = control(&[("cam_type=mipi&get_depth_output_fmt", r#"{"result":3}"#)]).await;
        assert_eq!(ctl.cgi("cam_type=mipi&get_depth_output_fmt").await.unwrap(), r#"{"result":3}"#);
    }

    #[tokio::test]
    async fn a_busy_answer_is_retried_until_success() {
        // The device answers "busy" twice, then the real answer; `cgi` retries transparently.
        let xu = FakeXu::new();
        xu.set_answer_sequence("cam_type=mipi&get_depth_output_fmt", &[
            "503 Service Unavailable ----please wait",
            "503 Service Unavailable ----please wait",
            r#"{"result":3}"#,
        ]);
        let shell = UsbShell::with_piece_delay(xu.clone(), std::time::Duration::ZERO);
        let ctl = Control::with_transport(UsbControl::new(shell), "usb");
        assert_eq!(ctl.cgi("cam_type=mipi&get_depth_output_fmt").await.unwrap(), r#"{"result":3}"#);
    }

    #[tokio::test]
    async fn download_reads_a_device_file_and_errors_when_missing() {
        let (ctl, xu) = control(&[]).await;
        xu.put_file("/data/camparam/Prgb.bin", &[1, 2, 3, 4]);
        assert_eq!(ctl.download("/data/camparam/Prgb.bin").await.unwrap(), vec![1, 2, 3, 4]);
        assert!(matches!(ctl.download("/data/nope.bin").await, Err(DriverError::Protocol(_))));
    }

    #[tokio::test]
    async fn a_long_query_goes_through_the_script_in_pieces() {
        // Longer than 59 bytes, so the shell writes it to a script piece by piece and runs `sh`.
        let mut query = String::from("cam_type=mipi&set_display_reso=1&&set_display_width=640&&set_display_height=512&&set_display_type=4&&padding=");
        while query.len() < 140 {
            query.push('x');
        }
        let xu = FakeXu::new();
        xu.set_answer(&query, r#"{"result":0}"#);
        let shell = UsbShell::with_piece_delay(xu.clone(), std::time::Duration::ZERO);
        let ctl = Control::with_transport(UsbControl::new(shell), "usb");
        assert_eq!(ctl.cgi(&query).await.unwrap(), r#"{"result":0}"#);
        // The script it went through removed itself.
        assert!(xu.paths().iter().all(|p| !p.starts_with("/tmp/.u")));
    }

    #[tokio::test]
    async fn a_query_containing_a_single_quote_round_trips_through_cgi() {
        let query = "cam_type=mipi&set_display_width='640";
        let (ctl, _) = control(&[(query, r#"{"result":0}"#)]).await;
        assert_eq!(ctl.cgi(query).await.unwrap(), r#"{"result":0}"#);
    }

    #[tokio::test(start_paused = true)]
    async fn a_query_with_no_answer_times_out() {
        let (ctl, _) = control(&[]).await;
        assert!(matches!(ctl.cgi("cam_type=unknown&query").await, Err(DriverError::Timeout)));
    }

    #[tokio::test]
    async fn a_short_command_rejects_nul() {
        let xu = FakeXu::new();
        let shell = UsbShell::new(xu);
        assert!(shell.command("echo a\0b").is_err());
    }
}
