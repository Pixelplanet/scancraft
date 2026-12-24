//! A [`crate::control::ControlTransport`] over the USB shell: every `zx_cmd.cgi` query runs as a
//! shell command that invokes the device's own CGI, with the answer read back through the file
//! channel (see `docs/protocol/captures/2026-12-01-usb-streams.md` §1).

use super::shell::UsbShell;
use super::XuChannel;
use crate::control::{is_busy_reply, ControlTransport};
use async_trait::async_trait;
use scancraft_driver::DriverError;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;
use std::time::Duration;
use tokio::task;

/// How often and how long to poll for the CGI's answer file.
const POLL_INTERVAL: Duration = Duration::from_millis(50);
const CGI_TIMEOUT: Duration = Duration::from_secs(10);

/// Pause after a one-block DSP message, so the device (which runs blocks asynchronously) runs
/// them in order. Revo waits 10 ms after each laser setting; this is longer on purpose.
#[cfg(not(test))]
const PREISP_GAP: Duration = Duration::from_millis(150);
#[cfg(test)]
const PREISP_GAP: Duration = Duration::ZERO;
/// Revo's `Sleep(200)` before and after enabling the laser gate (`0xb04 1`,
/// `Camera::laserEnableCtrl`; its sdk.log shows ~250 ms around `0xb04 1` and ~50 ms around `0xb04 0`).
#[cfg(not(test))]
const LASER_GATE_GAP: Duration = Duration::from_millis(200);
#[cfg(test)]
const LASER_GATE_GAP: Duration = Duration::ZERO;

/// The control plane over a [`UsbShell`]: the same queries as the HTTP [`crate::control::Control`],
/// executed by running the scanner's CGI as a root-shell command.
pub struct UsbControl<C: XuChannel> {
    shell: Arc<UsbShell<C>>,
    /// Distinguishes the temporary / result files of concurrent queries.
    next: AtomicU64,
    /// The helper script on the device, written and read back once per connection.
    helper: tokio::sync::OnceCell<()>,
    /// This instance's part of the helper and answer file names ([`super::instance_tag`]).
    tag: String,
    /// Revo's Full-field exposure writes may go into a running stream ([`Self::with_live_camera`]).
    live_camera: bool,
}

/// Test switch `SCANCRAFT_USB_LIVE_EXPOSURE=1`: Full-field HD exposure changes (3000-5100 µs) go
/// into a running plain Full-field stream over USB, as Revo Scan sends them over HID (only with
/// the HID command route; [`crate::control::full_field_camera_write`]). Gain and Full-field +
/// Marker / Global Marker still wait for the next start. Off by default until a live check over USB
/// (report `docs/reports/2026-12-11-usb-missing-modes.md`, live step 1).
pub fn live_exposure_switch() -> bool {
    std::env::var_os("SCANCRAFT_USB_LIVE_EXPOSURE").is_some_and(|v| v == "1")
}

/// How long the helper script may take to appear on the device after it was written.
const HELPER_WAIT: Duration = Duration::from_secs(3);

impl<C: XuChannel + 'static> UsbControl<C> {
    pub fn new(shell: UsbShell<C>) -> Self {
        Self { shell: Arc::new(shell), next: AtomicU64::new(0), helper: tokio::sync::OnceCell::new(), tag: super::instance_tag(), live_camera: false }
    }

    /// Lets Revo's Full-field exposure writes ([`crate::control::full_field_camera_write`])
    /// go into a running stream, and nothing else. Takes effect only when the shell commands go as
    /// HID reports (Revo's route): over extension-unit selector 7 every message during a stream
    /// stays refused (the 2026-12-04 wedges were on selector 7).
    pub fn with_live_camera(mut self, on: bool) -> Self {
        self.live_camera = on;
        self
    }

    /// The helper script's path on the device (`/tmp` is a RAM disk, cleared by a reboot).
    fn helper_path(&self) -> String {
        format!("/tmp/.c{}", self.tag)
    }

    /// The answer file of query `id` (the helper builds the same name from its second argument).
    fn answer_path(&self, id: u64) -> String {
        format!("/tmp/.q{}_{id}", self.tag)
    }

    /// The helper script: `sh <helper> '<query>' <id>` runs the device's CGI (the `cd` is what it
    /// expects) with its stdout to a temporary name, then `mv` puts the answer at
    /// [`Self::answer_path`] in the same command, so the answer only appears once the CGI has
    /// finished and is never a partly written file, even though the device runs the command
    /// asynchronously and returns before it has finished. Writing the wrapper once keeps every
    /// query short: up to ~37 characters it goes to the device in one block instead of ~15 pieces
    /// (each query took ~470 ms that way, live 2026-12-03).
    fn helper_script(&self) -> String {
        // The stale answer is removed in the same job as the CGI: as a separate block it could
        // run after the CGI's `mv` (the device runs blocks asynchronously) and delete the answer.
        let out = format!("/tmp/.q{}_$2", self.tag);
        format!("rm -f {out} {out}.t; cd /vendor/usr/bin; REQUEST_METHOD=GET QUERY_STRING=\"$1\" ./zx_cmd.cgi > {out}.t; mv {out}.t {out}")
    }

    /// The shell command that runs one CGI query through the helper (a `'` in the query is
    /// escaped as `'\''`).
    fn cgi_command(&self, query: &str, id: u64) -> String {
        let q = query.replace('\'', "'\\''");
        format!("sh {} '{q}' {id}", self.helper_path())
    }

    /// Writes the helper script and waits until it reads back complete.
    async fn install_helper(&self) -> Result<(), DriverError> {
        let (shell, path, text) = (self.shell.clone(), self.helper_path(), self.helper_script());
        let write = {
            let (path, text) = (path.clone(), text.clone());
            move || shell.write_file(&path, &text)
        };
        task::spawn_blocking(write).await.map_err(|e| DriverError::Other(format!("USB shell worker: {e}")))?.map_err(DriverError::Io)?;
        let deadline = tokio::time::Instant::now() + HELPER_WAIT;
        loop {
            if self.read_file(&path).await? == text.as_bytes() {
                return Ok(());
            }
            if tokio::time::Instant::now() > deadline {
                return Err(DriverError::Protocol(format!("the USB control helper {path} did not appear on the scanner")));
            }
            tokio::time::sleep(POLL_INTERVAL).await;
        }
    }

    /// [`ControlTransport::preisp_direct`], given up after `limit` where the command route can.
    async fn preisp_block(&self, args: &str, limit: Option<Duration>) -> Option<Result<(), DriverError>> {
        let cmd = format!("echo s {args} > /dev/rk_preisp");
        if cmd.len() >= super::shell::BLOCK || args.contains(['\'', ';', '&', '|', '`', '$', '\n']) {
            return None;
        }
        let mut words = args.split_whitespace();
        let gate = words.next().is_some_and(|id| id.eq_ignore_ascii_case("0xb04")) && words.next().is_some_and(|v| v != "0");
        if gate {
            tokio::time::sleep(LASER_GATE_GAP).await;
        }
        let sent = self.run_within(&cmd, limit).await;
        tokio::time::sleep(if gate { LASER_GATE_GAP.max(PREISP_GAP) } else { PREISP_GAP }).await;
        Some(sent)
    }

    /// [`ControlTransport::cgi_once`] that waits at most `limit` for the answer.
    async fn query(&self, query: &str, limit: Duration) -> Result<Option<String>, DriverError> {
        self.helper.get_or_try_init(|| self.install_helper()).await?;
        let id = self.next.fetch_add(1, Ordering::Relaxed);
        let out = self.answer_path(id);
        let cleanup = format!("rm -f {out} {out}.t");

        // The helper removes a stale answer of the same name, runs the CGI and writes the answer
        // file only after the CGI has finished, so a non-empty read is always a complete answer;
        // the device runs each command asynchronously, so poll for it.
        self.run(&self.cgi_command(query, id)).await?;
        let deadline = tokio::time::Instant::now() + limit;
        loop {
            match self.read_file(&out).await {
                Ok(bytes) if !bytes.is_empty() => {
                    let _ = self.run(&cleanup).await;
                    let body = String::from_utf8_lossy(&bytes).into_owned();
                    return Ok((!is_busy_reply(&body)).then_some(body));
                }
                Ok(_) => {} // the CGI has not finished yet (the file is missing or empty)
                Err(e) => {
                    let _ = self.run(&cleanup).await;
                    return Err(e);
                }
            }
            if tokio::time::Instant::now() > deadline {
                let _ = self.run(&cleanup).await;
                return Err(DriverError::Timeout);
            }
            tokio::time::sleep(POLL_INTERVAL).await;
        }
    }

    async fn run(&self, cmd: &str) -> Result<(), DriverError> {
        self.run_within(cmd, None).await
    }

    /// Runs a command; the transfer itself ends within `limit` ([`super::CommandSink::send_within`]),
    /// so nothing is left behind that could reach the scanner later.
    async fn run_within(&self, cmd: &str, limit: Option<Duration>) -> Result<(), DriverError> {
        let shell = self.shell.clone();
        let cmd = cmd.to_string();
        task::spawn_blocking(move || shell.command_within(&cmd, limit))
            .await
            .map_err(|e| DriverError::Other(format!("USB shell worker: {e}")))?
            .map_err(DriverError::Io)
    }

    async fn read_file(&self, path: &str) -> Result<Vec<u8>, DriverError> {
        let shell = self.shell.clone();
        let path = path.to_string();
        task::spawn_blocking(move || shell.read_file(&path))
            .await
            .map_err(|e| DriverError::Other(format!("USB file worker: {e}")))?
            .map_err(DriverError::Io)
    }
}

#[async_trait]
impl<C: XuChannel + 'static> ControlTransport for UsbControl<C> {
    fn safe_during_stream(&self) -> bool {
        false
    }

    fn preisp_during_stream(&self, args: &str) -> bool {
        self.live_camera && self.shell.command_route() == "HID" && crate::control::full_field_camera_write(args)
    }

    /// A DSP message as one shell block (`echo s <args> > /dev/rk_preisp`) instead of a CGI round
    /// trip. With the HID interface open the block is one `TRANS_CMD` report, which is how Revo
    /// Scan sends every DSP message to a POP 4 (`super::hid`); otherwise it is one selector-7
    /// block. Laser starts over selector 7 wedged the extension unit about one run in four on
    /// 2026-12-06 (capture note §10), with CGI queries and with single blocks alike. No reply:
    /// the CGI's only said the shell ran. The device runs commands asynchronously, so the next
    /// message waits [`PREISP_GAP`] to keep the order; enabling the laser gate (`0xb04` with a
    /// non-zero value) gets Revo's 200 ms before and after.
    async fn preisp_direct(&self, args: &str) -> Option<Result<(), DriverError>> {
        self.preisp_block(args, None).await
    }

    async fn preisp_direct_try(&self, args: &str, limit: Duration) -> Option<Result<(), DriverError>> {
        self.preisp_block(args, Some(limit)).await
    }

    async fn cgi_once(&self, query: &str) -> Result<Option<String>, DriverError> {
        self.query(query, CGI_TIMEOUT).await
    }

    async fn cgi_try(&self, query: &str, limit: Duration) -> Result<Option<String>, DriverError> {
        self.query(query, limit).await
    }

    /// The reboot write-only ([`ControlTransport::cgi_send_only`]): the helper runs the CGI as
    /// a shell command and the scanner restarts before any answer could be read back, so only
    /// the write counts. A refused write — or a helper that could not be installed — is an
    /// error: the scanner runs on and an owed stop stays owed (warnings review, scanner-8).
    /// A write the device took is "sent", without waiting for an answer that never comes; the
    /// answer file the helper would write is left in /tmp, which the reboot clears.
    async fn cgi_send_only(&self, query: &str) -> Option<Result<(), DriverError>> {
        let sent = async {
            self.helper.get_or_try_init(|| self.install_helper()).await?;
            let id = self.next.fetch_add(1, Ordering::Relaxed);
            self.run(&self.cgi_command(query, id)).await
        }
        .await;
        Some(sent)
    }

    async fn download(&self, path: &str) -> Result<Vec<u8>, DriverError> {
        let bytes = self.read_file(path).await?;
        if bytes.is_empty() {
            // An empty or missing file, like Wi-Fi's `{download:-3}`.
            return Err(DriverError::Protocol(format!("{path}: empty or missing")));
        }
        Ok(bytes)
    }

    /// The file channel gives no bytes for a missing file and for an empty one alike; both count
    /// as "not there" (for the Wi-Fi files an empty file means the same as a missing one: the
    /// boot script's defaults). A failure of the channel itself is an error.
    async fn download_if_present(&self, path: &str) -> Result<Option<Vec<u8>>, DriverError> {
        let bytes = self.read_file(path).await?;
        Ok((!bytes.is_empty()).then_some(bytes))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::usb::fake::FakeXu;

    async fn usb() -> (UsbControl<FakeXu>, FakeXu) {
        let xu = FakeXu::new();
        let shell = UsbShell::with_piece_delay(xu.clone(), Duration::ZERO);
        (UsbControl::new(shell), xu)
    }

    #[tokio::test]
    async fn usb_control_is_not_safe_during_a_stream() {
        let (ctl, _xu) = usb().await;
        assert!(!ctl.safe_during_stream(), "a query during the USB laser stream wedged the scanner");
        assert!(crate::control::Control::with_transport(ctl, "usb").safe_during_stream() == false);
    }

    /// Only Revo's Full-field exposure writes may go into a running stream, only over HID and
    /// only with the switch on; the laser exposure, the frame time, queries and everything else
    /// stay refused.
    #[tokio::test]
    async fn only_revo_full_field_exposure_writes_may_go_into_a_usb_stream_over_hid() {
        let xu = FakeXu::new();
        let hid = || UsbShell::with_piece_delay(xu.clone(), Duration::ZERO).with_commands(Arc::new(crate::usb::fake::FakeHid(xu.clone())));
        let allowed = ["0x488 1", "0x488 0", "0x911 4600", "0x911 3000", "0x911 5100", "0xb07 0"];
        let refused = [
            "0xb08 951",
            "0x910 7000",
            "0xb04 1",
            "0xb04 0",
            "0x483",
            "0x701 1",
            "0xb07 38",
            "0x488 2",
            "0x911",
            "0x911 0x1000",
            "0x911 3000 1",
            "0x911 3000; reboot",
            // Gain: not in Revo's USB log during a stream.
            "0x903 0x20",
            "0x903 32",
            // Exposure outside Revo's live 3000-5100 µs (beyond the 7000 µs frame time above).
            "0x911 2999",
            "0x911 5101",
            "0x911 8000",
            "0x911 20000",
            "0x911 42000",
            "0x911 99999",
            "0x3001 6",
            "0xa04 1",
            "",
        ];
        let on = UsbControl::new(hid()).with_live_camera(true);
        assert!(!on.safe_during_stream(), "the general rule stays: nothing during a USB stream");
        for m in allowed {
            assert!(on.preisp_during_stream(m), "{m}");
        }
        for m in refused {
            assert!(!on.preisp_during_stream(m), "{m}");
        }
        let ctl = crate::control::Control::with_transport(UsbControl::new(hid()).with_live_camera(true), "usb");
        assert!(ctl.full_field_camera_live());
        // Switch off (the default), or on selector 7: nothing goes.
        let off = crate::control::Control::with_transport(UsbControl::new(hid()), "usb");
        let xu7 = UsbControl::new(UsbShell::with_piece_delay(xu.clone(), Duration::ZERO)).with_live_camera(true);
        for m in allowed {
            assert!(!off.preisp_during_stream(m), "{m}: switch off");
            assert!(!xu7.preisp_during_stream(m), "{m}: selector 7");
        }
        assert!(!off.full_field_camera_live());
    }

    #[tokio::test]
    async fn a_query_runs_the_cgi_and_reads_the_answer() {
        let (ctl, xu) = usb().await;
        xu.set_answer("cam_type=mipi&get_depth_output_fmt", r#"{"result":3}"#);
        let body = ctl.cgi_once("cam_type=mipi&get_depth_output_fmt").await.unwrap().unwrap();
        assert_eq!(body, r#"{"result":3}"#);
        // Only the helper script is left on the device: answer files and scripts are removed.
        assert_eq!(xu.paths(), vec![ctl.helper_path()]);
    }

    #[tokio::test]
    async fn a_dsp_message_is_one_block_and_still_in_the_transcript() {
        let (usb, xu) = usb().await;
        let ctl = crate::control::Control::with_transport(usb, "usb");
        ctl.start_transcript();
        let before = xu.shell_blocks();
        ctl.preisp("0x910 33000").await.unwrap();
        assert_eq!(xu.shell_blocks() - before, 1, "one selector-7 block, no CGI round trip");
        assert!(String::from_utf8_lossy(&xu.read_path("/dev/rk_preisp")).contains("s 0x910 33000"));
        let sent = ctl.take_transcript();
        assert!(sent.iter().any(|q| q.contains("echo%20s%200x910%2033000")), "{sent:?}");
        // Too long for one block: the CGI path.
        let long = format!("0x707 {}", "1 ".repeat(30));
        xu.set_answer(&crate::protocol::RevopointCgiEndpoints::system_cmd_query(&format!("echo s {long} > /dev/rk_preisp")), r#"{"return":0}"#);
        let before = xu.shell_blocks();
        let _ = ctl.preisp(&long).await;
        assert!(xu.shell_blocks() - before > 1);
    }

    #[tokio::test]
    async fn with_hid_a_dsp_message_and_a_query_go_as_reports() {
        let xu = FakeXu::new();
        let shell = UsbShell::with_piece_delay(xu.clone(), Duration::ZERO).with_commands(Arc::new(crate::usb::fake::FakeHid(xu.clone())));
        let ctl = crate::control::Control::with_transport(UsbControl::new(shell), "usb");
        ctl.preisp("0xb04 1").await.unwrap();
        assert!(String::from_utf8_lossy(&xu.read_path("/dev/rk_preisp")).contains("s 0xb04 1"));
        xu.set_answer("cam_type=mipi&get_depth_output_fmt", r#"{"result":3}"#);
        assert_eq!(ctl.cgi("cam_type=mipi&get_depth_output_fmt").await.unwrap(), r#"{"result":3}"#);
        assert_eq!(xu.shell_blocks(), 0, "nothing on selector 7");
        assert!(xu.hid_reports() >= 3);
    }

    #[tokio::test]
    async fn the_helper_is_written_once_and_a_short_query_is_one_block() {
        let (ctl, xu) = usb().await;
        xu.set_answer_sequence("cam_type=mipi&get_depth_output_fmt", &[r#"{"result":3}"#, r#"{"result":3}"#]);
        ctl.cgi_once("cam_type=mipi&get_depth_output_fmt").await.unwrap();
        assert_eq!(xu.read_path(&ctl.helper_path()), ctl.helper_script().into_bytes());
        let before = xu.shell_blocks();
        ctl.cgi_once("cam_type=mipi&get_depth_output_fmt").await.unwrap();
        // Run the query, remove the answer: two blocks, no pieces.
        assert_eq!(xu.shell_blocks() - before, 2);
    }

    #[tokio::test]
    async fn two_instances_on_one_device_use_their_own_files() {
        let xu = FakeXu::new();
        let a = UsbControl::new(UsbShell::with_piece_delay(xu.clone(), Duration::ZERO));
        let b = UsbControl::new(UsbShell::with_piece_delay(xu.clone(), Duration::ZERO));
        assert_ne!(a.helper_path(), b.helper_path());
        assert_ne!(a.answer_path(0), b.answer_path(0));
    }

    #[tokio::test]
    async fn a_long_query_goes_through_a_script_that_removes_itself() {
        let (ctl, xu) = usb().await;
        let query = "system_cmd=echo%20s%200x707%20250%20500%20%3E%20/dev/rk_preisp";
        xu.set_answer(query, r#"{"return":0}"#);
        assert_eq!(ctl.cgi_once(query).await.unwrap().unwrap(), r#"{"return":0}"#);
        assert_eq!(xu.paths(), vec![ctl.helper_path()]);
    }

    #[tokio::test]
    async fn a_busy_answer_becomes_ok_none() {
        let (ctl, xu) = usb().await;
        xu.set_answer("cam_type=mipi&set_depth_output_fmt=3", "503 Service Unavailable ----please wait");
        assert!(ctl.cgi_once("cam_type=mipi&set_depth_output_fmt=3").await.unwrap().is_none());
    }

    #[tokio::test]
    async fn a_query_containing_a_single_quote_round_trips() {
        let (ctl, xu) = usb().await;
        let query = "cam_type=mipi&set_display_width='640";
        xu.set_answer(query, r#"{"result":0}"#);
        assert_eq!(ctl.cgi_once(query).await.unwrap().unwrap(), r#"{"result":0}"#);
    }

    #[tokio::test]
    async fn download_returns_bytes_and_errors_when_missing() {
        let (ctl, xu) = usb().await;
        xu.put_file("/data/camparam/Prgb.bin", &[9, 8, 7]);
        assert_eq!(ctl.download("/data/camparam/Prgb.bin").await.unwrap(), vec![9, 8, 7]);
        assert!(matches!(ctl.download("/data/missing.bin").await, Err(DriverError::Protocol(_))));
    }

    #[tokio::test(start_paused = true)]
    async fn a_query_with_no_answer_times_out() {
        let (ctl, _) = usb().await;
        assert!(matches!(ctl.cgi_once("cam_type=unknown").await, Err(DriverError::Timeout)));
    }
}
