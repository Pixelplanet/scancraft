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

/// The control plane over a [`UsbShell`]: the same queries as the HTTP [`crate::control::Control`],
/// executed by running the scanner's CGI as a root-shell command.
pub struct UsbControl<C: XuChannel> {
    shell: Arc<UsbShell<C>>,
    /// Distinguishes the temporary / result files of concurrent queries.
    next: AtomicU64,
}

impl<C: XuChannel + 'static> UsbControl<C> {
    pub fn new(shell: UsbShell<C>) -> Self {
        Self { shell: Arc::new(shell), next: AtomicU64::new(0) }
    }

    /// The shell command that runs one CGI query and leaves its finished answer at `out`. The `cd`
    /// is what the device's CGI expects; the query is single-quoted (a `'` in it is escaped as
    /// `'\''`). The CGI writes to `tmp`, then `mv` puts the answer into `out` in the same command,
    /// so `out` only appears once the CGI has finished and is never a partly written file — even
    /// though the device runs the command asynchronously and returns before it has finished.
    fn cgi_command(query: &str, tmp: &str, out: &str) -> String {
        let q = query.replace('\'', "'\\''");
        format!(
            "rm -f {tmp} {out}; cd /vendor/usr/bin; REQUEST_METHOD=GET QUERY_STRING='{q}' ./zx_cmd.cgi > {tmp}; mv {tmp} {out}"
        )
    }

    async fn run(&self, cmd: &str) -> Result<(), DriverError> {
        let shell = self.shell.clone();
        let cmd = cmd.to_string();
        task::spawn_blocking(move || shell.command(&cmd))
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
    async fn cgi_once(&self, query: &str) -> Result<Option<String>, DriverError> {
        let id = self.next.fetch_add(1, Ordering::Relaxed);
        let tmp = format!("/tmp/sc_q_{}_{}.tmp", super::process_nonce(), id);
        let out = format!("/tmp/sc_q_{}_{}.txt", super::process_nonce(), id);

        // One shell command: remove any stale files, run the CGI (its stdout to a temporary name),
        // then `mv` the finished answer into place. The answer file is only created by that `mv`
        // after the CGI has finished, so a non-empty read is always a complete answer; the device
        // runs each command asynchronously, so poll for it.
        self.run(&Self::cgi_command(query, &tmp, &out)).await?;
        let deadline = tokio::time::Instant::now() + CGI_TIMEOUT;
        loop {
            match self.read_file(&out).await {
                Ok(bytes) if !bytes.is_empty() => {
                    let _ = self.run(&format!("rm -f {tmp} {out}")).await;
                    let body = String::from_utf8_lossy(&bytes).into_owned();
                    return Ok((!is_busy_reply(&body)).then_some(body));
                }
                Ok(_) => {} // the CGI has not finished yet (the file is missing or empty)
                Err(e) => {
                    let _ = self.run(&format!("rm -f {tmp} {out}")).await;
                    return Err(e);
                }
            }
            if tokio::time::Instant::now() > deadline {
                let _ = self.run(&format!("rm -f {tmp} {out}")).await;
                return Err(DriverError::Timeout);
            }
            tokio::time::sleep(POLL_INTERVAL).await;
        }
    }

    async fn download(&self, path: &str) -> Result<Vec<u8>, DriverError> {
        let bytes = self.read_file(path).await?;
        if bytes.is_empty() {
            // An empty or missing file, like Wi-Fi's `{download:-3}`.
            return Err(DriverError::Protocol(format!("{path}: empty or missing")));
        }
        Ok(bytes)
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
    async fn a_query_runs_the_cgi_and_reads_the_answer() {
        let (ctl, xu) = usb().await;
        xu.set_answer("cam_type=mipi&get_depth_output_fmt", r#"{"result":3}"#);
        let body = ctl.cgi_once("cam_type=mipi&get_depth_output_fmt").await.unwrap().unwrap();
        assert_eq!(body, r#"{"result":3}"#);
        // The temporary / result files were cleaned up.
        assert!(xu.read_path(&format!("/tmp/sc_q_{}_0.txt", crate::usb::process_nonce())).is_empty());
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
