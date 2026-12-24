//! Control plane of the POP 4: commands, `rk_preisp` register writes, and the firmware's quirks
//! (busy replies, asynchronous format switches).
//!
//! The device answers every `zx_cmd.cgi` query over HTTP today, and over USB the same CGI runs as
//! a shell command (see [`crate::usb`]). The seam is [`ControlTransport`]: `Control` keeps all of
//! its public methods and their behaviour, and only "execute one query" / "download one file" are
//! swapped per link.

use crate::protocol::RevopointCgiEndpoints;
use async_trait::async_trait;
use scancraft_driver::DriverError;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use tokio::time::Duration;

/// Executes one `zx_cmd.cgi` query and downloads device files over one link (HTTP or USB).
#[async_trait]
pub trait ControlTransport: Send + Sync {
    /// One `zx_cmd.cgi` request; `Ok(None)` when the firmware reports it is busy (either as
    /// `503` or as a `503 Service Unavailable ----please wait` body).
    async fn cgi_once(&self, query: &str) -> Result<Option<String>, DriverError>;

    /// Downloads a device file as bytes. A missing file is an error (over HTTP the device answers
    /// `{download:-3}`).
    async fn download(&self, path: &str) -> Result<Vec<u8>, DriverError>;

    /// Like [`Self::cgi_once`] for a query that carries private data (Wi-Fi names and passwords,
    /// `docs/protocol/wifi-modes.md`): nothing of the query reaches the log, and an error names
    /// only `label` and the kind of failure. The default runs [`Self::cgi_once`] and keeps only
    /// the error's kind; a transport whose own `cgi_once` logs the query overrides it.
    async fn cgi_once_quiet(&self, query: &str, label: &str) -> Result<Option<String>, DriverError> {
        self.cgi_once(query).await.map_err(|e| quiet_error(&e, label))
    }

    /// Downloads a device file; `Ok(None)` only when the device says the file is not there
    /// (`{download:-3}` over HTTP). Every other failure (no answer, busy, a broken reply) is an
    /// error, so a caller never takes "could not read" for "missing". The default treats any
    /// failure as an error.
    async fn download_if_present(&self, path: &str) -> Result<Option<Vec<u8>>, DriverError> {
        self.download(path).await.map(Some)
    }

    /// Whether control queries may be sent while a media stream runs (after its setup). Over USB
    /// `0xb08` sent during the laser stream stopped it and left the extension unit dead until a power cycle
    /// (2026-12-04, `docs/protocol/captures/2026-12-04-usb-modes.md`).
    fn safe_during_stream(&self) -> bool {
        true
    }

    /// Whether the DSP message `args` may go out while a stream runs, on a link where
    /// [`Self::safe_during_stream`] is false in general. The default allows exactly what
    /// [`Self::safe_during_stream`] allows. The USB link narrows it to Revo's Full-field exposure
    /// writes over HID ([`full_field_camera_write`]) when that is switched on.
    fn preisp_during_stream(&self, _args: &str) -> bool {
        self.safe_during_stream()
    }

    /// Sends one DSP message (`echo s <args> > /dev/rk_preisp`) the shortest way the link has, or
    /// `None` to send it as a CGI `system_cmd` query. Over USB a query is a script written in
    /// pieces plus polled reads of the answer file (~20 extension-unit transfers, ~0.4 s); the
    /// message alone fits one block ([`crate::usb::UsbControl`]).
    async fn preisp_direct(&self, _args: &str) -> Option<Result<(), DriverError>> {
        None
    }

    /// One try of [`Self::cgi_once`], given up after `limit` and never repeated by the link: for
    /// the stop sequence, where the next message must not wait long for a scanner that is silent.
    async fn cgi_try(&self, query: &str, limit: Duration) -> Result<Option<String>, DriverError> {
        tokio::time::timeout(limit, self.cgi_once(query)).await.unwrap_or(Err(DriverError::Timeout))
    }

    /// One try of [`Self::preisp_direct`] that the link ends after about `limit`. A link that
    /// cannot call a transfer off waits for it instead: a message left behind could reach the
    /// scanner after the stop, in somebody else's stream.
    async fn preisp_direct_try(&self, args: &str, _limit: Duration) -> Option<Result<(), DriverError>> {
        self.preisp_direct(args).await
    }

    /// Sends a query whose answer may never come because the scanner restarts right after
    /// taking it (the `reboot` of [`Control::reboot_now`]): `Some(Ok(()))` when the scanner
    /// took the command, `Some(Err(..))` when it did not, or `None` to let the caller apply
    /// the usual rule — an answer, a broken connection or a timeout count as sent, "busy" is
    /// retried, a broken reply is an error. The default is `None` (the HTTP link answers
    /// queries normally, and its client repeats a request up to three times, so a refused
    /// connection can follow a first try the scanner did take). A link whose write is all
    /// that counts overrides this: over USB the shell gives no answer after a reboot, and a
    /// refused write must not be reported as sent — before, it reached `reboot_now` as
    /// `DriverError::Io` and the arm for a broken connection counted it as success, so a
    /// restart whose reboot write was refused was reported as done and cleared an owed stop
    /// (warnings review, scanner-8).
    async fn cgi_send_only(&self, _query: &str) -> Option<Result<(), DriverError>> {
        None
    }
}

/// How long the stop sequence tries. The normal answer takes a few milliseconds.
#[derive(Clone, Copy, Debug)]
pub struct StopLimits {
    /// Each message in the first round.
    pub first: Duration,
    /// Each message in the rounds after it, for those that failed.
    pub again: Duration,
    /// All those rounds together; a scanner that answers "busy" at once gets several.
    pub rounds: Duration,
    /// `close_stream_all`, repeated while it fails.
    pub close: Duration,
}

impl StopLimits {
    /// About 16 s when the scanner answers nothing at all.
    pub const NORMAL: StopLimits =
        StopLimits { first: Duration::from_secs(1), again: Duration::from_secs(2), rounds: Duration::from_secs(8), close: Duration::from_secs(3) };
}

/// What became of the stop sequence ([`Control::turn_off_emitters`]).
#[must_use]
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct StopOutcome {
    /// The messages that switch the light off and did not get through, with the last error.
    pub light_missing: Vec<(String, String)>,
    /// Why `close_stream_all` did not get through.
    pub close_failed: Option<String>,
}

impl StopOutcome {
    /// Everything got through: no stop is owed any more.
    pub fn complete(&self) -> bool {
        self.light_missing.is_empty() && self.close_failed.is_none()
    }

    /// An error when the stop did not get through completely: a message that switches the light off
    /// is missing (the light may still be on), or `close_stream_all` did not get through (the
    /// streams may still be open; second review, finding 11 — before, that was only in the log
    /// and the stop said Ok). (Over USB "through" means that the scanner took the message; it
    /// sends no answer.)
    pub fn light_off(&self) -> Result<(), DriverError> {
        if let Some((_, why)) = self.light_missing.first() {
            let which: Vec<&str> = self.light_missing.iter().map(|(m, _)| m.as_str()).collect();
            return Err(DriverError::ConnectionFailed(format!("the scanner did not confirm the stop, its light may still be on ({}: {why})", which.join(", "))));
        }
        if let Some(why) = &self.close_failed {
            return Err(DriverError::ConnectionFailed(format!("the scanner did not confirm close_stream_all ({why}); its streams may still be open")));
        }
        Ok(())
    }
}

/// The HTTP (Wi-Fi) transport: `zx_cmd.cgi?<query>` over reqwest.
pub struct HttpControl {
    http: reqwest::Client,
    endpoints: RevopointCgiEndpoints,
}

impl HttpControl {
    pub fn new(ip: &str) -> Result<Self, DriverError> {
        let http = reqwest::Client::builder()
            .timeout(Duration::from_secs(3))
            .build()
            .map_err(|e| DriverError::Other(e.to_string()))?;
        Ok(Self { http, endpoints: RevopointCgiEndpoints::new(ip) })
    }

    /// The same transport with a longer request limit, for tests whose fake scanner runs a real
    /// shell per query: on a loaded machine that can outlast the 3 s limit, and the retry would
    /// then run a command twice.
    #[cfg(test)]
    pub(crate) fn with_timeout(ip: &str, timeout: Duration) -> Result<Self, DriverError> {
        let http = reqwest::Client::builder().timeout(timeout).build().map_err(|e| DriverError::Other(e.to_string()))?;
        Ok(Self { http, endpoints: RevopointCgiEndpoints::new(ip) })
    }
}

impl HttpControl {
    /// The request for one query, exactly as [`ControlTransport::cgi_once`] sends it: reqwest /
    /// `url` percent-encode some characters of the query again (`'` becomes `%27` in an http
    /// query), and this firmware's CGI does not decode those, so tests check the final URL.
    pub fn request(&self, query: &str) -> Result<reqwest::Request, DriverError> {
        self.http.get(format!("{}?{query}", self.endpoints.base_url)).build().map_err(|e| DriverError::Protocol(e.without_url().to_string()))
    }

    /// Sends `query`, retrying a failed send (a running 5-8 MB/s stream can starve a control
    /// request; they are idempotent). `label` is what logs and errors call the query.
    async fn send(&self, query: &str, label: &str, quiet: bool) -> Result<Option<String>, DriverError> {
        // In quiet mode no message holds the query or the URL (reqwest's error repeats it).
        let describe = |e: reqwest::Error| if quiet { e.without_url().to_string() } else { e.to_string() };
        let mut attempt = 0;
        let resp = loop {
            let request = self.request(query).map_err(|e| if quiet { quiet_error(&e, label) } else { e })?;
            match self.http.execute(request).await {
                Ok(resp) => break resp,
                Err(e) if attempt < 3 => {
                    attempt += 1;
                    log::warn!("{label}: {} (retry {attempt})", describe(e));
                    tokio::time::sleep(Duration::from_millis(200)).await;
                }
                Err(e) => return Err(DriverError::ConnectionFailed(format!("{label}: {}", describe(e)))),
            }
        };
        read_reply(resp, label, describe).await
    }
}

/// The body of a control reply, `Ok(None)` for "busy".
async fn read_reply(resp: reqwest::Response, label: &str, describe: impl Fn(reqwest::Error) -> String) -> Result<Option<String>, DriverError> {
    if resp.status() == reqwest::StatusCode::SERVICE_UNAVAILABLE {
        return Ok(None);
    }
    let resp = resp.error_for_status().map_err(|e| DriverError::Protocol(format!("{label}: {}", describe(e))))?;
    let body = resp.text().await.map_err(|e| DriverError::Protocol(format!("{label}: {}", describe(e))))?;
    Ok((!is_busy_reply(&body)).then_some(body))
}

#[async_trait]
impl ControlTransport for HttpControl {
    async fn cgi_once(&self, query: &str) -> Result<Option<String>, DriverError> {
        self.send(query, query, false).await
    }

    async fn cgi_try(&self, query: &str, limit: Duration) -> Result<Option<String>, DriverError> {
        let mut request = self.request(query)?;
        *request.timeout_mut() = Some(limit);
        let resp = self.http.execute(request).await.map_err(|e| if e.is_timeout() { DriverError::Timeout } else { DriverError::ConnectionFailed(e.to_string()) })?;
        read_reply(resp, query, |e| e.to_string()).await
    }

    async fn cgi_once_quiet(&self, query: &str, label: &str) -> Result<Option<String>, DriverError> {
        self.send(query, label, true).await
    }

    async fn download(&self, path: &str) -> Result<Vec<u8>, DriverError> {
        self.download_if_present(path).await?.ok_or_else(|| DriverError::Protocol(format!("{path}: {{download:-3}} (no such file)")))
    }

    async fn download_if_present(&self, path: &str) -> Result<Option<Vec<u8>>, DriverError> {
        let url = format!("{}?download={path}", self.endpoints.base_url);
        let resp = self.http.get(&url).send().await.map_err(|e| DriverError::ConnectionFailed(format!("{path}: {e}")))?;
        let resp = resp.error_for_status().map_err(|e| DriverError::Protocol(format!("{path}: {e}")))?;
        let body = resp.bytes().await.map_err(|e| DriverError::Protocol(format!("{path}: {e}")))?.to_vec();
        download_reply(path, body)
    }
}

/// Sorts a `download=` reply: the file, "no such file" (`{download:-3}`), or an error (another
/// `{download:` code, a busy reply).
pub(crate) fn download_reply(path: &str, body: Vec<u8>) -> Result<Option<Vec<u8>>, DriverError> {
    let head = String::from_utf8_lossy(&body[..body.len().min(64)]).into_owned();
    if head.replace(' ', "").starts_with("{download:-3}") {
        return Ok(None);
    }
    if body.starts_with(b"{download:") || is_busy_reply(&head) {
        return Err(DriverError::Protocol(format!("{path}: {head}")));
    }
    Ok(Some(body))
}

/// An error that keeps only the kind of `e` and `label`: for queries with private data, whose
/// error texts may repeat the query.
pub(crate) fn quiet_error(e: &DriverError, label: &str) -> DriverError {
    match e {
        DriverError::Timeout => DriverError::Protocol(format!("{label}: no answer in time")),
        DriverError::DeviceBusy => DriverError::DeviceBusy,
        DriverError::ConnectionFailed(_) => DriverError::ConnectionFailed(format!("{label}: the request failed")),
        DriverError::Io(io) => DriverError::Protocol(format!("{label}: I/O error ({:?})", io.kind())),
        DriverError::DeviceNotFound(_) => DriverError::DeviceNotFound(label.to_string()),
        DriverError::Protocol(_) | DriverError::InvalidParameter(_) | DriverError::Other(_) => {
            DriverError::Protocol(format!("{label}: the scanner's answer was not usable"))
        }
    }
}

/// Cheap to clone; every mode stream gets one to configure the device.
#[derive(Clone)]
pub struct Control {
    transport: Arc<dyn ControlTransport>,
    pub ip: String,
    /// While `Some`, every control query sent (shared by all clones): the setup of a stream as
    /// it was actually sent, for the capture record ([`Control::start_transcript`]).
    transcript: Arc<std::sync::Mutex<Option<Vec<String>>>>,
    /// Set while a start configures the DSP ([`Control::stop_messages_when`]).
    called_off: Arc<std::sync::Mutex<Option<Arc<AtomicBool>>>>,
}

impl Control {
    /// The HTTP (Wi-Fi) control plane for `ip`.
    pub fn new(ip: &str) -> Result<Self, DriverError> {
        Ok(Self::with_transport(HttpControl::new(ip)?, ip))
    }

    /// A control plane over an injected transport (e.g. the USB shell); `ip` is only a label used
    /// by Wi-Fi callers to reach the media stream and the IMU port.
    pub fn with_transport(transport: impl ControlTransport + 'static, ip: &str) -> Self {
        Self { transport: Arc::new(transport), ip: ip.to_string(), transcript: Default::default(), called_off: Default::default() }
    }

    /// See [`ControlTransport::safe_during_stream`].
    pub fn safe_during_stream(&self) -> bool {
        self.transport.safe_during_stream()
    }

    /// See [`ControlTransport::preisp_during_stream`].
    pub fn preisp_during_stream(&self, args: &str) -> bool {
        self.transport.preisp_during_stream(args)
    }

    /// Whether the Full-field exposure writes ([`full_field_camera_write`]) may go into a running
    /// stream on this link (Wi-Fi: always; USB: only over HID with the switch on).
    pub fn full_field_camera_live(&self) -> bool {
        ["0x488 1", "0x911 3000", "0xb07 0"].iter().all(|m| self.preisp_during_stream(m))
    }

    /// Until this is called with `None`, [`Self::preisp`] sends nothing once `called_off` is set (it
    /// is an error then). The stop sequence is not held up by it.
    pub(crate) fn stop_messages_when(&self, called_off: Option<Arc<AtomicBool>>) {
        *self.called_off.lock().unwrap() = called_off;
    }

    /// Starts keeping every control query sent from now on (a running transcript is restarted).
    pub fn start_transcript(&self) {
        if let Ok(mut t) = self.transcript.lock() {
            *t = Some(Vec::new());
        }
    }

    /// Ends the transcript and returns the queries sent since [`Self::start_transcript`].
    pub fn take_transcript(&self) -> Vec<String> {
        self.transcript.lock().ok().and_then(|mut t| t.take()).unwrap_or_default()
    }

    fn note(&self, query: &str) {
        if let Ok(mut t) = self.transcript.lock() {
            if let Some(list) = t.as_mut().filter(|l| l.len() < 2000) {
                list.push(query.to_string());
            }
        }
    }

    /// Issues a `zx_cmd.cgi` query, retrying while the firmware reports it is busy.
    pub async fn cgi(&self, query: &str) -> Result<String, DriverError> {
        for _ in 0..20 {
            if let Some(body) = self.cgi_once(query).await? {
                return Ok(body);
            }
            tokio::time::sleep(Duration::from_millis(400)).await;
        }
        Err(DriverError::DeviceBusy)
    }

    /// One `zx_cmd.cgi` request; `Ok(None)` when the firmware says it is busy.
    pub async fn cgi_once(&self, query: &str) -> Result<Option<String>, DriverError> {
        self.note(query);
        let t = std::time::Instant::now();
        let r = self.transport.cgi_once(query).await;
        // Per-query timing (over USB every query is a shell round trip).
        log::trace!("cgi {} ms: {query}", t.elapsed().as_millis());
        r
    }

    /// [`Self::cgi`] for a query with private data (see [`ControlTransport::cgi_once_quiet`]):
    /// not kept in the transcript, not traced, errors name only `label`.
    pub async fn cgi_quiet(&self, query: &str, label: &str) -> Result<String, DriverError> {
        for _ in 0..20 {
            if let Some(body) = self.transport.cgi_once_quiet(query, label).await? {
                return Ok(body);
            }
            tokio::time::sleep(Duration::from_millis(400)).await;
        }
        Err(DriverError::DeviceBusy)
    }

    /// Downloads a device file as bytes. A missing file is an error.
    pub async fn download(&self, path: &str) -> Result<Vec<u8>, DriverError> {
        self.transport.download(path).await
    }

    /// See [`ControlTransport::download_if_present`].
    pub async fn download_if_present(&self, path: &str) -> Result<Option<Vec<u8>>, DriverError> {
        self.transport.download_if_present(path).await
    }

    /// `cgi` that must answer `result: 0`.
    pub async fn cgi_ok(&self, query: &str) -> Result<(), DriverError> {
        expect_ok(self.cgi(query).await?)
    }

    /// Sends a message to the DSP: `echo s <args> > /dev/rk_preisp` (`<args>` = message id and
    /// values, e.g. `0x911 3000`). The reply only says the shell command ran, not that the DSP
    /// accepted the message; its own verdict is in the kernel log (device-internals.md).
    /// Writes are spaced: back-to-back exposure writes have stalled the stream (prior-art.md).
    pub async fn preisp(&self, args: &str) -> Result<(), DriverError> {
        if self.called_off.lock().unwrap().as_ref().is_some_and(|c| c.load(Ordering::SeqCst)) {
            return Err(DriverError::Other("the start was stopped".into()));
        }
        let query = RevopointCgiEndpoints::system_cmd_query(&format!("echo s {args} > /dev/rk_preisp"));
        let t = std::time::Instant::now();
        if let Some(sent) = self.transport.preisp_direct(args).await {
            // The capture record keeps the same query text whichever way it went.
            self.note(&query);
            log::trace!("preisp {} ms (one block): {args}", t.elapsed().as_millis());
            return sent;
        }
        let body = self.cgi(&query).await?;
        tokio::time::sleep(PREISP_PAUSE).await;
        preisp_reply(args, &body)
    }

    /// [`Self::preisp`] tried once, for at most about `limit`; a busy scanner is an error.
    async fn preisp_try(&self, args: &str, limit: Duration) -> Result<(), DriverError> {
        let query = RevopointCgiEndpoints::system_cmd_query(&format!("echo s {args} > /dev/rk_preisp"));
        self.note(&query);
        if let Some(sent) = self.transport.preisp_direct_try(args, limit).await {
            return sent;
        }
        let body = self.transport.cgi_try(&query, limit).await?.ok_or(DriverError::DeviceBusy)?;
        tokio::time::sleep(PREISP_PAUSE).await;
        preisp_reply(args, &body)
    }

    /// `close_stream_all` tried once, for at most `limit`.
    async fn close_streams_try(&self, limit: Duration) -> Result<(), DriverError> {
        const QUERY: &str = "close_stream_all";
        self.note(QUERY);
        self.transport.cgi_try(QUERY, limit).await?.map(|_| ()).ok_or(DriverError::DeviceBusy)
    }

    /// Selects the MIPI stream format and waits until the firmware has actually switched.
    pub async fn set_stream_format(&self, output_fmt: u32, display_type: u32, width: u32, height: u32) -> Result<(), DriverError> {
        // Revo's order (capture 2026-11-01): display geometry first, then the output format. The
        // format switch rebuilds the device pipeline with the display type current at that moment;
        // the other order left a Full-field frame layout inside the Hybrid container (hybrid.md).
        // Development: SCANCRAFT_FMT_FIRST=1 restores the old (wrong) order for A/B tests.
        let fmt_first = std::env::var_os("SCANCRAFT_FMT_FIRST").is_some();
        if fmt_first {
            self.cgi_ok(&format!("cam_type=mipi&set_depth_output_fmt={output_fmt}")).await?;
        }
        self.cgi_ok(&format!(
            "cam_type=mipi&set_display_reso=1&&set_display_width={width}&&set_display_height={height}&&set_display_type={display_type}"
        ))
        .await?;
        if !fmt_first {
            self.cgi_ok(&format!("cam_type=mipi&set_depth_output_fmt={output_fmt}")).await?;
        }
        self.wait_for_output_fmt(output_fmt).await
    }

    /// The firmware applies `set_depth_output_fmt` on a background thread: `get_depth_output_fmt`
    /// reports the new value at once, then the device answers "busy" for ~2 s while it switches.
    /// A stream opened before that finishes carries the old plane layout, so wait it out.
    pub async fn wait_for_output_fmt(&self, fmt: u32) -> Result<(), DriverError> {
        let deadline = tokio::time::Instant::now() + Duration::from_secs(8);
        let mut settled = 0;
        tokio::time::sleep(Duration::from_millis(600)).await;
        while settled < 3 {
            if tokio::time::Instant::now() > deadline {
                return Err(DriverError::Timeout);
            }
            // What matters is that the device stopped answering "busy". The value itself is not
            // reliable for every format: after `set_depth_output_fmt=7` it reports 2.
            let body = self.cgi_once("cam_type=mipi&get_depth_output_fmt").await?;
            settled = match body.as_deref() {
                Some(b) => {
                    if settled == 2 && !b.replace([' ', '"'], "").contains(&format!("result:{fmt}")) {
                        log::debug!("output format {fmt} selected; device reports {}", b.trim());
                    }
                    settled + 1
                }
                None => 0,
            };
            tokio::time::sleep(Duration::from_millis(300)).await;
        }
        Ok(())
    }

    /// Stops capturing and switches every emitter off, then closes the streams.
    ///
    /// Message meanings from the DSP's own log (docs/protocol/device-internals.md): `0x483` stops
    /// the projector trigger (no frame is exposed any more), `0xb04 0` disables the laser diodes
    /// (blue lines, VCSEL), `0xb01 0` the IR fill LED, `0xb03 0` the white LED. Revo Scan ends a
    /// scan with `0x483`, `0xb04 0`.
    pub async fn turn_off_emitters(&self) -> StopOutcome {
        self.turn_off_emitters_and(&[]).await
    }

    /// [`Self::turn_off_emitters`] with further DSP messages (`<id> <values>`) sent after the
    /// emitters are off and before `close_stream_all` (test switch `SCANCRAFT_LASER_RESTORE_RATE`).
    pub async fn turn_off_emitters_and(&self, before_close: &[String]) -> StopOutcome {
        self.stop_within(before_close, StopLimits::NORMAL).await
    }

    /// The stop sequence. When every message is answered it is one round. A message that is not
    /// answered in time does not hold up the ones behind it (the lasers' own message is the
    /// second): the missing ones get further, longer rounds, and `close_stream_all` stays last.
    pub async fn stop_within(&self, before_close: &[String], limits: StopLimits) -> StopOutcome {
        const LIGHT: [&str; 4] = ["0x483", "0xb04 0", "0xb01 0", "0xb03 0"];
        let mut outcome = StopOutcome::default();
        let mut missing = Vec::new();
        for args in LIGHT.into_iter().chain(before_close.iter().map(String::as_str)) {
            if let Err(e) = self.preisp_try(args, limits.first).await {
                log::warn!("stop sequence {args}: {e}");
                missing.push(args);
            }
        }
        let deadline = tokio::time::Instant::now() + limits.rounds;
        while !missing.is_empty() {
            let mut still = Vec::new();
            outcome.light_missing.clear();
            for args in missing {
                if let Err(e) = self.preisp_try(args, limits.again).await {
                    log::warn!("stop sequence {args} again: {e}");
                    still.push(args);
                    if LIGHT.contains(&args) {
                        outcome.light_missing.push((args.to_string(), e.to_string()));
                    }
                }
            }
            missing = still;
            if tokio::time::Instant::now() + RETRY_PAUSE >= deadline {
                break;
            }
            tokio::time::sleep(RETRY_PAUSE).await;
        }
        if let Err(e) = retry_for(limits.close, |left| self.close_streams_try(left)).await {
            log::warn!("close_stream_all: {e}");
            outcome.close_failed = Some(e.to_string());
        }
        outcome
    }

    /// Restarts the scanner (`sync`, `reboot`; what Revo's SDK sends, e.g. around firmware
    /// updates) and waits until its control interface answers again (about 35 s). Clears a hung
    /// media server without touching the power switch.
    pub async fn reboot(&self) -> Result<(), DriverError> {
        self.reboot_now().await?;
        tokio::time::sleep(Duration::from_secs(12)).await;
        for _ in 0..40 {
            if let Ok(Some(body)) = self.cgi_once("cam_type=mipi&get_depth_output_fmt").await {
                if body.contains("result") {
                    return Ok(());
                }
            }
            tokio::time::sleep(Duration::from_secs(2)).await;
        }
        Err(DriverError::ConnectionFailed("the scanner did not come back after the restart".into()))
    }
}

impl Control {
    /// Sends `sync` and `reboot` and returns at once. An error when the scanner did not take them:
    /// `sync` must be answered; `reboot` may stay unanswered or lose the connection, because the
    /// link goes away while the scanner restarts, but "busy" or a refusal means that it runs on.
    /// A link that counts the write alone ([`ControlTransport::cgi_send_only`], USB) answers the
    /// reboot itself: a refused write is an error. Over USB the camera disappears for ~12 s and
    /// comes back as a new device, so the caller disconnects and finds the scanner again.
    pub async fn reboot_now(&self) -> Result<(), DriverError> {
        self.cgi(&RevopointCgiEndpoints::system_cmd_query("sync")).await?;
        let reboot = RevopointCgiEndpoints::system_cmd_query("reboot");
        if let Some(sent) = self.transport.cgi_send_only(&reboot).await {
            return sent;
        }
        for _ in 0..20 {
            match tokio::time::timeout(Duration::from_secs(3), self.cgi_once(&reboot)).await {
                Ok(Ok(None)) => tokio::time::sleep(Duration::from_millis(400)).await,
                Ok(Err(e @ DriverError::Protocol(_))) => return Err(e),
                Ok(Ok(Some(_))) | Ok(Err(_)) | Err(_) => return Ok(()),
            }
        }
        Err(DriverError::DeviceBusy)
    }
}

/// Pause after a DSP message over HTTP: back-to-back exposure writes have stalled the stream.
const PREISP_PAUSE: Duration = Duration::from_millis(40);

/// Pause before a message that failed is sent again.
const RETRY_PAUSE: Duration = Duration::from_millis(400);

/// What the CGI said about a DSP message: `return: 0` means that the shell command ran.
fn preisp_reply(args: &str, body: &str) -> Result<(), DriverError> {
    if body.replace(' ', "").contains("\"return\":0") {
        Ok(())
    } else {
        Err(DriverError::Protocol(format!("rk_preisp '{args}' -> {body}")))
    }
}

/// Tries until it works or `limit` is over; each try gets the time that is left.
async fn retry_for<F, Fut>(limit: Duration, mut attempt: F) -> Result<(), DriverError>
where
    F: FnMut(Duration) -> Fut,
    Fut: std::future::Future<Output = Result<(), DriverError>>,
{
    let deadline = tokio::time::Instant::now() + limit;
    loop {
        let result = attempt(deadline.saturating_duration_since(tokio::time::Instant::now())).await;
        if result.is_ok() || deadline.saturating_duration_since(tokio::time::Instant::now()) < 2 * RETRY_PAUSE {
            return result;
        }
        tokio::time::sleep(RETRY_PAUSE).await;
    }
}

/// Exposure range (µs) that may go into a running Full-field stream over USB: the values Revo Scan
/// sent live over USB HID (sdk.log 2026-12-08 18:36:46 .. 18:37:25: 3000, 4600, 5100), well inside
/// the 7000 µs frame time (`0x910 7000`). Longer exposures, beyond the frame time, were never sent
/// into a USB stream by Revo or by us; they wait for the next start until a measured live step
/// widens this range.
pub const USB_LIVE_EXPOSURE_US: std::ops::RangeInclusive<u32> = 3000..=5100;

/// The DSP messages Revo Scan sends into a running Full-field HD stream over USB HID when the user
/// moves the exposure slider (sdk.log 2026-12-08 18:36:46 .. 18:37:25: `0x488 1` / `0x911 4600` /
/// `0xb07 0`, `0x488 0` / `0x911 3000` / `0xb07 0`, `0x911 5100`, with no wedge): return-scan
/// control `0x488 0|1`, exposure `0x911 <us>` within [`USB_LIVE_EXPOSURE_US`], IR fill LED off
/// `0xb07 0`. Exactly two words, decimal digits; anything else (the gain `0x903`, which Revo's
/// USB log never shows during a stream, the laser exposure `0xb08`, frame time `0x910`, queries,
/// other values) is refused.
pub fn full_field_camera_write(args: &str) -> bool {
    let words: Vec<&str> = args.split_whitespace().collect();
    match words.as_slice() {
        ["0x488", v] => matches!(*v, "0" | "1"),
        ["0x911", v] => {
            !v.is_empty() && v.len() <= 5 && v.chars().all(|c| c.is_ascii_digit()) && v.parse::<u32>().is_ok_and(|us| USB_LIVE_EXPOSURE_US.contains(&us))
        }
        ["0xb07", "0"] => true,
        _ => false,
    }
}

pub(crate) fn is_busy_reply(body: &str) -> bool {
    body.trim_start().starts_with("503 Service Unavailable")
}

pub(crate) fn expect_ok(body: String) -> Result<(), DriverError> {
    if body.replace([' ', '"'], "").contains("result:0") {
        Ok(())
    } else {
        Err(DriverError::Protocol(format!("unexpected reply: {body}")))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn recognises_busy_replies() {
        assert!(is_busy_reply("503 Service Unavailable ----please wait for a moment by tank"));
        assert!(!is_busy_reply("{\"result\":3}"));
        assert!(!is_busy_reply("D00000000B0S00E1B"));
    }

    /// Review #4: only `{download:-3}` means "no such file"; a busy reply or another code is an
    /// error, never taken for a missing file (= factory settings).
    #[test]
    fn download_replies_tell_missing_from_unreadable() {
        assert_eq!(download_reply("/f", b"{download:-3}".to_vec()).unwrap(), None);
        assert_eq!(download_reply("/f", b"ssid=x
".to_vec()).unwrap(), Some(b"ssid=x
".to_vec()));
        assert!(download_reply("/f", b"{download:-1}".to_vec()).is_err());
        assert!(download_reply("/f", b"503 Service Unavailable ----please wait".to_vec()).is_err());
    }

    #[test]
    fn quiet_errors_keep_only_the_label() {
        let e = DriverError::ConnectionFailed("system_cmd=printf secretword > /data/x: reset".into());
        let q = quiet_error(&e, "printf piece 2 of 9 to /data/x").to_string();
        assert!(q.contains("printf piece 2 of 9") && !q.contains("secret"), "{q}");
        let io = DriverError::Io(std::io::Error::other("printf secretword"));
        assert!(!quiet_error(&io, "piece").to_string().contains("secret"));
    }
}
