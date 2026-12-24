//! A shell and a file reader over the extension unit's command (selector 7) and file (selectors
//! 1/2) channels, mirroring `examples/usb_probe.rs::Xu`. With a [`CommandSink`] the command
//! blocks go there instead of selector 7 (Revo's HID route on a POP 4, [`super::hid`]); file reads
//! always use the file channel.

use super::{instance_tag, CommandSink, XuChannel};
use std::io;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Mutex;
use std::time::Duration;

/// Size of one extension-unit block: a NUL-padded command, or a file-channel block.
pub const BLOCK: usize = 60;
/// Largest file we read. The probe caps at the same size: a bigger result is a mistake, not data.
pub const MAX_FILE: usize = 64 << 20;
/// How long a long command's script may take to read back complete before it is not run.
const SCRIPT_READ_BACK: Duration = Duration::from_secs(3);
/// Second look at a complete script, past a SET retry (100 ms) and a piece delay.
#[cfg(not(test))]
const SCRIPT_SETTLE: Duration = Duration::from_millis(250);
#[cfg(test)]
const SCRIPT_SETTLE: Duration = Duration::ZERO;

/// Runs shell commands and reads files through a [`XuChannel`]. All channel use is serialized by
/// one mutex because commands and file reads share the device's file system.
pub struct UsbShell<C: XuChannel> {
    channel: C,
    mu: Mutex<()>,
    /// Sleep between the pieces of a long command (the device runs each block asynchronously).
    piece_delay: Duration,
    /// Distinguishes the script files of concurrent long commands (each command writes its own).
    next: AtomicU64,
    /// This instance's part of every script name ([`instance_tag`]).
    tag: String,
    /// Where command blocks go instead of selector 7 (the HID interface), if set.
    commands: Option<std::sync::Arc<dyn CommandSink>>,
}

impl<C: XuChannel> UsbShell<C> {
    pub fn new(channel: C) -> Self {
        Self::with_piece_delay(channel, Duration::from_millis(30))
    }

    /// `piece_delay` overrides the sleep between long-command pieces (tests use `Duration::ZERO`).
    pub fn with_piece_delay(channel: C, piece_delay: Duration) -> Self {
        Self { channel, mu: Mutex::new(()), piece_delay, next: AtomicU64::new(0), tag: instance_tag(), commands: None }
    }

    /// Sends every command block to `commands` (the HID interface) instead of selector 7.
    pub fn with_commands(mut self, commands: std::sync::Arc<dyn CommandSink>) -> Self {
        self.commands = Some(commands);
        self
    }

    /// The route command blocks take, for logs ("HID" or "extension unit").
    pub fn command_route(&self) -> &'static str {
        self.commands.as_ref().map_or("extension unit", |c| c.route())
    }

    /// One command block (shorter than [`BLOCK`]): a HID report when a [`CommandSink`] is set,
    /// else a NUL-padded selector-7 SET.
    fn send_block(&self, text: &str) -> io::Result<()> {
        self.send_block_within(text, None)
    }

    fn send_block_within(&self, text: &str, limit: Option<Duration>) -> io::Result<()> {
        let block = pad(text)?;
        match (&self.commands, limit) {
            (Some(c), Some(limit)) => c.send_within(text, limit),
            (Some(c), None) => c.send(text),
            (None, _) => self.channel.set(7, &block),
        }
    }

    /// Runs one shell command (ASCII, no NUL). Commands of at most `BLOCK - 1` bytes go straight
    /// to selector 7; longer ones are written to a script in pieces and run with `sh`. The device
    /// executes each block asynchronously, so this returns before the command finished.
    pub fn command(&self, text: &str) -> io::Result<()> {
        self.command_within(text, None)
    }

    /// [`Self::command`]; a command of one block is given up after `limit` where the route can
    /// ([`CommandSink::send_within`]).
    pub fn command_within(&self, text: &str, limit: Option<Duration>) -> io::Result<()> {
        if text.contains('\0') {
            return Err(io::Error::new(io::ErrorKind::InvalidInput, "command contains a NUL byte"));
        }
        let _guard = self.mu.lock().map_err(|_| io::Error::other("USB channel mutex poisoned"))?;
        if text.len() < BLOCK {
            return self.send_block_within(text, limit);
        }
        self.command_locked(text)
    }

    /// A command longer than one block.
    fn command_locked(&self, text: &str) -> io::Result<()> {
        // A script file unique to this command: the device runs each block asynchronously, so two
        // long commands sharing one script would truncate and rewrite it after the first `sh` had
        // been launched, and the first command would run a mixed or truncated script as root. The
        // name is short (it is repeated in every piece) and the script removes itself after it ran.
        let script = format!("/tmp/.u{}_{}", self.tag, self.next.fetch_add(1, Ordering::Relaxed));
        self.write_locked(&script, text)?;
        // The pieces are appends, not idempotent: a block the device refused at first but ran
        // anyway would be appended twice by the retry (`KsXu::set`), and the root shell would run
        // a corrupted command. Run the script only once it reads back exactly as written.
        if let Err(e) = self.wait_for_file(&script, text.as_bytes()) {
            let _ = self.send_block(&format!("rm -f {script}"));
            return Err(e);
        }
        self.send_block(&format!("sh {script}; rm -f {script}"))
    }

    /// Waits (the device runs each block asynchronously) until `path` holds exactly `expected`.
    /// Errors when it holds more, something else, or not all of it after a few seconds.
    fn wait_for_file(&self, path: &str, expected: &[u8]) -> io::Result<()> {
        let deadline = std::time::Instant::now() + SCRIPT_READ_BACK;
        loop {
            let found = self.read_file_locked(path).unwrap_or_default();
            if found == expected {
                // A refused block the device ran anyway lands a retry later (`KsXu::set` retries
                // every 100 ms): read once more after that before trusting the script.
                std::thread::sleep(SCRIPT_SETTLE);
                if self.read_file_locked(path).unwrap_or_default() == expected {
                    return Ok(());
                }
                return Err(io::Error::other("the command script on the scanner changed after it read back complete; not run"));
            }
            let still_growing = found.len() < expected.len() && expected.starts_with(&found);
            if !still_growing || std::time::Instant::now() >= deadline {
                return Err(io::Error::other(format!(
                    "the command script on the scanner reads back wrong ({} of {} bytes{}); not run",
                    found.len(),
                    expected.len(),
                    if still_growing { ", still incomplete" } else { ", different content" }
                )));
            }
            std::thread::sleep(Duration::from_millis(50));
        }
    }

    /// Writes `text` (ASCII, no NUL) to the device file `path`, replacing it, in pieces of one
    /// block each. The device runs each block asynchronously and returns at once: read the file
    /// back before relying on it (see [`super::control::UsbControl`]).
    pub fn write_file(&self, path: &str, text: &str) -> io::Result<()> {
        if text.contains('\0') {
            return Err(io::Error::new(io::ErrorKind::InvalidInput, "text contains a NUL byte"));
        }
        let _guard = self.mu.lock().map_err(|_| io::Error::other("USB channel mutex poisoned"))?;
        self.write_locked(path, text)
    }

    fn write_locked(&self, path: &str, text: &str) -> io::Result<()> {
        self.send_block(&format!(": > {path}"))?;
        // Each piece, quote-escaped, must fit one block itself (no recursion).
        const PREFIX: &str = "printf %s '";
        let suffix = format!("' >> {path}");
        let room = (BLOCK - 1)
            .checked_sub(PREFIX.len() + suffix.len() + 4)
            .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidInput, "file path too long for a piece"))?
            + 4;
        let mut piece = String::new();
        let mut pieces = Vec::new();
        for c in text.chars() {
            let add = if c == '\'' { "'\\''".to_string() } else { c.to_string() };
            if piece.len() + add.len() > room {
                pieces.push(std::mem::take(&mut piece));
            }
            piece += &add;
        }
        pieces.push(piece);
        for p in pieces {
            let line = format!("{PREFIX}{p}{suffix}");
            debug_assert!(line.len() < BLOCK);
            self.send_block(&line)?;
            if !self.piece_delay.is_zero() {
                std::thread::sleep(self.piece_delay);
            }
        }
        Ok(())
    }

    /// Reads a whole device file through the file channel, always closing it (even on error).
    pub fn read_file(&self, path: &str) -> io::Result<Vec<u8>> {
        let _guard = self.mu.lock().map_err(|_| io::Error::other("USB channel mutex poisoned"))?;
        self.read_file_locked(path)
    }

    fn read_file_locked(&self, path: &str) -> io::Result<Vec<u8>> {
        if path.len() + 2 > BLOCK {
            return Err(io::Error::new(io::ErrorKind::InvalidInput, "file path too long for the open block"));
        }
        let mut open = [0u8; BLOCK];
        open[0] = 0x01;
        open[1..1 + path.len()].copy_from_slice(path.as_bytes());
        self.channel.set(1, &open)?;
        let result = self.read_blocks();
        let close = self.channel.set(1, &[0u8; BLOCK]);
        let data = result?;
        close?;
        Ok(data)
    }

    fn read_blocks(&self) -> io::Result<Vec<u8>> {
        let mut data = Vec::new();
        loop {
            let block = self.channel.get(2, BLOCK)?;
            if block.len() < 4 {
                return Err(io::Error::new(io::ErrorKind::UnexpectedEof, "short file-channel block"));
            }
            let len = u32::from_le_bytes(block[..4].try_into().unwrap()) as usize;
            if len == 0 {
                return Ok(data);
            }
            if len > BLOCK - 4 || 4 + len > block.len() {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidData,
                    format!("bad file-channel block length {len} after {} bytes", data.len()),
                ));
            }
            data.extend_from_slice(&block[4..4 + len]);
            if data.len() > MAX_FILE {
                return Err(io::Error::new(io::ErrorKind::InvalidData, "file larger than 64 MB"));
            }
        }
    }
}

fn pad(text: &str) -> io::Result<[u8; BLOCK]> {
    if text.len() >= BLOCK {
        return Err(io::Error::new(io::ErrorKind::InvalidInput, "command block longer than 59 bytes"));
    }
    let mut block = [0u8; BLOCK];
    block[..text.len()].copy_from_slice(text.as_bytes());
    Ok(block)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::usb::fake::FakeXu;

    fn shell() -> (UsbShell<FakeXu>, FakeXu) {
        let xu = FakeXu::new();
        (UsbShell::with_piece_delay(xu.clone(), Duration::ZERO), xu)
    }

    #[test]
    fn runs_a_short_command() {
        let (shell, xu) = shell();
        shell.command("echo hi > /tmp/hi.txt").unwrap();
        assert_eq!(xu.read_path("/tmp/hi.txt"), b"hi\n");
    }

    #[test]
    fn rejects_a_command_with_nul() {
        let (shell, _) = shell();
        assert!(shell.command("echo a\0b").is_err());
    }

    #[test]
    fn runs_a_long_command_via_the_script() {
        let (shell, xu) = shell();
        let mut cmd = String::from("echo ");
        while cmd.len() < 200 {
            cmd.push('y');
        }
        cmd.push_str(" > /tmp/long.txt");
        shell.command(&cmd).unwrap();
        // The script was written in pieces to a unique file, run, and removed.
        assert_eq!(xu.read_path("/tmp/long.txt").len(), cmd.len() - "echo ".len() - " > /tmp/long.txt".len() + 1);
        assert!(xu.paths().iter().all(|p| !p.starts_with("/tmp/.u")));
    }

    /// A channel that delivers one chosen shell block twice, as a SET the device refused at first
    /// but ran anyway would be delivered by the retry.
    #[derive(Clone)]
    struct Repeats {
        inner: FakeXu,
        nth: usize,
        seen: std::sync::Arc<std::sync::atomic::AtomicUsize>,
    }

    impl XuChannel for Repeats {
        fn get(&self, selector: u32, len: usize) -> io::Result<Vec<u8>> {
            self.inner.get(selector, len)
        }
        fn set(&self, selector: u32, data: &[u8]) -> io::Result<()> {
            if selector == 7 && self.seen.fetch_add(1, Ordering::SeqCst) == self.nth {
                self.inner.set(7, data)?;
            }
            self.inner.set(selector, data)
        }
    }

    #[test]
    fn a_script_with_a_piece_run_twice_is_removed_not_run() {
        let xu = FakeXu::new();
        // Block 0 truncates the script, block 1 is its first piece: deliver that one twice.
        let ch = Repeats { inner: xu.clone(), nth: 1, seen: Default::default() };
        let shell = UsbShell::with_piece_delay(ch, Duration::ZERO);
        let cmd = format!("echo {} > /tmp/twice.txt", "q".repeat(120));
        let err = shell.command(&cmd).unwrap_err();
        assert!(err.to_string().contains("reads back wrong"), "{err}");
        assert!(xu.read_path("/tmp/twice.txt").is_empty(), "the corrupted script never ran");
        assert!(xu.paths().iter().all(|p| !p.starts_with("/tmp/.u")), "and it was removed");
    }

    #[test]
    fn writes_a_file_in_pieces() {
        let (shell, xu) = shell();
        let text = format!("it's {}", "z".repeat(150));
        shell.write_file("/tmp/w.txt", &text).unwrap();
        assert_eq!(xu.read_path("/tmp/w.txt"), text.into_bytes());
    }

    /// The piece writer escapes each `'` as `'\''`; the script must reproduce the command exactly
    /// so `sh` runs it verbatim (including a single quote inside the argument).
    #[test]
    fn a_long_command_with_a_quote_is_reproduced_by_the_script() {
        let (shell, xu) = shell();
        let long = "y".repeat(60);
        let cmd = format!("printf %s 'it'\\''s {long}' > /tmp/quoted.txt");
        assert!(cmd.len() >= BLOCK, "the command must take the script path");
        shell.command(&cmd).unwrap();
        assert_eq!(xu.read_path("/tmp/quoted.txt"), format!("it's {long}").into_bytes());
    }

    #[test]
    fn with_hid_every_command_block_is_a_report_and_none_goes_to_selector_7() {
        let xu = FakeXu::new();
        let shell = UsbShell::with_piece_delay(xu.clone(), Duration::ZERO).with_commands(std::sync::Arc::new(crate::usb::fake::FakeHid(xu.clone())));
        assert_eq!(shell.command_route(), "HID");
        shell.command("echo hi > /tmp/hi.txt").unwrap();
        assert_eq!(xu.read_path("/tmp/hi.txt"), b"hi\n");
        // A long command: script pieces, read-back through the file channel, `sh`, all over HID.
        let cmd = format!("echo {} > /tmp/long.txt", "y".repeat(150));
        shell.command(&cmd).unwrap();
        assert_eq!(xu.read_path("/tmp/long.txt").len(), 151);
        shell.write_file("/tmp/w.txt", "it's a file").unwrap();
        assert_eq!(xu.read_path("/tmp/w.txt"), b"it's a file");
        assert_eq!(xu.shell_blocks(), 0, "selector 7 never written");
        assert!(xu.hid_reports() > 5);
        // The block limit stays the same as on selector 7.
        assert!(shell.send_block(&"x".repeat(BLOCK)).is_err());
    }

    #[test]
    fn reads_a_file_in_blocks() {
        let (shell, xu) = shell();
        let data: Vec<u8> = (0..200u8).collect();
        xu.put_file("/tmp/blocky.bin", &data);
        assert_eq!(shell.read_file("/tmp/blocky.bin").unwrap(), data);
    }

    #[test]
    fn reading_a_missing_file_returns_empty() {
        let (shell, _) = shell();
        assert!(shell.read_file("/tmp/nope").unwrap().is_empty());
    }

    #[test]
    fn a_malformed_block_is_an_error() {
        let xu = FakeXu::new();
        xu.set_read_error(true);
        let shell = UsbShell::with_piece_delay(xu, Duration::ZERO);
        assert!(shell.read_file("/tmp/whatever").is_err());
    }
}
