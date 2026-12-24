//! A fake [`XuChannel`] for tests: an in-memory file system that executes the command forms the
//! USB shell produces (`printf … >> script`, `sh script`, the CGI line with a canned answer table,
//! `mv`, `rm`, `: > file`), so the control transport is exercised end to end without a device.

use super::XuChannel;
use crate::fake_http::{Fault, When, NOT_SENT};
use std::collections::{HashMap, VecDeque};
use std::io;
use std::sync::{Arc, Mutex};

#[derive(Clone)]
pub(crate) struct FakeXu {
    state: Arc<Mutex<State>>,
}

struct State {
    fs: HashMap<String, Vec<u8>>,
    /// query -> answers, popped one per CGI run (front first).
    answers: HashMap<String, VecDeque<String>>,
    /// The file currently open through the file channel: path and read cursor.
    open: Option<(String, usize)>,
    /// When set, every file-channel read fails (tests the error path).
    read_error: bool,
    /// Blocks written to the shell selector (7).
    shell_blocks: usize,
    /// Total `XuChannel::set` calls across every selector (1, 7, etc.).
    xu_writes: usize,
    /// Commands that came as HID `TRANS_CMD` reports ([`FakeHid`]).
    hid_reports: usize,
    /// What a CGI query without an answer of its own gets (default: nothing).
    default_answer: String,
    /// Told every DSP message (`echo s … > /dev/rk_preisp`) and every CGI query, in order.
    watch: Option<Arc<dyn Fn(&str) + Send + Sync>>,
    /// Commands since [`FakeXu::arm`], and which of them go wrong.
    commands: usize,
    fault: Option<(When, Fault)>,
}


impl FakeXu {
    pub(crate) fn new() -> Self {
        Self { state: Arc::new(Mutex::new(State { fs: HashMap::new(), answers: HashMap::new(), open: None, read_error: false, shell_blocks: 0, xu_writes: 0, hid_reports: 0, default_answer: String::new(), watch: None, commands: 0, fault: None })) }
    }

    pub(crate) fn set_answer(&self, query: &str, answer: &str) {
        self.state.lock().unwrap().answers.insert(query.to_string(), VecDeque::from([answer.to_string()]));
    }

    pub(crate) fn set_answer_sequence(&self, query: &str, answers: &[&str]) {
        self.state.lock().unwrap().answers.insert(query.to_string(), answers.iter().map(|a| a.to_string()).collect());
    }

    /// Answers every CGI query without an answer of its own with `answer` and tells `watch` every
    /// DSP message and CGI query as it runs.
    pub(crate) fn answer_all(&self, answer: &str, watch: Arc<dyn Fn(&str) + Send + Sync>) {
        let mut st = self.state.lock().unwrap();
        st.default_answer = answer.to_string();
        st.watch = Some(watch);
    }

    /// Counts commands from here on and gives those `when` names the `fault`: [`Fault::Hangs`] is a
    /// command that is taken but does nothing (a DSP message, which nothing answers, still runs);
    /// every other fault is a failed write.
    pub(crate) fn arm(&self, when: When, fault: Fault) {
        let mut st = self.state.lock().unwrap();
        (st.commands, st.fault) = (0, Some((when, fault)));
    }

    pub(crate) fn disarm(&self) {
        self.state.lock().unwrap().fault = None;
    }

    /// Commands since [`Self::arm`].
    pub(crate) fn count(&self) -> usize {
        self.state.lock().unwrap().commands
    }

    pub(crate) fn put_file(&self, path: &str, bytes: &[u8]) {
        self.state.lock().unwrap().fs.insert(path.to_string(), bytes.to_vec());
    }

    pub(crate) fn read_path(&self, path: &str) -> Vec<u8> {
        self.state.lock().unwrap().fs.get(path).cloned().unwrap_or_default()
    }

    /// How many blocks were written to the shell selector so far.
    pub(crate) fn shell_blocks(&self) -> usize {
        self.state.lock().unwrap().shell_blocks
    }

    /// How many `XuChannel::set` calls (any selector) occurred so far.
    pub(crate) fn xu_writes(&self) -> usize {
        self.state.lock().unwrap().xu_writes
    }

    /// How many commands came as HID reports so far.
    pub(crate) fn hid_reports(&self) -> usize {
        self.state.lock().unwrap().hid_reports
    }

    /// Every file path that exists now.
    pub(crate) fn paths(&self) -> Vec<String> {
        self.state.lock().unwrap().fs.keys().cloned().collect()
    }

    pub(crate) fn set_read_error(&self, error: bool) {
        self.state.lock().unwrap().read_error = error;
    }
}

impl XuChannel for FakeXu {
    fn get(&self, selector: u32, len: usize) -> io::Result<Vec<u8>> {
        let mut st = self.state.lock().unwrap();
        if selector == 2 {
            if st.read_error {
                return Err(io::Error::new(io::ErrorKind::Other, "injected read error"));
            }
            let Some((path, pos)) = st.open.take() else { return Ok(vec![0, 0, 0, 0]) };
            let data = st.fs.get(&path).cloned().unwrap_or_default();
            let remaining = data.len().saturating_sub(pos);
            let n = remaining.min(56).min(len.saturating_sub(4));
            let mut out = Vec::with_capacity(4 + n);
            out.extend_from_slice(&(n as u32).to_le_bytes());
            out.extend_from_slice(&data[pos..pos + n]);
            st.open = Some((path, pos + n));
            Ok(out)
        } else {
            let _ = len;
            Ok(Vec::new())
        }
    }

    fn set(&self, selector: u32, data: &[u8]) -> io::Result<()> {
        let mut st = self.state.lock().unwrap();
        st.xu_writes += 1;
        match selector {
            7 => {
                st.shell_blocks += 1;
                let text = String::from_utf8_lossy(data).trim_end_matches('\0').to_string();
                command_locked(&mut st, &text)
            }
            1 => {
                if data.first() == Some(&0x01) {
                    let path = String::from_utf8_lossy(&data[1..]).trim_end_matches('\0').to_string();
                    st.open = Some((path, 0));
                } else {
                    st.open = None;
                }
                Ok(())
            }
            _ => Ok(()),
        }
    }
}

/// The scanner's HID interface on the same fake device: each command is built into a real
/// `TRANS_CMD` report, parsed back and run like a selector-7 block.
pub(crate) struct FakeHid(pub(crate) FakeXu);

impl super::CommandSink for FakeHid {
    fn send(&self, cmd: &str) -> io::Result<()> {
        let report = super::hid::trans_cmd_report(cmd, 512)?;
        let text = super::hid::parse_trans_cmd(&report).ok_or_else(|| io::Error::other("malformed TRANS_CMD report"))?;
        let mut st = self.0.state.lock().unwrap();
        st.hid_reports += 1;
        command_locked(&mut st, &text)
    }
    fn route(&self) -> &'static str {
        "HID"
    }
}

/// One command from the host, with the fault it is to get.
fn command_locked(st: &mut State, text: &str) -> io::Result<()> {
    let n = st.commands;
    st.commands += 1;
    let hit = |when: &When| match when {
        When::Nth(i) => n == *i,
        When::From(i) => n >= *i,
        When::Matching(m) => text.contains(m.as_str()),
    };
    match st.fault.as_ref().filter(|(when, _)| hit(when)).map(|(_, fault)| *fault) {
        None => exec_locked(st, text),
        Some(Fault::Hangs) if text.contains("/dev/rk_preisp") => exec_locked(st, text),
        Some(Fault::Hangs) => Ok(()),
        Some(_) => {
            if let Some(watch) = st.watch.as_ref().filter(|_| text.contains("/dev/rk_preisp")) {
                watch(&format!("{NOT_SENT}{text}"));
            }
            Err(io::Error::other("injected write error"))
        }
    }
}

/// Runs a command line as a tiny shell: `;`-separated statements, single quotes, `VAR=value`
/// assignments, and `> file` / `>> file` redirection. Enough for exactly what [`super::UsbShell`]
/// and [`super::control::UsbControl`] send.
fn exec_locked(st: &mut State, text: &str) -> io::Result<()> {
    for stmt in split_top(text.trim(), ';') {
        exec_stmt_locked(st, stmt.trim())?;
    }
    Ok(())
}

fn exec_stmt_locked(st: &mut State, stmt: &str) -> io::Result<()> {
    if stmt.is_empty() {
        return Ok(());
    }
    let (cmd_part, redir) = split_redirect(stmt);
    if let (Some(watch), Some((_, to))) = (&st.watch, &redir) {
        if to == "/dev/rk_preisp" {
            watch(&format!("system_cmd={cmd_part} > {to}"));
        }
    }
    let mut words = tokenize(&cmd_part);
    if words.is_empty() {
        write_redirect(st, redir, &[]);
        return Ok(());
    }
    let mut env: Vec<(String, String)> = Vec::new();
    while let Some(w) = words.first() {
        if let Some((k, v)) = w.split_once('=') {
            if !k.is_empty() && k.chars().all(|c| c.is_ascii_alphanumeric() || c == '_') {
                env.push((k.to_string(), v.to_string()));
                words.remove(0);
                continue;
            }
        }
        break;
    }
    let prog = words.first().cloned().unwrap_or_default();
    let args: Vec<String> = words.get(1..).unwrap_or(&[]).to_vec();
    let stdout = match prog.as_str() {
        ":" | "cd" => Vec::new(),
        "echo" => {
            let mut s = args.join(" ");
            s.push('\n');
            s.into_bytes()
        }
        "printf" => {
            if args.first().map(|a| a.as_str()) == Some("%s") {
                args.get(1).cloned().unwrap_or_default().into_bytes()
            } else {
                args.join(" ").into_bytes()
            }
        }
        "sh" => {
            let path = args.first().cloned().unwrap_or_default();
            let content = st.fs.get(&path).cloned().unwrap_or_default();
            let mut script = String::from_utf8_lossy(&content).into_owned();
            // Positional parameters: `"$n"` becomes the argument single-quoted, `$n` the raw text.
            for (n, arg) in args.iter().enumerate().skip(1).rev() {
                let quoted = format!("'{}'", arg.replace('\'', "'\\''"));
                script = script.replace(&format!("\"${n}\""), &quoted).replace(&format!("${n}"), arg);
            }
            exec_locked(st, &script)?;
            Vec::new()
        }
        "mv" => {
            if args.len() >= 2 {
                if let Some(data) = st.fs.remove(&args[0]) {
                    st.fs.insert(args[1].clone(), data);
                }
            }
            Vec::new()
        }
        "rm" => {
            for a in args.iter().filter(|a| *a != "-f") {
                st.fs.remove(a);
            }
            Vec::new()
        }
        p if p.ends_with("zx_cmd.cgi") => run_cgi_locked(st, &env)?,
        _ => return Err(io::Error::new(io::ErrorKind::InvalidInput, format!("unsupported command {prog:?}"))),
    };
    write_redirect(st, redir, &stdout);
    Ok(())
}

fn run_cgi_locked(st: &mut State, env: &[(String, String)]) -> io::Result<Vec<u8>> {
    let query = env.iter().find(|(k, _)| k == "QUERY_STRING").map(|(_, v)| v.clone()).unwrap_or_default();
    if let Some(watch) = &st.watch {
        watch(&query.replace("%20", " ").replace("%3E", ">"));
    }
    let answer = st.answers.get_mut(&query).and_then(|q| q.pop_front()).unwrap_or_else(|| st.default_answer.clone());
    Ok(answer.into_bytes())
}

fn write_redirect(st: &mut State, redir: Option<(bool, String)>, stdout: &[u8]) {
    if let Some((append, path)) = redir {
        if append {
            st.fs.entry(path).or_default().extend_from_slice(stdout);
        } else {
            st.fs.insert(path, stdout.to_vec());
        }
    }
}

fn split_top(s: &str, sep: char) -> Vec<&str> {
    let mut out = Vec::new();
    let mut start = 0;
    let mut in_single = false;
    let mut chars = s.char_indices().peekable();
    while let Some((i, c)) = chars.next() {
        match c {
            // Outside single quotes a backslash escapes the next character (`'\''` pieces).
            '\\' if !in_single => {
                chars.next();
            }
            '\'' => in_single = !in_single,
            c if c == sep && !in_single => {
                out.push(&s[start..i]);
                start = i + 1;
            }
            _ => {}
        }
    }
    out.push(&s[start..]);
    out
}

fn split_redirect(s: &str) -> (String, Option<(bool, String)>) {
    let mut in_single = false;
    let mut chars = s.char_indices().peekable();
    while let Some((i, c)) = chars.next() {
        match c {
            '\\' if !in_single => {
                chars.next();
            }
            '\'' => in_single = !in_single,
            '>' if !in_single => {
                let append = chars.peek().is_some_and(|(_, n)| *n == '>');
                if append {
                    chars.next();
                }
                let start = i + if append { 2 } else { 1 };
                let path = s[start..].trim().to_string();
                return (s[..i].trim_end().to_string(), Some((append, path)));
            }
            _ => {}
        }
    }
    (s.to_string(), None)
}

fn tokenize(s: &str) -> Vec<String> {
    let mut words = Vec::new();
    let mut cur = String::new();
    let mut in_single = false;
    let mut chars = s.chars();
    while let Some(c) = chars.next() {
        match c {
            '\\' if !in_single => {
                // Outside single quotes a backslash escapes the next character (`'\''` pieces).
                if let Some(n) = chars.next() {
                    cur.push(n);
                }
            }
            '\'' => in_single = !in_single,
            c if c.is_whitespace() && !in_single => {
                if !cur.is_empty() {
                    words.push(std::mem::take(&mut cur));
                }
            }
            c => cur.push(c),
        }
    }
    if !cur.is_empty() {
        words.push(cur);
    }
    words
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tokenizes_single_quotes_and_escaped_quotes() {
        assert_eq!(tokenize("echo hi there"), vec!["echo", "hi", "there"]);
        assert_eq!(tokenize("printf %s 'a b'"), vec!["printf", "%s", "a b"]);
        // A `'` in the piece is written `'\''` and reassembles to one argument.
        assert_eq!(tokenize("printf %s 'a'\\''b'"), vec!["printf", "%s", "a'b"]);
    }

    #[test]
    fn splits_redirects_but_not_inside_quotes() {
        assert_eq!(split_redirect("echo hi > /tmp/x"), ("echo hi".to_string(), Some((false, "/tmp/x".to_string()))));
        assert_eq!(split_redirect("printf %s '>' >> /tmp/x"), ("printf %s '>'".to_string(), Some((true, "/tmp/x".to_string()))));
        assert_eq!(split_redirect("echo hi"), ("echo hi".to_string(), None));
    }

    #[test]
    fn splits_top_level_semicolons_only() {
        let stmts = split_top("cd /a/b; VAR='x;y' ./prog", ';');
        assert_eq!(stmts, vec!["cd /a/b", " VAR='x;y' ./prog"]);
    }
}
