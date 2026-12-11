//! Post-mortem logger on the POP 4 over USB (session plan P7, Block C4 / E).
//!
//! `start` runs a low-priority loop on the scanner that appends, every 3 s, to
//! `/data/scdiag/diag.log` (flash, so it survives the power cycle after a hang):
//! - `K` lines: the kernel log lines that are new since the last look, read with plain `dmesg`
//!   (never `dmesg -c`: the buffer is left as it is), without the DSP's per-frame lines;
//! - one `@@` line: time, uptime and `/proc/loadavg`;
//! - `T` lines: state and wchan of every thread of `zxmain` and `rkaiq_3A_server` (all threads
//!   every 60 s, only the changed ones in between);
//! - `Z` lines: what is new at the end of `/tmp/webroot/zxmain.log` (at most 4 KB per look).
//!
//! It runs `sync` every 15 s, rotates the log at 2 MB (`diag.log` + `diag.log.1`, about 4 MB at
//! most), stops by itself after 2 h or when `/data` gets below 8 MB free, and only starts with at
//! least 32 MB free. `stop` removes the run flag (the loop ends within a few seconds; nothing is
//! killed). `get` copies the log to the PC, `delete` removes `/data/scdiag` when the loop has
//! ended. The loop itself survives no reboot: its script and its run flag (`/tmp/scdiag/run`) live
//! in `/tmp`, so after the power cycle of a hang nothing is left that `delete` or the next `start`
//! would take for a running logger.
//!
//! Every subcommand opens the scanner: run it only with ScanCraft and Revo Scan closed and the
//! scanner idle (one client at a time, docs/HANDOFF.md section 3). The tool refuses otherwise and
//! takes the scanner lock. The loop may run while the app streams: it is on the scanner and sends
//! nothing over USB. Do not run it together with `usb_dsplog start` (that one empties the kernel
//! log with `dmesg -c`, so this one would miss lines): `start` refuses while it runs.
//!
//! ```text
//! usb_scdiag start | status | stop | get <dir on this PC> [--tail <KB>] | delete
//! ```

#![cfg_attr(not(windows), allow(dead_code))]

#[cfg(windows)]
#[path = "common/ro_shell.rs"]
mod ro_shell;

const USAGE: &str = "usage: usb_scdiag start | status | stop | get <dir on this PC> [--tail <KB>] | delete

Post-mortem logger on the scanner (session plan P7): every 3 s new kernel-log lines (no dmesg -c),
load, zxmain / rkaiq thread states, new zxmain.log lines -> /data/scdiag/diag.log; sync every 15 s,
4 MB cap, stops by itself after 2 h. Run each subcommand only with ScanCraft and Revo Scan closed
and the scanner idle; the loop itself may keep running during the app's scans.
  start          check free space and usb_dsplog, then start the loop (refused if it runs)
  status         run flag, loop alive, log sizes, free space, last lines
  stop           remove the run flag; the loop ends within a few seconds (nothing is killed)
  get DIR        copy diag.log.1 + diag.log to DIR on this PC (serials redacted);
                 --tail KB copies only the last KB of each
  delete         remove /data/scdiag (refused while the loop runs)";

#[cfg(not(windows))]
fn main() {
    eprintln!("usb_scdiag runs on Windows only\n\n{USAGE}");
}

#[derive(Debug, Clone)]
enum Cmd {
    Start,
    Status,
    Stop,
    Get { dir: std::path::PathBuf, tail_kb: Option<u32> },
    Delete,
}

fn parse(args: &[String]) -> Result<Cmd, String> {
    match args.first().map(String::as_str) {
        Some("start") if args.len() == 1 => Ok(Cmd::Start),
        Some("status") if args.len() == 1 => Ok(Cmd::Status),
        Some("stop") if args.len() == 1 => Ok(Cmd::Stop),
        Some("delete") if args.len() == 1 => Ok(Cmd::Delete),
        Some("get") if args.len() == 2 || args.len() == 4 => {
            let dir = std::path::PathBuf::from(&args[1]);
            let tail_kb = if args.len() == 4 {
                if args[2] != "--tail" {
                    return Err(format!("unknown option {}", args[2]));
                }
                let kb: u32 = args[3].parse().map_err(|_| format!("--tail {:?} is not a number", args[3]))?;
                if !(1..=4096).contains(&kb) {
                    return Err("--tail must be 1..4096 KB".into());
                }
                Some(kb)
            } else {
                None
            };
            Ok(Cmd::Get { dir, tail_kb })
        }
        Some(other) => Err(format!("unknown subcommand or wrong arguments: {other}")),
        None => Err("no subcommand".into()),
    }
}

#[cfg(windows)]
fn main() -> std::process::ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let cmd = match parse(&args) {
        Ok(c) => c,
        Err(e) => {
            eprintln!("usb_scdiag: {e}\n\n{USAGE}");
            return std::process::ExitCode::from(2);
        }
    };
    if let Cmd::Get { dir, .. } = &cmd {
        if !dir.is_dir() {
            eprintln!("usb_scdiag: {} is not a folder on this PC", dir.display());
            return std::process::ExitCode::from(2);
        }
    }
    let _ = env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("warn")).try_init();
    let _lock = ro_shell::guard("usb_scdiag");
    match run(cmd) {
        Ok(()) => std::process::ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("usb_scdiag: {e}");
            std::process::ExitCode::FAILURE
        }
    }
}

/// The loop on the scanner (busybox ash). Writes only under /data/scdiag (the log, its rotation,
/// the pid file) and /tmp/scdiag (the run flag, the previous thread list and the last kernel time
/// stamp). The run flag is in /tmp so that a power cycle removes it together with the loop.
#[cfg(windows)]
const LOOP_SCRIPT: &str = r#"D=/data/scdiag
T=/tmp/scdiag
L=$D/diag.log
Z=/tmp/webroot/zxmain.log
CAP=2097152
mkdir -p $T || exit 1
echo $$ > $D/pid
t0=$(cut -d. -f1 /proc/uptime)
last=$(cut -d' ' -f1 /proc/uptime)
zsz=0
[ -f $Z ] && zsz=$(( $(wc -c < $Z) - 2048 ))
[ $zsz -lt 0 ] && zsz=0
echo "@@ start $(date) uptime=$t0 pid=$$ (kernel lines from now on, zxmain.log from 2 KB back)" >> $L
i=0
while [ -f $T/run ]; do
  up=$(cut -d. -f1 /proc/uptime)
  if [ $((up - t0)) -ge 7200 ]; then echo "@@ self-stop after 2 h" >> $L; break; fi
  if [ $((i % 20)) -eq 0 ]; then
    fr=$(df -k /data | tail -n 1 | awk '{print $(NF-2)}')
    if [ "${fr:-0}" -lt 8192 ]; then echo "@@ self-stop: /data has ${fr} KB free" >> $L; break; fi
  fi
  {
    echo "@@ $(date +%H:%M:%S) up=$(cut -d' ' -f1 /proc/uptime) load=$(cat /proc/loadavg)"
    dmesg | awk -v t="$last" -v f=$T/last '
      substr($0,1,1)=="[" { s=$0; sub(/^\[ */,"",s); ts=s; sub(/\].*/,"",ts); ts+=0
        if (ts <= t+0) next
        m=ts
        if ($0 ~ /algo_task|trigger.end|hold.status|rk1608_dev_|send.msg.len/) { skip++; next }
        if (++n > 400) { over++; next }
        print "K " $0 }
      END { print ((m > 0) ? m : t) > f
        if (skip) print "K (" skip " per-frame DSP lines left out)"
        if (over) print "K (" over " more lines left out, 400 per look)" }'
    for name in zxmain rkaiq_3A_server; do
      for p in $(pidof $name); do
        for th in /proc/$p/task/*; do
          st=?; w=?; c=?
          while read k v rest; do [ "$k" = "State:" ] && { st=$v; break; }; done < $th/status
          read w < $th/wchan
          read c < $th/comm
          echo "$name $p ${th##*/} $c $st ${w:-0}"
        done
      done
    done > $T/cur 2>/dev/null
    if [ $((i % 20)) -eq 0 ] || [ ! -f $T/prev ]; then
      sed 's/^/T /' $T/cur
    else
      awk 'NR==FNR { p[$0]=1; next } !($0 in p) { print "T " $0 }' $T/prev $T/cur
    fi
    mv -f $T/cur $T/prev
    if [ -f $Z ]; then
      s=$(wc -c < $Z)
      [ $s -lt $zsz ] && { echo "Z (zxmain.log restarted)"; zsz=0; }
      if [ $s -gt $zsz ]; then
        n=$((s - zsz))
        [ $n -gt 4096 ] && { echo "Z ($((n - 4096)) bytes left out)"; n=4096; }
        tail -c $n $Z | sed 's/^/Z /'
        echo
        zsz=$s
      fi
    fi
  } >> $L 2>&1
  last=$(cat $T/last 2>/dev/null || echo $last)
  [ $(wc -c < $L) -gt $CAP ] && mv -f $L $L.1
  i=$((i + 1))
  [ $((i % 5)) -eq 0 ] && sync
  sleep 3
done
rm -f $T/run $D/pid
echo "@@ stopped $(date)" >> $L
sync
"#;

/// Status lines: `name=value` (parsed by [`field`]) plus the last log lines.
#[cfg(windows)]
const STATUS_SCRIPT: &str = r#"D=/data/scdiag
echo free_kb=$(df -k /data | tail -n 1 | awk '{print $(NF-2)}')
[ -f /tmp/scdiag/run ] && echo run_flag=1 || echo run_flag=0
p=$(cat $D/pid 2>/dev/null)
if [ -n "$p" ] && grep -q scdiag /proc/$p/cmdline 2>/dev/null; then echo running=1; else echo running=0; fi
echo dsplog=$(grep -l '[d]splog.sh' /proc/[0-9]*/cmdline 2>/dev/null | wc -l)
echo log_bytes=$(cat $D/diag.log 2>/dev/null | wc -c)
echo log1_bytes=$(cat $D/diag.log.1 2>/dev/null | wc -c)
echo uptime=$(cut -d' ' -f1 /proc/uptime)
echo "-- last lines:"
tail -n 8 $D/diag.log 2>/dev/null"#;

/// The value of a `name=value` line of a script's output, trimmed (busybox `wc` may pad).
fn field<'a>(out: &'a str, name: &str) -> Option<&'a str> {
    out.lines().find_map(|l| l.trim().strip_prefix(name)?.strip_prefix('=')).map(str::trim)
}

#[cfg(windows)]
fn status(shell: &ro_shell::Shell) -> Result<String, String> {
    ro_shell::run_script(shell, STATUS_SCRIPT, std::time::Duration::from_secs(15))
}

#[cfg(windows)]
fn run(cmd: Cmd) -> Result<(), String> {
    use std::time::{Duration, Instant};
    let link = ro_shell::open("usb_scdiag")?;
    let shell = link.shell();
    match cmd {
        Cmd::Status => print!("{}", ro_shell::redact(&status(&shell)?)),
        Cmd::Start => {
            let st = status(&shell)?;
            let free: u64 = field(&st, "free_kb").and_then(|v| v.parse().ok()).ok_or_else(|| format!("free space on /data unreadable:\n{st}"))?;
            if field(&st, "running") != Some("0") || field(&st, "run_flag") != Some("0") {
                return Err(format!("the logger already runs (or its run flag is left; `stop` and wait, then `status`):\n{st}"));
            }
            if field(&st, "dsplog") != Some("0") {
                return Err("usb_dsplog's filter runs (it empties the kernel log with dmesg -c): `usb_dsplog stop` first".into());
            }
            if free < 32 * 1024 {
                return Err(format!("/data has only {free} KB free; the logger needs at least 32 MB"));
            }
            println!("/data: {free} KB free");
            ro_shell::write_checked(&shell, "/tmp/scdiag.sh", LOOP_SCRIPT)?;
            // Run flag first, then the loop fully detached (no terminal, no shared output), at the
            // lowest priority when `nice` exists.
            let launch = "mkdir -p /data/scdiag /tmp/scdiag && : > /tmp/scdiag/run || exit 1\n\
                          if command -v nice >/dev/null 2>&1; then nice -n 19 sh /tmp/scdiag.sh </dev/null >/dev/null 2>&1 &\n\
                          else sh /tmp/scdiag.sh </dev/null >/dev/null 2>&1 & fi\n\
                          sleep 2\necho pid=$(cat /data/scdiag/pid 2>/dev/null)";
            let out = ro_shell::run_script(&shell, launch, Duration::from_secs(15))?;
            match field(&out, "pid").filter(|p| !p.is_empty()) {
                Some(pid) => println!("logger started (pid {pid}); `usb_scdiag status` shows it, `stop` ends it, it ends by itself after 2 h"),
                None => return Err(format!("the logger did not report its pid:\n{out}\nrun `usb_scdiag status`")),
            }
        }
        Cmd::Stop => {
            ro_shell::short(&shell, "rm -f /tmp/scdiag/run")?;
            let t = Instant::now();
            loop {
                std::thread::sleep(Duration::from_secs(2));
                let st = status(&shell)?;
                if field(&st, "running") == Some("0") {
                    println!("logger stopped after {} s", t.elapsed().as_secs());
                    print!("{}", ro_shell::redact(&st));
                    break;
                }
                if t.elapsed() > Duration::from_secs(20) {
                    return Err(format!("the logger still runs 20 s after its run flag was removed (it ends after its current look):\n{st}"));
                }
            }
        }
        Cmd::Get { dir, tail_kb } => {
            let stamp = ro_shell::token();
            for name in ["diag.log.1", "diag.log"] {
                let path = format!("/data/scdiag/{name}");
                let bytes = match tail_kb {
                    None => shell.read_file(&path).map_err(|e| format!("read {path}: {e}"))?,
                    Some(kb) => {
                        let tmp = format!("/tmp/scd{stamp}.t");
                        let out = ro_shell::run_script(&shell, &format!("tail -c {} {path} > {tmp} 2>/dev/null; echo ok", kb * 1024), Duration::from_secs(15))?;
                        if !out.contains("ok") {
                            return Err(format!("tail of {path} failed: {out}"));
                        }
                        let b = shell.read_file(&tmp).map_err(|e| format!("read {tmp}: {e}"))?;
                        ro_shell::short(&shell, &format!("rm -f {tmp}"))?;
                        b
                    }
                };
                if bytes.is_empty() {
                    println!("{path}: empty or missing");
                    continue;
                }
                let target = dir.join(format!("scdiag-{stamp}-{name}"));
                std::fs::write(&target, ro_shell::redact(&String::from_utf8_lossy(&bytes))).map_err(|e| format!("write {}: {e}", target.display()))?;
                println!("{path}: {} bytes -> {}", bytes.len(), target.display());
            }
        }
        Cmd::Delete => {
            let st = status(&shell)?;
            if field(&st, "running") != Some("0") || field(&st, "run_flag") != Some("0") {
                return Err(format!("the logger still runs or its run flag is set: `usb_scdiag stop` first\n{st}"));
            }
            ro_shell::short(&shell, "rm -rf /data/scdiag /tmp/scdiag /tmp/scdiag.sh")?;
            std::thread::sleep(Duration::from_secs(1));
            let st = status(&shell)?;
            println!("deleted; log_bytes={} log1_bytes={}", field(&st, "log_bytes").unwrap_or("?"), field(&st, "log1_bytes").unwrap_or("?"));
        }
    }
    Ok(())
}
