//! Read-only look at the POP 4's key path and IMU query over USB (session plan P6, Block C).
//!
//! Runs a fixed list of read-only shell commands through the driver's USB shell (HID `TRANS_CMD`
//! reports for commands, the extension unit's file channel for reading files back), the same
//! route as `usb_dsplog` / `usb_hid_check`. Nothing outside `/tmp` (a RAM disk) is written, no
//! service is restarted, no DSP message is sent, no stream is started, nothing is killed.
//!
//! Run only with ScanCraft and Revo Scan closed and the scanner idle (one client at a time,
//! docs/HANDOFF.md section 3). The tool refuses while one of them runs and takes the scanner lock.
//!
//! ```text
//! usb_shell_ro keys              input devices, /dev/input, who holds an event device, key lines
//!                                of the kernel log, linux,code entries of the device tree
//! usb_shell_ro evdev <N> <count> start one detached background `dd` that copies <count> events
//!                                of /dev/input/event<N> to /tmp/ev.bin and then ends by itself
//! usb_shell_ro evget             read /tmp/ev.bin back and decode it (64-bit and 32-bit
//!                                input_event layouts); says whether the dd still runs
//! usb_shell_ro imu [count]       time `cam_type=imu&get_IMUStatus` (count 1..5, 3 s apart)
//! ```
//!
//! `cargo run --release -p scancraft-driver-revopoint --example usb_shell_ro -- keys`

#![cfg_attr(not(windows), allow(dead_code))]

#[cfg(windows)]
#[path = "common/ro_shell.rs"]
mod ro_shell;

const USAGE: &str = "usage: usb_shell_ro keys | evdev <N 0..31> <count 1..256> | evget | imu [count 1..5]

Read-only tools for the POP 4 over USB (session plan P6). Run only with ScanCraft and Revo Scan
closed and the scanner idle: the tool refuses otherwise and takes the scanner lock.
  keys          list input devices, /dev/input, holders of event devices, key lines of dmesg
  evdev N C     start a detached dd: C events of /dev/input/eventN -> /tmp/ev.bin (ends by itself
                after C events; if no key is pressed it waits until the next reboot, harmless).
                Do not start a stream before the next reboot while that dd may still run.
  evget         read /tmp/ev.bin and decode the events
  imu [count]   time get_IMUStatus (10 s timeout each), count times 3 s apart";

#[cfg(not(windows))]
fn main() {
    eprintln!("usb_shell_ro runs on Windows only\n\n{USAGE}");
}

#[cfg(windows)]
fn main() -> std::process::ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let cmd = match parse(&args) {
        Ok(c) => c,
        Err(e) => {
            eprintln!("usb_shell_ro: {e}\n\n{USAGE}");
            return std::process::ExitCode::from(2);
        }
    };
    let _ = env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("warn")).try_init();
    let _lock = ro_shell::guard("usb_shell_ro");
    // Returning (not `process::exit`) runs every destructor: the link, then the scanner lock.
    match run(cmd) {
        Ok(()) => std::process::ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("usb_shell_ro: {e}");
            std::process::ExitCode::FAILURE
        }
    }
}

#[derive(Debug, Clone, Copy)]
enum Cmd {
    Keys,
    Evdev { n: u32, count: u32 },
    Evget,
    Imu { count: u32 },
}

fn parse(args: &[String]) -> Result<Cmd, String> {
    let num = |s: Option<&String>, what: &str, lo: u32, hi: u32| -> Result<u32, String> {
        let s = s.ok_or_else(|| format!("{what} missing"))?;
        let v: u32 = s.parse().map_err(|_| format!("{what} {s:?} is not a number"))?;
        if !(lo..=hi).contains(&v) {
            return Err(format!("{what} {v} outside {lo}..{hi}"));
        }
        Ok(v)
    };
    match args.first().map(String::as_str) {
        Some("keys") if args.len() == 1 => Ok(Cmd::Keys),
        Some("evdev") if args.len() == 3 => {
            Ok(Cmd::Evdev { n: num(args.get(1), "event device number", 0, 31)?, count: num(args.get(2), "event count", 1, 256)? })
        }
        Some("evget") if args.len() == 1 => Ok(Cmd::Evget),
        Some("imu") if args.len() <= 2 => {
            Ok(Cmd::Imu { count: if args.len() == 2 { num(args.get(1), "count", 1, 5)? } else { 1 } })
        }
        Some(other) => Err(format!("unknown subcommand or wrong arguments: {other}")),
        None => Err("no subcommand".into()),
    }
}

/// Read-only inventory of the key path. Every line only reads (`cat`, `ls`, `readlink`, `dmesg`
/// without `-c`, `od` of device-tree properties).
#[cfg(windows)]
const KEYS_SCRIPT: &str = r#"echo "== uname"; uname -a
echo "== /proc/bus/input/devices"; cat /proc/bus/input/devices
echo "== ls -l /dev/input"; ls -l /dev/input /dev/input/by-path 2>&1
echo "== /sys/class/input"
for d in /sys/class/input/input*; do echo "$d name=$(cat $d/name 2>/dev/null) phys=$(cat $d/phys 2>/dev/null) key=$(cat $d/capabilities/key 2>/dev/null) ev=$(cat $d/capabilities/ev 2>/dev/null)"; done
echo "== event readers (proc fd -> /dev/input)"
for p in /proc/[0-9]*; do for f in $p/fd/*; do l=$(readlink $f 2>/dev/null); case "$l" in /dev/input/*) echo "${p#/proc/} $(cat $p/comm 2>/dev/null) ${f##*/} -> $l";; esac; done; done
echo "== tools"; for t in getevent evtest hexdump od dd; do command -v $t || echo "$t: none"; done
echo "== dmesg (input/key/adc/gpio, last 80)"; dmesg | grep -i -e input -e key -e adc -e gpio | tail -n 80
echo "== device tree linux,code"
find /proc/device-tree -name 'linux,code' 2>/dev/null | head -n 40 | while read f; do echo "$f $(od -An -tx1 $f)"; done
find /proc/device-tree -name 'press-threshold-microvolt' 2>/dev/null | head -n 20"#;

#[cfg(windows)]
fn run(cmd: Cmd) -> Result<(), String> {
    use std::time::Duration;
    let link = ro_shell::open("usb_shell_ro")?;
    let shell = link.shell();
    match cmd {
        Cmd::Keys => {
            let out = ro_shell::run_script(&shell, KEYS_SCRIPT, Duration::from_secs(30))?;
            print!("{}", ro_shell::redact(&out));
        }
        Cmd::Evdev { n, count } => {
            // Check first: the device exists and no earlier dd still copies into /tmp/ev.bin.
            let check = format!(
                "[ -c /dev/input/event{n} ] && echo dev=yes || echo dev=no\necho running=$(grep -l '[o]f=/tmp/ev.bin' /proc/[0-9]*/cmdline 2>/dev/null | wc -l)"
            );
            let out = ro_shell::run_script(&shell, &check, Duration::from_secs(10))?;
            print!("{out}");
            if field(&out, "dev") != Some("yes") {
                return Err(format!("/dev/input/event{n} does not exist on the scanner (see `usb_shell_ro keys`)"));
            }
            if field(&out, "running") != Some("0") {
                return Err("an earlier evdev dd still runs (it ends after its count of events, or at the next reboot); not starting a second one. Read it with `evget`.".into());
            }
            // bs=24 reads one event per read on both layouts (evdev returns only whole events:
            // 24 bytes on a 64-bit reader, 16 on a 32-bit one, which dd counts as a partial
            // record). Fully detached: no terminal, no shared output, ends after `count` events.
            let start = format!(
                "rm -f /tmp/ev.bin /tmp/ev.dd\nuname -m > /tmp/ev.arch\ndd if=/dev/input/event{n} of=/tmp/ev.bin bs=24 count={count} </dev/null >/dev/null 2>/tmp/ev.dd &\necho started"
            );
            let out = ro_shell::run_script(&shell, &start, Duration::from_secs(10))?;
            print!("{out}");
            println!(
                "dd copies {count} events of /dev/input/event{n} to /tmp/ev.bin and ends by itself; press the buttons now, then run `usb_shell_ro evget`.\n\
                 If fewer events come, the dd keeps waiting until the next reboot (harmless): do not start a stream before that reboot."
            );
        }
        Cmd::Evget => {
            let info = "ls -l /tmp/ev.bin 2>&1\necho arch=$(cat /tmp/ev.arch 2>/dev/null)\necho dd: $(cat /tmp/ev.dd 2>/dev/null)\necho running=$(grep -l '[o]f=/tmp/ev.bin' /proc/[0-9]*/cmdline 2>/dev/null | wc -l)";
            let out = ro_shell::run_script(&shell, info, Duration::from_secs(10))?;
            print!("{out}");
            let bytes = shell.read_file("/tmp/ev.bin").map_err(|e| format!("read /tmp/ev.bin: {e}"))?;
            println!("/tmp/ev.bin: {} bytes", bytes.len());
            print!("{}", decode_events(&bytes));
        }
        Cmd::Imu { count } => {
            use scancraft_driver_revopoint::usb::UsbControl;
            let rt = tokio::runtime::Builder::new_current_thread().enable_all().build().map_err(|e| e.to_string())?;
            let ctl = scancraft_driver_revopoint::control::Control::with_transport(UsbControl::new(link.shell()), "usb");
            for i in 0..count {
                if i > 0 {
                    std::thread::sleep(Duration::from_secs(3));
                }
                let t = std::time::Instant::now();
                let r = rt.block_on(ctl.cgi_once("cam_type=imu&get_IMUStatus"));
                let ms = t.elapsed().as_millis();
                match r {
                    Ok(Some(body)) => println!("get_IMUStatus #{}: {ms} ms: {}", i + 1, ro_shell::redact(body.trim())),
                    Ok(None) => println!("get_IMUStatus #{}: {ms} ms: busy", i + 1),
                    Err(e) => println!("get_IMUStatus #{}: {ms} ms: error {e}", i + 1),
                }
            }
        }
    }
    Ok(())
}

/// The value of a `name=value` line of a script's output, trimmed (busybox `wc` may pad).
fn field<'a>(out: &'a str, name: &str) -> Option<&'a str> {
    out.lines().find_map(|l| l.trim().strip_prefix(name)?.strip_prefix('=')).map(str::trim)
}

/// Linux key code names for the codes Revo's key map uses (0x72 Play, 0x9E M, 0x73 / 0x8B + / -).
fn key_name(code: u16) -> &'static str {
    match code {
        114 => "KEY_VOLUMEDOWN (0x72, Revo: Play)",
        115 => "KEY_VOLUMEUP (0x73, Revo: + or -)",
        116 => "KEY_POWER",
        139 => "KEY_MENU (0x8B, Revo: + or -)",
        158 => "KEY_BACK (0x9E, Revo: M)",
        0x60 => "KEY_KPENTER (0x60, Revo alt for 0x73)",
        0x55 => "0x55 (Revo alt for 0x8B)",
        _ => "",
    }
}

fn type_name(t: u16) -> &'static str {
    match t {
        0 => "EV_SYN",
        1 => "EV_KEY",
        2 => "EV_REL",
        3 => "EV_ABS",
        4 => "EV_MSC",
        5 => "EV_SW",
        0x14 => "EV_REP",
        _ => "?",
    }
}

/// Decodes `input_event`s: the 64-bit layout (`i64 sec, i64 usec, u16 type, u16 code, i32
/// value`, 24 bytes) and the 32-bit one (`i32` times, 16 bytes); the layout whose events all look
/// plausible is printed (both when both do).
fn decode_events(bytes: &[u8]) -> String {
    use std::fmt::Write;
    let mut out = String::new();
    if bytes.is_empty() {
        out.push_str("no events (an empty file means nothing was pressed yet, or zxmain grabs the device)\n");
        return out;
    }
    for (size, name) in [(24usize, "64-bit"), (16, "32-bit")] {
        if !bytes.len().is_multiple_of(size) {
            let _ = writeln!(out, "{name} layout: {} bytes is not a multiple of {size}", bytes.len());
            continue;
        }
        let events: Vec<(i64, i64, u16, u16, i32)> = bytes
            .chunks_exact(size)
            .map(|e| {
                let (sec, usec, rest) = if size == 24 {
                    (i64::from_le_bytes(e[0..8].try_into().unwrap()), i64::from_le_bytes(e[8..16].try_into().unwrap()), &e[16..])
                } else {
                    (i32::from_le_bytes(e[0..4].try_into().unwrap()) as i64, i32::from_le_bytes(e[4..8].try_into().unwrap()) as i64, &e[8..])
                };
                (sec, usec, u16::from_le_bytes([rest[0], rest[1]]), u16::from_le_bytes([rest[2], rest[3]]), i32::from_le_bytes(rest[4..8].try_into().unwrap()))
            })
            .collect();
        let plausible = events.iter().all(|&(sec, usec, ty, _, _)| (0..1_000_000).contains(&usec) && sec >= 0 && ty <= 0x1f);
        let _ = writeln!(out, "{name} layout: {} events, {}", events.len(), if plausible { "plausible" } else { "NOT plausible" });
        if !plausible {
            continue;
        }
        let t0 = events.first().map(|e| e.0 as f64 + e.1 as f64 * 1e-6).unwrap_or(0.0);
        for (sec, usec, ty, code, value) in events {
            let t = sec as f64 + usec as f64 * 1e-6;
            let what = match (ty, value) {
                (1, 0) => "up",
                (1, 1) => "down",
                (1, 2) => "repeat",
                _ => "",
            };
            let _ = writeln!(
                out,
                "  {t:14.6} (+{:7.3} s) {:<6} code {code:3} (0x{code:02x}) value {value} {what} {}",
                t - t0,
                type_name(ty),
                if ty == 1 { key_name(code) } else { "" }
            );
        }
    }
    out
}
