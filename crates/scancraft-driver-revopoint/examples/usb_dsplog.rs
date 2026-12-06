//! The scanner's DSP log over USB, like `tools/scanner/dsplog_start.sh` / `dsplog_get.sh` over
//! Wi-Fi: `start` runs a filter on the scanner that copies the meaningful DSP / kernel lines (the
//! meaning and result of every `rk_preisp` message) to `/tmp/dsp.log`; `get` prints that file and
//! empties it; `stop` ends the filter. Each call opens the scanner, so run it only while no other
//! program uses the scanner (one client at a time), never during a stream.
//!
//! `cargo run --release -p scancraft-driver-revopoint --example usb_dsplog -- start|get|stop`

#[cfg(not(windows))]
fn main() {
    eprintln!("usb_dsplog runs on Windows only");
}

#[cfg(windows)]
fn main() {
    use scancraft_driver_revopoint::usb::{windows, UsbShell};
    let what = std::env::args().nth(1).unwrap_or_default();
    // One client at a time (HANDOFF §3): not while the app or another tool holds the scanner.
    let _lock = scancraft_driver_revopoint::scanner_lock::ScannerLock::try_acquire("usb_dsplog").unwrap_or_else(|holder| {
        eprintln!("usb_dsplog: {holder}");
        std::process::exit(2);
    });
    let link = windows::open(None).expect("open the scanner over USB");
    let shell = UsbShell::new(link.xu.clone());
    match what.as_str() {
        "start" => {
            let script = "while true; do dmesg -c | grep -v -e algo_task -e trigger.end -e hold.status -e rk1608_dev_ -e send.msg.len >> /tmp/dsp.log; sleep 0.2; done\n";
            shell.command("rm -f /tmp/dsplog.sh /tmp/dsp.log").expect("command");
            std::thread::sleep(std::time::Duration::from_millis(300));
            shell.write_file("/tmp/dsplog.sh", script).expect("write script");
            std::thread::sleep(std::time::Duration::from_millis(500));
            let back = shell.read_file("/tmp/dsplog.sh").expect("read back");
            if back != script.as_bytes() {
                panic!("script read back differs: {:?}", String::from_utf8_lossy(&back));
            }
            shell.command("sh /tmp/dsplog.sh > /dev/null 2>&1 &").expect("command");
            println!("DSP log filter started");
        }
        "get" => {
            let log = shell.read_file("/tmp/dsp.log").expect("read /tmp/dsp.log");
            for line in String::from_utf8_lossy(&log).lines() {
                // Drop the kernel timestamp and the DSP prefix, as dsplog_get.sh does.
                let line = line.trim_start_matches('[').split_once("] ").map_or(line, |(_, rest)| rest);
                let line = line.strip_prefix("rk1608 spi1.0: DSP(0): ").map_or(line, |rest| rest.split_once(": ").map_or(rest, |(_, r)| r));
                println!("{line}");
            }
            shell.command("cp /dev/null /tmp/dsp.log").expect("command");
        }
        "stop" => {
            shell.command("pkill -f dsplog.sh").expect("command");
            println!("DSP log filter stopped");
        }
        _ => eprintln!("usage: usb_dsplog start|get|stop"),
    }
}
