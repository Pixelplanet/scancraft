//! Switch the POP 4's Wi-Fi modes over USB (`docs/protocol/wifi-modes.md`): its own access point
//! (`/data/hostapd.conf`) and joining a network (`/data/wpa_supplicant.config`) each have an
//! `#OnOff=enable|disable` line that the scanner reads once at boot.
//!
//! - `show`: both flags, which Wi-Fi processes run, the interfaces' addresses.
//! - `set ap=on|off station=on|off`: before the first change each file is copied once to
//!   `<file>.scancraft-orig` on the scanner; only the `#OnOff=` line is changed (added at the top
//!   when missing), the files are read back and synced. Refuses to turn both off.
//! - `restore`: copies the `.scancraft-orig` files back.
//! - `reboot`: `sync; reboot` (the scanner is back after about 35-40 s). Takes effect of `set`.
//!
//! Network names and passphrases are never printed. One client at a time: run it only while no
//! other program uses the scanner, never during a stream.
//!
//! `cargo run --release -p scancraft-driver-revopoint --example usb_wifi_mode -- show|set ...|restore|reboot`

#[cfg(not(windows))]
fn main() {
    eprintln!("usb_wifi_mode runs on Windows only");
}

#[cfg(windows)]
fn main() {
    use scancraft_driver_revopoint::usb::{windows, UsbShell};
    use std::time::Duration;

    const AP: &str = "/data/hostapd.conf";
    const STA: &str = "/data/wpa_supplicant.config";
    let args: Vec<String> = std::env::args().skip(1).collect();
    let what = args.first().cloned().unwrap_or_else(|| "show".into());
    // One client at a time (HANDOFF §3): not while the app or another tool holds the scanner.
    let _lock = scancraft_driver_revopoint::scanner_lock::ScannerLock::try_acquire("usb_wifi_mode").unwrap_or_else(|holder| {
        eprintln!("usb_wifi_mode: {holder}");
        std::process::exit(2);
    });
    let link = windows::open(None).expect("open the scanner over USB");
    let shell = UsbShell::new(link.xu.clone());

    // Runs a script (written, read back, then run) whose output goes to /tmp/wifimode.txt.
    let run = |body: &str| -> String {
        let script = format!("exec > /tmp/wifimode.txt 2>&1\n{body}\necho '== end'\n");
        shell.command("rm -f /tmp/wifimode.sh /tmp/wifimode.txt").expect("command");
        std::thread::sleep(Duration::from_millis(300));
        shell.write_file("/tmp/wifimode.sh", &script).expect("write script");
        std::thread::sleep(Duration::from_millis(500));
        if shell.read_file("/tmp/wifimode.sh").expect("read back") != script.as_bytes() {
            panic!("script read back differs; not run");
        }
        shell.command("sh /tmp/wifimode.sh").expect("command");
        for _ in 0..30 {
            std::thread::sleep(Duration::from_millis(500));
            let out = String::from_utf8_lossy(&shell.read_file("/tmp/wifimode.txt").unwrap_or_default()).into_owned();
            if out.contains("== end") {
                shell.command("rm -f /tmp/wifimode.sh /tmp/wifimode.txt").ok();
                return out.replace("== end\n", "");
            }
        }
        panic!("the script did not finish");
    };
    let show = format!(
        "for f in {AP} {STA}; do echo \"$f: $(grep -iE '^#*[[:space:]]*onoff[[:space:]]*=' $f | head -1)\"; done\n\
         ls {AP}.scancraft-orig {STA}.scancraft-orig 2>/dev/null\n\
         echo 'processes:'; ps | grep -e hostapd -e wpa_supplicant -e udhcp | grep -v grep | sed 's/^ *[0-9]* *[a-z]* *[0-9]* *//'\n\
         echo 'addresses:'; ip -4 addr 2>/dev/null | grep -e '^[0-9]' -e inet || ifconfig | grep -e wlan -e 'inet addr'"
    );

    match what.as_str() {
        "show" => print!("{}", run(&show)),
        "set" => {
            let mut ap = None;
            let mut sta = None;
            for a in &args[1..] {
                let (k, v) = a.split_once('=').expect("set takes ap=on|off station=on|off");
                let v = match v {
                    "on" => "enable",
                    "off" => "disable",
                    _ => panic!("{a}: on or off"),
                };
                match k {
                    "ap" => ap = Some(v),
                    "station" => sta = Some(v),
                    _ => panic!("{a}: ap or station"),
                }
            }
            let mut body = String::new();
            for (file, value) in [(AP, ap), (STA, sta)] {
                let Some(value) = value else { continue };
                body.push_str(&format!(
                    "[ -f {file}.scancraft-orig ] || cp {file} {file}.scancraft-orig\n\
                     if grep -qiE '^#*[[:space:]]*onoff[[:space:]]*=' {file}; then sed -i -E 's/^#*[[:space:]]*[Oo][Nn][Oo][Ff][Ff][[:space:]]*=.*$/#OnOff={value}/' {file}; else sed -i '1i #OnOff={value}' {file}; fi\n"
                ));
            }
            // Never both off: check the result and undo from the originals if it happened.
            body.push_str(&format!(
                "if grep -qi 'onoff=disable' {AP} && grep -qi 'onoff=disable' {STA}; then cp {AP}.scancraft-orig {AP}; cp {STA}.scancraft-orig {STA}; echo 'REFUSED: both modes off; originals restored'; fi\nsync\n{show}"
            ));
            print!("{}", run(&body));
            println!("(takes effect after `reboot`)");
        }
        "restore" => print!("{}", run(&format!("for f in {AP} {STA}; do [ -f $f.scancraft-orig ] && cp $f.scancraft-orig $f && echo \"restored $f\"; done\nsync\n{show}"))),
        "reboot" => {
            shell.command("sync").expect("command");
            std::thread::sleep(Duration::from_millis(500));
            shell.command("reboot").ok();
            println!("reboot sent; the scanner is back after about 35-40 s");
        }
        other => panic!("unknown command {other}: show, set, restore, reboot"),
    }
}
