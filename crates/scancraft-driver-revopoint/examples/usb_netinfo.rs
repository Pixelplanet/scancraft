//! Read-only look at the scanner's Wi-Fi setup over USB: which processes run (hostapd or
//! wpa_supplicant), the interfaces, the config files Revo Scan reads and writes
//! (`/data/hostapd.conf`, `/data/wpa_supplicant.config`, `/data/zx_conf.ini`) and the boot scripts
//! that start the Wi-Fi. Nothing persistent is changed: a script and its output go to `/tmp`
//! (RAM). Network names, passphrases, MAC addresses and the serial are redacted before printing.
//!
//! One client at a time: run it only while no other program uses the scanner, never during a stream.
//!
//! `cargo run --release -p scancraft-driver-revopoint --example usb_netinfo [-- <extra file> | !<command> ...]`

#[cfg(not(windows))]
fn main() {
    eprintln!("usb_netinfo runs on Windows only");
}

#[cfg(windows)]
fn main() {
    use scancraft_driver_revopoint::usb::{windows, UsbShell};
    use std::time::Duration;

    let extra: Vec<String> = std::env::args().skip(1).collect();
    let mut script = String::from(
        "exec > /tmp/netinfo.txt 2>&1\n\
         echo '== ps'; ps | grep -e hostapd -e wpa_ -e udhcp -e dnsmasq -e dhcp -e wifi -e wlan | grep -v grep\n\
         echo '== ifconfig'; ifconfig -a\n\
         echo '== iw'; iw dev 2>/dev/null\n\
         echo '== data'; ls -la /data\n\
         for f in /data/hostapd.conf /data/wpa_supplicant.config /data/wpa_supplicant.conf /data/zx_conf.ini /vendor/etc/firmware/config.txt; do echo \"== file $f\"; cat $f; done\n\
         echo '== boot scripts naming hostapd or wpa_supplicant';\n\
         for f in $(grep -rl -e hostapd -e wpa_supplicant -e OnOff /etc /oem /usr/bin /usr/sbin /data /vendor 2>/dev/null | grep -v -e '\\.so' -e /proc); do echo \"-- $f\"; case $f in *bin/hostapd|*bin/wpa_*) echo '(binary)';; *) head -c 6000 $f; echo;; esac; done\n",
    );
    for f in &extra {
        match f.strip_prefix('!') {
            Some(cmd) => script.push_str(&format!("echo '== run {cmd}'; {cmd}\n")),
            None => script.push_str(&format!("echo '== file {f}'; cat {f}\n")),
        }
    }
    script.push_str("echo '== end'\n");

    // One client at a time (HANDOFF §3): not while the app or another tool holds the scanner.
    let _lock = scancraft_driver_revopoint::scanner_lock::ScannerLock::try_acquire("usb_netinfo").unwrap_or_else(|holder| {
        eprintln!("usb_netinfo: {holder}");
        std::process::exit(2);
    });
    let link = windows::open(None).expect("open the scanner over USB");
    let shell = UsbShell::new(link.xu.clone());
    shell.command("rm -f /tmp/netinfo.sh /tmp/netinfo.txt").expect("command");
    std::thread::sleep(Duration::from_millis(300));
    shell.write_file("/tmp/netinfo.sh", &script).expect("write script");
    std::thread::sleep(Duration::from_millis(500));
    let back = shell.read_file("/tmp/netinfo.sh").expect("read back");
    if back != script.as_bytes() {
        panic!("script read back differs; not run");
    }
    shell.command("sh /tmp/netinfo.sh").expect("command");
    let mut text = String::new();
    // The recursive grep over the root file system takes a while on the scanner.
    for k in 0..120 {
        std::thread::sleep(Duration::from_millis(1000));
        let out = shell.read_file("/tmp/netinfo.txt").unwrap_or_default();
        text = String::from_utf8_lossy(&out).into_owned();
        if text.contains("== end") {
            break;
        }
        if k % 10 == 9 {
            eprintln!("waiting: {} bytes so far", text.len());
        }
    }
    shell.command("rm -f /tmp/netinfo.sh /tmp/netinfo.txt").ok();
    println!("{}", redact(&text));
}

/// Hides network names, passphrases, keys, MAC addresses and serial numbers.
#[cfg(windows)]
fn redact(text: &str) -> String {
    let secret_keys = ["ssid", "psk", "wpa_passphrase", "passphrase", "password", "wep_key0", "sae_password"];
    let mut out = String::new();
    for line in text.lines() {
        let trimmed = line.trim_start();
        let key = trimmed.split(['=', ' ']).next().unwrap_or("").trim_start_matches('#');
        let line = if secret_keys.contains(&key) && trimmed.contains('=') {
            let (k, _) = line.split_once('=').unwrap_or((line, ""));
            format!("{k}=<redacted>")
        } else {
            line.to_string()
        };
        out.push_str(&mask_macs_and_serials(&line));
        out.push('\n');
    }
    out
}

#[cfg(windows)]
fn mask_macs_and_serials(line: &str) -> String {
    let bytes: Vec<char> = line.chars().collect();
    let mut out = String::new();
    let mut i = 0;
    while i < bytes.len() {
        // MAC: xx:xx:xx:xx:xx:xx
        if i + 17 <= bytes.len() && (0..17).all(|k| if k % 3 == 2 { bytes[i + k] == ':' } else { bytes[i + k].is_ascii_hexdigit() }) {
            out.push_str("<mac>");
            i += 17;
            continue;
        }
        // Serial: D + 16 upper-case letters or digits.
        if bytes[i] == 'D' && i + 17 <= bytes.len() && (1..17).all(|k| bytes[i + k].is_ascii_uppercase() || bytes[i + k].is_ascii_digit()) {
            out.push_str("<serial>");
            i += 17;
            continue;
        }
        out.push(bytes[i]);
        i += 1;
    }
    out
}
