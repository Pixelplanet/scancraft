//! The POP 4's Wi-Fi settings (`docs/protocol/wifi-modes.md`): its own access point
//! (`/data/hostapd.conf`) and joining a network (`/data/wpa_supplicant.config`). Each file has an
//! `#OnOff=enable|disable` line that the boot script reads once, so a change takes effect after a
//! restart. Works over both links: files are read with `download=` and written with short
//! `printf` commands through the control shell, checked by reading them back, and only then moved
//! into place.
//!
//! Network names and passwords never go to the log: errors name the file, not its content.

use crate::control::Control;
use crate::protocol::RevopointCgiEndpoints;
use scancraft_driver::{AccessPointSettings, DriverError, NetworkChange, NetworkSettings, StationSettings};

pub const AP_FILE: &str = "/data/hostapd.conf";
pub const STATION_FILE: &str = "/data/wpa_supplicant.config";
/// The scanner's address on its own access point (`zx_start.sh`).
pub const AP_ADDRESS: &str = "192.168.179.1";
/// The longest `system_cmd` query sent at once: the firmware drops commands beyond roughly 150
/// characters (`docs/protocol/device-internals.md` §1).
const MAX_QUERY: usize = 140;

/// Whether `text` has an `#OnOff=` line, and its value (`enable` → `true`).
pub fn on_off(text: &str) -> Option<bool> {
    text.lines().find_map(|line| {
        let (key, value) = flag_line(line)?;
        let _ = key;
        Some(value.trim().eq_ignore_ascii_case("enable"))
    })
}

/// `(key, value)` of an `#OnOff=` line (case-insensitive, `#` and spaces optional, as the boot
/// script's `grep` accepts it).
fn flag_line(line: &str) -> Option<(&str, &str)> {
    let rest = line.trim_start().trim_start_matches('#').trim_start();
    let (key, value) = rest.split_once('=')?;
    key.trim().eq_ignore_ascii_case("onoff").then_some((key, value))
}

/// Value of the first `key=` line (not commented out).
fn value_of<'a>(text: &'a str, key: &str) -> Option<&'a str> {
    text.lines().find_map(|line| {
        let line = line.trim_start();
        let (k, v) = line.split_once('=')?;
        (k.trim() == key).then_some(v)
    })
}

/// Reads the access point settings from `hostapd.conf` (`None` = file missing: the factory
/// default, an open access point, comes back at the next boot).
pub fn parse_access_point(text: Option<&str>) -> AccessPointSettings {
    let Some(text) = text else {
        return AccessPointSettings { enabled: true, ssid: String::new(), has_password: false, address: Some(AP_ADDRESS.into()) };
    };
    let wpa = value_of(text, "wpa").map(str::trim).unwrap_or("0");
    AccessPointSettings {
        // A missing flag counts as on (zx_start.sh).
        enabled: on_off(text).unwrap_or(true),
        ssid: value_of(text, "ssid").unwrap_or("").to_string(),
        has_password: wpa != "0" && value_of(text, "wpa_passphrase").is_some_and(|p| !p.is_empty()),
        address: Some(AP_ADDRESS.into()),
    }
}

/// Reads the station settings from `wpa_supplicant.config` (`None` = file missing: off).
pub fn parse_station(text: Option<&str>) -> StationSettings {
    let Some(text) = text else {
        return StationSettings { enabled: false, ssid: None, has_password: false };
    };
    let ssid = value_of(text, "ssid").and_then(decode_ssid);
    let open = value_of(text, "key_mgmt").is_some_and(|k| k.trim() == "NONE");
    StationSettings {
        enabled: on_off(text).unwrap_or(false),
        ssid,
        has_password: !open && value_of(text, "psk").is_some_and(|p| !p.trim().is_empty()),
    }
}

/// `"name"` or the hex form `wpa_supplicant` also accepts.
fn decode_ssid(value: &str) -> Option<String> {
    let v = value.trim();
    if let Some(inner) = v.strip_prefix('"').and_then(|s| s.strip_suffix('"')) {
        return Some(inner.to_string());
    }
    if v.len() % 2 == 0 && !v.is_empty() && v.bytes().all(|b| b.is_ascii_hexdigit()) {
        let bytes: Vec<u8> = (0..v.len()).step_by(2).filter_map(|i| u8::from_str_radix(&v[i..i + 2], 16).ok()).collect();
        return String::from_utf8(bytes).ok();
    }
    None
}

/// `ssid=` value for `wpa_supplicant`: quoted when printable ASCII (it takes everything up to the
/// last quote, so a quote inside is fine), else hex.
fn encode_ssid(ssid: &str) -> String {
    if ssid.chars().all(|c| c.is_ascii() && !c.is_ascii_control()) {
        format!("\"{ssid}\"")
    } else {
        ssid.bytes().map(|b| format!("{b:02x}")).collect()
    }
}

/// Sets the `#OnOff=` line of `text` (added at the top when missing), keeping everything else.
pub fn set_on_off(text: &str, enabled: bool) -> String {
    let flag = format!("#OnOff={}", if enabled { "enable" } else { "disable" });
    let mut found = false;
    let mut out: Vec<String> = Vec::new();
    for line in text.lines() {
        if !found && flag_line(line).is_some() {
            out.push(flag.clone());
            found = true;
        } else {
            out.push(line.to_string());
        }
    }
    if !found {
        out.insert(0, flag);
    }
    join_lines(out)
}

fn join_lines(lines: Vec<String>) -> String {
    let mut s = lines.join("\n");
    s.push('\n');
    s
}

/// Sets the access point's password in `hostapd.conf`: WPA2 (`wpa=2`, `wpa_passphrase`,
/// `WPA-PSK`, `CCMP`) as Revo's `setApNetworkingInfo` writes it, or an open network (`wpa=0`, no
/// passphrase) for an empty password. Every other line stays.
pub fn set_access_point_password(text: &str, password: &str) -> String {
    let secured = !password.is_empty();
    let mut out: Vec<String> = Vec::new();
    let mut seen = [false; 3]; // wpa, wpa_key_mgmt, wpa_pairwise
    for line in text.lines() {
        let key = line.trim_start().split_once('=').map(|(k, _)| k.trim()).unwrap_or("");
        match key {
            "wpa" => {
                seen[0] = true;
                out.push(format!("wpa={}", if secured { 2 } else { 0 }));
            }
            "wpa_passphrase" => {
                if secured {
                    out.push(format!("wpa_passphrase={password}"));
                }
            }
            "wpa_key_mgmt" => {
                seen[1] = true;
                out.push(line.to_string());
            }
            "wpa_pairwise" => {
                seen[2] = true;
                out.push(line.to_string());
            }
            _ => out.push(line.to_string()),
        }
    }
    if !seen[0] {
        out.push(format!("wpa={}", if secured { 2 } else { 0 }));
    }
    if secured {
        if !out.iter().any(|l| l.starts_with("wpa_passphrase=")) {
            let at = out.iter().position(|l| l.starts_with("wpa=")).map(|i| i + 1).unwrap_or(out.len());
            out.insert(at, format!("wpa_passphrase={password}"));
        }
        if !seen[1] {
            out.push("wpa_key_mgmt=WPA-PSK".into());
        }
        if !seen[2] {
            out.push("wpa_pairwise=CCMP".into());
        }
    }
    join_lines(out)
}

/// A whole `wpa_supplicant.config` for joining `ssid`, as Revo's `setTerminalNetworkingInfo`
/// writes it (WPA2 / WPA3 personal with the passphrase, or an open network), with `enabled`.
pub fn station_config(enabled: bool, ssid: &str, password: &str) -> String {
    let mut s = format!(
        "#OnOff={}\nctrl_interface=/var/run/wpa_supplicant\nap_scan=1\nupdate_config=1\n\nnetwork={{\nssid={}\n",
        if enabled { "enable" } else { "disable" },
        encode_ssid(ssid)
    );
    if password.is_empty() {
        s.push_str("key_mgmt=NONE\n");
    } else {
        s.push_str(&format!(
            "psk=\"{password}\"\nkey_mgmt=WPA-PSK WPA-PSK-SHA256 SAE\nieee80211w=1\npairwise=CCMP TKIP\ngroup=CCMP TKIP\nproto=WPA RSN\n"
        ));
    }
    s.push_str("}\n");
    s
}

/// The new contents of both files for `change`, from the current ones. `None` for a file that
/// does not change. Refuses a change that would leave both modes off (the scanner could then only
/// be reached over USB), a station without a network, and passwords the scanner would reject.
pub fn plan_change(ap: Option<&str>, station: Option<&str>, change: &NetworkChange) -> Result<(Option<String>, Option<String>), String> {
    if let Some(pw) = &change.access_point_password {
        scancraft_driver::check_wifi_password(pw.expose())?;
    }
    if let Some((ssid, pw)) = &change.station_network {
        scancraft_driver::check_ssid(ssid)?;
        scancraft_driver::check_wifi_password(pw.expose())?;
    }

    let mut new_ap = None;
    if change.access_point_enabled.is_some() || change.access_point_password.is_some() {
        let Some(text) = ap else {
            return Err("The scanner has no access point settings file yet; restart it once and try again".into());
        };
        let mut t = text.to_string();
        if let Some(on) = change.access_point_enabled {
            t = set_on_off(&t, on);
        }
        if let Some(pw) = &change.access_point_password {
            t = set_access_point_password(&t, pw.expose());
        }
        new_ap = Some(t);
    }

    let mut new_station = None;
    let station_on = change.station_enabled.unwrap_or_else(|| parse_station(station).enabled);
    if let Some((ssid, pw)) = &change.station_network {
        new_station = Some(station_config(station_on, ssid, pw.expose()));
    } else if let Some(on) = change.station_enabled {
        let current = station.unwrap_or("");
        if on && parse_station(station).ssid.is_none() {
            return Err("Choose the network to join first".into());
        }
        new_station = Some(set_on_off(current, on));
    }

    let ap_on = new_ap.as_deref().map(|t| parse_access_point(Some(t)).enabled).unwrap_or_else(|| parse_access_point(ap).enabled);
    let sta_on = new_station.as_deref().map(|t| parse_station(Some(t)).enabled).unwrap_or_else(|| parse_station(station).enabled);
    if !ap_on && !sta_on {
        return Err("Keep at least one Wi-Fi mode on: with both off the scanner can only be reached over USB".into());
    }
    Ok((new_ap, new_station))
}

/// `printf` commands that write `bytes` as numbered pieces `<prefix>.000`, `<prefix>.001`, ...,
/// each query at most [`MAX_QUERY`] characters. Letters, digits and a few safe symbols go as they
/// are; everything else (`=`, quotes, `#`, `&`, `|`, `%`, `\`, newlines, non-ASCII) as a `\ooo` octal
/// escape, which the CGI passes through (`\` as `%5C`) and BusyBox `printf` turns back into the
/// byte. Each piece is its own file because the scanner runs commands asynchronously: appends to
/// one file arrived out of order (live, 2026-12-06). A raw `=` makes the CGI drop the whole
/// command (it splits the query at `=`), so it is escaped too.
pub fn piece_commands(bytes: &[u8], prefix: &str) -> Vec<String> {
    let head = "printf '";
    let tail = |n: usize| format!("' > {prefix}.{n:03}");
    let overhead = RevopointCgiEndpoints::system_cmd_query(&format!("{head}{}", tail(0))).len();
    let mut out = Vec::new();
    let mut body = String::new();
    let mut body_len = 0; // encoded length
    for &b in bytes {
        let (piece, len) = if b.is_ascii_alphanumeric() || b".,:/+-_@".contains(&b) {
            ((b as char).to_string(), 1)
        } else if b == b' ' {
            (" ".to_string(), 3)
        } else {
            (format!("\\{b:03o}"), 6)
        };
        if overhead + body_len + len > MAX_QUERY && !body.is_empty() {
            out.push(format!("{head}{body}{}", tail(out.len())));
            body.clear();
            body_len = 0;
        }
        body.push_str(&piece);
        body_len += len;
    }
    if !body.is_empty() {
        out.push(format!("{head}{body}{}", tail(out.len())));
    }
    out
}

/// Reads a scanner file; `None` when it is missing or cannot be read.
async fn read(ctl: &Control, path: &str) -> Option<String> {
    ctl.download(path).await.ok().map(|b| String::from_utf8_lossy(&b).into_owned())
}

async fn shell(ctl: &Control, cmd: &str) -> Result<(), DriverError> {
    ctl.cgi(&RevopointCgiEndpoints::system_cmd_query(cmd)).await.map(|_| ())
}

/// A name for this write's temporary files, different on every call.
fn unique_tag() -> String {
    use std::sync::atomic::{AtomicU32, Ordering};
    static COUNT: AtomicU32 = AtomicU32::new(0);
    let nanos = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.subsec_nanos()).unwrap_or(0);
    let mixed = nanos ^ std::process::id().rotate_left(16) ^ COUNT.fetch_add(1, Ordering::Relaxed).wrapping_mul(0x9e37_79b9);
    format!("{:06x}", mixed & 0xff_ffff)
}

/// Puts `text` into `staged` on the scanner: written as pieces, joined with `cat`, read back until
/// it matches (the commands run asynchronously, so a `cat` can come before the last piece).
async fn stage(ctl: &Control, staged: &str, text: &str) -> Result<(), DriverError> {
    for cmd in piece_commands(text.as_bytes(), staged) {
        shell(ctl, &cmd).await?;
    }
    let join = format!("cat {staged}.* > {staged}");
    for attempt in 0..12u64 {
        shell(ctl, &join).await?;
        tokio::time::sleep(std::time::Duration::from_millis(150 + 100 * attempt.min(5))).await;
        if read(ctl, staged).await.as_deref() == Some(text) {
            return Ok(());
        }
    }
    Err(DriverError::Protocol(format!("{staged}: the scanner's copy differs")))
}

/// Writes `text` to `path` on the scanner. The text is staged next to it and checked; then one
/// staged script keeps the old file as `<path>.scancraft-bak`, moves the new one into place,
/// syncs and removes the temporary files (one script, because separate commands may run out of
/// order). Finally the file is read back. Nothing is replaced unless the staged copy matched.
pub async fn write_file(ctl: &Control, path: &str, text: &str) -> Result<(), DriverError> {
    let (dir, name) = path.rsplit_once('/').filter(|(d, n)| !d.is_empty() && !n.is_empty()).ok_or_else(|| DriverError::InvalidParameter(format!("{path}: not an absolute file path")))?;
    let tag = format!(".scw-{}", unique_tag());
    let staged = format!("{dir}/{tag}");
    let cleanup = format!("rm -f {dir}/{tag}*");
    let script = format!("cd {dir}\ncp {name} {name}.scancraft-bak 2>/dev/null\nmv {tag} {name}\nsync\nrm -f {tag}*\n");
    let staged_ok = async {
        stage(ctl, &staged, text).await?;
        stage(ctl, &format!("{staged}-run"), &script).await
    }
    .await;
    if let Err(e) = staged_ok {
        let _ = shell(ctl, &cleanup).await;
        return Err(DriverError::Protocol(format!("writing {path}: {e}; nothing changed")));
    }
    shell(ctl, &format!("sh {staged}-run")).await?;
    for _ in 0..20 {
        tokio::time::sleep(std::time::Duration::from_millis(300)).await;
        if read(ctl, path).await.as_deref() == Some(text) {
            return Ok(());
        }
    }
    Err(DriverError::Protocol(format!("{path} reads back different after the write")))
}

/// Reads both files and reports the settings.
pub async fn read_settings(ctl: &Control) -> NetworkSettings {
    let ap = read(ctl, AP_FILE).await;
    let station = read(ctl, STATION_FILE).await;
    settings_from(ap.as_deref(), station.as_deref())
}

fn settings_from(ap: Option<&str>, station: Option<&str>) -> NetworkSettings {
    NetworkSettings {
        access_point: parse_access_point(ap),
        station: parse_station(station),
        needs_restart: true,
        wifi_off_on_usb: true,
    }
}

/// Applies `change` (see [`plan_change`]) and returns the settings read back afterwards.
pub async fn apply(ctl: &Control, change: &NetworkChange) -> Result<NetworkSettings, DriverError> {
    let ap = read(ctl, AP_FILE).await;
    let station = read(ctl, STATION_FILE).await;
    let (new_ap, new_station) = plan_change(ap.as_deref(), station.as_deref(), change).map_err(DriverError::InvalidParameter)?;
    // Turning a mode on is written before turning the other off, so a write failing half-way
    // never leaves both off.
    let ap_first = new_ap.as_deref().is_some_and(|t| parse_access_point(Some(t)).enabled);
    let writes = [(AP_FILE, new_ap), (STATION_FILE, new_station)];
    let order: Vec<_> = if ap_first { writes.into_iter().collect() } else { writes.into_iter().rev().collect() };
    for (path, text) in order {
        if let Some(text) = text {
            write_file(ctl, path, &text).await?;
        }
    }
    Ok(read_settings(ctl).await)
}

#[cfg(test)]
mod tests {
    use super::*;
    use scancraft_driver::Secret;

    const AP: &str = "#pop2_init=done\n#OnOff=disable\ninterface=wlan1\ndriver=nl80211\nssid=POP4-REVO-D0000000\n#36,44,52\nchannel=0\nhw_mode=a\nauth_algs=1\nwpa=0\nwpa_passphrase=12345678\nwpa_key_mgmt=WPA-PSK\nwpa_pairwise=CCMP\nignore_broadcast_ssid=0\n";
    const STA: &str = "#OnOff=enable\nctrl_interface=/var/run/wpa_supplicant\nap_scan=1\nupdate_config=1\n\nnetwork={\nssid=\"Home\"\npsk=\"secret-pass\"\nkey_mgmt=WPA-PSK WPA-PSK-SHA256 SAE\n ieee80211w=1\n}\n";

    #[test]
    fn reads_both_files() {
        let s = settings_from(Some(AP), Some(STA));
        assert!(!s.access_point.enabled);
        assert_eq!(s.access_point.ssid, "POP4-REVO-D0000000");
        assert!(!s.access_point.has_password, "wpa=0 is open even with a passphrase line");
        assert!(s.station.enabled);
        assert_eq!(s.station.ssid.as_deref(), Some("Home"));
        assert!(s.station.has_password);
    }

    #[test]
    fn missing_files_follow_the_boot_script() {
        let s = settings_from(None, None);
        assert!(s.access_point.enabled, "no hostapd.conf: the factory access point comes back");
        assert!(!s.station.enabled);
        let no_flag = settings_from(Some("ssid=x\nwpa=0\n"), Some("network={\nssid=\"a\"\n}\n"));
        assert!(no_flag.access_point.enabled && !no_flag.station.enabled);
    }

    #[test]
    fn flag_lines_in_any_spelling() {
        assert_eq!(on_off("# onoff = Enable\n"), Some(true));
        assert_eq!(on_off("OnOff=disable\n"), Some(false));
        assert_eq!(on_off("ssid=x\n"), None);
        let t = set_on_off("  #ONOFF=enable\nssid=x\n", false);
        assert_eq!(t, "#OnOff=disable\nssid=x\n");
        assert_eq!(set_on_off("ssid=x\n", true), "#OnOff=enable\nssid=x\n");
    }

    #[test]
    fn access_point_password_keeps_the_rest() {
        let t = set_access_point_password(AP, "new pass #1");
        assert!(t.contains("\nwpa=2\n") && t.contains("\nwpa_passphrase=new pass #1\n"));
        assert!(t.contains("ssid=POP4-REVO-D0000000\n") && t.contains("#pop2_init=done\n") && t.contains("channel=0\n"));
        assert!(parse_access_point(Some(&t)).has_password);
        let open = set_access_point_password(&t, "");
        assert!(open.contains("\nwpa=0\n") && !open.contains("wpa_passphrase"));
        assert!(!parse_access_point(Some(&open)).has_password);
        // A file without any WPA lines gets all of them.
        let bare = set_access_point_password("interface=wlan1\nssid=x\n", "abcdefgh");
        assert!(bare.contains("wpa=2\nwpa_passphrase=abcdefgh\n") && bare.contains("wpa_key_mgmt=WPA-PSK\n") && bare.contains("wpa_pairwise=CCMP\n"));
    }

    #[test]
    fn station_config_round_trips() {
        let t = station_config(true, "Café \"5G\"", "pa\"ss word");
        let s = parse_station(Some(&t));
        assert!(s.enabled && s.has_password);
        assert_eq!(s.ssid.as_deref(), Some("Café \"5G\""), "non-ASCII names go as hex");
        let quoted = station_config(false, "Lab \"2\"", "");
        assert!(quoted.contains("ssid=\"Lab \"2\"\"\n") && quoted.contains("key_mgmt=NONE"));
        let s = parse_station(Some(&quoted));
        assert!(!s.enabled && !s.has_password);
        assert_eq!(s.ssid.as_deref(), Some("Lab \"2\""));
    }

    #[test]
    fn never_both_off() {
        let off = NetworkChange { station_enabled: Some(false), ..Default::default() };
        assert!(plan_change(Some(AP), Some(STA), &off).is_err(), "AP is off, station would go off");
        let swap = NetworkChange { station_enabled: Some(false), access_point_enabled: Some(true), ..Default::default() };
        let (ap, sta) = plan_change(Some(AP), Some(STA), &swap).unwrap();
        assert!(parse_access_point(ap.as_deref()).enabled);
        assert!(!parse_station(sta.as_deref()).enabled);
        assert_eq!(sta.unwrap().replace("#OnOff=disable", "#OnOff=enable"), STA, "only the flag changed");
    }

    #[test]
    fn station_needs_a_network_and_valid_passwords() {
        let no_net = NetworkChange { station_enabled: Some(true), ..Default::default() };
        assert!(plan_change(Some(AP), None, &no_net).is_err());
        let short = NetworkChange { station_network: Some(("Home".into(), Secret::new("short"))), ..Default::default() };
        assert!(plan_change(Some(AP), Some(STA), &short).is_err());
        let join = NetworkChange {
            station_network: Some(("Office".into(), Secret::new("12345678"))),
            station_enabled: Some(true),
            ..Default::default()
        };
        let (ap, sta) = plan_change(Some(AP), None, &join).unwrap();
        assert!(ap.is_none());
        let s = parse_station(sta.as_deref());
        assert!(s.enabled && s.ssid.as_deref() == Some("Office"));
        let no_ap_file = NetworkChange { access_point_enabled: Some(true), ..Default::default() };
        assert!(plan_change(None, Some(STA), &no_ap_file).is_err());
    }

    #[test]
    fn piece_commands_are_short_numbered_and_escape_everything_risky() {
        let text = "#OnOff=enable\nwpa_passphrase=a&b|c%d'e\"f\\g h\u{e9}\n".repeat(4);
        let prefix = "/data/.scw-abcdef";
        let cmds = piece_commands(text.as_bytes(), prefix);
        assert!(cmds.len() > 1);
        let mut decoded = Vec::new();
        let mut decoded_pieces = 0;
        for c in &cmds {
            let q = RevopointCgiEndpoints::system_cmd_query(c);
            assert!(q.len() <= MAX_QUERY, "{} > {MAX_QUERY}: {q}", q.len());
            assert!(!q.replace("%20", "").replace("%3E", "").replace("%5C", "").contains('%'), "{q}");
            assert!(!q.contains(['&', '#', '|', '"', '?']), "{q}");
            assert_eq!(q.matches('=').count(), 1, "only system_cmd= itself: {q}");
            let n = decoded_pieces;
            decoded_pieces += 1;
            let body = c.strip_prefix("printf '").unwrap().strip_suffix(&format!("' > {prefix}.{n:03}")).unwrap();
            assert!(!body.contains('\''));
            // Undo the escapes as printf does.
            let b = body.as_bytes();
            let mut i = 0;
            while i < b.len() {
                if b[i] == b'\\' {
                    decoded.push(u8::from_str_radix(std::str::from_utf8(&b[i + 1..i + 4]).unwrap(), 8).unwrap());
                    i += 4;
                } else {
                    decoded.push(b[i]);
                    i += 1;
                }
            }
        }
        assert_eq!(decoded, text.as_bytes());
    }
}
