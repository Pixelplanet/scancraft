//! The POP 4's Wi-Fi settings (`docs/protocol/wifi-modes.md`): its own access point
//! (`/data/hostapd.conf`) and joining a network (`/data/wpa_supplicant.config`). Each file has an
//! `#OnOff=enable|disable` line that the boot script reads once, so a change takes effect after a
//! restart. Files are read with `download=` and written with short `printf` commands through
//! the control shell (escaped so that the same query works over USB and over Wi-Fi, see
//! [`piece_commands`]), checked by reading them back, and only then moved into place. Live tested
//! over USB only so far.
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

/// Bytes that go into a piece as they are: letters, digits and a few symbols that neither
/// reqwest / `url` percent-encode in an http query (its set adds space, `"`, `#`, `<`, `>`, `'`
/// and every non-ASCII byte), nor the CGI treats specially (`=`, `&`, `+`), nor the shell
/// (quotes, `\`, `$`, globs, `~`, `-` as an option). Everything else is escaped.
fn plain_byte(b: u8) -> bool {
    b.is_ascii_alphanumeric() || b"._,:@/".contains(&b)
}

/// `printf` commands that write `bytes` as numbered pieces `<prefix>.000`, `<prefix>.001`, ...,
/// each query at most [`MAX_QUERY`] characters. The format string is not quoted: a plain byte
/// ([`plain_byte`]) goes as it is, every other byte as `\\ooo` (two backslashes and three octal
/// digits). The shell turns the two backslashes into one and `printf` turns `\ooo` into the
/// byte, so `printf` reproduces the bytes exactly (Git Bash `sh`, `dash` and BusyBox 1.37 `sh`
/// checked, test `pieces_reproduce_every_byte_through_sh`).
///
/// Why this form: the query must hold only characters that reach the scanner's shell unchanged
/// over both links. Over Wi-Fi reqwest re-encodes `'` as `%27` and the firmware's CGI does not
/// decode it (the first form, `printf '...'`, worked over USB only); the CGI decodes `%20`,
/// `%3E` and `%5C`, so the query holds only plain bytes, `%5C` (from `\`), and `%20` / `%3E`
/// in the `> <file>` part. A raw `=` makes the CGI drop the whole command (it splits the query
/// at `=`). Each piece is its own file because the scanner runs commands asynchronously: appends
/// to one file arrived out of order (live, 2026-12-06).
pub fn piece_commands(bytes: &[u8], prefix: &str) -> Vec<String> {
    let head = "printf ";
    let tail = |n: usize| format!(" > {prefix}.{n:03}");
    let overhead = RevopointCgiEndpoints::system_cmd_query(&format!("{head}{}", tail(0))).len();
    let mut out = Vec::new();
    let mut body = String::new();
    let mut body_len = 0; // length in the query
    for &b in bytes {
        let (piece, len) = if plain_byte(b) { ((b as char).to_string(), 1) } else { (format!("\\\\{b:03o}"), 9) };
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

/// Reads a scanner file: `Ok(None)` when the scanner says it is not there, an error when it
/// could not be read (never taken for "missing": a missing file means factory settings).
async fn read(ctl: &Control, path: &str) -> Result<Option<String>, DriverError> {
    match ctl.download_if_present(path).await {
        Ok(bytes) => Ok(bytes.map(|b| String::from_utf8_lossy(&b).into_owned())),
        Err(e) => Err(DriverError::Protocol(format!("could not read {path} ({e})"))),
    }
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
/// The pieces go through the quiet query path: they hold the file's letters and digits, so no
/// log line or error may repeat them; errors say "printf piece N of M to <file>".
async fn stage(ctl: &Control, staged: &str, text: &str) -> Result<(), DriverError> {
    let pieces = piece_commands(text.as_bytes(), staged);
    let total = pieces.len();
    for (i, cmd) in pieces.iter().enumerate() {
        ctl.cgi_quiet(&RevopointCgiEndpoints::system_cmd_query(cmd), &format!("printf piece {} of {total} to {staged}", i + 1)).await?;
    }
    let join = format!("cat {staged}.* > {staged}");
    for attempt in 0..12u64 {
        shell(ctl, &join).await?;
        tokio::time::sleep(std::time::Duration::from_millis(150 + 100 * attempt.min(5))).await;
        if read(ctl, staged).await.ok().flatten().as_deref() == Some(text) {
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
        if read(ctl, path).await.ok().flatten().as_deref() == Some(text) {
            return Ok(());
        }
    }
    Err(DriverError::Protocol(format!("{path} reads back different after the write")))
}

/// Reads both files and reports the settings. A file that could not be read is an error, not
/// "missing" (missing means factory settings, which would be a wrong picture to act on).
pub async fn read_settings(ctl: &Control) -> Result<NetworkSettings, DriverError> {
    let ap = read(ctl, AP_FILE).await?;
    let station = read(ctl, STATION_FILE).await?;
    Ok(settings_from(ap.as_deref(), station.as_deref()))
}

fn settings_from(ap: Option<&str>, station: Option<&str>) -> NetworkSettings {
    NetworkSettings {
        access_point: parse_access_point(ap),
        station: parse_station(station),
        needs_restart: true,
        wifi_off_on_usb: true,
    }
}

/// Applies `change` (see [`plan_change`]) and returns the settings read back afterwards. Refused
/// when either file cannot be read: the "never both off" check and the rewrite of the station
/// file need what is there now.
pub async fn apply(ctl: &Control, change: &NetworkChange) -> Result<NetworkSettings, DriverError> {
    let current = async { Ok::<_, DriverError>((read(ctl, AP_FILE).await?, read(ctl, STATION_FILE).await?)) }.await;
    let (ap, station) = current.map_err(|e| DriverError::Protocol(format!("{e}; nothing changed")))?;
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
    read_settings(ctl).await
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

    /// Every byte value but NUL and CR, plus the usual suspects in a row.
    fn nasty_text() -> String {
        let mut text = String::from("#OnOff=enable\nwpa_passphrase=a&b|c%d'e\"f\\g h #x =%27 $HOME $(echo no) `id` ;*?[]{}~!-n\n\u{e9}\u{4e2d}\t\n");
        for b in 1u8..=127 {
            if b != b'\r' {
                text.push(b as char);
            }
        }
        text.push('\n');
        text
    }

    /// What the firmware's CGI does with a `system_cmd=` query: it decodes only `%20`, `%3E` and
    /// `%5C` (`device-internals.md` §1) and passes every other `%xx` on literally.
    fn cgi_decode(query: &str) -> String {
        query.replace("%20", " ").replace("%3E", ">").replace("%5C", "\\")
    }

    #[test]
    fn piece_commands_hold_only_characters_that_pass_both_links() {
        let text = nasty_text();
        let prefix = "/data/.scw-abcdef";
        let cmds = piece_commands(text.as_bytes(), prefix);
        assert!(cmds.len() > 1);
        let http = crate::control::HttpControl::new("192.0.2.1").unwrap();
        for (n, c) in cmds.iter().enumerate() {
            let q = RevopointCgiEndpoints::system_cmd_query(c);
            assert!(q.len() <= MAX_QUERY, "{} > {MAX_QUERY}: {q}", q.len());
            let rest = q.replace("%20", "").replace("%3E", "").replace("%5C", "");
            assert!(rest.bytes().all(|b| plain_byte(b) || b == b'=' || b == b'-'), "{q}");
            assert_eq!(q.matches('=').count(), 1, "only system_cmd= itself: {q}");
            assert_eq!(cgi_decode(&q[q.find('=').unwrap() + 1..]), *c, "the CGI gets the command back");
            assert!(c.ends_with(&format!(" > {prefix}.{n:03}")), "{c}");
            // The URL reqwest actually sends: nothing re-encoded, so no `%27` (review #1).
            let req = http.request(&q).unwrap();
            let sent = req.url().as_str();
            assert!(!sent.contains("%27"), "{sent}");
            assert_eq!(sent, format!("http://192.0.2.1/cgi-bin/zx_cmd.cgi?{q}"), "reqwest changed the query");
        }
    }

    /// The old form `printf '<body>'` breaks over Wi-Fi: reqwest turns `'` into `%27`.
    #[test]
    fn a_quote_in_a_query_would_reach_the_scanner_as_percent_27() {
        let http = crate::control::HttpControl::new("192.0.2.1").unwrap();
        let q = RevopointCgiEndpoints::system_cmd_query("printf 'x' > /tmp/y");
        assert!(http.request(&q).unwrap().url().as_str().contains("%27"));
    }

    /// The shells to try: `sh` (on Windows also Git's own), `dash` when installed, and any in
    /// `SCANCRAFT_TEST_SH` (`;`-separated command lines, e.g.
    /// `wsl.exe -d docker-desktop -e sh` for BusyBox).
    /// Runs `script` in the shell `sh`, fed on stdin: on Windows a `-c` argument goes through the
    /// command line, whose quoting rules (MSYS) eat backslashes before the shell sees them.
    fn run_sh(sh: &[String], script: &str) -> std::io::Result<std::process::Output> {
        use std::io::Write;
        let mut child = std::process::Command::new(&sh[0])
            .args(&sh[1..])
            .stdin(std::process::Stdio::piped())
            .stdout(std::process::Stdio::piped())
            .stderr(std::process::Stdio::piped())
            .spawn()?;
        child.stdin.take().unwrap().write_all(format!("{script}
").as_bytes())?;
        child.wait_with_output()
    }

    fn shells() -> Vec<Vec<String>> {
        let works = |c: &[String]| run_sh(c, "printf ok").is_ok_and(|o| o.stdout == b"ok");
        let mut out: Vec<Vec<String>> = Vec::new();
        let sh = vec!["sh".to_string()];
        let git_sh = vec!["C:/Program Files/Git/usr/bin/sh.exe".to_string()];
        if works(&sh) {
            out.push(sh);
        } else if cfg!(windows) && works(&git_sh) {
            out.push(git_sh);
        }
        let mut extra: Vec<Vec<String>> = vec![vec!["dash".into()]];
        if let Ok(list) = std::env::var("SCANCRAFT_TEST_SH") {
            extra.extend(list.split(';').filter(|s| !s.trim().is_empty()).map(|s| s.split_whitespace().map(String::from).collect()));
        }
        out.extend(extra.into_iter().filter(|c| works(c)));
        out
    }

    /// The commands, decoded as the CGI does, run through real shells: `printf` must give back
    /// every byte. (Without the redirect: the output is compared on stdout.)
    #[test]
    fn pieces_reproduce_every_byte_through_sh() {
        let shells = shells();
        if shells.is_empty() {
            eprintln!("no sh found: shell check skipped");
            return;
        }
        let mut text = nasty_text().into_bytes();
        text.extend((128u8..=255).collect::<Vec<_>>());
        let prefix = "/data/.scw-abcdef";
        for sh in &shells {
            let mut got = Vec::new();
            for (n, c) in piece_commands(&text, prefix).iter().enumerate() {
                let q = RevopointCgiEndpoints::system_cmd_query(c);
                let cmd = cgi_decode(&q["system_cmd=".len()..]);
                let printf = cmd.strip_suffix(&format!(" > {prefix}.{n:03}")).unwrap();
                let out = run_sh(sh, printf).unwrap();
                assert!(out.status.success(), "{sh:?}: {printf}: {}", String::from_utf8_lossy(&out.stderr));
                got.extend(out.stdout);
            }
            assert_eq!(got, text, "{sh:?} gave other bytes");
            eprintln!("{sh:?}: {} bytes reproduced", text.len());
        }
    }

    /// A stand-in for the scanner's HTTP control interface: `system_cmd=` runs through a real
    /// `sh` after decoding only what the firmware's CGI decodes (and drops a query with a second
    /// `=` or an `&`, as the CGI does); `download=` serves files, `{download:-3}` when missing.
    /// Paths are local ones. Returns the port and every request target received.
    fn fake_scanner(sh: Vec<String>) -> (u16, std::sync::Arc<std::sync::Mutex<Vec<String>>>) {
        use std::io::{Read, Write};
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let port = listener.local_addr().unwrap().port();
        let seen = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
        let log = seen.clone();
        std::thread::spawn(move || {
            for stream in listener.incoming() {
                let Ok(mut stream) = stream else { continue };
                let mut req = Vec::new();
                let mut buf = [0u8; 4096];
                while !req.windows(4).any(|w| w == b"\r\n\r\n") {
                    match stream.read(&mut buf) {
                        Ok(0) | Err(_) => break,
                        Ok(n) => req.extend_from_slice(&buf[..n]),
                    }
                }
                let line = String::from_utf8_lossy(&req).lines().next().unwrap_or("").to_string();
                let target = line.split(' ').nth(1).unwrap_or("").to_string();
                log.lock().unwrap().push(target.clone());
                let query = target.split_once('?').map(|(_, q)| q).unwrap_or("");
                let body: Vec<u8> = if let Some(cmd) = query.strip_prefix("system_cmd=") {
                    if !cmd.contains('=') && !cmd.contains('&') {
                        let cmd = cgi_decode(cmd);
                        let _ = run_sh(&sh, &cmd);
                    }
                    b"{\"return\":0}".to_vec()
                } else if let Some(path) = query.strip_prefix("download=") {
                    std::fs::read(path).unwrap_or_else(|_| b"{download:-3}".to_vec())
                } else {
                    b"{\"result\":0}".to_vec()
                };
                let head = format!("HTTP/1.1 200 OK\r\nContent-Length: {}\r\nConnection: close\r\n\r\n", body.len());
                let _ = stream.write_all(head.as_bytes());
                let _ = stream.write_all(&body);
            }
        });
        (port, seen)
    }

    /// The HTTP control for [`fake_scanner`]: the real [`crate::control::HttpControl`] with a
    /// 60 s request limit. The fake runs a real `sh` per query before it answers; on a loaded test
    /// machine that can outlast the normal 3 s limit, and the retry would then run a command twice
    /// (the staged run is not idempotent: the backup would get the new text).
    fn patient_control(port: u16) -> Control {
        let ip = format!("127.0.0.1:{port}");
        let http = crate::control::HttpControl::with_timeout(&ip, std::time::Duration::from_secs(60)).unwrap();
        Control::with_transport(http, &ip)
    }

    /// Review #1: a whole write over the HTTP (Wi-Fi) path, through reqwest, into a CGI that
    /// decodes only `%20`, `%3E` and `%5C`. Failed with the quoted `printf '...'` pieces.
    #[tokio::test]
    async fn write_file_works_over_http() {
        let Some(sh) = shells().into_iter().next() else {
            eprintln!("no sh found: skipped");
            return;
        };
        // A short local folder with a path the pieces can name as it is (no spaces).
        let dir = std::env::temp_dir().join(format!("scw{}", unique_tag()));
        std::fs::create_dir_all(&dir).unwrap();
        let dir_s = dir.to_string_lossy().replace('\\', "/");
        assert!(!dir_s.contains(' '), "temporary folder with a space: {dir_s}");
        let path = format!("{dir_s}/hostapd.conf");
        std::fs::write(&path, AP).unwrap();
        let (port, seen) = fake_scanner(sh);
        let ctl = patient_control(port);
        let text = set_access_point_password(AP, "a'b\"c d=e%27f\\g$h#i");
        write_file(&ctl, &path, &text).await.unwrap();
        assert_eq!(std::fs::read_to_string(&path).unwrap(), text);
        assert_eq!(std::fs::read_to_string(format!("{path}.scancraft-bak")).unwrap(), AP);
        let left: Vec<_> = std::fs::read_dir(&dir).unwrap().filter_map(|e| e.ok()).map(|e| e.file_name()).collect();
        assert_eq!(left.len(), 2, "temporary files removed: {left:?}");
        assert!(seen.lock().unwrap().iter().all(|t| !t.contains("%27")), "a request held %27");
        let _ = std::fs::remove_dir_all(&dir);
    }

    // ---- Review #2: no private data in logs or errors ----

    struct Capture;
    static LINES: std::sync::Mutex<Vec<String>> = std::sync::Mutex::new(Vec::new());
    impl log::Log for Capture {
        fn enabled(&self, _: &log::Metadata) -> bool {
            true
        }
        fn log(&self, r: &log::Record) {
            LINES.lock().unwrap().push(format!("{} {}", r.target(), r.args()));
        }
        fn flush(&self) {}
    }
    fn capture_logs() {
        static ONCE: std::sync::Once = std::sync::Once::new();
        ONCE.call_once(|| {
            let _ = log::set_logger(&Capture);
            log::set_max_level(log::LevelFilter::Trace);
        });
    }

    /// No 4-character run of `secret` in `text`.
    fn holds_part_of(text: &str, secret: &str) -> bool {
        let s: Vec<char> = secret.chars().collect();
        s.windows(4).any(|w| text.contains(&w.iter().collect::<String>()))
    }

    /// (No word in it: a log line of a test running next to these must not hold a part by chance.)
    const SECRET_SSID: &str = "Qx7Nq5vTw4Kz9";
    const SECRET_PW: &str = "Zq9Xw7VrPassWd42";

    /// A scanner that answers every query with success, except one that holds part of `secret`:
    /// that connection is dropped unanswered, so the piece with the private data is the one that
    /// fails (the earlier pieces must go through first). Returns the port and every request target.
    fn scanner_dropping_on(secret: &'static str) -> (u16, std::sync::Arc<std::sync::Mutex<Vec<String>>>) {
        use std::io::{Read, Write};
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let port = listener.local_addr().unwrap().port();
        let seen = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
        let log = seen.clone();
        std::thread::spawn(move || {
            for stream in listener.incoming() {
                let Ok(mut stream) = stream else { continue };
                let mut req = Vec::new();
                let mut buf = [0u8; 4096];
                while !req.windows(4).any(|w| w == b"\r\n\r\n") {
                    match stream.read(&mut buf) {
                        Ok(0) | Err(_) => break,
                        Ok(n) => req.extend_from_slice(&buf[..n]),
                    }
                }
                let line = String::from_utf8_lossy(&req).lines().next().unwrap_or("").to_string();
                let target = line.split(' ').nth(1).unwrap_or("").to_string();
                log.lock().unwrap().push(target.clone());
                if holds_part_of(&target, secret) {
                    drop(stream);
                    continue;
                }
                let body = b"{\"return\":0}";
                let head = format!("HTTP/1.1 200 OK\r\nContent-Length: {}\r\nConnection: close\r\n\r\n", body.len());
                let _ = stream.write_all(head.as_bytes());
                let _ = stream.write_all(body);
            }
        });
        (port, seen)
    }

    /// The number N of the first "printf piece N of" in `text`.
    fn failed_piece(text: &str) -> usize {
        let rest = &text[text.find("printf piece ").unwrap_or_else(|| panic!("no piece label: {text}")) + "printf piece ".len()..];
        rest.split(' ').next().unwrap().parse().unwrap()
    }

    /// Review #2 over Wi-Fi (reqwest): the piece that holds the password fails after the earlier
    /// pieces went through; its error, every log line and the transcript hold none of it.
    #[tokio::test]
    async fn a_failed_piece_logs_and_reports_no_password_or_network_name() {
        capture_logs();
        let (port, seen) = scanner_dropping_on(SECRET_PW);
        let ctl = Control::new(&format!("127.0.0.1:{port}")).unwrap();
        ctl.start_transcript();
        let text = station_config(true, SECRET_SSID, SECRET_PW);
        let err = write_file(&ctl, STATION_FILE, &text).await.unwrap_err().to_string();
        // The failure came on a later piece, and that piece did carry the private data.
        let n = failed_piece(&err);
        assert!(n > 1, "the first piece holds no secret, so the test needs a later one to fail: {err}");
        let seen = seen.lock().unwrap().clone();
        assert!(seen.iter().any(|t| holds_part_of(t, SECRET_PW)), "the password was never sent");
        assert!(seen.iter().any(|t| holds_part_of(t, SECRET_SSID)), "the network name was never sent");
        assert!(!holds_part_of(&err, SECRET_PW) && !holds_part_of(&err, SECRET_SSID), "{err}");
        let lines = LINES.lock().unwrap().clone();
        assert!(lines.iter().any(|l| l.contains(&format!("printf piece {n} of "))), "the retries are logged with the label");
        for l in &lines {
            assert!(!holds_part_of(l, SECRET_PW) && !holds_part_of(l, SECRET_SSID), "log line: {l}");
        }
        let transcript = ctl.take_transcript().join("\n");
        assert!(!holds_part_of(&transcript, SECRET_PW) && !holds_part_of(&transcript, SECRET_SSID), "pieces are not kept in the capture transcript: {transcript}");
    }

    /// Review #2 on the success path: a whole write of the station file over HTTP through a
    /// scanner stand-in that runs the pieces. Every piece went out (the secret reached the
    /// scanner), yet no log line (trace included) and no transcript entry holds any of it.
    #[tokio::test]
    async fn a_successful_write_logs_and_records_no_password_or_network_name() {
        let Some(sh) = shells().into_iter().next() else {
            eprintln!("no sh found: skipped");
            return;
        };
        capture_logs();
        let dir = std::env::temp_dir().join(format!("scw{}", unique_tag()));
        std::fs::create_dir_all(&dir).unwrap();
        let dir_s = dir.to_string_lossy().replace('\\', "/");
        assert!(!dir_s.contains(' '), "temporary folder with a space: {dir_s}");
        let path = format!("{dir_s}/wpa_supplicant.conf");
        std::fs::write(&path, STA).unwrap();
        let (port, seen) = fake_scanner(sh);
        let ctl = patient_control(port);
        ctl.start_transcript();
        let text = station_config(true, SECRET_SSID, SECRET_PW);
        write_file(&ctl, &path, &text).await.unwrap();
        assert_eq!(std::fs::read_to_string(&path).unwrap(), text);
        let seen = seen.lock().unwrap().clone();
        assert!(seen.iter().any(|t| holds_part_of(t, SECRET_PW)), "the password was never sent");
        assert!(seen.iter().any(|t| holds_part_of(t, SECRET_SSID)), "the network name was never sent");
        let transcript = ctl.take_transcript();
        assert!(!transcript.is_empty(), "the transcript keeps the other queries");
        for q in &transcript {
            assert!(!holds_part_of(q, SECRET_PW) && !holds_part_of(q, SECRET_SSID), "transcript: {q}");
        }
        assert!(LINES.lock().unwrap().iter().any(|l| l.contains(&format!("system_cmd=cat%20{dir_s}/"))), "the other queries are traced");
        for l in LINES.lock().unwrap().iter() {
            assert!(!holds_part_of(l, SECRET_PW) && !holds_part_of(l, SECRET_SSID), "log line: {l}");
        }
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// A control transport in memory for the read and apply paths.
    #[derive(Default)]
    struct Fake {
        files: std::sync::Mutex<std::collections::HashMap<String, Vec<u8>>>,
        /// Downloads of these paths fail (no answer).
        unreadable: Vec<String>,
        /// Every query that holds part of this text fails with an error text that repeats the
        /// query; the others succeed.
        failing_on: Option<&'static str>,
        queries: std::sync::Mutex<Vec<String>>,
    }

    #[async_trait::async_trait]
    impl crate::control::ControlTransport for Fake {
        async fn cgi_once(&self, query: &str) -> Result<Option<String>, DriverError> {
            self.queries.lock().unwrap().push(query.to_string());
            if self.failing_on.is_some_and(|secret| holds_part_of(query, secret)) {
                return Err(DriverError::ConnectionFailed(format!("{query}: connection reset")));
            }
            Ok(Some("{\"return\":0}".into()))
        }
        async fn download(&self, path: &str) -> Result<Vec<u8>, DriverError> {
            self.download_if_present(path).await?.ok_or_else(|| DriverError::Protocol(format!("{path}: missing")))
        }
        async fn download_if_present(&self, path: &str) -> Result<Option<Vec<u8>>, DriverError> {
            if self.unreadable.iter().any(|p| p == path) {
                return Err(DriverError::Timeout);
            }
            Ok(self.files.lock().unwrap().get(path).cloned())
        }
    }

    /// Review #2 over a transport whose error repeats the query (as reqwest's does): the piece
    /// with the password fails after the earlier ones went through, and the error holds none of it.
    #[tokio::test]
    async fn the_default_quiet_path_drops_an_error_text_that_repeats_the_query() {
        let fake = std::sync::Arc::new(Fake { failing_on: Some(SECRET_PW), ..Default::default() });
        let ctl = Control::with_transport(SharedFake(fake.clone()), "usb");
        let text = station_config(true, SECRET_SSID, SECRET_PW);
        let err = write_file(&ctl, STATION_FILE, &text).await.unwrap_err().to_string();
        assert!(err.contains("nothing changed"), "{err}");
        assert!(failed_piece(&err) > 1, "a later piece must be the failing one: {err}");
        let queries = fake.queries.lock().unwrap().clone();
        assert!(queries.iter().any(|q| holds_part_of(q, SECRET_PW)), "the password was never sent");
        assert!(queries.iter().any(|q| holds_part_of(q, SECRET_SSID)), "the network name was never sent");
        assert!(!holds_part_of(&err, SECRET_PW) && !holds_part_of(&err, SECRET_SSID), "{err}");
    }

    /// A [`Fake`] the test keeps a handle on.
    struct SharedFake(std::sync::Arc<Fake>);
    #[async_trait::async_trait]
    impl crate::control::ControlTransport for SharedFake {
        async fn cgi_once(&self, q: &str) -> Result<Option<String>, DriverError> {
            self.0.cgi_once(q).await
        }
        async fn download(&self, p: &str) -> Result<Vec<u8>, DriverError> {
            self.0.download(p).await
        }
        async fn download_if_present(&self, p: &str) -> Result<Option<Vec<u8>>, DriverError> {
            self.0.download_if_present(p).await
        }
    }

    // ---- Review #4: unreadable is not missing ----

    #[tokio::test]
    async fn an_unreadable_file_is_an_error_not_factory_settings() {
        let files = std::collections::HashMap::from([(STATION_FILE.to_string(), STA.as_bytes().to_vec())]);
        let fake = Fake { files: files.into(), unreadable: vec![AP_FILE.into()], ..Default::default() };
        let ctl = Control::with_transport(fake, "usb");
        let err = read_settings(&ctl).await.unwrap_err().to_string();
        assert!(err.contains(AP_FILE), "{err}");
        // Apply refuses and sends no query at all (nothing written).
        let change = NetworkChange { station_enabled: Some(false), ..Default::default() };
        let err = apply(&ctl, &change).await.unwrap_err().to_string();
        assert!(err.contains("nothing changed") && err.contains(AP_FILE), "{err}");
    }

    #[tokio::test]
    async fn apply_after_an_unreadable_station_file_writes_nothing() {
        let files = std::collections::HashMap::from([(AP_FILE.to_string(), AP.as_bytes().to_vec())]);
        let fake = std::sync::Arc::new(Fake { files: files.into(), unreadable: vec![STATION_FILE.into()], ..Default::default() });
        struct Shared(std::sync::Arc<Fake>);
        #[async_trait::async_trait]
        impl crate::control::ControlTransport for Shared {
            async fn cgi_once(&self, q: &str) -> Result<Option<String>, DriverError> {
                self.0.cgi_once(q).await
            }
            async fn download(&self, p: &str) -> Result<Vec<u8>, DriverError> {
                self.0.download(p).await
            }
            async fn download_if_present(&self, p: &str) -> Result<Option<Vec<u8>>, DriverError> {
                self.0.download_if_present(p).await
            }
        }
        let ctl = Control::with_transport(Shared(fake.clone()), "usb");
        let change = NetworkChange { access_point_enabled: Some(true), ..Default::default() };
        assert!(apply(&ctl, &change).await.is_err());
        assert!(fake.queries.lock().unwrap().is_empty(), "no write after a failed read");
    }

    #[tokio::test]
    async fn missing_files_still_read_as_factory_settings() {
        let ctl = Control::with_transport(Fake::default(), "usb");
        let s = read_settings(&ctl).await.unwrap();
        assert!(s.access_point.enabled && !s.station.enabled);
    }
}
