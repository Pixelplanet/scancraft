//! A scanner's own network settings: whether it opens its own Wi-Fi access point, whether it joins
//! an existing network, and the passwords for both. Optional for a driver
//! ([`crate::ScannerDevice::network_settings`]); the POP 4 reads them at boot, so a change takes
//! effect after [`crate::ScannerDevice::restart`].
//!
//! Network names and passwords are the user's private data: never log them, never put them into
//! a project, a capture record or a report. [`Secret`] hides its value from `Debug`.

/// A password typed by the user, kept out of `Debug` output (and so out of logs and panics).
#[derive(Clone, Default, PartialEq, Eq)]
pub struct Secret(String);

impl Secret {
    pub fn new(value: impl Into<String>) -> Self {
        Self(value.into())
    }

    /// The value, for writing it to the scanner only.
    pub fn expose(&self) -> &str {
        &self.0
    }

    pub fn is_empty(&self) -> bool {
        self.0.is_empty()
    }
}

impl std::fmt::Debug for Secret {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(if self.0.is_empty() { "Secret(empty)" } else { "Secret(<hidden>)" })
    }
}

/// The scanner's own access point (the PC joins the scanner's network).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AccessPointSettings {
    pub enabled: bool,
    /// Network name the scanner broadcasts.
    pub ssid: String,
    /// `false`: an open network anyone nearby can join.
    pub has_password: bool,
    /// The scanner's address on its own network (POP 4: 192.168.179.1).
    pub address: Option<String>,
}

/// Joining an existing network (station / client mode).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct StationSettings {
    pub enabled: bool,
    /// The network it joins; `None` when none is set up.
    pub ssid: Option<String>,
    pub has_password: bool,
}

/// What the scanner is set to now. Shown to the user; never logged.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct NetworkSettings {
    pub access_point: AccessPointSettings,
    pub station: StationSettings,
    /// The settings are read at start-up: a change needs a restart of the scanner.
    pub needs_restart: bool,
    /// The scanner turns its Wi-Fi off while it is connected over USB (POP 4), so a Wi-Fi mode can
    /// only be used with the USB data cable unplugged.
    pub wifi_off_on_usb: bool,
}

/// A change to [`NetworkSettings`]; `None` fields stay as they are.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct NetworkChange {
    pub access_point_enabled: Option<bool>,
    /// `Some(empty)` makes the access point an open network.
    pub access_point_password: Option<Secret>,
    pub station_enabled: Option<bool>,
    /// The network to join: its name and password (empty = an open network).
    pub station_network: Option<(String, Secret)>,
}

impl NetworkChange {
    pub fn is_empty(&self) -> bool {
        *self == Self::default()
    }
}

/// Checks a Wi-Fi (WPA2 / WPA3 personal) password as the scanner's `hostapd` and
/// `wpa_supplicant` accept it: empty (open network) or 8 to 63 printable ASCII characters.
/// The error is a sentence for the user.
pub fn check_wifi_password(password: &str) -> Result<(), String> {
    if password.is_empty() {
        return Ok(());
    }
    if !password.chars().all(|c| c.is_ascii() && !c.is_ascii_control()) {
        return Err("Use only letters, digits, spaces and the symbols of an English keyboard".into());
    }
    if password.starts_with(' ') || password.ends_with(' ') {
        return Err("A Wi-Fi password cannot start or end with a space here".into());
    }
    let n = password.chars().count();
    if !(8..=63).contains(&n) {
        return Err(format!("A Wi-Fi password has 8 to 63 characters (this one has {n})"));
    }
    Ok(())
}

/// Checks a network name: 1 to 32 bytes of UTF-8 without control characters.
pub fn check_ssid(ssid: &str) -> Result<(), String> {
    if ssid.is_empty() {
        return Err("Enter the network name".into());
    }
    if ssid.len() > 32 {
        return Err("A network name has at most 32 bytes".into());
    }
    if ssid.chars().any(|c| c.is_control()) {
        return Err("The network name contains a control character".into());
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_secret_never_shows_in_debug() {
        let change = NetworkChange { access_point_password: Some(Secret::new("hunter2hunter2")), ..Default::default() };
        let text = format!("{change:?}");
        assert!(!text.contains("hunter2"), "{text}");
        assert!(text.contains("<hidden>"));
    }

    #[test]
    fn wifi_passwords_follow_wpa_rules() {
        assert!(check_wifi_password("").is_ok());
        assert!(check_wifi_password("12345678").is_ok());
        assert!(check_wifi_password("with spaces and \"quotes\" #1").is_ok());
        assert!(check_wifi_password("1234567").is_err());
        assert!(check_wifi_password(&"x".repeat(64)).is_err());
        assert!(check_wifi_password("passwörter").is_err());
        assert!(check_wifi_password("tab\tinside").is_err());
        assert!(check_wifi_password(" leading space").is_err());
    }

    #[test]
    fn network_names_are_checked() {
        assert!(check_ssid("Home").is_ok());
        assert!(check_ssid("").is_err());
        assert!(check_ssid(&"a".repeat(33)).is_err());
        assert!(check_ssid("a\nb").is_err());
    }
}
