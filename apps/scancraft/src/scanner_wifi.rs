//! Scanner Wi-Fi (Connect stage): whether the connected scanner opens its own network (access
//! point) or joins an existing one, and the passwords for both. The driver reads and writes the
//! settings ([`scancraft_driver::ScannerDevice::network_settings`]); the scanner uses them after a
//! restart.
//!
//! Network names and passwords are private: they are shown in the form only, never logged, never
//! in a capture event, a project or a status message. The password fields are cleared after Apply.

use crate::app::{ScanCraftApp, Tone};
use crate::model::DeviceEvent;
use eframe::egui;
use scancraft_driver::{NetworkChange, NetworkSettings, Secret};
use scancraft_ui::kit::{self, Button};
use scancraft_ui::Tokens;

/// What a Wi-Fi task reports back.
pub enum WifiEvent {
    Read(Result<Option<NetworkSettings>, String>),
    Applied(Result<NetworkSettings, String>),
    Restarted(Result<(), String>),
}

/// The form and what the scanner reported.
#[derive(Default)]
pub struct ScannerWifi {
    /// As read from the scanner (after the last read or Apply).
    pub current: Option<NetworkSettings>,
    /// The scanner cannot change its network settings from here.
    pub unsupported: bool,
    pub busy: bool,
    /// Read once per connection when the section is first shown.
    pub requested: bool,
    pub ap_on: bool,
    /// New access point password; empty keeps the current one unless `ap_open` is set.
    pub ap_password: String,
    pub ap_open: bool,
    pub station_on: bool,
    pub station_ssid: String,
    /// New password for the network to join; empty keeps the current one for the same network.
    pub station_password: String,
    pub station_open: bool,
    /// Saved on the scanner since the last restart: a restart makes it use them.
    pub saved: bool,
    /// Last problem, shown in the form.
    pub error: Option<String>,
    /// Open the section at the next frame (`--auto` step `wifi`).
    pub open_request: bool,
    /// The scanner is connected over the USB cable, which stays a way back whatever the Wi-Fi
    /// settings are. Set when the settings are read.
    pub over_usb: bool,
    /// Over Wi-Fi: the user confirmed that a wrong network name or password leaves only the USB
    /// cable as the way back ([`ScannerWifi::lockout_risk`]).
    pub lockout_confirmed: bool,
    /// Show the passwords typed into the form.
    pub show_passwords: bool,
}

impl ScannerWifi {
    fn load_form(&mut self, s: &NetworkSettings) {
        self.ap_on = s.access_point.enabled;
        self.ap_password.clear();
        self.ap_open = false;
        self.station_on = s.station.enabled;
        self.station_ssid = s.station.ssid.clone().unwrap_or_default();
        self.station_password.clear();
        self.station_open = false;
        self.lockout_confirmed = false;
    }

    /// The form would leave the joined network as the only way to reach the scanner over Wi-Fi
    /// (access point off, joining a network on) and changes something that decides whether it
    /// gets there: a typo in the network name or password, or a network that is out of reach,
    /// then leaves only the USB cable (the firmware does not fall back to its access point when
    /// joining fails, `docs/protocol/wifi-modes.md` §3).
    ///
    /// The other case: the scanner's own network is the only mode left on and the form gives it a
    /// new password. The host is joined with the old one, so a typo in the new one is the only way
    /// back in as well ([`ScannerWifi::lockout_kind`]).
    pub fn lockout_risk(&self) -> bool {
        self.lockout_kind().is_some()
    }

    /// Which of the two lock-out cases the form is in, if any.
    pub fn lockout_kind(&self) -> Option<Lockout> {
        let cur = self.current.as_ref()?;
        if self.ap_on && !self.station_on {
            return (!self.ap_open && !self.ap_password.is_empty()).then_some(Lockout::AccessPointPassword);
        }
        if self.ap_on || !self.station_on {
            return None;
        }
        let ssid_changed = cur.station.ssid.as_deref() != Some(self.station_ssid.trim());
        let new_password = self.station_open || !self.station_password.is_empty();
        (cur.access_point.enabled || !cur.station.enabled || ssid_changed || new_password).then_some(Lockout::Station)
    }

    /// Why Apply waits for the confirmation over Wi-Fi, for the lock-out case the form is in.
    fn lockout_reason(&self) -> &'static str {
        match self.lockout_kind() {
            Some(Lockout::AccessPointPassword) => LOCKOUT_AP_PASSWORD,
            _ => LOCKOUT_RISK,
        }
    }

    /// The change the form describes against what was read, or a sentence why it cannot be
    /// applied. `Ok(None)`: nothing to change.
    pub fn change(&self) -> Result<Option<NetworkChange>, String> {
        let Some(cur) = &self.current else { return Ok(None) };
        let mut change = NetworkChange::default();
        if self.ap_on != cur.access_point.enabled {
            change.access_point_enabled = Some(self.ap_on);
        }
        if self.ap_open {
            if cur.access_point.has_password {
                change.access_point_password = Some(Secret::default());
            }
        } else if !self.ap_password.is_empty() {
            scancraft_driver::check_wifi_password(&self.ap_password).map_err(|e| format!("Access point password: {e}"))?;
            change.access_point_password = Some(Secret::new(self.ap_password.clone()));
        }
        if self.station_on != cur.station.enabled {
            change.station_enabled = Some(self.station_on);
        }
        let ssid = self.station_ssid.trim();
        let same_network = cur.station.ssid.as_deref() == Some(ssid);
        let new_password = self.station_open || !self.station_password.is_empty();
        if !ssid.is_empty() && (!same_network || new_password) {
            scancraft_driver::check_ssid(ssid)?;
            let pw = if self.station_open { String::new() } else { self.station_password.clone() };
            if pw.is_empty() && !self.station_open {
                return Err("Enter the password of the network to join, or tick Open network".into());
            }
            scancraft_driver::check_wifi_password(&pw).map_err(|e| format!("Network password: {e}"))?;
            change.station_network = Some((ssid.to_string(), Secret::new(pw)));
        }
        if self.station_on && ssid.is_empty() {
            return Err("Enter the name of the network to join".into());
        }
        if !self.ap_on && !self.station_on {
            return Err("Keep at least one mode on, or the scanner can only be reached over USB".into());
        }
        if !change.is_empty() && self.lockout_risk() && !self.over_usb && !self.lockout_confirmed {
            return Err(self.lockout_reason().into());
        }
        Ok((!change.is_empty()).then_some(change))
    }
}

/// The two ways a Wi-Fi settings change can leave the USB cable as the only way back.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Lockout {
    /// Only a joined network is left (name or password may be wrong, or out of reach).
    Station,
    /// Only the scanner's own network is left, with a new password typed into the form.
    AccessPointPassword,
}

/// Why Apply waits for the confirmation over Wi-Fi when the access point's password changes.
const LOCKOUT_AP_PASSWORD: &str = "A typo in the new password of the scanner's own network leaves only the USB cable to reach the scanner: connect it over USB, re-check the password (Show passwords), or tick the box above";

/// Why Apply waits for the confirmation over Wi-Fi.
const LOCKOUT_RISK: &str = "With its own network off, a wrong network name or password leaves only the USB cable to reach the scanner: connect it over USB, keep its own network on, or tick the box above";

impl ScanCraftApp {
    /// Why the Wi-Fi settings cannot be read or changed right now.
    pub fn wifi_blocked(&self) -> Option<&'static str> {
        if self.connection.is_none() {
            Some("Connect a scanner first")
        } else if self.previewing || self.preview_starting || self.capture != crate::app::Capture::Idle {
            Some("Stop the preview or scan first")
        } else if self.scanner_wifi.busy {
            Some("Talking to the scanner…")
        } else {
            None
        }
    }

    pub fn read_scanner_wifi(&mut self) {
        if self.wifi_blocked().is_some() {
            return;
        }
        let Some(conn) = &self.connection else { return };
        let device = conn.device.clone();
        let tx = self.dev_tx.clone();
        self.scanner_wifi.over_usb = matches!(conn.info.active_transport, scancraft_driver::DeviceTransport::Usb { .. });
        self.scanner_wifi.busy = true;
        self.scanner_wifi.requested = true;
        self.scanner_wifi.error = None;
        self.rt.spawn(async move {
            let r = device.lock().await.network_settings().await.map_err(|e| e.to_string());
            let _ = tx.send(DeviceEvent::Wifi(WifiEvent::Read(r))).await;
        });
    }

    pub fn apply_scanner_wifi(&mut self) {
        if self.wifi_blocked().is_some() {
            return;
        }
        let change = match self.scanner_wifi.change() {
            Ok(Some(c)) => c,
            Ok(None) => return,
            Err(e) => {
                self.scanner_wifi.error = Some(e);
                return;
            }
        };
        let Some(conn) = &self.connection else { return };
        let device = conn.device.clone();
        let tx = self.dev_tx.clone();
        self.scanner_wifi.busy = true;
        self.scanner_wifi.error = None;
        // Only which parts change, never names or passwords.
        log::info!(
            "scanner Wi-Fi change: access point {}{}, joining a network {}{}",
            change.access_point_enabled.map_or("unchanged", |on| if on { "on" } else { "off" }),
            if change.access_point_password.is_some() { ", new password" } else { "" },
            change.station_enabled.map_or("unchanged", |on| if on { "on" } else { "off" }),
            if change.station_network.is_some() { ", new network" } else { "" },
        );
        self.rt.spawn(async move {
            let r = device.lock().await.change_network_settings(&change).await.map_err(|e| e.to_string());
            let _ = tx.send(DeviceEvent::Wifi(WifiEvent::Applied(r))).await;
        });
    }

    pub fn restart_scanner(&mut self) {
        if self.wifi_blocked().is_some() {
            return;
        }
        let Some(conn) = &self.connection else { return };
        let device = conn.device.clone();
        let tx = self.dev_tx.clone();
        self.scanner_wifi.busy = true;
        self.rt.spawn(async move {
            let r = device.lock().await.restart().await.map_err(|e| e.to_string());
            let _ = tx.send(DeviceEvent::Wifi(WifiEvent::Restarted(r))).await;
        });
    }

    pub fn on_wifi_event(&mut self, event: WifiEvent) {
        let w = &mut self.scanner_wifi;
        w.busy = false;
        match event {
            WifiEvent::Read(Ok(Some(s))) => {
                w.load_form(&s);
                w.current = Some(s);
            }
            WifiEvent::Read(Ok(None)) => w.unsupported = true,
            WifiEvent::Read(Err(e)) => {
                // What was read before may be out of date now: no Apply on it.
                w.current = None;
                w.error = Some(format!("Could not read the Wi-Fi settings: {e}"));
            }
            WifiEvent::Applied(Ok(s)) => {
                w.load_form(&s);
                w.current = Some(s);
                w.saved = true;
                self.say(Tone::Success, "Wi-Fi settings saved on the scanner. Restart the scanner to use them.");
            }
            WifiEvent::Applied(Err(e)) => w.error = Some(format!("Not saved: {e}")),
            WifiEvent::Restarted(r) => {
                let hint = after_restart_hint(w.current.as_ref());
                *w = ScannerWifi::default();
                match r {
                    Ok(()) => {
                        self.disconnect();
                        self.say(Tone::Normal, format!("The scanner is restarting (about 40 s). {hint}"));
                    }
                    Err(e) => self.say(Tone::Error, format!("Could not restart the scanner: {e}")),
                }
            }
        }
    }
}

/// Where to find the scanner after a restart.
fn after_restart_hint(s: Option<&NetworkSettings>) -> String {
    let Some(s) = s else { return "Then use Find Scanners; if it does not show up, connect the USB cable.".into() };
    let mut parts = Vec::new();
    // Always last below: the cable is the way back when the scanner does not show up on Wi-Fi.
    let usb_way_back = "If the scanner does not show up, connect the USB cable and change its Wi-Fi settings here.";
    if s.wifi_off_on_usb {
        parts.push("Over Wi-Fi only with the USB cable unplugged (power it from a charger).".to_string());
    }
    if s.station.enabled {
        parts.push("Then use Find Scanners once it has joined your network.".into());
    }
    if s.access_point.enabled {
        let at = s.access_point.address.as_deref().map(|a| format!(" (address {a})")).unwrap_or_default();
        parts.push(format!("To use its own network, join that Wi-Fi on this PC, then Find Scanners{at}."));
    }
    parts.push(usb_way_back.to_string());
    parts.join(" ")
}

/// The "Scanner Wi-Fi" section of the Connect stage.
pub fn wifi_section(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    if std::mem::take(&mut app.scanner_wifi.open_request) {
        // The same persistent id `kit::section` keeps its open state under.
        let id = ui.make_persistent_id("scanner_wifi");
        ui.ctx().data_mut(|d| d.insert_persisted(id, true));
    }
    kit::section(ui, "scanner_wifi", "Scanner Wi-Fi", false, |ui| wifi_form(app, ui));
}

fn wifi_form(app: &mut ScanCraftApp, ui: &mut egui::Ui) {
    let t = Tokens::get();
    let blocked = app.wifi_blocked();
    if !app.scanner_wifi.requested && blocked.is_none() {
        app.read_scanner_wifi();
    }
    if app.scanner_wifi.unsupported {
        kit::note(ui, "This scanner's network settings cannot be changed from ScanCraft.");
        return;
    }
    let Some(cur) = app.scanner_wifi.current.clone() else {
        let text = if app.scanner_wifi.busy { "Reading the scanner's Wi-Fi settings…" } else { blocked.unwrap_or("Not read yet") };
        kit::note(ui, text);
        if let Some(e) = app.scanner_wifi.error.clone() {
            kit::status_line(ui, &e, t.error);
        }
        if !app.scanner_wifi.busy && kit::button(ui, "Read Again", Button::Normal, blocked.is_none()).clicked() {
            app.read_scanner_wifi();
        }
        return;
    };
    let editable = blocked.is_none();
    let w = &mut app.scanner_wifi;

    kit::item_heading(ui, "Its own network");
    ui.add_enabled_ui(editable, |ui| {
        kit::checkbox(ui, "Open its own Wi-Fi network", &mut w.ap_on)
            .on_hover_text("The scanner broadcasts a network this PC joins (access point). Works anywhere, no router needed.");
        let name = if cur.access_point.ssid.is_empty() { "POP4-REVO-… (factory name)".to_string() } else { cur.access_point.ssid.clone() };
        kit::row(ui, "Name", |ui| kit::value_field(ui, &name, true));
        let state = if cur.access_point.has_password { "Set" } else { "None (open network)" };
        kit::row(ui, "Password", |ui| kit::value_field(ui, state, !cur.access_point.has_password));
        kit::checkbox(ui, "No password (open network)", &mut w.ap_open);
        ui.add_enabled_ui(!w.ap_open, |ui| {
            kit::row(ui, "New password", |ui| {
                ui.add(egui::TextEdit::singleline(&mut w.ap_password).password(!w.show_passwords).hint_text("8–63 characters").desired_width(f32::INFINITY));
            });
        });
    });

    ui.add_space(t.space_6);
    kit::item_heading(ui, "Join a network");
    ui.add_enabled_ui(editable, |ui| {
        kit::checkbox(ui, "Join an existing Wi-Fi network", &mut w.station_on)
            .on_hover_text("The scanner joins your router's network; this PC finds it there with Find Scanners.");
        kit::row(ui, "Network", |ui| {
            ui.add(egui::TextEdit::singleline(&mut w.station_ssid).hint_text("Network name (SSID)").desired_width(f32::INFINITY));
        });
        let same = cur.station.ssid.as_deref() == Some(w.station_ssid.trim()) && cur.station.ssid.is_some();
        let hint = if same && cur.station.has_password { "Empty keeps the saved password" } else { "Password of that network" };
        kit::checkbox(ui, "Open network (no password)", &mut w.station_open);
        ui.add_enabled_ui(!w.station_open, |ui| {
            kit::row(ui, "Password", |ui| {
                ui.add(egui::TextEdit::singleline(&mut w.station_password).password(!w.show_passwords).hint_text(hint).desired_width(f32::INFINITY));
            });
        });
        kit::checkbox(ui, "Show passwords", &mut w.show_passwords).on_hover_text("Show the passwords typed here, to check them for typos");
    });

    if !w.lockout_risk() {
        w.lockout_confirmed = false;
    } else {
        ui.add_space(t.space_6);
        let ap_password = w.lockout_kind() == Some(Lockout::AccessPointPassword);
        if w.over_usb {
            kit::note(
                ui,
                if ap_password {
                    "If the new password of its own network is mistyped, reach the scanner over the USB cable."
                } else {
                    "Its own network will be off: if the scanner cannot join this network, reach it over the USB cable."
                },
            );
        } else {
            ui.add_enabled_ui(editable, |ui| {
                let (label, tip) = if ap_password {
                    (
                        "I have a USB cable at hand if the new password is wrong",
                        "Your computer joined the scanner's own network with the old password: a typo in the new one means the scanner can only be reached over the USB cable",
                    )
                } else {
                    (
                        "I have a USB cable at hand if it cannot join",
                        "With its own network off, a wrong network name or password means the scanner can only be reached over the USB cable",
                    )
                };
                kit::checkbox(ui, label, &mut w.lockout_confirmed).on_hover_text(tip);
            });
        }
    }

    ui.add_space(t.space_6);
    if cur.wifi_off_on_usb {
        kit::note(ui, "While the USB cable is connected the scanner keeps its Wi-Fi off. Changes apply after a restart.");
    } else if cur.needs_restart {
        kit::note(ui, "Changes apply after a restart of the scanner.");
    }
    let change = w.change();
    if let Err(e) = &change {
        kit::status_line(ui, e, t.warning);
    } else if let Some(e) = &w.error {
        kit::status_line(ui, e, t.error);
    } else if w.saved {
        kit::status_line(ui, "Saved on the scanner; restart it to use the new settings.", t.agent_ok);
    }
    let has_change = matches!(change, Ok(Some(_)));
    let apply_tip = blocked.unwrap_or(if has_change { "Write these settings to the scanner" } else { "Nothing changed" });
    let r = kit::action_row(
        ui,
        &kit::Actions {
            primary: Some(("Apply", editable && has_change)),
            primary_tip: Some(apply_tip),
            cancel: Some("Restart Scanner"),
            cancel_enabled: editable,
            ..Default::default()
        },
    );
    if let Some(c) = &r.cancel {
        c.clone().on_hover_text(blocked.unwrap_or("Restart the scanner now; ScanCraft disconnects and finds it again with Find Scanners"));
    }
    match r.choice {
        Some(kit::Choice::Primary) => app.apply_scanner_wifi(),
        Some(kit::Choice::Cancel) => app.restart_scanner(),
        _ => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use scancraft_driver::{AccessPointSettings, StationSettings};

    fn read(ap_on: bool, sta_on: bool) -> ScannerWifi {
        let s = NetworkSettings {
            access_point: AccessPointSettings { enabled: ap_on, ssid: "POP4-REVO-D0000000".into(), has_password: false, address: Some("192.168.179.1".into()) },
            station: StationSettings { enabled: sta_on, ssid: Some("Home".into()), has_password: true },
            needs_restart: true,
            wifi_off_on_usb: true,
        };
        let mut w = ScannerWifi::default();
        w.load_form(&s);
        w.current = Some(s);
        w
    }

    #[test]
    fn an_untouched_form_changes_nothing() {
        assert_eq!(read(false, true).change(), Ok(None));
    }

    #[test]
    fn switching_to_the_access_point_with_a_password() {
        let mut w = read(false, true);
        w.ap_on = true;
        w.station_on = false;
        w.ap_password = "12345678".into();
        // Its own network becomes the only way in with a new password: needs the confirmation.
        assert!(w.change().is_err());
        w.lockout_confirmed = true;
        let c = w.change().unwrap().unwrap();
        assert_eq!(c.access_point_enabled, Some(true));
        assert_eq!(c.station_enabled, Some(false));
        assert_eq!(c.access_point_password.unwrap().expose(), "12345678");
        assert!(c.station_network.is_none(), "the saved network stays");
    }

    #[test]
    fn joining_another_network_needs_its_password() {
        let mut w = read(true, false);
        w.station_on = true;
        w.station_ssid = "Office".into();
        assert!(w.change().is_err());
        w.station_password = "officepass".into();
        let c = w.change().unwrap().unwrap();
        let (ssid, pw) = c.station_network.unwrap();
        assert_eq!((ssid.as_str(), pw.expose()), ("Office", "officepass"));
        // An open network needs no password.
        w.station_password.clear();
        w.station_open = true;
        assert!(w.change().unwrap().unwrap().station_network.unwrap().1.is_empty());
    }

    #[test]
    fn both_off_and_short_passwords_are_refused() {
        let mut w = read(false, true);
        w.station_on = false;
        assert!(w.change().is_err());
        let mut w = read(true, false);
        w.ap_password = "short".into();
        assert!(w.change().is_err());
    }

    #[test]
    fn the_same_network_keeps_its_password() {
        let mut w = read(false, true);
        w.station_password = "newpassword".into();
        // Its own network is off: a new password for the joined network needs the confirmation.
        w.lockout_confirmed = true;
        let c = w.change().unwrap().unwrap();
        assert_eq!(c.station_network.unwrap().1.expose(), "newpassword");
    }
    #[test]
    fn a_new_network_as_the_only_way_back_needs_usb_or_a_confirmation() {
        // Access point on, switching to joining a new network with its own network off.
        let mut w = read(true, false);
        w.ap_on = false;
        w.station_on = true;
        w.station_ssid = "Office".into();
        w.station_password = "officepass".into();
        assert!(w.lockout_risk());
        assert_eq!(w.change(), Err(LOCKOUT_RISK.to_string()), "over Wi-Fi without confirmation");
        w.lockout_confirmed = true;
        assert!(w.change().unwrap().is_some());
        w.lockout_confirmed = false;
        w.over_usb = true;
        assert!(w.change().unwrap().is_some(), "over USB the cable is the way back");
    }

    #[test]
    fn keeping_the_access_point_on_or_an_unchanged_network_is_no_risk() {
        let mut w = read(true, false);
        w.station_on = true;
        w.station_ssid = "Office".into();
        w.station_password = "officepass".into();
        assert!(!w.lockout_risk(), "its own network stays on");
        assert!(w.change().unwrap().is_some());
        // Already joined, access point already off, nothing about the station changes.
        let mut w = read(false, true);
        assert!(!w.lockout_risk());
        w.ap_password = "12345678".into();
        assert!(!w.lockout_risk(), "only the (off) access point's password changes");
        // A new password for the joined network while its own network is off is a risk.
        let mut w = read(false, true);
        w.station_password = "newpassword".into();
        assert!(w.lockout_risk());
        assert!(w.change().is_err());
    }

    #[test]
    fn a_new_access_point_password_as_the_only_way_back_needs_usb_or_a_confirmation() {
        // Own network on, joining off, connected over Wi-Fi: a typo in the new password locks out.
        let mut w = read(true, false);
        assert!(!w.lockout_risk(), "nothing changed");
        w.ap_password = "12345678".into();
        assert!(w.lockout_risk());
        assert_eq!(w.lockout_kind(), Some(Lockout::AccessPointPassword));
        let err = w.change().expect_err("over Wi-Fi without confirmation");
        assert_eq!(err, LOCKOUT_AP_PASSWORD);
        assert!(err.contains("own network"), "names the access point's password: {err}");
        assert_ne!(err, LOCKOUT_RISK);
        w.lockout_confirmed = true;
        assert!(w.change().unwrap().is_some());
        w.lockout_confirmed = false;
        w.over_usb = true;
        assert!(w.change().unwrap().is_some(), "over USB the cable is the way back");
        // Making the network open needs no password to get back in; the joined network is another way.
        let mut w = read(true, false);
        w.ap_open = true;
        assert!(!w.lockout_risk());
        let mut w = read(true, true);
        w.ap_password = "12345678".into();
        assert!(!w.lockout_risk(), "the joined network stays a way in");
    }

    #[test]
    fn the_restart_hint_names_the_usb_cable() {
        let w = read(false, true);
        assert!(after_restart_hint(w.current.as_ref()).contains("does not show up, connect the USB cable"));
        assert!(after_restart_hint(None).contains("connect the USB cable"));
    }

    /// A simulator whose network settings come from a test: records every change it is sent.
    struct WifiDevice {
        inner: scancraft_driver::MockDevice,
        info: scancraft_driver::DeviceInfo,
        read: std::sync::Mutex<Vec<Result<NetworkSettings, String>>>,
        changes: std::sync::Arc<std::sync::Mutex<Vec<NetworkChange>>>,
    }

    #[async_trait::async_trait]
    impl scancraft_driver::ScannerDevice for WifiDevice {
        fn info(&self) -> &scancraft_driver::DeviceInfo {
            &self.info
        }
        fn capabilities(&self) -> &scancraft_driver::ScannerCapabilities {
            self.inner.capabilities()
        }
        async fn start_preview(&mut self) -> Result<tokio::sync::mpsc::Receiver<scancraft_core::PreviewFrame>, scancraft_driver::DriverError> {
            self.inner.start_preview().await
        }
        async fn stop_preview(&mut self) -> Result<(), scancraft_driver::DriverError> {
            self.inner.stop_preview().await
        }
        async fn start_scan(&mut self, c: &scancraft_driver::ScanConfig) -> Result<tokio::sync::mpsc::Receiver<scancraft_core::SensorFrame>, scancraft_driver::DriverError> {
            self.inner.start_scan(c).await
        }
        async fn pause_scan(&mut self) -> Result<(), scancraft_driver::DriverError> {
            self.inner.pause_scan().await
        }
        async fn resume_scan(&mut self) -> Result<(), scancraft_driver::DriverError> {
            self.inner.resume_scan().await
        }
        async fn stop_scan(&mut self) -> Result<(), scancraft_driver::DriverError> {
            self.inner.stop_scan().await
        }
        fn imu_stream(&mut self) -> Option<tokio::sync::broadcast::Receiver<scancraft_core::ImuSample>> {
            self.inner.imu_stream()
        }
        async fn set_parameter(&mut self, p: scancraft_driver::DeviceParam) -> Result<(), scancraft_driver::DriverError> {
            self.inner.set_parameter(p).await
        }
        async fn disconnect(&mut self) -> Result<(), scancraft_driver::DriverError> {
            Ok(())
        }
        async fn network_settings(&mut self) -> Result<Option<NetworkSettings>, scancraft_driver::DriverError> {
            match self.read.lock().unwrap().remove(0) {
                Ok(s) => Ok(Some(s)),
                Err(e) => Err(scancraft_driver::DriverError::Protocol(e)),
            }
        }
        async fn change_network_settings(&mut self, change: &NetworkChange) -> Result<NetworkSettings, scancraft_driver::DriverError> {
            self.changes.lock().unwrap().push(change.clone());
            Err(scancraft_driver::DriverError::Protocol("test device writes nothing".into()))
        }
    }

    fn settings(ap_on: bool, sta_on: bool) -> NetworkSettings {
        read(ap_on, sta_on).current.unwrap()
    }

    /// An app connected to a [`WifiDevice`] over `transport`, whose reads give `reads` in turn.
    fn connected(transport: scancraft_driver::DeviceTransport, reads: Vec<Result<NetworkSettings, String>>) -> (ScanCraftApp, std::sync::Arc<std::sync::Mutex<Vec<NetworkChange>>>) {
        use scancraft_driver::ScannerDevice as _;
        let rt = std::sync::Arc::new(tokio::runtime::Runtime::new().unwrap());
        let mut app = ScanCraftApp::new(rt, crate::app::StartConnection::None, None);
        let inner = scancraft_driver::MockDevice::new(scancraft_driver::DeviceTransport::Virtual { name: "wifi".into() });
        let mut info = inner.info().clone();
        info.active_transport = transport;
        let capabilities = inner.capabilities().clone();
        let changes = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
        let dev = WifiDevice { inner, info: info.clone(), read: std::sync::Mutex::new(reads), changes: changes.clone() };
        let device: crate::model::SharedDevice = std::sync::Arc::new(tokio::sync::Mutex::new(Box::new(dev)));
        app.connection = Some(crate::model::Connection { device, info, capabilities, driver_id: "test".into() });
        (app, changes)
    }

    /// Runs the device tasks until the Wi-Fi form is no longer busy (up to 60 s: a loaded test
    /// machine can be slow to run the task, a fast one returns at once). `busy` is set before the
    /// task starts, so this never returns before it.
    fn settle(app: &mut ScanCraftApp) {
        let t0 = std::time::Instant::now();
        loop {
            app.poll_device_events();
            if !app.scanner_wifi.busy {
                return;
            }
            assert!(t0.elapsed() < std::time::Duration::from_secs(60), "the Wi-Fi task did not finish");
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
    }

    fn wifi_link() -> scancraft_driver::DeviceTransport {
        scancraft_driver::DeviceTransport::WiFi { ip: "192.0.2.10".into(), control_port: 80, data_port: 1, imu_port: 2 }
    }

    #[test]
    fn apply_over_wifi_sends_a_lockout_change_only_after_the_confirmation() {
        let (mut app, changes) = connected(wifi_link(), vec![Ok(settings(true, false))]);
        app.read_scanner_wifi();
        settle(&mut app);
        assert!(!app.scanner_wifi.over_usb);
        let w = &mut app.scanner_wifi;
        w.ap_on = false;
        w.station_on = true;
        w.station_ssid = "Office".into();
        w.station_password = "officepass".into();
        app.apply_scanner_wifi();
        assert!(!app.scanner_wifi.busy && changes.lock().unwrap().is_empty(), "nothing sent without the confirmation");
        assert_eq!(app.scanner_wifi.error.as_deref(), Some(LOCKOUT_RISK));
        app.scanner_wifi.lockout_confirmed = true;
        app.apply_scanner_wifi();
        settle(&mut app);
        assert_eq!(changes.lock().unwrap().len(), 1);
    }

    #[test]
    fn apply_over_usb_needs_no_confirmation() {
        let usb = scancraft_driver::DeviceTransport::Usb { vid: 1, pid: 2, serial: None, control_interface: 0, stream_endpoint: 0 };
        let (mut app, changes) = connected(usb, vec![Ok(settings(true, false))]);
        app.read_scanner_wifi();
        settle(&mut app);
        assert!(app.scanner_wifi.over_usb);
        let w = &mut app.scanner_wifi;
        w.ap_on = false;
        w.station_on = true;
        w.station_ssid = "Office".into();
        w.station_password = "officepass".into();
        app.apply_scanner_wifi();
        settle(&mut app);
        assert_eq!(changes.lock().unwrap().len(), 1);
    }

    /// Review #4: after a failed read the form has nothing to apply against.
    #[test]
    fn a_failed_read_refuses_apply() {
        let (mut app, changes) = connected(wifi_link(), vec![Ok(settings(true, false)), Err("could not read /data/hostapd.conf (Operation timeout)".into())]);
        app.read_scanner_wifi();
        settle(&mut app);
        assert!(app.scanner_wifi.current.is_some());
        app.read_scanner_wifi();
        settle(&mut app);
        assert!(app.scanner_wifi.current.is_none(), "an out-of-date reading is not kept");
        assert!(app.scanner_wifi.error.as_deref().unwrap().starts_with("Could not read the Wi-Fi settings"));
        app.scanner_wifi.ap_password = "12345678".into();
        assert_eq!(app.scanner_wifi.change(), Ok(None));
        app.apply_scanner_wifi();
        assert!(!app.scanner_wifi.busy && changes.lock().unwrap().is_empty());
    }
}
