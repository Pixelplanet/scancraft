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
        Ok((!change.is_empty()).then_some(change))
    }
}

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
            WifiEvent::Read(Err(e)) => w.error = Some(format!("Could not read the Wi-Fi settings: {e}")),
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
    let Some(s) = s else { return "Then use Find Scanners.".into() };
    let mut parts = Vec::new();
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
                ui.add(egui::TextEdit::singleline(&mut w.ap_password).password(true).hint_text("8–63 characters").desired_width(f32::INFINITY));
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
                ui.add(egui::TextEdit::singleline(&mut w.station_password).password(true).hint_text(hint).desired_width(f32::INFINITY));
            });
        });
    });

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
        let c = w.change().unwrap().unwrap();
        assert_eq!(c.station_network.unwrap().1.expose(), "newpassword");
    }
}
