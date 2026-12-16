//! Pure, platform-independent identity check for `2207:110C` USB cameras, plus the enumeration /
//! open seam shared by [`super::windows`] and Linux unit tests.
//!
//! Several Revopoint scanners share USB VID/PID `2207:110C`, the `"REVO_PRODUCT"` product string,
//! depth on `MI_00`, the UVC extension-unit GUID and a HID interface on `MI_04` (confirmed for the
//! Revopoint MetroX alongside the POP 4). Sending POP 4 root-shell commands (HID `TRANS_CMD`
//! reports or XU selector 7), file-channel writes (XU selector 1) or `rk_preisp` register writes
//! to another `2207:110C` camera can wedge or damage it.
//!
//! Identification is decided by the `MI_00` `Y16 ` native frame sizes, with read-only XU selector
//! 6 acting as a conflict guard against other known `2207:110C` products:
//! 1. **Deciding signal** — the `Y16 ` native frame sizes offered by the `MI_00` streaming interface
//!    (`MF_MT_FRAME_SIZE` in Media Foundation). POP 4 offers `640x512`, `640x1024`, `640x2560`,
//!    `1920x512`, and (since firmware `v5.3.99`) `2560x1024`. MetroX offers `800x600`, `1600x1200`,
//!    etc. The sets are disjoint. Missing, incomplete, foreign, or mixed Y16 sizes are never POP 4.
//! 2. **Conflict check** — the read-only UVC extension-unit selector 6 firmware string, queried
//!    only during [`open_pop4`] (never during [`list_pop4`]). If its major version belongs to a
//!    known non-POP 4 Revopoint product ([`NON_POP4_FIRMWARE_MAJORS`], currently `v2.x` for
//!    MetroX), [`classify`] refuses as [`UsbIdentity::NotPop4`]. Future or unseen majors (e.g.
//!    `v6.x`), empty, or unreadable selector-6 strings do not lock out a POP 4 whose Y16 sizes
//!    match; a non-`v5` major is logged once at `info`.

use std::io;

/// USB vendor and product ID shared by the Revopoint POP 4 and other Revopoint cameras (such as
/// the MetroX). VID/PID alone never identifies a POP 4.
pub const REVOPOINT_VID: u16 = 0x2207;
pub const REVOPOINT_PID: u16 = 0x110C;

/// Core `Y16 ` depth frame sizes offered by every known POP 4 firmware (both the earlier All3DScan
/// probe and firmware `v5.3.99`):
/// - `640x512`  — z16 depth only
/// - `640x1024` — Full-field HD `depth+ir` (and VCSEL slot pairs)
/// - `640x2560` — Hybrid HD 10-plane `depth+st+sp`
/// - `1920x512` — `depth+ir+p` (z16 + 4 IR)
pub const POP4_REQUIRED_Y16_SIZES: [(u32, u32); 4] = [
    (640, 512),
    (640, 1024),
    (640, 2560),
    (1920, 512),
];

/// Every known POP 4 `Y16 ` depth frame size (adds `2560x1024`, Cross Lines + Color
/// `depth+sp+ls`, observed on firmware `v5.3.99`).
pub const POP4_KNOWN_Y16_SIZES: [(u32, u32); 5] = [
    (640, 512),
    (640, 1024),
    (640, 2560),
    (1920, 512),
    (2560, 1024),
];

/// Firmware major version confirmed on the Revopoint POP 4 (`v5.x`, e.g. `v5.3.99.20261010`).
pub const POP4_KNOWN_FIRMWARE_MAJOR: u32 = 5;

/// Firmware major versions known to belong to non-POP 4 `2207:110C` Revopoint scanners.
/// Seeing one of these in read-only XU selector 6 conflicts with POP 4 Y16 sizes and causes
/// [`classify`] to return [`UsbIdentity::NotPop4`].
///
/// - `2`: Revopoint MetroX (`v2.2.02.20260512|v101.8.8.0506`, only non-POP 4 major known today).
pub const NON_POP4_FIRMWARE_MAJORS: &[u32] = &[2];

/// Classification of a `2207:110C` USB camera from read-only descriptors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UsbIdentity {
    /// Confirmed Revopoint POP 4.
    Pop4,
    /// Confirmed not a POP 4 (non-POP 4 / MetroX Y16 sizes, mixed sizes, or a firmware major in
    /// [`NON_POP4_FIRMWARE_MAJORS`]).
    NotPop4,
    /// Insufficient evidence (no Y16 sizes or an incomplete subset of POP 4 sizes). Callers treat
    /// this as not a POP 4.
    Unknown,
}

impl UsbIdentity {
    /// Returns `true` only when the camera is positively identified as a POP 4.
    pub fn is_pop4(self) -> bool {
        matches!(self, Self::Pop4)
    }
}

/// Drops zero dimensions, sorts and deduplicates a camera's reported Y16 frame sizes (Media
/// Foundation reports each size once per frame rate).
pub fn normalize_sizes(sizes: &[(u32, u32)]) -> Vec<(u32, u32)> {
    let mut out: Vec<(u32, u32)> = sizes.iter().copied().filter(|&(w, h)| w > 0 && h > 0).collect();
    out.sort_unstable();
    out.dedup();
    out
}

/// Extracts the leading major version number from a read-only XU selector 6 firmware string
/// (`"v5.3.99.20261010|v102.0.4.0930"` -> `Some(5)`, `"v2.2.02.20260512|..."` -> `Some(2)`).
///
/// Requires a `v`/`V` prefix, one or more ASCII digits for the major version, a `.`, and at least
/// one ASCII digit for the minor version (so `"v2."`, `"garbage"`, `""`, and `"|v102.0"` return
/// `None`).
pub fn parse_firmware_major(fw: &str) -> Option<u32> {
    let main = fw.split('|').next().unwrap_or("").trim();
    let rest = main.strip_prefix('v').or_else(|| main.strip_prefix('V'))?;
    let (major_str, tail) = rest.split_once('.')?;
    if major_str.is_empty()
        || !major_str.bytes().all(|b| b.is_ascii_digit())
        || !tail.as_bytes().first().is_some_and(u8::is_ascii_digit)
    {
        return None;
    }
    major_str.parse::<u32>().ok()
}

/// Returns `true` when `fw` parses to a major version listed in [`NON_POP4_FIRMWARE_MAJORS`]
/// (e.g. MetroX `v2.<digit>`).
pub fn is_known_non_pop4_firmware(fw: &str) -> bool {
    parse_firmware_major(fw).is_some_and(|m| NON_POP4_FIRMWARE_MAJORS.contains(&m))
}

/// One-line `info` message when a camera with POP 4 Y16 sizes reports a parsed firmware major
/// other than [`POP4_KNOWN_FIRMWARE_MAJOR`] (and not in [`NON_POP4_FIRMWARE_MAJORS`]). Contains no
/// serial.
pub fn unseen_firmware_major_log(fw: &str) -> Option<String> {
    let major = parse_firmware_major(fw)?;
    (major != POP4_KNOWN_FIRMWARE_MAJOR && !NON_POP4_FIRMWARE_MAJORS.contains(&major))
        .then(|| format!("POP 4 frame sizes with firmware major v{major}, not seen before; continuing"))
}

/// Classifies a `2207:110C` camera from its `MI_00` `Y16 ` native frame sizes (deciding) and an
/// optional read-only XU selector 6 firmware string (conflict guard).
///
/// Rules:
/// - **Y16 frame sizes decide.** Any Y16 size outside [`POP4_KNOWN_Y16_SIZES`] ->
///   [`UsbIdentity::NotPop4`]; empty or incomplete subset -> [`UsbIdentity::Unknown`] (or
///   [`UsbIdentity::NotPop4`] if firmware matches [`NON_POP4_FIRMWARE_MAJORS`]). Firmware never
///   overrides non-matching, empty, mixed, or incomplete Y16 sizes.
/// - When all [`POP4_REQUIRED_Y16_SIZES`] are present and no foreign size is offered:
///   - A firmware string whose major is in [`NON_POP4_FIRMWARE_MAJORS`] (e.g. MetroX `v2.<digit>`)
///     conflicts with POP 4 sizes -> [`UsbIdentity::NotPop4`].
///   - Otherwise (`None`, `v5.x`, future/unseen major such as `v6.x`, empty, or unreadable) ->
///     [`UsbIdentity::Pop4`].
pub fn classify(y16_sizes: &[(u32, u32)], firmware: Option<&str>) -> UsbIdentity {
    let sizes = normalize_sizes(y16_sizes);
    let size_verdict = if sizes.is_empty() {
        UsbIdentity::Unknown
    } else if sizes.iter().any(|s| !POP4_KNOWN_Y16_SIZES.contains(s)) {
        UsbIdentity::NotPop4
    } else if POP4_REQUIRED_Y16_SIZES.iter().all(|s| sizes.contains(s)) {
        UsbIdentity::Pop4
    } else {
        UsbIdentity::Unknown
    };

    let known_other_fw = firmware.is_some_and(is_known_non_pop4_firmware);
    match size_verdict {
        UsbIdentity::NotPop4 => UsbIdentity::NotPop4,
        UsbIdentity::Pop4 => {
            if known_other_fw {
                UsbIdentity::NotPop4
            } else {
                UsbIdentity::Pop4
            }
        }
        UsbIdentity::Unknown => {
            if known_other_fw {
                UsbIdentity::NotPop4
            } else {
                UsbIdentity::Unknown
            }
        }
    }
}

/// Formats normalized Y16 frame sizes for logs and error messages (e.g. `"800x600 / 1600x1200"`,
/// or `"none"` when empty).
pub fn format_y16_sizes(sizes: &[(u32, u32)]) -> String {
    let norm = normalize_sizes(sizes);
    if norm.is_empty() {
        return "none".to_string();
    }
    norm.into_iter().map(|(w, h)| format!("{w}x{h}")).collect::<Vec<_>>().join(" / ")
}

/// One-line info log when [`list_pop4`] skips a non-POP 4 `2207:110C` camera. Contains no serial.
pub fn skipped_camera_log(y16_sizes: &[(u32, u32)]) -> String {
    format!("2207:110C camera is not a POP 4 (Y16 sizes {}), left for other drivers", format_y16_sizes(y16_sizes))
}

/// User-facing refusal error when [`open_pop4`] rejects a non-POP 4 `2207:110C` camera. Contains
/// no serial.
pub fn refusal_message(y16_sizes: &[(u32, u32)], firmware: Option<&str>) -> String {
    let sizes = format_y16_sizes(y16_sizes);
    let size_desc = if sizes == "none" {
        "no Y16 depth formats".to_string()
    } else {
        format!("{sizes} depth")
    };
    let detail = match firmware.map(str::trim) {
        Some(fw) if !fw.is_empty() => format!("it offers {size_desc}, firmware {fw:?}"),
        Some(_) => format!("it offers {size_desc}, firmware unreadable"),
        None => format!("it offers {size_desc}"),
    };
    format!("This 2207:110C camera is not a Revopoint POP 4 ({detail}); ScanCraft's POP 4 driver will not send it commands")
}

/// One enumerated `2207:110C` depth camera (`MI_00`), before activating or probing it.
#[derive(Debug, Clone)]
pub struct DepthCandidate<T> {
    /// Lowercase symbolic link (used for stable sorting).
    pub depth_link: String,
    /// USB serial from the composite parent device, when reported by the OS.
    pub serial: Option<String>,
    /// Composite parent device instance id (`USB\VID_2207&PID_110C\<serial>`), used to bind the
    /// verified POP 4 to its own RGB and HID interfaces.
    pub composite_id: Option<String>,
    /// Opaque platform activation handle (on Windows: `IMFActivate`).
    pub handle: T,
}

/// One POP 4 found on USB by [`list_pop4`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ListedPop4 {
    /// The device serial (the USB serial number), when Windows could tell it.
    pub serial: Option<String>,
    /// Symbolic link of the depth camera (interface 0).
    pub depth_link: String,
}

/// A verified POP 4 returned by [`open_pop4`].
pub struct OpenedPop4<B: UsbBackend> {
    pub depth_link: String,
    pub serial: Option<String>,
    pub composite_id: Option<String>,
    pub activated: B::Activated,
    pub xu: B::Xu,
    pub hid: Option<B::Hid>,
    pub hid_error: Option<String>,
    pub firmware: String,
    pub sole_device: bool,
}

/// Platform seam for enumerating and opening `2207:110C` USB cameras.
///
/// Both `src/usb/windows.rs` and the Linux unit tests run through [`list_pop4`] and [`open_pop4`]
/// over this trait, structurally enforcing the safety order:
/// 1. Read-only Media Foundation enumeration (`list_depth_candidates` + `probe_y16_sizes` or
///    `activate_depth`).
/// 2. Primary Y16 classification — reject non-POP 4 before touching XU or HID.
/// 3. Read-only XU selector 6 firmware read (`open_xu_and_read_firmware`) — no XU writes.
/// 4. Conflict check — reject known non-POP 4 firmware majors ([`NON_POP4_FIRMWARE_MAJORS`], e.g.
///    MetroX `v2.x`) before HID; unseen majors (e.g. `v6.x`), empty or unreadable strings continue
///    as POP 4.
/// 5. Open HID (`open_hid`) — only for a confirmed POP 4.
pub trait UsbBackend {
    type Handle;
    type Activated;
    type Xu;
    type Hid;

    /// Lists every `2207:110C` `MI_00` depth camera present on the host.
    fn list_depth_candidates(&self) -> io::Result<Vec<DepthCandidate<Self::Handle>>>;

    /// Read-only Media Foundation inspection of `Y16 ` native frame sizes for [`list_pop4`].
    /// Must open no XU and no HID, and start no stream.
    fn probe_y16_sizes(&self, candidate: &DepthCandidate<Self::Handle>) -> io::Result<Vec<(u32, u32)>>;

    /// Activates the depth camera media source and reads its `Y16 ` native frame sizes (read-only
    /// Media Foundation; no XU, no HID, no streaming).
    fn activate_depth(&self, candidate: DepthCandidate<Self::Handle>) -> io::Result<(Self::Activated, Vec<(u32, u32)>)>;

    /// Locates the UVC extension unit on `activated` and reads selector 6 (firmware string) via
    /// read-only GETs only. Called only after Y16 sizes alone classified as [`UsbIdentity::Pop4`].
    fn open_xu_and_read_firmware(&self, activated: &Self::Activated) -> io::Result<(Self::Xu, String)>;

    /// Opens the HID command interface (`MI_04`) for a **verified** POP 4.
    /// `sole_device` is `true` only when no other `2207:110C` depth camera is present.
    /// Returns `(hid, reason_if_none)`.
    fn open_hid(&self, composite_id: Option<&str>, sole_device: bool) -> (Option<Self::Hid>, Option<String>);
}

/// Lists every connected `2207:110C` camera classified as a POP 4 using only read-only Media
/// Foundation enumeration (no HID, no XU, no shell). Other `2207:110C` cameras are omitted and
/// logged once at `info`.
pub fn list_pop4<B: UsbBackend>(backend: &B) -> io::Result<Vec<ListedPop4>> {
    let mut candidates = backend.list_depth_candidates()?;
    candidates.sort_by(|a, b| a.depth_link.cmp(&b.depth_link));
    let mut out = Vec::new();
    for cand in candidates {
        let sizes = match backend.probe_y16_sizes(&cand) {
            Ok(s) => s,
            Err(e) => {
                log::warn!("2207:110C camera: could not read Y16 formats ({e}); not listing as POP 4");
                continue;
            }
        };
        if classify(&sizes, None).is_pop4() {
            out.push(ListedPop4 { serial: cand.serial, depth_link: cand.depth_link });
        } else {
            log::info!("{}", skipped_camera_log(&sizes));
        }
    }
    Ok(out)
}

/// Opens the verified POP 4 matching `serial` (or the first verified POP 4 when `None`),
/// re-checking both Y16 frame sizes and read-only XU selector 6 firmware **before** opening HID or
/// returning any handle that can send commands.
///
/// Passing an explicit `serial` never bypasses the identity check.
pub fn open_pop4<B: UsbBackend>(backend: &B, serial: Option<&str>) -> io::Result<OpenedPop4<B>> {
    let mut candidates = backend.list_depth_candidates()?;
    candidates.sort_by(|a, b| a.depth_link.cmp(&b.depth_link));
    let sole_device = candidates.len() == 1;

    let matching: Vec<_> = candidates
        .into_iter()
        .filter(|c| serial.is_none_or(|s| c.serial.as_deref().is_some_and(|p| p.eq_ignore_ascii_case(s))))
        .collect();

    if matching.is_empty() {
        return Err(io::Error::new(
            io::ErrorKind::NotFound,
            "no POP 4 depth camera on USB (is the scanner plugged in and powered?)",
        ));
    }

    let mut refusal: Option<String> = None;
    let mut last_err: Option<io::Error> = None;

    for cand in matching {
        let depth_link = cand.depth_link.clone();
        let cand_serial = cand.serial.clone();
        let composite_id = cand.composite_id.clone();

        let (activated, y16_sizes) = match backend.activate_depth(cand) {
            Ok(v) => v,
            Err(e) => {
                last_err = Some(e);
                continue;
            }
        };

        // Gate 1: primary check on Y16 frame sizes BEFORE touching XU or HID.
        if !classify(&y16_sizes, None).is_pop4() {
            let msg = refusal_message(&y16_sizes, None);
            log::info!("{}", skipped_camera_log(&y16_sizes));
            drop(activated);
            if refusal.is_none() {
                refusal = Some(msg);
            }
            continue;
        }

        // Gate 2: read-only XU selector 6 conflict check BEFORE HID.
        let (xu, firmware) = match backend.open_xu_and_read_firmware(&activated) {
            Ok(v) => v,
            Err(e) => {
                drop(activated);
                last_err = Some(e);
                continue;
            }
        };

        if !classify(&y16_sizes, Some(&firmware)).is_pop4() {
            let msg = refusal_message(&y16_sizes, Some(&firmware));
            log::warn!("{msg}");
            drop(xu);
            drop(activated);
            if refusal.is_none() {
                refusal = Some(msg);
            }
            continue;
        }
        if let Some(msg) = unseen_firmware_major_log(&firmware) {
            log::info!("{msg}");
        }

        // Only now — after Y16 sizes and the read-only XU 6 conflict check pass — open HID.
        let (hid, hid_error) = backend.open_hid(composite_id.as_deref(), sole_device);
        return Ok(OpenedPop4 {
            depth_link,
            serial: cand_serial,
            composite_id,
            activated,
            xu,
            hid,
            hid_error,
            firmware,
            sole_device,
        });
    }

    if let Some(msg) = refusal {
        return Err(io::Error::new(io::ErrorKind::Unsupported, msg));
    }
    if let Some(err) = last_err {
        return Err(err);
    }
    Err(io::Error::new(
        io::ErrorKind::NotFound,
        "no POP 4 depth camera on USB (is the scanner plugged in and powered?)",
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::usb::fake::{FakeHid, FakeXu};
    use std::sync::{Arc, Mutex};

    const POP4_V5399_SIZES: [(u32, u32); 5] = [(640, 512), (640, 1024), (640, 2560), (1920, 512), (2560, 1024)];
    const POP4_ALL3DSCAN_SIZES: [(u32, u32); 4] = [(640, 512), (640, 1024), (640, 2560), (1920, 512)];
    const METROX_SIZES: [(u32, u32); 2] = [(800, 600), (1600, 1200)];
    const POP4_FW: &str = "v5.3.99.20261010|v102.0.4.0930";
    const METROX_FW: &str = "v2.2.02.20260512|v101.8.8.0506";

    // ---- Pure classifier table tests ----

    #[test]
    fn classifies_pop4_y16_lists_with_and_without_firmware() {
        // Full v5.3.99 list and older 4-size All3DScan list.
        assert_eq!(classify(&POP4_V5399_SIZES, None), UsbIdentity::Pop4);
        assert_eq!(classify(&POP4_V5399_SIZES, Some(POP4_FW)), UsbIdentity::Pop4);
        assert_eq!(classify(&POP4_V5399_SIZES, Some("v5.3.94.20260808")), UsbIdentity::Pop4);
        assert_eq!(classify(&POP4_ALL3DSCAN_SIZES, None), UsbIdentity::Pop4);
        assert_eq!(classify(&POP4_ALL3DSCAN_SIZES, Some(POP4_FW)), UsbIdentity::Pop4);

        // Unsorted with 3x frame-rate duplicates, as Media Foundation enumerates (15/10/5 fps).
        let mut duplicated = Vec::new();
        for _ in 0..3 {
            duplicated.extend(POP4_V5399_SIZES.iter().rev().copied());
        }
        assert_eq!(classify(&duplicated, None), UsbIdentity::Pop4);
        assert_eq!(classify(&duplicated, Some(POP4_FW)), UsbIdentity::Pop4);
    }

    #[test]
    fn rejects_metrox_y16_lists_regardless_of_firmware() {
        let metrox_variants: &[&[(u32, u32)]] = &[
            &METROX_SIZES,
            &[(1600, 1200), (800, 600), (800, 600)],
            &[(800, 600), (1600, 1200), (800, 1200)],
            &[(800, 600)],
            &[(1600, 1200)],
        ];
        for sizes in metrox_variants {
            assert_eq!(classify(sizes, None), UsbIdentity::NotPop4, "sizes={sizes:?}");
            assert_eq!(classify(sizes, Some(METROX_FW)), UsbIdentity::NotPop4, "sizes={sizes:?}");
            // Conflicting v5 firmware must NEVER override MetroX Y16 sizes.
            assert_eq!(classify(sizes, Some(POP4_FW)), UsbIdentity::NotPop4, "sizes={sizes:?}");
        }
    }

    #[test]
    fn treats_empty_and_incomplete_lists_as_unknown_not_pop4() {
        for sizes in [&[][..], &[(0, 0)][..], &[(640, 512)][..], &[(640, 512), (640, 1024)][..]] {
            let v_no_fw = classify(sizes, None);
            assert_eq!(v_no_fw, UsbIdentity::Unknown, "sizes={sizes:?}");
            assert!(!v_no_fw.is_pop4());

            // Firmware alone cannot promote Unknown to Pop4.
            let v_pop4_fw = classify(sizes, Some(POP4_FW));
            assert_eq!(v_pop4_fw, UsbIdentity::Unknown, "sizes={sizes:?}");
            assert!(!v_pop4_fw.is_pop4());

            // Contradicting firmware makes it explicitly NotPop4.
            assert_eq!(classify(sizes, Some(METROX_FW)), UsbIdentity::NotPop4, "sizes={sizes:?}");
        }
    }

    #[test]
    fn rejects_mixed_and_unknown_y16_sizes() {
        let cases: &[&[(u32, u32)]] = &[
            // Mixed POP 4 + MetroX
            &[(640, 512), (640, 1024), (640, 2560), (1920, 512), (2560, 1024), (800, 600)],
            &[(640, 1024), (1600, 1200)],
            // Mixed POP 4 + unknown size
            &[(640, 512), (640, 1024), (640, 2560), (1920, 512), (1280, 720)],
            // Purely unknown sizes
            &[(1280, 720)],
            &[(320, 240), (640, 480)],
        ];
        for sizes in cases {
            assert_eq!(classify(sizes, None), UsbIdentity::NotPop4, "sizes={sizes:?}");
            assert_eq!(classify(sizes, Some(POP4_FW)), UsbIdentity::NotPop4, "sizes={sizes:?}");
        }
    }

    #[test]
    fn firmware_gate_refuses_known_non_pop4_majors_and_allows_future_or_unreadable_firmware() {
        // Known non-POP 4 firmware major (MetroX v2.x) conflicts with POP 4 sizes -> NotPop4.
        assert_eq!(classify(&POP4_V5399_SIZES, Some(METROX_FW)), UsbIdentity::NotPop4);
        assert_eq!(classify(&POP4_V5399_SIZES, Some("v2.0.0")), UsbIdentity::NotPop4);
        assert_eq!(classify(&POP4_V5399_SIZES, Some("V2.9.1|v101.0")), UsbIdentity::NotPop4);

        // Future / unseen majors, empty, or unreadable firmware do not lock out a POP 4 whose Y16
        // sizes match.
        for allowed_fw in [
            "v6.1.0.20270101|v103.0.0.0101",
            "v6.0",
            "v3.1.2|v100.0",
            "v20.1.0",
            "v50.1.0",
            "v2.",
            "not-a-version",
            "",
            "   ",
            "|v102.0.4.0930",
        ] {
            assert_eq!(classify(&POP4_V5399_SIZES, Some(allowed_fw)), UsbIdentity::Pop4, "fw={allowed_fw:?}");
        }

        // Info-log message for unseen firmware majors (not v5, not in NON_POP4_FIRMWARE_MAJORS).
        assert_eq!(
            unseen_firmware_major_log("v6.1.0.20270101|v103.0.0.0101").as_deref(),
            Some("POP 4 frame sizes with firmware major v6, not seen before; continuing")
        );
        assert_eq!(
            unseen_firmware_major_log("v20.1.0").as_deref(),
            Some("POP 4 frame sizes with firmware major v20, not seen before; continuing")
        );
        assert_eq!(unseen_firmware_major_log(POP4_FW), None);
        assert_eq!(unseen_firmware_major_log(METROX_FW), None);
        assert_eq!(unseen_firmware_major_log(""), None);
        assert_eq!(unseen_firmware_major_log("not-a-version"), None);
    }

    #[test]
    fn log_and_refusal_messages_match_contract_and_omit_serials() {
        assert_eq!(
            skipped_camera_log(&[(1600, 1200), (800, 600), (800, 600)]),
            "2207:110C camera is not a POP 4 (Y16 sizes 800x600 / 1600x1200), left for other drivers"
        );
        assert_eq!(
            refusal_message(&[(1600, 1200), (800, 600)], None),
            "This 2207:110C camera is not a Revopoint POP 4 (it offers 800x600 / 1600x1200 depth); ScanCraft's POP 4 driver will not send it commands"
        );
        let fw_msg = refusal_message(&POP4_V5399_SIZES, Some(METROX_FW));
        assert!(fw_msg.starts_with("This 2207:110C camera is not a Revopoint POP 4 ("), "{fw_msg}");
        assert!(fw_msg.contains(METROX_FW), "{fw_msg}");
        assert!(fw_msg.ends_with("; ScanCraft's POP 4 driver will not send it commands"), "{fw_msg}");
    }

    // ---- Seam tests for list_pop4 and open_pop4 ----

    #[derive(Debug, Clone, PartialEq, Eq)]
    enum Call {
        ProbeY16(String),
        Activate(String),
        OpenXuReadFw(String),
        OpenHid { composite: Option<String>, sole_device: bool },
    }

    #[derive(Clone)]
    struct FakeCamera {
        depth_link: String,
        serial: Option<String>,
        composite_id: Option<String>,
        y16_sizes: Result<Vec<(u32, u32)>, String>,
        firmware: Result<String, String>,
        xu: FakeXu,
    }

    impl FakeCamera {
        fn pop4(link: &str, serial: Option<&str>) -> Self {
            Self {
                depth_link: link.to_string(),
                serial: serial.map(str::to_string),
                composite_id: serial.map(|s| format!(r"USB\VID_2207&PID_110C\{s}")),
                y16_sizes: Ok(POP4_V5399_SIZES.to_vec()),
                firmware: Ok(POP4_FW.to_string()),
                xu: FakeXu::new(),
            }
        }

        fn metrox(link: &str, serial: Option<&str>) -> Self {
            Self {
                depth_link: link.to_string(),
                serial: serial.map(str::to_string),
                composite_id: serial.map(|s| format!(r"USB\VID_2207&PID_110C\{s}")),
                y16_sizes: Ok(METROX_SIZES.to_vec()),
                firmware: Ok(METROX_FW.to_string()),
                xu: FakeXu::new(),
            }
        }
    }

    struct FakeBackend {
        cameras: Vec<FakeCamera>,
        calls: Arc<Mutex<Vec<Call>>>,
    }

    impl FakeBackend {
        fn new(cameras: Vec<FakeCamera>) -> Self {
            Self { cameras, calls: Arc::new(Mutex::new(Vec::new())) }
        }

        fn calls(&self) -> Vec<Call> {
            self.calls.lock().unwrap().clone()
        }

        fn hid_open_count(&self) -> usize {
            self.calls().into_iter().filter(|c| matches!(c, Call::OpenHid { .. })).count()
        }

        fn xu_open_count(&self) -> usize {
            self.calls().into_iter().filter(|c| matches!(c, Call::OpenXuReadFw(_))).count()
        }
    }

    impl UsbBackend for FakeBackend {
        type Handle = usize;
        type Activated = usize;
        type Xu = FakeXu;
        type Hid = FakeHid;

        fn list_depth_candidates(&self) -> io::Result<Vec<DepthCandidate<usize>>> {
            Ok(self
                .cameras
                .iter()
                .enumerate()
                .map(|(i, c)| DepthCandidate {
                    depth_link: c.depth_link.clone(),
                    serial: c.serial.clone(),
                    composite_id: c.composite_id.clone(),
                    handle: i,
                })
                .collect())
        }

        fn probe_y16_sizes(&self, candidate: &DepthCandidate<usize>) -> io::Result<Vec<(u32, u32)>> {
            self.calls.lock().unwrap().push(Call::ProbeY16(candidate.depth_link.clone()));
            self.cameras[candidate.handle].y16_sizes.clone().map_err(io::Error::other)
        }

        fn activate_depth(&self, candidate: DepthCandidate<usize>) -> io::Result<(usize, Vec<(u32, u32)>)> {
            self.calls.lock().unwrap().push(Call::Activate(candidate.depth_link.clone()));
            let sizes = self.cameras[candidate.handle].y16_sizes.clone().map_err(io::Error::other)?;
            Ok((candidate.handle, sizes))
        }

        fn open_xu_and_read_firmware(&self, activated: &usize) -> io::Result<(FakeXu, String)> {
            let cam = &self.cameras[*activated];
            self.calls.lock().unwrap().push(Call::OpenXuReadFw(cam.depth_link.clone()));
            let fw = cam.firmware.clone().map_err(io::Error::other)?;
            Ok((cam.xu.clone(), fw))
        }

        fn open_hid(&self, composite_id: Option<&str>, sole_device: bool) -> (Option<FakeHid>, Option<String>) {
            self.calls.lock().unwrap().push(Call::OpenHid {
                composite: composite_id.map(str::to_string),
                sole_device,
            });
            let cam = self
                .cameras
                .iter()
                .find(|c| composite_id.is_some_and(|id| c.composite_id.as_deref() == Some(id)))
                .or_else(|| (sole_device && self.cameras.len() == 1).then(|| &self.cameras[0]));
            match cam {
                Some(c) => (Some(FakeHid(c.xu.clone())), None),
                None => (None, Some("no matching HID".into())),
            }
        }
    }

    #[test]
    fn list_omits_metrox_and_uses_only_readonly_mf_enumeration() {
        let metrox = FakeCamera::metrox(r"\\?\usb#vid_2207&pid_110c&mi_00#a", Some("M0000000000000001"));
        let pop4 = FakeCamera::pop4(r"\\?\usb#vid_2207&pid_110c&mi_00#b", Some("D00000000B0S00E1B"));
        let backend = FakeBackend::new(vec![metrox.clone(), pop4.clone()]);

        let listed = list_pop4(&backend).unwrap();
        assert_eq!(
            listed,
            vec![ListedPop4 {
                serial: Some("D00000000B0S00E1B".into()),
                depth_link: pop4.depth_link.clone(),
            }]
        );
        // Zero XU calls, zero HID opens, zero shell blocks, zero HID reports.
        assert_eq!(backend.xu_open_count(), 0);
        assert_eq!(backend.hid_open_count(), 0);
        assert_eq!(metrox.xu.xu_writes(), 0);
        assert_eq!(metrox.xu.shell_blocks(), 0);
        assert_eq!(metrox.xu.hid_reports(), 0);
        assert_eq!(pop4.xu.xu_writes(), 0);
        assert_eq!(pop4.xu.shell_blocks(), 0);
        assert_eq!(pop4.xu.hid_reports(), 0);
    }

    #[test]
    fn list_returns_empty_when_only_metrox_empty_or_unreadable_cameras_are_present() {
        let metrox = FakeCamera::metrox(r"\\?\usb#vid_2207&pid_110c&mi_00#1", None);
        let empty = FakeCamera { y16_sizes: Ok(vec![]), ..FakeCamera::metrox(r"\\?\usb#vid_2207&pid_110c&mi_00#2", None) };
        let unreadable = FakeCamera { y16_sizes: Err("access denied".into()), ..FakeCamera::pop4(r"\\?\usb#vid_2207&pid_110c&mi_00#3", None) };
        let backend = FakeBackend::new(vec![metrox, empty, unreadable]);

        assert!(list_pop4(&backend).unwrap().is_empty());
        assert_eq!(backend.xu_open_count(), 0);
        assert_eq!(backend.hid_open_count(), 0);
    }

    #[test]
    fn open_refuses_metrox_before_xu_or_hid_with_clear_error() {
        let metrox = FakeCamera::metrox(r"\\?\usb#vid_2207&pid_110c&mi_00#a", Some("M0000000000000001"));
        let backend = FakeBackend::new(vec![metrox.clone()]);

        let err = open_pop4(&backend, None).err().expect("MetroX must be refused");
        assert_eq!(
            err.to_string(),
            "This 2207:110C camera is not a Revopoint POP 4 (it offers 800x600 / 1600x1200 depth); ScanCraft's POP 4 driver will not send it commands"
        );
        assert_eq!(backend.calls(), vec![Call::Activate(metrox.depth_link.clone())]);
        assert_eq!(backend.xu_open_count(), 0, "XU must never be touched on MetroX");
        assert_eq!(backend.hid_open_count(), 0, "HID must never be opened on MetroX");
        assert_eq!(metrox.xu.xu_writes(), 0);
        assert_eq!(metrox.xu.shell_blocks(), 0);
        assert_eq!(metrox.xu.hid_reports(), 0);
    }

    #[test]
    fn open_cannot_be_bypassed_by_a_pop4_serial_handed_in_by_caller_or_project() {
        // Even if the caller passes an explicit serial that looks like a POP 4 serial (0E1B) and
        // matches the device's USB serial, Y16 identification still refuses it before XU/HID.
        let spoofed = FakeCamera::metrox(r"\\?\usb#vid_2207&pid_110c&mi_00#a", Some("D00000000B0S00E1B"));
        let backend = FakeBackend::new(vec![spoofed.clone()]);

        let err = open_pop4(&backend, Some("D00000000B0S00E1B")).err().expect("serial must not bypass identity check");
        assert!(err.to_string().contains("not a Revopoint POP 4"), "{err}");
        assert!(!err.to_string().contains("D00000000B0S00E1B"), "serial must never appear in error: {err}");
        assert_eq!(backend.xu_open_count(), 0);
        assert_eq!(backend.hid_open_count(), 0);
        assert_eq!(spoofed.xu.xu_writes(), 0);
        assert_eq!(spoofed.xu.shell_blocks(), 0);
        assert_eq!(spoofed.xu.hid_reports(), 0);
    }

    #[test]
    fn open_refuses_known_non_pop4_firmware_before_opening_hid() {
        for bad_fw in [METROX_FW, "v2.0.0"] {
            let cam = FakeCamera {
                firmware: Ok(bad_fw.to_string()),
                ..FakeCamera::pop4(r"\\?\usb#vid_2207&pid_110c&mi_00#a", Some("D00000000B0S00E1B"))
            };
            let backend = FakeBackend::new(vec![cam.clone()]);

            let err = open_pop4(&backend, None).err().unwrap_or_else(|| panic!("firmware {bad_fw:?} must be refused"));
            assert!(err.to_string().contains("not a Revopoint POP 4"), "{err}");
            assert_eq!(
                backend.calls(),
                vec![Call::Activate(cam.depth_link.clone()), Call::OpenXuReadFw(cam.depth_link.clone())],
                "only read-only MF + read-only XU 6 may run before refusal"
            );
            assert_eq!(backend.hid_open_count(), 0, "HID must never open on conflicting firmware");
            assert_eq!(cam.xu.xu_writes(), 0, "no XU writes on conflicting firmware");
            assert_eq!(cam.xu.shell_blocks(), 0, "no XU shell writes on conflicting firmware");
            assert_eq!(cam.xu.hid_reports(), 0, "no HID writes on conflicting firmware");
        }
    }

    #[test]
    fn open_accepts_pop4_with_future_empty_or_unreadable_firmware() {
        for fw in ["v6.1.0.20270101|v103.0.0.0101", "", "not-a-version"] {
            let pop4 = FakeCamera {
                firmware: Ok(fw.to_string()),
                ..FakeCamera::pop4(r"\\?\usb#vid_2207&pid_110c&mi_00#a", Some("D00000000B0S00E1B"))
            };
            let backend = FakeBackend::new(vec![pop4.clone()]);

            let opened = open_pop4(&backend, None).unwrap_or_else(|e| panic!("fw={fw:?} must be accepted: {e}"));
            assert_eq!(opened.firmware, fw);
            assert!(opened.hid.is_some());
            assert_eq!(
                backend.calls(),
                vec![
                    Call::Activate(pop4.depth_link.clone()),
                    Call::OpenXuReadFw(pop4.depth_link.clone()),
                    Call::OpenHid { composite: pop4.composite_id.clone(), sole_device: true },
                ],
                "order must still be: MF Y16 -> read-only XU 6 -> HID (fw={fw:?})"
            );
            assert_eq!(pop4.xu.xu_writes(), 0);
            assert_eq!(pop4.xu.shell_blocks(), 0);
            assert_eq!(pop4.xu.hid_reports(), 0);
        }
    }

    #[test]
    fn open_checks_y16_and_firmware_strictly_before_opening_hid_on_a_pop4() {
        let pop4 = FakeCamera::pop4(r"\\?\usb#vid_2207&pid_110c&mi_00#a", Some("D00000000B0S00E1B"));
        let backend = FakeBackend::new(vec![pop4.clone()]);

        let opened = open_pop4(&backend, None).unwrap();
        assert_eq!(opened.firmware, POP4_FW);
        assert!(opened.hid.is_some());
        assert_eq!(
            backend.calls(),
            vec![
                Call::Activate(pop4.depth_link.clone()),
                Call::OpenXuReadFw(pop4.depth_link.clone()),
                Call::OpenHid { composite: pop4.composite_id.clone(), sole_device: true },
            ],
            "order must be: MF Y16 -> read-only XU 6 -> HID"
        );
        // Opening itself wrote zero commands.
        assert_eq!(pop4.xu.xu_writes(), 0);
        assert_eq!(pop4.xu.shell_blocks(), 0);
        assert_eq!(pop4.xu.hid_reports(), 0);
    }

    #[test]
    fn open_refuses_empty_y16_camera_and_xu_error_without_opening_hid() {
        let empty = FakeCamera { y16_sizes: Ok(vec![]), ..FakeCamera::pop4(r"\\?\usb#vid_2207&pid_110c&mi_00#empty", None) };
        let backend = FakeBackend::new(vec![empty.clone()]);
        let err = open_pop4(&backend, None).err().expect("empty Y16 must be refused");
        assert!(err.to_string().contains("no Y16 depth formats"), "{err}");
        assert_eq!(backend.xu_open_count(), 0);
        assert_eq!(backend.hid_open_count(), 0);
        assert_eq!(empty.xu.xu_writes(), 0);
        assert_eq!(empty.xu.hid_reports(), 0);

        let broken_xu = FakeCamera { firmware: Err("no extension unit answered".into()), ..FakeCamera::pop4(r"\\?\usb#vid_2207&pid_110c&mi_00#xu", None) };
        let backend = FakeBackend::new(vec![broken_xu.clone()]);
        let err = open_pop4(&backend, None).err().expect("missing XU must fail");
        assert!(err.to_string().contains("no extension unit answered"), "{err}");
        assert_eq!(backend.hid_open_count(), 0, "HID must not open when XU read failed");
        assert_eq!(broken_xu.xu.xu_writes(), 0);
        assert_eq!(broken_xu.xu.hid_reports(), 0);
    }

    #[test]
    fn open_skips_metrox_and_opens_coattached_pop4_without_touching_metrox_xu_or_hid() {
        // MetroX sorts before POP 4 by symbolic link; open(None) skips MetroX and opens POP 4.
        let metrox = FakeCamera::metrox(r"\\?\usb#vid_2207&pid_110c&mi_00#0001", Some("M0000000000000001"));
        let pop4 = FakeCamera::pop4(r"\\?\usb#vid_2207&pid_110c&mi_00#0002", Some("D00000000B0S00E1B"));
        let backend = FakeBackend::new(vec![metrox.clone(), pop4.clone()]);

        let opened = open_pop4(&backend, None).unwrap();
        assert_eq!(opened.depth_link, pop4.depth_link);
        assert!(!opened.sole_device, "another 2207:110C camera is present");
        assert_eq!(
            backend.calls(),
            vec![
                Call::Activate(metrox.depth_link.clone()),
                Call::Activate(pop4.depth_link.clone()),
                Call::OpenXuReadFw(pop4.depth_link.clone()),
                Call::OpenHid { composite: pop4.composite_id.clone(), sole_device: false },
            ]
        );
        assert_eq!(metrox.xu.xu_writes(), 0);
        assert_eq!(metrox.xu.shell_blocks(), 0);
        assert_eq!(metrox.xu.hid_reports(), 0);
    }

    #[test]
    fn windows_usb_binding_and_usb_probe_are_wired_through_the_identity_guard() {
        let win = include_str!("windows.rs").replace("\r\n", "\n");
        let list_fn = &win[win.find("pub fn list(").expect("list in windows.rs")..];
        let list_fn = &list_fn[..list_fn.find("\n}\n").unwrap()];
        assert!(list_fn.contains("identify::list_pop4("), "windows::list must delegate to identify::list_pop4");

        let open_fn = &win[win.find("pub fn open(").expect("open in windows.rs")..];
        let open_fn = &open_fn[..open_fn.find("\n}\n").unwrap()];
        assert!(open_fn.contains("identify::open_pop4("), "windows::open must delegate to identify::open_pop4");

        assert!(
            !win.contains("pub fn open(composite:"),
            "HidCommands::open must not be pub, so callers cannot bypass windows::open"
        );

        let probe = include_str!("../../examples/usb_probe.rs").replace("\r\n", "\n");
        assert!(
            probe.contains("identify::classify("),
            "examples/usb_probe.rs must classify 2207:110C cameras before any XU write"
        );
    }
}
