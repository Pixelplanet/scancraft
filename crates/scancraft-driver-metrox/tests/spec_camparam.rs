//! Spec for `camparam`. The YAML here is made up (round numbers), not any device's calibration.
//! A real file is only read when `SCANCRAFT_METROX_CAMPARAM` points at one (kept outside git);
//! that test prints no values.

use scancraft_core::PinholeIntrinsics;
use scancraft_driver_metrox::camparam::*;

const SAMPLE: &str = r#"%YAML:1.0
---
deviceID: "TEST000000000001"
lastTime: "20260101000000"
width: "1600"
height: "1200"
cameraMatrixL: !!opencv-matrix
   rows: 3
   cols: 3
   dt: d
   data: [ 2.1000000000000000e+03, 0., 8.0000000000000000e+02, 0.,
       2.1000000000000000e+03, 6.5000000000000000e+02, 0., 0., 1. ]
distCoeffL: !!opencv-matrix
   rows: 5
   cols: 1
   dt: d
   data: [ -7.0e-02, 1.9e-01,
       -1.0e-04, -2.0e-04,
       -2.7e-01 ]
pL: !!opencv-matrix
   rows: 3
   cols: 4
   dt: d
   data: [ 2.0900000000000000e+03, 0., 7.9600000000000000e+02, 0., 0.,
       2.0920000000000000e+03, 1.1480000000000000e+03, 0., 0., 0., 1.,
       0. ]
pR: !!opencv-matrix
   rows: 3
   cols: 4
   dt: d
   data: [ 2.09e+03, 0., 7.96e+02, 0., 0., 2.09e+03, 1.82e+02,
       3.1e+05, 0., 0., 1., 0. ]
deviceID: "TEST000000000001"
"#;

#[test]
fn parses_pl_camera_matrix_size_and_device_id() {
    let c = CamParam::parse(SAMPLE).expect("parses");
    assert_eq!((c.width, c.height), (1600, 1200));
    assert_eq!(c.p_left, [2090.0, 0.0, 796.0, 0.0, 0.0, 2092.0, 1148.0, 0.0, 0.0, 0.0, 1.0, 0.0]);
    assert_eq!(c.camera_matrix_left, Some([2100.0, 0.0, 800.0, 0.0, 2100.0, 650.0, 0.0, 0.0, 1.0]));
    assert_eq!(c.device_id.as_deref(), Some("TEST000000000001"));
}

#[test]
fn depth_intrinsics_come_from_pl_not_the_raw_camera() {
    let c = CamParam::parse(SAMPLE).unwrap();
    assert_eq!(c.depth_intrinsics(1600, 1200), PinholeIntrinsics { fx: 2090.0, fy: 2092.0, cx: 796.0, cy: 1148.0 });
    // 800x600 (mode 1) is exactly half
    assert_eq!(c.depth_intrinsics(800, 600), PinholeIntrinsics { fx: 1045.0, fy: 1046.0, cx: 398.0, cy: 574.0 });
}

#[test]
fn missing_pl_is_an_error_with_no_fallback_to_the_raw_camera() {
    let without: String = {
        let start = SAMPLE.find("pL:").unwrap();
        let end = SAMPLE.find("pR:").unwrap();
        format!("{}{}", &SAMPLE[..start], &SAMPLE[end..])
    };
    assert_eq!(CamParam::parse(&without), Err(CamParamError::Missing("pL")));
}

#[test]
fn malformed_pl_is_reported() {
    let short = SAMPLE.replace("1.1480000000000000e+03, 0., 0., 0., 1.,\n       0. ]", "1.148e+03 ]");
    assert!(matches!(CamParam::parse(&short), Err(CamParamError::Malformed { name: "pL", .. })));
    let nan = SAMPLE.replace("7.9600000000000000e+02", "abc");
    assert!(matches!(CamParam::parse(&nan), Err(CamParamError::Malformed { name: "pL", .. })));
}

/// One-matrix file with the given rows / cols / data tokens, for the malformed cases.
fn pl_with(rows: &str, cols: &str, data: &str) -> String {
    format!("%YAML:1.0\n---\npL: !!opencv-matrix\n   rows: {rows}\n   cols: {cols}\n   dt: d\n   data: [ {data} ]\n")
}

#[test]
fn bad_tokens_and_value_counts_are_malformed_not_silently_fixed() {
    const TAIL: &str = "1.1480000000000000e+03, 0., 0., 0., 1.,\n       0. ]";
    // a non-numeric token next to enough values to still fill the matrix: previously skipped
    let bad_token = SAMPLE.replace(TAIL, "1.1480000000000000e+03, 0., 0., 0., 1.,\n       0., abc ]");
    assert!(matches!(CamParam::parse(&bad_token), Err(CamParamError::Malformed { name: "pL", .. })));
    // a non-finite token (Rust parses "nan"): previously truncated away with the extra value
    let not_finite = SAMPLE.replace(TAIL, "1.1480000000000000e+03, 0., 0., 0., 1.,\n       0., nan ]");
    assert!(matches!(CamParam::parse(&not_finite), Err(CamParamError::Malformed { name: "pL", .. })));
    // extra values: previously truncated to the first 12
    let extra = SAMPLE.replace(TAIL, "1.1480000000000000e+03, 0., 0., 0., 1.,\n       0., 5. ]");
    assert!(matches!(CamParam::parse(&extra), Err(CamParamError::Malformed { name: "pL", .. })));
    // rows * cols overflowing u32 (4 * 1073741827 wraps to 12): previously accepted in release
    let overflow = pl_with("4", "1073741827", "1., 2., 3., 4., 5., 6., 7., 8., 9., 10., 11., 12.");
    assert!(matches!(CamParam::parse(&overflow), Err(CamParamError::Malformed { name: "pL", .. })));
    // a rows / cols value that is not a number
    let bad_rows = pl_with("three", "4", "1., 2., 3., 4., 5., 6., 7., 8., 9., 10., 11., 12.");
    assert!(matches!(CamParam::parse(&bad_rows), Err(CamParamError::Malformed { name: "pL", .. })));
}

#[test]
fn zero_or_unreadable_sizes_are_malformed() {
    // width 0 would divide by zero in depth_intrinsics; a non-numeric size was silently defaulted
    for (from, to) in [
        ("width: \"1600\"", "width: \"0\""),
        ("width: \"1600\"", "width: \"abc\""),
        ("height: \"1200\"", "height: \"0\""),
        ("height: \"1200\"", "height: \"x\""),
    ] {
        let bad = SAMPLE.replace(from, to);
        assert!(matches!(CamParam::parse(&bad), Err(CamParamError::Malformed { .. })), "{from} -> {to}");
    }
}

#[test]
fn redaction_empties_the_device_id_and_blanks_the_serial() {
    let parsed = CamParam::parse(SAMPLE).unwrap();
    let out = redact_serial(SAMPLE.as_bytes(), Some("TEST000000000001"));
    let text = String::from_utf8(out).unwrap();
    assert!(!text.contains("TEST000000000001"), "the serial must not survive");
    assert_eq!(text.matches("deviceID: \"\"").count(), 2, "both deviceID lines are emptied");
    // the calibration values are untouched and the file still parses
    assert_eq!(CamParam::parse(&text).unwrap().p_left, parsed.p_left);
    // without a serial string, the deviceID lines are still emptied
    let text2 = String::from_utf8(redact_serial(SAMPLE.as_bytes(), None)).unwrap();
    assert!(!text2.contains("TEST000000000001"));
    // a file without a deviceID comes back unchanged, and CRLF endings survive
    let no_id = SAMPLE.replace("deviceID: \"TEST000000000001\"\n", "");
    assert_eq!(redact_serial(no_id.as_bytes(), None), no_id.as_bytes());
    let crlf = SAMPLE.replace('\n', "\r\n");
    let red = String::from_utf8(redact_serial(crlf.as_bytes(), None)).unwrap();
    assert!(red.contains("deviceID: \"\"\r\n"));
    assert_eq!(CamParam::parse(&red).unwrap().p_left, parsed.p_left);
}

#[test]
fn redaction_catches_device_id_where_the_line_pass_cannot_see_it() {
    // Review follow-up: the line-based emptying needs valid UTF-8 and a key at the line start;
    // without the byte-scan catch-all a deviceID differing from the USB serial survived in
    // flow-style YAML and in non-UTF-8 files (only the exact serial string was zeroed there).
    let contains = |hay: &[u8], needle: &[u8]| hay.windows(needle.len()).any(|w| w == needle);

    // Flow-style YAML on one line; the deviceID differs from the USB serial.
    let flow = b"%YAML:1.0\n--- {deviceID: \"FLOW-ID-001\", width: \"1600\"}\n";
    let out = redact_serial(flow, Some("USB-SERIAL-9"));
    assert!(!contains(&out, b"FLOW-ID-001"), "the flow-style deviceID must not survive");
    assert!(contains(&out, b"width: \"1600\""), "the neighbouring keys are untouched");

    // Not valid UTF-8 (a binary byte at the end); the deviceID differs from the USB serial,
    // which does not even appear in the file.
    let mut binary = b"%YAML:1.0\n---\ndeviceID: \"BINARY-ID-7\"\nwidth: \"1600\"\n# ".to_vec();
    binary.push(0xff);
    binary.push(b'\n');
    let out = redact_serial(&binary, Some("USB-SERIAL-9"));
    assert!(!contains(&out, b"BINARY-ID-7"), "the deviceID must not survive in a non-UTF-8 file");
    assert!(contains(&out, b"width: \"1600\""), "the calibration values are untouched");

    // A `deviceID:` inside another key's quoted value is not a key position and is left alone,
    // while the real deviceID line is still emptied by the line pass.
    let quoted = b"%YAML:1.0\n---\nlastTime: \"see deviceID: not-a-key\"\ndeviceID: \"REAL-ID-01\"\n";
    let text = String::from_utf8(redact_serial(quoted, None)).unwrap();
    assert!(text.contains("not-a-key"), "a deviceID: inside a quoted value is not treated as a key: {text}");
    assert!(!text.contains("REAL-ID-01"), "the real deviceID line is still emptied: {text}");
    assert!(text.contains("deviceID: \"\""), "the well-formed line keeps the line-pass form: {text}");
}

#[test]
fn redaction_catches_quoted_keys_list_items_cr_line_ends_and_next_line_values() {
    // Second review follow-up: forms the first catch-all still missed. In each the deviceID
    // differs from the USB serial, so only the deviceID rule can blank it.
    let contains = |hay: &[u8], needle: &[u8]| hay.windows(needle.len()).any(|w| w == needle);
    let cases: [(&str, &[u8]); 6] = [
        ("double-quoted key", b"%YAML:1.0\n---\n{\"deviceID\": \"QK-ID-0001\", width: 1600}\n"),
        ("single-quoted key and value", b"%YAML:1.0\n---\n'deviceID': 'QK-ID-0001'\nwidth: 1600\n"),
        ("list item", b"%YAML:1.0\n---\nitems:\n  - deviceID: QK-ID-0001\n  - width: 1600\n"),
        ("old-Mac CR line ends", b"%YAML:1.0\r---\rdeviceID: \"QK-ID-0001\"\rwidth: 1600\r"),
        ("value on the next line", b"%YAML:1.0\n---\ndeviceID:\n   \"QK-ID-0001\"\nwidth: 1600\n"),
        ("bare value on the next line, CRLF", b"%YAML:1.0\r\n---\r\ndeviceID:\r\n  QK-ID-0001\r\nwidth: 1600\r\n"),
    ];
    for (name, input) in cases {
        let out = redact_serial(input, Some("USB-SERIAL-9"));
        assert!(!contains(&out, b"QK-ID-0001"), "{name}: the deviceID must not survive: {:?}", String::from_utf8_lossy(&out));
        assert!(contains(&out, b"1600"), "{name}: the calibration values are untouched");
    }
}

#[test]
fn debug_output_never_contains_the_device_serial() {
    // Review follow-up: CamParam holds the real deviceID in memory; its Debug must not print
    // it, so a {:?} in a log or a failing assert cannot leak the serial.
    let c = CamParam::parse(SAMPLE).unwrap();
    let dbg = format!("{c:?}");
    assert!(!dbg.contains("TEST000000000001"), "the serial must not reach Debug output: {dbg}");
    assert!(dbg.contains("<redacted>"), "Debug shows the field is present but redacted: {dbg}");
}

#[test]
fn unquoted_and_missing_sizes() {
    let unquoted = SAMPLE.replace("width: \"1600\"", "width: 1600").replace("height: \"1200\"", "height: 1200");
    let c = CamParam::parse(&unquoted).unwrap();
    assert_eq!((c.width, c.height), (1600, 1200));
    let none = SAMPLE.replace("width: \"1600\"\n", "").replace("height: \"1200\"\n", "");
    let c = CamParam::parse(&none).unwrap();
    assert_eq!((c.width, c.height), (DEFAULT_WIDTH, DEFAULT_HEIGHT));
    let other = SAMPLE.replace("width: \"1600\"", "width: \"800\"").replace("height: \"1200\"", "height: \"600\"");
    let c = CamParam::parse(&other).unwrap();
    assert_eq!(c.depth_intrinsics(1600, 1200).fx, 4180.0);
}

#[test]
fn windows_line_endings_and_no_camera_matrix() {
    let crlf = SAMPLE.replace('\n', "\r\n");
    assert_eq!(CamParam::parse(&crlf).unwrap().p_left[6], 1148.0);
    let start = SAMPLE.find("cameraMatrixL:").unwrap();
    let end = SAMPLE.find("distCoeffL:").unwrap();
    let no_k = format!("{}{}", &SAMPLE[..start], &SAMPLE[end..]);
    let c = CamParam::parse(&no_k).unwrap();
    assert_eq!(c.camera_matrix_left, None);
    assert_eq!(c.p_left[0], 2090.0);
}

/// A real device file (outside the repository). Checks plausibility only and prints nothing.
#[test]
fn a_real_camparam_parses_when_provided() {
    let Ok(path) = std::env::var("SCANCRAFT_METROX_CAMPARAM") else {
        eprintln!("SCANCRAFT_METROX_CAMPARAM not set: skipped");
        return;
    };
    let text = std::fs::read_to_string(path).expect("readable");
    let c = CamParam::parse(&text).expect("a device camparam parses");
    let k = c.depth_intrinsics(800, 600);
    assert!(k.fx > 500.0 && k.fx < 2000.0, "fx at 800x600 implausible");
    assert!((k.fx - k.fy).abs() < 1.0, "rectified projection has fx == fy");
    assert!(k.cx > 0.0 && k.cx < 800.0);
    let raw = c.camera_matrix_left.expect("devices carry cameraMatrixL");
    assert!((raw[5] / 2.0 - k.cy as f64).abs() > 1.0, "depth uses pL, not cameraMatrixL");
}
