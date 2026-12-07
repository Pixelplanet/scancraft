//! Shell commands as HID output reports: Revo Scan's route for a POP 4 over USB
//! (`docs/protocol/captures/2026-12-07-usb-hid-commands.md`).
//!
//! Revo's `CameraDevice::executeCommand` (3DCamera.dll 0x1813394e0) asks
//! `isSupportHidPropertySetGet` whether the camera takes commands over HID. For a POP 4 (camera
//! type 0x20) it does, and every short shell command, `echo s … > /dev/rk_preisp` included, goes
//! to the HID interface (`MI_04`, interrupt OUT `0x01`) as one `TRANS_CMD` report through hidapi's
//! `hid_write`; extension-unit selector 7 is used only for cameras without HID support. Revo's own
//! log of a USB session (2026-12-05) has 963 HID commands and no selector-7 command.
//!
//! The report (`hidExecuteCommandImpl`, 0x181340cc0):
//!
//! | Offset | Bytes | Content |
//! | --- | --- | --- |
//! | 0 | 1 | report id 0 |
//! | 1 | 4 | magic `5A 5A 5A 5A` |
//! | 5 | 4 | u32 LE `0x10000101`: `TRANS_CMD` (0x101) with "no response" (0x10000000) |
//! | 9 | 32 | not written by Revo (uninitialised stack there); zeros here |
//! | 0x29 | 4 | u32 LE length of the command plus its NUL |
//! | 0x2d | n+1 | the command, NUL-terminated |
//!
//! padded with zeros to the interface's output report length (hidapi pads inside `hid_write`).
//! With the "no response" flag the device sends no answer and Revo reads none: whether a command
//! ran is only seen from its effect (a file it wrote, the DSP log).

use std::io;

/// The magic at bytes 1-4.
const MAGIC: [u8; 4] = [0x5A; 4];
/// `TRANS_CMD` (0x101) with the "no response" flag (0x10000000), as Revo sets it for camera types
/// 0x16-0x26 and 0x28-0x2a (the POP 4 is 0x20).
const TRANS_CMD_NO_RESPONSE: u32 = 0x1000_0101;
/// Offset of the command text (and size of the header before it, report id included).
pub const HEADER: usize = 0x2D;
/// Longest command sent as one report. Revo's `executeCommand` sends only commands of up to 60
/// characters over HID (`cmp rax,3Ch; jbe` at 0x18133950a; longer ones go through a script); the
/// 0x1e5-byte `memcpy` in `hidExecuteCommandImpl` is a fixed copy size, not a limit. A longer
/// report has never reached the device, so none is sent.
pub const MAX_COMMAND: usize = 0x3C;

/// Builds one `TRANS_CMD` output report for `cmd`, `report_len` bytes long (the HID interface's
/// output report length, report id byte included).
pub fn trans_cmd_report(cmd: &str, report_len: usize) -> io::Result<Vec<u8>> {
    if cmd.is_empty() || cmd.contains('\0') || !cmd.is_ascii() {
        return Err(io::Error::new(io::ErrorKind::InvalidInput, "an HID command is non-empty ASCII without NUL"));
    }
    let needed = HEADER + cmd.len() + 1;
    if cmd.len() > MAX_COMMAND || needed > report_len {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            format!("command of {} bytes does not fit one HID report of {report_len} bytes", cmd.len()),
        ));
    }
    let mut report = vec![0u8; report_len];
    report[1..5].copy_from_slice(&MAGIC);
    report[5..9].copy_from_slice(&TRANS_CMD_NO_RESPONSE.to_le_bytes());
    report[0x29..0x2D].copy_from_slice(&((cmd.len() + 1) as u32).to_le_bytes());
    report[HEADER..HEADER + cmd.len()].copy_from_slice(cmd.as_bytes());
    Ok(report)
}

/// The command a report carries, if it is a well-formed `TRANS_CMD` report (for fakes and tests).
#[cfg(test)]
pub fn parse_trans_cmd(report: &[u8]) -> Option<String> {
    if report.len() < HEADER + 1 || report[0] != 0 || report[1..5] != MAGIC || report[5..9] != TRANS_CMD_NO_RESPONSE.to_le_bytes() {
        return None;
    }
    let n = u32::from_le_bytes(report[0x29..0x2D].try_into().ok()?) as usize;
    let text = report.get(HEADER..HEADER + n)?;
    let (last, cmd) = text.split_last()?;
    (*last == 0 && !cmd.contains(&0)).then(|| String::from_utf8_lossy(cmd).into_owned())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_report_has_revos_layout() {
        let r = trans_cmd_report("echo s 0x910 33000 > /dev/rk_preisp", 512).unwrap();
        assert_eq!(r.len(), 512);
        assert_eq!(r[0], 0, "report id");
        assert_eq!(&r[1..9], &[0x5A, 0x5A, 0x5A, 0x5A, 0x01, 0x01, 0x00, 0x10]);
        assert!(r[9..0x29].iter().all(|&b| b == 0));
        assert_eq!(u32::from_le_bytes(r[0x29..0x2D].try_into().unwrap()), 36);
        assert_eq!(&r[0x2D..0x2D + 35], b"echo s 0x910 33000 > /dev/rk_preisp");
        assert!(r[0x2D + 35..].iter().all(|&b| b == 0), "NUL and zero padding");
        assert_eq!(parse_trans_cmd(&r).as_deref(), Some("echo s 0x910 33000 > /dev/rk_preisp"));
    }

    #[test]
    fn a_command_that_does_not_fit_is_refused() {
        assert!(trans_cmd_report("x", HEADER + 1).is_err(), "no room for the NUL");
        assert!(trans_cmd_report("x", HEADER + 2).is_ok());
        assert!(trans_cmd_report(&"x".repeat(61), 4096).is_err(), "Revo sends at most 60 characters");
        assert!(trans_cmd_report(&"x".repeat(60), 4096).is_ok());
        assert!(trans_cmd_report("", 512).is_err());
        assert!(trans_cmd_report("a\0b", 512).is_err());
        assert!(trans_cmd_report("é", 512).is_err());
    }
}
