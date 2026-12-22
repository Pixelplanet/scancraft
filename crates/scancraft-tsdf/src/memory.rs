use serde::{Deserialize, Serialize};

/// Physical memory of this computer, if the system tells.
#[cfg(windows)]
pub fn total_ram_bytes() -> Option<u64> {
    use windows_sys::Win32::System::SystemInformation::{GlobalMemoryStatusEx, MEMORYSTATUSEX};
    // SAFETY: a plain-data struct with its size set, filled by the system.
    unsafe {
        let mut s: MEMORYSTATUSEX = std::mem::zeroed();
        s.dwLength = std::mem::size_of::<MEMORYSTATUSEX>() as u32;
        (GlobalMemoryStatusEx(&mut s) != 0 && s.ullTotalPhys > 0).then_some(s.ullTotalPhys)
    }
}

/// Physical memory of this computer, if the system tells.
#[cfg(not(windows))]
pub fn total_ram_bytes() -> Option<u64> {
    parse_meminfo(&std::fs::read_to_string("/proc/meminfo").ok()?)
}

#[cfg(any(not(windows), test))]
fn parse_meminfo(text: &str) -> Option<u64> {
    let line = text.lines().find_map(|l| l.strip_prefix("MemTotal:"))?;
    let kb: u64 = line.trim().strip_suffix("kB")?.trim().parse().ok()?;
    kb.checked_mul(1024).filter(|&b| b > 0)
}

/// Expected memory of one fusion run at its worst moment, bytes.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct PeakEstimate {
    /// Voxels and their keys.
    pub slots: u64,
    /// The two resolved brick layers the mesher needs at a time.
    pub resolve: u64,
    /// Prepared frames kept in RAM.
    pub spool: u64,
    /// Copies read back from a GPU (0 on the CPU).
    pub readback: u64,
    /// The mesh and the mesher's working lists, as far as they come on top of `resolve`.
    pub mesh: u64,
}

impl PeakEstimate {
    pub fn total(&self) -> u64 {
        self.slots + self.resolve + self.spool + self.readback + self.mesh
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ram_size_is_read() {
        let ram = total_ram_bytes().expect("RAM size");
        assert!((1u64 << 30..1 << 46).contains(&ram), "{ram}");
        assert_eq!(parse_meminfo("MemTotal:       16316412 kB\nMemFree: 1 kB\n"), Some(16316412 * 1024));
        assert_eq!(parse_meminfo("MemFree: 1 kB\n"), None);
    }
}
