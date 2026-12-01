//! Read-only probe of a POP 4 connected by USB (phase 0 of docs/architecture/usb-transport.md).
//!
//! Does not start any stream and writes no register. It:
//! 1. lists the scanner's cameras (Media Foundation, VID 2207 / PID 110C) and every media type
//!    each one offers;
//! 2. finds the UVC extension unit on the depth camera (KS topology node + property set
//!    `C2211A6D-787E-3C4A-AC06-7E434B676F9A`, as published by All3DScan) and reads the firmware
//!    string (selector 6);
//! 3. reads files through the extension unit's read-only file channel (SET selector 1 =
//!    `[0x01, path, NUL]` opens, GET selector 2 = `[len LE32, data]` until `len == 0`, SET
//!    selector 1 with zeros closes) and saves them under `--out` (default: a folder in the temp
//!    directory, never the repository). `camparam.yaml` is parsed as the Wi-Fi driver would.
//!
//! Selectors 4 and 5 are never written (a SET on them dropped the device in All3DScan's tests).
//!
//! Usage: `cargo run -p scancraft-driver-revopoint --example usb_probe -- [--out DIR]
//!         [--compare DIR] [--no-files] [--extra /proc/version,...]`
//! `--compare DIR` compares every read file with `DIR/<file name>` (e.g. a pass's calibration
//! folder or a Wi-Fi download); the calibration files contain the serial, so a redacted copy
//! differs exactly there.

#[cfg(not(windows))]
fn main() {
    eprintln!("usb_probe uses Media Foundation and runs on Windows only");
}

#[cfg(windows)]
fn main() {
    if let Err(e) = probe::run() {
        eprintln!("usb_probe: {e}");
        std::process::exit(1);
    }
}

#[cfg(windows)]
mod probe {
    use scancraft_driver_revopoint::scanner_lock::ScannerLock;
    use scancraft_driver_revopoint::StereoCalibration;
    use std::path::{Path, PathBuf};
    use windows::core::{Interface, GUID, PWSTR};
    use windows::Win32::Media::KernelStreaming::{
        IKsControl, IKsTopologyInfo, KSIDENTIFIER, KSIDENTIFIER_0, KSIDENTIFIER_0_0, KSNODETYPE_DEV_SPECIFIC, KSPROPERTY_TYPE_GET,
        KSPROPERTY_TYPE_SET, KSPROPERTY_TYPE_TOPOLOGY, KSP_NODE,
    };
    use windows::Win32::Media::MediaFoundation::*;
    use windows::Win32::System::Com::{CoInitializeEx, CoTaskMemFree, COINIT_MULTITHREADED};

    type Res<T> = Result<T, Box<dyn std::error::Error>>;

    const VID_PID: &str = "vid_2207&pid_110c";
    /// Extension unit property set as printed by Linux `lsusb`, and the same bytes read as a
    /// GUID with the first three fields byte-swapped, in case the published form was the raw one.
    const XU_SETS: [GUID; 2] =
        [GUID::from_u128(0xC2211A6D_787E_3C4A_AC06_7E434B676F9A), GUID::from_u128(0x6D1A21C2_7E78_4A3C_AC06_7E434B676F9A)];
    const SEL_FILE_OPEN: u32 = 1;
    const SEL_FILE_READ: u32 = 2;
    const SEL_FIRMWARE: u32 = 6;
    const BLOCK: usize = 60;
    const MAX_FILE: usize = 64 << 20;

    const CALIBRATION: [&str; 12] = [
        "/data/camparam/camparam.yaml",
        "/data/camparam/mapparamL.bin",
        "/data/camparam/mapparamR.bin",
        "/data/camparam/Pl.bin",
        "/data/camparam/Prgb.bin",
        "/data/camparam/Distort.bin",
        "/data/camparam/LC_RT.bin",
        "/data/camparam/metroExtra.bin",
        "/data/camparam_blue/camparam.yaml",
        "/data/camparam_blue/mapparamL.bin",
        "/data/camparam_blue/mapparamR.bin",
        "/data/camparam_blue/metroExtra.bin",
    ];
    /// Read only: what the device kernel offers (USB gadget functions, section 4 of the plan).
    const SYSTEM: [&str; 4] = ["/proc/version", "/proc/modules", "/proc/config.gz", "/proc/cmdline"];

    struct Camera {
        name: String,
        link: String,
        activate: IMFActivate,
    }

    struct Xu {
        ctl: IKsControl,
        node: u32,
        set: GUID,
    }

    pub fn run() -> Res<()> {
        let args: Vec<String> = std::env::args().skip(1).collect();
        let arg = |k: &str| args.iter().position(|a| a == k).and_then(|i| args.get(i + 1)).cloned();
        let out = arg("--out").map(PathBuf::from).unwrap_or_else(|| std::env::temp_dir().join("scancraft-usb-probe"));
        let compare = arg("--compare").map(PathBuf::from);
        let no_files = args.iter().any(|a| a == "--no-files");
        let extra: Vec<String> = arg("--extra").map(|s| s.split(',').map(str::to_string).collect()).unwrap_or_default();

        let _lock = ScannerLock::try_acquire("usb_probe").map_err(|holder| format!("scanner lock held: {holder}"))?;

        unsafe {
            CoInitializeEx(None, COINIT_MULTITHREADED).ok()?;
            MFStartup(MF_VERSION, MFSTARTUP_FULL)?;
        }
        let cameras = find_cameras()?;
        if cameras.is_empty() {
            return Err("no camera with VID 2207 / PID 110C (is the scanner plugged in and powered?)".into());
        }

        let mut depth: Option<IMFMediaSource> = None;
        for cam in &cameras {
            println!("\n== {}  ({})", cam.name, cam.link);
            let source: IMFMediaSource = unsafe { cam.activate.ActivateObject()? };
            list_media_types(&source)?;
            if cam.link.contains("&mi_00") || cam.name.contains("Depth") {
                depth = Some(source);
            } else {
                unsafe {
                    let _ = source.Shutdown();
                }
            }
        }
        let source = depth.ok_or("the depth camera (interface 0) was not found")?;

        let result = (|| -> Res<()> {
            let xu = find_xu(&source)?;
            println!("\n== Extension unit: KS node {}, property set {:?}", xu.node, xu.set);
            match xu.get(SEL_FIRMWARE) {
                Ok(b) => println!("firmware (selector 6): {:?}", String::from_utf8_lossy(&b).trim_end_matches('\0')),
                Err(e) => println!("firmware (selector 6): {e}"),
            }
            for sel in 1..=14u32 {
                if sel == 4 || sel == 5 {
                    continue; // never touched, not even read
                }
                match xu.len(sel) {
                    Ok(n) => println!("selector {sel:2}: {n} bytes"),
                    Err(e) => println!("selector {sel:2}: {e}"),
                }
            }
            if no_files {
                return Ok(());
            }
            std::fs::create_dir_all(&out)?;
            println!("\n== Files (saved to {})", out.display());
            for path in CALIBRATION.iter().chain(SYSTEM.iter()).map(|s| s.to_string()).chain(extra.iter().cloned()) {
                let t0 = std::time::Instant::now();
                match xu.read_file(&path) {
                    Ok(bytes) if bytes.is_empty() => println!("{path}: empty or missing"),
                    Ok(bytes) => {
                        let name = file_name(&path);
                        std::fs::write(out.join(&name), &bytes)?;
                        let mut line = format!("{path}: {} bytes in {} ms", bytes.len(), t0.elapsed().as_millis());
                        if let Some(dir) = &compare {
                            line += &compare_with(&dir.join(&name), &bytes);
                        }
                        println!("{line}");
                        if path == "/data/camparam/camparam.yaml" {
                            check_yaml(&bytes);
                        }
                    }
                    Err(e) => println!("{path}: {e}"),
                }
            }
            Ok(())
        })();
        unsafe {
            let _ = source.Shutdown();
            let _ = MFShutdown();
        }
        result
    }

    fn file_name(path: &str) -> String {
        // camparam/x and camparam_blue/x stay apart; /proc/x -> proc_x.
        let p = path.trim_start_matches('/').trim_start_matches("data/");
        p.replace('/', "_")
    }

    fn compare_with(other: &Path, bytes: &[u8]) -> String {
        let Ok(theirs) = std::fs::read(other) else { return format!(" | compare: {} not found", other.display()) };
        if theirs == bytes {
            return " | identical".into();
        }
        let first = bytes.iter().zip(&theirs).position(|(a, b)| a != b).unwrap_or(bytes.len().min(theirs.len()));
        let differing = bytes.iter().zip(&theirs).filter(|(a, b)| a != b).count();
        format!(" | DIFFERS: sizes {} vs {}, first difference at byte {first}, {differing} bytes differ", bytes.len(), theirs.len())
    }

    fn check_yaml(bytes: &[u8]) {
        let text = String::from_utf8_lossy(bytes);
        match StereoCalibration::parse(&text) {
            Some(cal) => println!(
                "  parsed like the Wi-Fi download: baseline {:.3} mm, depth fx at 640x512 {:.2}",
                cal.baseline_mm(),
                cal.depth_intrinsics(640, 512).fx
            ),
            None => println!("  NOT parseable as camparam.yaml (pL/pR missing)"),
        }
    }

    fn find_cameras() -> Res<Vec<Camera>> {
        unsafe {
            let mut attrs: Option<IMFAttributes> = None;
            MFCreateAttributes(&mut attrs, 1)?;
            let attrs = attrs.ok_or("MFCreateAttributes returned nothing")?;
            attrs.SetGUID(&MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE, &MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_GUID)?;
            let mut list: *mut Option<IMFActivate> = std::ptr::null_mut();
            let mut count = 0u32;
            MFEnumDeviceSources(&attrs, &mut list, &mut count)?;
            let mut cams = Vec::new();
            for i in 0..count as usize {
                let Some(activate) = (*list.add(i)).take() else { continue };
                let link = string_attr(&activate, &MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_SYMBOLIC_LINK).unwrap_or_default();
                if link.to_ascii_lowercase().contains(VID_PID) {
                    let name = string_attr(&activate, &MF_DEVSOURCE_ATTRIBUTE_FRIENDLY_NAME).unwrap_or_default();
                    cams.push(Camera { name, link: link.to_ascii_lowercase(), activate });
                }
            }
            CoTaskMemFree(Some(list as *const _));
            cams.sort_by(|a, b| a.link.cmp(&b.link));
            Ok(cams)
        }
    }

    unsafe fn string_attr(a: &IMFActivate, key: &GUID) -> Option<String> {
        let mut p = PWSTR::null();
        let mut n = 0u32;
        a.GetAllocatedString(key, &mut p, &mut n).ok()?;
        let s = p.to_string().ok();
        CoTaskMemFree(Some(p.0 as *const _));
        s
    }

    fn list_media_types(source: &IMFMediaSource) -> Res<()> {
        unsafe {
            let pd = source.CreatePresentationDescriptor()?;
            let streams = pd.GetStreamDescriptorCount()?;
            for s in 0..streams {
                let mut selected = windows::core::BOOL(0);
                let mut sd: Option<IMFStreamDescriptor> = None;
                pd.GetStreamDescriptorByIndex(s, &mut selected, &mut sd)?;
                let handler = sd.ok_or("no stream descriptor")?.GetMediaTypeHandler()?;
                let n = handler.GetMediaTypeCount()?;
                println!("stream {s}: {n} media types");
                for i in 0..n {
                    let mt = handler.GetMediaTypeByIndex(i)?;
                    let sub = mt.GetGUID(&MF_MT_SUBTYPE).map(fourcc).unwrap_or_else(|_| "?".into());
                    let (w, h) = mt.GetUINT64(&MF_MT_FRAME_SIZE).map(|v| ((v >> 32) as u32, v as u32)).unwrap_or((0, 0));
                    let fps = mt
                        .GetUINT64(&MF_MT_FRAME_RATE)
                        .map(|v| {
                            let (num, den) = ((v >> 32) as f64, (v as u32).max(1) as f64);
                            format!("{:.2}", num / den)
                        })
                        .unwrap_or_else(|_| "?".into());
                    println!("  [{i:2}] {sub:<6} {w}x{h} @ {fps} fps");
                }
            }
        }
        Ok(())
    }

    /// Media subtypes are FOURCC GUIDs (`XXXXXXXX-0000-0010-8000-00AA00389B71`); others by value.
    fn fourcc(g: GUID) -> String {
        if g.data2 == 0 && g.data3 == 0x0010 && g.data4 == [0x80, 0, 0, 0xAA, 0, 0x38, 0x9B, 0x71] {
            let b = g.data1.to_le_bytes();
            // Trailing spaces are part of some codes ("Y16 ").
            if b.iter().all(|c| c.is_ascii_graphic() || *c == b' ') {
                return String::from_utf8_lossy(&b).trim_end().to_string();
            }
            return format!("0x{:x}", g.data1);
        }
        format!("{g:?}")
    }

    fn find_xu(source: &IMFMediaSource) -> Res<Xu> {
        let ctl: IKsControl = source.cast().map_err(|e| format!("media source has no IKsControl: {e}"))?;
        let topo: IKsTopologyInfo = source.cast().map_err(|e| format!("media source has no IKsTopologyInfo: {e}"))?;
        let nodes = unsafe { topo.NumNodes()? };
        let mut tried = Vec::new();
        for node in 0..nodes {
            let kind = unsafe { topo.get_NodeType(node)? };
            if kind != KSNODETYPE_DEV_SPECIFIC {
                continue;
            }
            for set in XU_SETS {
                let xu = Xu { ctl: ctl.clone(), node, set };
                match xu.len(SEL_FIRMWARE) {
                    Ok(_) => return Ok(xu),
                    Err(e) => tried.push(format!("node {node} set {set:?}: {e}")),
                }
            }
        }
        Err(format!("no extension unit answered among {nodes} KS nodes; tried: {}", tried.join("; ")).into())
    }

    impl Xu {
        fn prop(&self, selector: u32, flags: u32) -> KSP_NODE {
            KSP_NODE {
                Property: KSIDENTIFIER {
                    Anonymous: KSIDENTIFIER_0 { Anonymous: KSIDENTIFIER_0_0 { Set: self.set, Id: selector, Flags: flags | KSPROPERTY_TYPE_TOPOLOGY } },
                },
                NodeId: self.node,
                Reserved: 0,
            }
        }

        /// Size of a control: a GET with no buffer answers "more data" with the size.
        fn len(&self, selector: u32) -> Res<usize> {
            let p = self.prop(selector, KSPROPERTY_TYPE_GET);
            let mut returned = 0u32;
            let r = unsafe {
                self.ctl.KsProperty(&p.Property, std::mem::size_of::<KSP_NODE>() as u32, std::ptr::null_mut(), 0, &mut returned)
            };
            match r {
                _ if returned > 0 => Ok(returned as usize),
                Ok(()) => Err("size query returned 0 bytes".into()),
                Err(e) => Err(format!("{:#010x} {}", e.code().0, e.message()).into()),
            }
        }

        fn get(&self, selector: u32) -> Res<Vec<u8>> {
            let n = self.len(selector)?;
            self.get_n(selector, n)
        }

        fn get_n(&self, selector: u32, n: usize) -> Res<Vec<u8>> {
            let p = self.prop(selector, KSPROPERTY_TYPE_GET);
            let mut buf = vec![0u8; n];
            let mut returned = 0u32;
            unsafe {
                self.ctl.KsProperty(
                    &p.Property,
                    std::mem::size_of::<KSP_NODE>() as u32,
                    buf.as_mut_ptr().cast(),
                    n as u32,
                    &mut returned,
                )?;
            }
            buf.truncate(returned as usize);
            Ok(buf)
        }

        fn set(&self, selector: u32, data: &[u8]) -> Res<()> {
            assert!(selector != 4 && selector != 5, "selectors 4 and 5 must never be written");
            let p = self.prop(selector, KSPROPERTY_TYPE_SET);
            let mut buf = data.to_vec();
            let mut returned = 0u32;
            unsafe {
                self.ctl.KsProperty(
                    &p.Property,
                    std::mem::size_of::<KSP_NODE>() as u32,
                    buf.as_mut_ptr().cast(),
                    buf.len() as u32,
                    &mut returned,
                )?;
            }
            Ok(())
        }

        fn read_file(&self, path: &str) -> Res<Vec<u8>> {
            if path.len() + 2 > BLOCK {
                return Err("path too long for the 60-byte open block".into());
            }
            let mut open = [0u8; BLOCK];
            open[0] = 0x01;
            open[1..1 + path.len()].copy_from_slice(path.as_bytes());
            self.set(SEL_FILE_OPEN, &open)?;
            let result = (|| -> Res<Vec<u8>> {
                let mut data = Vec::new();
                loop {
                    let block = self.get_n(SEL_FILE_READ, BLOCK)?;
                    if block.len() < 4 {
                        return Err(format!("short read block ({} bytes)", block.len()).into());
                    }
                    let len = u32::from_le_bytes([block[0], block[1], block[2], block[3]]) as usize;
                    if len == 0 {
                        return Ok(data);
                    }
                    if len > BLOCK - 4 || 4 + len > block.len() {
                        return Err(format!("bad block length {len} after {} bytes", data.len()).into());
                    }
                    data.extend_from_slice(&block[4..4 + len]);
                    if data.len() > MAX_FILE {
                        return Err("file larger than 64 MB, stopped".into());
                    }
                }
            })();
            let close = self.set(SEL_FILE_OPEN, &[0u8; BLOCK]);
            let data = result?;
            close?;
            Ok(data)
        }
    }
}
