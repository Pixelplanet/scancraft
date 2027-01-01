// The memory a save needs (`docs/open-issues.md` 4.18, "Memory while saving a long session"):
// saving must not hold a second copy of every pass's keyframes, pictures and clouds, and its
// peak must not grow with the number of passes.
//
// Measured in a child process (this test binary, one test, alone) so the allocations of other
// tests do not blur the numbers: the child builds a project of synthetic passes, opens it, and
// samples its own resident memory while `save_input()` and `SaveInput::write()` run. The parent
// runs the child at two project sizes and checks the save's extra memory against the target.
//
// Run the child by hand for a big measurement (the report's numbers):
// GLIBC_TUNABLES=glibc.malloc.mmap_threshold=16384 SCANCRAFT_SAVE_MEMORY_CHILD=1 SCANCRAFT_SAVE_MEMORY_PASSES=10 SCANCRAFT_SAVE_MEMORY_KEYFRAMES=60 SCANCRAFT_SAVE_MEMORY_POINTS=8000 cargo test --release save_memory_child -- --nocapture --test-threads=1

use std::path::Path;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::Arc;

/// The resident memory of this process in bytes (`VmRSS` of /proc/self/status).
#[cfg(target_os = "linux")]
fn current_rss() -> Option<u64> {
    let text = std::fs::read_to_string("/proc/self/status").ok()?;
    let line = text.lines().find(|l| l.starts_with("VmRSS:"))?;
    let kb: u64 = line.split_whitespace().nth(1)?.parse().ok()?;
    Some(kb * 1024)
}

/// The resident memory of this process in bytes (the working set, as the task manager shows it).
#[cfg(windows)]
fn current_rss() -> Option<u64> {
    use windows_sys::Win32::System::ProcessStatus::{GetProcessMemoryInfo, PROCESS_MEMORY_COUNTERS};
    use windows_sys::Win32::System::Threading::GetCurrentProcess;
    let mut counters = PROCESS_MEMORY_COUNTERS::default();
    counters.cb = std::mem::size_of::<PROCESS_MEMORY_COUNTERS>() as u32;
    // SAFETY: `counters` is a valid out-pointer of the given size; the process handle is the
    // current process's pseudo-handle.
    let ok = unsafe { GetProcessMemoryInfo(GetCurrentProcess(), &mut counters, counters.cb) };
    (ok != 0).then(|| counters.WorkingSetSize as u64)
}

#[cfg(not(any(target_os = "linux", windows)))]
fn current_rss() -> Option<u64> {
    None
}

/// Opens a project folder in a fresh app, as the audit tests do.
fn opened(folder: &Path) -> ScanCraftApp {
    let mut app = app();
    app.open_project(folder.to_path_buf());
    finish_job(&mut app);
    app
}

/// One colour picture with real JPEG content (a save writes the bytes as they are).
fn picture(pass: u32, k: u64) -> scancraft_color::RgbKeyframe {
    let (w, h) = (320u32, 240u32);
    let camera = Arc::new(scancraft_core::ColorCamera {
        width: w,
        height: h,
        intrinsics: scancraft_core::PinholeIntrinsics { fx: 300.0, fy: 300.0, cx: w as f32 * 0.5, cy: h as f32 * 0.5 },
        distortion: [0.0; 5],
        rotation: glam::Mat3::IDENTITY,
        translation: Vec3::ZERO,
    });
    let mut data = vec![0u8; (w * h * 3) as usize];
    for y in 0..h {
        for x in 0..w {
            let off = ((y * w + x) * 3) as usize;
            data[off] = (x + pass * 17) as u8;
            data[off + 1] = (y + k as u32 * 29) as u8;
            data[off + 2] = 128;
        }
    }
    let image = scancraft_core::RgbImage { width: w, height: h, channels: 3, data };
    let frame = scancraft_core::ColorFrame { image, jpeg: None, timestamp_ms: k, camera: Some(camera.clone()) };
    scancraft_color::RgbKeyframe::new(k, &frame, camera, Transform::from_translation(Vec3::new(pass as f32, 0.0, 0.0)), 40.0, k).expect("a picture")
}

/// A project of `passes` synthetic captured passes, each with `keyframes` keyframes of `points`
/// points (plus a registration sample and a free-space view), a merged model, a mesh and a few
/// colour pictures per pass: everything a long session holds.
fn synthetic_project(passes: u32, keyframes: usize, points: usize) -> project::StoredProject {
    let registration = points / 4;
    let view = || {
        scancraft_slam::FreeSpaceView::from_u16(
            160,
            128,
            scancraft_core::PinholeIntrinsics { fx: 500.0, fy: 500.0, cx: 80.0, cy: 64.0 },
            1.0,
            vec![300u16; 160 * 128],
        )
        .expect("a free-space view")
    };
    let keyframes_of = |pass: u32| -> Vec<scancraft_slam::KeyframeData> {
        (0..keyframes)
            .map(|i| scancraft_slam::KeyframeData {
                id: (pass as u64) << 32 | i as u64,
                pose: Transform::from_translation(Vec3::new(i as f32 * 0.5, 0.0, 300.0)),
                rmse_mm: 0.2,
                visibility_conflict: 0.01,
                new_points: points,
                discarded: false,
                keyframe: true,
                imu: None,
                centroid: Vec3::new(0.0, 0.0, 300.0),
                points: (0..points).map(|j| ([(j % 100) as f32 * 0.3, (j / 100) as f32 * 0.3, 300.0 + pass as f32], [0, 0, 127])).collect(),
                view: Some(view()),
                registration: (0..registration).map(|j| ([j as f32 * 0.1, 0.0, 300.0], [0, 127, 0])).collect(),
                coarse_voxels: Some(4),
                leave_out_still: false,
            })
            .collect()
    };
    let cloud = |n: usize, z: f32| PointCloud::from_points((0..n).map(|i| Point3D::new([(i % 200) as f32 * 0.5, (i / 200) as f32 * 0.5, z]).with_normal([0.0, 0.0, 1.0])).collect());
    let stored_passes: Vec<_> = (1..=passes)
        .map(|id| {
            let mut meta = PassMeta::new(ScanConfig::default(), None, project::PassStart::Moved);
            meta.alignment = if id == 1 { AlignState::Reference } else { AlignState::aligned(AlignMethod::Auto, None) };
            project::StoredPass {
                id,
                name: format!("Scan {id}"),
                frames: keyframes as u64,
                visible: true,
                meta,
                keyframes: keyframes_of(id),
                surface: None,
                edit: None,
                rgb_keyframes: (0..3).map(|k| picture(id, k)).collect(),
                mask: None,
                markers: Vec::new(),
                places: Vec::new(), picture_views: Vec::new(),
            }
        })
        .collect();
    let vertices = cloud(20000, 1.0).points;
    let mesh = Mesh::from_geometry(vertices, (0..19998).map(|i| scancraft_core::Triangle { indices: [i as u32, i as u32 + 1, i as u32 + 2] }).collect());
    project::StoredProject {
        name: "Part".into(),
        reference: Some(1),
        next_pass_id: passes + 1,
        passes: stored_passes,
        merged: Some((cloud(50000, 2.0), (1..=passes).collect())),
        merged_table_cut: None,
        cleaned: None,
        mesh: Some(mesh),
        settings: serde_json::json!({}),
        notes: String::new(),
    }
}

/// The child's work: build the project, open it, save it while sampling the resident memory, and
/// print one `SAVE_MEM ...` line for the parent. Runs only when spawned with
/// SCANCRAFT_SAVE_MEMORY_CHILD set (the parent test below does that).
#[test]
fn save_memory_child() {
    if std::env::var("SCANCRAFT_SAVE_MEMORY_CHILD").is_err() {
        return;
    }
    let env = |k: &str, default: u64| std::env::var(k).ok().and_then(|v| v.parse().ok()).unwrap_or(default);
    let passes = env("SCANCRAFT_SAVE_MEMORY_PASSES", 4) as u32;
    let keyframes = env("SCANCRAFT_SAVE_MEMORY_KEYFRAMES", 60) as usize;
    let points = env("SCANCRAFT_SAVE_MEMORY_POINTS", 8000) as usize;
    // One pass's keyframes in memory: points and registration 16 bytes each, the view 2 per cell.
    let one_pass_bytes = keyframes as u64 * (points as u64 * 16 + (points / 4) as u64 * 16 + 160 * 128 * 2);
    let dir = temp_dir("save-memory-child");
    let folder = dir.join("Part");
    let stored = synthetic_project(passes, keyframes, points);
    project::save(&folder, &stored).expect("the project folder is written");
    drop(stored);
    // The memory before and after the open, too (what opening a project holds).
    let mut app = app();
    let preopen = current_rss();
    app.open_project(folder.clone());
    finish_job(&mut app);
    let idle = current_rss();
    // Sample the resident memory while the save runs.
    let stop = Arc::new(AtomicBool::new(false));
    let peak = Arc::new(AtomicU64::new(0));
    let sampler = {
        let (stop, peak) = (stop.clone(), peak.clone());
        std::thread::spawn(move || {
            while !stop.load(Ordering::Relaxed) {
                if let Some(rss) = current_rss() {
                    peak.fetch_max(rss, Ordering::Relaxed);
                }
                std::thread::sleep(std::time::Duration::from_millis(1));
            }
        })
    };
    let target = dir.join("Saved");
    let input = app.save_input();
    let written = input.write("Part".to_string(), &target, None, &[]);
    stop.store(true, Ordering::Relaxed);
    let _ = sampler.join();
    let peak = peak.load(Ordering::Relaxed);
    written.expect("the save works");
    // The saved pass data is byte for byte what the first save wrote (same project, same data).
    for id in 1..=passes {
        for rel in [scancraft_io::project::keyframes_path(id), scancraft_io::project::views_path(id)] {
            let a = std::fs::read(folder.join(&rel)).unwrap_or_else(|e| panic!("{rel} of the first save: {e}"));
            let b = std::fs::read(target.join(&rel)).unwrap_or_else(|e| panic!("{rel} of the measured save: {e}"));
            assert_eq!(a.len(), b.len(), "{rel} differs in size between the two saves");
            assert_eq!(a, b, "{rel} differs between the two saves");
        }
    }
    let saved = project::load(&target).expect("the saved project opens");
    assert_eq!(saved.passes.len(), passes as usize, "every pass is in the saved project");
    println!(
        "SAVE_MEM passes={passes} keyframes={keyframes} points={points} preopen={} idle={} peak={peak} one_pass={one_pass_bytes} rss={}",
        preopen.unwrap_or(0),
        idle.unwrap_or(0),
        if idle.is_some() { "yes" } else { "no" }
    );
    app.shutdown();
    if std::env::var("SCANCRAFT_SAVE_MEMORY_KEEP").is_ok() {
        println!("SAVE_MEM dir={}", dir.display());
    } else {
        let _ = std::fs::remove_dir_all(&dir);
    }
}

/// The parent: runs the child at two project sizes and checks the save's extra memory against
/// the target of open-issues 4.18 (at most 15 % above idle, and never growing with the passes).
#[test]
fn a_save_holds_no_second_copy_of_the_project() {
    if std::env::var("SCANCRAFT_SAVE_MEMORY_CHILD").is_ok() {
        return;
    }
    #[derive(Debug)]
    struct Stats {
        passes: u32,
        preopen: u64,
        idle: u64,
        peak: u64,
        one_pass: u64,
    }
    let run = |passes: u32| -> Stats {
        let out = std::process::Command::new(std::env::current_exe().expect("the test binary"))
            .arg("save_memory_child")
            .arg("--nocapture")
            .arg("--test-threads=1")
            .env("SCANCRAFT_SAVE_MEMORY_CHILD", "1")
            .env("SCANCRAFT_SAVE_MEMORY_PASSES", passes.to_string())
            // glibc's dynamic mmap threshold caches freed pages and would hide the copies a save
            // makes; a fixed low threshold puts every large buffer in its own mapping, so the
            // resident memory shows what is really held. (Ignored off Linux; an own setting wins.)
            .env(
                "GLIBC_TUNABLES",
                std::env::var("GLIBC_TUNABLES").unwrap_or_else(|_| "glibc.malloc.mmap_threshold=16384".into()),
            )
            .env(
                "SCANCRAFT_SAVE_MEMORY_KEYFRAMES",
                std::env::var("SCANCRAFT_SAVE_MEMORY_KEYFRAMES").unwrap_or_else(|_| "60".into()),
            )
            .env(
                "SCANCRAFT_SAVE_MEMORY_POINTS",
                std::env::var("SCANCRAFT_SAVE_MEMORY_POINTS").unwrap_or_else(|_| "8000".into()),
            )
            .output()
            .expect("the child process runs");
        let stdout = String::from_utf8_lossy(&out.stdout);
        assert!(
            out.status.success(),
            "the child failed:\n{stdout}\n{}",
            String::from_utf8_lossy(&out.stderr)
        );
        // (With --nocapture the harness's "test ..." line and the child's println share a line.)
        let line = stdout
            .lines()
            .find_map(|l| l.find("SAVE_MEM passes=").map(|at| &l[at..]))
            .unwrap_or_else(|| panic!("the child printed no measurements:\n{stdout}"));
        let field = |name: &str| -> u64 {
            line.split_whitespace()
                .find_map(|p| p.strip_prefix(&format!("{name}=")))
                .and_then(|v| v.parse().ok())
                .unwrap_or_else(|| panic!("no {name} in {line:?}"))
        };
        Stats { passes: field("passes") as u32, preopen: field("preopen"), idle: field("idle"), peak: field("peak"), one_pass: field("one_pass") }
    };
    let small = run(2);
    let big = run(10);
    if small.idle == 0 {
        eprintln!("resident memory is not readable on this system; the save itself was checked (byte-identical pass data)");
        return;
    }
    let extra = |s: &Stats| s.peak.saturating_sub(s.idle);
    eprintln!(
        "save memory: {} passes: idle {:.0} MB, peak {:.0} MB, extra {:.1} MB; {} passes: idle {:.0} MB, peak {:.0} MB, extra {:.1} MB (one pass {:.1} MB; open held {:.1} MB)",
        small.passes,
        small.idle as f64 / 1e6,
        small.peak as f64 / 1e6,
        extra(&small) as f64 / 1e6,
        big.passes,
        big.idle as f64 / 1e6,
        big.peak as f64 / 1e6,
        extra(&big) as f64 / 1e6,
        big.one_pass as f64 / 1e6,
        big.idle.saturating_sub(big.preopen) as f64 / 1e6
    );
    // The target: the peak during a save is at most 15 % above idle (4 MB slack for the
    // allocator and the sampling).
    assert!(
        extra(&big) <= big.idle / 100 * 15 + 4_000_000,
        "the save's peak is more than 15 % above idle: {big:?} (extra {:.1} MB)",
        extra(&big) as f64 / 1e6
    );
    // And it never grows with the number of passes: one pass's keyframes at most, plus slack.
    assert!(
        extra(&big) <= extra(&small) + big.one_pass + 4_000_000,
        "the save's extra memory grows with the number of passes: {} passes extra {:.1} MB, {} passes extra {:.1} MB",
        small.passes,
        extra(&small) as f64 / 1e6,
        big.passes,
        extra(&big) as f64 / 1e6
    );
}

/// A save folder without a record (a save killed while writing its files, before its record was
/// written) never blocked anything on the old branch either — but it stayed as `<file>.save.tmp`
/// beside the project files and every later save was refused over it. Now the folder is set aside
/// on the next open: renamed once to `unfinished-save-<date>-<n>/`, named in one plain sentence,
/// never read as part of the project, never deleted, and not mentioned again on later opens. The
/// user's own similarly named files and a nested project stay untouched.
#[test]
fn a_save_folder_without_a_record_is_set_aside_on_the_next_open() {
    let dir = temp_dir("save-folder-set-aside");
    let folder = dir.join("Part");
    let mut stored = synthetic_project(1, 2, 90);
    stored.merged = None;
    stored.mesh = None;
    for p in &mut stored.passes {
        p.rgb_keyframes = Vec::new();
    }
    project::save(&folder, &stored).expect("the project is written");
    // A killed save's folder: an owner token in the name, an owner, a half-written file, no record.
    let killed = folder.join(".scancraft-save-1-2-3");
    std::fs::create_dir_all(killed.join("pass-1")).unwrap();
    std::fs::write(killed.join("owner.json"), serde_json::to_vec(&scancraft_io::lock::Owner::this_process()).unwrap()).unwrap();
    std::fs::write(killed.join("pass-1/keyframes.bin"), b"half a keyframe file").unwrap();
    // Not ScanCraft's save folders, and a nested project: they stay as they are.
    std::fs::write(folder.join("notes.tmp"), b"another program's file").unwrap();
    std::fs::write(folder.join("thesis.old.tmp"), b"the user's own file").unwrap();
    std::fs::create_dir_all(folder.join(".scancraft-save-photos")).unwrap();
    std::fs::write(folder.join(".scancraft-save-photos/keep.txt"), b"the user's own folder with a save-like name").unwrap();
    std::fs::create_dir_all(folder.join("nested/pass-1")).unwrap();
    std::fs::write(folder.join("nested/Nested.scancraft"), b"{}").unwrap();
    std::fs::write(folder.join("nested/pass-1/keyframes.bin"), b"the nested project's keyframes").unwrap();
    let mut app = opened(&folder);
    assert_eq!(app.passes.len(), 1, "the project opens whole: {}", app.status);
    assert!(
        app.status.contains("unfinished-save-") && app.status.contains("stopped before anything was replaced"),
        "the open says what the folder is in one plain sentence: {}",
        app.status
    );
    assert!(!killed.exists(), "the folder is renamed, not left under its save name");
    let set_aside: Vec<_> = std::fs::read_dir(&folder)
        .unwrap()
        .map(|e| e.unwrap().file_name().to_string_lossy().into_owned())
        .filter(|n| n.starts_with("unfinished-save-"))
        .collect();
    assert_eq!(set_aside.len(), 1, "exactly one folder was set aside: {set_aside:?}");
    assert_eq!(std::fs::read(folder.join(&set_aside[0]).join("pass-1/keyframes.bin")).unwrap(), b"half a keyframe file", "set aside, not deleted");
    for kept in ["notes.tmp", "thesis.old.tmp", ".scancraft-save-photos/keep.txt", "nested/Nested.scancraft", "nested/pass-1/keyframes.bin"] {
        assert!(folder.join(kept).exists(), "{kept} is gone");
    }
    app.shutdown();
    // A later open is not told about it again.
    let mut again = opened(&folder);
    assert_eq!(again.passes.len(), 1, "the project still opens whole: {}", again.status);
    assert!(!again.status.contains("unfinished-save"), "a set-aside folder is not mentioned again: {}", again.status);
    again.shutdown();
    let _ = std::fs::remove_dir_all(&dir);
}

/// While another ScanCraft holds the project's lock, nothing below the folder is touched: the
/// open is refused before it settles anything, so even a recorded, partly swapped save stays as
/// it is. Once the lock is free the open finishes the swap and the new state opens whole.
#[test]
fn a_pending_save_is_not_touched_while_another_app_holds_its_lock() {
    let dir = temp_dir("save-folder-locked");
    let folder = dir.join("Part");
    let mut stored = synthetic_project(1, 2, 90);
    stored.merged = None;
    stored.mesh = None;
    for p in &mut stored.passes {
        p.rgb_keyframes = Vec::new();
    }
    project::save(&folder, &stored).expect("the project is written");
    // A real interrupted save: a crash stopped it after its record, before anything was
    // swapped (a save that failed while the program ran went back at once and left no
    // record — only a crash leaves one). The staged files are those a version-2 save writes,
    // captured from a completed save in a scratch folder.
    let project_file = folder.join("Part.scancraft");
    let new_project = {
        let mut newer = synthetic_project(1, 2, 90);
        newer.merged = None;
        newer.mesh = None;
        for p in &mut newer.passes {
            p.rgb_keyframes = Vec::new();
        }
        newer.notes = "version 2".into();
        newer
    };
    let scratch = dir.join("scratch");
    project::save(&scratch, &new_project).expect("the scratch save works");
    let staged: Vec<(String, Vec<u8>)> = scancraft_io::fsutil::walk_files(&scratch)
        .unwrap()
        .into_iter()
        .filter(|f| f.rel != ".scancraft.lock")
        .map(|f| (f.rel, std::fs::read(&f.path).unwrap()))
        .collect();
    let staged_refs: Vec<(&str, &[u8])> = staged.iter().map(|(r, b)| (r.as_str(), b.as_slice())).collect();
    let save_folder = scancraft_io::fsutil::save::interrupted_save_for_test(&folder, "Part.scancraft", &staged_refs, &[]);
    assert!(save_folder.is_dir(), "the crashed save's folder is there");
    // Another app (this process, another lock) holds the project open.
    let held = scancraft_io::lock::LockFile::lock_project(&folder).expect("the lock is free");
    let before = snapshot_of(&folder);
    let mut app = app();
    app.open_project(folder.clone());
    finish_job(&mut app);
    assert!(app.passes.is_empty(), "the locked project is not opened: {}", app.status);
    assert_eq!(snapshot_of(&folder), before, "nothing below the folder is touched while the lock is held");
    assert!(save_folder.exists(), "the pending save is not settled while another app holds the lock");
    drop(held);
    app.open_project(folder.clone());
    finish_job(&mut app);
    assert_eq!(app.passes.len(), 1, "once the lock is free the project opens: {}", app.status);
    assert!(!save_folder.exists(), "the open finishes the recorded swap: {}", app.status);
    let written = String::from_utf8(std::fs::read(&project_file).unwrap()).unwrap();
    assert!(written.contains("version 2"), "the finished swap put the new project file in place");
    app.shutdown();
    let _ = std::fs::remove_dir_all(&dir);
}

/// Every file below `root` as (relative path, bytes), sorted.
fn snapshot_of(root: &Path) -> Vec<(String, Vec<u8>)> {
    let mut out: Vec<(String, Vec<u8>)> = scancraft_io::fsutil::walk_files(root)
        .unwrap()
        .into_iter()
        .map(|f| (f.rel, std::fs::read(&f.path).unwrap()))
        .collect();
    out.sort_by(|a, b| a.0.cmp(&b.0));
    out
}
