//! The wall band of `Shell::is_wall` is 0.8-8 mm (it was 1-6 mm before the thin-wall search, which
//! needs it for 6 mm walls that measure 6.1). This counts, over every quality (both directions) of
//! every ordinary candidate of the pairs below, how many shells are a wall in the wide band and
//! not in the old one: none may be, or the ordinary results (contact, score, verdict) would
//! change. Numbers in `docs/reports/2026-12-15-thin-wall-align.md` section 8.
//!
//! ```text
//! SCANCRAFT_ALIGN_DATA=<list> SYNTH=<synth data dir> cargo test --release -p scancraft-align --test wall_band -- --ignored --nocapture
//! ```

#[allow(dead_code)]
#[path = "../examples/merge_ply.rs"]
mod merge_ply;
use merge_ply::load_scan;
use scancraft_align::synthetic::{thin_sheet_passes, SheetKind};
use scancraft_align::{align_ordinary, PassCloud, Quality, RobustConfig};

fn report(name: &str, a: &PassCloud, b: &PassCloud, totals: &mut (usize, usize, usize)) {
    let Ok(r) = align_ordinary(a, b, &RobustConfig::default()) else { eprintln!("BAND {name}: no result"); return };
    let cands: Vec<_> = std::iter::once(&r.best).chain(r.candidates.iter()).chain(r.alternatives.iter()).collect();
    let (mut n, mut with_shell, mut differs) = (0, 0, 0);
    for c in cands {
        for q in [&c.alignment.quality, &c.reverse] {
            n += 1;
            if let Some(s) = q.shell {
                with_shell += 1;
                let t = s.thickness_mm();
                let narrow = s.is_wall() && (1.0..=6.0).contains(&t);
                if s.is_wall() != narrow { differs += 1; eprintln!("BAND {name}: DIFFERS thickness {t:.2} fraction {:.2}", s.fraction); }
            }
        }
    }
    let _ = Quality::NONE;
    totals.0 += n; totals.1 += with_shell; totals.2 += differs;
    eprintln!("BAND {name}: {n} qualities, {with_shell} with a shell, {differs} change with the band; best {:?}", r.verdict());
}

#[test]
#[ignore = "needs data, minutes"]
fn the_wider_wall_band_changes_no_ordinary_result() {
    let mut totals = (0, 0, 0);
    for (kind, wall) in [(SheetKind::VFold, 2.0), (SheetKind::VFold, 3.7), (SheetKind::VFold, 6.0), (SheetKind::Dome, 3.7), (SheetKind::Dome, 6.0)] {
        let (top, bottom, _) = thin_sheet_passes(kind, wall, 0.06, 4.0, 11);
        report(&format!("{kind:?} {wall}"), &bottom, &top, &mut totals);
    }
    if let Some(root) = std::env::var_os("SCANCRAFT_ALIGN_DATA") {
        let text = std::fs::read_to_string(&root).unwrap();
        let base = std::path::Path::new(&root).parent().unwrap().to_path_buf();
        let files: std::collections::HashMap<String, std::path::PathBuf> = text.lines().map(str::trim).filter(|l| !l.is_empty() && !l.starts_with('#')).filter_map(|l| l.split_once('=')).map(|(k, v)| (k.trim().to_string(), base.join(v.trim()))).collect();
        let scan = |k: &str| load_scan(&files[k], k, false).unwrap().pass;
        let (s1, s2, s3) = (scan("S1"), scan("S2"), scan("S3"));
        for (n, a, b) in [("S2->S1", &s2, &s1), ("S3->S1", &s3, &s1), ("S3->S2", &s3, &s2), ("S1->S3", &s1, &s3)] { report(n, a, b, &mut totals); }
    }
    if let Some(dir) = std::env::var_os("SYNTH") {
        let mut scenes: Vec<_> = std::fs::read_dir(&dir).unwrap().flatten().map(|e| e.path()).filter(|p| p.join("truth.json").is_file()).collect();
        scenes.sort();
        for s in scenes {
            let name = s.file_name().unwrap().to_string_lossy().to_string();
            let find = |k: usize| std::fs::read_dir(s.join(format!("pass-{k}"))).ok().and_then(|d| d.flatten().map(|e| e.path()).find(|p| p.extension().is_some_and(|e| e == "ply")));
            let (Some(p1), Some(p2)) = (find(1), find(2)) else { continue };
            let (Ok(a), Ok(b)) = (load_scan(&p1, "a", false), load_scan(&p2, "b", false)) else { continue };
            report(&name, &b.pass, &a.pass, &mut totals);
        }
    }
    eprintln!("BAND TOTAL: {} qualities, {} with a shell, {} change with the band", totals.0, totals.1, totals.2);
    assert_eq!(totals.2, 0, "ordinary results change with the wall band");
}
