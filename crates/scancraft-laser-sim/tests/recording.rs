//! Against the published recording `usb-pop4-v1` (ignored: a 350 MB download). Set
//! `SCANCRAFT_USB_DATA` to the folder `tools/testdata/fetch.sh usb-pop4-v1` prints, then
//! `cargo test --release -p scancraft-laser-sim --test recording -- --ignored`.

use rayon::prelude::*;
use scancraft_laser_sim::measure::percentile;
use scancraft_laser_sim::pass::Pass;
use scancraft_laser_sim::patches;
use scancraft_laser_sim::run::Scanner;
use scancraft_laser_sim::sheets::sheet_column;
use scancraft_laser_sim::trace::{depth_source, trace};

/// The sheets the images are drawn from lie where the recorded light lies: on the paper, which
/// they were not fitted to. The sheets of the factory model alone miss it by 0.34 and 0.78 px.
#[test]
#[ignore = "needs the recording usb-pop4-v1"]
fn the_drawn_cross_sheets_are_where_the_recorded_light_is() {
    let data = std::env::var("SCANCRAFT_USB_DATA").expect("SCANCRAFT_USB_DATA");
    let pass = Pass::open(&std::path::Path::new(&data).join("cross-marker/pass-2")).expect("the pass opens");
    let scanner = Scanner::of(&pass);
    let paper = patches::paper();
    let mut frames = Vec::new();
    pass.frames(|f| {
        frames.push(f);
        true
    })
    .expect("the recording decodes");
    let miss: Vec<(usize, f64)> = frames
        .par_iter()
        .skip(60)
        .step_by(5)
        .flat_map_iter(|f| {
            let t = trace(&mut depth_source(pass.pattern, &pass.model), f).expect("a laser frame");
            let on_paper = t.samples.iter().filter(|s| paper.iter().any(|q| q.contains_left(s.raw.0 as f64, s.raw.1 as f64)));
            on_paper
                .filter_map(|s| {
                    let (p, section) = (s.point?.as_dvec3(), usize::from(t.lines.left[s.chain].slope > 0.0));
                    let sheet = &scanner.lights.cross[section][s.line?];
                    Some((section, (scanner.rig.project(1, p).0 - sheet_column(&scanner.rig, sheet, p)).abs()))
                })
                .collect::<Vec<_>>()
        })
        .collect();
    for section in 0..2 {
        let mut m: Vec<f64> = miss.iter().filter(|m| m.0 == section).map(|m| m.1).collect();
        assert!(m.len() > 1000);
        let median = percentile(&mut m, 0.5);
        assert!(median < 0.15, "section {section}: {median:.2} px");
    }
}
