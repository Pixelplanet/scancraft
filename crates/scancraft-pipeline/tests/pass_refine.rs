//! One short benchmark pass written to disk, read back and refined: the stored frames give the live
//! cloud bit for bit, a good pass is left alone, and a group nothing is
//! known about is listed as not checked.

#[allow(dead_code)]
#[path = "../examples/track_bench/cases.rs"]
mod cases;
#[allow(dead_code)]
#[path = "../examples/track_bench/metrics.rs"]
mod metrics;
#[allow(dead_code)]
#[path = "../examples/track_bench/noise.rs"]
mod noise;
#[allow(dead_code)]
#[path = "../../scancraft-refine/examples/support/pass_files.rs"]
mod pass_files;
#[allow(dead_code)]
#[path = "../examples/track_bench/passes.rs"]
mod passes;

use cases::{Case, Group, RunSettings, Scene, Track};
use glam::{DQuat, DVec3};
use metrics::Pose;
use rayon::prelude::*;
use scancraft_core::{SensorFrame, Transform};
use scancraft_refine::{refine_pass, Decision, Report, Settings, StoredFrame, Verdict};
use scancraft_slam::KeyframeData;
use serde_json::Value;
use std::path::PathBuf;
use std::sync::atomic::AtomicBool;

/// A folder of this process, removed at the end.
struct Folder(PathBuf);

impl Drop for Folder {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn refine(frames: &[KeyframeData]) -> Report {
    let stored: Vec<StoredFrame> = frames
        .iter()
        .enumerate()
        .map(|(i, data)| StoredFrame {
            data,
            session: 0,
            number: i as u64,
            time_ms: i as u64 * 66,
        })
        .collect();
    refine_pass(&stored, &Settings::default(), &AtomicBool::new(false)).expect("not cancelled")
}

#[test]
#[cfg_attr(debug_assertions, ignore = "slow without optimisation")]
fn a_stored_pass_gives_the_live_cloud_and_a_good_one_is_left_alone() {
    let mut motion = cases::motion("hand-normal");
    motion.sources.truncate(36);
    let group = Group::new(motion.group, std::slice::from_ref(&motion));
    let frames: Vec<SensorFrame> = (0..group.len())
        .into_par_iter()
        .map(|i| group.render(i))
        .collect();
    let scene = Scene::new(
        &motion,
        group
            .order(motion.name)
            .iter()
            .map(|&i| &frames[i])
            .collect(),
    );
    let case = Case {
        name: "test-feature".into(),
        track: Track::Feature,
        motion: "hand-normal",
        noisy: false,
        quick: false,
    };
    let run = RunSettings {
        seed: 1,
        fault: None,
        tune: None,
    };
    let (pass, tracker) =
        cases::track_pass(&case, &scene, &[], None, &run, &mut Value::Null).expect("the pass runs");
    assert!(
        pass.stored.len() > 20,
        "{} stored frames",
        pass.stored.len()
    );

    let folder =
        Folder(std::env::temp_dir().join(format!("scancraft-pass-refine-{}", std::process::id())));
    passes::write(&folder.0, &case, &motion, &run, &pass, &tracker).expect("written");
    let dir = passes::case_dir(&folder.0, 1, &case.name);
    let info: Value =
        serde_json::from_str(&std::fs::read_to_string(dir.join("pass.json")).expect("pass.json"))
            .expect("JSON");
    // The rebuilt cloud is the live one, from a copy and from the files.
    assert_eq!(info["control"]["copied_is_live"], true, "{info}");
    assert_eq!(info["control"]["read_is_live"], true, "{info}");
    let stored = pass_files::read_frames(&dir).expect("read");
    assert_eq!(stored.len(), pass.stored.len());

    let report = refine(&stored);
    let same = report.poses.iter().zip(&stored).all(|(p, f)| *p == f.pose);
    // The merged check words this reason in plain words ("summaries in plain words", 6b3ad6e1):
    // a fault-free pass is left as stored because every frame fits its neighbours.
    assert!(
        matches!(&report.decision, Decision::Unchanged(why) if why.starts_with("Every frame fits its neighbours"))
            && same,
        "{:?} {:?}",
        report.decision,
        report.holdout
    );
    assert!(report.set_aside.iter().all(|a| !a));

    // The last third turned by 180 degrees about the upright axis. The short pass never saw the
    // other side, so nothing speaks for or against it: listed as not checked, and left alone.
    let mut turned = stored.clone();
    let from = stored.len() * 2 / 3;
    let half = Pose {
        q: DQuat::from_rotation_z(std::f64::consts::PI),
        t: DVec3::ZERO,
    };
    for f in &mut turned[from..] {
        let p = half.then(&Pose::of(&f.pose));
        f.pose = Transform {
            rotation: p.q.as_quat(),
            translation: p.t.as_vec3(),
            ..f.pose
        };
    }
    let report = refine(&turned);
    let open: Vec<usize> = (report.groups.iter())
        .filter(|g| matches!(g.verdict, Verdict::NotChecked(_)))
        .flat_map(|g| g.frames.clone())
        .collect();
    assert_eq!(
        open,
        (from..stored.len()).collect::<Vec<_>>(),
        "{:?}",
        report.groups
    );
    assert!(report.set_aside.iter().all(|a| !a));
    assert!((from..stored.len()).all(|i| report.poses[i] == turned[i].pose));
}
