//! `--study DIR`: how far a registration of two stored frames can be trusted, measured with the
//! truth. One CSV line per pair of frames.

use crate::metrics::Pose;
use crate::passes::{self, SavedPass};
use glam::DVec3;
use rayon::prelude::*;
use scancraft_refine::frame::{Frame, Sight};
use scancraft_refine::math::{dot, Pose as RPose};
use scancraft_refine::pair::{look, register, Pair, PairSettings};
use std::fmt::Write;
use std::path::Path;

fn other(p: &Pose) -> RPose {
    RPose { q: p.q, t: p.t }
}

/// Error of `got` against `want` at `pivot`: degrees and mm.
fn error_at(got: &RPose, want: &RPose, pivot: DVec3) -> (f64, f64) {
    let e = got.then(&want.inverse());
    (e.angle_deg(), e.apply(pivot).distance(pivot))
}

/// The pairs looked at: partners 1, 2, 4, 8 ... stored frames on, and every 7th frame farther away,
/// if the stored poses let them share surface.
fn pairs(frames: &[Frame], poses: &[RPose]) -> Vec<(usize, usize)> {
    let n = frames.len();
    let s = PairSettings::default();
    let mut out = Vec::new();
    for i in 0..n {
        for j in i + 1..n {
            let d = j - i;
            if !(d.is_power_of_two() || (d > 16 && (i * 5 + j * 3) % 29 == 0)) {
                continue;
            }
            let rel = poses[j].inverse().then(&poses[i]);
            if rel.angle_deg() > 60.0 {
                continue;
            }
            let (turn, shift) = (rel.q.as_quat(), rel.t.as_vec3());
            let f = &frames[i];
            let step = f.points.len().div_ceil(80).max(1);
            let (mut shared, mut all) = (0, 0);
            for k in (0..f.points.len()).step_by(step) {
                let sight = frames[j].sight(turn * f.points[k] + shift, turn * f.normals[k], &s.margin);
                shared += usize::from(sight != Sight::Unknown);
                all += 1;
            }
            if shared * 5 >= all {
                out.push((i, j));
            }
        }
    }
    out
}

pub fn study(dir: &Path, out: &Path, only: Option<&[String]>) -> Result<(), String> {
    let s = PairSettings::default();
    let mut text = String::from("case,seed,i,j,frame_i,frame_j,turn,stored_deg,stored_mm,stored_conflict,stored_quality,usual,stored_through,stored_judged,fit,sound,deg,mm,held_deg,held_mm,weak,partners,quality,rms,conflict,through,judged,lead,moved_deg,moved_mm,z0,z1,z2,z3,z4,z5,s0,s1,s2,s3,s4,s5\n");
    for folder in passes::find(dir, only)? {
        let start = std::time::Instant::now();
        let pass = SavedPass::read(&folder)?;
        let frames: Vec<Frame> = pass.frames.par_iter().map(Frame::new).collect();
        let poses: Vec<RPose> = pass.frames.iter().map(|f| RPose::of(&f.pose)).collect();
        let truth: Vec<RPose> = (0..frames.len()).map(|i| other(&pass.true_pose(i))).collect();
        let pairs = pairs(&frames, &poses);
        let read = start.elapsed().as_secs_f64();
        let fits: Vec<Option<Pair>> = pairs
            .par_iter()
            .map(|&(i, j)| register(&frames[i], &frames[j], &poses[j].inverse().then(&poses[i]), &s))
            .collect();
        let s = scancraft_refine::Usual::of(&pairs, &fits).limits(&s);
        let lines: Vec<String> = pairs
            .par_iter()
            .zip(fits)
            .map(|(&(i, j), fit)| {
                let stored = poses[j].inverse().then(&poses[i]);
                let want = truth[j].inverse().then(&truth[i]);
                let (at_stored, stored_quality) = look(&frames[i], &frames[j], &stored, &s);
                let mut line = format!("{},{},{i},{j},{},{},{:.2}", pass.name, pass.seed, pass.places[i], pass.places[j], want.angle_deg());
                let pivot = fit.as_ref().map_or(stored.apply(frames[i].centre.as_dvec3()), |f| f.pivot);
                let (deg, mm) = error_at(&stored, &want, pivot);
                let _ = write!(line, ",{deg:.4},{mm:.3},{:.4},{stored_quality:.3},{:.3},{},{}", at_stored.conflict(), s.usual_quality, at_stored.total().0, at_stored.total().1);
                let Some(f) = fit else {
                    return line + ",0,0,,,,,,,,,,,,,,,,,,,,,,,,,,\n";
                };
                let (deg, mm) = error_at(&f.rel, &want, f.pivot);
                let off = f.rel.then(&want.inverse());
                let (held_deg, held_mm) = f.held_part(&off);
                let moved = error_at(&f.rel, &stored, f.pivot);
                let x = f.on_surface(&off);
                let _ = write!(
                    line,
                    ",1,{},{deg:.4},{mm:.3},{held_deg:.4},{held_mm:.3},{},{},{:.3},{:.4},{:.4},{},{},{:.3},{:.3},{:.3}",
                    u8::from(f.sound(&s)), f.weak, f.partners, f.quality, f.rms_mm, f.look.conflict(), f.look.total().0, f.look.total().1, f.lead.min(999.0), moved.0, moved.1
                );
                for (k, (d, e)) in f.directions.iter().enumerate() {
                    let _ = if k < f.weak { write!(line, ",") } else { write!(line, ",{:.3}", dot(d, &x) / e) };
                }
                for (_, e) in &f.directions {
                    let _ = write!(line, ",{e:.4}");
                }
                line + "\n"
            })
            .collect();
        println!("{} s{}: {} frames of {} points, {} pairs, read {read:.1} s, {:.1} s", pass.name, pass.seed, frames.len(), frames.iter().map(|f| f.points.len()).sum::<usize>() / frames.len().max(1), pairs.len(), start.elapsed().as_secs_f64());
        text.extend(lines);
    }
    std::fs::write(out, text).map_err(|e| format!("cannot write {}: {e}", out.display()))
}
