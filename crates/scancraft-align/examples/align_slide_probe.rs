//! Diagnostic: how strongly the placed passes are held by the surfaces they overlap.
//!
//! Loads the three Revo scans, applies one Clean variant, runs Align All (S2 reference) and
//! prints every edge's quality, the joint refinement, each pass's quality against the union of
//! the others (the app's placement measure) and the eigen-decomposition of the point-to-plane
//! normal matrix the placement's slide comes from.
//!
//! SCANCRAFT_ALIGN_DATA=$HOME/testdata/revo-shell-v1/list.txt \
//!   cargo run -p scancraft-align --release --example align_slide_probe -- 3c

#[path = "revo_cases/mod.rs"]
mod revo_cases;

use glam::Vec3;
use rayon::prelude::*;
use scancraft_align::cloud::{downsample, transform_oriented, Index};
use scancraft_align::quality::QualityConfig;
use scancraft_align::{evaluate, PassCloud};
use scancraft_core::Transform;

use revo_cases::merge_ply;

fn main() {
    let variant = std::env::args().nth(1).unwrap_or_else(|| "3c".into());
    let s1_s2_s3 = revo_cases::variant_passes(&variant);
    let passes = vec![s1_s2_s3[1].clone(), s1_s2_s3[2].clone(), s1_s2_s3[0].clone()];
    let names = ["S2", "S3", "S1"];
    let scans: Vec<merge_ply::Scan> = (0..3)
        .map(|k| merge_ply::Scan { name: names[k].to_string(), path: std::path::PathBuf::new(), pass: passes[k].clone(), file_points: passes[k].points.len(), import_s: 0.0, segment_s: 0.0 })
        .collect();
    let options = merge_ply::Options { reference: 0, ..Default::default() };
    let outcome = merge_ply::align_scans(&scans, &options);
    println!("\n=== {variant}: graph edges, 1 mm grid ===");
    for e in &outcome.graph.edges {
        println!("edge {} -> {}: {:?} {:?} q={:?}", names[e.from], names[e.to], e.state, e.verdict, e.quality);
    }
    println!("refinement rejected: {:?}", outcome.refine_rejected);
    let poses = &outcome.poses;
    for k in 0..3 {
        println!("pose {}: {:?}", names[k], poses[k].is_some());
    }
    println!("\n=== {variant}: app-style placement quality (union, 1.5 mm grid) ===");
    let config = QualityConfig::for_sample(1.5);
    let sampled: Vec<PassCloud> = (0..3usize)
        .into_par_iter()
        .map(|k| {
            let points = downsample(&passes[k].points, config.sample_mm);
            let t = poses[k].unwrap_or_default();
            // project frame: keep points where they are; move by pose in the union below.
            PassCloud { points: transform_oriented(&points, &t), views: Vec::new(), support: None }
        })
        .collect();
    let _ = &sampled;
    for k in 0..3 {
        let Some(t) = poses[k] else { continue };
        let mut model = PassCloud::default();
        for (j, s) in sampled.iter().enumerate() {
            if j != k {
                model.points.extend_from_slice(&s.points);
            }
        }
        // The pass itself, in the project frame: its pose is t and evaluate applies transform.
        let q = evaluate(&passes[k], &model, &t, config);
        println!("{}: verdict {:?} q={:?}", names[k], q.verdict(), q);
        let (count, eigs, weak, centre, radius) = normal_matrix(&passes[k], &model, &t, config.sample_mm);
        println!("  pairs {count}, eigenvalues {:?}", eigs);
        println!("  weak motion: rot(rad*radius) [{:.4},{:.4},{:.4}] translation mm [{:.4},{:.4},{:.4}]", weak[0], weak[1], weak[2], weak[3], weak[4], weak[5]);
        for s in [-4.0f32, -3.0, -2.0, -1.0, 1.0, 2.0, 3.0, 4.0] {
            let delta = shift(&weak, centre, radius, s);
            let q = evaluate(&passes[k], &model, &scancraft_align::compose(&delta, &t), config);
            println!("  slide {s:+.0} mm: rmse {:.3} overlap {:.3} conflict {:.3} inliers {} verdict {:?}", q.rmse_mm, q.overlap, q.visibility_conflict, q.inliers, q.verdict());
        }
    }
    // Markers at the graph's poses and at the final poses (after the per-pass re-fit).
    let files = revo_cases::files();
    let marker_files: Vec<Vec<revo_cases::Marker>> = ["S2", "S3", "S1"].iter().map(|k| revo_cases::markers(&files[*k])).collect();
    let marker_s1 = |poses: &[Option<Transform>]| {
        let rel = scancraft_align::compose(&poses[2]?.inverse(), &poses[1]?); // S1 <- S3
        revo_cases::marker_agreement(&marker_files[1], &marker_files[2], &rel, &passes[1].points)
    };
    println!("\nweak (re-fit displacement > SLID_LIMIT_MM): {:?}", outcome.weak);
    println!("markers S1 <- S3 at the graph poses: {:?}", marker_s1(&outcome.graph_poses));
    println!("markers S1 <- S3 at the final poses: {:?}", marker_s1(poses));
    // Apply the re-fit the way the app's Align All does, to report the before/after markers.
    let mut applied = poses.clone();
    {
        let connected: Vec<usize> = (0..3).filter(|&k| poses[k].is_some()).collect();
        let inputs: Vec<scancraft_align::RefineInput> = connected.iter().map(|&k| scancraft_align::RefineInput { cloud: &passes[k], pose: poses[k].unwrap(), fixed: k == 0 }).collect();
        for r in scancraft_align::refit_free_passes(&inputs, &cfg()) {
            if r.slid() && r.fits_at_least_as_well() {
                applied[connected[r.index]] = Some(r.pose);
            }
        }
    }
    println!("markers S1 <- S3 with the app's re-fit applied: {:?}", marker_s1(&applied));
    {
        // The marker fit of the built-in verified transform itself.
        let (s2_to_s1, s3_to_s1) = revo_cases::truth();
        let _ = s2_to_s1;
        println!("markers S1 <- S3 under the built-in truth: {:?}", revo_cases::marker_agreement(&marker_files[1], &marker_files[2], &s3_to_s1, &passes[1].points));
    }
    // The app's joint refinement and its keep/reject rule (`apps/scancraft/src/alignment.rs`).
    {
        let inputs: Vec<scancraft_align::RefineInput> = (0..3).map(|k| scancraft_align::RefineInput { cloud: &passes[k], pose: poses[k].unwrap(), fixed: k == 0 }).collect();
        let r = scancraft_align::refine_global(&inputs, &cfg());
        let pair_q = |poses: &[Option<Transform>], a: usize, b: usize| {
            let rel = scancraft_align::compose(&poses[b].unwrap().inverse(), &poses[a].unwrap());
            evaluate(&passes[a], &passes[b], &rel, QualityConfig::for_sample(1.5))
        };
        let mut before_v: Vec<f32> = Vec::new();
        let mut after_v: Vec<f32> = Vec::new();
        let mut worse = false;
        for e in &r.edges {
            let qb = pair_q(poses, e.a, e.b);
            let qa = pair_q(&r.poses.iter().map(|t| Some(*t)).collect::<Vec<_>>(), e.a, e.b);
            let rank = |q: scancraft_align::Quality| match q.verdict() { scancraft_align::Verdict::Good => 0, scancraft_align::Verdict::Fair => 1, _ => 2 };
            worse |= rank(qa) > rank(qb) || (qa.contradicted() && !qb.contradicted());
            before_v.push(if qb.rmse_mm.is_finite() { qb.rmse_mm } else { f32::NAN });
            after_v.push(if qa.rmse_mm.is_finite() { qa.rmse_mm } else { f32::NAN });
        }
        let mut med = |mut v: Vec<f32>| { v.retain(|x| !x.is_nan()); v.sort_by(f32::total_cmp); if v.is_empty() { 0.0 } else { v[v.len() / 2] } };
        let (mb, ma) = (med(before_v), med(after_v));
        println!("
app joint refinement: median pair RMS {mb:.3} -> {ma:.3} mm, any edge worse {worse} -> kept {}", !(ma > mb * 1.01 + 0.005 || worse));
        // Would the refit then still flag S1?
        let mut joint: Vec<Option<Transform>> = r.poses.iter().map(|t| Some(*t)).collect();
        let inputs2: Vec<scancraft_align::RefineInput> = (0..3).map(|k| scancraft_align::RefineInput { cloud: &passes[k], pose: joint[k].unwrap(), fixed: k == 0 }).collect();
        if !(ma > mb * 1.01 + 0.005 || worse) {
            for rf in scancraft_align::refit_free_passes(&inputs2, &cfg()) {
                println!("  after the kept joint refinement: pass {} re-fit slides {:.3} mm", names[2 - rf.index], rf.slid_mm);
            }
        } else {
            let _ = &mut joint;
            println!("  (joint refinement rejected; the per-pass re-fit on the graph poses is the one above)");
        }
    }

    // The S1 <-> S3 pair alone, same measure.
    for (a, b) in [(2usize, 1usize)] {
        let Some(ta) = poses[a] else { continue };
        let Some(tb) = poses[b] else { continue };
        let rel = scancraft_align::compose(&tb.inverse(), &ta);
        let q = evaluate(&passes[a], &passes[b], &rel, QualityConfig::for_sample(1.0));
        println!("\npair {} -> {} (1 mm): verdict {:?} q={:?}", names[a], names[b], q.verdict(), q);
        let (count, eigs, weak, _, _) = normal_matrix(&passes[a], &passes[b], &rel, 1.0);
        println!("  pairs {count}, eigenvalues {:?}", eigs);
        println!("  weak motion: rot(rad*radius) [{:.4},{:.4},{:.4}] translation mm [{:.4},{:.4},{:.4}]", weak[0], weak[1], weak[2], weak[3], weak[4], weak[5]);
    }
}

/// (pairs, ascending eigenvalues, weakest eigvec) of the point-to-plane normal matrix over the
/// same matches `evaluate` uses.
/// The rigid motion of a unit step `s` (mm) along the eigenvector `v` = [rotation*radius; translation].
fn shift(v: &[f32; 6], c: Vec3, radius: f32, s: f32) -> Transform {
    let a = Vec3::new(v[0], v[1], v[2]) * (s / radius);
    let t = Vec3::new(v[3], v[4], v[5]) * s;
    let r = glam::Quat::from_scaled_axis(a);
    scancraft_align::rigid(r, c - r * c + t)
}

fn normal_matrix(source: &PassCloud, target: &PassCloud, transform: &Transform, sample_mm: f32) -> (usize, [f32; 6], [f32; 6], Vec3, f32) {
    let src = downsample(&source.points, sample_mm);
    let tgt = downsample(&target.points, sample_mm);
    let index = Index::new(tgt.iter().map(|p| p.0).collect());
    let m = transform.to_mat4();
    let gate = (1.5 * sample_mm).max(1.5);
    let gate_sq = gate * gate;
    let shell = 10.0f32;
    let reach_sq = gate_sq + shell * shell;
    let matches: Vec<(Vec3, Vec3)> = src
        .par_iter()
        .filter_map(|&(p, n)| {
            let pw = m.transform_point3(p);
            let nw = transform.rotation * n;
            let (d, i) = index.nearest(pw)?;
            let (_q, nt) = tgt[i];
            if d <= gate_sq && nw.dot(nt) > 0.5 {
                return Some((pw, nt));
            }
            if d > reach_sq {
                return None;
            }
            index
                .nearest_n(pw, 8)
                .into_iter()
                .filter_map(|(_, j)| {
                    let (q, nt) = tgt[j];
                    if nw.dot(nt) >= -0.5 {
                        return None;
                    }
                    let v = pw - q;
                    let offset = nt.dot(v);
                    let side = (v - nt * offset).length();
                    (offset.abs() <= shell && side <= gate).then_some((side, nt))
                })
                .min_by(|a, b| a.0.total_cmp(&b.0))
                .map(|(_, nt)| (pw, nt))
        })
        .collect();
    let n = matches.len().max(1) as f64;
    let c = matches.iter().map(|m| m.0.as_dvec3()).sum::<glam::DVec3>() / n;
    let radius = (matches.iter().map(|m| (m.0.as_dvec3() - c).length_squared()).sum::<f64>() / n).sqrt().max(1e-6);
    let mut h = [[0.0f64; 6]; 6];
    for (p, nt) in &matches {
        let nt = nt.as_dvec3();
        let r = (p.as_dvec3() - c).cross(nt) / radius;
        let j = [r.x, r.y, r.z, nt.x, nt.y, nt.z];
        for a in 0..6 {
            for b in 0..6 {
                h[a][b] += j[a] * j[b] / n;
            }
        }
    }
    let mut nmat = [[0.0f64; 3]; 3];
    for (_, nt) in &matches {
        let nt = nt.as_dvec3();
        for a in 0..3 {
            for b in 0..3 {
                nmat[a][b] += nt[a] * nt[b] / n;
            }
        }
    }
    let (neigs, nvecs) = sym_eigen(nmat);
    let mut norder: Vec<usize> = (0..3).collect();
    norder.sort_by(|&a, &b| neigs[a].total_cmp(&neigs[b]));
    println!("  normal-covariance eigenvalues [{:.4},{:.4},{:.4}], weakest normal direction [{:.3},{:.3},{:.3}]", neigs[norder[0]], neigs[norder[1]], neigs[norder[2]], nvecs[norder[0]][0], nvecs[norder[0]][1], nvecs[norder[0]][2]);
    let (eigs, vecs) = sym_eigen(h);
    let mut order: Vec<usize> = (0..6).collect();
    order.sort_by(|&a, &b| eigs[a].total_cmp(&eigs[b]));
    let mut out = [0f32; 6];
    for (slot, &k) in order.iter().enumerate() {
        out[slot] = eigs[k] as f32;
    }
    (matches.len(), out, std::array::from_fn(|i| vecs[order[0]][i] as f32), c.as_vec3(), radius as f32)
}

/// Jacobi eigen-decomposition of a symmetric matrix: (eigenvalues, eigenvectors as columns).
fn sym_eigen<const N: usize>(mut a: [[f64; N]; N]) -> ([f64; N], [[f64; N]; N]) {
    let mut v = [[0.0f64; N]; N];
    for (i, row) in v.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    let scale: f64 = (0..N).flat_map(|i| (0..N).map(move |j| (i, j))).map(|(i, j)| a[i][j] * a[i][j]).sum::<f64>().max(1e-300);
    for _ in 0..100 {
        let off: f64 = (0..N).flat_map(|i| (i + 1..N).map(move |j| (i, j))).map(|(i, j)| a[i][j] * a[i][j]).sum();
        if off <= 1e-30 * scale {
            break;
        }
        for p in 0..N {
            for q in p + 1..N {
                if a[p][q].abs() < 1e-300 {
                    continue;
                }
                let theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
                let t = theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt());
                let c = 1.0 / (t * t + 1.0).sqrt();
                let s = t * c;
                for row in a.iter_mut() {
                    let (kp, kq) = (row[p], row[q]);
                    row[p] = c * kp - s * kq;
                    row[q] = s * kp + c * kq;
                }
                let (top, bottom) = a.split_at_mut(q);
                for (pk, qk) in top[p].iter_mut().zip(bottom[0].iter_mut()) {
                    (*pk, *qk) = (c * *pk - s * *qk, s * *pk + c * *qk);
                }
                for row in v.iter_mut() {
                    let (kp, kq) = (row[p], row[q]);
                    row[p] = c * kp - s * kq;
                    row[q] = s * kp + c * kq;
                }
            }
        }
    }
    (std::array::from_fn(|i| a[i][i]), std::array::from_fn(|i| std::array::from_fn(|j| v[i][j])))
}

/// The app's refinement settings.
fn cfg() -> scancraft_align::RefineConfig {
    scancraft_align::RefineConfig { sample_mm: 1.5, huber_mm: Some(1.0), shell: true, ..Default::default() }
}
