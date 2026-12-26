//! Fine relief through the surfel fusion (2026-12-12, "why is the Full-field logo soft").
//!
//! A flat face with a 0.16 mm deep, 2.5 mm wide groove, seen in many frames with Full-field-like
//! noise (0.2 mm per pixel, 0.4 mm pixels, per-frame pose offsets as measured on a handheld
//! Full-field + Marker scan), fed through the real `SurfaceModel`. Prints, per case, the noise
//! of the fused surface in 0.5 mm cells, the groove depth and depth/noise, next to the plain mean
//! of the same input points (what averaging could reach). On the real scan the fused result gave
//! depth/noise 1.7 while the plain mean of the same frames gave 9.7.
//!
//! `cargo test --release -p scancraft-slam --test fine_relief_fusion -- --ignored --nocapture`

#[test]
#[ignore = "measurement"]
fn fine_relief_through_the_fusion() {
    use scancraft_core::Vec3;
    use scancraft_slam::{SurfaceFilter, SurfaceModel};
    struct Rng(u64);
    impl Rng {
        fn u(&mut self) -> f32 {
            self.0 ^= self.0 << 13;
            self.0 ^= self.0 >> 7;
            self.0 ^= self.0 << 17;
            ((self.0 >> 11) as f64 / (1u64 << 53) as f64) as f32
        }
        fn n(&mut self) -> f32 {
            let (a, b) = (self.u().max(1e-9), self.u());
            (-2.0 * a.ln()).sqrt() * (std::f32::consts::TAU * b).cos()
        }
    }
    let truth = |x: f32| if x.abs() < 1.25 { -0.16 } else { 0.0 };
    let cases: &[(&str, f32, f32, f32, f32, f32, f32, usize)] = &[
        // name, px noise, frame offset, lateral, normal noise deg, merge mm, voxel, frames
        ("device noise only", 0.20, 0.0, 0.0, 0.0, 2.0, 0.3, 150),
        ("device noise + normal noise 12deg", 0.20, 0.0, 0.0, 12.0, 2.0, 0.3, 150),
        ("+ frame offset 0.2 (measured)", 0.20, 0.2, 0.0, 12.0, 2.0, 0.3, 150),
        ("+ lateral 0.48 (measured) = FF today", 0.20, 0.2, 0.48, 12.0, 2.0, 0.3, 150),
        ("FF today, merge 0", 0.20, 0.2, 0.48, 12.0, 0.0, 0.3, 150),
        ("FF today, voxel 0.5", 0.20, 0.2, 0.48, 12.0, 2.0, 0.5, 150),
        ("perfect poses, device noise, normal noise", 0.20, 0.0, 0.0, 12.0, 2.0, 0.3, 150),
        ("laser-like px noise 0.05, offset 0.05", 0.05, 0.05, 0.1, 3.0, 2.0, 0.3, 150),
        ("FF today, 40 frames", 0.20, 0.2, 0.48, 12.0, 2.0, 0.3, 40),
    ];
    println!("case | surfels/mm2 | count p50 | flat robust sigma | cell std 0.5 | groove depth | depth/noise | plain-mean cell std | plain-mean depth/noise");
    for (ci, &(name, spx, soff, slat, snd, merge, voxel, frames)) in cases.iter().enumerate() {
        let dense = SurfaceFilter { merge_along_normal_mm: merge, min_observations: 3, ..SurfaceFilter::default() };
        for (rules, filter) in [("dense marker rules", dense), ("one layer", SurfaceFilter::default().one_layer())] {
        let mut rng = Rng(0x9E3779B97F4A7C15 ^ (ci as u64 + 1) * 7919);
        let mut m = SurfaceModel::new(voxel, filter);
        let n_cells = 40usize; // 20 mm / 0.5
        let mut sum = vec![0f64; n_cells * n_cells];
        let mut cnt = vec![0f64; n_cells * n_cells];
        for _ in 0..frames {
            let (ox, oy, oz) = (rng.n() * slat, rng.n() * slat, rng.n() * soff);
            let th = rng.u() * std::f32::consts::TAU;
            let (c, s) = (th.cos(), th.sin());
            let (px, py) = (rng.u() * 0.4, rng.u() * 0.4);
            // pixels on a 0.4 mm grid in a rotated frame, covering +-10 mm
            let mut pts = Vec::new();
            for i in -36..=36 {
                for j in -36..=36 {
                    let (a, b) = (i as f32 * 0.4 + px, j as f32 * 0.4 + py);
                    let (x, y) = (c * a - s * b, s * a + c * b);
                    if x.abs() > 10.0 || y.abs() > 10.0 {
                        continue;
                    }
                    let zt = truth(x);
                    // placed with the frame's pose error
                    let p = Vec3::new(x + ox, y + oy, zt + oz + rng.n() * spx);
                    let tilt = snd.to_radians();
                    let n = Vec3::new(rng.n() * tilt, rng.n() * tilt, 1.0).normalize();
                    pts.push((p, n));
                }
            }
            // per-frame thinning at the fusion voxel, as Tracker::store_frame does
            let vm = scancraft_slam::VoxelMap::from_points(voxel, pts.iter().copied());
            let placed: Vec<_> = vm.surfels().iter().map(|s| (s.position, s.normal, 1.0)).collect();
            m.insert_frame(&placed, None);
            for (p, _) in &pts {
                let (ix, iy) = (((p.x + 10.0) / 0.5) as isize, ((p.y + 10.0) / 0.5) as isize);
                if ix >= 0 && iy >= 0 && (ix as usize) < n_cells && (iy as usize) < n_cells {
                    sum[iy as usize * n_cells + ix as usize] += p.z as f64;
                    cnt[iy as usize * n_cells + ix as usize] += 1.0;
                }
            }
        }
        m.refresh();
        let out = m.output_surfels();
        let inner: Vec<_> = out.iter().filter(|s| s.position.x.abs() < 8.0 && s.position.y.abs() < 8.0).collect();
        let flat: Vec<f32> = inner.iter().filter(|s| s.position.x.abs() > 2.5).map(|s| s.position.z).collect();
        let med = |v: &mut Vec<f32>| {
            v.sort_by(|a, b| a.partial_cmp(b).unwrap());
            if v.is_empty() { f32::NAN } else { v[v.len() / 2] }
        };
        let mut f2 = flat.clone();
        let fm = med(&mut f2);
        let mut dev: Vec<f32> = flat.iter().map(|z| (z - fm).abs()).collect();
        let rs = 1.4826 * med(&mut dev);
        let mut counts: Vec<f32> = inner.iter().map(|s| s.count as f32).collect();
        let cmed = med(&mut counts);
        // 0.5 mm cells: median of surfel heights
        let mut cells: Vec<Vec<f32>> = vec![Vec::new(); n_cells * n_cells];
        for s in &out {
            let (ix, iy) = (((s.position.x + 10.0) / 0.5) as isize, ((s.position.y + 10.0) / 0.5) as isize);
            if ix >= 0 && iy >= 0 && (ix as usize) < n_cells && (iy as usize) < n_cells {
                cells[iy as usize * n_cells + ix as usize].push(s.position.z);
            }
        }
        let cell_stats = |vals: &dyn Fn(usize) -> Option<f32>| {
            let (mut flat, mut groove) = (Vec::new(), Vec::new());
            for iy in 4..36 {
                for ix in 4..36 {
                    let x = (ix as f32 + 0.5) * 0.5 - 10.0;
                    if let Some(v) = vals(iy * n_cells + ix) {
                        if x.abs() > 2.5 {
                            flat.push(v);
                        } else if x.abs() < 0.75 {
                            groove.push(v);
                        }
                    }
                }
            }
            let mut f2 = flat.clone();
            let fm = med(&mut f2);
            let sd = (flat.iter().map(|v| (v - fm).powi(2)).sum::<f32>() / flat.len().max(1) as f32).sqrt();
            let mut g2 = groove.clone();
            let depth = fm - med(&mut g2);
            (sd, depth)
        };
        let (sd_s, dep_s) = cell_stats(&|i| {
            let mut v = cells[i].clone();
            if v.is_empty() { None } else { Some(med(&mut v)) }
        });
        let (sd_m, dep_m) = cell_stats(&|i| if cnt[i] > 0.0 { Some((sum[i] / cnt[i]) as f32) } else { None });
        let area = 16.0 * 16.0;
        println!("{name}, {rules} | {:.1} | {:.0} | {:.3} | {:.3} | {:.3} | {:.2} | {:.4} | {:.1}", inner.len() as f32 / area, cmed, rs, sd_s, dep_s, dep_s / sd_s, sd_m, dep_m / sd_m);
        }
    }
}
