//! Offline cue comparison for docs/reports/2026-12-26-universal-tracking.md.
//! cargo run --release -j 4 -p scancraft-pipeline --example universal_tracking -- gap 1
//! No scanner. One immutable input for all trackers. Only the scorer sees the truth.

#[allow(dead_code)]
#[path = "track_bench/metrics.rs"]
mod metrics;
#[allow(dead_code)]
#[path = "track_bench/noise.rs"]
mod noise;

use glam::{DMat2, DVec2, DVec3, Vec3};
use metrics::{pose_error, Pose, Shape, BAD_DEG, BAD_MM};
use scancraft_core::{DepthMap, SensorFrame};
use scancraft_driver::mock::{MockDevice, MockMotion, MOCK_MARKERS};
use scancraft_driver::{ScanConfig, TrackingMode, TurntableMode};
use scancraft_markers::MarkerMap;
use scancraft_pipeline::{
    pipeline_with, GlobalMarkerStep, PipelineOptions, TurntableRegion, TurntableState,
};
use scancraft_slam::{HintKind, Tracker, TrackerConfig, TrackingState};
use std::time::Instant;

const N: usize = 32;
const CASES: [&str; 12] = [
    "round", "print", "few", "gap", "mixed", "grey", "close", "trap", "exit", "reverse", "block",
    "alone",
];

struct Input {
    frame: SensorFrame,
    truth: Pose,
    // Clean rays hitting the outside of the part, excluding platter and room.
    rays: Vec<DVec3>,
}

// Translation parallel to an unbounded page. Each RGB texel moves 4 pixels left
// per step, including newly exposed print. The mock colour baseline is constant.
fn print(frame: &mut SensorFrame, k: usize) -> Pose {
    let d = frame.depth.as_mut().unwrap();
    d.data.fill((300.0 / d.scale_mm).round() as u16);
    let im = &mut frame.color.as_mut().unwrap().image;
    for (i, pixel) in im.data.as_chunks_mut::<3>().0.iter_mut().enumerate() {
        let x = i % im.width as usize + 4 * k;
        let y = i / im.width as usize;
        let ink = noise::mix(&[(x / 11) as u64, (y / 11) as u64]);
        pixel.fill(if ink.is_multiple_of(3) { 40 } else { 205 });
    }
    Pose {
        t: DVec3::X * (4.0 * k as f64 * 300.0 / d.intrinsics.unwrap().fx as f64),
        ..Pose::IDENTITY
    }
}

// An alternative to stickers on the rotating fixture. The front of mock.rs's
// block faces both cameras throughout this short arc. Stickers affect IR only.
fn block_stickers() -> [Vec3; 7] {
    let q = glam::Quat::from_rotation_z(22f32.to_radians());
    [
        (-11., 8.),
        (6., 6.),
        (-3., 17.),
        (12., 21.),
        (-12., 28.),
        (2., 33.),
        (12., 42.),
    ]
    .map(|(x, z)| Vec3::new(-62., -14., 0.) + q * Vec3::new(x, -15., z))
}

fn paint_block(frame: &mut SensorFrame, truth: Pose) {
    let ir = frame.ir.as_mut().unwrap();
    let rig = ir.rig.as_ref().unwrap();
    let k = rig.intrinsics;
    let camera = truth.inverse();
    let n =
        (camera.q * (glam::DQuat::from_rotation_z(22f64.to_radians()) * DVec3::NEG_Y)).as_vec3();
    for centre in block_stickers() {
        let p = camera.apply(centre.as_dvec3()).as_vec3();
        for (im, baseline, offset) in [
            (&mut ir.left, 0., 0.),
            (
                ir.right.as_mut().unwrap(),
                rig.baseline_mm,
                rig.disparity_offset_px,
            ),
        ] {
            let c = p - Vec3::X * baseline;
            let u = (k.cx + offset + k.fx * c.x / c.y).round() as usize;
            let v = (k.cy - k.fy * c.z / c.y).round() as usize;
            assert!(n.dot(c) < 0.);
            if baseline == 0. {
                let depth = frame
                    .depth
                    .as_ref()
                    .unwrap()
                    .get_depth_mm(u as u32, v as u32)
                    .unwrap();
                assert!(
                    (depth - c.y).abs() < 1.,
                    "block sticker hidden or outside face"
                );
            }
            let width = im.width as usize;
            for y in v - 18..=v + 18 {
                for x in u - 18..=u + 18 {
                    let i = y * width + x;
                    let mut sum = 0u32;
                    for sub in 0..9 {
                        let dx = (sub % 3 - 1) as f32 / 3.;
                        let dy = (sub / 3 - 1) as f32 / 3.;
                        let ray = Vec3::new(
                            (x as f32 + dx - k.cx - offset) / k.fx,
                            1.,
                            (k.cy - y as f32 - dy) / k.fy,
                        );
                        let d = (ray * (n.dot(c) / n.dot(ray))).distance(c);
                        sum += if d <= 3. {
                            250
                        } else if d <= 4.5 {
                            12
                        } else {
                            im.data[i] as u32
                        };
                    }
                    im.data[i] = ((sum + 4) / 9) as u8;
                }
            }
        }
    }
}

fn render(case: &str, seed: u64, config: &ScanConfig) -> Vec<Input> {
    let motion = MockMotion {
        smooth_textured_vase: matches!(case, "round" | "trap" | "reverse" | "close"),
        spin_cue_only_on_object: matches!(case, "round" | "grey" | "close" | "block" | "alone"),
        table_markers: if matches!(case, "mixed" | "block") {
            26
        } else {
            0
        },
        ..if case == "close" {
            // Short SC2 from tests/colour_geometry.rs.
            MockMotion {
                turntable_step_rad: 0.25f32.to_radians(),
                vase_offset_mm: [40., 0.],
                texture_cell_mm: 12.,
                texture_contrast: 0.2,
                static_clutter: true,
                camera_distance_mm: Some(150.),
                ..MockMotion::default()
            }
        } else {
            MockMotion::default()
        }
    };
    (0..N)
        .map(|k| {
            // Out and back while the markers are absent. Time still increases.
            let view = if case == "reverse" {
                match k {
                    16..=20 => 31 - k,
                    21.. => k - 9,
                    _ => k,
                }
            } else {
                k
            };
            let mut frame = MockDevice::scan_frame(config, &motion, view as u64 + 1);
            frame.frame_index = k as u64 + 1;
            frame.timestamp_ms = frame.frame_index * motion.period_ms;
            frame.color.as_mut().unwrap().timestamp_ms = frame.timestamp_ms;
            frame.imu = None;
            let truth = if case == "print" {
                print(&mut frame, k)
            } else {
                Pose::of(&MockDevice::scan_truth(config, &motion, view as u64 + 1))
            };
            if matches!(case, "block" | "alone") {
                paint_block(&mut frame, truth);
            }
            // Isolate sticker availability in the IR channel. The RGB and depth
            // pictures stay unchanged while the IR field of view narrows.
            let ir = frame.ir.as_mut().unwrap();
            for im in [&mut ir.left, ir.right.as_mut().unwrap()] {
                if case == "print"
                    || (matches!(case, "gap" | "trap" | "reverse") && (12..20).contains(&k))
                {
                    im.data.fill(100);
                } else if case == "few" || case == "exit" {
                    let width = if case == "few" {
                        220
                    } else {
                        640usize.saturating_sub(80 * k.saturating_sub(12))
                    };
                    for row in im.data.chunks_exact_mut(im.width as usize) {
                        row[width..].fill(100);
                    }
                }
            }
            if matches!(case, "round" | "grey" | "trap" | "reverse") {
                frame.color.as_mut().unwrap().image.data.fill(127);
            }
            let d = frame.depth.as_ref().unwrap();
            let p = d.intrinsics.unwrap();
            let mut rays = Vec::new();
            for y in (0..d.height).step_by(12) {
                for x in (0..d.width).step_by(12) {
                    if let Some(z) = d.get_depth_mm(x, y) {
                        let r =
                            Vec3::new((x as f32 - p.cx) / p.fx, 1., (p.cy - y as f32) / p.fy) * z;
                        let hit = truth.apply(r.as_dvec3());
                        if case == "print"
                            || (hit.z > 3.
                                && !metrics::is_scenery(hit)
                                && shape(case).distance(hit) < 1.)
                        {
                            rays.push(r.as_dvec3());
                        }
                    }
                }
            }
            assert!(!rays.is_empty());
            if seed != 0 {
                noise::apply(&mut frame, seed, k as u64);
            }
            Input { frame, truth, rays }
        })
        .collect()
}

fn shape(case: &str) -> Shape {
    match case {
        "round" | "trap" | "reverse" => Shape::SmoothVase,
        "close" => Shape::CloseVase,
        _ => Shape::Desk,
    }
}

// Veto an apparently good shape fit on a body of revolution. Project the
// observed side normals onto the support plane. If they meet near one common
// axis, a spin about that axis hardly moves the surface along its normals.
// No axis or turn rate is used to place the frame.
fn spin_lever(d: &DepthMap, region: TurntableRegion) -> f64 {
    let k = d.intrinsics.unwrap();
    let ray = |x: u32, y: u32| {
        let z = d.get_depth_mm(x, y)?;
        Some(Vec3::new((x as f32 - k.cx) / k.fx, 1., (k.cy - y as f32) / k.fy) * z)
    };
    let u = region.normal.any_orthonormal_vector();
    let v = region.normal.cross(u);
    let xy = |p: Vec3| DVec2::new(p.dot(u) as f64, p.dot(v) as f64);
    let mut rows = Vec::new();
    let mut h = DMat2::ZERO;
    let mut b = DVec2::ZERO;
    for y in (8..d.height - 8).step_by(6) {
        for x in (8..d.width - 8).step_by(6) {
            let Some(p) = ray(x, y) else { continue };
            if !region.contains(p) || region.height_of(p) < 10. {
                continue;
            }
            let (Some(l), Some(r), Some(t), Some(bot)) =
                (ray(x - 8, y), ray(x + 8, y), ray(x, y - 8), ray(x, y + 8))
            else {
                continue;
            };
            if [l, r, t, bot].iter().any(|q| q.distance(p) > 12.) {
                continue;
            }
            let n = xy((r - l).cross(bot - t).normalize_or_zero());
            if n.length() < 0.6 {
                continue;
            }
            let a = n.perp().normalize();
            let z = xy(p - region.center).dot(a);
            rows.push((a, z));
            h += DMat2::from_cols(a * a.x, a * a.y);
            b += a * z;
        }
    }
    if rows.len() < 100 || h.determinant() < 1e-3 * h.x_axis.x.max(h.y_axis.y).powi(2) {
        return 0.;
    }
    let centre = h.inverse() * b;
    let mut residuals: Vec<_> = rows
        .iter()
        .map(|(a, z)| (a.dot(centre) - z).abs())
        .collect();
    residuals.sort_unstable_by(f64::total_cmp);
    residuals[residuals.len() / 2]
}

#[derive(Clone, Copy, Default)]
struct Observation {
    pose: Option<Pose>,
    cropped: bool,
    matches: usize,
    fixed_rgb: bool,
    spin_mm: f64,
    lost: bool,
}

fn track(case: &str, inputs: &[Input], config: ScanConfig) -> Vec<Observation> {
    let mut options = PipelineOptions::default();
    if config.tracking == TrackingMode::GlobalMarker {
        // Known reference layout, even when no sticker is in view. No frame poses supplied.
        let mut map = MarkerMap::new();
        if matches!(case, "block" | "alone") {
            for p in block_stickers() {
                map.add(p, 6.);
            }
        } else {
            for [x, y] in MOCK_MARKERS {
                map.add(Vec3::new(x, y, 0.), 6.);
            }
        }
        options.global_markers = GlobalMarkerStep::Track(map);
    }
    let (near, far) = if case == "close" {
        (80., 500. * 150. / 330.)
    } else {
        (150., 450.)
    };
    let mut pipeline = pipeline_with(&config, near, far, &options).unwrap();
    if case == "close" {
        pipeline.force_turntable_no_support(None);
    }
    let mut tracker = Tracker::with_config(TrackerConfig {
        fusion_voxel_mm: 0.8,
        imu_to_sensor: None,
        ..TrackerConfig::default()
    });
    let mut out = Vec::new();
    for input in inputs {
        let status = pipeline.process(&input.frame, &mut tracker);
        let lost = status
            .as_ref()
            .is_some_and(|s| s.state == TrackingState::Lost);
        let pose = status
            .filter(|s| matches!(s.state, TrackingState::Tracking | TrackingState::Slow))
            .map(|s| Pose::of(&s.current_pose));
        let estimator = pipeline.pose.as_ref();
        let matches = estimator.and_then(|e| e.marker_tracker()).map_or(0, |m| {
            let state = m.frame_state();
            if state.stale {
                0
            } else {
                state.tracking()
            }
        });
        let fixed_rgb = estimator
            .and_then(|e| e.colour_record())
            .is_some_and(|r| r.kind == Some(HintKind::Fixed));
        out.push(Observation {
            pose,
            cropped: pipeline.turntable_state() == Some(TurntableState::Cropped),
            matches,
            fixed_rgb,
            lost,
            // Only tested with a fixed scanner, so the region stays in sensor coordinates.
            spin_mm: if config.tracking == TrackingMode::Feature {
                pipeline
                    .turntable_region()
                    .map_or(0., |r| spin_lever(input.frame.depth.as_ref().unwrap(), r))
            } else {
                0.
            },
        });
    }
    tracker.flush();
    out
}

fn agrees(a: Pose, b: Pose) -> bool {
    let (deg, mm) = pose_error(&a, &b);
    deg <= 0.6 && mm <= 3.
}

// Shadow experiment only. Retain the growing Marker track's supported poses.
// Bridge short holes only if *measured* local motion on both shadow tracks
// agrees throughout and closes on the returning marker pose. Never interpolate.
fn combine(
    feature: &[Observation],
    color: &[Observation],
    markers: &[Observation],
    handheld: bool,
    check_spin: bool,
    check_leader: bool,
) -> Vec<Option<Pose>> {
    if handheld {
        // One rigid scene. Only a strong colour solution can place the page.
        // Confirm the origin with the next observation before counting it.
        return color
            .iter()
            .enumerate()
            .map(|(i, c)| {
                c.pose.filter(|_| {
                    c.fixed_rgb || (i == 0 && color[1].fixed_rgb && color[1].pose.is_some())
                })
            })
            .collect();
    }
    let mut out: Vec<_> = markers
        .iter()
        .map(|m| m.pose.filter(|_| m.matches >= 4))
        .collect();
    let anchors: Vec<_> = out
        .iter()
        .enumerate()
        .filter_map(|(i, p)| p.map(|x| (i, x)))
        .collect();
    // Choose once, from the first eight inputs. No marker world to enter
    // without repeated support. Feature and Color have a common first view.
    if anchors.iter().filter(|(i, _)| *i < 8).count() < 2 {
        return feature
            .iter()
            .zip(color)
            .map(|(f, c)| {
                let (a, b) = f.pose.zip(c.pose)?;
                (f.cropped && c.cropped && (!check_spin || f.spin_mm > 10.) && agrees(a, b))
                    .then_some(a)
            })
            .collect();
    }
    // A desk can outvote a small cluster on the part. On this offline
    // experiment reject the entire marker run on a credible conflict.
    if check_leader {
        let (a, origin) = anchors[0];
        let motion = |track: &[Observation], i: usize| {
            (track[a].cropped && track[i].cropped).then_some(())?;
            Some(origin.then(&track[a].pose?.inverse()).then(&track[i].pose?))
        };
        for &(i, marker) in &anchors[1..] {
            if let Some((f, c)) = motion(feature, i).zip(motion(color, i)) {
                if feature[a].spin_mm > 10.
                    && feature[i].spin_mm > 10.
                    && agrees(f, c)
                    && !agrees(f, marker)
                    && !agrees(c, marker)
                {
                    return vec![None; out.len()];
                }
            }
        }
    }
    for pair in anchors.windows(2) {
        let [(a, start), (b, end)] = [pair[0], pair[1]];
        if !(2..=9).contains(&(b - a)) {
            continue;
        }
        let relative = |track: &[Observation], i| {
            let o: Observation = track[i];
            (o.cropped && track[a].cropped).then_some(())?;
            Some(start.then(&track[a].pose?.inverse()).then(&o.pose?))
        };
        let ok = (a + 1..=b).all(|i| {
            let Some((f, c)) = relative(feature, i).zip(relative(color, i)) else {
                return false;
            };
            (!check_spin || feature[i].spin_mm > 10.)
                && agrees(f, c)
                && (i != b || (agrees(f, end) && agrees(c, end)))
        });
        if ok {
            for (i, pose) in out.iter_mut().enumerate().take(b).skip(a + 1) {
                *pose = relative(feature, i);
            }
        }
    }
    out
}

fn score(case: &str, name: &str, inputs: &[Input], poses: &[Option<Pose>], absolute: bool) {
    let mut anchor = absolute.then_some(Pose::IDENTITY);
    let (mut lost, mut wrong) = (0, 0);
    let (mut rot, mut trans) = (0f64, 0f64);
    let mut shifts = Vec::new();
    let mut distances = Vec::new();
    assert_eq!(poses.len(), inputs.len());
    for (input, pose) in inputs.iter().zip(poses) {
        let Some(p) = pose else {
            lost += 1;
            continue;
        };
        let got = anchor
            .get_or_insert_with(|| input.truth.then(&p.inverse()))
            .then(p);
        let (deg, mm) = pose_error(&got, &input.truth);
        rot = rot.max(deg);
        trans = trans.max(mm);
        wrong += usize::from(deg > BAD_DEG || mm > BAD_MM);
        for &r in &input.rays {
            let q = got.apply(r);
            shifts.push(q.distance(input.truth.apply(r)));
            distances.push(if case == "print" {
                (q.y - 300.).abs()
            } else {
                shape(case).distance(q)
            });
        }
    }
    shifts.sort_unstable_by(f64::total_cmp);
    let p95 = shifts
        .get(shifts.len() * 95 / 100)
        .copied()
        .unwrap_or(f64::NAN);
    distances.sort_unstable_by(f64::total_cmp);
    let skin = distances
        .get(distances.len() * 95 / 100)
        .copied()
        .unwrap_or(f64::NAN);
    println!("{name:>12} {lost:2} {wrong:2} {rot:6.2} {trans:6.2} {p95:6.2} {skin:6.2}");
}

fn main() {
    use TrackingMode::*;
    let case = std::env::args().nth(1).expect("case name needed");
    let seed: u64 = std::env::args()
        .nth(2)
        .unwrap_or_else(|| "1".into())
        .parse()
        .unwrap();
    assert!(CASES.contains(&case.as_str()), "choose from {CASES:?}");
    let handheld = case == "print";
    let config = ScanConfig {
        tracking: Marker,
        color_texture: true,
        turntable_mode: if handheld {
            TurntableMode::HandheldFreeform
        } else {
            TurntableMode::TurntableContinuous
        },
        ..ScanConfig::default()
    };
    let start = Instant::now();
    let inputs = render(&case, seed, &config);
    println!("{case} seed={seed} n={N} missing wrong max_deg max_mm shift_p95_mm skin_p95_mm");
    let [f, c, m, _g] = [Feature, Color, Marker, GlobalMarker].map(|tracking| {
        let observations = track(
            &case,
            &inputs,
            ScanConfig {
                tracking,
                color_texture: false,
                ..config.clone()
            },
        );
        let poses: Vec<_> = observations.iter().map(|o| o.pose).collect();
        score(
            &case,
            &format!("{tracking:?}"),
            &inputs,
            &poses,
            tracking == GlobalMarker,
        );
        println!(
            "  explicit Lost: {}",
            observations.iter().filter(|o| o.lost).count()
        );
        observations
    });
    println!(
        "spin lever mm {:?}",
        f.iter()
            .map(|o| o.spin_mm.round() as i32)
            .collect::<Vec<_>>()
    );
    for (name, spin, leader) in [
        ("NoSpinVeto", false, true),
        ("NoLeaderVeto", true, false),
        ("Combined", true, true),
    ] {
        score(
            &case,
            name,
            &inputs,
            &combine(&f, &c, &m, handheld, spin, leader),
            false,
        );
    }
    println!(
        "marker support {:?}, fixed RGB {}, {:.2}s",
        m.iter().map(|o| o.matches).collect::<Vec<_>>(),
        c.iter().filter(|o| o.fixed_rgb).count(),
        start.elapsed().as_secs_f32()
    );
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reanchor_a_short_gap_but_never_fill_a_tail_or_an_unobserved_spin() {
        let local = |x: f64| Observation {
            pose: Some(Pose {
                t: x * DVec3::X,
                ..Pose::IDENTITY
            }),
            cropped: true,
            spin_mm: 15.,
            ..Observation::default()
        };
        let mut f: Vec<_> = (0..10).map(|i| local(i as f64)).collect();
        let mut m = vec![Observation::default(); 10];
        for i in [0, 1, 6] {
            m[i] = Observation {
                matches: 5,
                ..local(100. + i as f64)
            };
        }
        let c = f.clone();
        let p = combine(&f, &c, &m, false, true, true);
        assert_eq!(p[4], local(104.).pose);
        assert_eq!(p[7], None);
        f[3].spin_mm = 0.;
        assert_eq!(combine(&f, &c, &m, false, true, true)[4], None);
        f[3] = c[3];
        m[6].pose = local(120.).pose;
        assert!(combine(&f, &c, &m, false, true, true)
            .iter()
            .all(Option::is_none));
        assert!(combine(&f, &c, &m, false, true, false)[6].is_some());
        assert_eq!(combine(&f, &c, &m, false, true, true)[4], None);
    }
}
