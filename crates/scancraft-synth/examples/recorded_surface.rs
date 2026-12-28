//! Offline, trusted replay exports only. Run with the directory of a single pass as argument.
//! poses.txt contains id, translation xyz and quaternion xyzw per stored frame. Optional
//! truth.txt substitutes reference poses. Depth files use the format below. The companion
//! PLY files are the seven-float observation-count exports from the comparison harness.
use glam::{Quat, Vec3};
use scancraft_core::{DepthMap, Mesh, PinholeIntrinsics, Point3D, PointCloud, Transform};
use scancraft_mesh::solid::markers::{Marker, MarkerSource};
use scancraft_synth::app_pipeline::{self as app, AppSettings, PassMarker};
use scancraft_tsdf::{prepare_frame, CpuVolume, FrameParams, FrameTexels, SlotCounter, TsdfConfig};
use std::path::Path;

fn numbers(line: &str) -> Vec<f32> {
    line.split_whitespace()
        .map(|s| s.parse().unwrap())
        .collect()
}

// Little endian, seven floats (dimensions, scale, fx fy cx cy), input and matching
// point counts (u32), then raster order u16 depth with three signed normal bytes per
// measured pixel. A zero depth instead precedes a u16 run length of invalid pixels.
fn frame(dir: &Path, id: u64, pose: &Transform, cfg: &TsdfConfig) -> (FrameTexels, FrameParams) {
    let bytes = std::fs::read(dir.join(format!("{id}.dep"))).unwrap();
    let h: Vec<_> = bytes[..28]
        .chunks_exact(4)
        .map(|p| f32::from_le_bytes(p.try_into().unwrap()))
        .collect();
    let k = PinholeIntrinsics {
        fx: h[3],
        fy: h[4],
        cx: h[5],
        cy: h[6],
    };
    let (w, height) = (h[0] as u32, h[1] as u32);
    let mut data = vec![0u16; (w * height) as usize];
    let mut points = Vec::new();
    let (mut i, mut j) = (36, 0);
    let cos = 65f32.to_radians().cos();
    while i < bytes.len() {
        let z = u16::from_le_bytes([bytes[i], bytes[i + 1]]);
        i += 2;
        if z == 0 {
            j += u16::from_le_bytes([bytes[i], bytes[i + 1]]) as usize;
            i += 2;
            continue;
        }
        data[j] = z;
        let n = Vec3::new(
            bytes[i] as i8 as f32,
            bytes[i + 1] as i8 as f32,
            bytes[i + 2] as i8 as f32,
        )
        .normalize_or_zero();
        i += 3;
        if n != Vec3::ZERO {
            let ray = Vec3::new(
                ((j % w as usize) as f32 - k.cx) / k.fx,
                1.,
                (k.cy - (j / w as usize) as f32) / k.fy,
            );
            // Grazing pixels still provide free space and neighbours for the tangent check.
            let vote = if -ray.normalize().dot(n) >= cos {
                n
            } else {
                Vec3::ZERO
            };
            points.push((ray * (h[2] * z as f32), vote));
        }
        j += 1;
    }
    assert_eq!(j, data.len());
    let depth = DepthMap::new(w, height, h[2], data).with_intrinsics(k);
    let (f, p, s) = prepare_frame(&depth, &points, None, pose, cfg).unwrap();
    assert_eq!(s.matched, points.len());
    (f, p)
}

fn volume(dir: &Path, file: &str) -> Mesh {
    let cfg = TsdfConfig {
        voxel_mm: 0.4,
        ..TsdfConfig::offline()
    };
    let mut counter = SlotCounter::new(cfg.voxel_mm);
    let mut poses = Vec::new();
    for line in std::fs::read_to_string(dir.join(file)).unwrap().lines() {
        let (id, values) = line.split_once(' ').unwrap();
        let id = id.parse().unwrap();
        let a = numbers(values);
        let pose = Transform {
            translation: Vec3::from_slice(&a),
            rotation: Quat::from_xyzw(a[3], a[4], a[5], a[6]),
            scale: Vec3::ONE,
        };
        let (f, p) = frame(dir, id, &pose, &cfg);
        counter.add(&f, &p, &pose);
        poses.push((id, pose));
    }
    let plan = counter.finish(0);
    println!(
        "{} poses, {} slots, peak estimate {} bytes",
        poses.len(),
        plan.keys.len(),
        plan.peak.total()
    );
    let mut vol = CpuVolume::new(&plan, &cfg).unwrap();
    for (i, (id, pose)) in poses.into_iter().enumerate() {
        let (f, p) = frame(dir, id, &pose, &cfg);
        vol.integrate(&f, &p).unwrap();
        if i % 100 == 0 {
            println!("integrated {}", i + 1);
        }
    }
    let (out, stats) = scancraft_tsdf::mesh(&vol, &cfg);
    println!("{}", serde_json::to_string(&stats).unwrap());
    out.mesh
}

fn surfels(path: &Path) -> PointCloud {
    let bytes = std::fs::read(path).unwrap();
    let start = bytes
        .windows(11)
        .position(|s| s == b"end_header\n")
        .unwrap()
        + 11;
    assert_eq!((bytes.len() - start) % 28, 0);
    PointCloud::from_points(
        bytes[start..]
            .chunks_exact(28)
            .map(|p| {
                let a: [f32; 7] = std::array::from_fn(|i| {
                    f32::from_le_bytes(p[i * 4..i * 4 + 4].try_into().unwrap())
                });
                Point3D {
                    confidence: a[6],
                    ..Point3D::new([a[0], a[1], a[2]]).with_normal([a[3], a[4], a[5]])
                }
            })
            .collect(),
    )
}
fn reconstruct(dir: &Path, cloud: &PointCloud, fine: bool) -> Mesh {
    let map: Vec<_> = std::fs::read_to_string(dir.join("markers.txt"))
        .unwrap()
        .lines()
        .map(|line| {
            let a = numbers(line);
            let n = Vec3::from_slice(&a[3..]);
            PassMarker {
                centre: Vec3::from_slice(&a),
                normal: n.try_normalize(),
                radius_mm: (a[6] > 0.).then_some(a[6]),
            }
        })
        .collect();
    let normals = app::markers_on_surface(
        &map,
        cloud
            .points
            .iter()
            .map(|p| (Vec3::from(p.position), Vec3::from(p.normal))),
    );
    let markers: Vec<_> = map
        .iter()
        .zip(normals)
        .enumerate()
        .filter_map(|(i, (m, n))| {
            Some(Marker {
                id: format!("S0-M{i}"),
                center: m.centre,
                normal: n?,
                scan: Some(0),
                source: MarkerSource::List,
                radius_mm: m.radius_mm.unwrap_or_default(),
                score: 0.,
            })
        })
        .collect();
    let mut settings = AppSettings::imports(0);
    if fine {
        settings.cell_mm = 0.4;
    }
    println!(
        "{} points, {} listed markers",
        cloud.points.len(),
        markers.len()
    );
    app::reconstruct_with(cloud, &markers, app::defaults::MESH_SMOOTHNESS, &settings).mesh
}
fn main() {
    let arg = std::env::args_os().nth(1).expect("pass export directory");
    let dir = Path::new(&arg);
    for (prefix, poses, default) in [
        ("", "poses.txt", "fullfield_fused"),
        ("truth_", "truth.txt", "truth_default"),
    ] {
        if !dir.join(poses).exists() {
            continue;
        }
        for arm in ["default", "fine", "tsdf", "points"] {
            let start = std::time::Instant::now();
            let out = dir.join(format!("{prefix}{arm}_mesh.ply"));
            if out.exists() {
                continue;
            }
            let mesh = match arm {
                "tsdf" => volume(dir, poses),
                "points" => {
                    let (cloud, _) =
                        scancraft_io::load_ply(dir.join(format!("{prefix}tsdf_mesh.ply"))).unwrap();
                    let pts = cloud
                        .points
                        .iter()
                        .map(|v| Point3D::new(v.position).with_normal(v.normal))
                        .collect();
                    reconstruct(dir, &PointCloud::from_points(pts), false)
                }
                _ => {
                    let file = if arm == "fine" {
                        format!("{prefix}fine.ply")
                    } else {
                        format!("{default}.ply")
                    };
                    reconstruct(dir, &surfels(&dir.join(file)), arm == "fine")
                }
            };
            println!(
                "{prefix}{arm}: {} triangles in {:.2}s",
                mesh.triangles.len(),
                start.elapsed().as_secs_f32()
            );
            scancraft_io::save_mesh_ply_binary(&mesh, out).unwrap();
        }
    }
}
