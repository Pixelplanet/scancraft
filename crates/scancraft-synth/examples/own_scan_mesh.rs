//! Measures Reconstruct and Make Solid on real ScanCraft recordings (or synthetic scenes) with
//! the exact app chain (`app_pipeline::{app_settings, place, listed_markers, merge_with,
//! reconstruct_with, make_solid_with}`).
//!
//! Uses only library APIs shared between `dev` (`d0aad45`) and `agent/mesh-own-scans` (`03562cc`)
//! so the same source file builds unchanged in both worktrees.
//!
//! Subcommands:
//!   own_scan_mesh isolate <in.ply> <out.ply> [--preview <out.png>]
//!   own_scan_mesh fit --src <src.ply> --tgt <tgt.ply> --out <pose.txt>
//!       [--markers-src <json|mkf> --markers-tgt <json|mkf>]
//!       [--init <pose4x4.txt>] [--no-refine] [--refine-sample MM]
//!   own_scan_mesh measure
//!       (--pass <cloud.ply> [--light laser|fullfield|import] [--accuracy high|standard]
//!        [--markers <json|mkf>] [--pose <pose4x4.txt>])...
//!       [--ref <ref.ply> [--ref-pose <pose4x4.txt>]]
//!       [--truth-dir <scene_dir>] [--out-dir <dir>] [--no-solid]
//!
//! All 4x4 poses are written/read as 4 rows of 4 floating-point values (`target <- source`).

use std::collections::HashMap;
use std::io::Write as _;
use std::path::{Path, PathBuf};
use std::time::Instant;

use glam::{DVec3, IVec3, Mat3, Mat4, Quat, Vec3};
use rayon::prelude::*;
use scancraft_align::{
    align_markers, align_robust, refine_global, Marker as AlignMarker, MarkerPlacement, PassCloud,
    RefineConfig, RefineInput, RobustConfig,
};
use scancraft_core::{Mesh, Point3D, PointCloud, Transform};
use scancraft_driver::{AccuracyPreset, LightSource};
use scancraft_mesh::solid::markers::Marker;
use scancraft_synth::app_pipeline::{self as app, AppSettings, Isolation, PassData, PassMarker};
use scancraft_synth::eval::{
    self, outer_samples, topology, truth_samples, Context, MeshEval, Topology,
};
use scancraft_synth::loops::{boundary_loops, centroid, PointHash};
use scancraft_synth::realism::{patch_spread, PatchSpread};
use scancraft_synth::scene::CaptureSpec;
use scancraft_synth::score::MeshIndex;
use scancraft_synth::sdf::Rigid;
use scancraft_synth::write::Truth;
use serde::{Deserialize, Serialize};

const SAME_FACING_COS: f64 = 0.3;
const OUTER_RANGE_MM: f64 = 1.0;
const INNER_LAYER_MM: f64 = 0.25;
const SCAN_RADIUS_MM: f32 = 0.75;
const INVENTED_DIST_MM: f32 = 0.75;
const STICKER_EXCLUDE_MM: f32 = 6.6;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let Some(cmd) = args.first().map(String::as_str) else {
        eprintln!(
            "usage:\n  own_scan_mesh isolate <in.ply> <out.ply> [--preview <out.png>]\n  own_scan_mesh fit --src <s.ply> --tgt <t.ply> --out <pose.txt> [--markers-src M --markers-tgt M] [--init P] [--no-refine] [--refine-sample MM]\n  own_scan_mesh measure (--pass <p.ply> [--light laser|fullfield|import] [--accuracy high|standard] [--markers M] [--pose P])... [--ref R [--ref-pose RP]] [--truth-dir D] [--out-dir O] [--no-solid]"
        );
        std::process::exit(2);
    };
    let rest = &args[1..];
    let res = match cmd {
        "isolate" => cmd_isolate(rest),
        "fit" => cmd_fit(rest),
        "measure" => cmd_measure(rest),
        other => Err(format!("unknown subcommand: {other}")),
    };
    if let Err(e) = res {
        eprintln!("error: {e}");
        std::process::exit(1);
    }
}

// ------------------------------------------------------------------------------- I/O helpers

fn read_cloud(path: &Path) -> Result<Vec<Point3D>, String> {
    let scan = scancraft_io::import_scan(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let pts: Vec<Point3D> = scan
        .to_point_cloud()
        .points
        .into_iter()
        .filter(|q| q.position.iter().all(|v| v.is_finite()))
        .collect();
    Ok(pts)
}

fn read_markers_any(path: &Path) -> Result<Vec<PassMarker>, String> {
    let ext = path
        .extension()
        .and_then(|s| s.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    if ext == "mkf" {
        let m = scancraft_io::read_marker_framework(path)
            .map_err(|e| format!("{}: {e}", path.display()))?;
        Ok(m.iter().map(PassMarker::from_revo).collect())
    } else {
        let m = scancraft_io::project::read_markers(path)
            .map_err(|e| format!("{}: {e}", path.display()))?;
        Ok(m.into_iter()
            .map(|r| {
                let normal = r
                    .normal
                    .map(|n| Vec3::from_array(n).normalize_or_zero())
                    .filter(|n| n.length_squared() > 0.25);
                PassMarker {
                    centre: Vec3::from_array(r.centre),
                    normal,
                    radius_mm: r.radius_mm.filter(|v| *v > 0.0),
                }
            })
            .collect())
    }
}

fn write_cloud_ply(path: &Path, points: &[Point3D]) -> Result<(), String> {
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent).map_err(|e| e.to_string())?;
    }
    let mut w = std::io::BufWriter::new(
        std::fs::File::create(path).map_err(|e| format!("{}: {e}", path.display()))?,
    );
    write!(
        w,
        "ply\nformat binary_little_endian 1.0\nelement vertex {}\nproperty float x\nproperty float y\nproperty float z\nproperty float nx\nproperty float ny\nproperty float nz\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nproperty uchar alpha\nproperty float quality\nend_header\n",
        points.len()
    )
    .map_err(|e| e.to_string())?;
    for p in points {
        for c in p.position {
            w.write_all(&c.to_le_bytes()).map_err(|e| e.to_string())?;
        }
        for c in p.normal {
            w.write_all(&c.to_le_bytes()).map_err(|e| e.to_string())?;
        }
        let c = p.color;
        w.write_all(&[c.r, c.g, c.b, c.a])
            .map_err(|e| e.to_string())?;
        w.write_all(&p.confidence.to_le_bytes())
            .map_err(|e| e.to_string())?;
    }
    w.flush().map_err(|e| e.to_string())
}

fn vertex_normals(mesh: &Mesh) -> Vec<Vec3> {
    let mut n = vec![Vec3::ZERO; mesh.vertices.len()];
    for t in &mesh.triangles {
        let [a, b, c] = t
            .indices
            .map(|i| Vec3::from(mesh.vertices[i as usize].position));
        let fn_ = (b - a).cross(c - a);
        for &i in &t.indices {
            n[i as usize] += fn_;
        }
    }
    for v in &mut n {
        *v = v.normalize_or_zero();
    }
    n
}

/// Binary little-endian PLY with LF header and vertex normals (compatible with `solid_render`).
fn write_mesh_ply(path: &Path, mesh: &Mesh) -> Result<(), String> {
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent).map_err(|e| e.to_string())?;
    }
    let normals = vertex_normals(mesh);
    let mut w = std::io::BufWriter::new(
        std::fs::File::create(path).map_err(|e| format!("{}: {e}", path.display()))?,
    );
    write!(
        w,
        "ply\nformat binary_little_endian 1.0\nelement vertex {}\nproperty float x\nproperty float y\nproperty float z\nproperty float nx\nproperty float ny\nproperty float nz\nelement face {}\nproperty list uchar int vertex_indices\nend_header\n",
        mesh.vertices.len(),
        mesh.triangles.len()
    )
    .map_err(|e| e.to_string())?;
    for (v, n) in mesh.vertices.iter().zip(&normals) {
        for c in v.position {
            w.write_all(&c.to_le_bytes()).map_err(|e| e.to_string())?;
        }
        for c in n.to_array() {
            w.write_all(&c.to_le_bytes()).map_err(|e| e.to_string())?;
        }
    }
    for t in &mesh.triangles {
        w.write_all(&[3u8]).map_err(|e| e.to_string())?;
        for i in t.indices {
            w.write_all(&(i as i32).to_le_bytes())
                .map_err(|e| e.to_string())?;
        }
    }
    w.flush().map_err(|e| e.to_string())
}

fn read_pose4x4(path: &Path) -> Result<Transform, String> {
    let text =
        std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let vals: Vec<f64> = text
        .split_whitespace()
        .map(|s| s.parse::<f64>().map_err(|e| format!("{}: {s}: {e}", path.display())))
        .collect::<Result<Vec<_>, _>>()?;
    if vals.len() != 16 {
        return Err(format!(
            "{}: expected 16 floats for 4x4 pose, got {}",
            path.display(),
            vals.len()
        ));
    }
    let rot = Mat3::from_cols(
        Vec3::new(vals[0] as f32, vals[4] as f32, vals[8] as f32),
        Vec3::new(vals[1] as f32, vals[5] as f32, vals[9] as f32),
        Vec3::new(vals[2] as f32, vals[6] as f32, vals[10] as f32),
    );
    let q = Quat::from_mat3(&rot).normalize();
    let t = Vec3::new(vals[3] as f32, vals[7] as f32, vals[11] as f32);
    Ok(Transform {
        translation: t,
        rotation: q,
        scale: Vec3::ONE,
    })
}

fn write_pose4x4(path: &Path, t: &Transform) -> Result<(), String> {
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent).map_err(|e| e.to_string())?;
    }
    let m = Mat4::from_rotation_translation(t.rotation.normalize(), t.translation);
    let mut s = String::new();
    for r in 0..4 {
        let row = [
            m.col(0)[r] as f64,
            m.col(1)[r] as f64,
            m.col(2)[r] as f64,
            m.col(3)[r] as f64,
        ];
        s.push_str(&format!(
            "{:.17e} {:.17e} {:.17e} {:.17e}\n",
            row[0], row[1], row[2], row[3]
        ));
    }
    std::fs::write(path, s).map_err(|e| format!("{}: {e}", path.display()))
}

fn transform_mesh(mesh: &Mesh, t: &Transform) -> Mesh {
    let m = t.to_mat4();
    let mut out = mesh.clone();
    for v in &mut out.vertices {
        let p = m.transform_point3(Vec3::from(v.position));
        let n = (t.rotation * Vec3::from(v.normal)).normalize_or_zero();
        v.position = p.to_array();
        v.normal = n.to_array();
    }
    out
}

fn transform_oriented(pts: &[(Vec3, Vec3)], t: &Transform) -> Vec<(Vec3, Vec3)> {
    let m = t.to_mat4();
    pts.iter()
        .map(|&(p, n)| (m.transform_point3(p), (t.rotation * n).normalize_or_zero()))
        .collect()
}

// ------------------------------------------------------------------------------- minimal PNG

fn write_png(path: &Path, w: usize, h: usize, rgb: &[u8]) -> Result<(), String> {
    fn crc(data: &[u8]) -> u32 {
        let mut c = 0xffff_ffffu32;
        for &b in data {
            c ^= b as u32;
            for _ in 0..8 {
                c = if c & 1 != 0 {
                    0xedb8_8320 ^ (c >> 1)
                } else {
                    c >> 1
                };
            }
        }
        !c
    }
    let mut raw = Vec::with_capacity((w * 3 + 1) * h);
    for y in 0..h {
        raw.push(0u8);
        raw.extend_from_slice(&rgb[y * w * 3..(y + 1) * w * 3]);
    }
    let mut z = vec![0x78u8, 0x01];
    for (i, chunk) in raw.chunks(65535).enumerate() {
        let last = (i + 1) * 65535 >= raw.len();
        z.push(last as u8);
        z.extend_from_slice(&(chunk.len() as u16).to_le_bytes());
        z.extend_from_slice(&(!(chunk.len() as u16)).to_le_bytes());
        z.extend_from_slice(chunk);
    }
    let (mut a, mut b) = (1u32, 0u32);
    for &x in &raw {
        a = (a + x as u32) % 65521;
        b = (b + a) % 65521;
    }
    z.extend_from_slice(&((b << 16) | a).to_be_bytes());
    let mut out = vec![0x89, b'P', b'N', b'G', 0x0d, 0x0a, 0x1a, 0x0a];
    let mut chunk = |ty: &[u8], data: &[u8]| {
        out.extend_from_slice(&(data.len() as u32).to_be_bytes());
        let mut c = ty.to_vec();
        c.extend_from_slice(data);
        out.extend_from_slice(&c);
        out.extend_from_slice(&crc(&c).to_be_bytes());
    };
    let mut ihdr = Vec::new();
    ihdr.extend_from_slice(&(w as u32).to_be_bytes());
    ihdr.extend_from_slice(&(h as u32).to_be_bytes());
    ihdr.extend_from_slice(&[8, 2, 0, 0, 0]);
    chunk(b"IHDR", &ihdr);
    chunk(b"IDAT", &z);
    chunk(b"IEND", &[]);
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent).map_err(|e| e.to_string())?;
    }
    std::fs::write(path, out).map_err(|e| format!("{}: {e}", path.display()))
}

/// 3-panel orthographic preview: kept points in light grey, dropped points in muted red.
fn render_isolation_preview(
    path: &Path,
    points: &[Point3D],
    kept: &[bool],
) -> Result<(), String> {
    let panel = 640usize;
    let w = panel * 3;
    let h = panel;
    let mut img = vec![24u8; w * h * 3];
    let (mut lo, mut hi) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
    for p in points {
        let v = Vec3::from(p.position);
        lo = lo.min(v);
        hi = hi.max(v);
    }
    let centre = 0.5 * (lo + hi);
    let views: [(Vec3, Vec3, Vec3); 3] = [
        (Vec3::X, Vec3::Y, Vec3::NEG_Z), // XY (top)
        (Vec3::X, Vec3::Z, Vec3::Y),     // XZ (front)
        (Vec3::Y, Vec3::Z, Vec3::NEG_X), // YZ (side)
    ];
    for (vi, (right, up, dir)) in views.iter().enumerate() {
        let mut lo2 = glam::Vec2::splat(f32::MAX);
        let mut hi2 = glam::Vec2::splat(f32::MIN);
        for p in points {
            let d = Vec3::from(p.position) - centre;
            let q = glam::Vec2::new(d.dot(*right), d.dot(*up));
            lo2 = lo2.min(q);
            hi2 = hi2.max(q);
        }
        let span = (hi2 - lo2).max_element().max(1.0);
        let scale = (panel as f32 * 0.92) / span;
        let mid2 = 0.5 * (lo2 + hi2);
        let mut zb = vec![f32::MAX; panel * panel];
        // Draw dropped first slightly faded, then kept with z-buffer priority.
        for pass in 0..2 {
            let want_kept = pass == 1;
            for (p, &is_kept) in points.iter().zip(kept) {
                if is_kept != want_kept {
                    continue;
                }
                let d = Vec3::from(p.position) - centre;
                let px = ((d.dot(*right) - mid2.x) * scale + panel as f32 * 0.5) as i32;
                let py = (panel as f32 * 0.5 - (d.dot(*up) - mid2.y) * scale) as i32;
                let z = d.dot(*dir);
                if !(0..panel as i32).contains(&px) || !(0..panel as i32).contains(&py) {
                    continue;
                }
                let n = Vec3::from(p.normal).normalize_or_zero();
                let shade = 0.35 + 0.65 * n.dot(-*dir).abs();
                let base = if is_kept {
                    [220.0, 226.0, 232.0]
                } else {
                    [190.0, 62.0, 56.0]
                };
                for dy in 0..=1 {
                    for dx in 0..=1 {
                        let (xx, yy) = (px + dx, py + dy);
                        if xx < panel as i32 && yy < panel as i32 {
                            let idx = yy as usize * panel + xx as usize;
                            let bias = if is_kept { -0.05 } else { 0.0 };
                            if z + bias < zb[idx] {
                                zb[idx] = z + bias;
                                let o = (yy as usize * w + vi * panel + xx as usize) * 3;
                                img[o] = (base[0] * shade).clamp(0.0, 255.0) as u8;
                                img[o + 1] = (base[1] * shade).clamp(0.0, 255.0) as u8;
                                img[o + 2] = (base[2] * shade).clamp(0.0, 255.0) as u8;
                            }
                        }
                    }
                }
            }
        }
    }
    write_png(path, w, h, &img)
}

// ------------------------------------------------------------------------------- subcommand: isolate

fn cmd_isolate(args: &[String]) -> Result<(), String> {
    if args.len() < 2 {
        return Err("isolate needs <in.ply> <out.ply> [--preview <out.png>] [--table-cut] [--clip-plane px,py,pz,nx,ny,nz]".into());
    }
    let input = PathBuf::from(&args[0]);
    let output = PathBuf::from(&args[1]);
    let extra = &args[2..];
    let preview = flag_val(extra, "--preview").map(PathBuf::from);
    let table_cut = extra.iter().any(|a| a == "--table-cut");
    let clip_plane = flag_val(extra, "--clip-plane").map(|s| -> Result<(Vec3, Vec3), String> {
        let v: Vec<f32> = s
            .split(',')
            .map(|x| x.parse::<f32>().map_err(|e| format!("bad --clip-plane value '{x}': {e}")))
            .collect::<Result<Vec<_>, _>>()?;
        if v.len() != 6 {
            return Err("bad --clip-plane: expected px,py,pz,nx,ny,nz".into());
        }
        Ok((Vec3::new(v[0], v[1], v[2]), Vec3::new(v[3], v[4], v[5]).normalize_or_zero()))
    }).transpose()?;

    let points = read_cloud(&input)?;
    let mut pre_mask = vec![true; points.len()];
    if let Some((origin, normal)) = clip_plane {
        for (i, p) in points.iter().enumerate() {
            pre_mask[i] = (Vec3::from(p.position) - origin).dot(normal) >= 0.0;
        }
        let n_pre = pre_mask.iter().filter(|&&k| k).count();
        println!("  clip-plane: kept {n_pre} / {} points", points.len());
    } else if table_cut {
        let stride = (points.len() / 400_000).max(1);
        let pos_s: Vec<Vec3> = points.iter().step_by(stride).map(|p| Vec3::from(p.position)).collect();
        let nor_s: Vec<Vec3> = points.iter().step_by(stride).map(|p| Vec3::from(p.normal).normalize_or_zero()).collect();
        if let Some(fit) = scancraft_fusion::find_table(&pos_s, Some(&nor_s), &scancraft_fusion::SegmentConfig::default(), None) {
            for (i, p) in points.iter().enumerate() {
                pre_mask[i] = fit.plane.height_of(Vec3::from(p.position)) >= 1.0;
            }
            let n_pre = pre_mask.iter().filter(|&&k| k).count();
            println!(
                "  table-cut: found plane n=({:.3},{:.3},{:.3}) p=({:.1},{:.1},{:.1}), kept {n_pre} / {} points (height >= 1.0 mm)",
                fit.plane.normal.x, fit.plane.normal.y, fit.plane.normal.z, fit.plane.point.x, fit.plane.point.y, fit.plane.point.z, points.len()
            );
        } else {
            println!("  table-cut: no table plane found");
        }
    }

    let pre_idx: Vec<usize> = (0..points.len()).filter(|&i| pre_mask[i]).collect();
    let pre_pts: Vec<Point3D> = pre_idx.iter().map(|&i| points[i]).collect();
    let iso = app::isolate(&pre_pts);
    let mut final_mask = vec![false; points.len()];
    for (&oi, &k) in pre_idx.iter().zip(&iso.object) {
        final_mask[oi] = k;
    }
    let kept: Vec<Point3D> = points
        .iter()
        .zip(&final_mask)
        .filter_map(|(p, &k)| k.then_some(*p))
        .collect();
    let pct = 100.0 * kept.len() as f64 / points.len().max(1) as f64;
    let q_med = {
        let mut q: Vec<f32> = kept.iter().map(|p| p.confidence).collect();
        q.sort_by(f32::total_cmp);
        q.get(q.len() / 2).copied().unwrap_or(0.0)
    };
    println!(
        "isolate {}: {} -> {} points ({:.1}%), fallback={}, support={}, median quality={:.1}, {:.2}s",
        input.file_name().unwrap_or_default().to_string_lossy(),
        points.len(),
        kept.len(),
        pct,
        iso.fallback,
        iso.support
            .map_or("none".to_string(), |s| format!("n=({:.3},{:.3},{:.3}) d={:.2}", s.normal.x, s.normal.y, s.normal.z, s.d)),
        q_med,
        iso.seconds
    );
    write_cloud_ply(&output, &kept)?;
    if let Some(p) = preview {
        render_isolation_preview(&p, &points, &final_mask)?;
        println!("  preview: {}", p.display());
    }
    Ok(())
}

// ------------------------------------------------------------------------------- subcommand: fit

fn cmd_fit(args: &[String]) -> Result<(), String> {
    let src_path = PathBuf::from(flag_val(args, "--src").ok_or("fit needs --src")?);
    let tgt_path = PathBuf::from(flag_val(args, "--tgt").ok_or("fit needs --tgt")?);
    let out_path = PathBuf::from(flag_val(args, "--out").ok_or("fit needs --out")?);
    let m_src = flag_val(args, "--markers-src").map(PathBuf::from);
    let m_tgt = flag_val(args, "--markers-tgt").map(PathBuf::from);
    let init_path = flag_val(args, "--init").map(PathBuf::from);
    let no_refine = args.iter().any(|a| a == "--no-refine");
    let refine_sample: f32 = flag_val(args, "--refine-sample")
        .map(|s| s.parse().map_err(|e| format!("bad --refine-sample: {e}")))
        .transpose()?
        .unwrap_or(1.0);

    let to_pass_cloud = |pts: &[Point3D]| PassCloud {
        points: pts
            .iter()
            .map(|p| {
                (
                    Vec3::from(p.position),
                    Vec3::from(p.normal).normalize_or_zero(),
                )
            })
            .filter(|(p, n)| p.is_finite() && n.length_squared() > 0.25)
            .collect(),
        views: Vec::new(),
        support: None,
    };
    let src_pts = read_cloud(&src_path)?;
    let tgt_pts = read_cloud(&tgt_path)?;
    let src_cloud = to_pass_cloud(&src_pts);
    let tgt_cloud = to_pass_cloud(&tgt_pts);

    let init: Transform = if let (Some(ms), Some(mt)) = (m_src, m_tgt) {
        let s_raw = read_markers_any(&ms)?;
        let t_raw = read_markers_any(&mt)?;
        let to_am = |v: &[PassMarker]| -> Vec<AlignMarker> {
            v.iter()
                .map(|m| AlignMarker {
                    position: m.centre,
                    id: None,
                    placement: MarkerPlacement::OnObject,
                })
                .collect()
        };
        let (sa, ta) = (to_am(&s_raw), to_am(&t_raw));
        let al = align_markers(&sa, &ta, 1.5).map_err(|e| format!("align_markers: {e}"))?;
        let mut errs: Vec<f32> = al
            .matches
            .iter()
            .map(|&(i, j)| {
                al.transform
                    .transform_point3(sa[i].position)
                    .distance(ta[j].position)
            })
            .collect();
        errs.sort_by(f32::total_cmp);
        let med = errs.get(errs.len() / 2).copied().unwrap_or(0.0);
        println!(
            "markers: {} src, {} tgt -> {} matched, median {:.3} mm, rms {:.3} mm, max {:.3} mm",
            sa.len(),
            ta.len(),
            al.matches.len(),
            med,
            al.rms_mm,
            errs.last().copied().unwrap_or(0.0)
        );
        al.transform
    } else if let Some(ip) = init_path {
        let t = read_pose4x4(&ip)?;
        println!("init pose loaded from {}", ip.display());
        t
    } else {
        let r = align_robust(&src_cloud, &tgt_cloud, &RobustConfig::default())
            .map_err(|e| format!("align_robust: {e}"))?;
        let q = &r.best.alignment.quality;
        println!(
            "align_robust: verdict={:?} overlap={:.3} rmse={:.3} mm",
            q.verdict(), q.overlap, q.rmse_mm
        );
        r.transform()
    };

    let final_pose = if no_refine {
        init
    } else {
        let cfg = RefineConfig {
            sample_mm: refine_sample,
            min_overlap: 0.05,
            iterations: 20,
            huber_mm: Some(0.8),
            shell: false,
            hold_walls: false,
        };
        let ref_in = [
            RefineInput {
                cloud: &tgt_cloud,
                pose: Transform::default(),
                fixed: true,
            },
            RefineInput {
                cloud: &src_cloud,
                pose: init,
                fixed: false,
            },
        ];
        let rr = refine_global(&ref_in, &cfg);
        let after = rr.poses[1];
        let d_rot = after
            .rotation
            .angle_between(init.rotation)
            .to_degrees();
        let d_tr = after.translation.distance(init.translation);
        if let Some(e) = rr.edges.first() {
            println!(
                "refine_global (sample {:.2} mm): overlap {:.3}, rmse {:.3} mm, residual {:.3} -> {:.3} mm, delta {:.3} mm / {:.3} deg",
                refine_sample, e.overlap, e.rmse_mm, e.residual_before_mm, e.residual_after_mm, d_tr, d_rot
            );
        } else {
            println!("refine_global: no edges linked (keeping initial pose)");
        }
        if rr.edges.is_empty() {
            init
        } else {
            after
        }
    };

    // Report simple point-to-plane surface agreement before/after using a 1 mm search.
    let q_init = surface_dist_summary(&src_cloud.points, &tgt_cloud.points, &init);
    let q_final = surface_dist_summary(&src_cloud.points, &tgt_cloud.points, &final_pose);
    println!(
        "surface check (init):  {} pairs, p50 {:+.3} mm, |p50| {:.3} mm, |p95| {:.3} mm",
        q_init.0, q_init.1, q_init.2, q_init.3
    );
    println!(
        "surface check (final): {} pairs, p50 {:+.3} mm, |p50| {:.3} mm, |p95| {:.3} mm",
        q_final.0, q_final.1, q_final.2, q_final.3
    );
    write_pose4x4(&out_path, &final_pose)?;
    println!("wrote pose: {}", out_path.display());
    Ok(())
}

fn surface_dist_summary(
    src: &[(Vec3, Vec3)],
    tgt: &[(Vec3, Vec3)],
    pose: &Transform,
) -> (usize, f64, f64, f64) {
    let grid = OrientedGrid::new(tgt, 1.0);
    let step = (src.len() / 20_000).max(1);
    let m = pose.to_mat4();
    let mut signed: Vec<f64> = src
        .par_iter()
        .step_by(step)
        .filter_map(|&(p, n)| {
            let ps = m.transform_point3(p);
            let ns = (pose.rotation * n).normalize_or_zero();
            let mut best: Option<(f32, Vec3, Vec3)> = None;
            grid.for_each_near(ps, ns, 1.0, |q, nq| {
                let d2 = q.distance_squared(ps);
                if best.is_none_or(|b| d2 < b.0) {
                    best = Some((d2, q, nq));
                }
            });
            let (_, q, nq) = best?;
            Some((ps - q).dot(nq) as f64)
        })
        .collect();
    if signed.is_empty() {
        return (0, 0.0, 0.0, 0.0);
    }
    signed.sort_by(f64::total_cmp);
    let p50 = quantile(&signed, 0.5);
    let mut abs: Vec<f64> = signed.iter().map(|x| x.abs()).collect();
    abs.sort_by(f64::total_cmp);
    (signed.len(), p50, quantile(&abs, 0.5), quantile(&abs, 0.95))
}

// ------------------------------------------------------------------------------- metrics structs

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
struct CloudDist {
    samples: usize,
    p50_mm: f64,
    abs_p50_mm: f64,
    abs_p95_mm: f64,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
struct LoopSummary {
    area_mm2: f64,
    centre: [f64; 3],
    kind: String,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
struct RoughnessStats {
    mean_deg: f64,
    p90_deg: f64,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
struct MeshMetrics {
    name: String,
    // Against reference (when --ref is given)
    has_ref: bool,
    outer_samples: usize,
    outer_p50_mm: f64,
    outer_abs_p50_mm: f64,
    outer_abs_p95_mm: f64,
    outer_no_mesh_share: f64,
    inner_layer_share: f64,
    lost_ref_share: f64,
    // Always available (against scanned input cloud)
    lost_scan_share: f64,
    scan_samples: usize,
    open_hole_area_cloud_mm2: f64,
    open_hole_loops_cloud: usize,
    open_hole_area_ref_mm2: Option<f64>,
    invented_from_scan_mm2: f64,
    invented_from_ref_mm2: Option<f64>,
    largest_open_holes: Vec<LoopSummary>,
    // Input cloud distance to reference (same ref samples)
    merged_to_ref: Option<CloudDist>,
    input_to_ref: Option<CloudDist>,
    // Shape & roughness
    topology: Topology,
    roughness: RoughnessStats,
    // Optional exact eval.rs result when --truth-dir is passed
    truth_eval: Option<MeshEval>,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
struct RunReport {
    passes: Vec<PassSummary>,
    settings: serde_json::Value,
    merged_points: usize,
    merge_outweighed: usize,
    merge_isolated: usize,
    merge_outliers: usize,
    point_spacing_mm: f32,
    support_radius_mm: f32,
    markers_listed: usize,
    marker_sites_reconstruct: usize,
    dropped_off_surface: usize,
    dropped_ghosts: usize,
    dropped_laser_strays: usize,
    noise_passes: Vec<PatchSpread>,
    noise_merged: PatchSpread,
    noise_prepared: PatchSpread,
    ref_kind: Option<String>,
    ref_samples_total: usize,
    ref_samples_scanned: usize,
    ref_samples_single: usize,
    meshes: Vec<MeshMetrics>,
    seconds_merge: f64,
    seconds_reconstruct: f64,
    seconds_solid: f64,
    solid_error: Option<String>,
    solid_wall_median_mm: Option<f32>,
    solid_holes_filled: Option<usize>,
    solid_dropped_outliers: Option<usize>,
    solid_dropped_off_surface: Option<usize>,
    solid_dropped_ghosts: Option<usize>,
    solid_dropped_laser_strays: Option<usize>,
    solid_dropped_rough_layers: Option<usize>,
    solid_marker_outcomes: Vec<String>,
    reconstruct_marker_outcomes: Vec<String>,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
struct PassSummary {
    file: String,
    light: String,
    accuracy: String,
    points: usize,
    markers_listed: usize,
    markers_on_surface: usize,
    quality_min: f32,
    quality_median: f32,
    quality_max: f32,
}

// ------------------------------------------------------------------------------- geometry helpers

fn quantile(sorted: &[f64], q: f64) -> f64 {
    if sorted.is_empty() {
        return 0.0;
    }
    let x = q * (sorted.len() - 1) as f64;
    let (i, f) = (x.floor() as usize, x.fract());
    sorted[i] + (sorted[(i + 1).min(sorted.len() - 1)] - sorted[i]) * f
}

fn r4(x: f64) -> f64 {
    let v = (x * 10_000.0).round() / 10_000.0;
    if v == 0.0 { 0.0 } else { v }
}

fn r3(x: f64) -> f64 {
    let v = (x * 1_000.0).round() / 1_000.0;
    if v == 0.0 { 0.0 } else { v }
}

fn share(k: usize, n: usize) -> f64 {
    ((k as f64 / n.max(1) as f64) * 1e5).round() / 1e5
}

fn normal_bin(n: Vec3) -> i32 {
    let a = n.abs();
    if a.x >= a.y && a.x >= a.z {
        if n.x >= 0.0 { 0 } else { 1 }
    } else if a.y >= a.z {
        if n.y >= 0.0 { 2 } else { 3 }
    } else if n.z >= 0.0 {
        4
    } else {
        5
    }
}

struct OrientedGrid<'a> {
    points: &'a [(Vec3, Vec3)],
    cells: HashMap<(i32, i32, i32), Vec<u32>>,
    r: f32,
}

impl<'a> OrientedGrid<'a> {
    fn new(points: &'a [(Vec3, Vec3)], r: f32) -> Self {
        let mut cells: HashMap<(i32, i32, i32), Vec<u32>> = HashMap::new();
        for (i, &(p, _)) in points.iter().enumerate() {
            let k = (p / r).floor().as_ivec3();
            cells.entry((k.x, k.y, k.z)).or_default().push(i as u32);
        }
        OrientedGrid { points, cells, r }
    }

    fn for_each_near(&self, q: Vec3, n: Vec3, radius: f32, mut f: impl FnMut(Vec3, Vec3)) {
        let reach = (radius / self.r).ceil() as i32;
        let k = (q / self.r).floor().as_ivec3();
        let r2 = radius * radius;
        for dz in -reach..=reach {
            for dy in -reach..=reach {
                for dx in -reach..=reach {
                    if let Some(list) = self.cells.get(&(k.x + dx, k.y + dy, k.z + dz)) {
                        for &i in list {
                            let (x, m) = self.points[i as usize];
                            if x.distance_squared(q) <= r2 && m.dot(n) > SAME_FACING_COS as f32 {
                                f(x, m);
                            }
                        }
                    }
                }
            }
        }
    }

    fn for_each_any(&self, q: Vec3, radius: f32, mut f: impl FnMut(Vec3, Vec3)) {
        let reach = (radius / self.r).ceil() as i32;
        let k = (q / self.r).floor().as_ivec3();
        let r2 = radius * radius;
        for dz in -reach..=reach {
            for dy in -reach..=reach {
                for dx in -reach..=reach {
                    if let Some(list) = self.cells.get(&(k.x + dx, k.y + dy, k.z + dz)) {
                        for &i in list {
                            let (x, m) = self.points[i as usize];
                            if x.distance_squared(q) <= r2 {
                                f(x, m);
                            }
                        }
                    }
                }
            }
        }
    }

    fn count_same_facing(&self, q: Vec3, n: Vec3, radius: f32, stop_at: usize) -> usize {
        let mut c = 0usize;
        let reach = (radius / self.r).ceil() as i32;
        let k = (q / self.r).floor().as_ivec3();
        let r2 = radius * radius;
        for dz in -reach..=reach {
            for dy in -reach..=reach {
                for dx in -reach..=reach {
                    if let Some(list) = self.cells.get(&(k.x + dx, k.y + dy, k.z + dz)) {
                        for &i in list {
                            let (x, m) = self.points[i as usize];
                            if x.distance_squared(q) < r2 && m.dot(n) > SAME_FACING_COS as f32 {
                                c += 1;
                                if c >= stop_at {
                                    return c;
                                }
                            }
                        }
                    }
                }
            }
        }
        c
    }
}

/// Deterministic voxel thinning per `(cell, normal_bin)` averaging position and unit normal.
fn thin_oriented(pts: &[(Vec3, Vec3)], cell: f32) -> Vec<(Vec3, Vec3)> {
    let mut bins: HashMap<([i32; 3], i32), (DVec3, DVec3, usize)> = HashMap::new();
    for &(p, n) in pts {
        if !p.is_finite() || !n.is_finite() || n.length_squared() < 0.25 {
            continue;
        }
        let nu = n.normalize();
        let k = (p / cell).floor().as_ivec3();
        let e = bins
            .entry(([k.x, k.y, k.z], normal_bin(nu)))
            .or_insert((DVec3::ZERO, DVec3::ZERO, 0));
        e.0 += p.as_dvec3();
        e.1 += nu.as_dvec3();
        e.2 += 1;
    }
    let mut keys: Vec<_> = bins.keys().copied().collect();
    keys.sort_unstable();
    keys.into_iter()
        .filter_map(|k| {
            let (ps, ns, c) = bins[&k];
            let p = (ps / c as f64).as_vec3();
            let n = ns.try_normalize()?.as_vec3();
            Some((p, n))
        })
        .collect()
}

/// Measures `patch_spread` excluding points near listed stickers and near sharp edges (where
/// a substantial share of the 3 mm neighbourhood tilts away from the local mean normal).
fn measure_noise(cloud: &[(Vec3, Vec3)], stickers: &[Vec3]) -> PatchSpread {
    let pos: Vec<DVec3> = cloud.iter().map(|p| p.0.as_dvec3()).collect();
    let nor: Vec<DVec3> = cloud
        .iter()
        .map(|p| p.1.normalize_or_zero().as_dvec3())
        .collect();
    let r = 3.0f32;
    let grid = OrientedGrid::new(cloud, r);
    let near_sticker = |p: Vec3| {
        stickers
            .iter()
            .any(|s| p.distance_squared(*s) < STICKER_EXCLUDE_MM * STICKER_EXCLUDE_MM)
    };
    patch_spread(&pos, &nor, 1500, |i| {
        let (p, n) = cloud[i];
        if near_sticker(p) || n.length_squared() < 0.25 {
            return false;
        }
        // Reject sharp edges/corners: count points within 3 mm facing the same hemisphere
        // (dot > 0) whose normal deviates noticeably (> 41 deg, dot < 0.75) from the mean.
        let mut sum = Vec3::ZERO;
        let mut total = 0usize;
        let mut tilted = 0usize;
        grid.for_each_any(p, r, |_, m| {
            if m.dot(n) > 0.0 {
                sum += m;
                total += 1;
            }
        });
        let mean_n = sum.normalize_or_zero();
        if total < 8 || mean_n == Vec3::ZERO {
            return false;
        }
        grid.for_each_any(p, r, |_, m| {
            if m.dot(mean_n) > 0.0 && m.dot(mean_n) < 0.75 {
                tilted += 1;
            }
        });
        tilted * 100 < total * 15
    })
}

fn roughness(mesh: &Mesh) -> RoughnessStats {
    let pos = |i: u32| Vec3::from(mesh.vertices[i as usize].position);
    let normals: Vec<Vec3> = mesh
        .triangles
        .par_iter()
        .map(|t| {
            (pos(t.indices[1]) - pos(t.indices[0]))
                .cross(pos(t.indices[2]) - pos(t.indices[0]))
                .normalize_or_zero()
        })
        .collect();
    let mut edges: Vec<(u64, u32)> = mesh
        .triangles
        .iter()
        .enumerate()
        .flat_map(|(ti, t)| {
            let [a, b, c] = t.indices;
            [(a, b), (b, c), (c, a)]
                .into_iter()
                .map(move |(u, v)| ((((u.min(v)) as u64) << 32) | u.max(v) as u64, ti as u32))
        })
        .collect();
    edges.par_sort_unstable();
    let mut angles: Vec<f64> = Vec::new();
    let mut s = 0;
    while s < edges.len() {
        let mut e = s + 1;
        while e < edges.len() && edges[e].0 == edges[s].0 {
            e += 1;
        }
        if e - s == 2 {
            let (a, b) = (normals[edges[s].1 as usize], normals[edges[e - 1].1 as usize]);
            if a.length_squared() > 0.25 && b.length_squared() > 0.25 {
                angles.push(a.dot(b).clamp(-1.0, 1.0).acos().to_degrees() as f64);
            }
        }
        s = e;
    }
    angles.sort_by(f64::total_cmp);
    let mean_deg = if angles.is_empty() {
        0.0
    } else {
        angles.iter().sum::<f64>() / angles.len() as f64
    };
    RoughnessStats {
        mean_deg: r3(mean_deg),
        p90_deg: r3(quantile(&angles, 0.9)),
    }
}

struct RefSample {
    p: DVec3,
    n: DVec3,
    scanned: bool,
    single: bool,
    merged_mean: Option<f64>,
    input_med: Option<f64>,
}

struct RefData {
    kind: String,
    mesh_index: Option<MeshIndex>,
    samples: Vec<RefSample>,
    scanned_count: usize,
    single_count: usize,
}

fn build_ref_from_mesh(
    ref_mesh: &Mesh,
    scanned_ref: &[(Vec3, Vec3)],
    merged_ref: &[(Vec3, Vec3)],
    stickers_ref: &[(Vec3, Vec3)],
    around_mm: f32,
) -> RefData {
    let ref_index = MeshIndex::new(ref_mesh, 1.0);
    let vnorms = vertex_normals(ref_mesh);
    // Deterministic 0.5 mm vertex thinning matching eval::truth_samples.
    let mut seen: HashMap<IVec3, (DVec3, DVec3)> = HashMap::new();
    for (v, &vn) in ref_mesh.vertices.iter().zip(&vnorms) {
        let p = DVec3::from_array(v.position.map(f64::from));
        let k = (p / 0.5).floor().as_ivec3();
        seen.entry(k).or_insert((p, vn.normalize_or_zero().as_dvec3()));
    }
    let mut keys: Vec<IVec3> = seen.keys().copied().collect();
    keys.sort_by_key(|k| (k.x, k.y, k.z));
    let raw_samples: Vec<(DVec3, DVec3)> = keys
        .into_iter()
        .filter_map(|k| {
            let (p, n) = seen[&k];
            let n = n.try_normalize()?;
            let on_sticker = stickers_ref.iter().any(|&(sc, sn)| {
                p.distance(sc.as_dvec3()) < STICKER_EXCLUDE_MM as f64
                    && n.dot(sn.as_dvec3()) > SAME_FACING_COS
            });
            (!on_sticker).then_some((p, n))
        })
        .collect();

    let seen_grid = OrientedGrid::new(scanned_ref, SCAN_RADIUS_MM);
    let data_grid = OrientedGrid::new(merged_ref, around_mm.max(0.5));
    let samples: Vec<RefSample> = raw_samples
        .par_iter()
        .map(|&(p, n)| {
            let (pf, nf) = (p.as_vec3(), n.as_vec3());
            let scanned = seen_grid.count_same_facing(pf, nf, SCAN_RADIUS_MM, 3) >= 3;
            // Deduplicate crossings hitting shared edges/vertices of the triangle mesh (within 0.05 mm).
            let mut crossings = ref_index.crossings(p, n, OUTER_RANGE_MM);
            crossings.sort_by(f64::total_cmp);
            let mut distinct_crossings = 0usize;
            let mut last_t = f64::NEG_INFINITY;
            for t in crossings {
                if t - last_t > 0.05 {
                    distinct_crossings += 1;
                    last_t = t;
                }
            }
            let single = distinct_crossings == 1;
            let (merged_mean, input_med) = if scanned && single {
                let mut mvals = Vec::new();
                data_grid.for_each_near(pf, nf, around_mm, |q, _| {
                    mvals.push((q.as_dvec3() - p).dot(n));
                });
                let mm = if mvals.len() >= 5 {
                    Some(mvals.iter().sum::<f64>() / mvals.len() as f64)
                } else {
                    None
                };
                let mut ivals = Vec::new();
                seen_grid.for_each_near(pf, nf, SCAN_RADIUS_MM, |q, _| {
                    ivals.push((q.as_dvec3() - p).dot(n));
                });
                ivals.sort_by(f64::total_cmp);
                let im = (!ivals.is_empty()).then(|| quantile(&ivals, 0.5));
                (mm, im)
            } else {
                (None, None)
            };
            RefSample {
                p,
                n,
                scanned,
                single,
                merged_mean,
                input_med,
            }
        })
        .collect();
    let scanned_count = samples.iter().filter(|s| s.scanned).count();
    let single_count = samples.iter().filter(|s| s.scanned && s.single).count();
    RefData {
        kind: "mesh".into(),
        mesh_index: Some(ref_index),
        samples,
        scanned_count,
        single_count,
    }
}

fn build_ref_from_cloud(
    ref_pts: &[(Vec3, Vec3)],
    scanned_ref: &[(Vec3, Vec3)],
    merged_ref: &[(Vec3, Vec3)],
    stickers_ref: &[(Vec3, Vec3)],
    around_mm: f32,
) -> RefData {
    let thinned = thin_oriented(ref_pts, 0.5);
    let ref_grid = OrientedGrid::new(ref_pts, 1.0);
    let seen_grid = OrientedGrid::new(scanned_ref, SCAN_RADIUS_MM);
    let data_grid = OrientedGrid::new(merged_ref, around_mm.max(0.5));

    let samples: Vec<RefSample> = thinned
        .par_iter()
        .filter_map(|&(p0, n0)| {
            // Project onto local plane of same-facing reference neighbours within 1 mm
            // to suppress single-point reference jitter.
            let mut sum_p = Vec3::ZERO;
            let mut sum_n = Vec3::ZERO;
            let mut cnt = 0usize;
            ref_grid.for_each_near(p0, n0, 1.0, |q, nq| {
                if nq.dot(n0) > 0.5 {
                    sum_p += q;
                    sum_n += nq;
                    cnt += 1;
                }
            });
            let (pf, nf) = if cnt >= 6 {
                let mean_p = sum_p / cnt as f32;
                let mean_n = sum_n.normalize_or(n0);
                let d = (p0 - mean_p).dot(mean_n);
                (p0 - mean_n * d, mean_n)
            } else {
                (p0, n0)
            };
            let on_sticker = stickers_ref.iter().any(|&(sc, sn)| {
                pf.distance(sc) < STICKER_EXCLUDE_MM && nf.dot(sn) > SAME_FACING_COS as f32
            });
            if on_sticker {
                return None;
            }
            let scanned = seen_grid.count_same_facing(pf, nf, SCAN_RADIUS_MM, 3) >= 3;
            let mut single = true;
            if scanned {
                ref_grid.for_each_any(pf, 1.25, |q, nq| {
                    if !single {
                        return;
                    }
                    let d = q - pf;
                    let axial = d.dot(nf);
                    let lat = (d - nf * axial).length();
                    if nq.dot(nf) < -0.3 && lat <= 0.75 && axial.abs() <= 1.0 {
                        single = false;
                    } else if nq.dot(nf) > 0.3 && lat <= 0.5 && axial.abs() >= 0.5 && axial.abs() <= 1.0 {
                        single = false;
                    }
                });
            }
            let (p, n) = (pf.as_dvec3(), nf.as_dvec3());
            let (merged_mean, input_med) = if scanned && single {
                let mut mvals = Vec::new();
                data_grid.for_each_near(pf, nf, around_mm, |q, _| {
                    mvals.push((q.as_dvec3() - p).dot(n));
                });
                let mm = if mvals.len() >= 5 {
                    Some(mvals.iter().sum::<f64>() / mvals.len() as f64)
                } else {
                    None
                };
                let mut ivals = Vec::new();
                seen_grid.for_each_near(pf, nf, SCAN_RADIUS_MM, |q, _| {
                    ivals.push((q.as_dvec3() - p).dot(n));
                });
                ivals.sort_by(f64::total_cmp);
                let im = (!ivals.is_empty()).then(|| quantile(&ivals, 0.5));
                (mm, im)
            } else {
                (None, None)
            };
            Some(RefSample {
                p,
                n,
                scanned,
                single,
                merged_mean,
                input_med,
            })
        })
        .collect();
    let scanned_count = samples.iter().filter(|s| s.scanned).count();
    let single_count = samples.iter().filter(|s| s.scanned && s.single).count();
    RefData {
        kind: "cloud".into(),
        mesh_index: None,
        samples,
        scanned_count,
        single_count,
    }
}

fn cloud_dist(vals: Vec<f64>) -> Option<CloudDist> {
    if vals.is_empty() {
        return None;
    }
    let mut s = vals;
    s.sort_by(f64::total_cmp);
    let mut abs: Vec<f64> = s.iter().map(|x| x.abs()).collect();
    abs.sort_by(f64::total_cmp);
    Some(CloudDist {
        samples: s.len(),
        p50_mm: r4(quantile(&s, 0.5)),
        abs_p50_mm: r4(quantile(&abs, 0.5)),
        abs_p95_mm: r4(quantile(&abs, 0.95)),
    })
}

/// Checks boundary loops against a merged point cloud (works with or without a reference mesh):
/// a loop is an open hole in scanned surface when at least 3 merged points sit within 0.7 mm of
/// the ray through its centroid along its area normal, within max(1 mm, 0.5 * radius) of the
/// loop plane.
fn open_holes_cloud(mesh: &Mesh, index: &MeshIndex, merged_pts: &[Vec3]) -> (f64, usize, Vec<LoopSummary>) {
    let cell = 1.0f32;
    let mut grid: HashMap<IVec3, Vec<u32>> = HashMap::new();
    for (i, p) in merged_pts.iter().enumerate() {
        let k = (*p / cell).floor().as_ivec3();
        grid.entry(k).or_default().push(i as u32);
    }
    let near_hash = PointHash::new(merged_pts, 0.7);
    let mut total_area = 0.0f64;
    let mut out = Vec::new();
    for l in boundary_loops(mesh) {
        let c = centroid(&l);
        let radius = l.iter().map(|p| p.distance(c)).fold(0.0f32, f32::max);
        let mut area_vec = DVec3::ZERO;
        let cd = c.as_dvec3();
        for i in 0..l.len() {
            area_vec += (l[i].as_dvec3() - cd).cross(l[(i + 1) % l.len()].as_dvec3() - cd);
        }
        let area = 0.5 * area_vec.length();
        let max_t = (0.5 * radius).max(1.0);
        let dir = if area_vec.length() > 1e-6 {
            area_vec.normalize().as_vec3()
        } else {
            Vec3::ZERO
        };
        let is_open = if dir == Vec3::ZERO {
            near_hash.count_within(c) >= 3
        } else {
            // Collect merged points inside the cylinder of radius 0.7 mm and half-length max_t.
            let p0 = c - dir * max_t;
            let p1 = c + dir * max_t;
            let lo = (p0.min(p1) - Vec3::splat(0.75)) / cell;
            let hi = (p0.max(p1) + Vec3::splat(0.75)) / cell;
            let (lo, hi) = (lo.floor().as_ivec3(), hi.floor().as_ivec3());
            let mut ts = Vec::new();
            // Cap bounding box sweep for huge outline loops (> 20 mm) by stepping along the axis.
            let n_boxes = (hi.x - lo.x + 1).max(0) as i64
                * (hi.y - lo.y + 1).max(0) as i64
                * (hi.z - lo.z + 1).max(0) as i64;
            if n_boxes <= 4096 {
                for z in lo.z..=hi.z {
                    for y in lo.y..=hi.y {
                        for x in lo.x..=hi.x {
                            if let Some(v) = grid.get(&IVec3::new(x, y, z)) {
                                for &i in v {
                                    let d = merged_pts[i as usize] - c;
                                    let t = d.dot(dir);
                                    if t.abs() <= max_t && (d - dir * t).length_squared() <= 0.49 {
                                        ts.push(t as f64);
                                    }
                                }
                            }
                        }
                    }
                }
            } else {
                let mut seen = std::collections::HashSet::new();
                let steps = ((2.0 * max_t) / 0.5).ceil() as i32;
                for s in 0..=steps {
                    let pt = p0.lerp(p1, s as f32 / steps.max(1) as f32);
                    let k = (pt / cell).floor().as_ivec3();
                    for dz in -1..=1 {
                        for dy in -1..=1 {
                            for dx in -1..=1 {
                                if let Some(v) = grid.get(&(k + IVec3::new(dx, dy, dz))) {
                                    for &i in v {
                                        if seen.insert(i) {
                                            let d = merged_pts[i as usize] - c;
                                            let t = d.dot(dir);
                                            if t.abs() <= max_t && (d - dir * t).length_squared() <= 0.49 {
                                                ts.push(t as f64);
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
            if ts.len() >= 3 {
                ts.sort_by(f64::total_cmp);
                let tm = quantile(&ts, 0.5) as f32;
                let q = c + dir * tm;
                near_hash.count_within(q) >= 3
                    && index.crossings(q.as_dvec3(), dir.as_dvec3(), 0.5).is_empty()
            } else {
                false
            }
        };
        if is_open {
            total_area += area;
            let r2 = |x: f32| ((x as f64) * 100.0).round() / 100.0;
            out.push(LoopSummary {
                area_mm2: (area * 100.0).round() / 100.0,
                centre: [r2(c.x), r2(c.y), r2(c.z)],
                kind: "open_cloud".into(),
            });
        }
    }
    let total_loops = out.len();
    out.sort_by(|a, b| {
        b.area_mm2
            .total_cmp(&a.area_mm2)
            .then_with(|| a.centre[0].total_cmp(&b.centre[0]))
            .then_with(|| a.centre[1].total_cmp(&b.centre[1]))
    });
    out.truncate(8);
    (r3(total_area), total_loops, out)
}

fn open_holes_ref_mesh(mesh: &Mesh, ref_index: &MeshIndex, merged_pts: &[Vec3]) -> f64 {
    let near = PointHash::new(merged_pts, 0.7);
    let mut open = 0.0f64;
    for l in boundary_loops(mesh) {
        let c = centroid(&l);
        let radius = l.iter().map(|p| p.distance(c)).fold(0.0f32, f32::max).max(0.35);
        let cd = c.as_dvec3();
        let mut area_vec = DVec3::ZERO;
        for i in 0..l.len() {
            area_vec += (l[i].as_dvec3() - cd).cross(l[(i + 1) % l.len()].as_dvec3() - cd);
        }
        let area = 0.5 * area_vec.length();
        let Some(dir) = (area_vec.length() > 1e-6).then(|| area_vec.normalize()) else {
            continue;
        };
        let r = radius.max(1.0) as f64;
        let roots = ref_index.crossings(cd, dir, r);
        let Some(t) = roots.into_iter().min_by(|a, b| a.abs().total_cmp(&b.abs())) else {
            continue;
        };
        let q = (cd + dir * t).as_vec3();
        if near.count_within(q) >= 3 && q.distance(c) <= (0.5 * radius).max(1.0) {
            open += area;
        }
    }
    r3(open)
}

fn evaluate_mesh(
    name: &str,
    mesh: &Mesh,
    scan_samples: &[(Vec3, Vec3)],
    scanned_pos: &[Vec3],
    merged_pos: &[Vec3],
    ref_data: Option<&RefData>,
    ref_pose: &Transform,
) -> MeshMetrics {
    let index = MeshIndex::new(mesh, 1.0);
    let lost_scan = scan_samples
        .par_iter()
        .filter(|&&(p, n)| {
            index
                .nearest_facing(p.as_dvec3(), 1.0, n.as_dvec3(), SAME_FACING_COS)
                .is_none()
        })
        .count();

    let scan_hash = PointHash::new(scanned_pos, INVENTED_DIST_MM);
    let invented_scan: f64 = mesh
        .triangles
        .par_iter()
        .filter_map(|t| {
            let [a, b, c] = t
                .indices
                .map(|i| Vec3::from(mesh.vertices[i as usize].position));
            let m = (a + b + c) / 3.0;
            (scan_hash.count_within(m) == 0).then(|| 0.5 * (b - a).cross(c - a).length() as f64)
        })
        .sum();

    let (open_cloud, open_loops_cloud, largest) = open_holes_cloud(mesh, &index, merged_pos);
    let topo = topology(mesh);
    let rough = roughness(mesh);

    let mut mm = MeshMetrics {
        name: name.into(),
        has_ref: ref_data.is_some(),
        lost_scan_share: share(lost_scan, scan_samples.len()),
        scan_samples: scan_samples.len(),
        open_hole_area_cloud_mm2: open_cloud,
        open_hole_loops_cloud: open_loops_cloud,
        invented_from_scan_mm2: r3(invented_scan),
        largest_open_holes: largest,
        topology: topo,
        roughness: rough,
        ..Default::default()
    };

    if let Some(rd) = ref_data {
        let mesh_ref = transform_mesh(mesh, ref_pose);
        let idx_ref = MeshIndex::new(&mesh_ref, 1.0);
        let single: Vec<&RefSample> = rd.samples.iter().filter(|s| s.scanned && s.single).collect();
        let found: Vec<Option<(f64, bool)>> = single
            .par_iter()
            .map(|s| {
                let c = idx_ref.crossings_facing(s.p, s.n, OUTER_RANGE_MM, SAME_FACING_COS);
                let t = *c.last()?;
                Some((t, c.iter().any(|x| *x <= t - INNER_LAYER_MM)))
            })
            .collect();
        let mut tvals: Vec<f64> = found.iter().flatten().map(|f| f.0).collect();
        tvals.sort_by(f64::total_cmp);
        let mut abs: Vec<f64> = tvals.iter().map(|x| x.abs()).collect();
        abs.sort_by(f64::total_cmp);
        let lost_ref = rd
            .samples
            .par_iter()
            .filter(|s| {
                s.scanned
                    && idx_ref
                        .nearest_facing(s.p, 1.0, s.n, SAME_FACING_COS)
                        .is_none()
            })
            .count();

        mm.outer_samples = single.len();
        mm.outer_p50_mm = r4(quantile(&tvals, 0.5));
        mm.outer_abs_p50_mm = r4(quantile(&abs, 0.5));
        mm.outer_abs_p95_mm = r4(quantile(&abs, 0.95));
        mm.outer_no_mesh_share = share(found.iter().filter(|f| f.is_none()).count(), single.len());
        mm.inner_layer_share = share(
            found.iter().flatten().filter(|f| f.1).count(),
            single.len(),
        );
        mm.lost_ref_share = share(lost_ref, rd.scanned_count);
        mm.merged_to_ref = cloud_dist(single.iter().filter_map(|s| s.merged_mean).collect());
        mm.input_to_ref = cloud_dist(single.iter().filter_map(|s| s.input_med).collect());

        if let Some(ref_idx) = &rd.mesh_index {
            let m_ref: Vec<Vec3> = merged_pos
                .iter()
                .map(|p| ref_pose.to_mat4().transform_point3(*p))
                .collect();
            mm.open_hole_area_ref_mm2 = Some(open_holes_ref_mesh(&mesh_ref, ref_idx, &m_ref));
            let inv_ref: f64 = mesh_ref
                .triangles
                .par_iter()
                .filter_map(|t| {
                    let [a, b, c] = t
                        .indices
                        .map(|i| DVec3::from_array(mesh_ref.vertices[i as usize].position.map(f64::from)));
                    let m = (a + b + c) / 3.0;
                    ref_idx
                        .nearest(m, INVENTED_DIST_MM as f64)
                        .is_none()
                        .then(|| 0.5 * (b - a).cross(c - a).length())
                })
                .sum();
            mm.invented_from_ref_mm2 = Some(r3(inv_ref));
        }
    }
    mm
}

// ------------------------------------------------------------------------------- subcommand: measure

struct PassArg {
    cloud: PathBuf,
    light: String,
    accuracy: String,
    markers: Option<PathBuf>,
    pose: Option<PathBuf>,
}

fn parse_passes(args: &[String]) -> Result<Vec<PassArg>, String> {
    let mut passes = Vec::new();
    let mut i = 0;
    while i < args.len() {
        if args[i] == "--pass" {
            let cloud = PathBuf::from(args.get(i + 1).ok_or("--pass needs a path")?);
            let mut pa = PassArg {
                cloud,
                light: "laser".into(),
                accuracy: "high".into(),
                markers: None,
                pose: None,
            };
            i += 2;
            while i < args.len() && args[i] != "--pass" {
                match args[i].as_str() {
                    "--light" => {
                        pa.light = args.get(i + 1).ok_or("--light needs a value")?.clone();
                        i += 2;
                    }
                    "--accuracy" => {
                        pa.accuracy = args.get(i + 1).ok_or("--accuracy needs a value")?.clone();
                        i += 2;
                    }
                    "--markers" => {
                        pa.markers = Some(PathBuf::from(
                            args.get(i + 1).ok_or("--markers needs a path")?,
                        ));
                        i += 2;
                    }
                    "--pose" => {
                        pa.pose = Some(PathBuf::from(
                            args.get(i + 1).ok_or("--pose needs a path")?,
                        ));
                        i += 2;
                    }
                    "--ref" | "--ref-pose" | "--truth-dir" | "--out-dir" => {
                        i += 2;
                    }
                    "--no-solid" => i += 1,
                    other => return Err(format!("unexpected flag after --pass: {other}")),
                }
            }
            passes.push(pa);
        } else {
            i += 1;
        }
    }
    if passes.is_empty() {
        return Err("measure needs at least one --pass <cloud.ply>".into());
    }
    Ok(passes)
}

fn capture_spec(light: &str, accuracy: &str) -> Result<Option<CaptureSpec>, String> {
    let acc = match accuracy {
        "high" => AccuracyPreset::HighDetail,
        "standard" => AccuracyPreset::Standard,
        other => return Err(format!("bad --accuracy '{other}' (expected high or standard)")),
    };
    let ls = match light {
        "laser" => LightSource::CrossLines,
        "fullfield" => LightSource::FullFieldHd,
        "import" => return Ok(None),
        other => {
            return Err(format!(
                "bad --light '{other}' (expected laser, fullfield, or import)"
            ))
        }
    };
    Ok(Some(CaptureSpec {
        light: ls,
        accuracy: acc,
        ..CaptureSpec::laser_high_detail()
    }))
}

fn cmd_measure(args: &[String]) -> Result<(), String> {
    let pass_args = parse_passes(args)?;
    let ref_path = flag_val(args, "--ref").map(PathBuf::from);
    let ref_pose_path = flag_val(args, "--ref-pose").map(PathBuf::from);
    let truth_dir = flag_val(args, "--truth-dir").map(PathBuf::from);
    let out_dir = flag_val(args, "--out-dir").map(PathBuf::from);
    let with_solid = !args.iter().any(|a| a == "--no-solid");

    let mut passes = Vec::new();
    let mut poses = Vec::new();
    let mut pass_summaries = Vec::new();

    for (idx, pa) in pass_args.iter().enumerate() {
        let points = read_cloud(&pa.cloud)?;
        let markers = match &pa.markers {
            Some(mp) => read_markers_any(mp)?,
            None => Vec::new(),
        };
        let pose = match &pa.pose {
            Some(pp) => read_pose4x4(pp)?,
            None => Transform::default(),
        };
        let capture = capture_spec(&pa.light, &pa.accuracy)?;
        let mut qs: Vec<f32> = points.iter().map(|p| p.confidence).collect();
        qs.sort_by(f32::total_cmp);
        let qmin = qs.first().copied().unwrap_or(0.0);
        let qmed = qs.get(qs.len() / 2).copied().unwrap_or(0.0);
        let qmax = qs.last().copied().unwrap_or(0.0);
        pass_summaries.push(PassSummary {
            file: pa
                .cloud
                .file_name()
                .unwrap_or_default()
                .to_string_lossy()
                .to_string(),
            light: pa.light.clone(),
            accuracy: pa.accuracy.clone(),
            points: points.len(),
            markers_listed: markers.len(),
            markers_on_surface: 0,
            quality_min: qmin,
            quality_median: qmed,
            quality_max: qmax,
        });
        passes.push(PassData {
            id: idx + 1,
            name: format!("pass-{}", idx + 1),
            points,
            labels: None,
            markers,
            pass_to_part: Rigid::IDENTITY,
            capture,
        });
        poses.push(pose);
    }

    let isolations: Vec<Isolation> = passes
        .iter()
        .map(|p| Isolation {
            object: vec![true; p.points.len()],
            support: None,
            kept: p.points.len(),
            fallback: false,
            seconds: 0.0,
        })
        .collect();
    let placed = app::place(&passes, &isolations, &poses, true);
    for (ps, pl) in pass_summaries.iter_mut().zip(&placed) {
        ps.markers_on_surface = app::placed_markers(pl).len();
    }
    let settings: AppSettings = if passes.iter().any(|p| p.capture.is_some()) {
        app::app_settings(&passes)
    } else {
        AppSettings::imports(passes.len())
    };
    let markers: Vec<Marker> = app::listed_markers(&placed);
    let sticker_centers: Vec<Vec3> = markers.iter().map(|m| m.center).collect();
    let sticker_orient: Vec<(Vec3, Vec3)> = markers.iter().map(|m| (m.center, m.normal)).collect();

    // Merge
    let t0 = Instant::now();
    let merged_res = app::merge_with(&placed, &settings);
    let sec_merge = t0.elapsed().as_secs_f64();
    let merged = PointCloud::from_points(merged_res.points);

    // Reconstruct
    let t1 = Instant::now();
    let rec = app::reconstruct_with(&merged, &markers, app::defaults::MESH_SMOOTHNESS, &settings);
    let sec_rec = t1.elapsed().as_secs_f64();

    // Make Solid
    let mut sec_solid = 0.0;
    let mut solid_error = None;
    let solid = if with_solid {
        let t2 = Instant::now();
        let s = app::make_solid_with(&placed, &settings);
        sec_solid = t2.elapsed().as_secs_f64();
        match s {
            Ok(sol) => Some(sol),
            Err(e) => {
                solid_error = Some(e);
                None
            }
        }
    } else {
        None
    };

    // Scanned points in project frame
    let scanned_by_pass: Vec<Vec<(Vec3, Vec3)>> = placed
        .iter()
        .map(|pl| {
            let m = pl.transform.to_mat4();
            pl.surfels
                .iter()
                .map(|&(p, n, _)| (m.transform_point3(p), (pl.transform.rotation * n).normalize_or_zero()))
                .collect()
        })
        .collect();
    let scanned_all: Vec<(Vec3, Vec3)> = scanned_by_pass.concat();
    let scanned_pos: Vec<Vec3> = scanned_all.iter().map(|x| x.0).collect();
    let merged_orient: Vec<(Vec3, Vec3)> = merged
        .points
        .iter()
        .map(|p| (Vec3::from(p.position), Vec3::from(p.normal).normalize_or_zero()))
        .collect();
    let merged_pos: Vec<Vec3> = merged_orient.iter().map(|x| x.0).collect();
    let prepared_orient: Vec<(Vec3, Vec3)> = rec
        .prepared
        .points
        .iter()
        .map(|p| (Vec3::from(p.position), Vec3::from(p.normal).normalize_or_zero()))
        .collect();

    let noise_passes: Vec<PatchSpread> = scanned_by_pass
        .iter()
        .map(|p| measure_noise(p, &sticker_centers))
        .collect();
    let noise_merged = measure_noise(&merged_orient, &sticker_centers);
    let noise_prepared = measure_noise(&prepared_orient, &sticker_centers);

    let scan_samples = thin_oriented(&scanned_all, 0.5);

    // Optional reference
    let ref_pose = match &ref_pose_path {
        Some(pp) => read_pose4x4(pp)?,
        None => Transform::default(),
    };
    let around_mm = (app::defaults::MESH_SMOOTHNESS * rec.point_spacing_mm).max(1.5 * settings.cell_mm);
    let ref_data = match &ref_path {
        Some(rp) => {
            let scan = scancraft_io::import_scan(rp)
                .map_err(|e| format!("{}: {e}", rp.display()))?;
            let scanned_ref = transform_oriented(&scanned_all, &ref_pose);
            let merged_ref = transform_oriented(&merged_orient, &ref_pose);
            let stickers_ref = transform_oriented(&sticker_orient, &ref_pose);
            if let Some(rm) = scan.to_mesh() {
                Some(build_ref_from_mesh(&rm, &scanned_ref, &merged_ref, &stickers_ref, around_mm))
            } else {
                let rpts: Vec<(Vec3, Vec3)> = scan
                    .to_point_cloud()
                    .points
                    .into_iter()
                    .map(|p| (Vec3::from(p.position), Vec3::from(p.normal).normalize_or_zero()))
                    .filter(|(p, n)| p.is_finite() && n.length_squared() > 0.25)
                    .collect();
                Some(build_ref_from_cloud(&rpts, &scanned_ref, &merged_ref, &stickers_ref, around_mm))
            }
        }
        None => None,
    };

    let mut rec_m = evaluate_mesh(
        "reconstruct",
        &rec.mesh,
        &scan_samples,
        &scanned_pos,
        &merged_pos,
        ref_data.as_ref(),
        &ref_pose,
    );
    let mut sol_m = solid.as_ref().map(|sol| {
        evaluate_mesh(
            "solid",
            &sol.mesh,
            &scan_samples,
            &scanned_pos,
            &merged_pos,
            ref_data.as_ref(),
            &ref_pose,
        )
    });

    // Optional truth-dir evaluation (Check 1)
    if let Some(td) = &truth_dir {
        let truth = Truth::load(td).map_err(|e| format!("{}: {e}", td.display()))?;
        let ref_file = truth
            .reference_mesh
            .as_ref()
            .map(|m| m.file.clone())
            .unwrap_or_else(|| scancraft_synth::write::REFERENCE_MESH_FILE.into());
        let ref_mesh = scancraft_io::import_scan(td.join(&ref_file))
            .map_err(|e| e.to_string())?
            .to_mesh()
            .ok_or("reference mesh has no faces")?;
        let pass_points: Vec<Vec<Vec3>> = scanned_by_pass
            .iter()
            .map(|p| p.iter().map(|q| q.0).collect())
            .collect();
        let samples = truth_samples(&truth, &ref_mesh, 0.5, &pass_points);
        let outer = outer_samples(&truth, &samples, &scanned_all, &merged_orient, around_mm as f64);
        let rec_ev = eval::evaluate(
            "reconstruct",
            &rec.mesh,
            &Context {
                truth: &truth,
                samples: &samples,
                strays: None,
                solid: false,
                outer: Some(&outer),
            },
        );
        rec_m.truth_eval = Some(rec_ev);
        if let (Some(sol), Some(sm)) = (solid.as_ref(), sol_m.as_mut()) {
            let sol_ev = eval::evaluate(
                "solid",
                &sol.mesh,
                &Context {
                    truth: &truth,
                    samples: &samples,
                    strays: None,
                    solid: true,
                    outer: Some(&outer),
                },
            );
            sm.truth_eval = Some(sol_ev);
        }
    }

    let mut meshes = vec![rec_m];
    if let Some(sm) = sol_m {
        meshes.push(sm);
    }

    let rep = RunReport {
        passes: pass_summaries,
        settings: serde_json::to_value(&settings).unwrap_or_default(),
        merged_points: merged.len(),
        merge_outweighed: merged_res.outweighed,
        merge_isolated: merged_res.isolated,
        merge_outliers: merged_res.outliers,
        point_spacing_mm: rec.point_spacing_mm,
        support_radius_mm: rec.support_radius_mm,
        markers_listed: markers.len(),
        marker_sites_reconstruct: rec.prepare.marker_sites.len(),
        dropped_off_surface: rec.prepare.dropped_off_surface,
        dropped_ghosts: rec.prepare.dropped_ghosts,
        dropped_laser_strays: rec.prepare.dropped_laser_strays,
        noise_passes,
        noise_merged,
        noise_prepared,
        ref_kind: ref_data.as_ref().map(|r| r.kind.clone()),
        ref_samples_total: ref_data.as_ref().map_or(0, |r| r.samples.len()),
        ref_samples_scanned: ref_data.as_ref().map_or(0, |r| r.scanned_count),
        ref_samples_single: ref_data.as_ref().map_or(0, |r| r.single_count),
        meshes,
        seconds_merge: sec_merge,
        seconds_reconstruct: sec_rec,
        seconds_solid: sec_solid,
        solid_error,
        solid_wall_median_mm: solid.as_ref().map(|s| s.report.wall_median_mm),
        solid_holes_filled: solid.as_ref().map(|s| s.report.holes_filled),
        solid_dropped_outliers: solid.as_ref().map(|s| s.report.dropped_outliers),
        solid_dropped_off_surface: solid.as_ref().map(|s| s.report.dropped_off_surface),
        solid_dropped_ghosts: solid.as_ref().map(|s| s.report.dropped_ghosts),
        solid_dropped_laser_strays: solid.as_ref().map(|s| s.report.dropped_laser_strays),
        solid_dropped_rough_layers: solid.as_ref().map(|s| s.report.dropped_rough_layers),
        solid_marker_outcomes: solid
            .as_ref()
            .map(|s| {
                s.report
                    .marker_outcomes
                    .iter()
                    .map(|o| {
                        format!(
                            "{} ({:.1},{:.1},{:.1}): {} / {}",
                            o.id,
                            o.center.x,
                            o.center.y,
                            o.center.z,
                            o.fill,
                            o.fair.as_ref().map_or("none", |f| f.status.as_str())
                        )
                    })
                    .collect()
            })
            .unwrap_or_default(),
        reconstruct_marker_outcomes: rec
            .prepare
            .marker_outcomes
            .iter()
            .map(|o| {
                format!(
                    "{} ({:.1},{:.1},{:.1}): {}",
                    o.id, o.center.x, o.center.y, o.center.z, o.fill
                )
            })
            .collect(),
    };

    if let Some(od) = &out_dir {
        std::fs::create_dir_all(od).map_err(|e| e.to_string())?;
        write_cloud_ply(&od.join("merged.ply"), &merged.points)?;
        write_mesh_ply(&od.join("reconstruct.ply"), &rec.mesh)?;
        if let Some(sol) = &solid {
            write_mesh_ply(&od.join("solid.ply"), &sol.mesh)?;
        }
        let json = serde_json::to_string_pretty(&rep).map_err(|e| e.to_string())?;
        std::fs::write(od.join("metrics.json"), json).map_err(|e| e.to_string())?;
    }

    print_summary(&rep);
    Ok(())
}

fn print_summary(rep: &RunReport) {
    for p in &rep.passes {
        println!(
            "pass {}: {} {}, {} pts, quality {:.0}/{:.0}/{:.0}, markers {}/{} on surface",
            p.file, p.light, p.accuracy, p.points, p.quality_min, p.quality_median, p.quality_max, p.markers_on_surface, p.markers_listed
        );
    }
    println!(
        "merge: {} pts (outweighed {}, isolated {}, outliers {}), spacing {:.3} mm, support {:.3} mm, prep dropped off {} ghost {} strays {}, sites {}",
        rep.merged_points, rep.merge_outweighed, rep.merge_isolated, rep.merge_outliers, rep.point_spacing_mm, rep.support_radius_mm, rep.dropped_off_surface, rep.dropped_ghosts, rep.dropped_laser_strays, rep.marker_sites_reconstruct
    );
    println!(
        "noise (std / p5-p95 / layered%): passes {:?}, merged {:.3}/{:.3}/{:.1}%, prepared {:.3}/{:.3}/{:.1}%",
        rep.noise_passes
            .iter()
            .map(|n| format!("{:.3}/{:.3}/{:.1}% ({})", n.std_mm, n.p5_p95_mm, 100.0 * n.layered_share, n.patches))
            .collect::<Vec<_>>(),
        rep.noise_merged.std_mm,
        rep.noise_merged.p5_p95_mm,
        100.0 * rep.noise_merged.layered_share,
        rep.noise_prepared.std_mm,
        rep.noise_prepared.p5_p95_mm,
        100.0 * rep.noise_prepared.layered_share
    );
    if let Some(wall) = rep.solid_wall_median_mm {
        println!(
            "solid prep: wall={:.3} mm, holes_filled={:?}, dropped out={:?} off={:?} ghost={:?} stray={:?} rough={:?}",
            wall,
            rep.solid_holes_filled,
            rep.solid_dropped_outliers,
            rep.solid_dropped_off_surface,
            rep.solid_dropped_ghosts,
            rep.solid_dropped_laser_strays,
            rep.solid_dropped_rough_layers
        );
    } else if let Some(e) = &rep.solid_error {
        println!("solid error: {e}");
    }
    for m in &rep.meshes {
        println!(
            "  [{:11}] lost_scan {:.2}% | holes(cloud) {:.1} mm2 ({} loops) | inv_scan {:.1} mm2 | tight={} comp={} genus={} loops={} tris={} | rough {:.2} deg (p90 {:.2})",
            m.name,
            100.0 * m.lost_scan_share,
            m.open_hole_area_cloud_mm2,
            m.open_hole_loops_cloud,
            m.invented_from_scan_mm2,
            m.topology.watertight,
            m.topology.components,
            m.topology.genus,
            m.topology.boundary_loops,
            m.topology.triangles,
            m.roughness.mean_deg,
            m.roughness.p90_deg
        );
        if m.has_ref {
            let md = m
                .merged_to_ref
                .as_ref()
                .map_or("none".into(), |d| format!("{:+.4}/{:.4}/{:.4} ({})", d.p50_mm, d.abs_p50_mm, d.abs_p95_mm, d.samples));
            let id = m
                .input_to_ref
                .as_ref()
                .map_or("none".into(), |d| format!("{:+.4}/{:.4}/{:.4} ({})", d.p50_mm, d.abs_p50_mm, d.abs_p95_mm, d.samples));
            println!(
                "               ref({}): n={} outer {:+.4} / |p50| {:.4} / p95 {:.4} | no_mesh {:.2}% lost_ref {:.2}% inner {:.3}% | holes(ref) {:?} inv_ref {:?}",
                rep.ref_kind.as_deref().unwrap_or("?"),
                m.outer_samples,
                m.outer_p50_mm,
                m.outer_abs_p50_mm,
                m.outer_abs_p95_mm,
                100.0 * m.outer_no_mesh_share,
                100.0 * m.lost_ref_share,
                100.0 * m.inner_layer_share,
                m.open_hole_area_ref_mm2,
                m.invented_from_ref_mm2
            );
            println!("               cloud->ref: merged {md} | input {id}");
        }
        if let Some(ev) = &m.truth_eval {
            let o = &ev.outer;
            println!(
                "               eval.rs: signed {:+.4} / |p50| {:.4} / p95 {:.4} | no_mesh {:.2}% lost {:.2}% inner {:.3}% | inv {:.0} (near {:.0}) holes {:.0} | data {:?} | failed {}",
                o.outer_p50_mm,
                o.outer_abs_p50_mm,
                o.outer_abs_p95_mm,
                100.0 * o.outer_no_mesh_share,
                100.0 * o.lost_share,
                100.0 * o.inner_layer_share,
                o.invented_area_mm2,
                o.invented_near_data_mm2,
                o.open_hole_area_mm2,
                o.data_abs_p50_mm,
                ev.features_failed()
            );
        }
    }
}

fn flag_val<'a>(args: &'a [String], flag: &str) -> Option<&'a str> {
    args.iter()
        .position(|a| a == flag)
        .and_then(|i| args.get(i + 1))
        .map(String::as_str)
}
