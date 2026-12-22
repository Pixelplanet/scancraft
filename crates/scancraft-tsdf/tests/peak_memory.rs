//! The memory a run really takes, counted by the allocator, against the plan's promise.

mod common;

use common::*;
use glam::{DQuat, DVec3};
use scancraft_tsdf::*;
use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};

struct Counting;
static LIVE: AtomicUsize = AtomicUsize::new(0);
static PEAK: AtomicUsize = AtomicUsize::new(0);

fn add(n: usize) {
    PEAK.fetch_max(LIVE.fetch_add(n, Relaxed) + n, Relaxed);
}

// SAFETY: hands every call on to the system allocator.
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        add(l.size());
        System.alloc(l)
    }
    unsafe fn alloc_zeroed(&self, l: Layout) -> *mut u8 {
        add(l.size());
        System.alloc_zeroed(l)
    }
    unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
        LIVE.fetch_sub(l.size(), Relaxed);
        System.dealloc(p, l)
    }
    unsafe fn realloc(&self, p: *mut u8, l: Layout, new: usize) -> *mut u8 {
        // Old and new exist side by side while the contents move.
        add(new);
        LIVE.fetch_sub(l.size(), Relaxed);
        System.realloc(p, l, new)
    }
}

#[global_allocator]
static ALLOCATOR: Counting = Counting;

#[test]
fn peak_memory_matches_the_estimate() {
    const MB: f64 = 1e-6;
    let turned = DQuat::from_rotation_arc(DVec3::Z, DVec3::new(0.3, 0.5, 0.8).normalize());
    for (name, half, rot, distance) in [
        ("box", [50.0, 35.0, 20.0], DQuat::IDENTITY, 300.0),
        ("turned box", [50.0, 35.0, 20.0], turned, 300.0),
        ("sheet across one brick layer", [70.0, 60.0, 0.5], DQuat::from_rotation_y(std::f64::consts::FRAC_PI_2), 320.0),
        ("turned sheet", [70.0, 60.0, 0.5], turned, 320.0),
    ] {
        for voxel_mm in [0.4, 0.7] {
            let cfg = TsdfConfig { voxel_mm, ..config() };
            // Off the grid: a face exactly on a plane of voxels gets up to twice the vertices.
            let part = Block::new(half).rotated(rot).at(DVec3::new(0.13, 0.17, 0.11));
            let poses: Vec<_> = directions(40, -1.0).iter().enumerate().map(|(i, &d)| look_at(DVec3::ZERO, d, distance, i as f64)).collect();
            let before = LIVE.load(Relaxed);
            let frames = frames(&[part], &poses, &cfg);
            PEAK.store(LIVE.load(Relaxed), Relaxed);
            let plan = plan(&frames, &cfg).unwrap();
            let expected = plan.peak;
            let mut v = CpuVolume::new(&plan, &cfg).unwrap();
            drop(plan);
            frames.iter().for_each(|f| v.integrate(&f.texels, &f.params).unwrap());
            let (m, report) = mesh(&v, &cfg);
            let peak = (PEAK.load(Relaxed) - before) as f64;
            let spool = expected.spool as f64;
            let ratio = expected.total() as f64 / peak;
            let without_frames = (expected.total() as f64 - spool) / (peak - spool);
            let measured = report.measured_peak_bytes as f64 / (peak - spool);
            println!(
                "{name}, {voxel_mm} mm: peak {:.1} MB, of it frames {:.1}; expected {ratio:.3} of it, {without_frames:.3} without the frames; \
                 report's own count {measured:.3}; slots {:.1}, layers {:.1}, mesh {:.1} MB, {} vertices, few votes {:.3}",
                peak * MB,
                spool * MB,
                expected.slots as f64 * MB,
                expected.resolve as f64 * MB,
                expected.mesh as f64 * MB,
                m.mesh.vertices.len(),
                report.few_votes_share,
            );
            assert_eq!(report.expected_peak_bytes, expected.total());
            assert!((ratio - 1.0).abs() <= 0.15, "expected {ratio} of the real peak");
            assert!((without_frames - 1.0).abs() <= 0.15, "without the frames, expected {without_frames} of the real peak");
            assert!((measured - 1.0).abs() <= 0.10, "the report counts {measured} of the real peak");
        }
    }
}
