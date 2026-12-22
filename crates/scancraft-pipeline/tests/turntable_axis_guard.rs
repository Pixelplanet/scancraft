//! Pins the passes the unsupported-turntable axis mode must never touch (review finding M5):
//! supported turntable passes (Feature and Color tracking) and handheld passes run exactly as
//! before the mode existed — same tracked/lost frames, same fused point and keyframe counts,
//! same pose digest over every accepted frame. Any regression the axis-mode work causes in
//! those passes fails here.
//!
//! Self-contained on purpose: it uses only long-stable API, so the same file compiles and runs
//! on the base branch for a before/after comparison.
//!
//! `cargo test --release -p scancraft-pipeline --test turntable_axis_guard -- --nocapture`

use glam::Quat;
use scancraft_core::Transform;
use scancraft_driver::mock::{MockDevice, MockMotion};
use scancraft_driver::{ScanConfig, TrackingMode, TurntableMode};
use scancraft_slam::{Tracker, TrackerConfig, TrackingState};

struct Case {
    name: &'static str,
    config: ScanConfig,
    motion: MockMotion,
    frames: u64,
    /// (tracked, lost, fused points, keyframes, pose digest) — pinned below.
    want: (usize, usize, usize, usize, u64),
}

fn digest_pose(digest: u64, pose: &Transform) -> u64 {
    let mut d = digest;
    for v in [
        pose.translation.x,
        pose.translation.y,
        pose.translation.z,
        pose.rotation.x,
        pose.rotation.y,
        pose.rotation.z,
        pose.rotation.w,
    ] {
        d ^= v.to_bits() as u64;
        d = d.wrapping_mul(0x100000001b3);
    }
    d
}

#[test]
fn supported_and_handheld_passes_are_pinned() {
    let cases = [
        Case {
            name: "supported turntable Feature",
            config: ScanConfig { turntable_mode: TurntableMode::TurntableContinuous, tracking: TrackingMode::Feature, ..ScanConfig::default() },
            motion: MockMotion { turntable_step_rad: 1.5f32.to_radians(), ..MockMotion::default() },
            frames: 60,
            want: (60, 0, 21946, 60, 0xe6ca764b8b2a0cca),
        },
        Case {
            name: "supported turntable Color",
            config: ScanConfig { turntable_mode: TurntableMode::TurntableContinuous, tracking: TrackingMode::Color, ..ScanConfig::default() },
            motion: MockMotion { turntable_step_rad: 1.5f32.to_radians(), ..MockMotion::default() },
            frames: 60,
            want: (60, 0, 22023, 60, 0x15dc0a15bc9dd7bf),
        },
        Case {
            name: "handheld Feature",
            config: ScanConfig { turntable_mode: TurntableMode::HandheldFreeform, tracking: TrackingMode::Feature, ..ScanConfig::default() },
            motion: MockMotion { orbit_step_rad: 1.0f32.to_radians(), ..MockMotion::default() },
            frames: 60,
            // The Windows base (64f6b11) and the pool differ in floating-point
            // orbit sampling. Keep the exact platform pins, including poses.
            want: if cfg!(target_os = "windows") {
                (60, 0, 46744, 60, 0x261b4b198baaf904)
            } else {
                (60, 0, 46741, 60, 0xab039d4de42dd353)
            },
        },
    ];
    for case in &cases {
        let mut pipeline = scancraft_pipeline::pipeline_for(&case.config, 150.0, 450.0).unwrap();
        let mut tracker = Tracker::with_config(TrackerConfig { fusion_voxel_mm: 0.8, imu_to_sensor: Some(Quat::IDENTITY), ..TrackerConfig::default() });
        let (mut tracked, mut lost) = (0usize, 0usize);
        let mut digest = 0xcbf29ce484222325u64;
        for i in 1..=case.frames {
            let frame = MockDevice::scan_frame(&case.config, &case.motion, i);
            let Some(status) = pipeline.process(&frame, &mut tracker) else { continue };
            if status.state == TrackingState::Lost {
                lost += 1;
            } else {
                tracked += 1;
                digest = digest_pose(digest, &status.current_pose);
            }
        }
        let got = (tracked, lost, tracker.fused_points().len(), tracker.keyframes().len(), digest);
        println!("{}: tracked {} lost {} fused {} keyframes {} digest {:#x}", case.name, got.0, got.1, got.2, got.3, got.4);
        assert_eq!(got, case.want, "{} changed (review finding M5: these passes must be untouched)", case.name);
    }
}
