//! Fuses a headset recording into a point cloud:
//! `cargo run --release -p scancraft-headset --example fuse_recording -- IN.sfscan OUT.ply [VOXEL_MM]`

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let [input, output, rest @ ..] = &args[..] else { return Err("usage: fuse_recording IN.sfscan OUT.ply [VOXEL_MM]".into()) };
    let mut config = scancraft_headset::FuseConfig::default();
    if let Some(v) = rest.first() {
        config.voxel_mm = v.parse()?;
    }
    let start = std::time::Instant::now();
    let r = scancraft_headset::fuse_recording(input.as_ref(), &config)?;
    scancraft_io::save_ply_binary(&r.surface, output)?;
    println!("{} frames ({} skipped), {} points at {} mm in {:.1} s{}", r.frames, r.skipped, r.surface.len(), r.voxel_mm, start.elapsed().as_secs_f32(), if r.cut_off { ", cut off" } else { "" });
    Ok(())
}
