//! Device frame intervals of a recording (offline, no scanner): the device counter (ms) of every
//! recorded frame, the step between frames, and whether frames repeat (same plane bytes). Says
//! what rate the scanner really delivered, whatever the host did with the frames.
//!
//! `cargo run --release -p scancraft-driver-revopoint --example frame_intervals -- <raw.bin> <layout> [width height]`
//!
//! `layout`: `hybrid` (StripeSpeckle 640x512), `fullfield` (DepthIrPair 640x512), `vcsel`
//! (IrSlotPairs 640x512), `laser` (JpegIrPair 1280x1024), `dots` (DotsAndLines 1280x1024).

use scancraft_driver_revopoint::{FrameDecoder, FrameLayout, PacketParser};

fn main() {
    let args: Vec<String> = std::env::args().collect();
    if args.len() < 3 {
        eprintln!("usage: frame_intervals <raw.bin> <hybrid|fullfield|vcsel|laser|dots> [width height]");
        std::process::exit(2);
    }
    let (layout, w, h) = match args[2].as_str() {
        "hybrid" => (FrameLayout::StripeSpeckle, 640, 512),
        "fullfield" => (FrameLayout::DepthIrPair, 640, 512),
        "vcsel" => (FrameLayout::IrSlotPairs, 640, 512),
        "laser" => (FrameLayout::JpegIrPair, 1280, 1024),
        "dots" => (FrameLayout::DotsAndLines, 1280, 1024),
        other => panic!("unknown layout {other}"),
    };
    let w = args.get(3).and_then(|s| s.parse().ok()).unwrap_or(w);
    let h = args.get(4).and_then(|s| s.parse().ok()).unwrap_or(h);
    let raw = scancraft_driver::recording::read_file(&args[1]).expect("recording");
    let mut parser = PacketParser::default();
    parser.push(&raw);
    let mut decoder = FrameDecoder::new(layout, w, h);
    let hash = |d: &[u8]| d.iter().step_by(7).fold(0xcbf29ce484222325u64, |h, &v| (h ^ v as u64).wrapping_mul(0x100000001b3));
    let (mut counters, mut repeats, mut failed) = (Vec::new(), 0usize, 0usize);
    let mut last_hash = None;
    while let Some(packet) = parser.next_packet() {
        match decoder.decode(&packet) {
            Ok(f) => {
                let hsh = hash(&f.ir_left.data) ^ hash(&f.ir_right.data).rotate_left(1) ^ f.extra_planes.iter().fold(0, |a, p| a ^ hash(&p.data));
                if last_hash == Some(hsh) {
                    repeats += 1;
                }
                last_hash = Some(hsh);
                counters.push(f.device_counter as i64);
            }
            Err(_) => failed += 1,
        }
    }
    println!("{} frames decoded, {failed} not, {repeats} repeat the previous frame's images", counters.len());
    if counters.len() < 2 {
        return;
    }
    let mut steps: Vec<i64> = counters.windows(2).map(|p| p[1] - p[0]).collect();
    let span = counters.last().unwrap() - counters[0];
    println!("device time {:.1} s, {:.2} fps by the device counter", span as f64 / 1000.0, (counters.len() - 1) as f64 * 1000.0 / span.max(1) as f64);
    let mut hist = std::collections::BTreeMap::<i64, usize>::new();
    for &s in &steps {
        *hist.entry(s).or_default() += 1;
    }
    let mut common: Vec<(i64, usize)> = hist.into_iter().collect();
    common.sort_by(|a, b| b.1.cmp(&a.1));
    println!("most common steps (ms: count): {:?}", &common[..common.len().min(8)]);
    steps.sort();
    println!("step min {} median {} max {} ms", steps[0], steps[steps.len() / 2], steps[steps.len() - 1]);
}
