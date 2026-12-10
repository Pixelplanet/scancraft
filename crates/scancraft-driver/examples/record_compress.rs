//! How well and how fast the raw recorder compresses laser-like frames
//! (`docs/architecture/scan-sessions.md` section 8, "Compressed recordings").
//!
//! `cargo run --release -p scancraft-driver --example record_compress -- <folder> [frames per run (default 120)]`
//!
//! 1. One thread, in memory: per kind of synthetic frame (`recording::synth`), the ratio and the
//!    compression / decompression speed of one 2.6 MB record.
//! 2. The recorder end to end: the same frames pushed flat out (waiting while the queue is full,
//!    so nothing is dropped) through `RawRecorder` with 1, 2, 3, 4 and 6 compression threads and
//!    once without compression, written to `<folder>`, including the final `sync_data`. MB/s is
//!    input (record) bytes per second.
//!
//! 3. Paced like the laser scan over USB: 104 frames per second (270 MB/s of input) for 10 s with the
//!    default options (`PACED_SECS` to change): records dropped and the most bytes ever queued.
//!
//! Output is a table in the markdown form the docs use. The files are deleted afterwards.

use scancraft_driver::recording::container::{self, RecordReader};
use scancraft_driver::recording::synth::{frame, FrameKind, FRAME_BYTES};
use scancraft_driver::recording::{open_file, wait_finished, RawRecorder, RecordStats, RecorderOptions};
use std::io::Read;
use std::sync::atomic::Ordering;
use std::time::{Duration, Instant};

const KINDS: [(&str, FrameKind); 6] = [
    ("laser, noise 0.7", FrameKind::Laser { sigma: 0.7 }),
    ("laser, noise 1.5", FrameKind::Laser { sigma: 1.5 }),
    ("laser, noise 3", FrameKind::Laser { sigma: 3.0 }),
    ("laser, noise 6", FrameKind::Laser { sigma: 6.0 }),
    ("all noise (worst case)", FrameKind::AllNoise),
    ("bright full-field-like", FrameKind::Bright),
];

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let dir = std::path::PathBuf::from(args.get(1).expect("folder"));
    let frames: usize = args.get(2).and_then(|v| v.parse().ok()).unwrap_or(120);
    std::fs::create_dir_all(&dir).unwrap();
    println!("{} logical processors\n", std::thread::available_parallelism().map(|n| n.get()).unwrap_or(0));

    println!("One thread, in memory, 2.6 MB records (zstd level {}):\n", container::ZSTD_LEVEL);
    println!("| frames | ratio | compress MB/s | decompress MB/s |");
    println!("| --- | ---: | ---: | ---: |");
    let pool: Vec<(&str, Vec<Vec<u8>>)> = KINDS.iter().map(|(n, k)| (*n, (0..6u64).map(|s| frame(*k, s + 1)).collect())).collect();
    for (name, set) in &pool {
        let total: usize = set.iter().map(|f| f.len()).sum();
        let mut ctx = None;
        let t0 = Instant::now();
        let encoded: Vec<_> = set.iter().map(|f| container::encode(f.clone(), true, &mut ctx)).collect();
        let secs = t0.elapsed().as_secs_f64();
        // The copy in `f.clone()` is part of the time: the recorder gets owned records too.
        let stored: usize = encoded.iter().map(|e| container::CHUNK_HEADER + e.payload.len()).sum();
        let mut file = container::MAGIC.to_vec();
        for e in &encoded {
            file.extend_from_slice(&e.header());
            file.extend_from_slice(&e.payload);
        }
        let t1 = Instant::now();
        let mut back = Vec::with_capacity(total);
        RecordReader::new(&file[..]).unwrap().read_to_end(&mut back).unwrap();
        let dsecs = t1.elapsed().as_secs_f64();
        assert!(back == set.concat(), "round trip");
        println!("| {name} | {:.2} | {:.0} | {:.0} |", total as f64 / stored as f64, total as f64 / 1e6 / secs, total as f64 / 1e6 / dsecs);
    }

    println!("\nRecorder end to end, {frames} frames ({:.0} MB) per run:\n", (frames * FRAME_BYTES) as f64 / 1e6);
    println!("| frames | threads | ratio | MB/s in | MB/s written | dropped |");
    println!("| --- | ---: | ---: | ---: | ---: | ---: |");
    for (name, set) in &pool {
        for (compress, threads) in [(false, 1), (true, 1), (true, 2), (true, 3), (true, 4), (true, 6)] {
            let path = dir.join("record_compress.bin");
            let _ = std::fs::remove_file(&path);
            let stats = RecordStats::new();
            let limit = 256 << 20;
            let rec = RawRecorder::open_with(&path, false, stats.clone(), limit, RecorderOptions { compress, threads }).unwrap();
            let t0 = Instant::now();
            for i in 0..frames {
                // Flat out without dropping: wait while the queue is full.
                while stats.queued_bytes.load(Ordering::Relaxed) as usize + FRAME_BYTES > limit {
                    std::thread::sleep(Duration::from_micros(200));
                }
                rec.push(set[i % set.len()].clone());
            }
            drop(rec);
            assert!(wait_finished(&[stats.clone()], Duration::from_secs(600)));
            let secs = t0.elapsed().as_secs_f64();
            let s = stats.snapshot();
            assert_eq!(s.records_dropped, 0);
            {
                let mut head = vec![0u8; FRAME_BYTES];
                open_file(&path).unwrap().read_exact(&mut head).unwrap();
                assert!(head == set[0], "first record reads back");
            }
            println!(
                "| {name} | {} | {:.2} | {:.0} | {:.0} | {} |",
                if compress { threads.to_string() } else { "none".into() },
                s.compression_ratio.unwrap_or(1.0),
                s.bytes_in.unwrap_or(0) as f64 / 1e6 / secs,
                s.bytes_written as f64 / 1e6 / secs,
                s.records_dropped
            );
            let _ = std::fs::remove_file(&path);
        }
    }

    let secs: f64 = std::env::var("PACED_SECS").ok().and_then(|v| v.parse().ok()).unwrap_or(10.0);
    println!("\nPaced at 104 fps ({:.0} MB/s in) for {secs} s, default options:\n", 104.0 * FRAME_BYTES as f64 / 1e6);
    println!("| frames | compress | dropped | max queued MB | ratio | MB/s written |");
    println!("| --- | --- | ---: | ---: | ---: | ---: |");
    for (name, set) in pool.iter().filter(|(n, _)| n.starts_with("laser, noise 1.5") || n.starts_with("laser, noise 6")) {
        for compress in [false, true] {
            let path = dir.join("record_compress_paced.bin");
            let _ = std::fs::remove_file(&path);
            let stats = RecordStats::new();
            let rec = RawRecorder::open_with(&path, false, stats.clone(), scancraft_driver::recording::DEFAULT_QUEUE_BYTES, RecorderOptions { compress, ..RecorderOptions::default() }).unwrap();
            let interval = Duration::from_secs_f64(1.0 / 104.0);
            let t0 = Instant::now();
            let mut next = t0;
            let mut i = 0;
            while t0.elapsed().as_secs_f64() < secs {
                rec.push(set[i % set.len()].clone());
                i += 1;
                next += interval;
                if let Some(wait) = next.checked_duration_since(Instant::now()) {
                    std::thread::sleep(wait);
                }
            }
            drop(rec);
            assert!(wait_finished(&[stats.clone()], Duration::from_secs(600)));
            let s = stats.snapshot();
            println!(
                "| {name} | {} | {} | {:.0} | {:.2} | {:.0} |",
                if compress { "zstd" } else { "off" },
                s.records_dropped,
                s.max_queued_bytes as f64 / 1e6,
                s.compression_ratio.unwrap_or(1.0),
                s.bytes_written as f64 / 1e6 / t0.elapsed().as_secs_f64()
            );
            let _ = std::fs::remove_file(&path);
        }
    }
}
