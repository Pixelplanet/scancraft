//! What one graph of the AI models costs on this computer's graphics card, with invented inputs.
//!
//! `graph_timing <variant> <graph> [prof|no] [pause ms] [outputs]`, for example
//! `graph_timing sam21-tiny-512-mem2-fp16 vision_encoder no 0 feats0,feats1,feats2,pos2`.
//! `prof` writes ONNX Runtime's profile (which nodes run where) to the temp folder; `pause` waits between the runs, as
//! a live scan does; `outputs` fetches only these. With the environment variable `FIXED` set, the decoder is compiled for
//! exactly one point, as the live chain does.
use ort::{
    ep,
    session::{Session, builder::GraphOptimizationLevel},
    value::Tensor,
};
use scancraft_segment::{OrtRuntime, RuntimeFiles};
use std::time::Instant;
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let ai = std::path::PathBuf::from(std::env::var("LOCALAPPDATA")?).join("ScanCraft/ai");
    let rt = OrtRuntime::init(&RuntimeFiles::ort_1244_dml_from_dir(&ai.join("runtime/ort-1.24.4-dml")))?;
    let a: Vec<String> = std::env::args().skip(1).collect();
    let (variant, graph, prof, pause) = (
        &a[0],
        &a[1],
        a.get(2).is_some_and(|s| s == "prof"),
        a.get(3).and_then(|s| s.parse::<u64>().ok()).unwrap_or(0),
    );
    let path = ai.join("models").join(variant).join(format!("{graph}.onnx"));
    let mut b = Session::builder(rt.environment())?
        .with_optimization_level(GraphOptimizationLevel::Level3)?
        .with_memory_pattern(false)?
        .with_parallel_execution(false)?
        .with_execution_providers([ep::DirectML::default().with_device_id(0).build()])?;
    if std::env::var_os("FIXED").is_some() {
        b = b.with_dimension_override("num_points", 1)?;
    }
    if prof {
        b = b.with_profiling(std::env::temp_dir().join(format!("{variant}-{graph}")))?;
    }
    let t = Instant::now();
    let mut s = b.commit_from_file(&path)?;
    println!("load {:.0} ms", t.elapsed().as_secs_f64() * 1e3);
    let mut inputs: Vec<(String, Vec<i64>, String)> = Vec::new();
    for i in s.inputs() {
        let d = format!("{:?}", i.dtype());
        println!("in  {} {}", i.name(), d);
        inputs.push((
            i.name().to_string(),
            // A dynamic size is the number of prompt points: 1 while a mask only follows its object.
            i.dtype().tensor_shape().map(|x| x.iter().map(|&n| if n < 0 { 1 } else { n }).collect()).unwrap_or_default(),
            d,
        ));
    }
    for o in s.outputs() {
        println!("out {} {:?}", o.name(), o.dtype());
    }
    let sel: Vec<String> = a.get(4).map(|s| s.split(',').map(str::to_string).collect()).unwrap_or_default();
    let opts = if sel.is_empty() {
        None
    } else {
        let selected = sel
            .iter()
            .fold(ort::session::OutputSelector::no_default(), |o, n| o.with(n.clone()));
        Some(ort::session::RunOptions::new()?.with_outputs(selected))
    };
    let mut ms = Vec::new();
    for _ in 0..40 {
        let mut v: Vec<(String, ort::session::SessionInputValue)> = Vec::new();
        for (n, d, ty) in &inputs {
            let c: i64 = d.iter().product();
            v.push((
                n.clone(),
                if ty.contains("Bool") {
                    Tensor::from_array((d.clone(), vec![false; c as usize]))?.into()
                } else if ty.contains("Int32") {
                    Tensor::from_array((d.clone(), vec![-1i32; c as usize]))?.into()
                } else {
                    let data: Vec<f32> = (0..c).map(|k| ((k * 7919 % 1000) as f32) / 500.0 - 1.0).collect();
                    Tensor::from_array((d.clone(), data))?.into()
                },
            ));
        }
        let t = Instant::now();
        let out = match &opts {
            Some(o) => s.run_with_options(v, o)?,
            None => s.run(v)?,
        };
        let _ = out
            .iter()
            .map(|(_, v)| v.try_extract_array::<f32>().map(|a| a.len()).unwrap_or(0))
            .sum::<usize>();
        drop(out);
        ms.push(t.elapsed().as_secs_f64() * 1e3);
        if pause > 0 {
            std::thread::sleep(std::time::Duration::from_millis(pause));
        }
    }
    let mut w = ms[5..].to_vec();
    w.sort_by(f64::total_cmp);
    println!(
        "pause {pause} ms, outputs {}",
        if sel.is_empty() { "all".into() } else { sel.join(",") }
    );
    println!(
        "{variant} {graph}: first {:.1}, median {:.1}, best {:.1}, worst {:.1} ms",
        ms[0],
        w[w.len() / 2],
        w[0],
        w[w.len() - 1]
    );
    if prof {
        println!("{}", s.end_profiling()?);
    }
    Ok(())
}
