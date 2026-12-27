//! Following an object on a graphics card without pauses between the graphs.
//!
//! Run one by one, every graph waits for the card, copies its results to main memory and back up again for the next
//! one. In those gaps the card lowers its clock: a Radeon RX 6900 XT falls from 2.3 GHz to about 0.6 GHz within
//! milliseconds, and the picture step then takes 33 ms instead of 22. Here all graphs share one device and one command
//! queue, are submitted one after the other without waiting, and pass the picture's features on in the card's memory.
//! Only the decoder's results are waited for.

use crate::graphs::{MaskDecoderOutput, Sam2Graphs, read_decoder};
use crate::manifest::ModelFiles;
use crate::memory_bank::AssembledMemory;
use crate::runtime::{ActiveProvider, DmlQueue, OrtRuntime};
use crate::{Result, SegmentError};
use ndarray::{Array2, Array3, Array4};
use ort::editor::{Graph, Model, Node, ONNX_DOMAIN, Opset};
use ort::memory::{AllocationDevice, AllocatorType, MemoryInfo, MemoryType};
use ort::operator::Attribute;
use ort::session::builder::GraphOptimizationLevel;
use ort::session::{IoBinding, NoSelectedOutputs, RunOptions, Session};
use ort::value::{DynValue, Outlet, Shape, SymbolicDimensions, Tensor, TensorElementType, TensorRef, ValueType};
use std::time::Instant;

/// What one picture gave: the decoder's results and, still on the card, the features the memory encoder needs.
pub(crate) struct ChainStep {
    pub decoded: MaskDecoderOutput,
    pub feats2: DynValue,
    /// Submitting the picture and the memory (ms); the card is still working on them afterwards.
    pub submit_vision_ms: f32,
    pub submit_attention_ms: f32,
    /// Submitting the decoder and waiting for the results of the whole chain (ms).
    pub decode_and_wait_ms: f32,
}

pub(crate) struct GpuChain {
    vision: IoBinding,
    to_tokens: (Session, IoBinding),
    attention: IoBinding,
    to_map: (Session, IoBinding),
    /// The decoder with exactly one (padding) point. With an open number of points it cannot be compiled into one
    /// block and runs as several hundred pieces.
    decoder: (Session, IoBinding),
    memory: IoBinding,
    no_wait: RunOptions<NoSelectedOutputs>,
    #[cfg(test)]
    pub(crate) fault: Option<MemoryFault>,
}

/// What a test lets the memory step do wrong.
#[cfg(test)]
#[derive(Clone, Copy, PartialEq)]
pub(crate) enum MemoryFault {
    Fails,
    WrongValues,
}

impl GpuChain {
    /// The chain for `graphs`, whose sessions must have been created on `queue`.
    pub(crate) fn new(runtime: &OrtRuntime, queue: &DmlQueue, models: &ModelFiles, graphs: &Sam2Graphs) -> Result<Self> {
        if !matches!(graphs.provider, ActiveProvider::DirectMl { .. }) {
            return Err(SegmentError::InvalidInput("the chain needs a graphics card".into()));
        }
        // DirectML calls its memory device 0 whichever card it runs on. With the number of a second card here, no
        // allocator is found and every run fails.
        let on_card = MemoryInfo::new(AllocationDevice::DIRECTML, 0, AllocatorType::Device, MemoryType::Default)?;
        let in_main_memory = MemoryInfo::new(AllocationDevice::CPU, 0, AllocatorType::Device, MemoryType::CPUOutput)?;
        let bound = |session: &Session, outputs: &[&str], place: &MemoryInfo<'_>| -> Result<IoBinding> {
            let mut binding = session.create_binding()?;
            for name in outputs {
                binding.bind_output_to_device(*name, place)?;
            }
            Ok(binding)
        };
        let builder = || runtime.dml_builder(queue, GraphOptimizationLevel::Level3);

        let c = graphs.constants.hidden_dim as i64;
        let tokens = graphs.constants.spatial_tokens_per_memory_block as i64;
        let side = (tokens as f64).sqrt() as i64;
        if side * side != tokens {
            return Err(SegmentError::InvalidInput(format!("{tokens} features are not a square")));
        }
        let to_tokens = reorder_model([1, c, side, side], [2, 3, 0, 1], &[tokens, 1, c])?.into_session(&builder()?)?;
        let to_map = reorder_model([1, 1, tokens, c], [0, 1, 3, 2], &[1, c, side, side])?.into_session(&builder()?)?;
        let decoder = builder()?.with_dimension_override("num_points", 1)?.commit_from_file(&models.mask_decoder.path)?;

        let mut no_wait = RunOptions::new()?;
        no_wait.disable_device_sync()?;
        Ok(Self {
            vision: bound(&graphs.vision_encoder, &["feats0", "feats1", "feats2"], &on_card)?,
            attention: bound(&graphs.memory_attention, &["conditioned_features"], &on_card)?,
            memory: bound(&graphs.memory_encoder, &["memory_tokens", "memory_pos_enc"], &in_main_memory)?,
            to_tokens: { let b = bound(&to_tokens, &["out"], &on_card)?; (to_tokens, b) },
            to_map: { let b = bound(&to_map, &["out"], &on_card)?; (to_map, b) },
            decoder: { let b = bound(&decoder, &["high_res_masks", "iou_scores", "object_pointer", "object_score_logits"], &in_main_memory)?; (decoder, b) },
            no_wait,
            #[cfg(test)]
            fault: None,
        })
    }

    /// Follows the object into a picture. `assemble` puts the memory together; it runs while the card already works
    /// on the picture.
    pub(crate) fn track(
        &mut self,
        graphs: &mut Sam2Graphs,
        pixel_values: &Array4<f32>,
        assemble: impl FnOnce() -> Result<AssembledMemory>,
        points: &Array4<f32>,
        labels: &Array3<i32>,
    ) -> Result<ChainStep> {
        let ms = |t: Instant| t.elapsed().as_secs_f32() * 1000.0;
        let t = Instant::now();
        self.vision.bind_input("pixel_values", &*TensorRef::from_array_view(pixel_values.view())?)?;
        let (feats0, feats1, feats2) = {
            let mut features = graphs.vision_encoder.run_binding_with_options(&self.vision, &self.no_wait)?;
            let mut take = |name: &'static str| features.remove(name).ok_or(SegmentError::InvalidShape { name, detail: "missing output".into() });
            (take("feats0")?, take("feats1")?, take("feats2")?)
        };
        let submit_vision_ms = ms(t);

        let t = Instant::now();
        let memory = assemble()?;
        let tokens = run_one(&mut self.to_tokens, "in", &feats2, &self.no_wait)?;
        self.attention.bind_input("current_vision_features", &tokens)?;
        graphs.bind_memory(&mut self.attention, &memory)?;
        let conditioned = graphs
            .memory_attention
            .run_binding_with_options(&self.attention, &self.no_wait)?
            .remove("conditioned_features")
            .ok_or(SegmentError::InvalidShape { name: "conditioned_features", detail: "missing output".into() })?;
        let conditioned = run_one(&mut self.to_map, "in", &conditioned, &self.no_wait)?;
        let submit_attention_ms = ms(t);

        let t = Instant::now();
        let (session, binding) = &mut self.decoder;
        binding.bind_input("feats0", &feats0)?;
        binding.bind_input("feats1", &feats1)?;
        binding.bind_input("feats2", &conditioned)?;
        binding.bind_input("input_points", &*TensorRef::from_array_view(points.view())?)?;
        binding.bind_input("input_labels", &*TensorRef::from_array_view(labels.view())?)?;
        let decoded = read_decoder(&session.run_binding(binding)?, &graphs.constants)?;
        Ok(ChainStep { decoded, feats2, submit_vision_ms, submit_attention_ms, decode_and_wait_ms: ms(t) })
    }

    /// Encodes the picture's mask as memory for the next ones.
    pub(crate) fn encode_memory(&mut self, graphs: &mut Sam2Graphs, feats2: &DynValue, decoded: &MaskDecoderOutput) -> Result<(Vec<f32>, Vec<f32>)> {
        let score = Array2::from_elem((1, 1), decoded.object_score_logit);
        self.memory.bind_input("vision_features", feats2)?;
        self.memory.bind_input("pred_masks_high_res", &*TensorRef::from_array_view(decoded.high_res_mask.view())?)?;
        self.memory.bind_input("object_score_logits", &*TensorRef::from_array_view(score.view())?)?;
        self.memory.bind_input("is_mask_from_pts", &Tensor::from_array(([1usize], vec![false]))?)?;
        let outputs = graphs.memory_encoder.run_binding(&self.memory)?;
        let values = |name: &str| -> Result<Vec<f32>> { Ok(outputs[name].try_extract_tensor::<f32>()?.1.to_vec()) };
        #[cfg(test)]
        match self.fault {
            Some(MemoryFault::Fails) => return Err(SegmentError::InvalidInput("test fault".into())),
            Some(MemoryFault::WrongValues) => return Ok((values("memory_tokens")?.iter().map(|v| 5.0 - 8.0 * v).collect(), values("memory_pos_enc")?)),
            None => {}
        }
        Ok((values("memory_tokens")?, values("memory_pos_enc")?))
    }
}

fn run_one((session, binding): &mut (Session, IoBinding), input: &str, value: &DynValue, options: &RunOptions<NoSelectedOutputs>) -> Result<DynValue> {
    binding.bind_input(input, value)?;
    let mut outputs = session.run_binding_with_options(binding, options)?;
    outputs.remove("out").ok_or(SegmentError::InvalidShape { name: "out", detail: "missing output".into() })
}

/// A one-block model that transposes `in` by `perm` and gives the result (`out`) the shape `shape`.
fn reorder_model(from: [i64; 4], perm: [i64; 4], shape: &[i64]) -> Result<Model> {
    let outlet = |name: &str, dims: &[i64]| {
        Outlet::new(
            name,
            ValueType::Tensor {
                ty: TensorElementType::Float32,
                shape: Shape::new(dims.iter().copied()),
                dimension_symbols: SymbolicDimensions::empty(dims.len()),
            },
        )
    };
    let mut graph = Graph::new()?;
    graph.set_inputs([outlet("in", &from)])?;
    graph.set_outputs([outlet("out", shape)])?;
    graph.add_node(Node::new("Transpose", ONNX_DOMAIN, "transpose", ["in"], ["turned"], [Attribute::new("perm", perm.to_vec())?])?)?;
    graph.add_node(Node::new("Reshape", ONNX_DOMAIN, "reshape", ["turned", "shape"], ["out"], [])?)?;
    let mut dims = Tensor::<i64>::new(&ort::memory::Allocator::default(), [shape.len() as i64])?;
    dims.extract_tensor_mut().1.copy_from_slice(shape);
    graph.add_initializer("shape", dims, false)?;
    let mut model = Model::new([Opset::new(ONNX_DOMAIN, 17)?])?;
    model.set_graph(graph)?;
    Ok(model)
}
