//! Typed ONNX Runtime session wrappers for the four SAM 2.1 video graphs.

use crate::chain::GpuChain;
use crate::manifest::ModelFiles;
use crate::memory_bank::{AssembledMemory, ModelConstants};
use crate::runtime::{ActiveProvider, OrtRuntime};
use crate::{Result, SegmentError};
use ndarray::{Array1, Array3, Array4, ArrayView3, ArrayView4};
use ort::session::{HasSelectedOutputs, IoBinding, OutputSelector, RunOptions, Session, SessionInputValue, SessionOutputs};
use ort::session::builder::GraphOptimizationLevel;
use ort::value::TensorRef;
use std::borrow::Cow;

/// Visual features extracted by `vision_encoder.onnx` for one frame.
#[derive(Debug, Clone)]
pub struct VisionFeatures {
    pub feats0: Array4<f32>,
    pub feats1: Array4<f32>,
    pub feats2: Array4<f32>,
}

/// Raw predictions emitted by `mask_decoder.onnx`.
#[derive(Debug, Clone)]
pub struct MaskDecoderOutput {
    /// Selected high-resolution mask logits `[1, 1, 1024, 1024]`.
    pub high_res_mask: Array4<f32>,
    /// Selected IoU score for the chosen mask.
    pub iou_score: f32,
    /// Object presence score logit (`<= 0` indicates occluded / missing object).
    pub object_score_logit: f32,
    /// Object pointer vector of length `hidden_dim` (256).
    pub object_pointer: Vec<f32>,
}

/// The four SAM 2.1 ONNX graph sessions bound to one [`ActiveProvider`].
pub struct Sam2Graphs {
    pub vision_encoder: Session,
    pub mask_decoder: Session,
    pub memory_attention: Session,
    pub memory_encoder: Session,
    pub constants: ModelConstants,
    pub provider: ActiveProvider,
    fetch: Fetch,
    /// `pos2` as the memory attention takes it (`[tokens, 1, hidden_dim]`): it depends on the picture size only, so it
    /// is fetched once per model.
    vision_pos: Option<Array3<f32>>,
}

/// The outputs read back from each graph. Copying an unused one from the card costs time on every run: `pos0` and `pos1`
/// of the vision encoder alone are 20 MB at 512 px.
struct Fetch {
    vision: RunOptions<HasSelectedOutputs>,
    vision_with_pos: RunOptions<HasSelectedOutputs>,
    decoder: RunOptions<HasSelectedOutputs>,
}

impl Fetch {
    fn new() -> Result<Self> {
        let only = |names: &[&str]| -> Result<_> {
            let selected = names.iter().fold(OutputSelector::no_default(), |o, n| o.with(*n));
            Ok(RunOptions::new()?.with_outputs(selected))
        };
        Ok(Self {
            vision: only(&["feats0", "feats1", "feats2"])?,
            vision_with_pos: only(&["feats0", "feats1", "feats2", "pos2"])?,
            decoder: only(&["high_res_masks", "iou_scores", "object_pointer", "object_score_logits"])?,
        })
    }
}

impl Sam2Graphs {
    /// Verifies `models` SHA-256 digests and loads all four ONNX graphs onto `provider`.
    pub fn load(runtime: &OrtRuntime, models: &ModelFiles, provider: ActiveProvider) -> Result<Self> {
        models.verify_all()?;
        Ok(Self::load_preverified(runtime, models, provider, false)?.0)
    }

    /// Loads all four ONNX graphs onto `provider` assuming `models` have already been verified, and on a graphics card
    /// the chain that runs them without pauses if `with_chain` asks for it (`None` if the card cannot do it).
    pub(crate) fn load_preverified(runtime: &OrtRuntime, models: &ModelFiles, provider: ActiveProvider, with_chain: bool) -> Result<(Self, Option<GpuChain>)> {
        let constants = ModelConstants::from_file(&models.constants_json.path)?;
        let opt = GraphOptimizationLevel::Level3;

        // On a card, all graphs share one queue, so that they can work as a chain (`GpuChain`).
        let queue = match &provider {
            ActiveProvider::DirectMl { device_id, .. } if with_chain => runtime
                .dml_queue(*device_id)
                .and_then(|q| runtime.dml_builder(&q, opt).map(|_| q))
                .map_err(|e| log::warn!("AI graphs run one by one, no shared queue on {provider}: {e}"))
                .ok(),
            _ => None,
        };
        let open = |path: &std::path::Path| match &queue {
            Some(q) => Ok(runtime.dml_builder(q, opt)?.commit_from_file(path)?),
            None => runtime.create_session(path, &provider, opt),
        };
        let vision_encoder = open(&models.vision_encoder.path)?;
        let mask_decoder = open(&models.mask_decoder.path)?;
        let memory_attention = open(&models.memory_attention.path)?;
        let memory_encoder = open(&models.memory_encoder.path)?;

        let graphs = Self { vision_encoder, mask_decoder, memory_attention, memory_encoder, constants, provider, fetch: Fetch::new()?, vision_pos: None };
        let chain = queue.and_then(|q| {
            GpuChain::new(runtime, &q, models, &graphs).map_err(|e| log::warn!("AI graphs run one by one on {}: {e}", graphs.provider)).ok()
        });
        Ok((graphs, chain))
    }

    /// Runs `vision_encoder.onnx` on `pixel_values` `[1, 3, image_size, image_size]`.
    pub fn encode_image(&mut self, pixel_values: &Array4<f32>) -> Result<VisionFeatures> {
        let options = if self.vision_pos.is_some() { &self.fetch.vision } else { &self.fetch.vision_with_pos };
        let outputs = self.vision_encoder.run_with_options(
            ort::inputs! { "pixel_values" => TensorRef::from_array_view(pixel_values.view())? },
            options,
        )?;
        if self.vision_pos.is_none() {
            let pos2 = extract_4d(&outputs, "pos2")?;
            let (_, c, h, w) = pos2.dim();
            self.vision_pos = Some(nchw_to_seq_1_c(&pos2, h * w, c));
        }
        Ok(VisionFeatures {
            feats0: extract_4d(&outputs, "feats0")?,
            feats1: extract_4d(&outputs, "feats1")?,
            feats2: extract_4d(&outputs, "feats2")?,
        })
    }

    /// Runs `memory_attention.onnx` on `feats2` conditioned on `assembled` (after a first [`Self::encode_image`]).
    /// Returns conditioned features shaped `[1, hidden_dim, f_h, f_w]` (`[1, 256, 64, 64]`).
    pub fn attend_memory(&mut self, feats2: &Array4<f32>, assembled: &AssembledMemory) -> Result<Array4<f32>> {
        let (b, c, fh, fw) = feats2.dim();
        if b != 1 || c != self.constants.hidden_dim || fh * fw != self.constants.spatial_tokens_per_memory_block {
            return Err(SegmentError::InvalidShape {
                name: "feats2",
                detail: format!("unexpected shape [{b}, {c}, {fh}, {fw}]"),
            });
        }
        let hw = fh * fw;
        let curr_feats = nchw_to_seq_1_c(feats2, hw, c);
        let mut inputs: Vec<(Cow<'_, str>, SessionInputValue<'_>)> = vec![("current_vision_features".into(), TensorRef::from_array_view(curr_feats.view())?.into())];
        for (name, tensor) in memory_inputs(&self.constants, self.vision_pos.as_ref(), assembled)? {
            inputs.push((name.into(), tensor.into()));
        }
        let outputs = self.memory_attention.run(inputs)?;

        let cond_dyn = outputs["conditioned_features"].try_extract_array::<f32>()?;
        conditioned_to_nchw(cond_dyn.shape(), cond_dyn.as_slice().ok_or_else(|| SegmentError::InvalidShape {
            name: "conditioned_features",
            detail: "non-contiguous output tensor".into(),
        })?, c, fh, fw)
    }

    /// Binds everything but the picture's features to the memory attention.
    pub(crate) fn bind_memory(&self, binding: &mut IoBinding, assembled: &AssembledMemory) -> Result<()> {
        for (name, tensor) in memory_inputs(&self.constants, self.vision_pos.as_ref(), assembled)? {
            binding.bind_input(name, &*tensor)?;
        }
        Ok(())
    }

    /// Runs `mask_decoder.onnx` with features and encoded points/labels.
    pub fn decode_mask(
        &mut self,
        feats0: &Array4<f32>,
        feats1: &Array4<f32>,
        feats2_or_cond: &Array4<f32>,
        input_points: &Array4<f32>,
        input_labels: &ndarray::Array3<i32>,
    ) -> Result<MaskDecoderOutput> {
        let inputs = ort::inputs! {
            "feats0" => TensorRef::from_array_view(feats0.view())?,
            "feats1" => TensorRef::from_array_view(feats1.view())?,
            "feats2" => TensorRef::from_array_view(feats2_or_cond.view())?,
            "input_points" => TensorRef::from_array_view(input_points.view())?,
            "input_labels" => TensorRef::from_array_view(input_labels.view())?,
        };
        let outputs = self.mask_decoder.run_with_options(inputs, &self.fetch.decoder)?;

        read_decoder(&outputs, &self.constants)
    }

    /// Runs `memory_encoder.onnx` to encode the current frame's mask into spatial memory.
    pub fn encode_memory(
        &mut self,
        vision_feats2: &Array4<f32>,
        high_res_mask: &Array4<f32>,
        object_score_logit: f32,
        is_mask_from_pts: bool,
    ) -> Result<(Vec<f32>, Vec<f32>)> {
        let obj_logits = ndarray::Array2::from_elem((1, 1), object_score_logit);
        let from_pts = Array1::from_vec(vec![is_mask_from_pts]);

        let outputs = self.memory_encoder.run(ort::inputs! {
            "vision_features" => TensorRef::from_array_view(vision_feats2.view())?,
            "pred_masks_high_res" => TensorRef::from_array_view(high_res_mask.view())?,
            "object_score_logits" => TensorRef::from_array_view(obj_logits.view())?,
            "is_mask_from_pts" => TensorRef::from_array_view(from_pts.view())?,
        })?;

        let mem_tokens = outputs["memory_tokens"].try_extract_tensor::<f32>()?.1.to_vec();
        let mem_pos = outputs["memory_pos_enc"].try_extract_tensor::<f32>()?.1.to_vec();
        Ok((mem_tokens, mem_pos))
    }
}

/// Reads the decoder's results and keeps the best of its masks.
pub(crate) fn read_decoder(outputs: &SessionOutputs<'_>, constants: &ModelConstants) -> Result<MaskDecoderOutput> {
        let iou_arr = outputs["iou_scores"].try_extract_array::<f32>()?;
        let iou_slice = iou_arr.as_slice().ok_or_else(|| SegmentError::InvalidShape {
            name: "iou_scores",
            detail: "non-contiguous iou_scores".into(),
        })?;
        let (best_idx, best_iou) = iou_slice
            .iter()
            .copied()
            .enumerate()
            .max_by(|a, b| a.1.total_cmp(&b.1))
            .unwrap_or((0, 0.0));

        let obj_arr = outputs["object_score_logits"].try_extract_array::<f32>()?;
        let object_score_logit = obj_arr.iter().copied().next().unwrap_or(0.0);

        let ptr_arr = outputs["object_pointer"].try_extract_array::<f32>()?;
        let ptr_slice = ptr_arr.as_slice().ok_or_else(|| SegmentError::InvalidShape {
            name: "object_pointer",
            detail: "non-contiguous object_pointer".into(),
        })?;
        let hidden = constants.hidden_dim;
        if ptr_slice.len() < hidden {
            return Err(SegmentError::InvalidShape {
                name: "object_pointer",
                detail: format!("expected at least {hidden} floats, got {}", ptr_slice.len()),
            });
        }
        let object_pointer = ptr_slice[..hidden].to_vec();

        let hr_arr = outputs["high_res_masks"].try_extract_array::<f32>()?;
        let s = constants.image_size as usize;
        let plane = s * s;
        let hr_slice = hr_arr.as_slice().ok_or_else(|| SegmentError::InvalidShape {
            name: "high_res_masks",
            detail: "non-contiguous high_res_masks".into(),
        })?;
        let num_masks = hr_slice.len() / plane;
        if num_masks == 0 || hr_slice.len() % plane != 0 {
            return Err(SegmentError::InvalidShape {
                name: "high_res_masks",
                detail: format!("unexpected shape {:?} for {s}x{s} mask", hr_arr.shape()),
            });
        }
        let chosen = if num_masks == 1 { 0 } else { best_idx.min(num_masks - 1) };
        let mask_data = hr_slice[chosen * plane..(chosen + 1) * plane].to_vec();
        let high_res_mask = Array4::from_shape_vec((1, 1, s, s), mask_data)
            .map_err(|e| SegmentError::InvalidShape { name: "high_res_masks", detail: e.to_string() })?;

        Ok(MaskDecoderOutput { high_res_mask, iou_score: best_iou, object_score_logit, object_pointer })
}

/// The memory attention's inputs apart from the picture's features.
fn memory_inputs<'a>(constants: &ModelConstants, vision_pos: Option<&'a Array3<f32>>, assembled: &'a AssembledMemory) -> Result<Vec<(&'static str, TensorRef<'a, f32>)>> {
    let vision_pos = vision_pos.ok_or_else(|| SegmentError::InvalidInput("no picture encoded yet".into()))?;
    let spatial = (assembled.spatial_len, 1, constants.mem_dim);
    let pointer = (assembled.pointer_len, 1, constants.mem_dim);
    let mut inputs = vec![("current_vision_position_embeddings", TensorRef::from_array_view(vision_pos.view())?)];
    for (name, shape, data) in [
        ("spatial_memory", spatial, &assembled.spatial_memory),
        ("spatial_memory_position_embeddings", spatial, &assembled.spatial_memory_pos),
        ("pointer_memory", pointer, &assembled.pointer_memory),
        ("pointer_memory_position_embeddings", pointer, &assembled.pointer_memory_pos),
    ] {
        let view = ArrayView3::from_shape(shape, data).map_err(|e| SegmentError::InvalidShape { name, detail: e.to_string() })?;
        inputs.push((name, TensorRef::from_array_view(view)?));
    }
    // The bank fills in the mask exactly when the model has this input.
    if let Some(bias) = &assembled.attention_bias {
        let view = ArrayView4::from_shape((1, 1, 1, bias.len()), bias)
            .map_err(|e| SegmentError::InvalidShape { name: "memory_attention_mask", detail: e.to_string() })?;
        inputs.push(("memory_attention_mask", TensorRef::from_array_view(view)?));
    }
    Ok(inputs)
}

fn extract_4d(outputs: &SessionOutputs<'_>, name: &'static str) -> Result<Array4<f32>> {
    let view = outputs[name].try_extract_array::<f32>()?;
    let owned = view.to_owned();
    owned.into_dimensionality::<ndarray::Ix4>().map_err(|e| SegmentError::InvalidShape { name, detail: e.to_string() })
}

fn nchw_to_seq_1_c(arr: &Array4<f32>, hw: usize, c: usize) -> Array3<f32> {
    let mut out_vec = vec![0.0f32; hw * c];
    if let Some(src) = arr.as_slice() {
        for ch in 0..c {
            let ch_slice = &src[ch * hw..(ch + 1) * hw];
            for (pos, &val) in ch_slice.iter().enumerate() {
                out_vec[pos * c + ch] = val;
            }
        }
    } else {
        let (_, _, h, w) = arr.dim();
        for ch in 0..c {
            for y in 0..h {
                for x in 0..w {
                    out_vec[(y * w + x) * c + ch] = arr[[0, ch, y, x]];
                }
            }
        }
    }
    Array3::from_shape_vec((hw, 1, c), out_vec).expect("matching seq shape")
}

fn conditioned_to_nchw(shape: &[usize], data: &[f32], c: usize, fh: usize, fw: usize) -> Result<Array4<f32>> {
    let hw = fh * fw;
    let total = c * hw;
    if data.len() != total {
        return Err(SegmentError::InvalidShape {
            name: "conditioned_features",
            detail: format!("expected {total} elements, got {} with shape {shape:?}", data.len()),
        });
    }
    if shape == [1, c, fh, fw] {
        return Array4::from_shape_vec((1, c, fh, fw), data.to_vec())
            .map_err(|e| SegmentError::InvalidShape { name: "conditioned_features", detail: e.to_string() });
    }
    if shape == [1, fh, fw, c] || shape.last() == Some(&c) {
        let mut out_vec = vec![0.0f32; total];
        for (pos, chunk) in data.chunks_exact(c).enumerate() {
            for (ch, &val) in chunk.iter().enumerate() {
                out_vec[ch * hw + pos] = val;
            }
        }
        return Array4::from_shape_vec((1, c, fh, fw), out_vec)
            .map_err(|e| SegmentError::InvalidShape { name: "conditioned_features", detail: e.to_string() });
    }
    Err(SegmentError::InvalidShape {
        name: "conditioned_features",
        detail: format!("unrecognized output layout {shape:?}"),
    })
}
