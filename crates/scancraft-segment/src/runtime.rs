//! Dynamic ONNX Runtime loading, DXGI adapter enumeration, and session configuration.

use crate::manifest::RuntimeFiles;
use crate::{Result, SegmentError};
use ort::environment::Environment;
use ort::AsPointer;
use ort::ep::directml::{self, DMLSessionBuilderExt};
use ort::ep;
use ort::session::Session;
use ort::session::builder::{GraphOptimizationLevel, SessionBuilder};
use std::path::Path;
use std::sync::{Arc, OnceLock};

/// Hardware DXGI GPU adapter discovered on Windows.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct GpuAdapterInfo {
    /// Zero-based DXGI adapter index, passed to `ep::DirectML::with_device_id`.
    pub device_id: i32,
    pub name: String,
    pub vendor_id: u32,
    pub device_pci_id: u32,
    pub dedicated_vram_bytes: u64,
    pub shared_mem_bytes: u64,
    pub driver_version: Option<String>,
}

/// Requested execution backend.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ExecutionPreference {
    /// Try each hardware DirectML adapter after verifying it against CPU; fall back to CPU.
    #[default]
    Auto,
    /// Use DirectML without falling back to CPU (`None` lets ORT pick its default GPU).
    DirectMl { device_id: Option<i32> },
    /// Force CPU execution provider.
    Cpu,
}

/// Execution provider actually selected for the loaded sessions.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ActiveProvider {
    DirectMl { device_id: i32, adapter_name: String },
    Cpu,
}

impl std::fmt::Display for ActiveProvider {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::DirectMl { device_id, adapter_name } => write!(f, "DirectML (device {device_id}: {adapter_name})"),
            Self::Cpu => write!(f, "CPU"),
        }
    }
}

/// Result of comparing a candidate GPU adapter's output against CPU on a 2-frame synthetic clip.
#[derive(Debug, Clone, PartialEq)]
pub struct SelfTestReport {
    pub provider: ActiveProvider,
    pub frame0_iou: f32,
    pub frame1_iou: f32,
    pub max_logit_diff: f32,
    pub passed: bool,
    pub message: String,
}

// Keep preloaded DLL handles alive for the lifetime of the process so onnxruntime.dll resolves
// the verified local DirectML.dll instead of falling back to System32.
static PRELOADED_LIBS: OnceLock<Vec<libloading::Library>> = OnceLock::new();
static ORT_ENV: OnceLock<(std::path::PathBuf, Environment)> = OnceLock::new();

/// Initialised ONNX Runtime environment backed by a verified `onnxruntime.dll`.
#[derive(Debug, Clone)]
pub struct OrtRuntime {
    env: Environment,
    _keep_alive: Arc<()>,
}

/// One opened graphics card (DirectML device and command queue) that several sessions share.
pub(crate) struct DmlQueue {
    owner: SessionBuilder,
}

impl OrtRuntime {
    /// Verifies `files` (SHA-256), preloads `DirectML.dll` / `onnxruntime_providers_shared.dll`,
    /// and initializes the process-global ONNX Runtime `Environment`.
    ///
    /// Note: ONNX Runtime allows one `Environment` per process; subsequent calls in the same
    /// process reuse the existing environment if it was initialized with the same `onnxruntime.dll`.
    pub fn init(files: &RuntimeFiles) -> Result<Self> {
        files.verify_all()?;

        if let Some((loaded_path, env)) = ORT_ENV.get() {
            if loaded_path != &files.onnxruntime_dll.path {
                return Err(SegmentError::InvalidInput(format!(
                    "ONNX Runtime already initialized from {}; cannot reload from {}",
                    loaded_path.display(),
                    files.onnxruntime_dll.path.display()
                )));
            }
            return Ok(Self { env: env.clone(), _keep_alive: Arc::new(()) });
        }

        let mut libs = Vec::new();
        for pinned in [&files.directml_dll, &files.providers_shared_dll].into_iter().flatten() {
            let lib = unsafe { libloading::Library::new(&pinned.path) }.map_err(|e| SegmentError::LibraryLoad {
                path: pinned.path.clone(),
                reason: e.to_string(),
            })?;
            libs.push(lib);
        }
        let _ = PRELOADED_LIBS.set(libs);

        let ort_path = &files.onnxruntime_dll.path;
        let env = ort::init_from(ort_path)
            .map_err(|e| SegmentError::LibraryLoad { path: ort_path.clone(), reason: e.to_string() })?
            .with_name("scancraft-segment")
            .with_telemetry(false)
            .build()?;

        let stored = ORT_ENV.get_or_init(|| (ort_path.clone(), env.clone()));
        Ok(Self { env: stored.1.clone(), _keep_alive: Arc::new(()) })
    }

    pub fn environment(&self) -> &Environment {
        &self.env
    }

    /// Creates an inference session for `model_path` using `provider`.
    pub fn create_session(&self, model_path: &Path, provider: &ActiveProvider, opt_level: GraphOptimizationLevel) -> Result<Session> {
        let mut builder = match provider {
            ActiveProvider::DirectMl { device_id, .. } => self
                .dml_options(opt_level)?
                .with_execution_providers([ep::DirectML::default().with_device_id(*device_id).build()])?,
            ActiveProvider::Cpu => {
                let threads = std::thread::available_parallelism().map(|n| n.get().min(8)).unwrap_or(4);
                Session::builder(&self.env)?
                    .with_optimization_level(opt_level)?
                    .with_intra_threads(threads)?
                    .with_execution_providers([ep::CPU::default().with_arena_allocator(true).build()])?
            }
        };
        let session = builder.commit_from_file(model_path)?;
        Ok(session)
    }

    fn dml_options(&self, opt_level: GraphOptimizationLevel) -> Result<SessionBuilder> {
        // Mandatory per ONNX Runtime DirectML documentation: memory pattern and parallel execution must be disabled.
        Ok(Session::builder(&self.env)?
            .with_optimization_level(opt_level)?
            .with_memory_pattern(false)?
            .with_parallel_execution(false)?)
    }

    /// Opens graphics card `device_id` once, for sessions that hand tensors to each other on the card.
    pub(crate) fn dml_queue(&self, device_id: i32) -> Result<DmlQueue> {
        let owner = Session::builder(&self.env)?
            .with_execution_providers([ep::DirectML::default().with_device_id(device_id).build().error_on_failure()])?;
        Ok(DmlQueue { owner })
    }

    /// Options for a session on `queue`. By device number instead, ONNX Runtime opens the card anew for every session,
    /// and neither tensors nor the order of work carry over from one to the next.
    pub(crate) fn dml_builder(&self, queue: &DmlQueue, opt_level: GraphOptimizationLevel) -> Result<SessionBuilder> {
        let missing = || SegmentError::NoUsableBackend("this ONNX Runtime has no DirectML".into());
        let api = directml::api().ok_or_else(missing)?;
        let device = queue.owner.dml_device().ok_or_else(missing)??;
        let commands = queue.owner.d3d_command_queue().ok_or_else(missing)??;
        if device.is_null() || commands.is_null() {
            return Err(missing());
        }
        let mut builder = self.dml_options(opt_level)?;
        // SAFETY: both pointers belong to `queue.owner`, alive during the call; the session options take their own
        // references to them.
        unsafe {
            ort::Error::result_from_status((api.SessionOptionsAppendExecutionProvider_DML1)(builder.ptr_mut(), device.cast(), commands.cast()))
        }?;
        Ok(builder)
    }
}

/// Enumerates hardware DXGI adapters on Windows (excluding software adapters like WARP).
#[cfg(windows)]
pub fn enumerate_dxgi_adapters() -> Vec<GpuAdapterInfo> {
    use windows::Win32::Graphics::Dxgi::{CreateDXGIFactory1, DXGI_ADAPTER_FLAG_SOFTWARE, IDXGIDevice, IDXGIFactory1};
    use windows::core::Interface;

    let mut out = Vec::new();
    let factory: IDXGIFactory1 = match unsafe { CreateDXGIFactory1() } {
        Ok(f) => f,
        Err(e) => {
            log::warn!("CreateDXGIFactory1 failed: {e}");
            return out;
        }
    };

    let mut idx = 0u32;
    while let Ok(adapter) = unsafe { factory.EnumAdapters1(idx) } {
        if let Ok(desc) = unsafe { adapter.GetDesc1() } {
            let is_software = (desc.Flags & (DXGI_ADAPTER_FLAG_SOFTWARE.0 as u32)) != 0;
            if !is_software {
                let end = desc.Description.iter().position(|&c| c == 0).unwrap_or(desc.Description.len());
                let name = String::from_utf16_lossy(&desc.Description[..end]).trim().to_string();
                let driver_version = unsafe { adapter.CheckInterfaceSupport(&IDXGIDevice::IID) }.ok().map(|v| {
                    let u = v as u64;
                    format!(
                        "{}.{}.{}.{}",
                        (u >> 48) & 0xFFFF,
                        (u >> 32) & 0xFFFF,
                        (u >> 16) & 0xFFFF,
                        u & 0xFFFF
                    )
                });
                out.push(GpuAdapterInfo {
                    device_id: idx as i32,
                    name,
                    vendor_id: desc.VendorId,
                    device_pci_id: desc.DeviceId,
                    dedicated_vram_bytes: desc.DedicatedVideoMemory as u64,
                    shared_mem_bytes: desc.SharedSystemMemory as u64,
                    driver_version,
                });
            }
        }
        idx += 1;
    }
    out
}

#[cfg(not(windows))]
pub fn enumerate_dxgi_adapters() -> Vec<GpuAdapterInfo> {
    Vec::new()
}
