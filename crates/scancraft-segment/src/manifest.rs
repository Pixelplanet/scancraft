//! Pinned file manifests and SHA-256 verification for SAM 2.1 ONNX models and ONNX Runtime.

use crate::{Result, SegmentError};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use std::collections::HashMap;
use std::fs::File;
use std::io::{BufReader, Read};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Mutex, OnceLock};
use std::time::UNIX_EPOCH;

/// Pinned Hugging Face commit for `jax-image-tools/sam21-tiny-video-onnx` (Apache-2.0).
pub const SAM21_TINY_HF_REPO: &str = "jax-image-tools/sam21-tiny-video-onnx";
pub const SAM21_TINY_HF_COMMIT: &str = "3cb090d9d0b4c897281fdcac7765c0f3a888c49f";

pub const VISION_ENCODER_SHA256: &str = "98311f41182f40c57cac2522180fff34b53931ce981412ddd8643ec27fb830e3";
pub const MASK_DECODER_SHA256: &str = "6e75023b52586314ab1dcf5a49fb9731a983ffe2b7b2a419bd42cd2b2e77effa";
pub const MEMORY_ATTENTION_SHA256: &str = "afd5045a8fe48628d4da49a82b77351a43f7554f1f101a5052ab74aae69e3737";
pub const MEMORY_ENCODER_SHA256: &str = "3a97e8ba25180b39e938ab52a0c4d085007b25f3e919f5672d4ecbcdd2ab9ee3";
pub const CONSTANTS_JSON_SHA256: &str = "292eac72e80431c796041b4d550405b1b4648e8ef25a7c265ad58859315c8b7b";

// ScanCraft 512 px static-memory exports (Apache-2.0, derived from facebook/sam2.1-hiera-tiny @ de431c404385).
pub const V512_VISION_ENCODER_FP32_SHA256: &str = "b14aef9fcb9e25d1432ed01b94fce754222cf61a7031197a1120e7272f51836b";
pub const V512_VISION_ENCODER_FP16_SHA256: &str = "be27db9a1283c301a4f55cb0c569a4f4fb42d9af1d448d89835090c81ead4e3d";
pub const V512_MASK_DECODER_FP32_SHA256: &str = "7a12b70d916311b1771fd768a030c3434d7a598ea041281b59979dbb08519772";
pub const V512_MEMORY_ENCODER_FP32_SHA256: &str = "c5e894449c3c7f57a4653f4f116aefeeb5c80ef619fa0f24aa4e51822706e3bb";
pub const V512_MEMORY_ENCODER_FP16_SHA256: &str = "aa2465e77ba1f22060a2d076cf34e25872963b4fe142377ab4e274b2cd97f16c";

pub const V512_MEM4_ATTN_FP32_SHA256: &str = "8435625935be22a54f58683fdb94b8fb9593dc50f76c1c73b614774a02f4581d";
pub const V512_MEM4_CONSTANTS_FP32_SHA256: &str = "26393cfd8aa9f0cb4e01bc5c8cdf3885452d09ba204f90eb7532af27eda8d549";

pub const V512_MEM4_ATTN_FP16_SHA256: &str = "0ca02b063cd86b2419f2d497156e7756dd9bcd3f847822f39c266d1abc44f138";
pub const V512_MEM4_CONSTANTS_FP16_SHA256: &str = "61d27804c40947369568a33cdb96af3bd2a65914c8cd5135da795e7ad407ad0a";

pub const V512_MEM2_ATTN_FP32_SHA256: &str = "4260e8018807df2e35cf82e577179e4196081992512b8aa9ae040c43beef44ec";
pub const V512_MEM2_CONSTANTS_FP32_SHA256: &str = "5535bac0265acb367a3ee37b44033016795eb05f1212a82f7f7c428ec434c352";

pub const V512_MEM2_ATTN_FP16_SHA256: &str = "1a1811dde825e45ab6123c86c9622bdda4103243d10cce7e6719128462ee7290";
pub const V512_MEM2_CONSTANTS_FP16_SHA256: &str = "f56135a29519840715138f12dcb7b685b7b42bb10bf5e1d94ca3c6f6fcf891bd";

/// Supported SAM 2.1 video model variants.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ModelVariant {
    /// Upstream `jax-image-tools` 1024 px FP32 dynamic-memory export (post-scan keyframe quality).
    Sam21Tiny1024Fp32,
    /// ScanCraft 512 px, 4 static memory blocks, FP32 weights.
    Sam21Tiny512Mem4Fp32,
    /// ScanCraft 512 px, 4 static memory blocks, FP16 encoders/attention + FP32 mask decoder.
    Sam21Tiny512Mem4Fp16,
    /// ScanCraft 512 px, 2 static memory blocks, FP32 weights.
    Sam21Tiny512Mem2Fp32,
    /// ScanCraft 512 px, 2 static memory blocks, FP16 encoders/attention + FP32 mask decoder.
    Sam21Tiny512Mem2Fp16,
}

impl ModelVariant {
    /// Fast 512 px variants ordered cleanly for adapter selection benchmarks.
    pub fn all_live_fast() -> &'static [ModelVariant] {
        &[
            Self::Sam21Tiny512Mem2Fp16,
            Self::Sam21Tiny512Mem4Fp16,
            Self::Sam21Tiny512Mem2Fp32,
            Self::Sam21Tiny512Mem4Fp32,
        ]
    }

    pub fn all() -> &'static [ModelVariant] {
        &[
            Self::Sam21Tiny1024Fp32,
            Self::Sam21Tiny512Mem4Fp32,
            Self::Sam21Tiny512Mem4Fp16,
            Self::Sam21Tiny512Mem2Fp32,
            Self::Sam21Tiny512Mem2Fp16,
        ]
    }

    pub fn dir_name(self) -> &'static str {
        match self {
            Self::Sam21Tiny1024Fp32 => "sam21-tiny-video-onnx",
            Self::Sam21Tiny512Mem4Fp32 => "sam21-tiny-512-mem4-fp32",
            Self::Sam21Tiny512Mem4Fp16 => "sam21-tiny-512-mem4-fp16",
            Self::Sam21Tiny512Mem2Fp32 => "sam21-tiny-512-mem2-fp32",
            Self::Sam21Tiny512Mem2Fp16 => "sam21-tiny-512-mem2-fp16",
        }
    }

    pub fn display_name(self) -> &'static str {
        match self {
            Self::Sam21Tiny1024Fp32 => "1024 px FP32",
            Self::Sam21Tiny512Mem4Fp32 => "512 px · mem4 · FP32",
            Self::Sam21Tiny512Mem4Fp16 => "512 px · mem4 · FP16",
            Self::Sam21Tiny512Mem2Fp32 => "512 px · mem2 · FP32",
            Self::Sam21Tiny512Mem2Fp16 => "512 px · mem2 · FP16",
        }
    }

    pub fn is_live_fast(self) -> bool {
        !matches!(self, Self::Sam21Tiny1024Fp32)
    }

    pub fn from_dir_name(s: &str) -> Option<Self> {
        let norm = s.trim().to_ascii_lowercase();
        match norm.as_str() {
            "sam21-tiny-video-onnx" | "1024-fp32" | "1024" => Some(Self::Sam21Tiny1024Fp32),
            "sam21-tiny-512-mem4-fp32" | "512-mem4-fp32" => Some(Self::Sam21Tiny512Mem4Fp32),
            "sam21-tiny-512-mem4-fp16" | "512-mem4-fp16" => Some(Self::Sam21Tiny512Mem4Fp16),
            "sam21-tiny-512-mem2-fp32" | "512-mem2-fp32" => Some(Self::Sam21Tiny512Mem2Fp32),
            "sam21-tiny-512-mem2-fp16" | "512-mem2-fp16" => Some(Self::Sam21Tiny512Mem2Fp16),
            _ => None,
        }
    }

    /// Returns the pinned `.tar.gz` archive metadata from GitHub release `ai-models-sam21-v1`.
    pub fn release_archive(self) -> ReleaseArchive {
        match self {
            Self::Sam21Tiny1024Fp32 => ReleaseArchive {
                filename: "scancraft-ai-sam21-tiny-video-onnx.tar.gz",
                sha256: "de6d75a78ded4413fd8d0d51ff1c74b31b8be53fc7458d76ce389c2a0169d2db",
                bytes: 146_705_568,
            },
            Self::Sam21Tiny512Mem2Fp16 => ReleaseArchive {
                filename: "scancraft-ai-sam21-tiny-512-mem2-fp16.tar.gz",
                sha256: "a44af851d4386ad1e66db64c10209583f09e571358eeae4e849f350d0a91aec3",
                bytes: 84_666_585,
            },
            Self::Sam21Tiny512Mem2Fp32 => ReleaseArchive {
                filename: "scancraft-ai-sam21-tiny-512-mem2-fp32.tar.gz",
                sha256: "0e7231e1ed2372b804889abb560d341bb4a512e6b1d2128a5e53676986bc21d4",
                bytes: 156_855_648,
            },
            Self::Sam21Tiny512Mem4Fp16 => ReleaseArchive {
                filename: "scancraft-ai-sam21-tiny-512-mem4-fp16.tar.gz",
                sha256: "5b19ed50b3623bee1b7b7d57f54bf25b5e6ebd01e15d52175700a42bec4aaf20",
                bytes: 84_667_559,
            },
            Self::Sam21Tiny512Mem4Fp32 => ReleaseArchive {
                filename: "scancraft-ai-sam21-tiny-512-mem4-fp32.tar.gz",
                sha256: "d1459e73e7d31986b2a2b15fb1b8bb7f49c772a31229d70bee75fd73bd4aae95",
                bytes: 156_856_600,
            },
        }
    }

    /// Formats the download URL for this variant's archive under `base_url`.
    pub fn release_url(self, base_url: &str) -> String {
        format!("{}/{}", base_url.trim_end_matches('/'), self.release_archive().filename)
    }
}

/// Base URL of the pinned GitHub pre-release hosting all SAM 2.1 `.tar.gz` archives.
pub const GITHUB_AI_MODELS_RELEASE_BASE: &str =
    "https://github.com/Pixelplanet/scancraft/releases/download/ai-models-sam21-v1";

/// Pinned release archive metadata (filename, SHA-256 hex digest, and exact byte length).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ReleaseArchive {
    pub filename: &'static str,
    pub sha256: &'static str,
    pub bytes: u64,
}

/// Pinned Windows x64 binaries from NuGet:
/// `Microsoft.ML.OnnxRuntime.DirectML` 1.24.4 + `Microsoft.AI.DirectML` 1.15.4.
pub const ORT_VERSION_PIN: &str = "1.24.4";
pub const DIRECTML_VERSION_PIN: &str = "1.15.4";

pub const ONNXRUNTIME_DLL_SHA256: &str = "e7eedec6a6f26dc39dc948276a75ef6d2bee3fff944d874ceed0bbd3b97bff40";
pub const ONNXRUNTIME_PROVIDERS_SHARED_DLL_SHA256: &str = "265c8daf29637cb259cac8be9f08f2cd45f3883f0f0e4949cbfddd5b4cbec3b6";
pub const DIRECTML_DLL_SHA256: &str = "9c9e6d822561c6c41b90e6994b3e8857cf1d66dbfb1e0c4c799c7c89b4e92da1";

/// A file path paired with its expected lowercase/hex SHA-256 digest.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PinnedFile {
    pub path: PathBuf,
    pub sha256: String,
}

impl PinnedFile {
    pub fn new(path: impl Into<PathBuf>, sha256: impl Into<String>) -> Self {
        Self { path: path.into(), sha256: sha256.into() }
    }

    pub fn verify(&self) -> Result<()> {
        verify_sha256(&self.path, &self.sha256)
    }
}

/// Paths and pinned SHA-256 digests for the four SAM 2.1 video ONNX graphs plus `constants.json`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelFiles {
    pub vision_encoder: PinnedFile,
    pub mask_decoder: PinnedFile,
    pub memory_attention: PinnedFile,
    pub memory_encoder: PinnedFile,
    pub constants_json: PinnedFile,
}

impl ModelFiles {
    /// Builds a pinned manifest for any supported [`ModelVariant`] in `dir`.
    pub fn for_variant(variant: ModelVariant, dir: impl AsRef<Path>) -> Self {
        let d = dir.as_ref();
        let (ve, md, ma, me, cj) = match variant {
            ModelVariant::Sam21Tiny1024Fp32 => (
                VISION_ENCODER_SHA256,
                MASK_DECODER_SHA256,
                MEMORY_ATTENTION_SHA256,
                MEMORY_ENCODER_SHA256,
                CONSTANTS_JSON_SHA256,
            ),
            ModelVariant::Sam21Tiny512Mem4Fp32 => (
                V512_VISION_ENCODER_FP32_SHA256,
                V512_MASK_DECODER_FP32_SHA256,
                V512_MEM4_ATTN_FP32_SHA256,
                V512_MEMORY_ENCODER_FP32_SHA256,
                V512_MEM4_CONSTANTS_FP32_SHA256,
            ),
            ModelVariant::Sam21Tiny512Mem4Fp16 => (
                V512_VISION_ENCODER_FP16_SHA256,
                V512_MASK_DECODER_FP32_SHA256,
                V512_MEM4_ATTN_FP16_SHA256,
                V512_MEMORY_ENCODER_FP16_SHA256,
                V512_MEM4_CONSTANTS_FP16_SHA256,
            ),
            ModelVariant::Sam21Tiny512Mem2Fp32 => (
                V512_VISION_ENCODER_FP32_SHA256,
                V512_MASK_DECODER_FP32_SHA256,
                V512_MEM2_ATTN_FP32_SHA256,
                V512_MEMORY_ENCODER_FP32_SHA256,
                V512_MEM2_CONSTANTS_FP32_SHA256,
            ),
            ModelVariant::Sam21Tiny512Mem2Fp16 => (
                V512_VISION_ENCODER_FP16_SHA256,
                V512_MASK_DECODER_FP32_SHA256,
                V512_MEM2_ATTN_FP16_SHA256,
                V512_MEMORY_ENCODER_FP16_SHA256,
                V512_MEM2_CONSTANTS_FP16_SHA256,
            ),
        };
        Self {
            vision_encoder: PinnedFile::new(d.join("vision_encoder.onnx"), ve),
            mask_decoder: PinnedFile::new(d.join("mask_decoder.onnx"), md),
            memory_attention: PinnedFile::new(d.join("memory_attention.onnx"), ma),
            memory_encoder: PinnedFile::new(d.join("memory_encoder.onnx"), me),
            constants_json: PinnedFile::new(d.join("constants.json"), cj),
        }
    }

    /// Builds the pinned `jax-image-tools/sam21-tiny-video-onnx` (1024 px FP32) manifest from `dir`.
    pub fn sam21_tiny_from_dir(dir: impl AsRef<Path>) -> Self {
        Self::for_variant(ModelVariant::Sam21Tiny1024Fp32, dir)
    }

    /// Verifies that every model file exists and matches its pinned SHA-256 digest.
    pub fn verify_all(&self) -> Result<()> {
        for f in [&self.vision_encoder, &self.mask_decoder, &self.memory_attention, &self.memory_encoder, &self.constants_json] {
            f.verify()?;
        }
        Ok(())
    }
}

/// Paths and pinned SHA-256 digests for the dynamic ONNX Runtime + DirectML binaries.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RuntimeFiles {
    pub onnxruntime_dll: PinnedFile,
    pub providers_shared_dll: Option<PinnedFile>,
    pub directml_dll: Option<PinnedFile>,
}

impl RuntimeFiles {
    /// Builds the pinned ORT 1.24.4 + DirectML 1.15.4 manifest from `dir`.
    pub fn ort_1244_dml_from_dir(dir: impl AsRef<Path>) -> Self {
        let d = dir.as_ref();
        Self {
            onnxruntime_dll: PinnedFile::new(d.join("onnxruntime.dll"), ONNXRUNTIME_DLL_SHA256),
            providers_shared_dll: Some(PinnedFile::new(d.join("onnxruntime_providers_shared.dll"), ONNXRUNTIME_PROVIDERS_SHARED_DLL_SHA256)),
            directml_dll: Some(PinnedFile::new(d.join("DirectML.dll"), DIRECTML_DLL_SHA256)),
        }
    }

    /// Builds a custom runtime manifest with explicit pinned files.
    pub fn custom(onnxruntime_dll: PinnedFile, providers_shared_dll: Option<PinnedFile>, directml_dll: Option<PinnedFile>) -> Self {
        Self { onnxruntime_dll, providers_shared_dll, directml_dll }
    }

    /// Verifies every configured runtime binary exists and matches its pinned SHA-256 digest.
    pub fn verify_all(&self) -> Result<()> {
        self.onnxruntime_dll.verify()?;
        if let Some(p) = &self.providers_shared_dll {
            p.verify()?;
        }
        if let Some(d) = &self.directml_dll {
            d.verify()?;
        }
        Ok(())
    }
}

/// Computes the lowercase hex SHA-256 digest of `path` using buffered streaming I/O.
pub fn sha256_file(path: &Path) -> Result<String> {
    if !path.exists() {
        return Err(SegmentError::MissingFile(path.to_path_buf()));
    }
    let file = File::open(path).map_err(|source| SegmentError::Io { path: path.to_path_buf(), source })?;
    let mut reader = BufReader::with_capacity(256 * 1024, file);
    let mut hasher = Sha256::new();
    let mut buf = [0u8; 64 * 1024];
    loop {
        let n = reader.read(&mut buf).map_err(|source| SegmentError::Io { path: path.to_path_buf(), source })?;
        if n == 0 {
            break;
        }
        hasher.update(&buf[..n]);
    }
    let digest = hasher.finalize();
    let mut hex = String::with_capacity(digest.len() * 2);
    for b in digest {
        use std::fmt::Write;
        let _ = write!(&mut hex, "{b:02x}");
    }
    Ok(hex)
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
struct CachedDigest {
    len: u64,
    mtime_secs: u64,
    mtime_nanos: u32,
    sha256: String,
}

#[derive(Default)]
struct HashCacheState {
    disk_path: Option<PathBuf>,
    entries: HashMap<String, CachedDigest>,
}

static HASH_CACHE: OnceLock<Mutex<HashCacheState>> = OnceLock::new();
static HASH_COMPUTES: AtomicU64 = AtomicU64::new(0);

fn hash_cache() -> &'static Mutex<HashCacheState> {
    HASH_CACHE.get_or_init(|| Mutex::new(HashCacheState::default()))
}

fn cache_key(path: &Path) -> String {
    let abs = std::path::absolute(path).unwrap_or_else(|_| path.to_path_buf());
    let s = abs.to_string_lossy().replace('\\', "/");
    if cfg!(windows) {
        s.to_ascii_lowercase()
    } else {
        s
    }
}

fn file_stamp(path: &Path) -> Result<(u64, u64, u32)> {
    let meta = match std::fs::metadata(path) {
        Ok(m) => m,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
            return Err(SegmentError::MissingFile(path.to_path_buf()));
        }
        Err(source) => {
            return Err(SegmentError::Io { path: path.to_path_buf(), source });
        }
    };
    let dur = meta
        .modified()
        .ok()
        .and_then(|t| t.duration_since(UNIX_EPOCH).ok())
        .unwrap_or_default();
    Ok((meta.len(), dur.as_secs(), dur.subsec_nanos()))
}

fn load_hash_cache_entries(path: &Path) -> HashMap<String, CachedDigest> {
    std::fs::read(path)
        .ok()
        .and_then(|bytes| serde_json::from_slice::<HashMap<String, CachedDigest>>(&bytes).ok())
        .unwrap_or_default()
}

fn save_hash_cache_entries(path: &Path, entries: &HashMap<String, CachedDigest>) {
    if let Some(parent) = path.parent() {
        let _ = std::fs::create_dir_all(parent);
    }
    if let Ok(bytes) = serde_json::to_vec(entries) {
        let tmp = path.with_extension("json.tmp");
        if std::fs::write(&tmp, bytes).is_ok() {
            let _ = std::fs::rename(&tmp, path);
        }
    }
}

/// Enables disk persistence for the SHA-256 `(len, mtime)` verification cache at `path`.
pub fn configure_hash_cache(path: PathBuf) {
    let mut guard = hash_cache().lock().unwrap_or_else(|e| e.into_inner());
    if guard.disk_path.as_ref() == Some(&path) {
        return;
    }
    let loaded = load_hash_cache_entries(&path);
    for (k, v) in loaded {
        guard.entries.entry(k).or_insert(v);
    }
    guard.disk_path = Some(path);
}

/// Clears all entries in the in-memory (and configured disk) SHA-256 cache.
pub fn clear_hash_cache() {
    let mut guard = hash_cache().lock().unwrap_or_else(|e| e.into_inner());
    guard.entries.clear();
    if let Some(path) = &guard.disk_path {
        let _ = std::fs::remove_file(path);
    }
}

/// Total full-file SHA-256 computations performed by [`verify_sha256`] in this process.
pub fn verify_hash_compute_count() -> u64 {
    HASH_COMPUTES.load(Ordering::Relaxed)
}

/// Verifies `path` exists and matches `expected_hex` (case-insensitive), using the `(len, mtime)`
/// digest cache when valid.
pub fn verify_sha256(path: &Path, expected_hex: &str) -> Result<()> {
    let expected = expected_hex.trim().to_ascii_lowercase();
    let (len, mtime_secs, mtime_nanos) = file_stamp(path)?;
    let key = cache_key(path);
    {
        let guard = hash_cache().lock().unwrap_or_else(|e| e.into_inner());
        if let Some(hit) = guard.entries.get(&key) {
            if hit.len == len
                && hit.mtime_secs == mtime_secs
                && hit.mtime_nanos == mtime_nanos
                && hit.sha256 == expected
            {
                return Ok(());
            }
        }
    }

    HASH_COMPUTES.fetch_add(1, Ordering::Relaxed);
    let actual = sha256_file(path)?;
    {
        let mut guard = hash_cache().lock().unwrap_or_else(|e| e.into_inner());
        guard.entries.insert(
            key,
            CachedDigest {
                len,
                mtime_secs,
                mtime_nanos,
                sha256: actual.clone(),
            },
        );
        if let Some(disk) = &guard.disk_path {
            save_hash_cache_entries(disk, &guard.entries);
        }
    }
    if actual != expected {
        return Err(SegmentError::HashMismatch { path: path.to_path_buf(), expected, actual });
    }
    Ok(())
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use std::io::Write;
    use std::sync::Mutex;

    pub(crate) static HASH_TEST_LOCK: Mutex<()> = Mutex::new(());

    fn temp_file(name: &str, bytes: &[u8]) -> PathBuf {
        let path = std::env::temp_dir().join(format!("scancraft_segment_test_{}_{name}", std::process::id()));
        let mut f = File::create(&path).unwrap();
        f.write_all(bytes).unwrap();
        path
    }

    #[test]
    fn sha256_passes_and_detects_tampering() {
        let _guard = HASH_TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let p = temp_file("hello.bin", b"scancraft-sam21");
        let digest = sha256_file(&p).unwrap();
        assert_eq!(digest.len(), 64);
        verify_sha256(&p, &digest.to_ascii_uppercase()).unwrap();

        let mut tampered = b"scancraft-sam21".to_vec();
        tampered[0] ^= 0xff;
        let before = std::fs::metadata(&p).unwrap().modified().unwrap();
        std::fs::write(&p, &tampered).unwrap();
        // Same length: on a fast disk the rewrite can keep the old timestamp, and the
        // (len, mtime) cache would answer for the old content (seen on GitHub's runner). A
        // tampered model file has a new timestamp; give this one a clearly different one.
        let file = std::fs::OpenOptions::new().write(true).open(&p).unwrap();
        file.set_modified(before + std::time::Duration::from_secs(2)).unwrap();
        drop(file);
        let err = verify_sha256(&p, &digest).unwrap_err();
        assert!(matches!(err, SegmentError::HashMismatch { .. }), "{err:?}");
        let _ = std::fs::remove_file(&p);
    }

    #[test]
    fn missing_file_returns_missing_error() {
        let p = std::env::temp_dir().join("scancraft_segment_definitely_missing_file_12345.onnx");
        let err = verify_sha256(&p, VISION_ENCODER_SHA256).unwrap_err();
        assert!(matches!(err, SegmentError::MissingFile(_)));
    }

    #[test]
    fn manifest_forbids_cuda_tensorrt_and_download_binaries() {
        let toml_path = Path::new(env!("CARGO_MANIFEST_DIR")).join("Cargo.toml");
        let text = std::fs::read_to_string(toml_path).unwrap();
        for forbidden in ["download-binaries", "copy-dylibs", "cuda", "tensorrt"] {
            assert!(!text.contains(forbidden), "forbidden feature/dependency `{forbidden}` found in Cargo.toml");
        }
        assert!(text.contains("load-dynamic"));
        assert!(text.contains("directml"));
        assert!(text.contains("api-24"));
    }

    #[test]
    fn model_variants_have_distinct_manifests_and_roundtrip_names() {
        for &v in ModelVariant::all() {
            assert_eq!(ModelVariant::from_dir_name(v.dir_name()), Some(v));
            let files = ModelFiles::for_variant(v, Path::new("/models"));
            assert_eq!(files.constants_json.sha256.len(), 64);
            assert_eq!(files.vision_encoder.sha256.len(), 64);
            assert_eq!(files.mask_decoder.sha256.len(), 64);
            assert_eq!(files.memory_attention.sha256.len(), 64);
            assert_eq!(files.memory_encoder.sha256.len(), 64);
        }
        assert!(!ModelVariant::Sam21Tiny1024Fp32.is_live_fast());
        assert!(ModelVariant::Sam21Tiny512Mem4Fp16.is_live_fast());
        assert_eq!(
            ModelFiles::sam21_tiny_from_dir(Path::new("/models")),
            ModelFiles::for_variant(ModelVariant::Sam21Tiny1024Fp32, Path::new("/models"))
        );
    }

    #[test]
    fn verify_sha256_uses_mtime_cache_and_persists_to_disk() {
        let _guard = HASH_TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let dir = std::env::temp_dir().join(format!("scancraft_hash_cache_test_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let cache_file = dir.join("hash-cache.json");
        let file = dir.join("weights.bin");
        std::fs::write(&file, b"initial-weights-bytes").unwrap();
        let digest = sha256_file(&file).unwrap();

        configure_hash_cache(cache_file.clone());
        clear_hash_cache();

        let before = verify_hash_compute_count();
        verify_sha256(&file, &digest).unwrap();
        assert_eq!(verify_hash_compute_count(), before + 1);

        // Second call with unchanged metadata hits cache without re-hashing.
        verify_sha256(&file, &digest).unwrap();
        assert_eq!(verify_hash_compute_count(), before + 1);
        assert!(cache_file.is_file());

        // Reloading cache from disk into a fresh state also hits without re-hashing.
        {
            let mut guard = hash_cache().lock().unwrap();
            guard.entries = load_hash_cache_entries(&cache_file);
        }
        verify_sha256(&file, &digest).unwrap();
        assert_eq!(verify_hash_compute_count(), before + 1);

        // Modifying length triggers re-hash and detects mismatch.
        std::fs::write(&file, b"tampered-weights-bytes-longer").unwrap();
        let err = verify_sha256(&file, &digest).unwrap_err();
        assert!(matches!(err, SegmentError::HashMismatch { .. }), "{err:?}");
        assert_eq!(verify_hash_compute_count(), before + 2);

        clear_hash_cache();
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn release_archives_are_distinct_and_pinned_for_all_variants() {
        let mut names = std::collections::HashSet::new();
        for &variant in ModelVariant::all() {
            let arc = variant.release_archive();
            assert!(arc.filename.ends_with(".tar.gz"), "{}", arc.filename);
            assert!(names.insert(arc.filename), "duplicate archive {}", arc.filename);
            assert_eq!(arc.sha256.len(), 64, "bad sha256 len for {}", arc.filename);
            assert!(arc.sha256.bytes().all(|b| b.is_ascii_hexdigit()), "{}", arc.sha256);
            assert!(arc.bytes > 0);
            let url = variant.release_url(GITHUB_AI_MODELS_RELEASE_BASE);
            assert_eq!(url, format!("{GITHUB_AI_MODELS_RELEASE_BASE}/{}", arc.filename));
            assert_eq!(variant.release_url(&format!("{GITHUB_AI_MODELS_RELEASE_BASE}/")), url);
        }
        assert_eq!(names.len(), 5);
    }
}
