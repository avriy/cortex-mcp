//! CoreAudio / `cpal` audio device discovery, bounded ring-buffer capture, and
//! ITU-R BS.1770-4 loudness + preset-leveling analysis for Neural DSP Quad Cortex.

pub mod capture;
pub mod devices;
pub mod loudness;

use thiserror::Error;

/// Substring used to detect Neural DSP Quad Cortex USB audio interfaces.
pub const QC_NAME_HINT: &str = "Quad Cortex";

/// Fixed hardware sample rate of the Quad Cortex USB audio interface (48 kHz).
pub const QC_SAMPLE_RATE: u32 = 48_000;

/// Default 1-based host USB input channels for dry DI capture (`Analog In 1/2`).
pub const DEFAULT_DI_CHANNELS: [u16; 2] = [1, 2];

/// Default 1-based host USB input channels for preset measurement (`Grid USB Out 5/6`,
/// bypassing the analog output stage and physical Master Volume knob).
pub const DEFAULT_MEASURE_CHANNELS: [u16; 2] = [5, 6];

/// Default 1-based host USB output channels for reamp playback (`Grid USB In 5/6`).
pub const DEFAULT_REAMP_CHANNELS: [u16; 2] = [5, 6];

/// Minimum safe 1-based host USB output channel (`1..=4` bypass The Grid straight to analog jacks).
pub const MIN_GRID_OUT_CHANNEL: u16 = 5;

/// Errors produced by `qc-audio` device enumeration, capture, WAV I/O, or loudness analysis.
#[derive(Debug, Error)]
pub enum AudioError {
    #[error(
        "no audio device matching {0:?}. Connect the Quad Cortex over USB and check Audio MIDI Setup."
    )]
    DeviceNotFound(String),

    #[error("{hint:?} matches multiple audio devices: {matches:?} — provide a more specific hint")]
    AmbiguousDevice { hint: String, matches: Vec<String> },

    #[error("{0}")]
    InvalidChannel(String),

    #[error("Quad Cortex USB audio is fixed at {expected} Hz (got {got} Hz)")]
    InvalidSampleRate { got: u32, expected: u32 },

    #[error(
        "nothing was recorded — no signal crossed {threshold_dbfs:.1} dBFS. Play louder or lower threshold_dbfs."
    )]
    NothingRecorded { threshold_dbfs: f32 },

    #[error("WAV format error: {0}")]
    WavFormat(String),

    #[error("cpal device enumeration failed: {0}")]
    CpalDevices(#[from] cpal::DevicesError),

    #[error("cpal device name query failed: {0}")]
    CpalDeviceName(#[from] cpal::DeviceNameError),

    #[error("cpal supported stream config query failed: {0}")]
    CpalSupportedStreamConfigs(#[from] cpal::SupportedStreamConfigsError),

    #[error("cpal default stream config query failed: {0}")]
    CpalDefaultStreamConfig(#[from] cpal::DefaultStreamConfigError),

    #[error("cpal stream build failed: {0}")]
    CpalBuildStream(#[from] cpal::BuildStreamError),

    #[error("cpal stream start failed: {0}")]
    CpalPlayStream(#[from] cpal::PlayStreamError),

    #[error("cpal stream pause failed: {0}")]
    CpalPauseStream(#[from] cpal::PauseStreamError),

    #[error("ebur128 loudness error: {0}")]
    Ebur128(#[from] ebur128::Error),

    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),
}

/// Crate-wide result alias using [`AudioError`].
pub type Result<T> = std::result::Result<T, AudioError>;

/// Convert a [`Result<T>`] into an [`anyhow::Result<T>`] with context for top-level callers.
pub fn with_audio_context<T>(res: Result<T>, context: &'static str) -> anyhow::Result<T> {
    anyhow::Context::context(res, context)
}

pub use capture::{
    ArmConfig, BoundedAudioRing, CaptureCore, CaptureResult, CaptureState, CaptureStatus,
    DEFAULT_ENVELOPE_BUCKETS, DiscardResult, HARD_MAX_CAPTURE_SECONDS, HARD_MAX_CHANNELS,
    HARD_MAX_RING_SAMPLES, Sampler, default_sample_path, load_wav, play_and_record,
    record_blocking, save_wav_pcm24,
};
pub use devices::{
    AudioDeviceInfo, DeviceInventory, detect_quad_cortex, device_inventory, find_device,
    is_quad_cortex_name, list_devices, select_device_by_hint, validate_channels,
};
pub use loudness::{
    AnalysisOptions, AudioBuffer, ComparisonVerdict, DEFAULT_TARGET_LUFS, DEFAULT_TOLERANCE_LU,
    FADE_MS, GAIN_MAX_DB, GAIN_MIN_DB, GATE_DBFS, LANE_MAX_DB, LANE_MIN_DB, LevelConfig,
    LevelSuggestionsReport, LimitReason, LoudnessReport, MIN_ANALYSIS_S, PresetCaptureInput,
    PresetComparisonEntry, PresetComparisonReport, PresetLevelSuggestion, ReferencePresetSummary,
    SPECTRAL_BANDS, SpectralBalance, SpectralComparison, TRUE_PEAK_CEILING_DBTP, TrimResult,
    TrimStepOutcome, VerdictKind, analyze_buffer, analyze_loudness, clamp_db, clamp_gain_block_db,
    clamp_lane_volume_db, compare_presets, compare_spectra, compute_trim_step, crest_db, db_delta,
    linear_to_db, rms_dbfs, spectral_balance, suggest_levels, trim_silence, trim_silence_default,
    verdict,
};
