use std::collections::BTreeMap;
use std::f64::consts::PI;

use ebur128::{EbuR128, Mode};
use serde::{Deserialize, Serialize};

/// Silence trim threshold in dBFS, matching ITU-R BS.1770's -70 dB absolute gate.
pub const GATE_DBFS: f64 = -70.0;

/// Linear edge fade duration in milliseconds applied after trimming silence.
pub const FADE_MS: f64 = 20.0;

/// Minimum post-trim duration in seconds required for BS.1770 loudness gating (one 400 ms block).
pub const MIN_ANALYSIS_S: f64 = 0.4;

/// EBU R128 Tech 3341 short-term loudness sliding window duration in seconds.
pub const SHORT_TERM_WINDOW_S: f64 = 3.0;

/// Hop interval in seconds at which short-term LUFS is sampled.
pub const SHORT_TERM_HOP_S: f64 = 0.5;

/// Default target loudness for Quad Cortex preset leveling (-18.0 LUFS).
pub const DEFAULT_TARGET_LUFS: f64 = -18.0;

/// Default loudness convergence tolerance in LU / dB.
pub const DEFAULT_TOLERANCE_LU: f64 = 0.5;

/// Default true-peak ceiling in dBTP (-1.0 dBTP prevents engaging the QC output limiter).
pub const TRUE_PEAK_CEILING_DBTP: f64 = -1.0;

/// Quad Cortex Gain block (#16005) LEVEL range in dB.
pub const GAIN_MIN_DB: f64 = -60.0;
pub const GAIN_MAX_DB: f64 = 12.0;

/// Quad Cortex LaneOutputControl (#23000) VOLUME range in dB.
pub const LANE_MIN_DB: f64 = -40.0;
pub const LANE_MAX_DB: f64 = 12.0;

/// Minimum band energy shift (in dB) treated as a meaningful tonal difference.
pub const BAND_SIGNIFICANT_DB: f64 = 3.0;

/// Level delta tolerance (in dB) for `compare_presets` verdict classification.
pub const LEVEL_TOLERANCE_DB: f64 = 1.0;

/// Nine guitar-oriented spectral bands `(name, low_hz, high_hz)` matching `loudness.py`.
pub const SPECTRAL_BANDS: [(&str, f64, f64); 9] = [
    ("sub", 20.0, 60.0),
    ("low", 60.0, 120.0),
    ("low_mid", 120.0, 250.0),
    ("mid", 250.0, 500.0),
    ("upper_mid", 500.0, 1_000.0),
    ("presence", 1_000.0, 2_000.0),
    ("edge", 2_000.0, 4_000.0),
    ("brilliance", 4_000.0, 8_000.0),
    ("air", 8_000.0, 16_000.0),
];

/// Interleaved `f32` audio buffer with channel count and sample rate metadata.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AudioBuffer {
    pub samples: Vec<f32>,
    pub channels: u16,
    pub sample_rate: u32,
}

impl AudioBuffer {
    pub fn new(samples: Vec<f32>, channels: u16, sample_rate: u32) -> Self {
        Self {
            samples,
            channels,
            sample_rate,
        }
    }

    pub fn from_mono(samples: Vec<f32>, sample_rate: u32) -> Self {
        Self {
            samples,
            channels: 1,
            sample_rate,
        }
    }

    pub fn frames(&self) -> usize {
        if self.channels == 0 {
            0
        } else {
            self.samples.len() / self.channels as usize
        }
    }

    pub fn duration_s(&self) -> f64 {
        if self.sample_rate == 0 {
            0.0
        } else {
            self.frames() as f64 / f64::from(self.sample_rate)
        }
    }

    pub fn is_empty(&self) -> bool {
        self.frames() == 0
    }
}

/// Options controlling loudness analysis.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct AnalysisOptions {
    /// Trim leading and trailing silence below `-70 dBFS` with a 20 ms fade before measuring.
    pub trim_silence: bool,
    /// Compute 9-band spectral balance and crest factor for tonal preset comparisons.
    pub compute_spectrum: bool,
}

impl Default for AnalysisOptions {
    fn default() -> Self {
        Self {
            trim_silence: true,
            compute_spectrum: false,
        }
    }
}

/// Output of `trim_silence`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TrimResult {
    pub samples: Vec<f32>,
    pub channels: u16,
    pub sample_rate: u32,
    pub trimmed_lead_s: f64,
    pub trimmed_tail_s: f64,
    pub all_below_threshold: bool,
}

/// Relative energy (in dB vs total signal energy) across the 9 guitar frequency bands.
pub type SpectralBalance = BTreeMap<String, Option<f64>>;

/// Full ITU-R BS.1770-4 loudness, true-peak, and optional tonal report for one capture.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LoudnessReport {
    pub duration_s: f64,
    pub channels: u16,
    pub sample_rate: u32,
    pub silent: bool,
    pub trimmed_lead_s: Option<f64>,
    pub trimmed_tail_s: Option<f64>,
    pub sample_peak_dbfs: Option<f64>,
    pub rms_dbfs: Option<f64>,
    pub crest_db: Option<f64>,
    pub lufs_integrated: Option<f64>,
    pub lufs_short_term_max: Option<f64>,
    pub lufs_short_term_p95: Option<f64>,
    pub loudness_range_lu: Option<f64>,
    pub true_peak_dbtp: Option<f64>,
    pub spectral_balance: Option<SpectralBalance>,
    pub error: Option<String>,
}

/// Reason why a suggested or applied gain trim was constrained.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LimitReason {
    TruePeak,
    Range,
}

/// Leveling target, ceiling, tolerance, and trim-knob bounds.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct LevelConfig {
    pub target_lufs: f64,
    pub tolerance_lu: f64,
    pub true_peak_ceiling_dbtp: f64,
    pub min_trim_db: f64,
    pub max_trim_db: f64,
}

impl Default for LevelConfig {
    fn default() -> Self {
        Self {
            target_lufs: DEFAULT_TARGET_LUFS,
            tolerance_lu: DEFAULT_TOLERANCE_LU,
            true_peak_ceiling_dbtp: TRUE_PEAK_CEILING_DBTP,
            min_trim_db: GAIN_MIN_DB,
            max_trim_db: GAIN_MAX_DB,
        }
    }
}

impl LevelConfig {
    /// Configuration using LaneOutputControl's `-40..+12 dB` range instead of Gain block `-60..+12 dB`.
    pub fn lane_volume(target_lufs: f64) -> Self {
        Self {
            target_lufs,
            min_trim_db: LANE_MIN_DB,
            max_trim_db: LANE_MAX_DB,
            ..Self::default()
        }
    }
}

/// Input item representing a captured preset for `suggest_levels` or `compare_presets`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PresetCaptureInput {
    /// Preset identifier (e.g. `"current"` or setlist index `"3"`).
    pub id: String,
    /// Optional human-readable preset name.
    pub name: Option<String>,
    /// Analyzed loudness report (with `compute_spectrum: true` when used in `compare_presets`).
    pub report: LoudnessReport,
}

impl PresetCaptureInput {
    /// Analyze raw interleaved audio into a `PresetCaptureInput` (including spectrum for comparisons).
    pub fn from_audio(
        id: impl Into<String>,
        name: Option<String>,
        samples: &[f32],
        channels: u16,
        sample_rate: u32,
    ) -> Self {
        let opts = AnalysisOptions {
            trim_silence: true,
            compute_spectrum: true,
        };
        Self {
            id: id.into(),
            name,
            report: analyze_loudness(samples, channels, sample_rate, &opts),
        }
    }
}

/// Suggested gain adjustment for a single preset.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PresetLevelSuggestion {
    pub id: String,
    pub name: Option<String>,
    pub measured_lufs: Option<f64>,
    pub true_peak_dbtp: Option<f64>,
    /// Unclamped `target_lufs - measured_lufs` in dB.
    pub raw_delta_db: Option<f64>,
    /// Safe gain trim in dB after true-peak ceiling backoff and knob range clamping.
    pub suggested_gain_db: Option<f64>,
    /// True if the input capture already exceeds `true_peak_ceiling_dbtp` before any boost.
    pub over_ceiling: bool,
    pub limited_by: Option<LimitReason>,
    pub error: Option<String>,
}

/// Batch report returned by `suggest_levels`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LevelSuggestionsReport {
    pub target_lufs: f64,
    pub true_peak_ceiling_dbtp: f64,
    pub presets: Vec<PresetLevelSuggestion>,
    /// `max(measured_lufs) - min(measured_lufs)` across valid presets when at least 2 are measured.
    pub spread_lu: Option<f64>,
}

/// Outcome of one closed-loop auto-leveling step (`autolevel.py::level_current` math).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TrimStepOutcome {
    pub measured_lufs: Option<f64>,
    pub true_peak_dbtp: Option<f64>,
    pub delta_db: Option<f64>,
    pub next_trim_db: Option<f64>,
    pub converged: bool,
    pub over_ceiling: bool,
    pub limited_by: Option<LimitReason>,
    pub short_by_db: Option<f64>,
    pub error: Option<String>,
}

/// Classification of how a candidate preset differs from a reference preset.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum VerdictKind {
    Match,
    Level,
    Tone,
    Both,
}

/// High-level diagnostic verdict from comparing two presets.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ComparisonVerdict {
    pub kind: VerdictKind,
    pub moved_bands: Vec<String>,
    pub summary: String,
}

/// Band-by-band spectral difference (`other - reference` in dB) and list of significantly moved bands.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SpectralComparison {
    pub bands: SpectralBalance,
    pub moved: Vec<String>,
}

/// Comparison result for one candidate preset against the reference preset.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PresetComparisonEntry {
    pub id: String,
    pub name: Option<String>,
    pub lufs: Option<f64>,
    /// `candidate_lufs - reference_lufs` (positive = candidate is louder than reference).
    pub level_delta_db: Option<f64>,
    /// `reference_lufs - candidate_lufs` (gain trim needed to match reference).
    pub correction_to_match_ref_db: Option<f64>,
    pub true_peak_dbtp: Option<f64>,
    pub crest_db: Option<f64>,
    pub spectral_diff: Option<SpectralBalance>,
    pub verdict: Option<ComparisonVerdict>,
    pub error: Option<String>,
}

/// Reference preset summary included in `PresetComparisonReport`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ReferencePresetSummary {
    pub id: String,
    pub name: Option<String>,
    pub lufs: Option<f64>,
    pub true_peak_dbtp: Option<f64>,
    pub crest_db: Option<f64>,
    pub spectral_balance: Option<SpectralBalance>,
}

/// Complete report returned by `compare_presets`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PresetComparisonReport {
    pub reference: ReferencePresetSummary,
    pub presets: Vec<PresetComparisonEntry>,
    pub error: Option<String>,
}

fn round2(x: f64) -> f64 {
    (x * 100.0).round() / 100.0
}

fn round3(x: f64) -> f64 {
    (x * 1_000.0).round() / 1_000.0
}

fn finite_round2(x: f64) -> Option<f64> {
    if x.is_finite() {
        Some(round2(x))
    } else {
        None
    }
}

/// Convert linear amplitude (`> 0`) to decibels (`20 * log10(x)`), returning `None` for `<= 0` or non-finite.
pub fn linear_to_db(x: f64) -> Option<f64> {
    if x > 0.0 && x.is_finite() {
        finite_round2(20.0 * x.log10())
    } else {
        None
    }
}

/// Compute the gain correction in dB needed to bring `measured` onto `target` (`target - measured`).
pub fn db_delta(measured: Option<f64>, target: f64) -> Option<f64> {
    let m = measured?;
    if !m.is_finite() || !target.is_finite() {
        return None;
    }
    Some(round2(target - m))
}

/// Clamp a dB value to `[min_db, max_db]`.
pub fn clamp_db(value: f64, min_db: f64, max_db: f64) -> f64 {
    value.clamp(min_db, max_db)
}

/// Clamp a dB value to the Quad Cortex Gain block range (`-60..+12 dB`).
pub fn clamp_gain_block_db(value: f64) -> f64 {
    clamp_db(value, GAIN_MIN_DB, GAIN_MAX_DB)
}

/// Clamp a dB value to the Quad Cortex LaneOutputControl VOLUME range (`-40..+12 dB`).
pub fn clamp_lane_volume_db(value: f64) -> f64 {
    clamp_db(value, LANE_MIN_DB, LANE_MAX_DB)
}

/// Drop leading and trailing silence below `GATE_DBFS` (`-70 dBFS`) and apply a `20 ms` de-click fade.
pub fn trim_silence_default(samples: &[f32], channels: u16, sample_rate: u32) -> TrimResult {
    trim_silence(samples, channels, sample_rate, GATE_DBFS, FADE_MS)
}

/// Drop leading and trailing frames whose peak across channels is `<= threshold_dbfs`,
/// then apply a linear de-click fade of `fade_ms` to both edges.
///
/// When the entire buffer is below `threshold_dbfs` (or empty), returns a copy untouched
/// with `all_below_threshold = true` and zero trimmed durations.
pub fn trim_silence(
    samples: &[f32],
    channels: u16,
    sample_rate: u32,
    threshold_dbfs: f64,
    fade_ms: f64,
) -> TrimResult {
    let ch = channels.max(1) as usize;
    let total_frames = samples.len() / ch;
    if total_frames == 0 || sample_rate == 0 {
        return TrimResult {
            samples: samples.to_vec(),
            channels,
            sample_rate,
            trimmed_lead_s: 0.0,
            trimmed_tail_s: 0.0,
            all_below_threshold: true,
        };
    }

    let thresh = 10.0_f64.powf(threshold_dbfs / 20.0) as f32;
    let mut first_loud: Option<usize> = None;
    let mut last_loud: usize = 0;

    for f in 0..total_frames {
        let base = f * ch;
        let mut frame_peak = 0.0f32;
        for c in 0..ch {
            let a = samples[base + c].abs();
            if a > frame_peak {
                frame_peak = a;
            }
        }
        if frame_peak > thresh {
            if first_loud.is_none() {
                first_loud = Some(f);
            }
            last_loud = f;
        }
    }

    let Some(first) = first_loud else {
        return TrimResult {
            samples: samples[..total_frames * ch].to_vec(),
            channels,
            sample_rate,
            trimmed_lead_s: 0.0,
            trimmed_tail_s: 0.0,
            all_below_threshold: true,
        };
    };

    let last_excl = last_loud + 1;
    let out_frames = last_excl - first;
    let mut out = samples[first * ch..last_excl * ch].to_vec();

    let n_fade = ((f64::from(sample_rate) * fade_ms.max(0.0) / 1000.0) as usize)
        .min(out_frames / 2);
    if n_fade > 1 {
        let denom = (n_fade - 1) as f32;
        for i in 0..n_fade {
            let gain = i as f32 / denom;
            let lead_base = i * ch;
            let tail_base = (out_frames - 1 - i) * ch;
            for c in 0..ch {
                out[lead_base + c] *= gain;
                out[tail_base + c] *= gain;
            }
        }
    }

    let lead_s = first as f64 / f64::from(sample_rate);
    let tail_s = (total_frames - last_excl) as f64 / f64::from(sample_rate);

    TrimResult {
        samples: out,
        channels,
        sample_rate,
        trimmed_lead_s: lead_s,
        trimmed_tail_s: tail_s,
        all_below_threshold: false,
    }
}

/// Compute RMS level in dBFS across all samples and channels.
pub fn rms_dbfs(samples: &[f32]) -> Option<f64> {
    if samples.is_empty() {
        return None;
    }
    let mut sum_sq = 0.0f64;
    for &s in samples {
        let v = f64::from(s);
        sum_sq += v * v;
    }
    let rms = (sum_sq / samples.len() as f64).sqrt();
    linear_to_db(rms)
}

/// Compute sample peak-to-RMS crest factor in dB.
pub fn crest_db(samples: &[f32]) -> Option<f64> {
    if samples.is_empty() {
        return None;
    }
    let mut peak = 0.0f64;
    let mut sum_sq = 0.0f64;
    for &s in samples {
        let v = f64::from(s).abs();
        if v > peak {
            peak = v;
        }
        sum_sq += v * v;
    }
    let rms = (sum_sq / samples.len() as f64).sqrt();
    if peak <= 0.0 || rms <= 0.0 {
        return None;
    }
    finite_round2(20.0 * (peak / rms).log10())
}

/// Analyze an `AudioBuffer` using ITU-R BS.1770-4 (`ebur128`).
pub fn analyze_buffer(buffer: &AudioBuffer, options: &AnalysisOptions) -> LoudnessReport {
    analyze_loudness(&buffer.samples, buffer.channels, buffer.sample_rate, options)
}

/// Full ITU-R BS.1770-4 loudness + true-peak measurement on interleaved `f32` audio.
///
/// Uses `ebur128` for K-weighted gated integrated LUFS (`Mode::I`), 3 s short-term LUFS
/// (`Mode::S`), loudness range (`Mode::LRA`), and 4x-oversampled BS.1770-4 Annex 2 true peak
/// (`Mode::TRUE_PEAK`). Digital all-zero captures are explicitly flagged (`silent = true`)
/// because macOS returns silence when microphone permission is denied.
pub fn analyze_loudness(
    samples: &[f32],
    channels: u16,
    sample_rate: u32,
    options: &AnalysisOptions,
) -> LoudnessReport {
    if channels == 0 || sample_rate == 0 {
        return LoudnessReport {
            duration_s: 0.0,
            channels,
            sample_rate,
            silent: true,
            trimmed_lead_s: None,
            trimmed_tail_s: None,
            sample_peak_dbfs: None,
            rms_dbfs: None,
            crest_db: None,
            lufs_integrated: None,
            lufs_short_term_max: None,
            lufs_short_term_p95: None,
            loudness_range_lu: None,
            true_peak_dbtp: None,
            spectral_balance: None,
            error: Some("invalid audio parameters (channels or sample_rate is 0)".to_string()),
        };
    }

    let ch = channels as usize;
    let raw_frames = samples.len() / ch;
    let usable = &samples[..raw_frames * ch];
    let raw_duration_s = round3(raw_frames as f64 / f64::from(sample_rate));

    let mut raw_peak = 0.0f64;
    for &s in usable {
        let a = f64::from(s).abs();
        if a > raw_peak {
            raw_peak = a;
        }
    }

    let sample_peak_dbfs = linear_to_db(raw_peak);
    if raw_peak == 0.0 {
        return LoudnessReport {
            duration_s: raw_duration_s,
            channels,
            sample_rate,
            silent: true,
            trimmed_lead_s: None,
            trimmed_tail_s: None,
            sample_peak_dbfs: None,
            rms_dbfs: None,
            crest_db: None,
            lufs_integrated: None,
            lufs_short_term_max: None,
            lufs_short_term_p95: None,
            loudness_range_lu: None,
            true_peak_dbtp: None,
            spectral_balance: None,
            error: Some(
                "capture is digital silence on every channel. On macOS a DENIED microphone \
                 permission returns silence instead of an error, or no lane is routed to USB 5/6."
                    .to_string(),
            ),
        };
    }

    let trimmed_storage;
    let (active_samples, lead_s, tail_s) = if options.trim_silence {
        let tr = trim_silence_default(usable, channels, sample_rate);
        let l = round3(tr.trimmed_lead_s);
        let t = round3(tr.trimmed_tail_s);
        trimmed_storage = tr.samples;
        (trimmed_storage.as_slice(), Some(l), Some(t))
    } else {
        (usable, None, None)
    };

    let active_frames = active_samples.len() / ch;
    let active_duration_s = round3(active_frames as f64 / f64::from(sample_rate));
    let min_frames = (MIN_ANALYSIS_S * f64::from(sample_rate)).ceil() as usize;

    if active_frames < min_frames {
        return LoudnessReport {
            duration_s: active_duration_s,
            channels,
            sample_rate,
            silent: false,
            trimmed_lead_s: lead_s,
            trimmed_tail_s: tail_s,
            sample_peak_dbfs,
            rms_dbfs: rms_dbfs(active_samples),
            crest_db: options.compute_spectrum.then(|| crest_db(active_samples)).flatten(),
            lufs_integrated: None,
            lufs_short_term_max: None,
            lufs_short_term_p95: None,
            loudness_range_lu: None,
            true_peak_dbtp: None,
            spectral_balance: None,
            error: Some(format!(
                "only {:.2} s of signal after trimming; ITU-R BS.1770 needs at least {:.1} s",
                active_frames as f64 / f64::from(sample_rate),
                MIN_ANALYSIS_S
            )),
        };
    }

    let mode = Mode::I | Mode::S | Mode::LRA | Mode::TRUE_PEAK | Mode::SAMPLE_PEAK;
    let mut meter = match EbuR128::new(u32::from(channels), sample_rate, mode) {
        Ok(m) => m,
        Err(err) => {
            return LoudnessReport {
                duration_s: active_duration_s,
                channels,
                sample_rate,
                silent: false,
                trimmed_lead_s: lead_s,
                trimmed_tail_s: tail_s,
                sample_peak_dbfs,
                rms_dbfs: rms_dbfs(active_samples),
                crest_db: None,
                lufs_integrated: None,
                lufs_short_term_max: None,
                lufs_short_term_p95: None,
                loudness_range_lu: None,
                true_peak_dbtp: None,
                spectral_balance: None,
                error: Some(format!("ebur128 initialization failed: {err}")),
            };
        }
    };

    let hop_frames = ((SHORT_TERM_HOP_S * f64::from(sample_rate)).round() as usize).max(1);
    let st_window_frames = (SHORT_TERM_WINDOW_S * f64::from(sample_rate)).round() as usize;
    let mut frames_fed = 0usize;
    let mut short_term_vals: Vec<f64> = Vec::new();

    while frames_fed < active_frames {
        let batch_frames = (active_frames - frames_fed).min(hop_frames);
        let slice = &active_samples[frames_fed * ch..(frames_fed + batch_frames) * ch];
        if let Err(err) = meter.add_frames_f32(slice) {
            return LoudnessReport {
                duration_s: active_duration_s,
                channels,
                sample_rate,
                silent: false,
                trimmed_lead_s: lead_s,
                trimmed_tail_s: tail_s,
                sample_peak_dbfs,
                rms_dbfs: rms_dbfs(active_samples),
                crest_db: None,
                lufs_integrated: None,
                lufs_short_term_max: None,
                lufs_short_term_p95: None,
                loudness_range_lu: None,
                true_peak_dbtp: None,
                spectral_balance: None,
                error: Some(format!("ebur128 frame processing failed: {err}")),
            };
        }
        frames_fed += batch_frames;

        if frames_fed >= st_window_frames
            && let Ok(st) = meter.loudness_shortterm()
            && st.is_finite()
            && st > GATE_DBFS
        {
            short_term_vals.push(st);
        }
    }

    let lufs_integrated = meter
        .loudness_global()
        .ok()
        .and_then(finite_round2);

    let mut max_tp_linear = 0.0f64;
    for c in 0..u32::from(channels) {
        if let Ok(tp) = meter.true_peak(c)
            && tp.is_finite()
            && tp > max_tp_linear
        {
            max_tp_linear = tp;
        }
    }
    let true_peak_dbtp = linear_to_db(max_tp_linear);
    let rms_val = rms_dbfs(active_samples);

    if lufs_integrated.is_none() {
        return LoudnessReport {
            duration_s: active_duration_s,
            channels,
            sample_rate,
            silent: false,
            trimmed_lead_s: lead_s,
            trimmed_tail_s: tail_s,
            sample_peak_dbfs,
            rms_dbfs: rms_val,
            crest_db: options.compute_spectrum.then(|| crest_db(active_samples)).flatten(),
            lufs_integrated: None,
            lufs_short_term_max: None,
            lufs_short_term_p95: None,
            loudness_range_lu: None,
            true_peak_dbtp,
            spectral_balance: None,
            error: Some(format!(
                "signal is below the ITU-R BS.1770 -70 LUFS gate, so integrated loudness is \
                 undefined (sample peak: {:?} dBFS)",
                sample_peak_dbfs
            )),
        };
    }

    let (st_max, st_p95) = if !short_term_vals.is_empty() {
        let max_v = short_term_vals
            .iter()
            .copied()
            .fold(f64::NEG_INFINITY, f64::max);
        let p95_v = percentile(&mut short_term_vals, 95.0);
        (finite_round2(max_v), finite_round2(p95_v))
    } else {
        (None, None)
    };

    let lra = meter.loudness_range().ok().and_then(finite_round2);

    let (spec_bal, crest) = if options.compute_spectrum {
        (
            Some(spectral_balance(active_samples, channels, sample_rate)),
            crest_db(active_samples),
        )
    } else {
        (None, None)
    };

    LoudnessReport {
        duration_s: active_duration_s,
        channels,
        sample_rate,
        silent: false,
        trimmed_lead_s: lead_s,
        trimmed_tail_s: tail_s,
        sample_peak_dbfs,
        rms_dbfs: rms_val,
        crest_db: crest,
        lufs_integrated,
        lufs_short_term_max: st_max,
        lufs_short_term_p95: st_p95,
        loudness_range_lu: lra,
        true_peak_dbtp,
        spectral_balance: spec_bal,
        error: None,
    }
}

fn percentile(values: &mut [f64], pct: f64) -> f64 {
    if values.is_empty() {
        return f64::NAN;
    }
    values.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    if values.len() == 1 {
        return values[0];
    }
    let rank = (pct.clamp(0.0, 100.0) / 100.0) * (values.len() - 1) as f64;
    let lo = rank.floor() as usize;
    let hi = rank.ceil() as usize;
    let frac = rank - lo as f64;
    values[lo] * (1.0 - frac) + values[hi] * frac
}

/// Compute relative energy per guitar frequency band in dB using Welch-averaged 4096-pt Hann FFT.
///
/// Uses a fixed 4096-point scratch buffer regardless of input duration so memory stays O(1).
pub fn spectral_balance(samples: &[f32], channels: u16, sample_rate: u32) -> SpectralBalance {
    const FFT_N: usize = 4096;
    const HOP: usize = FFT_N / 2;

    let ch = channels.max(1) as usize;
    let total_frames = samples.len() / ch;
    if total_frames < 1024 || sample_rate == 0 {
        return BTreeMap::new();
    }

    let inv_ch = 1.0 / ch as f64;
    let mut window = [0.0f64; FFT_N];
    let n_usable = total_frames.min(FFT_N);
    for (i, w) in window.iter_mut().enumerate().take(n_usable) {
        *w = 0.5 * (1.0 - (2.0 * PI * i as f64 / (n_usable - 1).max(1) as f64).cos());
    }

    let mut power_accum = vec![0.0f64; FFT_N / 2 + 1];
    let mut re = vec![0.0f64; FFT_N];
    let mut im = vec![0.0f64; FFT_N];

    let mut start = 0usize;
    loop {
        re.fill(0.0);
        im.fill(0.0);
        let seg_len = (total_frames - start).min(FFT_N);
        for i in 0..seg_len {
            let base = (start + i) * ch;
            let mut mono = 0.0f64;
            for c in 0..ch {
                mono += f64::from(samples[base + c]);
            }
            re[i] = mono * inv_ch * window[i];
        }

        fft_radix2_inplace(&mut re, &mut im);
        for k in 0..=FFT_N / 2 {
            power_accum[k] += re[k] * re[k] + im[k] * im[k];
        }

        if start + FFT_N >= total_frames {
            break;
        }
        start += HOP;
    }

    let total_energy: f64 = power_accum.iter().sum();
    if total_energy <= 0.0 || !total_energy.is_finite() {
        return BTreeMap::new();
    }

    let bin_hz = f64::from(sample_rate) / FFT_N as f64;
    let mut out = BTreeMap::new();
    for (name, lo_hz, hi_hz) in SPECTRAL_BANDS {
        let mut band_sum = 0.0f64;
        for (k, &p) in power_accum.iter().enumerate() {
            let freq = k as f64 * bin_hz;
            if freq >= lo_hz && freq < hi_hz {
                band_sum += p;
            }
        }
        let frac = band_sum / total_energy;
        let val = if frac > 0.0 && frac.is_finite() {
            Some(round2(10.0 * frac.log10()))
        } else {
            None
        };
        out.insert(name.to_string(), val);
    }
    out
}

fn fft_radix2_inplace(re: &mut [f64], im: &mut [f64]) {
    let n = re.len();
    debug_assert!(n.is_power_of_two() && n == im.len());

    let mut j = 0usize;
    for i in 1..n {
        let mut bit = n >> 1;
        while j & bit != 0 {
            j ^= bit;
            bit >>= 1;
        }
        j ^= bit;
        if i < j {
            re.swap(i, j);
            im.swap(i, j);
        }
    }

    let mut len = 2usize;
    while len <= n {
        let half = len / 2;
        let ang = -2.0 * PI / len as f64;
        let wlen_re = ang.cos();
        let wlen_im = ang.sin();

        let mut i = 0;
        while i < n {
            let mut w_re = 1.0f64;
            let mut w_im = 0.0f64;
            for k in 0..half {
                let u_re = re[i + k];
                let u_im = im[i + k];
                let v_re = re[i + k + half] * w_re - im[i + k + half] * w_im;
                let v_im = re[i + k + half] * w_im + im[i + k + half] * w_re;

                re[i + k] = u_re + v_re;
                im[i + k] = u_im + v_im;
                re[i + k + half] = u_re - v_re;
                im[i + k + half] = u_im - v_im;

                let next_w_re = w_re * wlen_re - w_im * wlen_im;
                let next_w_im = w_re * wlen_im + w_im * wlen_re;
                w_re = next_w_re;
                w_im = next_w_im;
            }
            i += len;
        }
        len <<= 1;
    }
}

/// Compare two 9-band spectral balance maps (`other - reference` in dB).
pub fn compare_spectra(
    reference: &SpectralBalance,
    other: &SpectralBalance,
    significant_db: f64,
) -> SpectralComparison {
    let mut bands = BTreeMap::new();
    let mut moved = Vec::new();

    for (name, _, _) in SPECTRAL_BANDS {
        let diff = match (
            reference.get(name).copied().flatten(),
            other.get(name).copied().flatten(),
        ) {
            (Some(a), Some(b)) => {
                let d = round2(b - a);
                if d.abs() >= significant_db {
                    moved.push(name.to_string());
                }
                Some(d)
            }
            _ => None,
        };
        bands.insert(name.to_string(), diff);
    }

    SpectralComparison { bands, moved }
}

/// Classify whether two captures differ by `Match`, `Level`, `Tone`, or `Both`.
pub fn verdict(
    level_delta_db: Option<f64>,
    spectral: &SpectralComparison,
    level_tolerance_db: f64,
) -> ComparisonVerdict {
    let level_off = level_delta_db.is_some_and(|d| d.abs() > level_tolerance_db);
    let kind = if spectral.moved.len() >= 2 {
        if level_off {
            VerdictKind::Both
        } else {
            VerdictKind::Tone
        }
    } else if level_off {
        VerdictKind::Level
    } else {
        VerdictKind::Match
    };

    let summary = match kind {
        VerdictKind::Match => "no meaningful difference in level or tone.",
        VerdictKind::Level => "a level difference — trimming will fix this.",
        VerdictKind::Tone => {
            "a tone difference, not a level one. Trimming will not fix it; the EQ, cab or drive is what differs."
        }
        VerdictKind::Both => {
            "different in level AND tone. Level it first, then compare again — what is left is genuinely tonal."
        }
    };

    ComparisonVerdict {
        kind,
        moved_bands: spectral.moved.clone(),
        summary: summary.to_string(),
    }
}

/// Calculate one closed-loop auto-leveling step from a `LoudnessReport` and current trim setting.
///
/// Mirrors `autolevel.py::level_current`: enforces `true_peak_ceiling_dbtp` (backing off even
/// when LUFS is on target if clipping) and detects knob range pinning (`LimitReason::Range`).
pub fn compute_trim_step(
    current_trim_db: f64,
    report: &LoudnessReport,
    config: &LevelConfig,
) -> TrimStepOutcome {
    if let Some(ref err) = report.error {
        return TrimStepOutcome {
            measured_lufs: report.lufs_integrated,
            true_peak_dbtp: report.true_peak_dbtp,
            delta_db: None,
            next_trim_db: None,
            converged: false,
            over_ceiling: false,
            limited_by: None,
            short_by_db: None,
            error: Some(err.clone()),
        };
    }

    let delta = db_delta(report.lufs_integrated, config.target_lufs);
    let Some(delta_db) = delta else {
        return TrimStepOutcome {
            measured_lufs: report.lufs_integrated,
            true_peak_dbtp: report.true_peak_dbtp,
            delta_db: None,
            next_trim_db: None,
            converged: false,
            over_ceiling: false,
            limited_by: None,
            short_by_db: None,
            error: Some("could not derive a correction from measurement".to_string()),
        };
    };

    let over_ceiling_now = report
        .true_peak_dbtp
        .is_some_and(|tp| tp > config.true_peak_ceiling_dbtp);

    if delta_db.abs() <= config.tolerance_lu && !over_ceiling_now {
        return TrimStepOutcome {
            measured_lufs: report.lufs_integrated,
            true_peak_dbtp: report.true_peak_dbtp,
            delta_db: Some(delta_db),
            next_trim_db: Some(round2(current_trim_db)),
            converged: true,
            over_ceiling: false,
            limited_by: None,
            short_by_db: None,
            error: None,
        };
    }

    let mut ideal_next = current_trim_db + delta_db;
    let mut limited_by = None;
    let mut short_by_db = None;

    if let Some(tp) = report.true_peak_dbtp {
        let predicted_tp = tp + delta_db;
        if predicted_tp > config.true_peak_ceiling_dbtp {
            let headroom = config.true_peak_ceiling_dbtp - tp;
            ideal_next = current_trim_db + headroom;
            limited_by = Some(LimitReason::TruePeak);
        }
    }

    let clamped = clamp_db(ideal_next, config.min_trim_db, config.max_trim_db);
    if (ideal_next - clamped).abs() > 1e-6 {
        limited_by = Some(LimitReason::Range);
        short_by_db = Some(round2(ideal_next - clamped));
    }

    TrimStepOutcome {
        measured_lufs: report.lufs_integrated,
        true_peak_dbtp: report.true_peak_dbtp,
        delta_db: Some(delta_db),
        next_trim_db: Some(round2(clamped)),
        converged: false,
        over_ceiling: over_ceiling_now,
        limited_by,
        short_by_db,
        error: None,
    }
}

/// Suggest gain adjustments (in dB) for a slice of measured presets against `config.target_lufs`.
///
/// Accounts for both `config.true_peak_ceiling_dbtp` headroom and `[min_trim_db, max_trim_db]`
/// range limits, and computes total loudness `spread_lu` across presets.
pub fn suggest_levels(
    presets: &[PresetCaptureInput],
    config: &LevelConfig,
) -> LevelSuggestionsReport {
    let mut rows = Vec::with_capacity(presets.len());
    let mut valid_lufs = Vec::new();

    for p in presets {
        if let Some(ref err) = p.report.error {
            rows.push(PresetLevelSuggestion {
                id: p.id.clone(),
                name: p.name.clone(),
                measured_lufs: p.report.lufs_integrated,
                true_peak_dbtp: p.report.true_peak_dbtp,
                raw_delta_db: None,
                suggested_gain_db: None,
                over_ceiling: false,
                limited_by: None,
                error: Some(err.clone()),
            });
            continue;
        }

        let step = compute_trim_step(0.0, &p.report, config);
        if let Some(m) = step.measured_lufs {
            valid_lufs.push(m);
        }
        rows.push(PresetLevelSuggestion {
            id: p.id.clone(),
            name: p.name.clone(),
            measured_lufs: step.measured_lufs,
            true_peak_dbtp: step.true_peak_dbtp,
            raw_delta_db: step.delta_db,
            suggested_gain_db: step.next_trim_db,
            over_ceiling: step.over_ceiling,
            limited_by: step.limited_by,
            error: step.error,
        });
    }

    let spread_lu = if valid_lufs.len() > 1 {
        let min_v = valid_lufs.iter().copied().fold(f64::INFINITY, f64::min);
        let max_v = valid_lufs.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        Some(round2(max_v - min_v))
    } else {
        None
    };

    LevelSuggestionsReport {
        target_lufs: config.target_lufs,
        true_peak_ceiling_dbtp: config.true_peak_ceiling_dbtp,
        presets: rows,
        spread_lu,
    }
}

/// Compare candidate presets against a reference preset to separate LEVEL vs TONE differences.
pub fn compare_presets(
    reference: &PresetCaptureInput,
    candidates: &[PresetCaptureInput],
) -> PresetComparisonReport {
    let ref_summary = ReferencePresetSummary {
        id: reference.id.clone(),
        name: reference.name.clone(),
        lufs: reference.report.lufs_integrated,
        true_peak_dbtp: reference.report.true_peak_dbtp,
        crest_db: reference.report.crest_db,
        spectral_balance: reference.report.spectral_balance.clone(),
    };

    if let Some(ref err) = reference.report.error {
        return PresetComparisonReport {
            reference: ref_summary,
            presets: Vec::new(),
            error: Some(format!("reference preset error: {err}")),
        };
    }

    let empty_spec = BTreeMap::new();
    let ref_spec = reference
        .report
        .spectral_balance
        .as_ref()
        .unwrap_or(&empty_spec);

    let mut entries = Vec::with_capacity(candidates.len());
    for cand in candidates {
        if let Some(ref err) = cand.report.error {
            entries.push(PresetComparisonEntry {
                id: cand.id.clone(),
                name: cand.name.clone(),
                lufs: cand.report.lufs_integrated,
                level_delta_db: None,
                correction_to_match_ref_db: None,
                true_peak_dbtp: cand.report.true_peak_dbtp,
                crest_db: cand.report.crest_db,
                spectral_diff: None,
                verdict: None,
                error: Some(err.clone()),
            });
            continue;
        }

        let level_delta_db = match (reference.report.lufs_integrated, cand.report.lufs_integrated) {
            (Some(r), Some(c)) => Some(round2(c - r)),
            _ => None,
        };
        let correction_to_match_ref_db = level_delta_db.map(|d| round2(-d));

        let cand_spec = cand.report.spectral_balance.as_ref().unwrap_or(&empty_spec);
        let spec_cmp = compare_spectra(ref_spec, cand_spec, BAND_SIGNIFICANT_DB);
        let v = verdict(level_delta_db, &spec_cmp, LEVEL_TOLERANCE_DB);

        entries.push(PresetComparisonEntry {
            id: cand.id.clone(),
            name: cand.name.clone(),
            lufs: cand.report.lufs_integrated,
            level_delta_db,
            correction_to_match_ref_db,
            true_peak_dbtp: cand.report.true_peak_dbtp,
            crest_db: cand.report.crest_db,
            spectral_diff: Some(spec_cmp.bands),
            verdict: Some(v),
            error: None,
        });
    }

    PresetComparisonReport {
        reference: ref_summary,
        presets: entries,
        error: None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn synth_stereo_sine(freq_hz: f64, amplitude: f32, duration_s: f64, rate: u32) -> Vec<f32> {
        let frames = (duration_s * f64::from(rate)).round() as usize;
        let mut out = Vec::with_capacity(frames * 2);
        for n in 0..frames {
            let t = n as f64 / f64::from(rate);
            let s = amplitude * (2.0 * PI * freq_hz * t).sin() as f32;
            out.push(s);
            out.push(s);
        }
        out
    }

    fn synth_prng_noise(amplitude: f32, duration_s: f64, rate: u32, seed: u64) -> Vec<f32> {
        let frames = (duration_s * f64::from(rate)).round() as usize;
        let mut state = seed | 1;
        let mut out = Vec::with_capacity(frames * 2);
        for _ in 0..frames * 2 {
            // xorshift64* deterministic PRNG in [-1.0, 1.0]
            state ^= state >> 12;
            state ^= state << 25;
            state ^= state >> 27;
            let r = state.wrapping_mul(0x2545_F491_4F6C_DD1D);
            let unit = ((r >> 11) as f64 / ((1u64 << 53) as f64)) * 2.0 - 1.0;
            out.push((unit as f32) * amplitude);
        }
        out
    }

    #[test]
    fn measures_lufs_and_true_peak_on_synthetic_sine_waves() {
        let rate = 48_000;
        let opts = AnalysisOptions {
            trim_silence: false,
            compute_spectrum: false,
        };

        // ITU-R BS.1770-4 reference check:
        // A full-scale (0 dBFS, amp = 1.0) 997 Hz stereo in-phase sine has RMS -3.01 dBFS
        // per channel, summed across L+R (+3.01 dB) => ~ -0.691 + K(997Hz) ~= 0.0 LUFS
        // (within ~0.1 LU depending on K-filter gain at 1 kHz, specifically ~ -0.00..-0.70 LUFS),
        // and scaling amplitude by -18.0 dB MUST drop both LUFS and true peak by exactly 18.0 dB!
        let sine_0dbfs = synth_stereo_sine(997.0, 1.0, 2.0, rate);
        let rep_0 = analyze_loudness(&sine_0dbfs, 2, rate, &opts);
        assert!(rep_0.error.is_none(), "unexpected error: {:?}", rep_0.error);
        let lufs_0 = rep_0.lufs_integrated.expect("lufs_0 present");
        let tp_0 = rep_0.true_peak_dbtp.expect("tp_0 present");
        assert!(
            (-0.8..=0.2).contains(&lufs_0),
            "expected ~0..-0.7 LUFS for 0 dBFS stereo 1 kHz sine, got {lufs_0}"
        );
        assert!(
            tp_0.abs() < 0.1,
            "expected ~0.0 dBTP for 997 Hz 0 dBFS sine, got {tp_0}"
        );

        let amp_neg18 = 10.0_f32.powf(-18.0 / 20.0);
        let sine_neg18 = synth_stereo_sine(997.0, amp_neg18, 2.0, rate);
        let rep_18 = analyze_loudness(&sine_neg18, 2, rate, &opts);
        let lufs_18 = rep_18.lufs_integrated.expect("lufs_18 present");
        let tp_18 = rep_18.true_peak_dbtp.expect("tp_18 present");

        assert!(
            ((lufs_0 - lufs_18) - 18.0).abs() <= 0.05,
            "18 dB attenuation must lower LUFS by 18.0 LU (got {lufs_0} vs {lufs_18})"
        );
        assert!(
            ((tp_0 - tp_18) - 18.0).abs() <= 0.05,
            "18 dB attenuation must lower dBTP by 18.0 dB (got {tp_0} vs {tp_18})"
        );
    }

    #[test]
    fn detects_intersample_true_peaks_above_sample_peak() {
        let rate = 48_000;
        // fs/4 (12 kHz at 48 kHz) sampled at pi/4, 3pi/4, 5pi/4, 7pi/4 has sample values
        // +/- cos(pi/4) * 1.35 = +/- 0.9546 (-0.40 dBFS sample peak), while true reconstructed
        // analog waveform peaks at 1.35 (+2.61 dBTP)!
        let frames = 48_000; // 1.0 s
        let mut sig = Vec::with_capacity(frames);
        let s = (std::f64::consts::FRAC_1_SQRT_2 * 1.35) as f32;
        let pattern = [s, s, -s, -s];
        for i in 0..frames {
            sig.push(pattern[i % 4]);
        }

        let rep = analyze_loudness(
            &sig,
            1,
            rate,
            &AnalysisOptions {
                trim_silence: false,
                compute_spectrum: false,
            },
        );
        let sp = rep.sample_peak_dbfs.expect("sample peak");
        let tp = rep.true_peak_dbtp.expect("true peak");
        assert!(sp < 0.0, "sample peak should be below 0 dBFS, got {sp}");
        assert!(
            tp > 2.0,
            "oversampled true peak should catch > +2 dBTP inter-sample peak, got {tp}"
        );
    }

    #[test]
    fn measures_broadband_noise_with_short_term_lufs_and_detects_digital_silence() {
        let rate = 48_000;
        // 4.5 s broadband noise at -20 dBFS peak => exercises Mode::I, Mode::S (3s window), Mode::LRA.
        let noise = synth_prng_noise(0.1, 4.5, rate, 0xDEAD_BEEF_CAFE_BABE);
        let rep = analyze_loudness(&noise, 2, rate, &AnalysisOptions::default());
        assert!(rep.error.is_none(), "noise analysis error: {:?}", rep.error);
        assert!(!rep.silent);
        let lufs = rep.lufs_integrated.expect("noise integrated LUFS");
        let st_max = rep.lufs_short_term_max.expect("short-term max LUFS");
        let st_p95 = rep.lufs_short_term_p95.expect("short-term p95 LUFS");
        assert!((-26.0..-18.0).contains(&lufs), "unexpected noise LUFS: {lufs}");
        assert!((st_max - lufs).abs() < 1.0);
        assert!(st_p95 <= st_max);

        // Digital silence must flag `silent = true` and return macOS permission warning.
        let zeros = vec![0.0f32; 48_000 * 2];
        let silent_rep = analyze_loudness(&zeros, 2, rate, &AnalysisOptions::default());
        assert!(silent_rep.silent);
        assert!(silent_rep.lufs_integrated.is_none());
        assert!(silent_rep.error.is_some());
    }

    #[test]
    fn trims_leading_and_trailing_silence_and_applies_declick_fades() {
        let rate = 48_000;
        let lead_frames = 24_000; // 0.50 s silence
        let body_frames = 48_000; // 1.00 s signal
        let tail_frames = 36_000; // 0.75 s silence

        let mut buf = vec![0.0f32; (lead_frames + body_frames + tail_frames) * 2];
        for f in 0..body_frames {
            let idx = (lead_frames + f) * 2;
            buf[idx] = 0.5;
            buf[idx + 1] = -0.5;
        }

        let trimmed = trim_silence_default(&buf, 2, rate);
        assert!(!trimmed.all_below_threshold);
        assert!((trimmed.trimmed_lead_s - 0.50).abs() < 1e-4);
        assert!((trimmed.trimmed_tail_s - 0.75).abs() < 1e-4);
        assert_eq!(trimmed.samples.len(), body_frames * 2);

        // First and last frame must be faded to 0.0; middle must remain untouched at +/-0.5.
        assert_eq!(trimmed.samples[0], 0.0);
        assert_eq!(trimmed.samples[1], 0.0);
        let last_base = (body_frames - 1) * 2;
        assert_eq!(trimmed.samples[last_base], 0.0);
        assert_eq!(trimmed.samples[last_base + 1], 0.0);
        let mid_base = (body_frames / 2) * 2;
        assert!((trimmed.samples[mid_base] - 0.5).abs() < 1e-6);

        // Entirely quiet buffer below -70 dBFS stays untouched.
        let sub_gate = vec![1e-5_f32; 9_600]; // -100 dBFS
        let untouched = trim_silence_default(&sub_gate, 1, rate);
        assert!(untouched.all_below_threshold);
        assert_eq!(untouched.trimmed_lead_s, 0.0);
        assert_eq!(untouched.trimmed_tail_s, 0.0);
        assert_eq!(untouched.samples.len(), sub_gate.len());
    }

    #[test]
    fn calculates_gain_deltas_suggest_levels_and_compare_presets() {
        assert_eq!(db_delta(Some(-22.4), -18.0), Some(4.4));
        assert_eq!(db_delta(Some(-14.25), -18.0), Some(-3.75));
        assert_eq!(db_delta(None, -18.0), None);
        assert_eq!(clamp_gain_block_db(19.5), 12.0);
        assert_eq!(clamp_gain_block_db(-75.0), -60.0);

        let rate = 48_000;
        // Preset A (Reference): 300 Hz ("mid" band) at amp 0.125 (~ -18.7 LUFS)
        let ref_audio = synth_stereo_sine(300.0, 0.125, 1.5, rate);
        // Preset B (Level difference only): 300 Hz at amp 0.03125 (~12 dB quieter)
        let quiet_same_tone = synth_stereo_sine(300.0, 0.03125, 1.5, rate);
        // Preset C (Tone difference, matched level): 3000 Hz ("edge" band) calibrated to match LUFS
        let bright_audio = synth_stereo_sine(3_000.0, 0.085, 1.5, rate);
        // Preset D (Hot transient preset near 0 dBTP that would clip if boosted to target)
        let mut transient_hot = synth_stereo_sine(300.0, 0.04, 1.5, rate);
        transient_hot[24_000] = 0.98; // -0.18 dBFS spike -> true peak > -1.0 dBTP ceiling!

        let p_ref = PresetCaptureInput::from_audio("0", Some("Clean Ref".into()), &ref_audio, 2, rate);
        let p_quiet = PresetCaptureInput::from_audio("1", Some("Quiet Mid".into()), &quiet_same_tone, 2, rate);
        let p_bright = PresetCaptureInput::from_audio("2", Some("Bright Lead".into()), &bright_audio, 2, rate);
        let p_hot = PresetCaptureInput::from_audio("3", Some("Spiky Clean".into()), &transient_hot, 2, rate);

        // 1. Verify suggest_levels delta, spread, and true-peak ceiling protection.
        let cfg = LevelConfig::default(); // target -18.0 LUFS, ceiling -1.0 dBTP, range -60..+12 dB
        let suggestions = suggest_levels(&[p_ref.clone(), p_quiet.clone(), p_hot.clone()], &cfg);
        assert_eq!(suggestions.presets.len(), 3);
        assert!(suggestions.spread_lu.expect("spread") > 10.0);

        // Quiet preset wants ~ +12 dB boost and gets clamped/suggested cleanly.
        let sug_quiet = &suggestions.presets[1];
        assert!(sug_quiet.raw_delta_db.expect("raw delta") > 10.0);
        assert!(sug_quiet.suggested_gain_db.expect("suggested") <= GAIN_MAX_DB);

        // Spiky preset already exceeds -1.0 dBTP ceiling, so suggested gain must back off (< 0 dB)
        // despite its integrated LUFS being well below -18 LUFS!
        let sug_hot = &suggestions.presets[2];
        assert!(sug_hot.over_ceiling);
        assert_eq!(sug_hot.limited_by, Some(LimitReason::TruePeak));
        assert!(
            sug_hot.suggested_gain_db.expect("backed off gain") < 0.0,
            "must attenuate spiky preset below -1.0 dBTP ceiling, got {:?}",
            sug_hot.suggested_gain_db
        );

        // 2. Verify compare_presets separates LEVEL vs TONE differences.
        let cmp = compare_presets(&p_ref, &[p_quiet, p_bright]);
        assert!(cmp.error.is_none());
        assert_eq!(cmp.presets.len(), 2);

        let cmp_quiet = &cmp.presets[0];
        assert_eq!(
            cmp_quiet.verdict.as_ref().map(|v| v.kind),
            Some(VerdictKind::Level)
        );
        assert!(cmp_quiet.level_delta_db.expect("delta") < -10.0);
        assert!(cmp_quiet.correction_to_match_ref_db.expect("corr") > 10.0);

        let cmp_bright = &cmp.presets[1];
        let bright_verdict = cmp_bright.verdict.as_ref().expect("verdict");
        assert!(
            matches!(bright_verdict.kind, VerdictKind::Tone | VerdictKind::Both),
            "expected Tone or Both for 300 Hz vs 3 kHz, got {:?}",
            bright_verdict
        );
        assert!(bright_verdict.moved_bands.contains(&"mid".to_string()));
        assert!(bright_verdict.moved_bands.contains(&"edge".to_string()));
    }
}
