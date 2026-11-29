use std::fs::{self, File};
use std::io::{BufReader, BufWriter, Read, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, mpsc};
use std::thread::{self, JoinHandle};
use std::time::Duration;

use cpal::traits::{DeviceTrait, StreamTrait};
use cpal::{SampleFormat, StreamConfig};
use serde::{Deserialize, Serialize};

use crate::devices::{find_input_cpal_device, find_output_cpal_device, validate_channels};
use crate::loudness::{AnalysisOptions, AudioBuffer, analyze_loudness, trim_silence_default};
use crate::{
    AudioError, DEFAULT_DI_CHANNELS, DEFAULT_MEASURE_CHANNELS, DEFAULT_REAMP_CHANNELS,
    QC_SAMPLE_RATE, Result,
};

/// Absolute upper bound on a single capture window (60 seconds).
///
/// Even if a caller requests a larger `max_seconds` (or `+inf`), the ring buffer
/// clamps to this ceiling so memory usage is strictly bounded (~11.5 MB mono / ~23 MB stereo).
pub const HARD_MAX_CAPTURE_SECONDS: f32 = 60.0;

/// Maximum channel count accepted by bounded capture buffers (Quad Cortex has 8 USB channels).
pub const HARD_MAX_CHANNELS: u16 = 8;

/// Hard ceiling on total `f32` samples any `BoundedAudioRing` may ever allocate
/// (`60s * 48_000 Hz * 8 channels` = 23,040,000 samples).
pub const HARD_MAX_RING_SAMPLES: usize =
    (HARD_MAX_CAPTURE_SECONDS as usize) * (QC_SAMPLE_RATE as usize) * (HARD_MAX_CHANNELS as usize);

/// Default number of UI waveform envelope buckets returned by `status()` / `stop()`.
pub const DEFAULT_ENVELOPE_BUCKETS: usize = 240;

/// Fixed capacity of the internal per-block peak tracker (never grows on the audio thread).
const MAX_PEAK_LOG_LEN: usize = 4096;

/// Returns `~/.qc-mcp/reference_di.wav` (or `/tmp/reference_di.wav` if `$HOME` is unset).
pub fn default_sample_path() -> PathBuf {
    if let Ok(home) = std::env::var("HOME")
        && !home.is_empty()
    {
        return PathBuf::from(home).join(".qc-mcp").join("reference_di.wav");
    }
    PathBuf::from("/tmp/reference_di.wav")
}

/// Lifecycle state of the looper-style audio capture engine.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CaptureState {
    Idle,
    Armed,
    Recording,
    Done,
}

/// Configuration for arming a bounded threshold-triggered audio capture.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ArmConfig {
    /// Trigger / silence gate threshold in dBFS (default `-40.0`).
    pub threshold_dbfs: f32,
    /// Maximum capture duration in seconds (default `30.0`, hard-capped at `60.0`).
    pub max_seconds: f32,
    /// Consecutive silence duration in seconds that auto-stops recording (default `1.5`).
    pub silence_seconds: f32,
    /// 1-based host input channels to record (default `[1, 2]` = Quad Cortex dry DI).
    pub channels: Vec<u16>,
    /// Case-insensitive substring matching the audio device name (`None` => `"Quad Cortex"`).
    pub device_hint: Option<String>,
}

impl Default for ArmConfig {
    fn default() -> Self {
        Self {
            threshold_dbfs: -40.0,
            max_seconds: 30.0,
            silence_seconds: 1.5,
            channels: DEFAULT_DI_CHANNELS.to_vec(),
            device_hint: None,
        }
    }
}

/// Live status snapshot of the capture engine.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CaptureStatus {
    pub state: CaptureState,
    pub seconds_recorded: f64,
    pub frames_recorded: usize,
    pub capacity_frames: usize,
    pub input_dbfs: Option<f64>,
    pub threshold_dbfs: f32,
    pub max_seconds: f32,
    pub silence_seconds: f32,
    pub error: Option<String>,
    pub peaks: Vec<f32>,
}

/// Finalized capture output returned by `stop()`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CaptureResult {
    pub state: CaptureState,
    pub samples: Vec<f32>,
    pub channels: u16,
    pub sample_rate: u32,
    pub path: Option<PathBuf>,
    pub peaks: Vec<f32>,
    pub duration_s: f64,
    pub trimmed_lead_s: f64,
    pub trimmed_tail_s: f64,
    pub peak_dbfs: Option<f64>,
    pub lufs: Option<f64>,
    pub true_peak_dbtp: Option<f64>,
}

/// Result returned when discarding an active or completed take.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DiscardResult {
    pub state: CaptureState,
}

/// Pre-allocated, strictly bounded interleaved audio ring buffer.
///
/// Once constructed, `BoundedAudioRing` **never** performs heap allocations on push:
/// writing past `capacity_frames` wraps around and overwrites the oldest frames,
/// guaranteeing `len_frames() <= capacity_frames()` and constant memory footprint.
#[derive(Debug, Clone)]
pub struct BoundedAudioRing {
    storage: Vec<f32>,
    channels: usize,
    capacity_frames: usize,
    write_frame: usize,
    len_frames: usize,
    total_frames_pushed: u64,
}

impl BoundedAudioRing {
    /// Allocate a fixed-size interleaved `f32` ring buffer.
    ///
    /// Both `channels` and total sample count are clamped to hard safety limits
    /// (`HARD_MAX_CHANNELS` and `HARD_MAX_RING_SAMPLES`) so unbounded allocation is impossible.
    pub fn new(requested_frames: usize, channels: u16) -> Self {
        let ch = (channels.clamp(1, HARD_MAX_CHANNELS)) as usize;
        let max_frames_for_ch = HARD_MAX_RING_SAMPLES / ch;
        let cap_frames = requested_frames.clamp(1, max_frames_for_ch);
        let total_samples = cap_frames * ch;
        Self {
            storage: vec![0.0; total_samples],
            channels: ch,
            capacity_frames: cap_frames,
            write_frame: 0,
            len_frames: 0,
            total_frames_pushed: 0,
        }
    }

    pub fn channels(&self) -> u16 {
        self.channels as u16
    }

    pub fn capacity_frames(&self) -> usize {
        self.capacity_frames
    }

    pub fn len_frames(&self) -> usize {
        self.len_frames
    }

    pub fn is_empty(&self) -> bool {
        self.len_frames == 0
    }

    pub fn is_full(&self) -> bool {
        self.len_frames == self.capacity_frames
    }

    /// Total `f32` backing slice capacity; invariant after `new()`.
    pub fn allocated_samples(&self) -> usize {
        self.storage.capacity()
    }

    /// Total frames ever pushed (including overwritten frames when wrapping).
    pub fn total_frames_pushed(&self) -> u64 {
        self.total_frames_pushed
    }

    /// Reset read/write pointers to empty without deallocating or reallocating.
    pub fn clear(&mut self) {
        self.write_frame = 0;
        self.len_frames = 0;
        self.total_frames_pushed = 0;
    }

    /// Push interleaved samples (`frames * channels`), overwriting oldest frames on wrap.
    ///
    /// Trailing partial frames (`interleaved.len() % channels != 0`) are ignored.
    /// Performs **zero heap allocations**.
    pub fn push_interleaved(&mut self, interleaved: &[f32]) -> usize {
        let incoming_frames = interleaved.len() / self.channels;
        if incoming_frames == 0 {
            return 0;
        }

        // If the caller hands us more frames in one call than the entire ring holds,
        // only the last `capacity_frames` would survive anyway.
        let (src, frames_to_write) = if incoming_frames > self.capacity_frames {
            let skip_frames = incoming_frames - self.capacity_frames;
            (
                &interleaved[skip_frames * self.channels..incoming_frames * self.channels],
                self.capacity_frames,
            )
        } else {
            (&interleaved[..incoming_frames * self.channels], incoming_frames)
        };

        let first_frames = frames_to_write.min(self.capacity_frames - self.write_frame);
        let first_samples = first_frames * self.channels;
        let dst_start = self.write_frame * self.channels;
        self.storage[dst_start..dst_start + first_samples].copy_from_slice(&src[..first_samples]);

        let remaining_frames = frames_to_write - first_frames;
        if remaining_frames > 0 {
            let rem_samples = remaining_frames * self.channels;
            self.storage[..rem_samples]
                .copy_from_slice(&src[first_samples..first_samples + rem_samples]);
            self.write_frame = remaining_frames;
        } else {
            self.write_frame += first_frames;
            if self.write_frame == self.capacity_frames {
                self.write_frame = 0;
            }
        }

        self.len_frames = (self.len_frames + incoming_frames).min(self.capacity_frames);
        self.total_frames_pushed = self.total_frames_pushed.saturating_add(incoming_frames as u64);
        frames_to_write
    }

    /// Append up to the remaining free space without wrapping, returning frames written.
    ///
    /// Used during one-shot recording so a take stops cleanly at `capacity_frames`.
    /// Performs **zero heap allocations**.
    pub fn push_until_full(&mut self, interleaved: &[f32]) -> usize {
        let free_frames = self.capacity_frames.saturating_sub(self.len_frames);
        let incoming_frames = (interleaved.len() / self.channels).min(free_frames);
        if incoming_frames == 0 {
            return 0;
        }
        self.push_interleaved(&interleaved[..incoming_frames * self.channels])
    }

    /// Materialize the currently buffered frames in chronological order (oldest -> newest).
    pub fn to_vec(&self) -> Vec<f32> {
        if self.len_frames == 0 {
            return Vec::new();
        }
        let mut out = Vec::with_capacity(self.len_frames * self.channels);
        if self.len_frames < self.capacity_frames || self.write_frame == 0 {
            out.extend_from_slice(&self.storage[..self.len_frames * self.channels]);
        } else {
            let oldest_idx = self.write_frame * self.channels;
            out.extend_from_slice(&self.storage[oldest_idx..]);
            out.extend_from_slice(&self.storage[..oldest_idx]);
        }
        out
    }
}

/// Pre-allocated bounded peak accumulator for UI waveform envelopes.
///
/// When `len == MAX_PEAK_LOG_LEN`, adjacent pairs are coalesced in-place (`max(a, b)`)
/// and `stride` doubles, keeping memory strictly O(1) with zero allocations.
#[derive(Debug, Clone)]
struct BoundedPeakLog {
    buf: Vec<f32>,
    len: usize,
    stride: usize,
    pending_max: f32,
    pending_count: usize,
}

impl BoundedPeakLog {
    fn new() -> Self {
        Self {
            buf: vec![0.0; MAX_PEAK_LOG_LEN],
            len: 0,
            stride: 1,
            pending_max: 0.0,
            pending_count: 0,
        }
    }

    fn clear(&mut self) {
        self.len = 0;
        self.stride = 1;
        self.pending_max = 0.0;
        self.pending_count = 0;
    }

    fn push(&mut self, peak: f32) {
        self.pending_max = self.pending_max.max(peak);
        self.pending_count += 1;
        if self.pending_count < self.stride {
            return;
        }

        if self.len == self.buf.len() {
            let half = self.len / 2;
            for i in 0..half {
                self.buf[i] = self.buf[2 * i].max(self.buf[2 * i + 1]);
            }
            self.len = half;
            self.stride = self.stride.saturating_mul(2);
        }

        self.buf[self.len] = self.pending_max;
        self.len += 1;
        self.pending_max = 0.0;
        self.pending_count = 0;
    }

    fn downsample(&self, buckets: usize) -> Vec<f32> {
        let total = self.len + usize::from(self.pending_count > 0);
        if total == 0 || buckets == 0 {
            return Vec::new();
        }

        let get_val = |idx: usize| -> f32 {
            if idx < self.len {
                self.buf[idx]
            } else {
                self.pending_max
            }
        };

        if total <= buckets {
            return (0..total)
                .map(|i| round4(get_val(i)))
                .collect();
        }

        let step = total as f64 / buckets as f64;
        let mut out = Vec::with_capacity(buckets);
        for i in 0..buckets {
            let lo = (i as f64 * step) as usize;
            let hi = (((i + 1) as f64 * step) as usize).max(lo + 1).min(total);
            let mut max_v = 0.0f32;
            for idx in lo..hi {
                max_v = max_v.max(get_val(idx));
            }
            out.push(round4(max_v));
        }
        out
    }
}

fn round4(v: f32) -> f32 {
    (v * 10_000.0).round() / 10_000.0
}

fn round2_f64(v: f64) -> f64 {
    (v * 100.0).round() / 100.0
}

fn round1_f64(v: f64) -> f64 {
    (v * 10.0).round() / 10.0
}

/// Deterministic, allocation-free capture state machine backing `Sampler`.
///
/// Exposed publicly so callers and unit tests can drive the exact threshold,
/// silence auto-stop, and hard-cap logic offline without opening CoreAudio hardware.
#[derive(Debug)]
pub struct CaptureCore {
    state: CaptureState,
    sample_rate: u32,
    threshold_dbfs: f32,
    threshold_linear: f32,
    max_seconds: f32,
    silence_seconds: f32,
    silence_frames_limit: usize,
    silent_run_frames: usize,
    input_peak: f32,
    armed_peak: f32,
    ring: BoundedAudioRing,
    peaks: BoundedPeakLog,
    error: Option<String>,
}

impl CaptureCore {
    pub fn new() -> Self {
        Self {
            state: CaptureState::Idle,
            sample_rate: QC_SAMPLE_RATE,
            threshold_dbfs: -40.0,
            threshold_linear: 0.01,
            max_seconds: 30.0,
            silence_seconds: 1.5,
            silence_frames_limit: (1.5 * QC_SAMPLE_RATE as f32) as usize,
            silent_run_frames: 0,
            input_peak: 0.0,
            armed_peak: 0.0,
            ring: BoundedAudioRing::new(QC_SAMPLE_RATE as usize, 2),
            peaks: BoundedPeakLog::new(),
            error: None,
        }
    }

    /// Arm the state machine and pre-allocate the bounded sample ring buffer.
    pub fn arm_buffer(
        &mut self,
        sample_rate: u32,
        channels: u16,
        threshold_dbfs: f32,
        max_seconds: f32,
        silence_seconds: f32,
    ) {
        let rate = sample_rate.max(8_000);
        let clamped_max_s = if max_seconds.is_finite() {
            max_seconds.clamp(0.1, HARD_MAX_CAPTURE_SECONDS)
        } else {
            HARD_MAX_CAPTURE_SECONDS
        };
        let clamped_silence_s = if silence_seconds.is_finite() {
            silence_seconds.clamp(0.05, clamped_max_s)
        } else {
            1.5_f32.min(clamped_max_s)
        };
        let max_frames = ((clamped_max_s as f64 * rate as f64).round() as usize).max(1);
        let silence_frames = ((clamped_silence_s as f64 * rate as f64).round() as usize).max(1);

        self.sample_rate = rate;
        self.threshold_dbfs = threshold_dbfs;
        self.threshold_linear = 10.0_f32.powf(threshold_dbfs / 20.0);
        self.max_seconds = clamped_max_s;
        self.silence_seconds = clamped_silence_s;
        self.silence_frames_limit = silence_frames;
        self.silent_run_frames = 0;
        self.input_peak = 0.0;
        self.armed_peak = 0.0;
        self.ring = BoundedAudioRing::new(max_frames, channels);
        self.peaks.clear();
        self.error = None;
        self.state = CaptureState::Armed;
    }

    pub fn state(&self) -> CaptureState {
        self.state
    }

    pub fn ring(&self) -> &BoundedAudioRing {
        &self.ring
    }

    /// Feed interleaved `f32` samples (`frames * channels`) from the audio callback.
    ///
    /// Performs **zero heap allocations**. Returns `true` when recording has auto-stopped
    /// (`CaptureState::Done`) due to silence or reaching the bounded buffer cap.
    pub fn ingest_interleaved(&mut self, interleaved: &[f32]) -> bool {
        let ch = self.ring.channels() as usize;
        let frames = interleaved.len() / ch;
        if frames == 0 {
            return self.state == CaptureState::Done;
        }

        let mut block_peak = 0.0f32;
        for &s in &interleaved[..frames * ch] {
            let a = s.abs();
            if a > block_peak {
                block_peak = a;
            }
        }
        self.input_peak = block_peak;

        match self.state {
            CaptureState::Idle | CaptureState::Done => self.state == CaptureState::Done,
            CaptureState::Armed => {
                if block_peak > self.threshold_linear {
                    self.state = CaptureState::Recording;
                    let written = self.ring.push_until_full(&interleaved[..frames * ch]);
                    self.peaks.push(block_peak);
                    self.armed_peak = self.armed_peak.max(block_peak);
                    self.silent_run_frames = 0;
                    if self.ring.is_full() || written < frames {
                        self.state = CaptureState::Done;
                        return true;
                    }
                }
                false
            }
            CaptureState::Recording => {
                let written = self.ring.push_until_full(&interleaved[..frames * ch]);
                if written > 0 {
                    self.peaks.push(block_peak);
                }
                self.armed_peak = self.armed_peak.max(block_peak);
                if block_peak > self.threshold_linear {
                    self.silent_run_frames = 0;
                } else {
                    self.silent_run_frames = self.silent_run_frames.saturating_add(written);
                }

                if self.silent_run_frames >= self.silence_frames_limit || self.ring.is_full() {
                    self.state = CaptureState::Done;
                    return true;
                }
                false
            }
        }
    }

    /// Record an asynchronous stream error reported by `cpal`.
    pub fn record_stream_error(&mut self, msg: String) {
        self.error = Some(msg);
        if self.state == CaptureState::Armed || self.state == CaptureState::Recording {
            self.state = if self.ring.is_empty() {
                CaptureState::Idle
            } else {
                CaptureState::Done
            };
        }
    }

    /// Snapshot current capture status and downsampled waveform envelope.
    pub fn status(&self) -> CaptureStatus {
        let secs = self.ring.len_frames() as f64 / f64::from(self.sample_rate.max(1));
        let input_dbfs = if self.input_peak > 0.0 && self.input_peak.is_finite() {
            Some(round1_f64(20.0 * f64::from(self.input_peak).log10()))
        } else {
            None
        };
        CaptureStatus {
            state: self.state,
            seconds_recorded: round2_f64(secs),
            frames_recorded: self.ring.len_frames(),
            capacity_frames: self.ring.capacity_frames(),
            input_dbfs,
            threshold_dbfs: self.threshold_dbfs,
            max_seconds: self.max_seconds,
            silence_seconds: self.silence_seconds,
            error: self.error.clone(),
            peaks: self.peaks.downsample(DEFAULT_ENVELOPE_BUCKETS),
        }
    }

    /// Finalize the take, optionally trimming leading/trailing silence and saving a 24-bit WAV.
    pub fn finalize(&mut self, save_path: Option<&Path>, trim: bool) -> Result<CaptureResult> {
        if self.ring.is_empty() {
            self.state = CaptureState::Idle;
            let err = AudioError::NothingRecorded {
                threshold_dbfs: self.threshold_dbfs,
            };
            self.error = Some(err.to_string());
            return Err(err);
        }

        let raw_samples = self.ring.to_vec();
        let channels = self.ring.channels();
        let sample_rate = self.sample_rate;

        let (final_samples, lead_s, tail_s) = if trim {
            let trimmed = trim_silence_default(&raw_samples, channels, sample_rate);
            (
                trimmed.samples,
                trimmed.trimmed_lead_s,
                trimmed.trimmed_tail_s,
            )
        } else {
            (raw_samples, 0.0, 0.0)
        };

        self.state = CaptureState::Done;

        let saved_path = if let Some(p) = save_path {
            save_wav_pcm24(p, &final_samples, channels, sample_rate)?;
            Some(p.to_path_buf())
        } else {
            None
        };

        let opts = AnalysisOptions {
            trim_silence: false,
            compute_spectrum: false,
        };
        let report = analyze_loudness(&final_samples, channels, sample_rate, &opts);
        let duration_s =
            ((final_samples.len() / channels as usize) as f64 / f64::from(sample_rate) * 1000.0)
                .round()
                / 1000.0;

        Ok(CaptureResult {
            state: CaptureState::Done,
            samples: final_samples,
            channels,
            sample_rate,
            path: saved_path,
            peaks: self.peaks.downsample(DEFAULT_ENVELOPE_BUCKETS),
            duration_s,
            trimmed_lead_s: (lead_s * 1000.0).round() / 1000.0,
            trimmed_tail_s: (tail_s * 1000.0).round() / 1000.0,
            peak_dbfs: report.sample_peak_dbfs,
            lufs: report.lufs_integrated,
            true_peak_dbtp: report.true_peak_dbtp,
        })
    }

    /// Discard any buffered audio and return to `CaptureState::Idle`.
    pub fn discard(&mut self) -> DiscardResult {
        self.ring.clear();
        self.peaks.clear();
        self.silent_run_frames = 0;
        self.input_peak = 0.0;
        self.armed_peak = 0.0;
        self.error = None;
        self.state = CaptureState::Idle;
        DiscardResult {
            state: CaptureState::Idle,
        }
    }
}

impl Default for CaptureCore {
    fn default() -> Self {
        Self::new()
    }
}

struct StreamWorkerHandle {
    stop_flag: Arc<AtomicBool>,
    wake_tx: mpsc::SyncSender<()>,
    join: JoinHandle<()>,
}

impl StreamWorkerHandle {
    fn stop_and_join(self) {
        self.stop_flag.store(true, Ordering::SeqCst);
        let _ = self.wake_tx.try_send(());
        let _ = self.join.join();
    }
}

/// Thread-safe (`Send + Sync`) bounded `cpal` audio capture controller ("looper sampler").
///
/// Because `cpal::Stream` is `!Send` on CoreAudio/macOS, `Sampler` owns the native stream
/// on a dedicated background thread while sharing the pre-allocated `CaptureCore` cleanly.
pub struct Sampler {
    core: Arc<Mutex<CaptureCore>>,
    worker: Mutex<Option<StreamWorkerHandle>>,
}

impl Sampler {
    pub fn new() -> Self {
        Self {
            core: Arc::new(Mutex::new(CaptureCore::new())),
            worker: Mutex::new(None),
        }
    }

    /// Arm input capture on the target audio device (defaults to Quad Cortex dry DI channels 1/2).
    ///
    /// If already `Armed` or `Recording`, returns the current `CaptureStatus` idempotently.
    pub fn arm(&self, config: ArmConfig) -> Result<CaptureStatus> {
        {
            let guard = self.core.lock().unwrap_or_else(|e| e.into_inner());
            if matches!(guard.state(), CaptureState::Armed | CaptureState::Recording) {
                return Ok(guard.status());
            }
        }

        self.stop_worker_if_running();

        if config.channels.is_empty() || config.channels.len() > HARD_MAX_CHANNELS as usize {
            return Err(AudioError::InvalidChannel(format!(
                "capture expects 1..={} channels, got {}",
                HARD_MAX_CHANNELS,
                config.channels.len()
            )));
        }

        let (device, dev_info) = find_input_cpal_device(config.device_hint.as_deref())?;
        validate_channels(&dev_info, Some(&config.channels), None)?;

        let (stream_cfg, sample_format) = select_input_stream_config(&device, dev_info.inputs)?;
        let device_channels = stream_cfg.channels as usize;

        let mut channel_indices = [0usize; HARD_MAX_CHANNELS as usize];
        let num_selected = config.channels.len();
        for (slot, &ch_1based) in config.channels.iter().enumerate() {
            let idx = (ch_1based - 1) as usize;
            if idx >= device_channels {
                return Err(AudioError::InvalidChannel(format!(
                    "stream opened with {} channel(s), cannot read 1-based channel {}",
                    device_channels, ch_1based
                )));
            }
            channel_indices[slot] = idx;
        }

        {
            let mut guard = self.core.lock().unwrap_or_else(|e| e.into_inner());
            guard.arm_buffer(
                stream_cfg.sample_rate.0,
                num_selected as u16,
                config.threshold_dbfs,
                config.max_seconds,
                config.silence_seconds,
            );
        }

        let stop_flag = Arc::new(AtomicBool::new(false));
        let stop_flag_cb = Arc::clone(&stop_flag);
        let stop_flag_thread = Arc::clone(&stop_flag);
        let (wake_tx, wake_rx) = mpsc::sync_channel::<()>(1);
        let wake_tx_cb = wake_tx.clone();
        let (ready_tx, ready_rx) = mpsc::sync_channel::<Result<()>>(1);
        let core_cb = Arc::clone(&self.core);

        let join = thread::Builder::new()
            .name("qc-audio-capture".to_string())
            .spawn(move || {
                let build_res = build_capture_input_stream(
                    &device,
                    &stream_cfg,
                    sample_format,
                    device_channels,
                    channel_indices,
                    num_selected,
                    core_cb,
                    stop_flag_cb,
                    wake_tx_cb,
                );

                let stream = match build_res {
                    Ok(s) => s,
                    Err(e) => {
                        let _ = ready_tx.send(Err(e));
                        return;
                    }
                };

                if let Err(e) = stream.play() {
                    let _ = ready_tx.send(Err(AudioError::from(e)));
                    return;
                }

                let _ = ready_tx.send(Ok(()));

                while !stop_flag_thread.load(Ordering::SeqCst) {
                    let _ = wake_rx.recv_timeout(Duration::from_millis(50));
                }

                let _ = stream.pause();
                drop(stream);
            })
            .map_err(AudioError::Io)?;

        match ready_rx.recv() {
            Ok(Ok(())) => {
                let mut worker_slot = self.worker.lock().unwrap_or_else(|e| e.into_inner());
                *worker_slot = Some(StreamWorkerHandle {
                    stop_flag,
                    wake_tx,
                    join,
                });
                let guard = self.core.lock().unwrap_or_else(|e| e.into_inner());
                Ok(guard.status())
            }
            Ok(Err(err)) => {
                let _ = join.join();
                let mut guard = self.core.lock().unwrap_or_else(|e| e.into_inner());
                guard.discard();
                Err(err)
            }
            Err(_) => {
                let _ = join.join();
                Err(AudioError::Io(std::io::Error::other(
                    "capture stream thread exited unexpectedly",
                )))
            }
        }
    }

    /// Poll the current capture status (`state`, `seconds_recorded`, `input_dbfs`, `peaks`).
    pub fn status(&self) -> CaptureStatus {
        let done = {
            let guard = self.core.lock().unwrap_or_else(|e| e.into_inner());
            guard.state() == CaptureState::Done
        };
        if done {
            self.stop_worker_if_running();
        }
        let guard = self.core.lock().unwrap_or_else(|e| e.into_inner());
        guard.status()
    }

    /// Stop recording, optionally trim leading/trailing silence, save WAV if `save_path` is given,
    /// and analyze loudness (LUFS + true peak).
    pub fn stop(&self, save_path: Option<&Path>, trim: bool) -> Result<CaptureResult> {
        self.stop_worker_if_running();
        let mut guard = self.core.lock().unwrap_or_else(|e| e.into_inner());
        guard.finalize(save_path, trim)
    }

    /// Stop recording, save to `path` (or `~/.qc-mcp/reference_di.wav` when `None`), and trim silence.
    pub fn stop_and_save(&self, path: Option<&Path>) -> Result<CaptureResult> {
        let default_path;
        let target = match path {
            Some(p) => p,
            None => {
                default_path = default_sample_path();
                &default_path
            }
        };
        self.stop(Some(target), true)
    }

    /// Abort capture, discard buffered samples, and reset to `CaptureState::Idle`.
    pub fn discard(&self) -> DiscardResult {
        self.stop_worker_if_running();
        let mut guard = self.core.lock().unwrap_or_else(|e| e.into_inner());
        guard.discard()
    }

    fn stop_worker_if_running(&self) {
        let handle = {
            let mut slot = self.worker.lock().unwrap_or_else(|e| e.into_inner());
            slot.take()
        };
        if let Some(h) = handle {
            h.stop_and_join();
        }
    }
}

impl Default for Sampler {
    fn default() -> Self {
        Self::new()
    }
}

impl Drop for Sampler {
    fn drop(&mut self) {
        self.stop_worker_if_running();
    }
}

// Compile-time proof that `Sampler` is `Send + Sync` for async MCP server state (`tokio`/`rmcp`).
const _: fn() = || {
    fn assert_send_sync<T: Send + Sync>() {}
    assert_send_sync::<Sampler>();
};

fn select_input_stream_config(
    device: &cpal::Device,
    fallback_channels: u16,
) -> Result<(StreamConfig, SampleFormat)> {
    if let Ok(configs) = device.supported_input_configs() {
        for range in configs {
            if range.min_sample_rate().0 <= QC_SAMPLE_RATE
                && QC_SAMPLE_RATE <= range.max_sample_rate().0
            {
                let fmt = range.sample_format();
                let cfg = range
                    .with_sample_rate(cpal::SampleRate(QC_SAMPLE_RATE))
                    .config();
                return Ok((cfg, fmt));
            }
        }
    }

    let default_cfg = device.default_input_config()?;
    let fmt = default_cfg.sample_format();
    let mut cfg: StreamConfig = default_cfg.into();
    if cfg.channels == 0 {
        cfg.channels = fallback_channels.max(1);
    }
    Ok((cfg, fmt))
}

fn select_output_stream_config(
    device: &cpal::Device,
    fallback_channels: u16,
) -> Result<(StreamConfig, SampleFormat)> {
    if let Ok(configs) = device.supported_output_configs() {
        for range in configs {
            if range.min_sample_rate().0 <= QC_SAMPLE_RATE
                && QC_SAMPLE_RATE <= range.max_sample_rate().0
            {
                let fmt = range.sample_format();
                let cfg = range
                    .with_sample_rate(cpal::SampleRate(QC_SAMPLE_RATE))
                    .config();
                return Ok((cfg, fmt));
            }
        }
    }

    let default_cfg = device.default_output_config()?;
    let fmt = default_cfg.sample_format();
    let mut cfg: StreamConfig = default_cfg.into();
    if cfg.channels == 0 {
        cfg.channels = fallback_channels.max(1);
    }
    Ok((cfg, fmt))
}

#[allow(clippy::too_many_arguments)]
fn build_capture_input_stream(
    device: &cpal::Device,
    stream_cfg: &StreamConfig,
    sample_format: SampleFormat,
    device_channels: usize,
    channel_indices: [usize; HARD_MAX_CHANNELS as usize],
    num_selected: usize,
    core: Arc<Mutex<CaptureCore>>,
    stop_flag: Arc<AtomicBool>,
    wake_tx: mpsc::SyncSender<()>,
) -> Result<cpal::Stream> {
    let core_err = Arc::clone(&core);
    let stop_err = Arc::clone(&stop_flag);
    let wake_err = wake_tx.clone();

    let err_fn = move |err: cpal::StreamError| {
        tracing::error!("cpal input stream error: {err}");
        if let Ok(mut guard) = core_err.lock() {
            guard.record_stream_error(err.to_string());
        }
        stop_err.store(true, Ordering::SeqCst);
        let _ = wake_err.try_send(());
    };

    // Pre-allocated scratch buffer inside callback closure so channel extraction never allocates.
    let mut scratch = vec![0.0f32; 4096 * num_selected.max(1)];

    let mut process_f32_frames = move |raw_frames: &[f32]| {
        if stop_flag.load(Ordering::Relaxed) || device_channels == 0 {
            return;
        }
        let total_frames = raw_frames.len() / device_channels;
        if total_frames == 0 {
            return;
        }

        let chunk_cap_frames = scratch.len() / num_selected;
        let mut offset_frames = 0;
        while offset_frames < total_frames {
            let batch = (total_frames - offset_frames).min(chunk_cap_frames);
            for f in 0..batch {
                let base = (offset_frames + f) * device_channels;
                let dst = f * num_selected;
                for c in 0..num_selected {
                    scratch[dst + c] = raw_frames[base + channel_indices[c]];
                }
            }
            if let Ok(mut guard) = core.lock()
                && guard.ingest_interleaved(&scratch[..batch * num_selected])
            {
                stop_flag.store(true, Ordering::SeqCst);
                let _ = wake_tx.try_send(());
                break;
            }
            offset_frames += batch;
        }
    };

    let stream = match sample_format {
        SampleFormat::F32 => device.build_input_stream(
            stream_cfg,
            move |data: &[f32], _| process_f32_frames(data),
            err_fn,
            None,
        )?,
        SampleFormat::I16 => {
            let mut conv = vec![0.0f32; 4096 * device_channels.max(1)];
            device.build_input_stream(
                stream_cfg,
                move |data: &[i16], _| {
                    for chunk in data.chunks(conv.len()) {
                        for (dst, &s) in conv[..chunk.len()].iter_mut().zip(chunk.iter()) {
                            *dst = f32::from(s) / 32_768.0;
                        }
                        process_f32_frames(&conv[..chunk.len()]);
                    }
                },
                err_fn,
                None,
            )?
        }
        SampleFormat::I32 => {
            let mut conv = vec![0.0f32; 4096 * device_channels.max(1)];
            device.build_input_stream(
                stream_cfg,
                move |data: &[i32], _| {
                    for chunk in data.chunks(conv.len()) {
                        for (dst, &s) in conv[..chunk.len()].iter_mut().zip(chunk.iter()) {
                            *dst = (s as f64 / 2_147_483_648.0) as f32;
                        }
                        process_f32_frames(&conv[..chunk.len()]);
                    }
                },
                err_fn,
                None,
            )?
        }
        SampleFormat::U16 => {
            let mut conv = vec![0.0f32; 4096 * device_channels.max(1)];
            device.build_input_stream(
                stream_cfg,
                move |data: &[u16], _| {
                    for chunk in data.chunks(conv.len()) {
                        for (dst, &s) in conv[..chunk.len()].iter_mut().zip(chunk.iter()) {
                            *dst = (f32::from(s) - 32_768.0) / 32_768.0;
                        }
                        process_f32_frames(&conv[..chunk.len()]);
                    }
                },
                err_fn,
                None,
            )?
        }
        other => {
            return Err(AudioError::InvalidChannel(format!(
                "unsupported cpal sample format: {other:?}"
            )));
        }
    };

    Ok(stream)
}

/// Record a fixed-duration audio slice from the given 1-based input channels (default `[5, 6]`).
///
/// Uses a strictly bounded `BoundedAudioRing` capped at `HARD_MAX_CAPTURE_SECONDS`.
pub fn record_blocking(
    seconds: f32,
    channels: Option<&[u16]>,
    device_hint: Option<&str>,
) -> Result<AudioBuffer> {
    let chans = channels.unwrap_or(&DEFAULT_MEASURE_CHANNELS);
    let clamped_s = if seconds.is_finite() {
        seconds.clamp(0.1, HARD_MAX_CAPTURE_SECONDS)
    } else {
        HARD_MAX_CAPTURE_SECONDS
    };

    let (device, dev_info) = find_input_cpal_device(device_hint)?;
    validate_channels(&dev_info, Some(chans), None)?;
    let (stream_cfg, sample_format) = select_input_stream_config(&device, dev_info.inputs)?;
    let sample_rate = stream_cfg.sample_rate.0;
    let target_frames = ((clamped_s as f64 * f64::from(sample_rate)).round() as usize).max(1);

    let ring = Arc::new(Mutex::new(BoundedAudioRing::new(
        target_frames,
        chans.len() as u16,
    )));
    let ring_cb = Arc::clone(&ring);
    let done_flag = Arc::new(AtomicBool::new(false));
    let done_cb = Arc::clone(&done_flag);
    let (done_tx, done_rx) = mpsc::sync_channel::<Result<()>>(1);
    let done_err_tx = done_tx.clone();

    let dev_ch = stream_cfg.channels as usize;
    let selected: Vec<usize> = chans.iter().map(|&c| (c - 1) as usize).collect();
    let num_sel = selected.len();

    let err_fn = move |err: cpal::StreamError| {
        let _ = done_err_tx.try_send(Err(AudioError::Io(std::io::Error::other(err.to_string()))));
    };

    let mut scratch = vec![0.0f32; 4096 * num_sel.max(1)];
    let mut push_raw = move |raw: &[f32]| {
        if done_cb.load(Ordering::Relaxed) || dev_ch == 0 {
            return;
        }
        let frames = raw.len() / dev_ch;
        let cap = scratch.len() / num_sel;
        let mut off = 0;
        while off < frames {
            let batch = (frames - off).min(cap);
            for f in 0..batch {
                let base = (off + f) * dev_ch;
                let dst = f * num_sel;
                for (c, &idx) in selected.iter().enumerate() {
                    scratch[dst + c] = raw[base + idx];
                }
            }
            if let Ok(mut guard) = ring_cb.lock() {
                guard.push_until_full(&scratch[..batch * num_sel]);
                if guard.is_full() {
                    done_cb.store(true, Ordering::SeqCst);
                    let _ = done_tx.try_send(Ok(()));
                    break;
                }
            }
            off += batch;
        }
    };

    let stream = match sample_format {
        SampleFormat::F32 => device.build_input_stream(
            &stream_cfg,
            move |data: &[f32], _| push_raw(data),
            err_fn,
            None,
        )?,
        SampleFormat::I16 => {
            let mut conv = vec![0.0f32; 4096 * dev_ch.max(1)];
            device.build_input_stream(
                &stream_cfg,
                move |data: &[i16], _| {
                    for chunk in data.chunks(conv.len()) {
                        for (d, &s) in conv[..chunk.len()].iter_mut().zip(chunk.iter()) {
                            *d = f32::from(s) / 32_768.0;
                        }
                        push_raw(&conv[..chunk.len()]);
                    }
                },
                err_fn,
                None,
            )?
        }
        other => {
            return Err(AudioError::InvalidChannel(format!(
                "unsupported cpal sample format: {other:?}"
            )));
        }
    };

    stream.play()?;
    let timeout = Duration::from_secs_f32(clamped_s + 2.0);
    if let Ok(Err(e)) = done_rx.recv_timeout(timeout) {
        return Err(e);
    }
    let _ = stream.pause();
    drop(stream);

    let samples = ring.lock().unwrap_or_else(|e| e.into_inner()).to_vec();
    Ok(AudioBuffer {
        samples,
        channels: chans.len() as u16,
        sample_rate,
    })
}

/// Play a reference DI stimulus into Grid USB Input (`out_channels`, must be `>= 5`)
/// while simultaneously capturing processed audio from `in_channels` plus `tail_s`.
pub fn play_and_record(
    stimulus: &AudioBuffer,
    out_channels: Option<&[u16]>,
    in_channels: Option<&[u16]>,
    tail_s: f32,
    device_hint: Option<&str>,
) -> Result<AudioBuffer> {
    if stimulus.sample_rate != QC_SAMPLE_RATE {
        return Err(AudioError::InvalidSampleRate {
            got: stimulus.sample_rate,
            expected: QC_SAMPLE_RATE,
        });
    }

    let out_ch = out_channels.unwrap_or(&DEFAULT_REAMP_CHANNELS);
    let in_ch = in_channels.unwrap_or(&DEFAULT_MEASURE_CHANNELS);

    let (in_dev, in_info) = find_input_cpal_device(device_hint)?;
    let (out_dev, out_info) = find_output_cpal_device(device_hint)?;
    validate_channels(&in_info, Some(in_ch), None)?;
    validate_channels(&out_info, None, Some(out_ch))?;

    let (out_cfg, out_fmt) = select_output_stream_config(&out_dev, out_info.outputs)?;
    if out_cfg.sample_rate.0 != QC_SAMPLE_RATE {
        return Err(AudioError::InvalidSampleRate {
            got: out_cfg.sample_rate.0,
            expected: QC_SAMPLE_RATE,
        });
    }

    let stim_frames = stimulus.frames();
    let tail_frames = (tail_s.clamp(0.0, 10.0) * QC_SAMPLE_RATE as f32).round() as usize;
    let total_frames = (stim_frames + tail_frames).min(
        (HARD_MAX_CAPTURE_SECONDS as usize) * (QC_SAMPLE_RATE as usize),
    );
    let total_seconds = total_frames as f32 / QC_SAMPLE_RATE as f32;

    let out_dev_channels = out_cfg.channels as usize;
    let out_indices: Vec<usize> = out_ch.iter().map(|&c| (c - 1) as usize).collect();
    let stim_samples = Arc::new(stimulus.samples.clone());
    let stim_ch = stimulus.channels.max(1) as usize;
    let cursor_frame = Arc::new(Mutex::new(0usize));
    let cursor_cb = Arc::clone(&cursor_frame);

    let out_stream = match out_fmt {
        SampleFormat::F32 => out_dev.build_output_stream(
            &out_cfg,
            move |data: &mut [f32], _| {
                data.fill(0.0);
                if out_dev_channels == 0 {
                    return;
                }
                let frames = data.len() / out_dev_channels;
                if let Ok(mut cur) = cursor_cb.lock() {
                    for f in 0..frames {
                        let src_frame = *cur;
                        if src_frame < stim_frames {
                            for (pos, &dev_idx) in out_indices.iter().enumerate() {
                                let src_c = pos.min(stim_ch - 1);
                                data[f * out_dev_channels + dev_idx] =
                                    stim_samples[src_frame * stim_ch + src_c];
                            }
                        }
                        *cur = cur.saturating_add(1);
                    }
                }
            },
            |err| tracing::error!("cpal output stream error: {err}"),
            None,
        )?,
        other => {
            return Err(AudioError::InvalidChannel(format!(
                "unsupported cpal output sample format: {other:?}"
            )));
        }
    };

    // Start playback and capture together, guaranteeing output stops even if capture errors.
    let _ = in_dev;
    out_stream.play()?;
    let rec_res = record_blocking(total_seconds, Some(in_ch), device_hint);
    let _ = out_stream.pause();
    drop(out_stream);
    rec_res
}

/// Write interleaved `f32` samples (`-1.0..=1.0`) as a 24-bit PCM RIFF WAVE file.
pub fn save_wav_pcm24(
    path: &Path,
    samples: &[f32],
    channels: u16,
    sample_rate: u32,
) -> Result<()> {
    if channels == 0 {
        return Err(AudioError::WavFormat(
            "cannot write WAV with 0 channels".to_string(),
        ));
    }
    if let Some(parent) = path.parent()
        && !parent.as_os_str().is_empty()
    {
        fs::create_dir_all(parent)?;
    }

    let usable_samples = (samples.len() / channels as usize) * channels as usize;
    let data_bytes = u32::try_from(usable_samples.saturating_mul(3))
        .map_err(|_| AudioError::WavFormat("WAV payload exceeds 4 GiB RIFF limit".to_string()))?;
    let riff_size = 36u32.saturating_add(data_bytes);
    let block_align = channels.saturating_mul(3);
    let byte_rate = sample_rate.saturating_mul(u32::from(block_align));

    let file = File::create(path)?;
    let mut writer = BufWriter::new(file);

    writer.write_all(b"RIFF")?;
    writer.write_all(&riff_size.to_le_bytes())?;
    writer.write_all(b"WAVE")?;

    writer.write_all(b"fmt ")?;
    writer.write_all(&16u32.to_le_bytes())?;
    writer.write_all(&1u16.to_le_bytes())?; // PCM
    writer.write_all(&channels.to_le_bytes())?;
    writer.write_all(&sample_rate.to_le_bytes())?;
    writer.write_all(&byte_rate.to_le_bytes())?;
    writer.write_all(&block_align.to_le_bytes())?;
    writer.write_all(&24u16.to_le_bytes())?; // 24-bit

    writer.write_all(b"data")?;
    writer.write_all(&data_bytes.to_le_bytes())?;

    for &s in &samples[..usable_samples] {
        let clamped = if s.is_finite() {
            s.clamp(-1.0, 1.0)
        } else {
            0.0
        };
        let quantized = (f64::from(clamped) * 8_388_607.0).round() as i32;
        let bytes = quantized.to_le_bytes();
        writer.write_all(&bytes[..3])?;
    }

    writer.flush()?;
    Ok(())
}

/// Read a 16/24/32-bit PCM or 32-bit IEEE float RIFF WAVE file into an `AudioBuffer`.
///
/// Enforces `HARD_MAX_RING_SAMPLES` so loading untrusted/huge files cannot exhaust memory.
pub fn load_wav(path: &Path) -> Result<AudioBuffer> {
    let file = File::open(path)?;
    let mut reader = BufReader::new(file);

    let mut header = [0u8; 12];
    reader.read_exact(&mut header)?;
    if &header[0..4] != b"RIFF" || &header[8..12] != b"WAVE" {
        return Err(AudioError::WavFormat(
            "not a valid RIFF WAVE file".to_string(),
        ));
    }

    let mut fmt_tag: Option<u16> = None;
    let mut channels: u16 = 0;
    let mut sample_rate: u32 = 0;
    let mut bits_per_sample: u16 = 0;
    let mut samples_out: Option<Vec<f32>> = None;

    let mut chunk_hdr = [0u8; 8];
    while reader.read_exact(&mut chunk_hdr).is_ok() {
        let id = &chunk_hdr[0..4];
        let size = u32::from_le_bytes([chunk_hdr[4], chunk_hdr[5], chunk_hdr[6], chunk_hdr[7]])
            as usize;

        if id == b"fmt " {
            if size < 16 {
                return Err(AudioError::WavFormat("WAV fmt chunk too short".to_string()));
            }
            let mut fmt_buf = vec![0u8; size];
            reader.read_exact(&mut fmt_buf)?;
            let mut tag = u16::from_le_bytes([fmt_buf[0], fmt_buf[1]]);
            channels = u16::from_le_bytes([fmt_buf[2], fmt_buf[3]]);
            sample_rate =
                u32::from_le_bytes([fmt_buf[4], fmt_buf[5], fmt_buf[6], fmt_buf[7]]);
            bits_per_sample = u16::from_le_bytes([fmt_buf[14], fmt_buf[15]]);
            // WAVE_FORMAT_EXTENSIBLE (0xFFFE) stores actual format tag in SubFormat[0..2].
            if tag == 0xFFFE && size >= 40 {
                tag = u16::from_le_bytes([fmt_buf[24], fmt_buf[25]]);
            }
            fmt_tag = Some(tag);
            if size % 2 == 1 {
                let mut pad = [0u8; 1];
                let _ = reader.read_exact(&mut pad);
            }
        } else if id == b"data" {
            let tag = fmt_tag.ok_or_else(|| {
                AudioError::WavFormat("WAV data chunk appeared before fmt chunk".to_string())
            })?;
            let bytes_per_sample = (bits_per_sample / 8) as usize;
            if bytes_per_sample == 0 || channels == 0 {
                return Err(AudioError::WavFormat(
                    "invalid channel count or bit depth in WAV".to_string(),
                ));
            }
            let total_samples = (size / bytes_per_sample).min(HARD_MAX_RING_SAMPLES);
            let bytes_to_read = total_samples * bytes_per_sample;
            let mut raw = vec![0u8; bytes_to_read];
            reader.read_exact(&mut raw)?;

            let mut decoded = Vec::with_capacity(total_samples);
            match (tag, bits_per_sample) {
                (1, 16) => {
                    for &b in raw.as_chunks::<2>().0 {
                        let v = i16::from_le_bytes(b);
                        decoded.push(f32::from(v) / 32_768.0);
                    }
                }
                (1, 24) => {
                    for &b in raw.as_chunks::<3>().0 {
                        let sign_ext = if b[2] & 0x80 != 0 { 0xFF } else { 0x00 };
                        let v = i32::from_le_bytes([b[0], b[1], b[2], sign_ext]);
                        decoded.push((v as f64 / 8_388_608.0) as f32);
                    }
                }
                (1, 32) => {
                    for &b in raw.as_chunks::<4>().0 {
                        let v = i32::from_le_bytes(b);
                        decoded.push((v as f64 / 2_147_483_648.0) as f32);
                    }
                }
                (3, 32) => {
                    for &b in raw.as_chunks::<4>().0 {
                        decoded.push(f32::from_le_bytes(b));
                    }
                }
                _ => {
                    return Err(AudioError::WavFormat(format!(
                        "unsupported WAV format tag={tag}, bits={bits_per_sample}"
                    )));
                }
            }
            samples_out = Some(decoded);
            break;
        } else {
            let skip = size + (size % 2);
            let mut discard_buf = [0u8; 1024];
            let mut rem = skip;
            while rem > 0 {
                let n = rem.min(discard_buf.len());
                reader.read_exact(&mut discard_buf[..n])?;
                rem -= n;
            }
        }
    }

    let samples = samples_out
        .ok_or_else(|| AudioError::WavFormat("WAV file missing data chunk".to_string()))?;
    Ok(AudioBuffer {
        samples,
        channels,
        sample_rate,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bounded_audio_ring_never_grows_or_exceeds_cap_under_heavy_push() {
        let mut ring = BoundedAudioRing::new(512, 2);
        let initial_alloc = ring.allocated_samples();
        assert_eq!(initial_alloc, 1024);
        assert_eq!(ring.capacity_frames(), 512);

        // Push 200,000 stereo frames (~390x capacity) in varied block sizes.
        let mut frame_id = 0usize;
        for step in 0..2_000 {
            let block_frames = 37 + (step % 113);
            let mut block = Vec::with_capacity(block_frames * 2);
            for _ in 0..block_frames {
                block.push(frame_id as f32);
                block.push(-(frame_id as f32));
                frame_id += 1;
            }
            ring.push_interleaved(&block);
            assert!(ring.len_frames() <= 512);
            assert_eq!(ring.allocated_samples(), initial_alloc);
        }

        assert_eq!(ring.len_frames(), 512);
        assert_eq!(ring.total_frames_pushed(), frame_id as u64);

        // Verify exact chronological ordering of the surviving newest 512 frames.
        let out = ring.to_vec();
        assert_eq!(out.len(), 1024);
        let expected_first = frame_id - 512;
        for i in 0..512 {
            let expected = (expected_first + i) as f32;
            assert_eq!(out[2 * i], expected);
            assert_eq!(out[2 * i + 1], -expected);
        }
    }

    #[test]
    fn capture_core_triggers_on_threshold_and_auto_stops_on_silence() {
        let mut core = CaptureCore::new();
        core.arm_buffer(48_000, 1, -30.0, 5.0, 0.25); // thresh ~= 0.03162, silence = 12_000 frames
        assert_eq!(core.state(), CaptureState::Armed);

        // Feed quiet noise below -30 dBFS (amplitude 0.005 ~= -46 dBFS): stays Armed.
        let quiet = vec![0.005f32; 4_800];
        for _ in 0..5 {
            assert!(!core.ingest_interleaved(&quiet));
            assert_eq!(core.state(), CaptureState::Armed);
            assert_eq!(core.status().frames_recorded, 0);
        }

        // Feed 0.5 s of 1 kHz sine at -12 dBFS (amplitude 0.25): transitions to Recording.
        let mut tone = Vec::with_capacity(24_000);
        for n in 0..24_000 {
            let t = n as f32 / 48_000.0;
            tone.push(0.25 * (2.0 * std::f32::consts::PI * 1_000.0 * t).sin());
        }
        for chunk in tone.chunks(1_024) {
            assert!(!core.ingest_interleaved(chunk));
        }
        assert_eq!(core.state(), CaptureState::Recording);
        assert_eq!(core.status().frames_recorded, 24_000);

        // Feed silence in 4,000-frame blocks; after 3 blocks (12,000 frames = 0.25s), auto-stops!
        let silent_block = vec![0.0f32; 4_000];
        assert!(!core.ingest_interleaved(&silent_block));
        assert!(!core.ingest_interleaved(&silent_block));
        assert!(core.ingest_interleaved(&silent_block));
        assert_eq!(core.state(), CaptureState::Done);

        // Subsequent callbacks after Done must not append more frames.
        let recorded_at_done = core.status().frames_recorded;
        assert!(core.ingest_interleaved(&tone[..1_024]));
        assert_eq!(core.status().frames_recorded, recorded_at_done);

        // Finalize trims trailing silence and computes LUFS.
        let res = core.finalize(None, true).expect("finalize succeeds");
        assert_eq!(res.state, CaptureState::Done);
        assert!(res.trimmed_tail_s >= 0.24);
        assert!((res.duration_s - 0.5).abs() < 0.02);
        assert!(res.lufs.is_some());

        // Discard returns cleanly to Idle.
        let disc = core.discard();
        assert_eq!(disc.state, CaptureState::Idle);
        assert_eq!(core.status().frames_recorded, 0);
    }

    #[test]
    fn capture_core_enforces_hard_cap_and_max_duration() {
        let mut core = CaptureCore::new();
        // Requesting 9999s clamps to HARD_MAX_CAPTURE_SECONDS; here test 0.2s = 9,600 frames.
        core.arm_buffer(48_000, 2, -40.0, 0.2, 1.0);
        let alloc_before = core.ring().allocated_samples();
        assert_eq!(core.ring().capacity_frames(), 9_600);

        let loud_block = vec![0.5f32; 2_048 * 2]; // 2,048 stereo frames per callback
        let mut stopped = false;
        for _ in 0..20 {
            if core.ingest_interleaved(&loud_block) {
                stopped = true;
            }
        }
        assert!(stopped);
        assert_eq!(core.state(), CaptureState::Done);
        assert_eq!(core.status().frames_recorded, 9_600);
        assert_eq!(core.ring().allocated_samples(), alloc_before);

        // Also verify infinite / huge max_seconds clamps to HARD_MAX_CAPTURE_SECONDS.
        let mut capped = CaptureCore::new();
        capped.arm_buffer(48_000, 1, -40.0, f32::INFINITY, 1.5);
        assert_eq!(
            capped.ring().capacity_frames(),
            (HARD_MAX_CAPTURE_SECONDS as usize) * 48_000
        );
    }

    #[test]
    fn wav_pcm24_roundtrip_preserves_audio() {
        let path = std::env::temp_dir().join(format!(
            "qc_audio_test_{}_{}.wav",
            std::process::id(),
            48000
        ));
        let mut orig = Vec::with_capacity(4_800 * 2);
        for i in 0..4_800 {
            let t = i as f32 / 48_000.0;
            orig.push(0.5 * (2.0 * std::f32::consts::PI * 440.0 * t).sin());
            orig.push(-0.25 * (2.0 * std::f32::consts::PI * 880.0 * t).cos());
        }

        save_wav_pcm24(&path, &orig, 2, 48_000).expect("write 24-bit wav");
        let loaded = load_wav(&path).expect("read 24-bit wav");
        let _ = fs::remove_file(&path);

        assert_eq!(loaded.channels, 2);
        assert_eq!(loaded.sample_rate, 48_000);
        assert_eq!(loaded.samples.len(), orig.len());
        let max_err = orig
            .iter()
            .zip(loaded.samples.iter())
            .map(|(a, b)| (a - b).abs())
            .fold(0.0f32, f32::max);
        assert!(max_err < 1e-5, "24-bit quantization error too high: {max_err}");
    }
}
