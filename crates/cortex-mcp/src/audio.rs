//! Audio backend abstraction wrapping `qc-audio` (`Sampler`, CoreAudio `cpal`, and BS.1770 LUFS)
//! plus a deterministic `SyntheticAudioBackend` for hardware-free unit and integration tests.

use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};

use qc_audio::{
    ArmConfig, AudioBuffer, AudioDeviceInfo, AudioError, CaptureCore, CaptureResult, CaptureStatus,
    DeviceInventory, DiscardResult, QC_SAMPLE_RATE, Sampler, default_sample_path, device_inventory,
    load_wav, play_and_record, record_blocking, validate_channels,
};

/// Pluggable audio subsystem for `cortex-mcp` (`CpalAudioBackend` in production,
/// `SyntheticAudioBackend` in deterministic tests).
pub trait AudioBackend: Send + Sync {
    /// Enumerate host audio devices and detect the Quad Cortex interface.
    fn device_inventory(&self) -> qc_audio::Result<DeviceInventory>;

    /// Arm threshold-triggered dry DI reference riff capture.
    fn sample_arm(&self, config: ArmConfig) -> qc_audio::Result<CaptureStatus>;

    /// Poll the current reference capture status.
    fn sample_status(&self) -> CaptureStatus;

    /// Stop reference capture, optionally trimming silence and writing a 24-bit WAV.
    fn sample_stop(&self, save_path: Option<&Path>, trim: bool)
        -> qc_audio::Result<CaptureResult>;

    /// Discard any active or buffered capture and reset to `CaptureState::Idle`.
    fn sample_discard(&self) -> DiscardResult;

    /// Blocking multi-channel capture (`measure_loudness`).
    fn record_live(
        &self,
        seconds: f32,
        channels: &[u16],
        device_hint: Option<&str>,
    ) -> qc_audio::Result<AudioBuffer>;

    /// Load a dry DI stimulus WAV (`path` or `~/.qc-mcp/reference_di.wav`).
    fn load_stimulus(&self, path: Option<&Path>) -> qc_audio::Result<(PathBuf, AudioBuffer)>;

    /// Full-duplex USB reamp playback + post-grid capture (`measure_preset` / `compare` / `level`).
    fn play_and_record_reamp(
        &self,
        stimulus: &AudioBuffer,
        out_channels: &[u16],
        in_channels: &[u16],
        device_hint: Option<&str>,
    ) -> qc_audio::Result<AudioBuffer>;
}

/// Production CoreAudio / `cpal` backend backed by [`qc_audio::Sampler`].
pub struct CpalAudioBackend {
    sampler: Arc<Sampler>,
}

impl CpalAudioBackend {
    pub fn new() -> Self {
        Self {
            sampler: Arc::new(Sampler::new()),
        }
    }

    pub fn with_sampler(sampler: Arc<Sampler>) -> Self {
        Self { sampler }
    }

    pub fn sampler(&self) -> &Arc<Sampler> {
        &self.sampler
    }
}

impl Default for CpalAudioBackend {
    fn default() -> Self {
        Self::new()
    }
}

impl AudioBackend for CpalAudioBackend {
    fn device_inventory(&self) -> qc_audio::Result<DeviceInventory> {
        device_inventory()
    }

    fn sample_arm(&self, config: ArmConfig) -> qc_audio::Result<CaptureStatus> {
        self.sampler.arm(config)
    }

    fn sample_status(&self) -> CaptureStatus {
        self.sampler.status()
    }

    fn sample_stop(
        &self,
        save_path: Option<&Path>,
        trim: bool,
    ) -> qc_audio::Result<CaptureResult> {
        let fallback_path;
        let effective_path = match save_path {
            Some(p) => Some(p),
            None => {
                fallback_path = default_sample_path();
                Some(fallback_path.as_path())
            }
        };
        self.sampler.stop(effective_path, trim)
    }

    fn sample_discard(&self) -> DiscardResult {
        self.sampler.discard()
    }

    fn record_live(
        &self,
        seconds: f32,
        channels: &[u16],
        device_hint: Option<&str>,
    ) -> qc_audio::Result<AudioBuffer> {
        record_blocking(seconds, Some(channels), device_hint)
    }

    fn load_stimulus(&self, path: Option<&Path>) -> qc_audio::Result<(PathBuf, AudioBuffer)> {
        let resolved = path
            .map(Path::to_path_buf)
            .unwrap_or_else(default_sample_path);
        if !resolved.exists() {
            return Err(AudioError::Io(std::io::Error::new(
                std::io::ErrorKind::NotFound,
                format!(
                    "no reference sample at {} — record one first with cortex_audio(action=\"sample\", sample_action=\"arm\")",
                    resolved.display()
                ),
            )));
        }
        let buf = load_wav(&resolved)?;
        Ok((resolved, buf))
    }

    fn play_and_record_reamp(
        &self,
        stimulus: &AudioBuffer,
        out_channels: &[u16],
        in_channels: &[u16],
        device_hint: Option<&str>,
    ) -> qc_audio::Result<AudioBuffer> {
        play_and_record(
            stimulus,
            Some(out_channels),
            Some(in_channels),
            0.25,
            device_hint,
        )
    }
}

/// Callback type transforming a dry DI `AudioBuffer` into a simulated post-grid `AudioBuffer`.
pub type ReampTransform = dyn Fn(&AudioBuffer) -> qc_audio::Result<AudioBuffer> + Send + Sync;

/// Deterministic hardware-free `AudioBackend` for unit and integration tests.
///
/// Exercises the real [`qc_audio::Sampler`] (`discard()`), [`qc_audio::CaptureCore`] ring buffer,
/// channel safety validator (`validate_channels` refusing host outputs `1..=4`), and BS.1770 LUFS
/// DSP pipeline without requiring physical CoreAudio USB hardware.
pub struct SyntheticAudioBackend {
    sampler: Arc<Sampler>,
    core: Mutex<CaptureCore>,
    devices: Mutex<Vec<AudioDeviceInfo>>,
    stimulus: Mutex<Option<(PathBuf, AudioBuffer)>>,
    live_signal_dbfs: Mutex<Option<f64>>,
    reamp_fn: Mutex<Option<Arc<ReampTransform>>>,
    discard_calls: AtomicUsize,
}

impl SyntheticAudioBackend {
    /// Construct a `SyntheticAudioBackend` with a simulated 8-in / 8-out 48 kHz Quad Cortex USB interface.
    pub fn new() -> Self {
        let qc_dev = AudioDeviceInfo {
            index: 0,
            name: "Quad Cortex".to_string(),
            inputs: 8,
            outputs: 8,
            default_rate: QC_SAMPLE_RATE,
            supports_48khz: true,
            is_quad_cortex: true,
        };
        let stim_samples = Self::sine_stereo(1.2, 220.0, -18.0);
        let stim_buf = AudioBuffer::new(stim_samples, 2, QC_SAMPLE_RATE);

        Self {
            sampler: Arc::new(Sampler::new()),
            core: Mutex::new(CaptureCore::new()),
            devices: Mutex::new(vec![qc_dev]),
            stimulus: Mutex::new(Some((
                PathBuf::from("/tmp/synthetic_reference_di.wav"),
                stim_buf,
            ))),
            live_signal_dbfs: Mutex::new(Some(-16.0)),
            reamp_fn: Mutex::new(None),
            discard_calls: AtomicUsize::new(0),
        }
    }

    /// Generate an interleaved stereo 48 kHz sine wave at `peak_dbfs`.
    pub fn sine_stereo(duration_s: f64, freq_hz: f64, peak_dbfs: f64) -> Vec<f32> {
        let frames = (duration_s * f64::from(QC_SAMPLE_RATE)).round() as usize;
        let amp = if peak_dbfs <= -120.0 {
            0.0
        } else {
            10.0_f64.powf(peak_dbfs / 20.0)
        };
        let mut out = Vec::with_capacity(frames * 2);
        for n in 0..frames {
            let t = n as f64 / f64::from(QC_SAMPLE_RATE);
            let s = (amp * (2.0 * std::f64::consts::PI * freq_hz * t).sin()) as f32;
            out.push(s);
            out.push(s);
        }
        out
    }

    /// Configure the simulated device list (e.g. empty list to test unattached audio errors).
    pub fn set_devices(&self, devices: Vec<AudioDeviceInfo>) {
        *self.devices.lock().unwrap() = devices;
    }

    /// Configure the live measurement signal peak dBFS (`None` = digital silence).
    pub fn set_live_signal_dbfs(&self, peak_dbfs: Option<f64>) {
        *self.live_signal_dbfs.lock().unwrap() = peak_dbfs;
    }

    /// Feed synthetic interleaved audio frames into the armed `CaptureCore`.
    pub fn push_capture_samples(&self, interleaved: &[f32]) -> bool {
        self.core.lock().unwrap().ingest_interleaved(interleaved)
    }

    /// Install a custom reamp processor (e.g. reading live Gain block trim from `MockQcDevice`).
    pub fn set_reamp_fn<F>(&self, f: F)
    where
        F: Fn(&AudioBuffer) -> qc_audio::Result<AudioBuffer> + Send + Sync + 'static,
    {
        *self.reamp_fn.lock().unwrap() = Some(Arc::new(f));
    }

    /// Number of times `sample_discard()` was invoked (used to verify clean server shutdown).
    pub fn discard_count(&self) -> usize {
        self.discard_calls.load(Ordering::SeqCst)
    }
}

impl Default for SyntheticAudioBackend {
    fn default() -> Self {
        Self::new()
    }
}

impl AudioBackend for SyntheticAudioBackend {
    fn device_inventory(&self) -> qc_audio::Result<DeviceInventory> {
        let devs = self.devices.lock().unwrap().clone();
        let qc = devs.iter().find(|d| d.is_quad_cortex).cloned();
        Ok(DeviceInventory {
            devices: devs,
            quad_cortex: qc,
        })
    }

    fn sample_arm(&self, config: ArmConfig) -> qc_audio::Result<CaptureStatus> {
        let devs = self.devices.lock().unwrap().clone();
        let dev = qc_audio::select_device_by_hint(&devs, config.device_hint.as_deref())?;
        validate_channels(&dev, Some(&config.channels), None)?;

        let mut core = self.core.lock().unwrap();
        core.arm_buffer(
            QC_SAMPLE_RATE,
            config.channels.len() as u16,
            config.threshold_dbfs,
            config.max_seconds,
            config.silence_seconds,
        );
        Ok(core.status())
    }

    fn sample_status(&self) -> CaptureStatus {
        self.core.lock().unwrap().status()
    }

    fn sample_stop(
        &self,
        save_path: Option<&Path>,
        trim: bool,
    ) -> qc_audio::Result<CaptureResult> {
        let res = self.core.lock().unwrap().finalize(save_path, trim)?;
        let buf = AudioBuffer::new(res.samples.clone(), res.channels, res.sample_rate);
        let p = res
            .path
            .clone()
            .unwrap_or_else(|| PathBuf::from("/tmp/synthetic_reference_di.wav"));
        *self.stimulus.lock().unwrap() = Some((p, buf));
        Ok(res)
    }

    fn sample_discard(&self) -> DiscardResult {
        self.discard_calls.fetch_add(1, Ordering::SeqCst);
        let _ = self.sampler.discard();
        self.core.lock().unwrap().discard()
    }

    fn record_live(
        &self,
        seconds: f32,
        channels: &[u16],
        device_hint: Option<&str>,
    ) -> qc_audio::Result<AudioBuffer> {
        let devs = self.devices.lock().unwrap().clone();
        let dev = qc_audio::select_device_by_hint(&devs, device_hint)?;
        validate_channels(&dev, Some(channels), None)?;

        let ch_count = channels.len().max(1) as u16;
        let frames = (seconds.clamp(0.1, 60.0) as f64 * f64::from(QC_SAMPLE_RATE)).round() as usize;
        let peak_opt = *self.live_signal_dbfs.lock().unwrap();
        let mut samples = Vec::with_capacity(frames * ch_count as usize);
        match peak_opt {
            None => samples.resize(frames * ch_count as usize, 0.0),
            Some(dbfs) => {
                let amp = 10.0_f64.powf(dbfs / 20.0);
                for n in 0..frames {
                    let t = n as f64 / f64::from(QC_SAMPLE_RATE);
                    let s = (amp * (2.0 * std::f64::consts::PI * 440.0 * t).sin()) as f32;
                    for _ in 0..ch_count {
                        samples.push(s);
                    }
                }
            }
        }
        Ok(AudioBuffer::new(samples, ch_count, QC_SAMPLE_RATE))
    }

    fn load_stimulus(&self, path: Option<&Path>) -> qc_audio::Result<(PathBuf, AudioBuffer)> {
        if let Some(p) = path
            && p.exists()
        {
            let buf = load_wav(p)?;
            return Ok((p.to_path_buf(), buf));
        }
        if let Some(pair) = self.stimulus.lock().unwrap().clone() {
            return Ok(pair);
        }
        Err(AudioError::Io(std::io::Error::new(
            std::io::ErrorKind::NotFound,
            "no reference sample available — record one first",
        )))
    }

    fn play_and_record_reamp(
        &self,
        stimulus: &AudioBuffer,
        out_channels: &[u16],
        in_channels: &[u16],
        device_hint: Option<&str>,
    ) -> qc_audio::Result<AudioBuffer> {
        let devs = self.devices.lock().unwrap().clone();
        let dev = qc_audio::select_device_by_hint(&devs, device_hint)?;
        validate_channels(&dev, Some(in_channels), Some(out_channels))?;

        if let Some(cb) = self.reamp_fn.lock().unwrap().clone() {
            return cb(stimulus);
        }
        Ok(stimulus.clone())
    }
}
