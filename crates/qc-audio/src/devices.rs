use std::collections::BTreeMap;

use cpal::traits::{DeviceTrait, HostTrait};
use serde::{Deserialize, Serialize};

use crate::{AudioError, MIN_GRID_OUT_CHANNEL, QC_NAME_HINT, QC_SAMPLE_RATE, Result};

/// Summary of an audio interface discovered via CoreAudio / `cpal`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct AudioDeviceInfo {
    /// Host enumeration index at the moment of listing (never cache across calls).
    pub index: usize,
    /// Human-readable CoreAudio / `cpal` device name.
    pub name: String,
    /// Maximum supported input channels (`0` for output-only devices).
    pub inputs: u16,
    /// Maximum supported output channels (`0` for input-only devices).
    pub outputs: u16,
    /// Default sample rate in Hz reported by the OS.
    pub default_rate: u32,
    /// Whether the device advertises support for 48 kHz (the Quad Cortex fixed rate).
    pub supports_48khz: bool,
    /// Whether the device name matches a Neural DSP Quad Cortex interface.
    pub is_quad_cortex: bool,
}

/// Complete host audio inventory with the detected Quad Cortex highlighted.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DeviceInventory {
    pub devices: Vec<AudioDeviceInfo>,
    pub quad_cortex: Option<AudioDeviceInfo>,
}

/// Returns `true` when an audio interface name belongs to a Quad Cortex.
pub fn is_quad_cortex_name(name: &str) -> bool {
    name.to_ascii_lowercase()
        .contains(&QC_NAME_HINT.to_ascii_lowercase())
}

fn probe_input_caps(device: &cpal::Device) -> (u16, Option<u32>, bool) {
    let mut max_ch = 0u16;
    let mut default_rate = None;
    let mut has_48k = false;

    if let Ok(cfg) = device.default_input_config() {
        max_ch = max_ch.max(cfg.channels());
        let rate = cfg.sample_rate().0;
        default_rate = Some(rate);
        if rate == QC_SAMPLE_RATE {
            has_48k = true;
        }
    }

    if let Ok(configs) = device.supported_input_configs() {
        for range in configs {
            max_ch = max_ch.max(range.channels());
            if range.min_sample_rate().0 <= QC_SAMPLE_RATE
                && QC_SAMPLE_RATE <= range.max_sample_rate().0
            {
                has_48k = true;
            }
        }
    }

    (max_ch, default_rate, has_48k)
}

fn probe_output_caps(device: &cpal::Device) -> (u16, Option<u32>, bool) {
    let mut max_ch = 0u16;
    let mut default_rate = None;
    let mut has_48k = false;

    if let Ok(cfg) = device.default_output_config() {
        max_ch = max_ch.max(cfg.channels());
        let rate = cfg.sample_rate().0;
        default_rate = Some(rate);
        if rate == QC_SAMPLE_RATE {
            has_48k = true;
        }
    }

    if let Ok(configs) = device.supported_output_configs() {
        for range in configs {
            max_ch = max_ch.max(range.channels());
            if range.min_sample_rate().0 <= QC_SAMPLE_RATE
                && QC_SAMPLE_RATE <= range.max_sample_rate().0
            {
                has_48k = true;
            }
        }
    }

    (max_ch, default_rate, has_48k)
}

/// Enumerate all CoreAudio / `cpal` audio devices on the current host.
///
/// On backends where full-duplex hardware is surfaced as separate input and output
/// entries with the same name, channel counts are merged by name while preserving
/// first-seen enumeration order.
pub fn list_devices() -> Result<Vec<AudioDeviceInfo>> {
    let host = cpal::default_host();
    let raw_devices = host.devices()?;

    let mut merged: Vec<AudioDeviceInfo> = Vec::new();
    let mut by_name: BTreeMap<String, usize> = BTreeMap::new();

    for dev in raw_devices {
        let name = match dev.name() {
            Ok(n) => n,
            Err(err) => {
                tracing::debug!("skipping unnamed cpal device: {err}");
                continue;
            }
        };

        let (in_ch, in_rate, in_48k) = probe_input_caps(&dev);
        let (out_ch, out_rate, out_48k) = probe_output_caps(&dev);

        if let Some(&existing_idx) = by_name.get(&name) {
            let entry = &mut merged[existing_idx];
            entry.inputs = entry.inputs.max(in_ch);
            entry.outputs = entry.outputs.max(out_ch);
            if entry.default_rate == 0 {
                entry.default_rate = in_rate.or(out_rate).unwrap_or(QC_SAMPLE_RATE);
            }
            entry.supports_48khz |= in_48k || out_48k;
        } else {
            let index = merged.len();
            let default_rate = in_rate.or(out_rate).unwrap_or(QC_SAMPLE_RATE);
            let is_quad_cortex = is_quad_cortex_name(&name);
            merged.push(AudioDeviceInfo {
                index,
                name: name.clone(),
                inputs: in_ch,
                outputs: out_ch,
                default_rate,
                supports_48khz: in_48k || out_48k,
                is_quad_cortex,
            });
            by_name.insert(name, index);
        }
    }

    Ok(merged)
}

/// Enumerate all devices and highlight the first detected Quad Cortex interface, if present.
pub fn device_inventory() -> Result<DeviceInventory> {
    let devices = list_devices()?;
    let quad_cortex = devices.iter().find(|d| d.is_quad_cortex).cloned();
    Ok(DeviceInventory {
        devices,
        quad_cortex,
    })
}

/// Detect a connected Quad Cortex audio interface, returning `Ok(None)` when absent.
pub fn detect_quad_cortex() -> Result<Option<AudioDeviceInfo>> {
    let devices = list_devices()?;
    Ok(devices.into_iter().find(|d| d.is_quad_cortex))
}

/// Pure helper that resolves a single `AudioDeviceInfo` from a slice by case-insensitive substring.
///
/// Never cache device indices across sessions: hot-plugging USB/Bluetooth audio interfaces
/// shifts indices, and playing a reamp stimulus into the wrong device can blast monitors.
pub fn select_device_by_hint(
    devices: &[AudioDeviceInfo],
    name_hint: Option<&str>,
) -> Result<AudioDeviceInfo> {
    let raw_hint = name_hint
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .unwrap_or(QC_NAME_HINT);
    let needle = raw_hint.to_ascii_lowercase();

    let matches: Vec<&AudioDeviceInfo> = devices
        .iter()
        .filter(|d| d.name.to_ascii_lowercase().contains(&needle))
        .collect();

    match matches.as_slice() {
        [] => Err(AudioError::DeviceNotFound(raw_hint.to_string())),
        [single] => Ok((*single).clone()),
        many => Err(AudioError::AmbiguousDevice {
            hint: raw_hint.to_string(),
            matches: many.iter().map(|d| d.name.clone()).collect(),
        }),
    }
}

/// Resolve an `AudioDeviceInfo` on the live host by name hint (defaults to `"Quad Cortex"`).
pub fn find_device(name_hint: Option<&str>) -> Result<AudioDeviceInfo> {
    let devices = list_devices()?;
    select_device_by_hint(&devices, name_hint)
}

/// Locate a live `cpal::Device` capable of input matching `name_hint` (defaults to `"Quad Cortex"`).
pub fn find_input_cpal_device(name_hint: Option<&str>) -> Result<(cpal::Device, AudioDeviceInfo)> {
    let info = find_device(name_hint)?;
    let host = cpal::default_host();
    for dev in host.devices()? {
        if let Ok(name) = dev.name()
            && name == info.name
        {
            let (in_ch, _, _) = probe_input_caps(&dev);
            if in_ch > 0 {
                return Ok((dev, info));
            }
        }
    }
    Err(AudioError::InvalidChannel(format!(
        "device {:?} has no input channels",
        info.name
    )))
}

/// Locate a live `cpal::Device` capable of output matching `name_hint` (defaults to `"Quad Cortex"`).
pub fn find_output_cpal_device(name_hint: Option<&str>) -> Result<(cpal::Device, AudioDeviceInfo)> {
    let info = find_device(name_hint)?;
    let host = cpal::default_host();
    for dev in host.devices()? {
        if let Ok(name) = dev.name()
            && name == info.name
        {
            let (out_ch, _, _) = probe_output_caps(&dev);
            if out_ch > 0 {
                return Ok((dev, info));
            }
        }
    }
    Err(AudioError::InvalidChannel(format!(
        "device {:?} has no output channels",
        info.name
    )))
}

/// Validate 1-based input and output channel numbers against device limits and Quad Cortex safety rules.
///
/// Specifically, host output channels `1..=4` are **always refused** because on the Quad Cortex
/// they route straight to analog outputs 1-4 (bypassing The Grid) and would send full-scale
/// DI audio directly to studio monitors/PA. Only outputs `5..=8` feed Grid USB Input.
pub fn validate_channels(
    device: &AudioDeviceInfo,
    in_channels: Option<&[u16]>,
    out_channels: Option<&[u16]>,
) -> Result<()> {
    if let Some(in_ch) = in_channels {
        if in_ch.is_empty() {
            return Err(AudioError::InvalidChannel(
                "at least one input channel must be specified".to_string(),
            ));
        }
        for &ch in in_ch {
            if ch == 0 || ch > device.inputs {
                return Err(AudioError::InvalidChannel(format!(
                    "device {:?} has {} input channel(s); requested 1-based channel {}",
                    device.name, device.inputs, ch
                )));
            }
        }
    }

    if let Some(out_ch) = out_channels {
        if out_ch.is_empty() {
            return Err(AudioError::InvalidChannel(
                "at least one output channel must be specified".to_string(),
            ));
        }
        let unsafe_analog: Vec<u16> = out_ch
            .iter()
            .copied()
            .filter(|&c| c < MIN_GRID_OUT_CHANNEL)
            .collect();
        if !unsafe_analog.is_empty() {
            return Err(AudioError::InvalidChannel(format!(
                "refusing to play on host output channel(s) {:?}: outputs 1-4 bypass The Grid \
                 straight to analog jacks/monitors; only channels 5-8 feed The Grid",
                unsafe_analog
            )));
        }
        for &ch in out_ch {
            if ch > device.outputs {
                return Err(AudioError::InvalidChannel(format!(
                    "device {:?} has {} output channel(s); requested 1-based channel {}",
                    device.name, device.outputs, ch
                )));
            }
        }
    }

    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_devices() -> Vec<AudioDeviceInfo> {
        vec![
            AudioDeviceInfo {
                index: 0,
                name: "MacBook Pro Speakers".to_string(),
                inputs: 0,
                outputs: 2,
                default_rate: 48_000,
                supports_48khz: true,
                is_quad_cortex: false,
            },
            AudioDeviceInfo {
                index: 1,
                name: "Quad Cortex".to_string(),
                inputs: 8,
                outputs: 8,
                default_rate: 48_000,
                supports_48khz: true,
                is_quad_cortex: true,
            },
        ]
    }

    #[test]
    fn detects_quad_cortex_names_case_insensitively() {
        assert!(is_quad_cortex_name("Quad Cortex"));
        assert!(is_quad_cortex_name("Neural DSP Quad Cortex USB"));
        assert!(is_quad_cortex_name("quad cortex (CoreAudio)"));
        assert!(!is_quad_cortex_name("MacBook Pro Microphone"));
        assert!(!is_quad_cortex_name("Scarlett 2i2 USB"));
    }

    #[test]
    fn selects_device_by_hint_and_rejects_missing_or_ambiguous() {
        let devs = sample_devices();
        let qc = select_device_by_hint(&devs, None).expect("default hint finds QC");
        assert_eq!(qc.name, "Quad Cortex");
        assert_eq!(qc.inputs, 8);
        assert_eq!(qc.outputs, 8);

        let missing = select_device_by_hint(&devs, Some("Kemper"));
        assert!(matches!(missing, Err(AudioError::DeviceNotFound(_))));

        let mut dup = devs.clone();
        dup.push(AudioDeviceInfo {
            index: 2,
            name: "Quad Cortex Aggregate".to_string(),
            inputs: 8,
            outputs: 8,
            default_rate: 48_000,
            supports_48khz: true,
            is_quad_cortex: true,
        });
        let ambig = select_device_by_hint(&dup, Some("Quad Cortex"));
        assert!(matches!(ambig, Err(AudioError::AmbiguousDevice { .. })));
    }

    #[test]
    fn channel_validation_enforces_grid_safety_and_bounds() {
        let qc = &sample_devices()[1];

        // DI inputs 1/2 and Grid USB measure/reamp channels 5/6 are valid.
        validate_channels(qc, Some(&[1, 2]), None).expect("DI 1/2 valid");
        validate_channels(qc, Some(&[5, 6]), Some(&[5, 6])).expect("Grid 5/6 valid");

        // Outputs 1-4 must be rejected to protect studio monitors.
        for bad_out in 1..=4 {
            let err = validate_channels(qc, None, Some(&[bad_out]));
            assert!(matches!(err, Err(AudioError::InvalidChannel(_))));
        }

        // 0-based or out-of-range channels must be rejected.
        assert!(matches!(
            validate_channels(qc, Some(&[0]), None),
            Err(AudioError::InvalidChannel(_))
        ));
        assert!(matches!(
            validate_channels(qc, Some(&[9]), None),
            Err(AudioError::InvalidChannel(_))
        ));
        assert!(matches!(
            validate_channels(qc, None, Some(&[5, 9])),
            Err(AudioError::InvalidChannel(_))
        ));
    }
}
