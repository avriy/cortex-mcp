//! Request and action schema definitions for the 6 consolidated `cortex-mcp` tools.
//!
//! Every top-level request type is a flat `struct` with a required `action` enum so that
//! generated `schemars` JSON Schemas always expose `"type": "object"` at the root (required
//! by strict MCP tool validators).

use schemars::JsonSchema;
use serde::{Deserialize, Serialize};
use serde_json::Value as JsonValue;

use crate::error::{McpAppError, McpResult};
use crate::preset::{ModeInput, PresetBuildSpec, PresetEditOp, SceneInput};

// ============================================================================
// 1. `cortex_device`
// ============================================================================

/// Actions supported by the `cortex_device` tool.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum QcDeviceAction {
    Connect,
    Disconnect,
    Status,
    SetMode,
    SetVolume,
}

/// Request payload for `cortex_device`.
#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
pub struct QcDeviceRequest {
    /// Action to perform: `"connect" | "disconnect" | "status" | "set_mode" | "set_volume"`.
    pub action: QcDeviceAction,
    /// For `set_mode`: target performance mode (`"preset"`, `"scene"`, `"stomp"`, `"hybrid"`, `"scene+stomp"`, or `0..=8`).
    pub mode: Option<ModeInput>,
    /// For `set_mode`: optional footswitch mode cycle (`available_modes`), e.g. `["preset", "hybrid"]` or `[0, 6]`.
    pub mode_cycle: Option<Vec<ModeInput>>,
    /// For `set_volume`: physical Master Volume knob level (`0.0..=1.0`).
    pub volume: Option<f64>,
    /// For `set_volume`: whether the knob remains engaged (`true` by default).
    pub engaged: Option<bool>,
    /// For `status`: include per-block/per-core CPU breakdown and detailed grid meter taps (`true` by default).
    pub detail: Option<bool>,
    /// For `status`: optional `IOMeter` peak-hold sampling window in milliseconds.
    pub meter_hold_ms: Option<u64>,
}

// ============================================================================
// 2. `cortex_preset_nav`
// ============================================================================

/// Actions supported by the `cortex_preset_nav` tool.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum QcPresetNavAction {
    Load,
    Recall,
    Save,
    SaveAs,
    SwitchScene,
    ListEmpty,
    Clear,
}

/// Request payload for `cortex_preset_nav`.
#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
pub struct QcPresetNavRequest {
    /// Action to perform: `"load" | "recall" | "save" | "save_as" | "switch_scene" | "list_empty" | "clear"`.
    pub action: QcPresetNavAction,
    /// 0-based setlist slot index (`0..=255`) for `load`, `recall`, or `save_as`.
    pub position: Option<u32>,
    /// Setlist folder key (e.g. `"/media/p4/Presets/My Presets"`).
    pub setlist_key: Option<String>,
    /// Factory setlist flag (`false` by default).
    pub is_factory: Option<bool>,
    /// Cortex Cloud UUID when recalling a preset from `Downloads`.
    pub downloads_cloud_id: Option<String>,
    /// Plugin preset key when recalling from an Archetype plugin bank.
    pub plugin_key: Option<String>,
    /// Optional raw `BinaryPreset` JSON object to push directly onto the live grid on `load`.
    pub preset: Option<JsonValue>,
    /// Preset name for `save` or `save_as`.
    pub name: Option<String>,
    /// Allow overwriting an existing differently-named preset slot in `save_as` (`false` by default).
    pub overwrite: Option<bool>,
    /// Target scene (`0..=7` or `"A"`..`"H"`) for `switch_scene`.
    pub scene: Option<SceneInput>,
    /// Maximum empty slots returned by `list_empty` (`8` by default).
    pub limit: Option<usize>,
    /// Force re-reading the on-device directory on `list_empty`.
    pub refresh: Option<bool>,
}

// ============================================================================
// 3. `cortex_preset`
// ============================================================================

/// Actions supported by the `cortex_preset` tool.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum QcPresetAction {
    Get,
    Build,
    Edit,
}

/// Request payload for `cortex_preset`.
#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
pub struct QcPresetRequest {
    /// Action to perform: `"get" | "build" | "edit"`.
    pub action: QcPresetAction,
    /// For `get`: include lossless `raw_preset` JSON alongside the human-readable summary.
    pub raw: Option<bool>,
    /// For `build`: complete declarative signal-chain specification.
    pub spec: Option<PresetBuildSpec>,
    /// For `build`: clear the existing grid before building (`true` by default).
    pub clear: Option<bool>,
    /// For `edit`: ordered batch of declarative edits executed atomically with pre-batch snapshot rollback.
    pub operations: Option<Vec<PresetEditOp>>,
    /// For `build` / `edit`: commit to persistent flash (`File` `CREATE`) ONLY after all grid edits succeed.
    pub save: Option<bool>,
    /// Optional preset name when `save: true` is requested on an Unsaved slot.
    pub save_name: Option<String>,
}

// ============================================================================
// 4. `cortex_catalog`
// ============================================================================

/// Actions supported by the `cortex_catalog` tool.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum QcCatalogAction {
    Search,
    Summary,
    Favorites,
    DevicePresets,
    LoadDevicePreset,
    SaveDevicePreset,
    DeleteDevicePreset,
    SettingsPresets,
    LoadSettingsPreset,
}

/// Request payload for `cortex_catalog`.
#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
pub struct QcCatalogRequest {
    /// Action to perform.
    pub action: QcCatalogAction,
    /// For `search`: `"models"` (embedded `ModelRepo.xml`), `"directory"` (on-device presets/IRs/captures), or `"all"`.
    pub scope: Option<String>,
    /// Case-insensitive substring query for `search`.
    pub query: Option<String>,
    /// Category filter (e.g. `"Guitar Amplifier"`, `"presets"`, `"captures"`, `"irs"`).
    pub category: Option<String>,
    /// Result count limit (`30` by default).
    pub limit: Option<usize>,
    /// Force re-streaming the on-device directory (`false` by default).
    pub refresh: Option<bool>,
    /// For `search`: include full parameter metadata on matched models (`false` by default).
    pub include_params: Option<bool>,
    /// For `favorites`: `true` = Favorites (default), `false` = Recents.
    pub favorites: Option<bool>,
    /// For `favorites` (CorOS 4.1+): `"preset"` (default), `"ir"`, or `"capture"`.
    pub kind: Option<String>,
    /// Model name or numeric hash for `device_presets`, `load_device_preset`, or `delete_device_preset`.
    pub model: Option<String>,
    /// Grid row (`0..=3`) for `load_device_preset` or `save_device_preset`.
    pub row: Option<u32>,
    /// Grid column (`0..=7`) for `load_device_preset` or `save_device_preset`.
    pub column: Option<u32>,
    /// Preset ID or name for `load_device_preset`, `delete_device_preset`, or `load_settings_preset`.
    pub preset: Option<String>,
    /// Preset name for `save_device_preset`.
    pub name: Option<String>,
    /// Mark saved user device preset as default (`false` by default).
    pub is_default: Option<bool>,
    /// Settings target (`"global_eq"` or `"io_settings"`) for `settings_presets` or `load_settings_preset`.
    pub target: Option<String>,
    /// Required `true` confirmation flag when `load_settings_preset` targets `"io_settings"`.
    pub confirm: Option<bool>,
}

// ============================================================================
// 5. `cortex_io`
// ============================================================================

/// Actions supported by the `cortex_io` tool.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum QcIoAction {
    Get,
    SetPort,
    SetGlobalEq,
}

/// Global EQ `[parameter_index, normalized_value]` entry accepting either `[0, 0.5]` or `{"index": 0, "value": 0.5}`.
#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
#[serde(untagged)]
pub enum GlobalEqParamEntry {
    Pair([f64; 2]),
    Named { index: i32, value: f64 },
}

impl GlobalEqParamEntry {
    pub fn into_pair(self) -> McpResult<(i32, f64)> {
        match self {
            Self::Pair([idx_f, val]) => {
                if !idx_f.is_finite() || !val.is_finite() || idx_f < 0.0 || idx_f > 64.0 {
                    return Err(McpAppError::InvalidParams(format!(
                        "invalid Global EQ [index, value] pair [{idx_f}, {val}]"
                    )));
                }
                Ok((idx_f.round() as i32, val))
            }
            Self::Named { index, value } => {
                if !(0..=64).contains(&index) || !value.is_finite() {
                    return Err(McpAppError::InvalidParams(format!(
                        "invalid Global EQ parameter (index={index}, value={value})"
                    )));
                }
                Ok((index, value))
            }
        }
    }
}

/// Request payload for `cortex_io`.
#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
pub struct QcIoRequest {
    /// Action to perform: `"get" | "set_port" | "set_global_eq"`.
    pub action: QcIoAction,
    /// For `get`: include Global EQ parameters alongside hardware I/O settings (`true` by default).
    pub include_global_eq: Option<bool>,
    /// For `set_port`: `"in"` or `"out"`.
    pub kind: Option<String>,
    /// For `set_port`: hardware port ID (e.g. `1` = In 1 / XLR 1).
    pub port: Option<u32>,
    /// Normalized port level (`0.0..=1.0`).
    pub level: Option<f64>,
    /// Optional calibrated dB level (`-12.0..=+60.0 dB`) for input preamps (`kind = "in"`).
    pub level_db: Option<f64>,
    /// Input impedance / Z-mode (`0.0..=1.0`, `kind = "in"` only).
    pub impedance: Option<f64>,
    /// Input type (`0.0` = Instrument, `1.0` = Mic, `kind = "in"` only).
    pub input_type: Option<f64>,
    /// Ground lift (`0.0` or `1.0`).
    pub ground_lift: Option<f64>,
    /// Output mute (`kind = "out"` only).
    pub mute: Option<bool>,
    /// For `set_global_eq`: list of `[index, value]` pairs (`0..=27`, normalized `0.0..=1.0`).
    pub parameters: Option<Vec<GlobalEqParamEntry>>,
    /// For `set_global_eq`: Global EQ bypass state.
    pub bypassed: Option<bool>,
}

// ============================================================================
// 6. `cortex_audio`
// ============================================================================

/// Actions supported by the `cortex_audio` tool.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum QcAudioAction {
    Devices,
    Sample,
    Measure,
    Compare,
    Level,
}

/// Sub-actions for `cortex_audio` when `action = "sample"`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum QcSampleAction {
    Arm,
    Status,
    Stop,
    Discard,
}

impl QcSampleAction {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Arm => "arm",
            Self::Status => "status",
            Self::Stop => "stop",
            Self::Discard => "discard",
        }
    }
}

/// Request payload for `cortex_audio`.
#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
pub struct QcAudioRequest {
    /// Action to perform: `"devices" | "sample" | "measure" | "compare" | "level"`.
    pub action: QcAudioAction,
    /// For `sample`: `"arm" | "status" | "stop" | "discard"` (defaults to `"status"`).
    pub sample_action: Option<QcSampleAction>,
    /// For `sample` (`arm`): trigger gate threshold in dBFS (`-40.0` by default).
    pub threshold_dbfs: Option<f32>,
    /// For `sample` (`arm`): max capture duration in seconds (`30.0` default, hard-capped at `60.0`).
    pub max_seconds: Option<f32>,
    /// For `sample` (`arm`): silence duration in seconds that auto-stops capture (`1.5` default).
    pub silence_seconds: Option<f32>,
    /// 1-based input channels for `sample` (`[1, 2]` default) or live `measure` (`[5, 6]` default).
    pub channels: Option<Vec<u16>>,
    /// Optional CoreAudio device substring hint (defaults to `"Quad Cortex"`).
    pub device_hint: Option<String>,
    /// WAV save path for `sample` (`stop`, defaults to `~/.qc-mcp/reference_di.wav`).
    pub path: Option<String>,
    /// Trim leading/trailing silence on `sample` (`stop`, `true` by default).
    pub trim: Option<bool>,
    /// For `measure`: `"live"` (default) or `"reamp"` (plays dry DI stimulus through USB 5/6).
    pub mode: Option<String>,
    /// For `measure` (`live`): capture window in seconds (`6.0` by default).
    pub seconds: Option<f32>,
    /// 1-based USB input channels for `measure` (`reamp`, `[5, 6]` default).
    pub in_channels: Option<Vec<u16>>,
    /// 1-based USB output channels for `measure` (`reamp`, `[5, 6]` default; `1..=4` refused).
    pub out_channels: Option<Vec<u16>>,
    /// Path to dry DI reference WAV for `measure` (`reamp`), `compare`, or `level`.
    pub di_path: Option<String>,
    /// Compute 9-band guitar spectral balance during `measure` (`false` by default on `live`).
    pub compute_spectrum: Option<bool>,
    /// For `compare`: reference preset slot (`-1` or omitted = current preset).
    pub reference_position: Option<i32>,
    /// Candidate/target preset positions (`0..=255`) for `compare` or setlist `level`.
    pub positions: Option<Vec<u32>>,
    /// Setlist folder key for `compare` or setlist `level`.
    pub setlist_key: Option<String>,
    /// Target integrated loudness in LUFS for `level` (`-18.0` by default).
    pub target_lufs: Option<f64>,
    /// Convergence tolerance in LU for `level` (`0.5` by default).
    pub tolerance: Option<f64>,
    /// Max closed-loop iterations for `level` (`4` by default).
    pub max_iterations: Option<usize>,
    /// Grid row (`0..=3`) for Gain trim block placement in `level` (`0` by default).
    pub row: Option<u32>,
    /// Level each scene (`A`..`H`) independently on `level` (`false` by default).
    pub per_scene: Option<bool>,
    /// Subset of scenes (`0..=7`) when `per_scene: true` (defaults to all 8 scenes).
    pub scenes: Option<Vec<u32>>,
    /// Write Gain trim changes to the live grid on `level` (`false` = dry-run `suggest_levels` report only).
    pub apply: Option<bool>,
    /// Persist leveled preset(s) via `File` `CREATE` after `apply: true` converges (`false` by default).
    pub save: Option<bool>,
}
