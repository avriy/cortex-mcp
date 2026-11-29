//! Quad Cortex `BinaryPreset` summary decoder, parameter taper helpers, performance mode
//! mappings, and declarative `PresetBuildSpec` / `PresetEditOp` types.

use std::collections::BTreeMap;

use prost_reflect::MessageDescriptor;
use qc_proto::catalog::{LOG_TAPER, resolve_symbolic_bound};
use qc_proto::{Catalog, ParameterSpec, ProtocolVersion, message_descriptor_by_name};
use schemars::JsonSchema;
use serde::{Deserialize, Serialize};
use serde_json::{Map as JsonMap, Value as JsonValue, json};

use crate::error::{McpAppError, McpResult};

/// Number of scenes per Quad Cortex preset (`A`..`H` = `0..=7`).
pub const SCENES: usize = 8;
/// Number of signal-chain rows on the Quad Cortex grid (`0..=3`).
pub const GRID_ROWS: u32 = 4;
/// Number of block columns per row on the Quad Cortex grid (`0..=7`).
pub const GRID_COLS: u32 = 8;

/// Neural Capture V1 block catalog ID.
pub const CAPTURE_V1_HASH: u32 = 14000;
/// Neural Capture V2 block catalog ID.
pub const CAPTURE_V2_HASH: u32 = 14001;
/// Parameter index on Neural Capture blocks holding `<64-hex-key><display-name>`.
pub const CAPTURE_FILE_NAME_PARAM: u32 = 5;

/// Single IR Loader (Mono) catalog ID.
pub const IR_SINGLE_MONO_HASH: u32 = 29001;
/// Single IR Loader (Stereo) catalog ID.
pub const IR_SINGLE_STEREO_HASH: u32 = 29002;
/// Parameter index on IR Loader blocks holding the `CIR_...` key.
pub const IR_PATH_PARAM: u32 = 2;
/// Parameter index on IR Loader blocks holding the IR display name.
pub const IR_NAME_PARAM: u32 = 22;

/// Utility Gain block catalog ID used for preset auto-leveling.
pub const GAIN_BLOCK_HASH: u32 = 16005;
/// `LEVEL` parameter index on the Utility Gain block (`-60..+12 dB`).
pub const GAIN_LEVEL_PARAM: u32 = 0;

/// Lane Output Control internal sub-block catalog ID (`Chain.output_control`).
pub const LANE_OUTPUT_CONTROL_HASH: u32 = 23000;
/// Input Gate Control internal sub-block catalog ID (`Chain.input_control`).
pub const INPUT_GATE_CONTROL_HASH: u32 = 28000;

/// Pseudo-model hash for Global EQ settings presets (CorOS 4.1+).
pub const GLOBAL_EQ_MODEL_HASH: u32 = 4004;
/// Pseudo-model hash for Hardware I/O settings presets (CorOS 4.1+).
pub const IO_SETTINGS_MODEL_HASH: u32 = 31000;

/// Default main instrument input (`In 1`).
pub const IN_PORT_MAIN: u32 = 1;
/// Default main stereo output (`Multi Out` / `Out 1/2`).
pub const OUT_PORT_MAIN: u32 = 19;
/// Grid USB Input 5/6 port ID for dry DI reamp feed.
pub const IN_PORT_USB_5_6: u32 = 12;
/// Grid USB Output 5/6 port ID for post-grid measurement tap.
pub const OUT_PORT_USB_5_6: u32 = 14;

/// Output port IDs representing internal lane-to-lane buses rather than physical/USB outputs.
pub const INTERNAL_OUT_PORTS: &[u32] = &[0, 16, 17, 18];
/// Input port IDs representing physical analog inputs (`In 1/2`, `Return 1/2`, pairs).
pub const PHYSICAL_IN_PORTS: &[u32] = &[1, 2, 3, 4, 5, 6];

/// Default user preset setlist folder key on the Quad Cortex.
pub const DEFAULT_USER_SETLIST: &str = "/media/p4/Presets/My Presets";

/// Flexible performance mode input (accepts `"preset"`, `"hybrid"`, `"scene+stomp"`, or `0..=8`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(untagged)]
pub enum ModeInput {
    Id(u32),
    Name(String),
}

impl ModeInput {
    pub fn resolve(&self) -> McpResult<u32> {
        match self {
            Self::Id(id) if *id <= 8 => Ok(*id),
            Self::Id(id) => Err(McpAppError::InvalidParams(format!(
                "performance mode id {id} is out of range (valid: 0..=8)"
            ))),
            Self::Name(s) => parse_mode_name(s).ok_or_else(|| {
                McpAppError::InvalidParams(format!(
                    "unknown mode {s:?}; expected 'preset', 'scene', 'stomp', 'hybrid' ('scene+stomp'), '<top>+<bottom>', or 0..=8"
                ))
            }),
        }
    }
}

/// Parse a performance mode name (`"preset"`, `"scene"`, `"stomp"`, `"hybrid"`, `"scene/stomp"`, etc.).
pub fn parse_mode_name(name: &str) -> Option<u32> {
    let trimmed = name.trim().to_ascii_lowercase();
    if let Ok(id) = trimmed.parse::<u32>() {
        return (id <= 8).then_some(id);
    }
    match trimmed.as_str() {
        "preset" => Some(0),
        "scene" => Some(1),
        "stomp" => Some(2),
        "preset+scene" | "preset/scene" => Some(3),
        "preset+stomp" | "preset/stomp" => Some(4),
        "scene+preset" | "scene/preset" => Some(5),
        "hybrid" | "scene+stomp" | "scene/stomp" => Some(6),
        "stomp+preset" | "stomp/preset" => Some(7),
        "stomp+scene" | "stomp/scene" => Some(8),
        _ => None,
    }
}

/// Human-readable performance mode description matching `PROTOCOL.md` §8.
pub fn mode_name(id: u32) -> String {
    match id {
        0 => "Preset".into(),
        1 => "Scene".into(),
        2 => "Stomp".into(),
        3 => "Preset+Scene Hybrid (Preset top A-D / Scene bottom E-H)".into(),
        4 => "Preset+Stomp Hybrid (Preset top A-D / Stomp bottom E-H)".into(),
        5 => "Scene+Preset Hybrid (Scene top A-D / Preset bottom E-H)".into(),
        6 => "Scene+Stomp Hybrid (Scene top A-D / Stomp bottom E-H)".into(),
        7 => "Stomp+Preset Hybrid (Stomp top A-D / Preset bottom E-H)".into(),
        8 => "Stomp+Scene Hybrid (Stomp top A-D / Scene bottom E-H)".into(),
        other => format!("#{other}"),
    }
}

/// Flexible scene selector (`0..=7` or `"A"`..`"H"`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(untagged)]
pub enum SceneInput {
    Index(u32),
    Letter(String),
}

impl SceneInput {
    pub fn resolve(&self) -> McpResult<u32> {
        match self {
            Self::Index(i) if *i < SCENES as u32 => Ok(*i),
            Self::Index(i) => Err(McpAppError::InvalidParams(format!(
                "scene index {i} out of range (expected 0..=7 or 'A'..'H')"
            ))),
            Self::Letter(s) => parse_footswitch(s).ok_or_else(|| {
                McpAppError::InvalidParams(format!(
                    "scene {s:?} is invalid (expected 'A'..'H' or 0..=7)"
                ))
            }),
        }
    }
}

/// Parse a footswitch / scene identifier (`"A"`..`"H"` or `"0"`..`"7"`) into `0..=7`.
pub fn parse_footswitch(text: &str) -> Option<u32> {
    let clean = text.trim().to_ascii_uppercase();
    if let Ok(idx) = clean.parse::<u32>() {
        return (idx <= 7).then_some(idx);
    }
    if clean.len() == 1 {
        let ch = clean.as_bytes()[0];
        if (b'A'..=b'H').contains(&ch) {
            return Some(u32::from(ch - b'A'));
        }
    }
    None
}

/// Format a `0..=7` footswitch or scene index as `"A"`..`"H"`.
pub fn footswitch_name(index: u32) -> String {
    if index < 8 {
        char::from(b'A' + index as u8).to_string()
    } else {
        index.to_string()
    }
}

/// Format a 0-based setlist position as a hardware bank/slot label (`1A..32H` on QC, `1A..64D` on Mini/ATMA).
pub fn bank_label(position: u32, device_type: Option<&str>) -> String {
    let per_bank: u32 = if device_type.is_some_and(|dt| dt.eq_ignore_ascii_case("ATMA")) {
        4
    } else {
        8
    };
    let bank = position / per_bank + 1;
    let slot = char::from(b'A' + (position % per_bank) as u8);
    format!("{bank}{slot}")
}

/// Validate `(row, column)` grid coordinates (`row` in `0..=3`, `column` in `0..=7`).
pub fn validate_grid_cell(row: u32, column: u32) -> McpResult<()> {
    if row >= GRID_ROWS {
        return Err(McpAppError::InvalidParams(format!(
            "grid row {row} out of range (expected 0..=3)"
        )));
    }
    if column >= GRID_COLS {
        return Err(McpAppError::InvalidParams(format!(
            "grid column {column} out of range (expected 0..=7)"
        )));
    }
    Ok(())
}

/// Validate a grid row (`0..=3`).
pub fn validate_grid_row(row: u32) -> McpResult<()> {
    if row >= GRID_ROWS {
        return Err(McpAppError::InvalidParams(format!(
            "grid row {row} out of range (expected 0..=3)"
        )));
    }
    Ok(())
}

/// Resolve a model string (either numeric hash `"16005"` or device name `"Myth Drive"`) to its catalog hash.
pub fn resolve_model_hash(model: &str, catalog: &Catalog) -> Option<u32> {
    let trimmed = model.trim();
    if trimmed.is_empty() {
        return None;
    }
    if let Ok(hash) = trimmed.parse::<u32>() {
        return (hash > 0).then_some(hash);
    }
    let hits = catalog.search(Some(trimmed), None);
    if let Some(exact) = hits
        .iter()
        .find(|m| m.name.eq_ignore_ascii_case(trimmed))
    {
        return Some(exact.hash);
    }
    if hits.len() == 1 {
        Some(hits[0].hash)
    } else {
        None
    }
}

/// Parameter identifier accepting either a 0-based parameter index (`0`) or parameter name (`"GAIN"`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(untagged)]
pub enum ParamSelector {
    Index(u32),
    Name(String),
}

impl ParamSelector {
    /// Resolve to a 0-based parameter index, consulting `catalog` when given a parameter name.
    pub fn resolve(&self, model_hash: u32, catalog: &Catalog) -> McpResult<u32> {
        match self {
            Self::Index(idx) => Ok(*idx),
            Self::Name(text) => {
                let clean = text.trim();
                if let Ok(idx) = clean.parse::<u32>() {
                    return Ok(idx);
                }
                if model_hash == 0 {
                    return Err(McpAppError::InvalidParams(format!(
                        "cannot resolve parameter name {clean:?} without knowing the block's model_hash; pass numeric parameter index or device_hash"
                    )));
                }
                let entry = catalog.lookup(model_hash).ok_or_else(|| {
                    McpAppError::InvalidParams(format!(
                        "unknown model hash {model_hash} when resolving parameter {clean:?}"
                    ))
                })?;
                let param = entry.parameter_by_name(clean).ok_or_else(|| {
                    let known: Vec<&str> = entry
                        .parameters
                        .iter()
                        .map(|p| p.name.as_str())
                        .collect();
                    McpAppError::InvalidParams(format!(
                        "model {:?} (#{model_hash}) has no parameter {clean:?}; available: {known:?}",
                        entry.name
                    ))
                })?;
                Ok(param.index as u32)
            }
        }
    }
}

/// Resolve numeric or calibrated symbolic `(min, max)` bounds for a `ModelRepo.xml` parameter.
///
/// Extends `qc_proto::resolve_symbolic_bound` with exact `ModelRepo.xml`-verified bounds:
/// - `MIN_EQ_DB .. MAX_EQ_DB`: `-12.0 .. +12.0` dB (`Parametric-8` `4000`, `Output Equalizer` `4004`, 241 steps = 0.1 dB, matching `Graphic-9` `4002`)
/// - `MIN_EQ_FREQ .. MAX_EQ_FREQ`: `20.0 .. 20_000.0` Hz (`Splitter Crossover` `10001`)
/// - `MIN_CABSIM_DB .. MAX_CABSIM_DB`: `-40.0 .. +6.0` dB (`Parallax` `3008`, `skew = 4.9594844`, matching `PCOM Default Cabsim` `32100`)
/// - `MIN_TEMPO .. MAX_TEMPO`: `40.0 .. 240.0` BPM (`TempoControl` `25000`, `Glitch` `26005`, 201 integer BPM steps)
pub fn resolve_param_bounds(param: &ParameterSpec) -> Option<(f64, f64)> {
    let parse_sym = |raw: &str| -> Option<f64> {
        raw.parse::<f64>()
            .ok()
            .or_else(|| resolve_symbolic_bound(raw))
            .or_else(|| match raw {
                "MIN_EQ_DB" => Some(-12.0),
                "MAX_EQ_DB" => Some(12.0),
                "MIN_EQ_FREQ" => Some(20.0),
                "MAX_EQ_FREQ" => Some(20_000.0),
                "MIN_CABSIM_DB" => Some(-40.0),
                "MAX_CABSIM_DB" => Some(6.0),
                "MIN_TEMPO" => Some(40.0),
                "MAX_TEMPO" => Some(240.0),
                _ => None,
            })
    };
    let lo = parse_sym(param.min.as_deref()?)?;
    let hi = parse_sym(param.max.as_deref()?)?;
    (hi > lo).then_some((lo, hi))
}

/// Convert a display parameter value to normalized `0.0..=1.0` when `model_hash > 0 && !normalized`.
///
/// Guarantees consistent scaling across all parameters of a block (such as `Parametric-8` `4000`
/// `GAIN` vs `Q`, or `Solid State Comp (M)` `5004` `RATIO` discrete step labels):
/// - Rejects writes to read-only `grMeter` parameters.
/// - Matches discrete `rotarySwitch` `stepNames` (e.g. `RATIO = 4` or `10` on `5004` where step indices are `0..=2`).
/// - Rejects out-of-`0..=1` raw values when `model_hash == 0` or symbolic bounds are uncalibrated unless `normalized == true`.
pub fn to_wire_param_value(
    model_hash: u32,
    param_index: u32,
    value: f64,
    normalized: bool,
    catalog: &Catalog,
) -> McpResult<f64> {
    if !value.is_finite() {
        return Err(McpAppError::InvalidParams(
            "parameter value must be a finite number".into(),
        ));
    }
    if normalized {
        if !(0.0..=1.0).contains(&value) {
            return Err(McpAppError::InvalidParams(format!(
                "normalized parameter value must be in 0.0..=1.0, got {value}"
            )));
        }
        return Ok(value);
    }
    if model_hash == 0 {
        if !(0.0..=1.0).contains(&value) {
            return Err(McpAppError::InvalidParams(format!(
                "cannot scale display value {value} without knowing the block's `device_hash` (expected 0.0..=1.0 when normalized/unknown)"
            )));
        }
        return Ok(value);
    }

    let Some(model) = catalog.lookup(model_hash) else {
        if !(0.0..=1.0).contains(&value) {
            return Err(McpAppError::InvalidParams(format!(
                "unknown catalog model #{model_hash}; pass normalized 0.0..=1.0 with `normalized: true`"
            )));
        }
        return Ok(value);
    };
    let Some(param) = model.parameters.get(param_index as usize) else {
        return Err(McpAppError::InvalidParams(format!(
            "parameter index {param_index} out of range for {:?} (#{model_hash}, {} params)",
            model.name,
            model.parameters.len()
        )));
    };

    if param.param_type == "grMeter" {
        return Err(McpAppError::InvalidParams(format!(
            "parameter {:?} (index {param_index}) on {:?} is a read-only meter (`grMeter`) and cannot be written",
            param.name, model.name
        )));
    }

    let Some((lo, hi)) = resolve_param_bounds(param) else {
        if !(0.0..=1.0).contains(&value) {
            return Err(McpAppError::InvalidParams(format!(
                "parameter {:?} on {:?} has uncalibrated symbolic bounds ({:?}..{:?}); pass a normalized 0.0..=1.0 value with `normalized: true`",
                param.name, model.name, param.min, param.max
            )));
        }
        return Ok(value);
    };

    // For discrete `rotarySwitch` parameters (e.g. `5004` `RATIO` with `min=0, max=2, stepNames="2,4,10"`),
    // if `value > hi` (or matches a numeric step label outside `lo..=hi`), map via `step_names`!
    let mut effective_disp = value;
    if param.step_names.len() > 1
        && value > hi
        && let Some(step_pos) = param.step_names.iter().position(|lbl| {
            lbl.trim()
                .parse::<f64>()
                .is_ok_and(|sv| (sv - value).abs() < 1e-6)
        })
    {
        let max_step = (param.step_names.len() - 1) as f64;
        effective_disp = lo + (step_pos as f64 / max_step) * (hi - lo);
    }

    let r = ((effective_disp - lo) / (hi - lo)).clamp(0.0, 1.0);
    let norm = if let Some(sk) = param.numeric_skew() {
        r.powf(sk)
    } else if lo > 0.0 && (hi / lo) >= 5.0 {
        r.powf(1.0 / LOG_TAPER)
    } else {
        r
    };
    Ok(norm)
}

/// Convert a normalized `0.0..=1.0` wire value to human display units (handling calibrated symbolic bounds).
pub fn to_display_param_value(
    model_hash: u32,
    param_index: usize,
    norm_value: f64,
    catalog: &Catalog,
) -> f64 {
    let Some(model) = catalog.lookup(model_hash) else {
        return norm_value;
    };
    let Some(param) = model.parameters.get(param_index) else {
        return norm_value;
    };
    let Some((lo, hi)) = resolve_param_bounds(param) else {
        return norm_value;
    };
    let r = if let Some(sk) = param.numeric_skew() {
        norm_value.clamp(0.0, 1.0).powf(1.0 / sk)
    } else if lo > 0.0 && (hi / lo) >= 5.0 {
        norm_value.powf(LOG_TAPER)
    } else {
        norm_value
    };
    lo + r * (hi - lo)
}

/// Build the `stomp_is_momentary` field JSON matching the target `ProtocolVersion`'s descriptor
/// (supports both protobuf `map<uint32, bool>` and `repeated StompIsMomentaryEntry`).
pub fn encode_stomp_momentary_field(
    stomp_index: u32,
    momentary: bool,
    version: ProtocolVersion,
) -> JsonValue {
    if let Ok(desc) = message_descriptor_by_name("BinaryPreset", version)
        && let Some(field) = desc.get_field_by_name("stomp_is_momentary")
        && field.is_map()
    {
        let mut map = JsonMap::new();
        map.insert(stomp_index.to_string(), JsonValue::Bool(momentary));
        return JsonValue::Object(map);
    }
    json!([{ "key": stomp_index, "value": momentary }])
}

fn extract_momentary_map(preset_json: &JsonValue) -> BTreeMap<u32, bool> {
    let mut out = BTreeMap::new();
    let Some(raw) = preset_json.get("stomp_is_momentary") else {
        return out;
    };
    match raw {
        JsonValue::Object(map) => {
            for (k, v) in map {
                if let (Ok(idx), Some(b)) = (k.parse::<u32>(), v.as_bool()) {
                    out.insert(idx, b);
                }
            }
        }
        JsonValue::Array(arr) => {
            for entry in arr {
                let idx = entry.get("key").and_then(JsonValue::as_u64).unwrap_or(0) as u32;
                let val = entry
                    .get("value")
                    .and_then(JsonValue::as_bool)
                    .unwrap_or(false);
                out.insert(idx, val);
            }
        }
        _ => {}
    }
    out
}

fn round3(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

fn extract_param_float(pv: &JsonValue) -> Option<f64> {
    if let Some(s) = pv.get("string_value").and_then(JsonValue::as_str)
        && !s.is_empty()
    {
        return None;
    }
    if let Some(f) = pv.get("float_value").and_then(JsonValue::as_f64) {
        return Some(f);
    }
    if let Some(i) = pv.get("int_value").and_then(JsonValue::as_i64) {
        return Some(i as f64);
    }
    // In proto3, `ParamValue { float_value: 0.0 }` serializes as `{}` when defaults are omitted.
    if pv.as_object().is_some_and(|o| o.is_empty()) {
        return Some(0.0);
    }
    None
}

fn summarize_lane_subblock(models_val: Option<&JsonValue>, catalog: &Catalog) -> JsonValue {
    let Some(arr) = models_val.and_then(JsonValue::as_array) else {
        return JsonValue::Null;
    };
    for m in arr {
        let hash = m.get("hash").and_then(JsonValue::as_u64).unwrap_or(0) as u32;
        if hash == 0 {
            continue;
        }
        let info = catalog.lookup(hash);
        let mut vals = JsonMap::new();
        let mut scene_vals = JsonMap::new();
        if let Some(params) = m.get("params").and_then(JsonValue::as_array) {
            for (pos, p) in params.iter().enumerate() {
                let pidx = p
                    .get("index")
                    .and_then(JsonValue::as_u64)
                    .map(|i| i as usize)
                    .unwrap_or(pos);
                let Some(entry) = info else {
                    continue;
                };
                let Some(spec) = entry.parameters.get(pidx) else {
                    continue;
                };
                let scene_mode = p
                    .get("scene_mode")
                    .and_then(JsonValue::as_bool)
                    .unwrap_or(false);
                if let Some(pvs) = p.get("param_values").and_then(JsonValue::as_array)
                    && let Some(first) = pvs.first()
                    && let Some(nv) = extract_param_float(first)
                {
                    let disp = round3(to_display_param_value(hash, pidx, nv, catalog));
                    vals.insert(spec.name.clone(), json!(disp));
                    if scene_mode && pvs.len() > 1 {
                        let per_scene: Vec<f64> = pvs
                            .iter()
                            .filter_map(extract_param_float)
                            .map(|v| round3(to_display_param_value(hash, pidx, v, catalog)))
                            .collect();
                        scene_vals.insert(spec.name.clone(), json!(per_scene));
                    }
                }
            }
        }
        let mut block = json!({
            "hash": hash,
            "name": info.map(|e| e.name.clone()).unwrap_or_else(|| format!("unknown#{hash}")),
            "params": vals,
        });
        if !scene_vals.is_empty()
            && let Some(obj) = block.as_object_mut()
        {
            obj.insert("scene_params".into(), JsonValue::Object(scene_vals));
        }
        return block;
    }
    JsonValue::Null
}

/// Convert a decoded `BinaryPreset` JSON object into the concise, human-readable summary
/// returned by `cortex_preset` (`get` / `build` / `edit`) and `cortex_preset_nav` (`load` / `recall`).
pub fn preset_summary(preset_json: &JsonValue, catalog: &Catalog) -> JsonValue {
    let momentary_map = extract_momentary_map(preset_json);

    // Per-block bypass lookup indexed by (row, col)
    let mut bypass_map: BTreeMap<(u32, u32), JsonValue> = BTreeMap::new();
    if let Some(bypasses) = preset_json.get("bypass").and_then(JsonValue::as_array) {
        for (b_idx, b) in bypasses.iter().enumerate() {
            let row = b
                .get("row")
                .and_then(JsonValue::as_u64)
                .map(|r| r as u32)
                .unwrap_or(b_idx as u32);
            if let Some(cols) = b.get("colBypass").and_then(JsonValue::as_array) {
                for (c_idx, cb) in cols.iter().enumerate() {
                    let col = cb
                        .get("column")
                        .and_then(JsonValue::as_u64)
                        .map(|c| c as u32)
                        .unwrap_or(c_idx as u32);
                    let scene_mode = cb
                        .get("sceneMode")
                        .and_then(JsonValue::as_bool)
                        .unwrap_or(false);
                    let flags: Vec<bool> = cb
                        .get("sceneBypass")
                        .and_then(JsonValue::as_array)
                        .map(|arr| {
                            arr.iter()
                                .map(|sb| {
                                    sb.get("bypass")
                                        .and_then(JsonValue::as_bool)
                                        .unwrap_or(false)
                                })
                                .collect()
                        })
                        .unwrap_or_default();
                    if scene_mode && flags.len() > 1 {
                        bypass_map.insert((row, col), json!({ "scene_mode": true, "scenes": flags }));
                    } else if let Some(&first) = flags.first() {
                        bypass_map.insert((row, col), json!(first));
                    }
                }
            }
        }
    }

    let mut chains_out = Vec::new();
    if let Some(chains) = preset_json.get("chains").and_then(JsonValue::as_array) {
        for (r_idx, ch) in chains.iter().enumerate() {
            let row = ch
                .get("row")
                .and_then(JsonValue::as_u64)
                .map(|v| v as u32)
                .unwrap_or(r_idx as u32);
            let in_port = ch.get("in_portid").and_then(JsonValue::as_u64).unwrap_or(0) as u32;
            let out_port = ch
                .get("out_portid")
                .and_then(JsonValue::as_u64)
                .unwrap_or(0) as u32;

            let mut blocks_out = Vec::new();
            if let Some(models) = ch.get("models").and_then(JsonValue::as_array) {
                for (m_idx, m) in models.iter().enumerate() {
                    let hash = m.get("hash").and_then(JsonValue::as_u64).unwrap_or(0) as u32;
                    if hash == 0 {
                        continue;
                    }
                    // In full-preset reads `.column` is 0 and array position is physical slot;
                    // if sparse models exist with explicit `.column`, honor non-zero `.column` when single/sparse.
                    let slot = if models.len() < GRID_COLS as usize {
                        m.get("column")
                            .and_then(JsonValue::as_u64)
                            .map(|c| c as u32)
                            .unwrap_or(m_idx as u32)
                    } else {
                        m_idx as u32
                    };

                    let info = catalog.lookup(hash);
                    let mut params_map = JsonMap::new();
                    let mut scene_params_map = JsonMap::new();
                    let mut expr_map = JsonMap::new();

                    if let Some(params) = m.get("params").and_then(JsonValue::as_array) {
                        for (pos, p) in params.iter().enumerate() {
                            let param_idx = p
                                .get("index")
                                .and_then(JsonValue::as_u64)
                                .map(|i| i as usize)
                                .unwrap_or(pos);
                            let param_name = info
                                .and_then(|e| e.parameters.get(param_idx))
                                .map(|sp| sp.name.clone())
                                .unwrap_or_else(|| format!("param_{param_idx}"));

                            let expr = p.get("expression").and_then(JsonValue::as_i64).unwrap_or(0);
                            if expr != 0 {
                                let label = match expr {
                                    1 => json!("Exp1 (CC#1)"),
                                    2 => json!("Exp2 (CC#2)"),
                                    other => json!(other),
                                };
                                expr_map.insert(param_name.clone(), label);
                            }

                            let scene_mode = p
                                .get("scene_mode")
                                .and_then(JsonValue::as_bool)
                                .unwrap_or(false);

                            if let Some(pvs) = p.get("param_values").and_then(JsonValue::as_array)
                                && !pvs.is_empty()
                            {
                                if let Some(s) =
                                    pvs[0].get("string_value").and_then(JsonValue::as_str)
                                    && !s.is_empty()
                                {
                                    params_map.insert(param_name, json!(s));
                                    continue;
                                }

                                if let Some(nv0) = extract_param_float(&pvs[0]) {
                                    let disp0 = round3(to_display_param_value(
                                        hash, param_idx, nv0, catalog,
                                    ));
                                    params_map.insert(param_name.clone(), json!(disp0));
                                }

                                if scene_mode && pvs.len() > 1 {
                                    let per_scene: Vec<f64> = pvs
                                        .iter()
                                        .filter_map(extract_param_float)
                                        .map(|nv| {
                                            round3(to_display_param_value(
                                                hash, param_idx, nv, catalog,
                                            ))
                                        })
                                        .collect();
                                    scene_params_map.insert(param_name, json!(per_scene));
                                }
                            }
                        }
                    }

                    let mut blk = json!({
                        "slot": slot,
                        "model_hash": hash,
                        "name": info.map(|e| e.name.clone()).unwrap_or_else(|| format!("unknown#{hash}")),
                        "category": info.map(|e| e.category.clone()),
                        "based_on": info.map(|e| e.tm.clone()).unwrap_or_default(),
                        "params": params_map,
                    });
                    if let Some(obj) = blk.as_object_mut() {
                        if !scene_params_map.is_empty() {
                            obj.insert("scene_params".into(), JsonValue::Object(scene_params_map));
                        }
                        if !expr_map.is_empty() {
                            obj.insert("expression".into(), JsonValue::Object(expr_map));
                        }
                        if let Some(byp) = bypass_map.get(&(row, slot)) {
                            obj.insert("bypass".into(), byp.clone());
                        }
                    }
                    blocks_out.push(blk);
                }
            }

            let mut split_points = Vec::new();
            if let Some(scps) = ch
                .get("split_control_points")
                .and_then(JsonValue::as_array)
            {
                for s in scps {
                    let sp = s.get("split").and_then(JsonValue::as_i64).unwrap_or(0);
                    let mx = s.get("mix").and_then(JsonValue::as_i64).unwrap_or(0);
                    if (sp, mx) != (-1, -1) {
                        split_points.push(json!([sp, mx]));
                    }
                }
            }

            chains_out.push(json!({
                "row": row,
                "in_port": in_port,
                "out_port": out_port,
                "split_points": split_points,
                "blocks": blocks_out,
                "input_block": summarize_lane_subblock(ch.get("input_control"), catalog),
                "output_block": summarize_lane_subblock(ch.get("output_control"), catalog),
                "mixer_block": summarize_lane_subblock(ch.get("mixer"), catalog),
            }));
        }
    }

    let mut stomps_out = Vec::new();
    if let Some(stomps) = preset_json
        .get("stomp_mode_assignments")
        .and_then(JsonValue::as_array)
    {
        for a in stomps {
            let idx = a
                .get("stomp_index")
                .and_then(JsonValue::as_u64)
                .unwrap_or(0) as u32;
            let row = a.get("row").and_then(JsonValue::as_u64).unwrap_or(0) as u32;
            let col = a.get("column").and_then(JsonValue::as_u64).unwrap_or(0) as u32;
            let kind = a
                .get("type")
                .and_then(JsonValue::as_str)
                .unwrap_or("PRIMARY")
                .to_ascii_lowercase();
            stomps_out.push(json!({
                "footswitch": footswitch_name(idx),
                "stomp_index": idx,
                "row": row,
                "column": col,
                "kind": kind,
                "momentary": momentary_map.get(&idx).copied().unwrap_or(false),
            }));
        }
    }

    let scene_labels: Vec<String> = preset_json
        .get("scene_labels")
        .and_then(JsonValue::as_array)
        .map(|arr| {
            arr.iter()
                .map(|v| v.as_str().unwrap_or("").to_string())
                .collect()
        })
        .unwrap_or_default();

    let scene_colors: Vec<u32> = preset_json
        .get("scene_colors")
        .and_then(JsonValue::as_array)
        .map(|arr| {
            arr.iter()
                .map(|v| v.as_u64().unwrap_or(0) as u32)
                .collect()
        })
        .unwrap_or_default();

    json!({
        "name": preset_json.get("name").and_then(JsonValue::as_str).unwrap_or(""),
        "tempo": preset_json.get("tempo").and_then(JsonValue::as_u64).unwrap_or(0),
        "default_scene": preset_json.get("default_scene").and_then(JsonValue::as_u64).unwrap_or(0),
        "scene_labels": scene_labels,
        "scene_colors": scene_colors,
        "stomp_assignments": stomps_out,
        "num_chains": chains_out.len(),
        "chains": chains_out,
    })
}

/// Inspect a `BinaryPreset` JSON object and return `(model_hash, param_count)` for `(row, column)` if occupied.
pub fn block_info_at(preset_json: &JsonValue, row: u32, column: u32) -> Option<(u32, usize)> {
    let chains = preset_json.get("chains")?.as_array()?;
    let chain = chains
        .get(row as usize)
        .or_else(|| {
            chains
                .iter()
                .find(|c| c.get("row").and_then(JsonValue::as_u64) == Some(u64::from(row)))
        })?;
    let models = chain.get("models")?.as_array()?;

    // Prefer positional slot when array covers columns, else match `.column`.
    let model = if let Some(m) = models.get(column as usize) {
        let h = m.get("hash").and_then(JsonValue::as_u64).unwrap_or(0) as u32;
        if h != 0 {
            Some(m)
        } else {
            models.iter().find(|item| {
                item.get("column").and_then(JsonValue::as_u64) == Some(u64::from(column))
                    && item.get("hash").and_then(JsonValue::as_u64).unwrap_or(0) > 0
            })
        }
    } else {
        models.iter().find(|item| {
            item.get("column").and_then(JsonValue::as_u64) == Some(u64::from(column))
                && item.get("hash").and_then(JsonValue::as_u64).unwrap_or(0) > 0
        })
    }?;

    let hash = model.get("hash").and_then(JsonValue::as_u64).unwrap_or(0) as u32;
    if hash == 0 {
        return None;
    }
    let param_count = model
        .get("params")
        .and_then(JsonValue::as_array)
        .map_or(0, Vec::len);
    Some((hash, param_count))
}

/// Find `(in_row, out_row)` for USB reamp measurement (`autolevel.py::measurement_rows`).
pub fn measurement_rows(preset_json: &JsonValue) -> (u32, u32) {
    let mut in_row: Option<u32> = None;
    let mut out_row: Option<u32> = None;
    if let Some(chains) = preset_json.get("chains").and_then(JsonValue::as_array) {
        for (pos, ch) in chains.iter().enumerate() {
            let r = pos as u32;
            let has_blocks = ch
                .get("models")
                .and_then(JsonValue::as_array)
                .is_some_and(|ms| {
                    ms.iter()
                        .any(|m| m.get("hash").and_then(JsonValue::as_u64).unwrap_or(0) > 0)
                });
            let ip = ch.get("in_portid").and_then(JsonValue::as_u64).unwrap_or(0) as u32;
            let op = ch
                .get("out_portid")
                .and_then(JsonValue::as_u64)
                .unwrap_or(0) as u32;
            if in_row.is_none() && PHYSICAL_IN_PORTS.contains(&ip) {
                in_row = Some(r);
            }
            if op != 0 && !INTERNAL_OUT_PORTS.contains(&op) && has_blocks {
                out_row = Some(r);
            }
        }
    }
    let ir = in_row.unwrap_or(0);
    let orow = out_row.unwrap_or(ir);
    (ir, orow)
}

/// Read `(in_portid, out_portid)` for `row` from a `BinaryPreset` JSON object.
pub fn lane_ports(preset_json: &JsonValue, row: u32) -> Option<(u32, u32)> {
    let chains = preset_json.get("chains")?.as_array()?;
    let ch = chains.get(row as usize)?;
    let ip = ch.get("in_portid").and_then(JsonValue::as_u64).unwrap_or(0) as u32;
    let op = ch
        .get("out_portid")
        .and_then(JsonValue::as_u64)
        .unwrap_or(0) as u32;
    Some((ip, op))
}

/// Find the column of a `Gain` (`#16005`) utility trim block on `row`, if present.
pub fn find_gain_block_col(preset_json: &JsonValue, row: u32) -> Option<u32> {
    let chains = preset_json.get("chains")?.as_array()?;
    let ch = chains.get(row as usize)?;
    let models = ch.get("models")?.as_array()?;
    for (idx, m) in models.iter().enumerate() {
        let hash = m.get("hash").and_then(JsonValue::as_u64).unwrap_or(0) as u32;
        if hash == GAIN_BLOCK_HASH {
            let col = if models.len() < GRID_COLS as usize {
                m.get("column")
                    .and_then(JsonValue::as_u64)
                    .map(|c| c as u32)
                    .unwrap_or(idx as u32)
            } else {
                idx as u32
            };
            return Some(col);
        }
    }
    None
}

/// Read the Gain block's current `LEVEL` in dB (`-60..+12 dB`) from `preset_json`.
pub fn read_gain_trim_db(
    preset_json: &JsonValue,
    row: u32,
    col: u32,
    catalog: &Catalog,
) -> f64 {
    let Some(chains) = preset_json.get("chains").and_then(JsonValue::as_array) else {
        return 0.0;
    };
    let Some(ch) = chains.get(row as usize) else {
        return 0.0;
    };
    let Some(models) = ch.get("models").and_then(JsonValue::as_array) else {
        return 0.0;
    };
    let model = models.get(col as usize).or_else(|| {
        models
            .iter()
            .find(|m| m.get("column").and_then(JsonValue::as_u64) == Some(u64::from(col)))
    });
    let Some(m) = model else {
        return 0.0;
    };
    let Some(params) = m.get("params").and_then(JsonValue::as_array) else {
        return 0.0;
    };
    let Some(p0) = params.first() else {
        return 0.0;
    };
    let Some(pvs) = p0.get("param_values").and_then(JsonValue::as_array) else {
        return 0.0;
    };
    let Some(first_pv) = pvs.first() else {
        return 0.0;
    };
    let Some(norm) = extract_param_float(first_pv) else {
        return 0.0;
    };
    catalog.to_display(GAIN_BLOCK_HASH, GAIN_LEVEL_PARAM as usize, norm)
}

/// Ensure a `BinaryPreset` descriptor resolves cleanly for the active protocol version.
pub fn binary_preset_descriptor(version: ProtocolVersion) -> McpResult<MessageDescriptor> {
    message_descriptor_by_name("BinaryPreset", version).map_err(McpAppError::from)
}

// ============================================================================
// Declarative `cortex_preset` (`build` & `edit`) Schema Types
// ============================================================================

/// Splitter configuration inside a declarative `PresetChainSpec`.
#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
pub struct SplitterSpec {
    #[serde(default = "default_neg_one")]
    pub split_col: i32,
    #[serde(default = "default_neg_one")]
    pub mix_col: i32,
}

const fn default_neg_one() -> i32 {
    -1
}

/// Mixer settings inside a declarative `PresetChainSpec`.
#[derive(Debug, Clone, Default, Serialize, Deserialize, JsonSchema)]
pub struct MixerSpec {
    pub column: Option<u32>,
    pub level_a: Option<f64>,
    pub pan_a: Option<f64>,
    pub level_b: Option<f64>,
    pub pan_b: Option<f64>,
    pub phase: Option<bool>,
    pub mixer_level: Option<f64>,
}

/// Flexible `scenes` shorthand for `SetLaneOutput` (`[false, true, ...]` for per-scene `mute`,
/// or `[0.8, 0.5, ...]` for per-scene `volume`).
#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
#[serde(untagged)]
pub enum LaneOutputScenes {
    Mute(Vec<bool>),
    Volume(Vec<f64>),
}

/// Lane input gate settings (`Input Gate Control` `#28000`, `Chain.input_control`).
#[derive(Debug, Clone, Default, Serialize, Deserialize, JsonSchema)]
pub struct LaneInputSpec {
    /// Noise Reduction (`0.0..=100.0` %, or `0.0..=1.0` when `normalized: true`).
    pub noise_reduction: Option<f64>,
    /// Input Gain (`-24.0..=+24.0` dB, or `0.0..=1.0` when `normalized: true`).
    pub input_gain_db: Option<f64>,
    /// Bypass Input Gate (`true` = gate bypassed, `false` = gate active).
    pub bypass: Option<bool>,
    /// Per-scene (`A`..`H`) Noise Reduction values.
    pub noise_reduction_scenes: Option<Vec<f64>>,
    /// Per-scene (`A`..`H`) Input Gain dB values.
    pub input_gain_scenes: Option<Vec<f64>>,
    /// Per-scene (`A`..`H`) bypass states.
    pub bypass_scenes: Option<Vec<bool>>,
    /// If `true`, numeric values are already normalized `0.0..=1.0`.
    pub normalized: Option<bool>,
}

/// Lane output settings (`Lane Output Control` `#23000`, `Chain.output_control`).
#[derive(Debug, Clone, Default, Serialize, Deserialize, JsonSchema)]
pub struct LaneOutputSpec {
    /// Normalized lane volume (`0.0..=1.0`).
    pub volume: Option<f64>,
    /// Calibrated lane volume in dB (`-40.0..=+12.0` dB).
    pub volume_db: Option<f64>,
    /// Stereo pan (`0.0` = hard L, `0.5` = center, `1.0` = hard R).
    pub pan: Option<f64>,
    pub mute: Option<bool>,
    pub solo: Option<bool>,
    /// Per-scene (`A`..`H`) normalized volume values (`0.0..=1.0`).
    pub volume_scenes: Option<Vec<f64>>,
    /// Per-scene (`A`..`H`) volume values in dB (`-40.0..=+12.0` dB).
    pub volume_db_scenes: Option<Vec<f64>>,
    /// Per-scene (`A`..`H`) pan values (`0.0..=1.0`).
    pub pan_scenes: Option<Vec<f64>>,
    /// Per-scene (`A`..`H`) mute booleans.
    pub mute_scenes: Option<Vec<bool>>,
    /// Shorthand per-scene array (`Vec<bool>` -> `mute_scenes`, `Vec<f64>` -> `volume_scenes`).
    pub scenes: Option<LaneOutputScenes>,
}

/// Expression pedal assignment specification on a block parameter.
#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
pub struct BlockExpressionSpec {
    pub param: ParamSelector,
    /// `0` = clear, `1` = Exp 1 (CC#1), `2` = Exp 2 (CC#2).
    pub expression: i32,
    pub expr_min: Option<f64>,
    pub expr_max: Option<f64>,
}

/// Block specification inside a declarative `PresetChainSpec`.
#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
pub struct PresetBlockSpec {
    /// Grid column (`0..=7`).
    #[serde(alias = "column")]
    pub col: u32,
    /// Numeric model hash (e.g. `27`, `16005`) — optional if `model` name is given.
    #[serde(alias = "device_hash")]
    pub hash: Option<u32>,
    /// Catalog model name (e.g. `"Myth Drive"`) — resolved if `hash` is omitted.
    pub model: Option<String>,
    /// Display parameter values keyed by parameter index (`"0"`) or name (`"GAIN"`).
    pub params: Option<BTreeMap<String, f64>>,
    /// Per-scene display values (`A`..`H`, up to 8 floats) keyed by parameter index or name.
    pub scene_params: Option<BTreeMap<String, Vec<f64>>>,
    /// If `true`, `params` / `scene_params` are already normalized `0.0..=1.0`.
    pub normalized: Option<bool>,
    /// Static bypass state for the active scene.
    pub bypassed: Option<bool>,
    /// Per-scene (`A`..`H`) bypass flags.
    pub bypass_scenes: Option<Vec<bool>>,
    /// Expression pedal assignments for this block.
    pub expressions: Option<Vec<BlockExpressionSpec>>,
}

/// Signal-chain lane specification inside `PresetBuildSpec`.
#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
pub struct PresetChainSpec {
    #[serde(default)]
    pub row: u32,
    pub in_port: Option<u32>,
    pub out_port: Option<u32>,
    pub splitter: Option<SplitterSpec>,
    pub mixer: Option<MixerSpec>,
    pub lane_input: Option<LaneInputSpec>,
    pub lane_output: Option<LaneOutputSpec>,
    #[serde(default)]
    pub blocks: Vec<PresetBlockSpec>,
}

/// Stomp assignment inside `PresetBuildSpec`.
#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
pub struct StompAssignmentSpec {
    pub row: u32,
    pub column: u32,
    /// `"A"`..`"H"` or `"0"`..`"7"`.
    pub footswitch: String,
    /// `"primary"` (default) or `"secondary"` (CorOS 4.1+).
    pub kind: Option<String>,
    pub momentary: Option<bool>,
}

/// Complete declarative preset topology for `cortex_preset` (`action = "build"`).
#[derive(Debug, Clone, Default, Serialize, Deserialize, JsonSchema)]
pub struct PresetBuildSpec {
    /// Optional preset name (used if `save: true` is also passed).
    pub name: Option<String>,
    pub tempo: Option<u32>,
    pub default_scene: Option<u32>,
    pub scene_labels: Option<Vec<Option<String>>>,
    pub scene_colors: Option<Vec<Option<u32>>>,
    #[serde(default)]
    pub chains: Vec<PresetChainSpec>,
    pub stomp_assignments: Option<Vec<StompAssignmentSpec>>,
}

impl PresetBuildSpec {
    /// Lower a `PresetBuildSpec` into an ordered list of `PresetEditOp` operations.
    pub fn into_edit_ops(self) -> Vec<PresetEditOp> {
        let mut ops = Vec::new();
        for ch in self.chains {
            let row = ch.row;
            if ch.in_port.is_some() || ch.out_port.is_some() {
                ops.push(PresetEditOp::SetLaneRouting {
                    row,
                    in_port: ch.in_port,
                    out_port: ch.out_port,
                });
            }
            if let Some(sp) = ch.splitter {
                ops.push(PresetEditOp::SetSplit {
                    row,
                    split_col: sp.split_col,
                    mix_col: sp.mix_col,
                });
            }
            for blk in ch.blocks {
                let col = blk.col;
                let normalized = blk.normalized;
                ops.push(PresetEditOp::AddBlock {
                    row,
                    column: col,
                    device_hash: blk.hash,
                    model: blk.model,
                    params: blk.params,
                    normalized,
                });
                if let Some(scene_params) = blk.scene_params {
                    for (k, values) in scene_params {
                        ops.push(PresetEditOp::SetSceneParams {
                            row,
                            column: col,
                            param: ParamSelector::Name(k),
                            values,
                            device_hash: blk.hash,
                            normalized,
                        });
                    }
                }
                if blk.bypassed.is_some() || blk.bypass_scenes.is_some() {
                    ops.push(PresetEditOp::SetBypass {
                        row,
                        column: col,
                        bypassed: blk.bypassed,
                        scenes: blk.bypass_scenes,
                    });
                }
                if let Some(exprs) = blk.expressions {
                    for ex in exprs {
                        ops.push(PresetEditOp::AssignExpression {
                            row,
                            column: col,
                            param: ex.param,
                            expression: ex.expression,
                            expr_min: ex.expr_min,
                            expr_max: ex.expr_max,
                        });
                    }
                }
            }
            if let Some(mx) = ch.mixer {
                ops.push(PresetEditOp::SetMixer {
                    row,
                    column: mx.column,
                    level_a: mx.level_a,
                    pan_a: mx.pan_a,
                    level_b: mx.level_b,
                    pan_b: mx.pan_b,
                    phase: mx.phase,
                    mixer_level: mx.mixer_level,
                });
            }
            if let Some(li) = ch.lane_input {
                ops.push(PresetEditOp::SetLaneInput {
                    row,
                    noise_reduction: li.noise_reduction,
                    input_gain_db: li.input_gain_db,
                    bypass: li.bypass,
                    noise_reduction_scenes: li.noise_reduction_scenes,
                    input_gain_scenes: li.input_gain_scenes,
                    bypass_scenes: li.bypass_scenes,
                    normalized: li.normalized,
                });
            }
            if let Some(lo) = ch.lane_output {
                ops.push(PresetEditOp::SetLaneOutput {
                    row,
                    volume: lo.volume,
                    volume_db: lo.volume_db,
                    pan: lo.pan,
                    mute: lo.mute,
                    solo: lo.solo,
                    volume_scenes: lo.volume_scenes,
                    volume_db_scenes: lo.volume_db_scenes,
                    pan_scenes: lo.pan_scenes,
                    mute_scenes: lo.mute_scenes,
                    scenes: lo.scenes,
                });
            }
        }
        if let Some(stomps) = self.stomp_assignments {
            for st in stomps {
                ops.push(PresetEditOp::AssignStomp {
                    row: st.row,
                    column: st.column,
                    footswitch: st.footswitch,
                    kind: st.kind,
                    momentary: st.momentary,
                });
            }
        }
        if self.tempo.is_some()
            || self.default_scene.is_some()
            || self.scene_labels.is_some()
            || self.scene_colors.is_some()
        {
            ops.push(PresetEditOp::SetMeta {
                tempo: self.tempo,
                default_scene: self.default_scene,
                scene_labels: self.scene_labels,
                scene_colors: self.scene_colors,
            });
        }
        ops
    }
}

/// Atomic declarative edit operations supported by `cortex_preset` (`action = "edit"`).
#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
#[serde(tag = "op", rename_all = "snake_case")]
pub enum PresetEditOp {
    /// Place a device block at `(row, column)` and optionally set initial parameters.
    AddBlock {
        row: u32,
        column: u32,
        #[serde(alias = "hash")]
        device_hash: Option<u32>,
        model: Option<String>,
        params: Option<BTreeMap<String, f64>>,
        normalized: Option<bool>,
    },
    /// Remove the block at `(row, column)`.
    RemoveBlock {
        row: u32,
        column: u32,
    },
    /// Place a Neural Capture (`v1` or `v2`) block and bind an on-device capture by key or search query.
    AddCapture {
        row: u32,
        column: u32,
        capture_key: Option<String>,
        capture_name: Option<String>,
        version: Option<String>,
        query: Option<String>,
    },
    /// Place an IR Loader (`mono` or `stereo`) block and bind an on-device IR (`CIR_...`) by key or search query.
    AddIr {
        row: u32,
        column: u32,
        ir_key: Option<String>,
        ir_name: Option<String>,
        stereo: Option<bool>,
        query: Option<String>,
    },
    /// Configure or remove (`-1, -1`) parallel split & merge columns on `row`.
    #[serde(alias = "add_split")]
    SetSplit {
        row: u32,
        split_col: i32,
        #[serde(default = "default_neg_one")]
        mix_col: i32,
    },
    /// Collapse a lane's parallel split (`split_col = -1, mix_col = -1`).
    RemoveSplit {
        row: u32,
    },
    /// Set a block parameter (display units by default, taper-converted using the block's model).
    #[serde(alias = "set_parameter")]
    SetParam {
        row: u32,
        column: u32,
        param: ParamSelector,
        #[serde(alias = "display_value")]
        value: f64,
        device_hash: Option<u32>,
        normalized: Option<bool>,
    },
    /// Assign a parameter to scenes and set up to 8 per-scene (`A`..`H`) values.
    #[serde(alias = "set_parameter_scenes")]
    SetSceneParams {
        row: u32,
        column: u32,
        param: ParamSelector,
        values: Vec<f64>,
        device_hash: Option<u32>,
        normalized: Option<bool>,
    },
    /// Configure input/output port routing (`in_portid` / `out_portid`) for `row`.
    #[serde(alias = "lane_routing")]
    SetLaneRouting {
        row: u32,
        #[serde(alias = "in_portid")]
        in_port: Option<u32>,
        #[serde(alias = "out_portid")]
        out_port: Option<u32>,
    },
    /// Configure Input Gate Control (`Chain.input_control` `#28000`: `noise_reduction`, `input_gain_db`, `bypass`, and per-scene variants) on `row`.
    #[serde(alias = "lane_input")]
    SetLaneInput {
        row: u32,
        noise_reduction: Option<f64>,
        #[serde(alias = "input_gain")]
        input_gain_db: Option<f64>,
        bypass: Option<bool>,
        noise_reduction_scenes: Option<Vec<f64>>,
        input_gain_scenes: Option<Vec<f64>>,
        bypass_scenes: Option<Vec<bool>>,
        normalized: Option<bool>,
    },
    /// Configure Lane Output Control (`Chain.output_control` `#23000`: `volume` / `volume_db`, `pan`, `mute`, `solo`, plus per-scene `volume_scenes` / `volume_db_scenes` / `pan_scenes` / `mute_scenes` / `scenes`) on `row`.
    #[serde(alias = "lane_output")]
    SetLaneOutput {
        row: u32,
        volume: Option<f64>,
        volume_db: Option<f64>,
        pan: Option<f64>,
        mute: Option<bool>,
        solo: Option<bool>,
        volume_scenes: Option<Vec<f64>>,
        volume_db_scenes: Option<Vec<f64>>,
        pan_scenes: Option<Vec<f64>>,
        mute_scenes: Option<Vec<bool>>,
        scenes: Option<LaneOutputScenes>,
    },
    /// Configure parallel Mixer sub-block (`level_a`, `pan_a`, `level_b`, `pan_b`, `phase`, `mixer_level`).
    SetMixer {
        row: u32,
        column: Option<u32>,
        level_a: Option<f64>,
        pan_a: Option<f64>,
        level_b: Option<f64>,
        pan_b: Option<f64>,
        phase: Option<bool>,
        mixer_level: Option<f64>,
    },
    /// Set block bypass state on the current scene or per-scene (`scenes` array of up to 8 booleans).
    #[serde(alias = "set_block_bypass")]
    SetBypass {
        row: u32,
        column: u32,
        bypassed: Option<bool>,
        scenes: Option<Vec<bool>>,
    },
    /// Bind footswitch `A`..`H` (`0..=7`) to `(row, column)` (`primary` or CorOS 4.1 `secondary`).
    AssignStomp {
        row: u32,
        column: u32,
        footswitch: String,
        kind: Option<String>,
        momentary: Option<bool>,
    },
    /// Unbind footswitch `A`..`H` (`0..=7`) from `(row, column)`.
    UnassignStomp {
        row: u32,
        column: u32,
        footswitch: String,
    },
    /// Assign or clear (`expression = 0`) an expression pedal (`1` = Exp1/CC#1, `2` = Exp2/CC#2) on a parameter.
    AssignExpression {
        row: u32,
        column: u32,
        param: ParamSelector,
        expression: i32,
        expr_min: Option<f64>,
        expr_max: Option<f64>,
    },
    /// Set live preset metadata (`scene_labels`, `scene_colors`, `tempo`, `default_scene`).
    #[serde(alias = "set_preset_meta")]
    SetMeta {
        tempo: Option<u32>,
        default_scene: Option<u32>,
        scene_labels: Option<Vec<Option<String>>>,
        scene_colors: Option<Vec<Option<u32>>>,
    },
}

impl PresetEditOp {
    /// Static pre-flight validation before any wire delta is transmitted.
    pub fn validate(&self, catalog: &Catalog, version: ProtocolVersion) -> McpResult<()> {
        match self {
            Self::AddBlock {
                row,
                column,
                device_hash,
                model,
                ..
            } => {
                validate_grid_cell(*row, *column)?;
                match (device_hash, model) {
                    (Some(h), _) if *h > 0 => Ok(()),
                    (_, Some(m)) if resolve_model_hash(m, catalog).is_some() => Ok(()),
                    (_, Some(m)) => Err(McpAppError::InvalidParams(format!(
                        "no catalog model uniquely matches {m:?}; use `cortex_catalog` (`action: \"search\"`) to look up `device_hash`"
                    ))),
                    _ => Err(McpAppError::InvalidParams(
                        "`add_block` requires a non-zero `device_hash` or valid `model` name".into(),
                    )),
                }
            }
            Self::RemoveBlock { row, column } | Self::SetBypass { row, column, .. } => {
                validate_grid_cell(*row, *column)
            }
            Self::AddCapture {
                row,
                column,
                capture_key,
                query,
                ..
            } => {
                validate_grid_cell(*row, *column)?;
                if capture_key.as_deref().unwrap_or("").is_empty()
                    && query.as_deref().unwrap_or("").is_empty()
                {
                    return Err(McpAppError::InvalidParams(
                        "`add_capture` requires `capture_key` or `query`".into(),
                    ));
                }
                Ok(())
            }
            Self::AddIr {
                row,
                column,
                ir_key,
                query,
                ..
            } => {
                validate_grid_cell(*row, *column)?;
                if ir_key.as_deref().unwrap_or("").is_empty()
                    && query.as_deref().unwrap_or("").is_empty()
                {
                    return Err(McpAppError::InvalidParams(
                        "`add_ir` requires `ir_key` or `query`".into(),
                    ));
                }
                Ok(())
            }
            Self::SetSplit {
                row,
                split_col,
                mix_col,
            } => {
                validate_grid_row(*row)?;
                if *split_col < -1
                    || *split_col >= GRID_COLS as i32
                    || *mix_col < -1
                    || *mix_col >= GRID_COLS as i32
                {
                    return Err(McpAppError::InvalidParams(format!(
                        "split/mix columns ({split_col}, {mix_col}) must be in -1..=7"
                    )));
                }
                Ok(())
            }
            Self::RemoveSplit { row }
            | Self::SetLaneRouting { row, .. }
            | Self::SetLaneInput { row, .. }
            | Self::SetLaneOutput { row, .. }
            | Self::SetMixer { row, .. } => validate_grid_row(*row),
            Self::SetParam { row, column, .. } => validate_grid_cell(*row, *column),
            Self::SetSceneParams {
                row,
                column,
                values,
                ..
            } => {
                validate_grid_cell(*row, *column)?;
                if values.is_empty() || values.len() > SCENES {
                    return Err(McpAppError::InvalidParams(format!(
                        "`set_scene_params` requires 1..=8 values, got {}",
                        values.len()
                    )));
                }
                Ok(())
            }
            Self::AssignStomp {
                row,
                column,
                footswitch,
                kind,
                ..
            } => {
                validate_grid_cell(*row, *column)?;
                if parse_footswitch(footswitch).is_none() {
                    return Err(McpAppError::InvalidParams(format!(
                        "footswitch must be 'A'..'H' or '0'..'7', got {footswitch:?}"
                    )));
                }
                let k = kind.as_deref().unwrap_or("primary");
                if k != "primary" && k != "secondary" {
                    return Err(McpAppError::InvalidParams(format!(
                        "stomp kind must be 'primary' or 'secondary', got {k:?}"
                    )));
                }
                if k == "secondary" {
                    version.require("dual_footswitch", Some("Secondary footswitch assignments"))?;
                }
                Ok(())
            }
            Self::UnassignStomp {
                row,
                column,
                footswitch,
            } => {
                validate_grid_cell(*row, *column)?;
                if parse_footswitch(footswitch).is_none() {
                    return Err(McpAppError::InvalidParams(format!(
                        "footswitch must be 'A'..'H' or '0'..'7', got {footswitch:?}"
                    )));
                }
                Ok(())
            }
            Self::AssignExpression {
                row,
                column,
                expression,
                ..
            } => {
                validate_grid_cell(*row, *column)?;
                if !matches!(*expression, 0..=2) {
                    return Err(McpAppError::InvalidParams(format!(
                        "expression must be 0 (none), 1 (Exp 1 / CC#1), or 2 (Exp 2 / CC#2), got {expression}"
                    )));
                }
                Ok(())
            }
            Self::SetMeta { default_scene, .. } => {
                if let Some(ds) = default_scene
                    && *ds >= SCENES as u32
                {
                    return Err(McpAppError::InvalidParams(format!(
                        "default_scene {ds} out of range (0..=7)"
                    )));
                }
                Ok(())
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bank_labels_distinguish_full_qc_and_mini_atma() {
        assert_eq!(bank_label(0, Some("QC")), "1A");
        assert_eq!(bank_label(7, Some("QC")), "1H");
        assert_eq!(bank_label(9, Some("QC")), "2B");

        assert_eq!(bank_label(0, Some("ATMA")), "1A");
        assert_eq!(bank_label(3, Some("ATMA")), "1D");
        assert_eq!(bank_label(9, Some("ATMA")), "3B");
    }

    #[test]
    fn mode_and_footswitch_parsers_cover_all_hardware_ids() {
        assert_eq!(parse_mode_name("preset"), Some(0));
        assert_eq!(parse_mode_name("scene"), Some(1));
        assert_eq!(parse_mode_name("stomp"), Some(2));
        assert_eq!(parse_mode_name("preset+scene"), Some(3));
        assert_eq!(parse_mode_name("hybrid"), Some(6));
        assert_eq!(parse_mode_name("stomp/scene"), Some(8));
        assert_eq!(parse_mode_name("9"), None);

        assert_eq!(parse_footswitch("a"), Some(0));
        assert_eq!(parse_footswitch("H"), Some(7));
        assert_eq!(parse_footswitch("5"), Some(5));
        assert_eq!(parse_footswitch("I"), None);
        assert_eq!(parse_footswitch("8"), None);
    }

    #[test]
    fn param_selector_and_op_validation_enforce_bounds_and_4_1_gates() {
        let cat = Catalog::embedded();
        let od_idx = ParamSelector::Name("OVERDRIVE".into())
            .resolve(27, cat)
            .unwrap();
        assert_eq!(od_idx, 0);

        let myth_hash = resolve_model_hash("Myth Drive", cat).unwrap();
        let gain_idx = ParamSelector::Name("GAIN".into())
            .resolve(myth_hash, cat)
            .unwrap();
        assert_eq!(gain_idx, 0);

        let bad_cell = PresetEditOp::RemoveBlock { row: 4, column: 0 };
        assert!(bad_cell.validate(cat, ProtocolVersion::V4_1).is_err());

        let dual_stomp = PresetEditOp::AssignStomp {
            row: 0,
            column: 0,
            footswitch: "F".into(),
            kind: Some("secondary".into()),
            momentary: None,
        };
        assert!(dual_stomp.validate(cat, ProtocolVersion::V4_0).is_err());
        assert!(dual_stomp.validate(cat, ProtocolVersion::V4_1).is_ok());
    }
}

