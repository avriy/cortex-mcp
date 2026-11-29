//! Comprehensive end-to-end integration tests for `cortex-mcp`:
//! - Full MCP JSON-RPC 2.0 protocol over `tokio::io::duplex` + `serve_with_shutdown`
//! - Stateful `MockQuadCortex` hardware simulator over `qc_hid::MockHidIo` + `qc_proto`
//! - Deterministic `SyntheticAudioBackend` exercising `cortex_audio` (`CaptureCore`, BS.1770 LUFS,
//!   9-band spectrum, true-peak backoff, and closed-loop Gain `#16005` auto-leveling)
//! - Atomic `cortex_preset` (`edit` & `build`) rollback (`OpFault` + mid-batch USB disconnect `RecoveryPending`)
//! - Clean `stdin`-EOF and `SIGINT`/`SIGTERM` shutdown (`HidSession::shutdown()` + `Sampler::discard()`)

use std::collections::BTreeMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex as StdMutex};
use std::time::Duration;

use cortex_mcp::{
    AudioBackend, ControllerConfig, CortexMcpServer, LaneOutputScenes, ModeInput, ParamSelector,
    PresetBlockSpec, PresetBuildSpec, PresetChainSpec, PresetEditOp, QcAudioAction,
    QcAudioRequest, QcCatalogAction, QcCatalogRequest, QcController, QcDeviceAction,
    QcDeviceRequest, QcIoAction, QcIoRequest, QcPresetAction, QcPresetNavAction,
    QcPresetNavRequest, QcPresetRequest, QcSampleAction, SceneInput, SyntheticAudioBackend,
    TxState, serve_with_shutdown,
};
use qc_audio::{AudioBuffer, CaptureState};
use qc_hid::{
    BoundedReassembler, CMD_CONNECTION, CMD_CPU_LOAD, CMD_KEEP_ALIVE, HandshakeMode, HidIo,
    HidSession, MockHidIo, SessionConfig, SessionState, decode_wire_trailer, encode_wire_message,
};
use qc_proto::{
    Catalog, NAME_TO_CMD, ProtocolVersion, decode_json_message, encode_json_message, gzip_bytes,
};
use rmcp::model::CallToolResult;
use rmcp::service::QuitReason;
use serde_json::{Value as JsonValue, json};
use tokio::io::{AsyncBufReadExt, AsyncWriteExt, BufReader};
use tokio::sync::oneshot;

const DEFAULT_SETLIST: &str = "/media/p4/Presets/My Presets";

// ============================================================================
// Stateful Quad Cortex Hardware Simulator (`MockQuadCortex` over `MockHidIo`)
// ============================================================================

struct MockQcState {
    firmware: String,
    device_type: String,
    custom_name: String,
    mode: u32,
    available_modes: Vec<u32>,
    master_volume: f64,
    master_engaged: bool,
    selected_scene: u32,
    folder_key: String,
    position: u32,
    is_factory: bool,
    refuse_recall: bool,
    fail_next_grid_nack: bool,
    drop_next_version_reads: usize,
    drop_next_mode_reads: usize,
    working_grid: JsonValue,
    saved_presets: BTreeMap<(String, u32), (String, JsonValue)>,
    file_creates_received: usize,
    last_io_update: Option<JsonValue>,
    io_in_level: f64,
    io_in_zmode: f64,
    io_in_type: f64,
    global_eq_params: BTreeMap<i32, f64>,
    global_eq_bypassed: bool,
    selected_model_slot: Option<(i32, i32)>,
    model_presets: Vec<JsonValue>,
    next_user_preset_id: u32,
}

impl MockQcState {
    fn new(firmware: &str) -> Self {
        let myth_hash =
            cortex_mcp::preset::resolve_model_hash("Myth Drive", Catalog::embedded()).unwrap();
        let initial_grid = Self::make_preset_json("Lead Tone", 120, myth_hash, 0.5);
        let alt_grid = Self::make_preset_json("Rhythm Crunch", 120, myth_hash, 0.35);

        let mut saved = BTreeMap::new();
        saved.insert(
            (DEFAULT_SETLIST.to_string(), 0),
            ("Lead Tone".to_string(), initial_grid.clone()),
        );
        saved.insert(
            (DEFAULT_SETLIST.to_string(), 1),
            ("Rhythm Crunch".to_string(), alt_grid),
        );

        let mut eq = BTreeMap::new();
        eq.insert(0, 0.5);
        eq.insert(1, 0.5);

        Self {
            firmware: firmware.to_string(),
            device_type: "QC".to_string(),
            custom_name: "Studio QC".to_string(),
            mode: 0,
            available_modes: vec![0, 1, 2],
            master_volume: 0.5,
            master_engaged: true,
            selected_scene: 0,
            folder_key: DEFAULT_SETLIST.to_string(),
            position: 0,
            is_factory: false,
            refuse_recall: false,
            fail_next_grid_nack: false,
            drop_next_version_reads: 0,
            drop_next_mode_reads: 0,
            working_grid: initial_grid,
            saved_presets: saved,
            file_creates_received: 0,
            last_io_update: None,
            io_in_level: 0.25,
            io_in_zmode: 0.0,
            io_in_type: 0.0,
            global_eq_params: eq,
            global_eq_bypassed: true,
            selected_model_slot: None,
            model_presets: vec![
                json!({
                    "id": { "value": "fact-1", "is_factory": true, "hash": myth_hash },
                    "name": "Warm Klon",
                    "is_default": true,
                }),
                json!({
                    "id": { "value": "eq-flat", "is_factory": true, "hash": 4004 },
                    "name": "Studio Monitor Trim",
                    "is_default": false,
                }),
                json!({
                    "id": { "value": "io-default", "is_factory": true, "hash": 31000 },
                    "name": "Neural DSP Default",
                    "is_default": true,
                }),
            ],
            next_user_preset_id: 1,
        }
    }

    fn make_preset_json(name: &str, tempo: u32, col0_hash: u32, param0_norm: f64) -> JsonValue {
        let make_empty_chain = |r: u32, inp: u32, outp: u32| {
            let models: Vec<JsonValue> = (0..8)
                .map(|c| json!({ "hash": 0, "column": c, "params": [] }))
                .collect();
            json!({
                "row": r,
                "in_portid": inp,
                "out_portid": outp,
                "split_control_points": [{ "split": -1, "mix": -1 }],
                "models": models,
                "input_control": [{
                    "hash": 28000,
                    "column": 0,
                    "params": [
                        { "index": 0, "scene_mode": false, "param_values": [{ "float_value": 0.3 }] },
                        { "index": 1, "scene_mode": false, "param_values": [{ "float_value": 1.0 }] },
                        { "index": 2, "scene_mode": false, "param_values": [{ "float_value": 0.0 }] },
                        { "index": 3, "scene_mode": false, "param_values": [{ "float_value": 0.5 }] }
                    ]
                }],
                "output_control": [{
                    "hash": 23000,
                    "column": 0,
                    "params": [
                        { "index": 0, "param_values": [{ "float_value": 0.769231 }] },
                        { "index": 1, "param_values": [{ "float_value": 0.5 }] },
                        { "index": 2, "param_values": [{ "float_value": 0.0 }] },
                        { "index": 3, "param_values": [{ "float_value": 0.0 }] }
                    ]
                }],
                "mixer": [{
                    "hash": 11000,
                    "column": 0,
                    "params": [
                        { "index": 0, "param_values": [{ "float_value": 0.769231 }] },
                        { "index": 1, "param_values": [{ "float_value": 0.5 }] },
                        { "index": 2, "param_values": [{ "float_value": 0.769231 }] },
                        { "index": 3, "param_values": [{ "float_value": 0.5 }] },
                        { "index": 4, "param_values": [{ "float_value": 0.0 }] },
                        { "index": 5, "param_values": [{ "float_value": 0.769231 }] }
                    ]
                }]
            })
        };

        let mut row0 = make_empty_chain(0, 1, 19);
        if col0_hash > 0 {
            let param_count = Catalog::embedded()
                .lookup(col0_hash)
                .map_or(3, |m| m.parameters.len().max(1));
            let params: Vec<JsonValue> = (0..param_count)
                .map(|idx| {
                    let v = if idx == 0 { param0_norm } else { 0.5 };
                    json!({
                        "index": idx,
                        "scene_mode": false,
                        "param_values": [{ "float_value": v }]
                    })
                })
                .collect();
            row0["models"][0] = json!({
                "hash": col0_hash,
                "column": 0,
                "params": params,
            });
        }

        json!({
            "name": name,
            "tempo": tempo,
            "default_scene": 0,
            "scene_labels": ["Clean", "Crunch", "Lead", "Ambient", "", "", "", ""],
            "scene_colors": [1, 2, 3, 4, 0, 0, 0, 0],
            "stomp_mode_assignments": [],
            "stomp_is_momentary": {},
            "bypass": (0..4).map(|r| json!({
                "row": r,
                "colBypass": (0..8).map(|c| json!({
                    "column": c,
                    "sceneMode": false,
                    "sceneBypass": [{ "bypass": false }]
                })).collect::<Vec<_>>()
            })).collect::<Vec<_>>(),
            "chains": [
                row0,
                make_empty_chain(1, 0, 0),
                make_empty_chain(2, 0, 0),
                make_empty_chain(3, 0, 0),
            ]
        })
    }

    fn apply_grid_message(&mut self, msg: &JsonValue) {
        let action = msg
            .get("action")
            .and_then(JsonValue::as_str)
            .unwrap_or("UPDATE");
        let is_model_preset_load = msg.get("update_type").is_some_and(|v| {
            v.as_i64() == Some(1) || v.as_str() == Some("MODEL_PRESET")
        });
        let Some(preset_delta) = msg.get("preset") else {
            return;
        };

        if action == "DELETE" {
            if let Some(chains) = preset_delta.get("chains").and_then(JsonValue::as_array) {
                for ch in chains {
                    let r = ch.get("row").and_then(JsonValue::as_u64).unwrap_or(0) as usize;
                    if let Some(models) = ch.get("models").and_then(JsonValue::as_array) {
                        for m in models {
                            let c =
                                m.get("column").and_then(JsonValue::as_u64).unwrap_or(0) as usize;
                            if r < 4 && c < 8 {
                                self.working_grid["chains"][r]["models"][c] =
                                    json!({ "hash": 0, "column": c, "params": [] });
                            }
                        }
                    }
                }
            }
            if let Some(stomps) = preset_delta
                .get("stomp_mode_assignments")
                .and_then(JsonValue::as_array)
                && let Some(cur_stomps) = self.working_grid["stomp_mode_assignments"].as_array_mut()
            {
                for del in stomps {
                    let dr = del.get("row").and_then(JsonValue::as_u64).unwrap_or(0);
                    let dc = del.get("column").and_then(JsonValue::as_u64).unwrap_or(0);
                    let ds = del
                        .get("stomp_index")
                        .and_then(JsonValue::as_u64)
                        .unwrap_or(0);
                    cur_stomps.retain(|a| {
                        !(a.get("row").and_then(JsonValue::as_u64).unwrap_or(0) == dr
                            && a.get("column").and_then(JsonValue::as_u64).unwrap_or(0) == dc
                            && a.get("stomp_index")
                                .and_then(JsonValue::as_u64)
                                .unwrap_or(0)
                                == ds)
                    });
                }
            }
            return;
        }

        // Handle CorOS 4.1 `MODEL_PRESET` load (`update_type == MODEL_PRESET(1)`)
        if is_model_preset_load
            && let Some(chains) = preset_delta.get("chains").and_then(JsonValue::as_array)
            && let Some(ch0) = chains.first()
            && let Some(models) = ch0.get("models").and_then(JsonValue::as_array)
            && let Some(m0) = models.first()
        {
            let r = ch0.get("row").and_then(JsonValue::as_u64).unwrap_or(0) as usize;
            let c = m0.get("column").and_then(JsonValue::as_u64).unwrap_or(0) as usize;
            if let Some(params) = self.working_grid["chains"][r]["models"][c]["params"]
                .as_array_mut()
                && let Some(p0) = params.first_mut()
            {
                p0["param_values"] = json!([{ "float_value": 0.88 }]);
            }
            return;
        }

        if let Some(t) = preset_delta.get("tempo").and_then(JsonValue::as_u64)
            && t > 0
        {
            self.working_grid["tempo"] = json!(t);
        }
        if let Some(ds) = preset_delta
            .get("default_scene")
            .and_then(JsonValue::as_u64)
        {
            self.working_grid["default_scene"] = json!(ds);
        }

        if let Some(chains) = preset_delta.get("chains").and_then(JsonValue::as_array) {
            for (c_idx, ch) in chains.iter().enumerate() {
                let r = ch
                    .get("row")
                    .and_then(JsonValue::as_u64)
                    .map(|v| v as usize)
                    .unwrap_or(c_idx);
                if r >= 4 {
                    continue;
                }
                if let Some(ip) = ch.get("in_portid") {
                    self.working_grid["chains"][r]["in_portid"] = ip.clone();
                }
                if let Some(op) = ch.get("out_portid") {
                    self.working_grid["chains"][r]["out_portid"] = op.clone();
                }
                if let Some(scps) = ch.get("split_control_points") {
                    self.working_grid["chains"][r]["split_control_points"] = scps.clone();
                }

                for sub_field in ["output_control", "input_control", "mixer"] {
                    if let Some(subs) = ch.get(sub_field).and_then(JsonValue::as_array) {
                        for sub in subs {
                            if let Some(p_arr) = sub.get("params").and_then(JsonValue::as_array) {
                                let cur_scene = self.selected_scene as usize;
                                if let Some(dst_params) = self.working_grid["chains"][r]
                                    [sub_field][0]["params"]
                                    .as_array_mut()
                                {
                                    for p in p_arr {
                                        let pidx = p
                                            .get("index")
                                            .and_then(JsonValue::as_u64)
                                            .unwrap_or(0) as usize;
                                        if pidx >= dst_params.len() {
                                            continue;
                                        }
                                        let dst_p = &mut dst_params[pidx];
                                        if p.get("scene_mode")
                                            .and_then(JsonValue::as_bool)
                                            .unwrap_or(false)
                                        {
                                            dst_p["scene_mode"] = json!(true);
                                            let cur_v = dst_p
                                                .get("param_values")
                                                .and_then(JsonValue::as_array)
                                                .and_then(|a| a.first())
                                                .cloned()
                                                .unwrap_or_else(|| json!({ "float_value": 0.0 }));
                                            dst_p["param_values"] = json!(
                                                (0..8).map(|_| cur_v.clone()).collect::<Vec<_>>()
                                            );
                                        }
                                        if let Some(pvs) =
                                            p.get("param_values").and_then(JsonValue::as_array)
                                            && let Some(first_pv) = pvs.first()
                                        {
                                            let is_sc = dst_p
                                                .get("scene_mode")
                                                .and_then(JsonValue::as_bool)
                                                .unwrap_or(false);
                                            if is_sc && pvs.len() == 1 {
                                                if let Some(arr) =
                                                    dst_p["param_values"].as_array_mut()
                                                    && cur_scene < arr.len()
                                                {
                                                    arr[cur_scene] = first_pv.clone();
                                                }
                                            } else {
                                                dst_p["param_values"] = json!(pvs);
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                }

                if let Some(models) = ch.get("models").and_then(JsonValue::as_array) {
                    let is_full_row = models.len() == 8;
                    for (m_idx, m) in models.iter().enumerate() {
                        let col = if is_full_row {
                            m_idx
                        } else {
                            m.get("column").and_then(JsonValue::as_u64).unwrap_or(0) as usize
                        };
                        if col >= 8 {
                            continue;
                        }
                        let new_hash = m.get("hash").and_then(JsonValue::as_u64).unwrap_or(0) as u32;
                        if new_hash > 0 {
                            // Full snapshot restore carries its own `params`; single `add_block` initializes defaults.
                            let incoming_params = m
                                .get("params")
                                .and_then(JsonValue::as_array)
                                .cloned()
                                .unwrap_or_default();
                            let params = if !incoming_params.is_empty() {
                                incoming_params
                            } else {
                                let pcount = Catalog::embedded()
                                    .lookup(new_hash)
                                    .map_or(6, |entry| entry.parameters.len().max(1));
                                (0..pcount)
                                    .map(|idx| {
                                        let def_v =
                                            if new_hash == 16005 && idx == 0 {
                                                Catalog::embedded().to_norm(16005, 0, 0.0)
                                            } else {
                                                0.5
                                            };
                                        json!({
                                            "index": idx,
                                            "scene_mode": false,
                                            "param_values": [{ "float_value": def_v }]
                                        })
                                    })
                                    .collect()
                            };
                            self.working_grid["chains"][r]["models"][col] = json!({
                                "hash": new_hash,
                                "column": col,
                                "params": params,
                            });
                        } else if let Some(p_edits) =
                            m.get("params").and_then(JsonValue::as_array)
                        {
                            // Partial param / scene_mode / expression update on existing block.
                            let mut assign_bypass_scene = false;
                            let cur_scene = self.selected_scene as usize;
                            if let Some(dst_params) = self.working_grid["chains"][r]["models"][col]
                                ["params"]
                                .as_array_mut()
                            {
                                for pe in p_edits {
                                    let pidx = pe
                                        .get("index")
                                        .and_then(JsonValue::as_u64)
                                        .unwrap_or(0)
                                        as usize;
                                    // `pidx == dst_params.len()` is the block's per-scene bypass assignment!
                                    if pidx == dst_params.len()
                                        && pe
                                            .get("scene_mode")
                                            .and_then(JsonValue::as_bool)
                                            .unwrap_or(false)
                                    {
                                        assign_bypass_scene = true;
                                        continue;
                                    }
                                    while dst_params.len() <= pidx {
                                        dst_params.push(json!({
                                            "index": dst_params.len(),
                                            "scene_mode": false,
                                            "param_values": [{ "float_value": 0.0 }]
                                        }));
                                    }
                                    let dst_p = &mut dst_params[pidx];
                                    if pe
                                        .get("scene_mode")
                                        .and_then(JsonValue::as_bool)
                                        .unwrap_or(false)
                                    {
                                        dst_p["scene_mode"] = json!(true);
                                        let cur_v = dst_p
                                            .get("param_values")
                                            .and_then(JsonValue::as_array)
                                            .and_then(|a| a.first())
                                            .cloned()
                                            .unwrap_or_else(|| json!({ "float_value": 0.5 }));
                                        dst_p["param_values"] =
                                            json!((0..8).map(|_| cur_v.clone()).collect::<Vec<_>>());
                                    }
                                    if let Some(exp) = pe.get("expression") {
                                        dst_p["expression"] = exp.clone();
                                    } else if pe.get("expression_min").is_some()
                                        || pe.get("expression_max").is_some()
                                    {
                                        // Proto3 omits `expression = 0` when clearing!
                                        dst_p["expression"] = json!(0);
                                    }
                                    if let Some(emin) = pe.get("expression_min") {
                                        dst_p["expression_min"] = emin.clone();
                                    }
                                    if let Some(emax) = pe.get("expression_max") {
                                        dst_p["expression_max"] = emax.clone();
                                    }
                                    if let Some(pvs) =
                                        pe.get("param_values").and_then(JsonValue::as_array)
                                        && let Some(first_pv) = pvs.first()
                                    {
                                        let is_scene = dst_p
                                            .get("scene_mode")
                                            .and_then(JsonValue::as_bool)
                                            .unwrap_or(false);
                                        if is_scene && pvs.len() == 1 {
                                            if let Some(arr) =
                                                dst_p["param_values"].as_array_mut()
                                                && cur_scene < arr.len()
                                            {
                                                arr[cur_scene] = first_pv.clone();
                                            }
                                        } else {
                                            dst_p["param_values"] = json!(pvs);
                                        }
                                    }
                                }
                            }
                            if assign_bypass_scene {
                                self.working_grid["bypass"][r]["colBypass"][col]["sceneMode"] =
                                    json!(true);
                                self.working_grid["bypass"][r]["colBypass"][col]["sceneBypass"] =
                                    json!((0..8)
                                        .map(|_| json!({ "bypass": false }))
                                        .collect::<Vec<_>>());
                            }
                        }
                    }
                }
            }
        }

        if let Some(bypasses) = preset_delta.get("bypass").and_then(JsonValue::as_array) {
            for (b_idx, b) in bypasses.iter().enumerate() {
                let r = b
                    .get("row")
                    .and_then(JsonValue::as_u64)
                    .map(|v| v as usize)
                    .unwrap_or(b_idx);
                if let Some(cols) = b.get("colBypass").and_then(JsonValue::as_array) {
                    for (c_idx, cb) in cols.iter().enumerate() {
                        let c = cb
                            .get("column")
                            .and_then(JsonValue::as_u64)
                            .map(|v| v as usize)
                            .unwrap_or(c_idx);
                        if r < 4
                            && c < 8
                            && let Some(sbs) =
                                cb.get("sceneBypass").and_then(JsonValue::as_array)
                            && !sbs.is_empty()
                        {
                            let is_scene = self.working_grid["bypass"][r]["colBypass"][c]
                                ["sceneMode"]
                                .as_bool()
                                .unwrap_or(false);
                            if is_scene && sbs.len() == 1 {
                                let sc = self.selected_scene as usize;
                                self.working_grid["bypass"][r]["colBypass"][c]["sceneBypass"][sc] =
                                    sbs[0].clone();
                            } else {
                                self.working_grid["bypass"][r]["colBypass"][c]["sceneBypass"] =
                                    json!(sbs);
                            }
                        }
                    }
                }
            }
        }

        if let Some(stomps) = preset_delta
            .get("stomp_mode_assignments")
            .and_then(JsonValue::as_array)
        {
            if preset_delta.get("chains").is_some() && stomps.is_empty() {
                // Full snapshot restore
                self.working_grid["stomp_mode_assignments"] = json!([]);
            } else if let Some(cur) = self.working_grid["stomp_mode_assignments"].as_array_mut() {
                for st in stomps {
                    let r = st.get("row").and_then(JsonValue::as_u64).unwrap_or(0);
                    let c = st.get("column").and_then(JsonValue::as_u64).unwrap_or(0);
                    let kind = st
                        .get("type")
                        .and_then(JsonValue::as_str)
                        .unwrap_or("PRIMARY");
                    cur.retain(|existing| {
                        !(existing.get("row").and_then(JsonValue::as_u64).unwrap_or(0) == r
                            && existing
                                .get("column")
                                .and_then(JsonValue::as_u64)
                                .unwrap_or(0)
                                == c
                            && existing
                                .get("type")
                                .and_then(JsonValue::as_str)
                                .unwrap_or("PRIMARY")
                                == kind)
                    });
                    cur.push(st.clone());
                }
            }
        }

        if let Some(mom) = preset_delta.get("stomp_is_momentary") {
            self.working_grid["stomp_is_momentary"] = mom.clone();
        }
    }
}

struct MockHarness {
    io: Arc<MockHidIo>,
    state: Arc<StdMutex<MockQcState>>,
    audio: Arc<SyntheticAudioBackend>,
    saw_disconnect_frame: Arc<AtomicBool>,
    server: CortexMcpServer,
}

impl MockHarness {
    fn new(firmware: &str) -> Self {
        let io = Arc::new(MockHidIo::new());
        let state = Arc::new(StdMutex::new(MockQcState::new(firmware)));
        let audio = Arc::new(SyntheticAudioBackend::new());
        let saw_disconnect_frame = Arc::new(AtomicBool::new(false));

        // Wire `SyntheticAudioBackend`'s reamp output to the live preset + Gain block `#16005` on `MockQcState`!
        let state_for_audio = Arc::clone(&state);
        audio.set_reamp_fn(move |stim: &AudioBuffer| {
            let st = state_for_audio.lock().unwrap();
            let preset_name = st.working_grid["name"].as_str().unwrap_or("");
            // Base gain: "Lead Tone" plays around -22 LUFS; "Rhythm Crunch" is -6 dB quieter (-28 LUFS).
            let base_offset_db = if preset_name == "Rhythm Crunch" {
                -10.0
            } else {
                -4.0
            };
            let gain_col = cortex_mcp::preset::find_gain_block_col(&st.working_grid, 0);
            let trim_db = gain_col
                .map(|col| {
                    cortex_mcp::preset::read_gain_trim_db(
                        &st.working_grid,
                        0,
                        col,
                        Catalog::embedded(),
                    )
                })
                .unwrap_or(0.0);
            let total_gain = 10.0_f64.powf((base_offset_db + trim_db) / 20.0) as f32;
            let scaled: Vec<f32> = stim.samples.iter().map(|&s| s * total_gain).collect();
            Ok(AudioBuffer::new(scaled, stim.channels, stim.sample_rate))
        });

        // Attach deterministic protobuf wire responder to `MockHidIo::set_on_write`.
        let out_reasm = Arc::new(StdMutex::new(BoundedReassembler::default()));
        let state_cb = Arc::clone(&state);
        let saw_disc_cb = Arc::clone(&saw_disconnect_frame);

        io.set_on_write(Some(move |mock: &MockHidIo, _rid: u8, rpt: &[u8]| {
            let mut reasm = out_reasm.lock().unwrap();
            let Ok(Some(raw_frame)) = reasm.feed(rpt, true) else {
                return;
            };
            let Ok((cmd, payload, _)) = decode_wire_trailer(&raw_frame) else {
                return;
            };
            if cmd == CMD_KEEP_ALIVE {
                return;
            }
            if cmd == CMD_CONNECTION {
                if payload.is_empty() {
                    saw_disc_cb.store(true, Ordering::SeqCst);
                }
                return;
            }

            let mut st = state_cb.lock().unwrap();
            let proto_ver = ProtocolVersion::from_firmware(&st.firmware);
            let Ok((_, msg, _)) = decode_json_message(&raw_frame, proto_ver) else {
                return;
            };
            let req_id = msg.get("request_id").and_then(JsonValue::as_u64).unwrap_or(0);
            let action = msg
                .get("action")
                .and_then(JsonValue::as_str)
                .unwrap_or("CREATE");

            let push_reply = |reply_cmd: u16, body: JsonValue, gzip: bool| {
                let wire = encode_json_message(reply_cmd, &body, proto_ver)
                    .expect("mock reply JSON must match protobuf descriptor");
                if gzip {
                    let (_, pb, _) = decode_wire_trailer(&wire).unwrap();
                    let gz = gzip_bytes(pb);
                    let gz_wire = encode_wire_message(reply_cmd, &gz, 0x4242);
                    mock.push_rx_wire_message(&gz_wire);
                } else {
                    mock.push_rx_wire_message(&wire);
                }
            };

            match cmd {
                c if c == NAME_TO_CMD["Version"] => {
                    if action == "READ" {
                        if st.drop_next_version_reads > 0 {
                            st.drop_next_version_reads -= 1;
                            return;
                        }
                        push_reply(
                            c,
                            json!({
                                "action": "UPDATE",
                                "request_id": req_id,
                                "zenos_git_hash": st.firmware,
                                "app_fw_version": "d14e",
                                "custom_name": st.custom_name,
                                "device_type": st.device_type,
                                "device_serial_number": "QC-TEST-001",
                            }),
                            false,
                        );
                    }
                }
                c if c == NAME_TO_CMD["Mode"] => {
                    if action == "UPDATE" {
                        if let Some(am) = msg
                            .get("available_modes")
                            .and_then(|o| o.get("modes"))
                            .and_then(JsonValue::as_array)
                        {
                            st.available_modes = am
                                .iter()
                                .filter_map(|v| v.as_u64().map(|x| x as u32))
                                .collect();
                        }
                        if let Some(m) = msg.get("mode").and_then(JsonValue::as_u64) {
                            st.mode = m as u32;
                        }
                    } else if action == "READ" {
                        if st.drop_next_mode_reads > 0 {
                            st.drop_next_mode_reads -= 1;
                            return;
                        }
                        push_reply(
                            c,
                            json!({
                                "action": "UPDATE",
                                "request_id": req_id,
                                "mode": st.mode,
                                "available_modes": { "modes": st.available_modes },
                            }),
                            false,
                        );
                    }
                }
                c if c == NAME_TO_CMD["MasterVolume"] => {
                    if action == "UPDATE" {
                        st.master_volume = msg.get("volume").and_then(JsonValue::as_f64).unwrap_or(0.0);
                        st.master_engaged =
                            msg.get("engaged").and_then(JsonValue::as_bool).unwrap_or(false);
                    }
                }
                c if c == NAME_TO_CMD["Scene"] => {
                    if action == "UPDATE" {
                        st.selected_scene = msg
                            .get("selected_scene")
                            .and_then(JsonValue::as_u64)
                            .unwrap_or(0) as u32;
                    } else if action == "READ" {
                        push_reply(
                            c,
                            json!({
                                "action": "UPDATE",
                                "request_id": req_id,
                                "selected_scene": st.selected_scene,
                            }),
                            false,
                        );
                    }
                }
                c if c == NAME_TO_CMD["SceneLabel"] => {
                    if action == "UPDATE" {
                        let idx = msg.get("index").and_then(JsonValue::as_u64).unwrap_or(0) as usize;
                        let lbl = msg.get("label").and_then(JsonValue::as_str).unwrap_or("");
                        if idx < 8 {
                            st.working_grid["scene_labels"][idx] = json!(lbl);
                        }
                    }
                }
                c if c == NAME_TO_CMD["SceneColor"] => {
                    if action == "UPDATE" {
                        let idx = msg.get("index").and_then(JsonValue::as_u64).unwrap_or(0) as usize;
                        let col = msg.get("color").and_then(JsonValue::as_u64).unwrap_or(0);
                        if idx < 8 {
                            st.working_grid["scene_colors"][idx] = json!(col);
                        }
                    }
                }
                c if c == NAME_TO_CMD["SetlistPosition"] => {
                    if action == "UPDATE" {
                        if !st.refuse_recall {
                            let fk = msg
                                .get("folder_key")
                                .and_then(JsonValue::as_str)
                                .unwrap_or("");
                            if !fk.is_empty() {
                                st.folder_key = fk.to_string();
                                st.position = msg
                                    .get("position")
                                    .and_then(JsonValue::as_u64)
                                    .unwrap_or(0) as u32;
                                st.is_factory = msg
                                    .get("is_factory")
                                    .and_then(JsonValue::as_bool)
                                    .unwrap_or(false);
                                if let Some((_, saved_bp)) =
                                    st.saved_presets.get(&(st.folder_key.clone(), st.position))
                                {
                                    st.working_grid = saved_bp.clone();
                                } else {
                                    st.working_grid =
                                        MockQcState::make_preset_json("", 120, 0, 0.0);
                                }
                            }
                        }
                    } else if action == "READ" {
                        push_reply(
                            c,
                            json!({
                                "action": "UPDATE",
                                "request_id": req_id,
                                "folder_key": st.folder_key,
                                "position": st.position,
                                "is_factory": st.is_factory,
                            }),
                            false,
                        );
                    }
                }
                c if c == NAME_TO_CMD["RecallPreset"] => {
                    if action == "READ" {
                        // Send gzipped multi-chunk RecallPreset reply just like physical QC!
                        push_reply(
                            c,
                            json!({
                                "action": "UPDATE",
                                "request_id": req_id,
                                "preset": st.working_grid,
                            }),
                            true,
                        );
                    }
                }
                c if c == NAME_TO_CMD["Grid"] => {
                    if st.fail_next_grid_nack {
                        st.fail_next_grid_nack = false;
                        push_reply(
                            NAME_TO_CMD["GenericError"],
                            json!({ "request_id": req_id, "error_code": 0 }),
                            false,
                        );
                    } else {
                        st.apply_grid_message(&msg);
                    }
                }
                c if c == NAME_TO_CMD["File"] => {
                    if action == "READ" {
                        // Stream Presets (0), IRs (1), and Captures (2) folders!
                        let mut preset_files = Vec::new();
                        for idx in 0..4u32 {
                            let name = st
                                .saved_presets
                                .get(&(DEFAULT_SETLIST.to_string(), idx))
                                .map(|(n, _)| n.clone())
                                .unwrap_or_default();
                            preset_files.push(json!({
                                "index": 0, // whole-read rule: array index IS slot!
                                "name": name,
                                "key": if name.is_empty() { String::new() } else { format!("{DEFAULT_SETLIST}/{name}.pb") },
                            }));
                        }
                        push_reply(
                            c,
                            json!({
                                "action": "UPDATE",
                                "type": 0,
                                "folder": {
                                    "key": DEFAULT_SETLIST,
                                    "name": "My Presets",
                                    "is_factory": false,
                                    "files": preset_files,
                                }
                            }),
                            false,
                        );
                        push_reply(
                            c,
                            json!({
                                "action": "UPDATE",
                                "type": 1,
                                "folder": {
                                    "key": "/media/p4/IRs/User",
                                    "name": "User IRs",
                                    "is_factory": false,
                                    "files": [{
                                        "name": "UK 412 Greenback",
                                        "key": "CIR_412GREENBACK001",
                                    }]
                                }
                            }),
                            false,
                        );
                        push_reply(
                            c,
                            json!({
                                "action": "UPDATE",
                                "type": 2,
                                "folder": {
                                    "key": "/media/p4/Captures/User",
                                    "name": "My Captures",
                                    "is_factory": false,
                                    "files": [{
                                        "name": "Friedman BE100 Lead",
                                        "key": "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef",
                                    }]
                                }
                            }),
                            false,
                        );
                    } else if action == "CREATE" {
                        st.file_creates_received += 1;
                        if let Some(fo) = msg.get("folder")
                            && let Some(fk) = fo.get("key").and_then(JsonValue::as_str)
                            && let Some(files) = fo.get("files").and_then(JsonValue::as_array)
                            && let Some(f0) = files.first()
                        {
                            let idx = f0.get("index").and_then(JsonValue::as_i64).unwrap_or(0) as u32;
                            let name = f0
                                .get("name")
                                .and_then(JsonValue::as_str)
                                .unwrap_or("")
                                .to_string();
                            st.working_grid["name"] = json!(name);
                            let saved_copy = st.working_grid.clone();
                            st.saved_presets
                                .insert((fk.to_string(), idx), (name, saved_copy));
                        }
                    }
                }
                c if c == NAME_TO_CMD["IOMeter"] => {
                    if action == "CREATE" {
                        push_reply(
                            c,
                            json!({
                                "action": "UPDATE",
                                "request_id": 0,
                                "input_1": 0.25,
                                "xlr_1": 0.5,
                                "xlr_2": 0.5,
                                "xlr_1_limiter": 0.0,
                                "hp_limiter_active": false,
                            }),
                            false,
                        );
                    }
                }
                c if c == NAME_TO_CMD["GlobalTempo"] => {
                    if action == "READ" {
                        push_reply(
                            c,
                            json!({
                                "action": "UPDATE",
                                "request_id": req_id,
                                "params": [{ "index": 0, "param_values": [{ "float_value": 0.42 }] }],
                            }),
                            false,
                        );
                    }
                }
                c if c == NAME_TO_CMD["GeneralSettings"] => {
                    if action == "READ" {
                        let mut body = json!({
                            "action": "UPDATE",
                            "request_id": req_id,
                            "midi_channel": 1,
                        });
                        if proto_ver == ProtocolVersion::V4_1
                            && let Some(obj) = body.as_object_mut()
                        {
                            obj.insert("external_midi_clock_tempo".into(), json!(128.0));
                            obj.insert("external_midi_clock_out_of_range".into(), json!(false));
                        }
                        push_reply(c, body, false);
                    }
                }
                c if c == NAME_TO_CMD["IOSettings"] => {
                    if action == "READ" {
                        push_reply(
                            c,
                            json!({
                                "action": "UPDATE",
                                "request_id": req_id,
                                "xlr1_2_linked": true,
                                "out3_4_linked": false,
                                "settings": {
                                    "in_port": [{
                                        "input_port_id": 1,
                                        "level": st.io_in_level,
                                        "input_zmode": st.io_in_zmode,
                                        "input_type": st.io_in_type,
                                        "ground_lift": 0.0,
                                        "plugged": true,
                                    }],
                                    "out_port": [{
                                        "output_port_id": 1,
                                        "level": 0.8,
                                        "mute": false,
                                        "ground_lift": 0.0,
                                        "plugged": true,
                                    }],
                                    "hp_port": { "level": 0.6, "plugged": true },
                                    "usb_port": { "level": 0.5, "dry_wet": 1.0 },
                                }
                            }),
                            false,
                        );
                    } else if action == "UPDATE" {
                        st.last_io_update = Some(msg.clone());
                        if msg.get("preset_to_load").is_some() {
                            st.io_in_level = 0.0;
                            st.io_in_zmode = 0.5;
                        }
                        if let Some(in_ports) = msg
                            .get("settings")
                            .and_then(|s| s.get("in_port"))
                            .and_then(JsonValue::as_array)
                            && let Some(p0) = in_ports.first()
                        {
                            if let Some(l) = p0.get("level").and_then(JsonValue::as_f64) {
                                st.io_in_level = l;
                            }
                            if let Some(z) = p0.get("input_zmode").and_then(JsonValue::as_f64) {
                                st.io_in_zmode = z;
                            }
                            if let Some(t) = p0.get("input_type").and_then(JsonValue::as_f64) {
                                st.io_in_type = t;
                            }
                        }
                    }
                }
                c if c == NAME_TO_CMD["GlobalEQ"] => {
                    if action == "READ" {
                        let params: Vec<JsonValue> = st
                            .global_eq_params
                            .iter()
                            .map(|(&idx, &val)| json!({ "parameter_index": idx, "value": val }))
                            .collect();
                        push_reply(
                            c,
                            json!({
                                "action": "UPDATE",
                                "request_id": req_id,
                                "parameters": params,
                                "bypassed": st.global_eq_bypassed,
                            }),
                            false,
                        );
                    } else if action == "UPDATE" {
                        if msg.get("model_preset_to_load").is_some() {
                            st.global_eq_params.insert(0, 0.72);
                            st.global_eq_bypassed = false;
                        }
                        if let Some(arr) = msg.get("parameters").and_then(JsonValue::as_array) {
                            for p in arr {
                                let idx = p
                                    .get("parameter_index")
                                    .and_then(JsonValue::as_i64)
                                    .unwrap_or(0) as i32;
                                let val = p.get("value").and_then(JsonValue::as_f64).unwrap_or(0.0);
                                st.global_eq_params.insert(idx, val);
                            }
                        }
                        if let Some(b) = msg.get("bypassed").and_then(JsonValue::as_bool) {
                            st.global_eq_bypassed = b;
                        }
                    }
                }
                c if c == NAME_TO_CMD["RecentsFavorites"] => {
                    if action == "READ" {
                        let is_fav = msg
                            .get("is_favorites")
                            .and_then(JsonValue::as_bool)
                            .unwrap_or(false);
                        let item_name = if is_fav {
                            "Favorite Lead"
                        } else {
                            "Recent Rhythm"
                        };
                        push_reply(
                            c,
                            json!({
                                "action": "UPDATE",
                                "request_id": req_id,
                                "is_favorites": is_fav,
                                "items": [{
                                    "name": item_name,
                                    "folder_key": DEFAULT_SETLIST,
                                    "folder_name": "My Presets",
                                    "is_factory": false,
                                    "is_plugin": false,
                                }]
                            }),
                            false,
                        );
                    }
                }
                c if proto_ver == ProtocolVersion::V4_1 && c == NAME_TO_CMD["ModelPreset"] => {
                    if action == "READ" {
                        push_reply(
                            c,
                            json!({
                                "action": "UPDATE",
                                "request_id": req_id,
                                "presets": st.model_presets,
                            }),
                            true,
                        );
                    } else if action == "DELETE" {
                        if let Some(arr) = msg.get("presets").and_then(JsonValue::as_array)
                            && let Some(p0) = arr.first()
                            && let Some(id_val) = p0
                                .get("id")
                                .and_then(|o| o.get("value"))
                                .and_then(JsonValue::as_str)
                        {
                            st.model_presets.retain(|existing| {
                                existing
                                    .get("id")
                                    .and_then(|o| o.get("value"))
                                    .and_then(JsonValue::as_str)
                                    != Some(id_val)
                            });
                        }
                    } else {
                        // CREATE (0): either `select_model_slot` or `save_model_preset`
                        if msg.get("loaded_row").is_some() || msg.get("loaded_column").is_some() {
                            let lr = msg.get("loaded_row").and_then(JsonValue::as_i64).unwrap_or(0)
                                as i32;
                            let lc = msg
                                .get("loaded_column")
                                .and_then(JsonValue::as_i64)
                                .unwrap_or(0) as i32;
                            st.selected_model_slot = Some((lr, lc));
                            push_reply(
                                c,
                                json!({
                                    "action": "UPDATE",
                                    "request_id": req_id,
                                    "loaded_preset_id": {
                                        "value": "SpecialFactoryModelPresetID",
                                        "is_factory": true,
                                        "hash": 27,
                                    }
                                }),
                                false,
                            );
                        } else if let Some(arr) = msg.get("presets").and_then(JsonValue::as_array)
                            && let Some(p0) = arr.first()
                        {
                            // Only accept save if `select_model_slot` was sent first (real QC rule)!
                            if st.selected_model_slot.is_some() {
                                let new_id = format!("user-{}", st.next_user_preset_id);
                                st.next_user_preset_id += 1;
                                let hash = p0
                                    .get("id")
                                    .and_then(|o| o.get("hash"))
                                    .and_then(JsonValue::as_u64)
                                    .unwrap_or(0);
                                let name =
                                    p0.get("name").and_then(JsonValue::as_str).unwrap_or("");
                                let is_def = p0
                                    .get("is_default")
                                    .and_then(JsonValue::as_bool)
                                    .unwrap_or(false);
                                let entry = json!({
                                    "id": { "value": new_id, "is_factory": false, "hash": hash },
                                    "name": name,
                                    "is_default": is_def,
                                });
                                st.model_presets.push(entry.clone());
                                push_reply(
                                    c,
                                    json!({
                                        "action": "UPDATE",
                                        "request_id": req_id,
                                        "presets": [entry],
                                    }),
                                    false,
                                );
                            }
                        }
                    }
                }
                _ => {}
            }
        }));

        let session_cfg = SessionConfig {
            handshake: HandshakeMode::CortexControl {
                subscribe_live_state: false,
            },
            handshake_version_timeout: Duration::from_millis(40),
            liveness_probe_timeout: Duration::from_millis(60),
            heartbeat_interval: Duration::from_millis(50),
            rx_poll_interval: Duration::from_millis(2),
            reconnect_initial_backoff: Duration::from_millis(20),
            reconnect_max_backoff: Duration::from_millis(80),
            max_reconnect_attempts: Some(5),
            disconnect_drain_delay: Duration::ZERO,
            default_request_timeout: Duration::from_millis(250),
            ..SessionConfig::default()
        };

        let session = HidSession::new(io.clone(), session_cfg);
        let controller = QcController::new(
            session,
            audio.clone(),
            ControllerConfig::fast_for_tests(),
        );
        let server = CortexMcpServer::new(controller);

        Self {
            io,
            state,
            audio,
            saw_disconnect_frame,
            server,
        }
    }

    fn push_cpu_telemetry(&self, total_percent: f64) {
        let ver = ProtocolVersion::V4_1;
        let wire = encode_json_message(
            CMD_CPU_LOAD,
            &json!({
                "action": "UPDATE",
                "request_id": 0,
                "cpu_total_load": total_percent,
                "chains": [{
                    "columns": [
                        { "cpu_load": 0.14, "is_on_core2": false },
                        { "cpu_load": 0.52, "is_on_core2": true }
                    ]
                }]
            }),
            ver,
        )
        .unwrap();
        self.io.push_rx_wire_message(&wire);
    }
}

fn parse_tool_json(res: &CallToolResult) -> JsonValue {
    let text = res
        .content
        .first()
        .and_then(|c| match &c.raw {
            rmcp::model::RawContent::Text(t) => Some(t.text.as_str()),
            _ => None,
        })
        .expect("CallToolResult must carry text JSON");
    serde_json::from_str(text).expect("tool output must be valid JSON")
}

// ============================================================================
// Tests
// ============================================================================

#[tokio::test]
async fn mcp_jsonrpc_over_duplex_exposes_6_object_schema_tools_and_shuts_down_on_eof() {
    let harness = MockHarness::new("4.1.0");
    let (client_io, server_io) = tokio::io::duplex(65_536);

    let srv_clone = harness.server.clone();
    let server_task = tokio::spawn(async move {
        serve_with_shutdown(srv_clone, server_io, std::future::pending::<()>()).await
    });

    let (read_half, mut write_half) = tokio::io::split(client_io);
    let mut lines = BufReader::new(read_half).lines();

    // 1. MCP `initialize`
    let init_req = json!({
        "jsonrpc": "2.0",
        "id": 1,
        "method": "initialize",
        "params": {
            "protocolVersion": "2024-11-05",
            "capabilities": {},
            "clientInfo": { "name": "test-client", "version": "1.0.0" }
        }
    });
    write_half
        .write_all(format!("{init_req}\n").as_bytes())
        .await
        .unwrap();
    let init_line = lines.next_line().await.unwrap().unwrap();
    let init_resp: JsonValue = serde_json::from_str(&init_line).unwrap();
    assert_eq!(init_resp["result"]["serverInfo"]["name"], "cortex-mcp");

    // 2. `notifications/initialized`
    let inited = json!({
        "jsonrpc": "2.0",
        "method": "notifications/initialized"
    });
    write_half
        .write_all(format!("{inited}\n").as_bytes())
        .await
        .unwrap();

    // 3. `tools/list` -> verify exact 6 consolidated tools + root `"type": "object"` schemas
    let list_req = json!({
        "jsonrpc": "2.0",
        "id": 2,
        "method": "tools/list",
        "params": {}
    });
    write_half
        .write_all(format!("{list_req}\n").as_bytes())
        .await
        .unwrap();
    let list_line = lines.next_line().await.unwrap().unwrap();
    let list_resp: JsonValue = serde_json::from_str(&list_line).unwrap();
    let tools = list_resp["result"]["tools"].as_array().unwrap();
    assert_eq!(tools.len(), 6);

    let mut names: Vec<&str> = tools.iter().map(|t| t["name"].as_str().unwrap()).collect();
    names.sort_unstable();
    assert_eq!(
        names,
        vec![
            "cortex_audio",
            "cortex_catalog",
            "cortex_device",
            "cortex_io",
            "cortex_preset",
            "cortex_preset_nav"
        ]
    );
    for tool in tools {
        assert_eq!(
            tool["inputSchema"]["type"], "object",
            "tool {} root inputSchema must have type=object",
            tool["name"]
        );
        let req_fields = tool["inputSchema"]["required"].as_array().unwrap();
        assert!(
            req_fields.iter().any(|v| v.as_str() == Some("action")),
            "tool {} must require `action`",
            tool["name"]
        );
    }

    // 4. Connect USB-HID and arm audio sampler over JSON-RPC `tools/call`
    let conn_call = json!({
        "jsonrpc": "2.0",
        "id": 3,
        "method": "tools/call",
        "params": {
            "name": "cortex_device",
            "arguments": { "action": "connect" }
        }
    });
    write_half
        .write_all(format!("{conn_call}\n").as_bytes())
        .await
        .unwrap();
    let conn_line = lines.next_line().await.unwrap().unwrap();
    let conn_resp: JsonValue = serde_json::from_str(&conn_line).unwrap();
    assert_ne!(conn_resp["result"]["isError"], json!(true));
    assert!(harness.io.is_open());

    let arm_call = json!({
        "jsonrpc": "2.0",
        "id": 4,
        "method": "tools/call",
        "params": {
            "name": "cortex_audio",
            "arguments": { "action": "sample", "sample_action": "arm" }
        }
    });
    write_half
        .write_all(format!("{arm_call}\n").as_bytes())
        .await
        .unwrap();
    let _arm_line = lines.next_line().await.unwrap().unwrap();
    assert_eq!(harness.audio.discard_count(), 0);

    // 5. Simulate `stdin` EOF by closing `write_half` + `lines`!
    drop(write_half);
    drop(lines);

    let quit = tokio::time::timeout(Duration::from_secs(2), server_task)
        .await
        .expect("server exited promptly on stdin EOF")
        .unwrap()
        .unwrap();
    assert_eq!(quit, Some(QuitReason::Closed));

    // Verify both `HidSession::shutdown()` and `Sampler::discard()` ran cleanly!
    assert!(!harness.io.is_open());
    assert_eq!(
        harness.server.controller().session().state(),
        SessionState::Disconnected
    );
    assert!(
        harness.saw_disconnect_frame.load(Ordering::SeqCst),
        "Connection(connected=false) must be transmitted on owned session shutdown"
    );
    assert!(
        harness.audio.discard_count() >= 1,
        "Sampler::discard() must be called on stdin-EOF shutdown"
    );
}

#[tokio::test]
async fn clean_shutdown_on_os_signal_cancels_server_and_releases_hid_and_sampler() {
    let harness = MockHarness::new("4.1.0");
    let (client_io, server_io) = tokio::io::duplex(65_536);
    let (sig_tx, sig_rx) = oneshot::channel::<()>();

    let srv_clone = harness.server.clone();
    let server_task = tokio::spawn(async move {
        serve_with_shutdown(srv_clone, server_io, async move {
            let _ = sig_rx.await;
        })
        .await
    });

    let (read_half, mut write_half) = tokio::io::split(client_io);
    let mut lines = BufReader::new(read_half).lines();

    // Initialize MCP session
    write_half
        .write_all(
            b"{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":\"initialize\",\"params\":{\"protocolVersion\":\"2024-11-05\",\"capabilities\":{},\"clientInfo\":{\"name\":\"sig-test\",\"version\":\"1.0\"}}}\n",
        )
        .await
        .unwrap();
    let _ = lines.next_line().await.unwrap().unwrap();
    write_half
        .write_all(b"{\"jsonrpc\":\"2.0\",\"method\":\"notifications/initialized\"}\n")
        .await
        .unwrap();

    // Connect device + arm sampler
    let _ = harness
        .server
        .cortex_device(QcDeviceRequest {
            action: QcDeviceAction::Connect,
            mode: None,
            mode_cycle: None,
            volume: None,
            engaged: None,
            detail: None,
            meter_hold_ms: None,
        })
        .await
        .unwrap();
    let _ = harness
        .server
        .cortex_audio(QcAudioRequest {
            action: QcAudioAction::Sample,
            sample_action: Some(QcSampleAction::Arm),
            threshold_dbfs: None,
            max_seconds: None,
            silence_seconds: None,
            channels: None,
            device_hint: None,
            path: None,
            trim: None,
            mode: None,
            seconds: None,
            in_channels: None,
            out_channels: None,
            di_path: None,
            compute_spectrum: None,
            reference_position: None,
            positions: None,
            setlist_key: None,
            target_lufs: None,
            tolerance: None,
            max_iterations: None,
            row: None,
            per_scene: None,
            scenes: None,
            apply: None,
            save: None,
        })
        .await
        .unwrap();
    assert!(harness.io.is_open());

    // Fire simulated SIGTERM / SIGINT while client pipe is still open!
    sig_tx.send(()).unwrap();

    let quit = tokio::time::timeout(Duration::from_secs(2), server_task)
        .await
        .expect("server exited promptly on shutdown signal")
        .unwrap()
        .unwrap();
    assert_eq!(quit, Some(QuitReason::Cancelled));
    assert!(!harness.io.is_open());
    assert!(harness.saw_disconnect_frame.load(Ordering::SeqCst));
    assert!(harness.audio.discard_count() >= 1);
}

#[tokio::test]
async fn disconnected_and_unattached_errors_are_clear_and_actionable() {
    let harness = MockHarness::new("4.1.0");

    // 1. `status` while disconnected reports structured Disconnected state + hint
    let st_res = harness
        .server
        .cortex_device(QcDeviceRequest {
            action: QcDeviceAction::Status,
            mode: None,
            mode_cycle: None,
            volume: None,
            engaged: None,
            detail: Some(true),
            meter_hold_ms: None,
        })
        .await
        .unwrap();
    assert_ne!(st_res.is_error, Some(true));
    let st_json = parse_tool_json(&st_res);
    assert_eq!(st_json["connection"]["connected"], false);
    assert_eq!(st_json["connection"]["state"], "Disconnected");
    assert!(st_json["hint"].as_str().unwrap().contains("connect"));

    // 2. Device tools while disconnected return `is_error = true` + `code = "not_connected"`
    let preset_err = harness
        .server
        .cortex_preset(QcPresetRequest {
            action: QcPresetAction::Get,
            raw: None,
            spec: None,
            clear: None,
            operations: None,
            save: None,
            save_name: None,
        })
        .await
        .unwrap();
    assert_eq!(preset_err.is_error, Some(true));
    let err_json = parse_tool_json(&preset_err);
    assert_eq!(err_json["code"], "not_connected");
    assert!(err_json["error"].as_str().unwrap().contains("cortex_device"));
    assert!(err_json["hint"].as_str().is_some());

    // 3. Unattached USB device on `connect` returns `code = "device_not_attached"`
    harness
        .io
        .set_open_error(Some(qc_hid::HidError::DeviceNotFound {
            vids: vec![0x152A],
            pids: vec![0x880A],
            detail: "no matching IOKit HID service".into(),
        }));
    let conn_err = harness
        .server
        .cortex_device(QcDeviceRequest {
            action: QcDeviceAction::Connect,
            mode: None,
            mode_cycle: None,
            volume: None,
            engaged: None,
            detail: None,
            meter_hold_ms: None,
        })
        .await
        .unwrap();
    assert_eq!(conn_err.is_error, Some(true));
    let conn_err_json = parse_tool_json(&conn_err);
    assert_eq!(conn_err_json["code"], "device_not_attached");
    assert!(
        conn_err_json["error"]
            .as_str()
            .unwrap()
            .contains("Cortex Control")
    );

    // 4. Unattached CoreAudio interface on `cortex_audio` returns `code = "device_not_attached"`
    harness.audio.set_devices(vec![]);
    let aud_err = harness
        .server
        .cortex_audio(QcAudioRequest {
            action: QcAudioAction::Sample,
            sample_action: Some(QcSampleAction::Arm),
            threshold_dbfs: None,
            max_seconds: None,
            silence_seconds: None,
            channels: None,
            device_hint: None,
            path: None,
            trim: None,
            mode: None,
            seconds: None,
            in_channels: None,
            out_channels: None,
            di_path: None,
            compute_spectrum: None,
            reference_position: None,
            positions: None,
            setlist_key: None,
            target_lufs: None,
            tolerance: None,
            max_iterations: None,
            row: None,
            per_scene: None,
            scenes: None,
            apply: None,
            save: None,
        })
        .await
        .unwrap();
    assert_eq!(aud_err.is_error, Some(true));
    assert_eq!(parse_tool_json(&aud_err)["code"], "device_not_attached");

    harness.server.shutdown().await.unwrap();
}

#[tokio::test]
async fn cortex_device_and_cortex_preset_nav_end_to_end() {
    let harness = MockHarness::new("4.1.0");

    // Connect
    let conn = parse_tool_json(
        &harness
            .server
            .cortex_device(QcDeviceRequest {
                action: QcDeviceAction::Connect,
                mode: None,
                mode_cycle: None,
                volume: None,
                engaged: None,
                detail: None,
                meter_hold_ms: None,
            })
            .await
            .unwrap(),
    );
    assert_eq!(conn["status"], "connected");
    assert_eq!(conn["firmware"], "4.1.0");
    assert_eq!(conn["protocol_generation"], "4.1");

    // Push CPU telemetry & read full consolidated `status`
    harness.push_cpu_telemetry(42.6);
    let status = parse_tool_json(
        &harness
            .server
            .cortex_device(QcDeviceRequest {
                action: QcDeviceAction::Status,
                mode: None,
                mode_cycle: None,
                volume: None,
                engaged: None,
                detail: Some(true),
                meter_hold_ms: Some(25),
            })
            .await
            .unwrap(),
    );
    assert_eq!(status["connection"]["connected"], true);
    assert_eq!(status["device_info"]["device_name"], "Studio QC");
    assert_eq!(status["cpu_load"]["total_percent"], 42.6);
    assert!(status["output_meter"]["ports"]["xlr_1"]["peak_db"].is_number());
    assert_eq!(status["tempo"]["external_midi_clock_bpm"], 128.0);
    assert_eq!(status["mode"]["mode_name"], "Preset");
    assert_eq!(status["preset_position"]["slot"], "1A");

    // `set_mode`: switching to Hybrid (6) without adding 6 to cycle is refused, then succeeds with `mode_cycle`
    let refused_mode = harness
        .server
        .cortex_device(QcDeviceRequest {
            action: QcDeviceAction::SetMode,
            mode: Some(ModeInput::Name("hybrid".into())),
            mode_cycle: None,
            volume: None,
            engaged: None,
            detail: None,
            meter_hold_ms: None,
        })
        .await
        .unwrap();
    assert_eq!(refused_mode.is_error, Some(true));

    let ok_mode = parse_tool_json(
        &harness
            .server
            .cortex_device(QcDeviceRequest {
                action: QcDeviceAction::SetMode,
                mode: Some(ModeInput::Name("hybrid".into())),
                mode_cycle: Some(vec![
                    ModeInput::Name("preset".into()),
                    ModeInput::Name("hybrid".into()),
                ]),
                volume: None,
                engaged: None,
                detail: None,
                meter_hold_ms: None,
            })
            .await
            .unwrap(),
    );
    assert_eq!(ok_mode["mode"], 6);

    // `set_volume`
    let vol_res = parse_tool_json(
        &harness
            .server
            .cortex_device(QcDeviceRequest {
                action: QcDeviceAction::SetVolume,
                mode: None,
                mode_cycle: None,
                volume: Some(0.75),
                engaged: Some(true),
                detail: None,
                meter_hold_ms: None,
            })
            .await
            .unwrap(),
    );
    assert_eq!(vol_res["volume"], 0.75);
    assert!((harness.state.lock().unwrap().master_volume - 0.75).abs() < 1e-6);

    // `cortex_preset_nav`: `list_empty`, `recall`, `switch_scene`, `save_as` clobber guard, `save`, `clear`
    let empty_res = parse_tool_json(
        &harness
            .server
            .cortex_preset_nav(QcPresetNavRequest {
                action: QcPresetNavAction::ListEmpty,
                position: None,
                setlist_key: None,
                is_factory: None,
                downloads_cloud_id: None,
                plugin_key: None,
                preset: None,
                name: None,
                overwrite: None,
                scene: None,
                limit: Some(4),
                refresh: Some(true),
            })
            .await
            .unwrap(),
    );
    // Slots 0 & 1 are occupied; first empty slot is 2 ("1C")
    assert_eq!(empty_res["empty_positions"][0]["position"], 2);
    assert_eq!(empty_res["empty_positions"][0]["slot"], "1C");

    // Recall slot 1 ("Rhythm Crunch")
    let rec_res = parse_tool_json(
        &harness
            .server
            .cortex_preset_nav(QcPresetNavRequest {
                action: QcPresetNavAction::Recall,
                position: Some(1),
                setlist_key: None,
                is_factory: None,
                downloads_cloud_id: None,
                plugin_key: None,
                preset: None,
                name: None,
                overwrite: None,
                scene: None,
                limit: None,
                refresh: None,
            })
            .await
            .unwrap(),
    );
    assert_eq!(rec_res["preset"]["name"], "Rhythm Crunch");

    // Device refusal detection on `recall`
    harness.state.lock().unwrap().refuse_recall = true;
    let refused_recall = harness
        .server
        .cortex_preset_nav(QcPresetNavRequest {
            action: QcPresetNavAction::Recall,
            position: Some(0),
            setlist_key: None,
            is_factory: None,
            downloads_cloud_id: None,
            plugin_key: None,
            preset: None,
            name: None,
            overwrite: None,
            scene: None,
            limit: None,
            refresh: None,
        })
        .await
        .unwrap();
    assert_eq!(refused_recall.is_error, Some(true));
    assert_eq!(parse_tool_json(&refused_recall)["code"], "device_refused");
    harness.state.lock().unwrap().refuse_recall = false;

    // `switch_scene` to scene "C" (2)
    let sc_res = parse_tool_json(
        &harness
            .server
            .cortex_preset_nav(QcPresetNavRequest {
                action: QcPresetNavAction::SwitchScene,
                position: None,
                setlist_key: None,
                is_factory: None,
                downloads_cloud_id: None,
                plugin_key: None,
                preset: None,
                name: None,
                overwrite: None,
                scene: Some(SceneInput::Letter("C".into())),
                limit: None,
                refresh: None,
            })
            .await
            .unwrap(),
    );
    assert_eq!(sc_res["scene"], 2);
    assert_eq!(sc_res["scene_letter"], "C");

    // `save_as` clobber guard: refuses overwriting slot 0 ("Lead Tone") with "Different Name"
    let clobber = harness
        .server
        .cortex_preset_nav(QcPresetNavRequest {
            action: QcPresetNavAction::SaveAs,
            position: Some(0),
            setlist_key: Some(DEFAULT_SETLIST.into()),
            is_factory: None,
            downloads_cloud_id: None,
            plugin_key: None,
            preset: None,
            name: Some("Different Name".into()),
            overwrite: Some(false),
            scene: None,
            limit: None,
            refresh: None,
        })
        .await
        .unwrap();
    assert_eq!(clobber.is_error, Some(true));
    assert_eq!(parse_tool_json(&clobber)["code"], "slot_occupied");

    // `save_as` onto empty slot 2 succeeds via `File` CREATE
    let saved_ok = parse_tool_json(
        &harness
            .server
            .cortex_preset_nav(QcPresetNavRequest {
                action: QcPresetNavAction::SaveAs,
                position: Some(2),
                setlist_key: Some(DEFAULT_SETLIST.into()),
                is_factory: None,
                downloads_cloud_id: None,
                plugin_key: None,
                preset: None,
                name: Some("Safe Slot Rig".into()),
                overwrite: Some(false),
                scene: None,
                limit: None,
                refresh: None,
            })
            .await
            .unwrap(),
    );
    assert_eq!(saved_ok["saved_as"], "Safe Slot Rig");
    assert_eq!(saved_ok["position"], 2);

    // `clear` removes blocks and resets single-chain routing
    let clear_res = parse_tool_json(
        &harness
            .server
            .cortex_preset_nav(QcPresetNavRequest {
                action: QcPresetNavAction::Clear,
                position: None,
                setlist_key: None,
                is_factory: None,
                downloads_cloud_id: None,
                plugin_key: None,
                preset: None,
                name: None,
                overwrite: None,
                scene: None,
                limit: None,
                refresh: None,
            })
            .await
            .unwrap(),
    );
    assert_eq!(clear_res["cleared_blocks"], 1);
    assert_eq!(clear_res["preset"]["chains"][0]["blocks"], json!([]));

    // `disconnect`
    let disc = parse_tool_json(
        &harness
            .server
            .cortex_device(QcDeviceRequest {
                action: QcDeviceAction::Disconnect,
                mode: None,
                mode_cycle: None,
                volume: None,
                engaged: None,
                detail: None,
                meter_hold_ms: None,
            })
            .await
            .unwrap(),
    );
    assert_eq!(disc["status"], "disconnected");

    harness.server.shutdown().await.unwrap();
}

#[tokio::test]
async fn cortex_preset_build_batched_edit_and_tla_rollback_guarantees() {
    let harness = MockHarness::new("4.1.0");
    harness.server.controller().connect().await.unwrap();

    // 1. `build` declarative rig spec
    let mut drive_params = BTreeMap::new();
    drive_params.insert("GAIN".into(), 6.0);
    let build_spec = PresetBuildSpec {
        name: Some("Built Stereo Rig".into()),
        tempo: Some(132),
        default_scene: Some(0),
        scene_labels: Some(vec![Some("Rhythm".into()), Some("Solo".into())]),
        scene_colors: None,
        chains: vec![PresetChainSpec {
            row: 0,
            in_port: Some(1),
            out_port: Some(19),
            splitter: None,
            mixer: None,
            lane_input: None,
            lane_output: None,
            blocks: vec![PresetBlockSpec {
                col: 0,
                hash: None,
                model: Some("Myth Drive".into()),
                params: Some(drive_params),
                scene_params: None,
                normalized: None,
                bypassed: None,
                bypass_scenes: None,
                expressions: None,
            }],
        }],
        stomp_assignments: None,
    };

    let build_res = parse_tool_json(
        &harness
            .server
            .cortex_preset(QcPresetRequest {
                action: QcPresetAction::Build,
                raw: None,
                spec: Some(build_spec),
                clear: Some(true),
                operations: None,
                save: Some(false),
                save_name: None,
            })
            .await
            .unwrap(),
    );
    assert_eq!(build_res["tx_state"], "Committed");
    assert_eq!(build_res["preset"]["tempo"], 132);
    assert_eq!(
        build_res["preset"]["chains"][0]["blocks"][0]["name"],
        "Myth Drive"
    );

    // 2. Comprehensive atomic `edit` batch exercising ALL operation types in one call!
    let edit_ops = vec![
        PresetEditOp::AddCapture {
            row: 0,
            column: 2,
            capture_key: None,
            capture_name: None,
            version: Some("v1".into()),
            query: Some("Friedman".into()),
        },
        PresetEditOp::AddIr {
            row: 0,
            column: 3,
            ir_key: None,
            ir_name: None,
            stereo: Some(false),
            query: Some("Greenback".into()),
        },
        PresetEditOp::SetSplit {
            row: 0,
            split_col: 1,
            mix_col: 6,
        },
        PresetEditOp::SetMixer {
            row: 0,
            column: Some(0),
            level_a: Some(0.75),
            pan_a: Some(0.25),
            level_b: Some(0.75),
            pan_b: Some(0.75),
            phase: Some(false),
            mixer_level: None,
        },
        PresetEditOp::SetLaneRouting {
            row: 1,
            in_port: Some(0),
            out_port: Some(16),
        },
        PresetEditOp::SetLaneOutput {
            row: 0,
            volume: Some(0.8),
            volume_db: None,
            pan: Some(0.5),
            mute: Some(false),
            solo: None,
            volume_scenes: None,
            volume_db_scenes: None,
            pan_scenes: None,
            mute_scenes: None,
            scenes: None,
        },
        PresetEditOp::SetParam {
            row: 0,
            column: 0,
            param: ParamSelector::Name("TREBLE".into()),
            value: 7.0,
            device_hash: None,
            normalized: None,
        },
        PresetEditOp::SetSceneParams {
            row: 0,
            column: 0,
            param: ParamSelector::Name("GAIN".into()),
            values: vec![3.0, 5.0, 7.5, 8.5],
            device_hash: None,
            normalized: None,
        },
        PresetEditOp::SetBypass {
            row: 0,
            column: 0,
            bypassed: None,
            scenes: Some(vec![false, true, false, false]),
        },
        PresetEditOp::AssignStomp {
            row: 0,
            column: 0,
            footswitch: "E".into(),
            kind: Some("primary".into()),
            momentary: Some(true),
        },
        PresetEditOp::AssignExpression {
            row: 0,
            column: 0,
            param: ParamSelector::Index(0),
            expression: 1,
            expr_min: Some(0.1),
            expr_max: Some(0.9),
        },
        PresetEditOp::SetMeta {
            tempo: Some(140),
            default_scene: Some(0),
            scene_labels: Some(vec![Some("Clean A".into()), Some("Lead B".into())]),
            scene_colors: Some(vec![Some(0xFF00AA)]),
        },
    ];

    let edit_res = parse_tool_json(
        &harness
            .server
            .cortex_preset(QcPresetRequest {
                action: QcPresetAction::Edit,
                raw: None,
                spec: None,
                clear: None,
                operations: Some(edit_ops),
                save: Some(true),
                save_name: Some("Full Atomic Rig".into()),
            })
            .await
            .unwrap(),
    );
    assert_eq!(edit_res["status"], "committed");
    assert_eq!(edit_res["applied_ops"], 12);
    assert_eq!(edit_res["saved"]["saved"], "Full Atomic Rig");
    assert_eq!(edit_res["preset"]["tempo"], 140);
    assert_eq!(edit_res["preset"]["chains"][0]["split_points"], json!([[1, 6]]));
    assert_eq!(edit_res["preset"]["stomp_assignments"][0]["footswitch"], "E");
    assert_eq!(edit_res["preset"]["stomp_assignments"][0]["momentary"], true);
    assert_eq!(
        edit_res["preset"]["chains"][0]["blocks"][0]["expression"]["GAIN"],
        "Exp1 (CC#1)"
    );
    assert!(
        edit_res["preset"]["chains"][0]["blocks"][0]["scene_params"]["GAIN"]
            .as_array()
            .is_some()
    );

    let saves_before_fault = harness.state.lock().unwrap().file_creates_received;
    let baseline_summary = edit_res["preset"].clone();

    // 3. `OpFault` mid-batch rollback (`PresetEdit.tla` `RollbackConsistency` + `FlashPresetAtomic`)
    // Op 0 adds a Gain block at (0, 7); Op 1 will hit a simulated GenericError NACK on Grid!
    // Wait: we arm `fail_next_grid_nack` inside a two-op batch by letting op 0 change `SceneLabel`
    // (`SetMeta`) and op 1 send `AddBlock` (`Grid`), so op 0 mutates state and op 1 NACKs!
    harness.state.lock().unwrap().fail_next_grid_nack = true;
    let fault_res = harness
        .server
        .cortex_preset(QcPresetRequest {
            action: QcPresetAction::Edit,
            raw: None,
            spec: None,
            clear: None,
            operations: Some(vec![
                PresetEditOp::SetMeta {
                    tempo: None,
                    default_scene: None,
                    scene_labels: Some(vec![Some("TORN_LABEL".into())]),
                    scene_colors: None,
                },
                PresetEditOp::AddBlock {
                    row: 0,
                    column: 7,
                    device_hash: Some(16005),
                    model: None,
                    params: None,
                    normalized: None,
                },
            ]),
            save: Some(true),
            save_name: Some("Should Never Save".into()),
        })
        .await
        .unwrap();

    assert_eq!(fault_res.is_error, Some(true));
    let fault_json = parse_tool_json(&fault_res);
    assert_eq!(fault_json["code"], "batch_rolled_back");
    assert_eq!(fault_json["failed_op_index"], 1);
    assert_eq!(fault_json["rolled_back"], true);
    assert_eq!(harness.server.controller().tx_state().await, TxState::Aborted);

    // `FlashPresetAtomic`: `File` CREATE must NOT have been sent!
    assert_eq!(
        harness.state.lock().unwrap().file_creates_received,
        saves_before_fault
    );

    // Verify slot (0, 7) is empty and preset matches pre-batch state!
    let after_rb = parse_tool_json(
        &harness
            .server
            .cortex_preset(QcPresetRequest {
                action: QcPresetAction::Get,
                raw: None,
                spec: None,
                clear: None,
                operations: None,
                save: None,
                save_name: None,
            })
            .await
            .unwrap(),
    );
    assert_eq!(
        after_rb["chains"][0]["blocks"].as_array().unwrap().len(),
        baseline_summary["chains"][0]["blocks"]
            .as_array()
            .unwrap()
            .len()
    );
    assert_eq!(after_rb["scene_labels"][0], "Clean A");

    harness.server.shutdown().await.unwrap();
}

#[tokio::test]
async fn mid_batch_usb_disconnect_quarantines_in_recovery_pending_and_auto_rolls_back_on_reconnect()
{
    let harness = MockHarness::new("4.1.0");
    harness.server.controller().connect().await.unwrap();

    // Install a one-shot USB cable unplug right after Op 0 (`AddBlock` at row 0, col 6) lands on the device,
    // while keeping reconnect blocked (`set_open_error`) until we inspect `RecoveryPending`!
    let unplugged_once = Arc::new(AtomicBool::new(false));
    let unplugged_cb = Arc::clone(&unplugged_once);
    let orig_state = Arc::clone(&harness.state);
    let orig_reasm = Arc::new(StdMutex::new(BoundedReassembler::default()));

    // Keep reconnect failing while cable is "unplugged"
    harness
        .io
        .set_open_error(Some(qc_hid::HidError::Disconnected));

    harness
        .io
        .set_on_write(Some(move |mock: &MockHidIo, _rid: u8, rpt: &[u8]| {
            let mut r = orig_reasm.lock().unwrap();
            let Ok(Some(raw)) = r.feed(rpt, true) else {
                return;
            };
            let Ok((cmd, _, _)) = decode_wire_trailer(&raw) else {
                return;
            };
            if cmd == CMD_KEEP_ALIVE || cmd == CMD_CONNECTION {
                return;
            }
            let mut st = orig_state.lock().unwrap();
            let ver = ProtocolVersion::V4_1;
            let Ok((_, msg, _)) = decode_json_message(&raw, ver) else {
                return;
            };
            let req_id = msg.get("request_id").and_then(JsonValue::as_u64).unwrap_or(0);
            if cmd == NAME_TO_CMD["RecallPreset"] {
                let wire = encode_json_message(
                    cmd,
                    &json!({
                        "action": "UPDATE",
                        "request_id": req_id,
                        "preset": st.working_grid,
                    }),
                    ver,
                )
                .unwrap();
                mock.push_rx_wire_message(&wire);
            } else if cmd == NAME_TO_CMD["Grid"] {
                st.apply_grid_message(&msg);
                // Right after Op 0 mutates `(0, 6)` on `working_grid`, yank the USB cable!
                if !unplugged_cb.swap(true, Ordering::SeqCst) {
                    mock.simulate_disconnect();
                }
            }
        }));

    // Run 2-op batch: Op 0 (`AddBlock` at col 6) lands, then USB unplugs before Op 1 (`AddBlock` at col 7)!
    let res = harness
        .server
        .cortex_preset(QcPresetRequest {
            action: QcPresetAction::Edit,
            raw: None,
            spec: None,
            clear: None,
            operations: Some(vec![
                PresetEditOp::AddBlock {
                    row: 0,
                    column: 6,
                    device_hash: Some(16005),
                    model: None,
                    params: None,
                    normalized: None,
                },
                PresetEditOp::AddBlock {
                    row: 0,
                    column: 7,
                    device_hash: Some(16005),
                    model: None,
                    params: None,
                    normalized: None,
                },
            ]),
            save: Some(false),
            save_name: None,
        })
        .await
        .unwrap();

    assert_eq!(res.is_error, Some(true));
    let err_json = parse_tool_json(&res);
    assert_eq!(err_json["code"], "batch_disconnected_quarantined");
    assert_eq!(err_json["tx_state"], "RecoveryPending");
    assert_eq!(
        harness.server.controller().tx_state().await,
        TxState::RecoveryPending
    );

    // While unplugged, Op 0 (`16005` at col 6) is still sitting dirty on the device's `working_grid`,
    // while `host_view` remains isolated at `snapshot` (`col 6 == 0`)!
    assert_eq!(
        harness.state.lock().unwrap().working_grid["chains"][0]["models"][6]["hash"],
        json!(16005)
    );
    let hv = harness.server.controller().host_view().await.unwrap();
    assert_eq!(hv["chains"][0]["models"][6]["hash"], json!(0));

    // Plug the USB cable back in! Supervised reconnect brings session back `Online` and
    // the recovery watcher automatically rolls `working_grid` back to `snapshot` -> `TxState::Aborted`!
    harness.io.set_open_error(None);
    harness
        .server
        .controller()
        .session()
        .wait_for_state(SessionState::Online, Duration::from_secs(1))
        .await
        .expect("session reconnected");

    // Wait briefly for the recovery task to complete compensating rollback
    let deadline = tokio::time::Instant::now() + Duration::from_secs(1);
    while harness.server.controller().tx_state().await == TxState::RecoveryPending
        && tokio::time::Instant::now() < deadline
    {
        tokio::time::sleep(Duration::from_millis(15)).await;
    }

    assert_eq!(harness.server.controller().tx_state().await, TxState::Aborted);
    assert_eq!(
        harness.state.lock().unwrap().working_grid["chains"][0]["models"][6]["hash"],
        json!(0),
        "auto-recovery on reconnect must scrub torn Op 0 from working_grid"
    );

    harness.server.shutdown().await.unwrap();
}

#[tokio::test]
async fn cortex_catalog_cortex_io_and_coros_4_0_feature_gating() {
    // 1. Offline catalog `summary` and `search` work even before `connect`!
    let harness = MockHarness::new("4.1.0");
    let offline_summary = parse_tool_json(
        &harness
            .server
            .cortex_catalog(QcCatalogRequest {
                action: QcCatalogAction::Summary,
                scope: None,
                query: None,
                category: None,
                limit: None,
                refresh: None,
                include_params: None,
                favorites: None,
                kind: None,
                model: None,
                row: None,
                column: None,
                preset: None,
                name: None,
                is_default: None,
                target: None,
                confirm: None,
            })
            .await
            .unwrap(),
    );
    assert!(
        offline_summary["models_catalog"]["total_models"]
            .as_u64()
            .unwrap()
            >= 600
    );
    assert_eq!(offline_summary["directory"]["source"], "disconnected");

    let offline_search = parse_tool_json(
        &harness
            .server
            .cortex_catalog(QcCatalogRequest {
                action: QcCatalogAction::Search,
                scope: Some("models".into()),
                query: Some("Myth Drive".into()),
                category: None,
                limit: Some(5),
                refresh: None,
                include_params: Some(true),
                favorites: None,
                kind: None,
                model: None,
                row: None,
                column: None,
                preset: None,
                name: None,
                is_default: None,
                target: None,
                confirm: None,
            })
            .await
            .unwrap(),
    );
    assert_eq!(offline_search["models"][0]["name"], "Myth Drive");
    assert!(offline_search["models"][0]["parameters"].as_array().is_some());

    // Connect on CorOS 4.1.0
    harness.server.controller().connect().await.unwrap();

    // Online `favorites`
    let favs = parse_tool_json(
        &harness
            .server
            .cortex_catalog(QcCatalogRequest {
                action: QcCatalogAction::Favorites,
                scope: None,
                query: None,
                category: None,
                limit: None,
                refresh: None,
                include_params: None,
                favorites: Some(true),
                kind: Some("preset".into()),
                model: None,
                row: None,
                column: None,
                preset: None,
                name: None,
                is_default: None,
                target: None,
                confirm: None,
            })
            .await
            .unwrap(),
    );
    assert_eq!(favs["items"][0]["name"], "Favorite Lead");

    // CorOS 4.1 `device_presets`, `load_device_preset`, `save_device_preset`, `delete_device_preset`
    let dp_list = parse_tool_json(
        &harness
            .server
            .cortex_catalog(QcCatalogRequest {
                action: QcCatalogAction::DevicePresets,
                scope: None,
                query: None,
                category: None,
                limit: Some(10),
                refresh: None,
                include_params: None,
                favorites: None,
                kind: None,
                model: Some("Myth Drive".into()),
                row: None,
                column: None,
                preset: None,
                name: None,
                is_default: None,
                target: None,
                confirm: None,
            })
            .await
            .unwrap(),
    );
    assert_eq!(dp_list["presets"][0]["name"], "Warm Klon");

    let dp_loaded = parse_tool_json(
        &harness
            .server
            .cortex_catalog(QcCatalogRequest {
                action: QcCatalogAction::LoadDevicePreset,
                scope: None,
                query: None,
                category: None,
                limit: None,
                refresh: None,
                include_params: None,
                favorites: None,
                kind: None,
                model: None,
                row: Some(0),
                column: Some(0),
                preset: Some("Warm Klon".into()),
                name: None,
                is_default: None,
                target: None,
                confirm: None,
            })
            .await
            .unwrap(),
    );
    assert_eq!(dp_loaded["loaded"], "Warm Klon");
    assert_eq!(dp_loaded["params_changed"], true);

    let dp_saved = parse_tool_json(
        &harness
            .server
            .cortex_catalog(QcCatalogRequest {
                action: QcCatalogAction::SaveDevicePreset,
                scope: None,
                query: None,
                category: None,
                limit: None,
                refresh: None,
                include_params: None,
                favorites: None,
                kind: None,
                model: None,
                row: Some(0),
                column: Some(0),
                preset: None,
                name: Some("My Custom Klon".into()),
                is_default: Some(false),
                target: None,
                confirm: None,
            })
            .await
            .unwrap(),
    );
    assert_eq!(dp_saved["saved"], "My Custom Klon");
    assert_eq!(dp_saved["id"], "user-1");

    let dp_del = parse_tool_json(
        &harness
            .server
            .cortex_catalog(QcCatalogRequest {
                action: QcCatalogAction::DeleteDevicePreset,
                scope: None,
                query: None,
                category: None,
                limit: None,
                refresh: None,
                include_params: None,
                favorites: None,
                kind: None,
                model: Some("Myth Drive".into()),
                row: None,
                column: None,
                preset: Some("My Custom Klon".into()),
                name: None,
                is_default: None,
                target: None,
                confirm: None,
            })
            .await
            .unwrap(),
    );
    assert_eq!(dp_del["gone"], true);

    // `settings_presets` & `load_settings_preset` (`io_settings` confirm guard + undo snapshot)
    let io_presets = parse_tool_json(
        &harness
            .server
            .cortex_catalog(QcCatalogRequest {
                action: QcCatalogAction::SettingsPresets,
                scope: None,
                query: None,
                category: None,
                limit: None,
                refresh: None,
                include_params: None,
                favorites: None,
                kind: None,
                model: None,
                row: None,
                column: None,
                preset: None,
                name: None,
                is_default: None,
                target: Some("io_settings".into()),
                confirm: None,
            })
            .await
            .unwrap(),
    );
    assert_eq!(io_presets["presets"][0]["name"], "Neural DSP Default");

    let unconfirmed = harness
        .server
        .cortex_catalog(QcCatalogRequest {
            action: QcCatalogAction::LoadSettingsPreset,
            scope: None,
            query: None,
            category: None,
            limit: None,
            refresh: None,
            include_params: None,
            favorites: None,
            kind: None,
            model: None,
            row: None,
            column: None,
            preset: Some("Neural DSP Default".into()),
            name: None,
            is_default: None,
            target: Some("io_settings".into()),
            confirm: Some(false),
        })
        .await
        .unwrap();
    assert_eq!(unconfirmed.is_error, Some(true));

    let confirmed = parse_tool_json(
        &harness
            .server
            .cortex_catalog(QcCatalogRequest {
                action: QcCatalogAction::LoadSettingsPreset,
                scope: None,
                query: None,
                category: None,
                limit: None,
                refresh: None,
                include_params: None,
                favorites: None,
                kind: None,
                model: None,
                row: None,
                column: None,
                preset: Some("Neural DSP Default".into()),
                name: None,
                is_default: None,
                target: Some("io_settings".into()),
                confirm: Some(true),
            })
            .await
            .unwrap(),
    );
    assert_eq!(confirmed["changed"], true);
    assert_eq!(confirmed["previous"]["in_ports"][0]["level"], 0.25);

    // `cortex_io`: `get`, minimal-field `set_port`, and `set_global_eq`
    let io_get = parse_tool_json(
        &harness
            .server
            .cortex_io(QcIoRequest {
                action: QcIoAction::Get,
                include_global_eq: Some(true),
                kind: None,
                port: None,
                level: None,
                level_db: None,
                impedance: None,
                input_type: None,
                ground_lift: None,
                mute: None,
                parameters: None,
                bypassed: None,
            })
            .await
            .unwrap(),
    );
    assert_eq!(io_get["inputs"][0]["type"], "instrument");
    assert!(io_get["global_eq"]["global_eq"].as_array().is_some());

    let _ = harness
        .server
        .cortex_io(QcIoRequest {
            action: QcIoAction::SetPort,
            include_global_eq: None,
            kind: Some("in".into()),
            port: Some(1),
            level: Some(0.625),
            level_db: None,
            impedance: None,
            input_type: None,
            ground_lift: None,
            mute: None,
            parameters: None,
            bypassed: None,
        })
        .await
        .unwrap();

    // Verify `PROTOCOL.md` §12a minimal-field hardware rule on the wire!
    let sent_io = harness
        .state
        .lock()
        .unwrap()
        .last_io_update
        .clone()
        .expect("IOSettings UPDATE captured");
    let sent_port = sent_io["settings"]["in_port"][0].as_object().unwrap();
    assert_eq!(sent_port.len(), 2, "must ONLY send input_port_id + level");
    assert!(sent_port.contains_key("input_port_id"));
    assert!(sent_port.contains_key("level"));

    let eq_set = parse_tool_json(
        &harness
            .server
            .cortex_io(QcIoRequest {
                action: QcIoAction::SetGlobalEq,
                include_global_eq: None,
                kind: None,
                port: None,
                level: None,
                level_db: None,
                impedance: None,
                input_type: None,
                ground_lift: None,
                mute: None,
                parameters: Some(vec![
                    cortex_mcp::GlobalEqParamEntry::Pair([0.0, 0.4]),
                    cortex_mcp::GlobalEqParamEntry::Named {
                        index: 1,
                        value: 0.8,
                    },
                ]),
                bypassed: Some(false),
            })
            .await
            .unwrap(),
    );
    assert_eq!(eq_set["matches_request"], true);
    assert_eq!(eq_set["bypassed"], false);

    harness.server.shutdown().await.unwrap();

    // 2. Verify CorOS 4.0.1 feature gating rejects 4.1-only `device_presets` cleanly!
    let harness_40 = MockHarness::new("4.0.1");
    harness_40.server.controller().connect().await.unwrap();
    assert_eq!(
        harness_40.server.controller().protocol_version().await,
        ProtocolVersion::V4_0
    );
    let gated = harness_40
        .server
        .cortex_catalog(QcCatalogRequest {
            action: QcCatalogAction::DevicePresets,
            scope: None,
            query: None,
            category: None,
            limit: None,
            refresh: None,
            include_params: None,
            favorites: None,
            kind: None,
            model: None,
            row: None,
            column: None,
            preset: None,
            name: None,
            is_default: None,
            target: None,
            confirm: None,
        })
        .await
        .unwrap();
    assert_eq!(gated.is_error, Some(true));
    assert_eq!(
        parse_tool_json(&gated)["code"],
        "unsupported_firmware_feature"
    );
    harness_40.server.shutdown().await.unwrap();
}

#[tokio::test]
async fn cortex_audio_devices_sample_measure_compare_and_closed_loop_level() {
    let harness = MockHarness::new("4.1.0");
    harness.server.controller().connect().await.unwrap();

    let base_req = || QcAudioRequest {
        action: QcAudioAction::Devices,
        sample_action: None,
        threshold_dbfs: None,
        max_seconds: None,
        silence_seconds: None,
        channels: None,
        device_hint: None,
        path: None,
        trim: None,
        mode: None,
        seconds: None,
        in_channels: None,
        out_channels: None,
        di_path: None,
        compute_spectrum: None,
        reference_position: None,
        positions: None,
        setlist_key: None,
        target_lufs: None,
        tolerance: None,
        max_iterations: None,
        row: None,
        per_scene: None,
        scenes: None,
        apply: None,
        save: None,
    };

    // 1. `devices`
    let devs = parse_tool_json(&harness.server.cortex_audio(base_req()).await.unwrap());
    assert_eq!(devs["quad_cortex"]["name"], "Quad Cortex");

    // 2. `sample`: `arm` -> feed synthetic audio -> `status` -> `stop` (WAV written) -> `discard`
    let mut arm_req = base_req();
    arm_req.action = QcAudioAction::Sample;
    arm_req.sample_action = Some(QcSampleAction::Arm);
    arm_req.threshold_dbfs = Some(-35.0);
    let armed = parse_tool_json(&harness.server.cortex_audio(arm_req).await.unwrap());
    assert_eq!(armed["state"], "armed");

    let synth_riff = SyntheticAudioBackend::sine_stereo(1.0, 220.0, -14.0);
    harness.audio.push_capture_samples(&synth_riff);

    let mut st_req = base_req();
    st_req.action = QcAudioAction::Sample;
    st_req.sample_action = Some(QcSampleAction::Status);
    let status = parse_tool_json(&harness.server.cortex_audio(st_req).await.unwrap());
    assert_eq!(status["state"], "recording");
    assert!(status["seconds_recorded"].as_f64().unwrap() >= 0.9);

    let wav_path = std::env::temp_dir().join(format!(
        "cortex_mcp_test_di_{}.wav",
        std::process::id()
    ));
    let mut stop_req = base_req();
    stop_req.action = QcAudioAction::Sample;
    stop_req.sample_action = Some(QcSampleAction::Stop);
    stop_req.path = Some(wav_path.display().to_string());
    let stopped = parse_tool_json(&harness.server.cortex_audio(stop_req).await.unwrap());
    assert_eq!(stopped["state"], "done");
    assert!(stopped["lufs"].as_f64().is_some());
    assert!(wav_path.exists());
    let _ = std::fs::remove_file(&wav_path);

    let mut disc_req = base_req();
    disc_req.action = QcAudioAction::Sample;
    disc_req.sample_action = Some(QcSampleAction::Discard);
    let discarded = parse_tool_json(&harness.server.cortex_audio(disc_req).await.unwrap());
    assert_eq!(discarded["state"], "idle");
    assert_eq!(harness.audio.sample_status().state, CaptureState::Idle);

    // 3. `measure`: digital silence warning on USB 5/6 + studio monitor protection on out 1/2 + reamp routing restore
    harness.audio.set_live_signal_dbfs(None);
    let mut silent_req = base_req();
    silent_req.action = QcAudioAction::Measure;
    silent_req.mode = Some("live".into());
    silent_req.seconds = Some(0.6);
    let silent_rep = parse_tool_json(&harness.server.cortex_audio(silent_req).await.unwrap());
    assert_eq!(silent_rep["silent"], true);
    assert!(
        silent_rep["error"]
            .as_str()
            .unwrap()
            .contains("digital silence on USB 5/6")
    );

    let mut bad_out_req = base_req();
    bad_out_req.action = QcAudioAction::Measure;
    bad_out_req.mode = Some("reamp".into());
    bad_out_req.out_channels = Some(vec![1, 2]);
    let bad_out = harness.server.cortex_audio(bad_out_req).await.unwrap();
    assert_eq!(bad_out.is_error, Some(true));
    assert_eq!(parse_tool_json(&bad_out)["code"], "invalid_params");
    // Original lane routing (`1 -> 19`) must be restored even after an error inside `with_reamp_routing`!
    assert_eq!(
        harness.state.lock().unwrap().working_grid["chains"][0]["in_portid"],
        json!(1)
    );
    assert_eq!(
        harness.state.lock().unwrap().working_grid["chains"][0]["out_portid"],
        json!(19)
    );

    // 4. `compare`: slot 0 ("Lead Tone") vs slot 1 ("Rhythm Crunch", -6 dB quieter -> VerdictKind::Level)
    let mut cmp_req = base_req();
    cmp_req.action = QcAudioAction::Compare;
    cmp_req.reference_position = Some(0);
    cmp_req.positions = Some(vec![0, 1]);
    let cmp_res = parse_tool_json(&harness.server.cortex_audio(cmp_req).await.unwrap());
    assert_eq!(cmp_res["presets"][0]["verdict"]["kind"], "match");
    assert_eq!(cmp_res["presets"][1]["verdict"]["kind"], "level");
    assert!(
        (cmp_res["presets"][1]["level_delta_db"].as_f64().unwrap() - (-6.0)).abs() < 0.3
    );

    // 5. `level`: dry-run (`apply: false`) then closed-loop (`apply: true`) converging on -18.0 LUFS!
    let mut dry_req = base_req();
    dry_req.action = QcAudioAction::Level;
    dry_req.target_lufs = Some(-18.0);
    dry_req.apply = Some(false);
    let dry_res = parse_tool_json(&harness.server.cortex_audio(dry_req).await.unwrap());
    assert_eq!(dry_res["written"], false);
    assert!(dry_res["suggested_db"].as_f64().unwrap() > 5.0);

    let mut apply_req = base_req();
    apply_req.action = QcAudioAction::Level;
    apply_req.target_lufs = Some(-18.0);
    apply_req.tolerance = Some(0.5);
    apply_req.apply = Some(true);
    apply_req.save = Some(true);
    let lvl_res = parse_tool_json(&harness.server.cortex_audio(apply_req).await.unwrap());
    assert_eq!(lvl_res["written"], true);
    assert_eq!(lvl_res["converged"], true);
    assert_eq!(lvl_res["trim_block"]["added"], true);
    assert!(lvl_res["final_delta_db"].as_f64().unwrap().abs() <= 0.5);
    assert!(lvl_res["saved"]["saved"].as_str().is_some());

    // Routing restored back to `1 -> 19` after closed-loop leveling!
    assert_eq!(
        harness.state.lock().unwrap().working_grid["chains"][0]["in_portid"],
        json!(1)
    );
    assert_eq!(
        harness.state.lock().unwrap().working_grid["chains"][0]["out_portid"],
        json!(19)
    );

    harness.server.shutdown().await.unwrap();
}

#[tokio::test]
async fn coros_4_1_1_live_bug_regressions_wedged_handle_parametric8_comp5004_and_lane_io() {
    let harness = MockHarness::new("4.1.1");

    // Initial connect
    let first_conn = parse_tool_json(
        &harness
            .server
            .cortex_device(QcDeviceRequest {
                action: QcDeviceAction::Connect,
                mode: None,
                mode_cycle: None,
                volume: None,
                engaged: None,
                detail: None,
                meter_hold_ms: None,
            })
            .await
            .unwrap(),
    );
    assert_eq!(first_conn["status"], "connected");
    assert_eq!(first_conn["firmware"], "4.1.1");

    // -------------------------------------------------------------------------
    // Regression 1: Stale/wedged HID handle on `connect` & request timeout reset
    // -------------------------------------------------------------------------
    let opens_before = harness.io.open_count();
    // Simulate a wedged macOS IOKit reader (`Version` READ probe drops once while `Online`)
    harness.state.lock().unwrap().drop_next_version_reads = 1;
    let second_conn = parse_tool_json(
        &harness
            .server
            .cortex_device(QcDeviceRequest {
                action: QcDeviceAction::Connect,
                mode: None,
                mode_cycle: None,
                volume: None,
                engaged: None,
                detail: None,
                meter_hold_ms: None,
            })
            .await
            .unwrap(),
    );
    assert_eq!(second_conn["status"], "connected");
    assert!(
        harness.io.open_count() > opens_before,
        "`connect` on a wedged handle must re-open HidIo rather than blindly returning 'already connected'"
    );

    // Simulate a request timeout while Online (`Mode` READ dropped once):
    // must trigger handle reset / Reconnecting -> Online so subsequent calls succeed!
    let closes_before_timeout = harness.io.close_count();
    harness.state.lock().unwrap().drop_next_mode_reads = 1;
    let timed_out_mode = harness
        .server
        .cortex_device(QcDeviceRequest {
            action: QcDeviceAction::SetMode,
            mode: Some(ModeInput::Id(1)),
            mode_cycle: None,
            volume: None,
            engaged: None,
            detail: None,
            meter_hold_ms: None,
        })
        .await
        .unwrap();
    assert_eq!(timed_out_mode.is_error, Some(true));
    assert_eq!(parse_tool_json(&timed_out_mode)["code"], "timeout");

    // Wait for automatic reconnect after request timeout to finish returning Online
    harness
        .server
        .controller()
        .session()
        .wait_for_state(SessionState::Online, Duration::from_secs(1))
        .await
        .expect("session recovered back to Online after request timeout");
    assert!(
        harness.io.close_count() > closes_before_timeout,
        "request timeout must reset the wedged HID handle"
    );

    // Subsequent call works immediately on the fresh handle!
    let recovered_mode = parse_tool_json(
        &harness
            .server
            .cortex_device(QcDeviceRequest {
                action: QcDeviceAction::SetMode,
                mode: Some(ModeInput::Id(1)),
                mode_cycle: None,
                volume: None,
                engaged: None,
                detail: None,
                meter_hold_ms: None,
            })
            .await
            .unwrap(),
    );
    assert_eq!(recovered_mode["mode"], 1);

    // -------------------------------------------------------------------------
    // Regression 2: `Parametric-8` (`4000`) `GAIN` vs `Q` consistent scaling
    // -------------------------------------------------------------------------
    let mut eq_params = BTreeMap::new();
    eq_params.insert("1 GAIN".into(), -3.0); // MIN_EQ_DB..MAX_EQ_DB (-12..+12 dB) -> 0.375 norm
    eq_params.insert("1 Q".into(), 1.0); // 0.1..10.0 log taper -> < 1.0 norm

    // -------------------------------------------------------------------------
    // Regression 3: `Solid State Comp (M)` (`5004`) `add_block` with `params` + `RATIO` stepNames
    // -------------------------------------------------------------------------
    let mut comp_params = BTreeMap::new();
    comp_params.insert("THRESHOLD".into(), -24.0); // -48..0 dB -> 0.5 norm
    comp_params.insert("RATIO".into(), 4.0); // stepNames "2,4,10" -> step 1 -> 0.5 norm
    comp_params.insert("MIX".into(), 75.0); // 0..100 % -> 0.75 norm

    // -------------------------------------------------------------------------
    // Regression 4: `SetLaneInput` (`#28000`) + per-scene `SetLaneOutput` (`#23000`)
    // -------------------------------------------------------------------------
    let batch_res = parse_tool_json(
        &harness
            .server
            .cortex_preset(QcPresetRequest {
                action: QcPresetAction::Edit,
                raw: None,
                spec: None,
                clear: None,
                operations: Some(vec![
                    PresetEditOp::AddBlock {
                        row: 0,
                        column: 1,
                        device_hash: Some(4000),
                        model: None,
                        params: Some(eq_params),
                        normalized: None,
                    },
                    // Subsequent `SetParam` WITHOUT `device_hash` on `Parametric-8` (`4000`)!
                    PresetEditOp::SetParam {
                        row: 0,
                        column: 1,
                        param: ParamSelector::Name("2 GAIN".into()),
                        value: 6.0, // +6 dB -> 0.75 norm (NOT raw 6.0!)
                        device_hash: None,
                        normalized: None,
                    },
                    PresetEditOp::AddBlock {
                        row: 0,
                        column: 2,
                        device_hash: Some(5004),
                        model: None,
                        params: Some(comp_params),
                        normalized: None,
                    },
                    PresetEditOp::SetLaneInput {
                        row: 0,
                        noise_reduction: Some(45.0),
                        input_gain_db: Some(6.0),
                        bypass: Some(false),
                        noise_reduction_scenes: None,
                        input_gain_scenes: None,
                        bypass_scenes: Some(vec![false, true, false, true]),
                        normalized: None,
                    },
                    PresetEditOp::SetLaneOutput {
                        row: 0,
                        volume: None,
                        volume_db: None,
                        pan: Some(0.5),
                        mute: None,
                        solo: None,
                        volume_scenes: None,
                        volume_db_scenes: Some(vec![-6.0, 0.0, 3.0, -12.0]),
                        pan_scenes: None,
                        mute_scenes: None,
                        scenes: Some(LaneOutputScenes::Mute(vec![false, true, false, false])),
                    },
                ]),
                save: Some(false),
                save_name: None,
            })
            .await
            .unwrap(),
    );

    assert_eq!(batch_res["status"], "committed");

    // Verify raw wire normalized floats stored on `MockQcState` for `Parametric-8` (`4000`) and `5004`!
    {
        let st = harness.state.lock().unwrap();
        let eq_p0 = st.working_grid["chains"][0]["models"][1]["params"][0]["param_values"][0]
            ["float_value"]
            .as_f64()
            .unwrap();
        let eq_p2 = st.working_grid["chains"][0]["models"][1]["params"][2]["param_values"][0]
            ["float_value"]
            .as_f64()
            .unwrap();
        let eq_p5 = st.working_grid["chains"][0]["models"][1]["params"][5]["param_values"][0]
            ["float_value"]
            .as_f64()
            .unwrap();
        assert!(
            (eq_p0 - 0.375).abs() < 1e-4,
            "Parametric-8 1 GAIN (-3 dB) must be normalized to 0.375, got {eq_p0}"
        );
        assert!(
            (0.0..=1.0).contains(&eq_p2),
            "Parametric-8 1 Q (1.0) must be normalized in 0..=1, got {eq_p2}"
        );
        assert!(
            (eq_p5 - 0.75).abs() < 1e-4,
            "Parametric-8 2 GAIN (+6 dB without explicit device_hash) must be normalized to 0.75, got {eq_p5}"
        );

        let comp_thresh = st.working_grid["chains"][0]["models"][2]["params"][0]["param_values"][0]
            ["float_value"]
            .as_f64()
            .unwrap();
        let comp_ratio = st.working_grid["chains"][0]["models"][2]["params"][1]["param_values"][0]
            ["float_value"]
            .as_f64()
            .unwrap();
        assert!((comp_thresh - 0.5).abs() < 1e-4);
        assert!(
            (comp_ratio - 0.5).abs() < 1e-4,
            "Solid State Comp RATIO=4.0 ('2,4,10') must map to step 1 (0.5), got {comp_ratio}"
        );
    }

    // Verify display readback in `preset` summary for `Parametric-8`, `input_block`, and per-scene `output_block`!
    let eq_summary = &batch_res["preset"]["chains"][0]["blocks"][1];
    assert_eq!(eq_summary["name"], "Parametric-8");
    assert_eq!(eq_summary["params"]["1 GAIN"], -3.0);
    assert_eq!(eq_summary["params"]["2 GAIN"], 6.0);

    let in_blk = &batch_res["preset"]["chains"][0]["input_block"];
    assert_eq!(in_blk["params"]["NOISE REDUCTION"], 45.0);
    assert_eq!(in_blk["params"]["INPUT GAIN"], 6.0);
    assert_eq!(
        in_blk["scene_params"]["BYPASS"][1],
        1.0,
        "Scene B input gate bypass must be 1.0"
    );

    let out_blk = &batch_res["preset"]["chains"][0]["output_block"];
    assert_eq!(out_blk["scene_params"]["VOLUME"][0], -6.0);
    assert_eq!(out_blk["scene_params"]["VOLUME"][1], 0.0);
    assert_eq!(out_blk["scene_params"]["VOLUME"][2], 3.0);
    assert_eq!(out_blk["scene_params"]["MUTE"][1], 1.0);

    // Also verify writing read-only `GAIN REDUCTION` (`grMeter`) on `5004` is rejected cleanly!
    let meter_write = harness
        .server
        .cortex_preset(QcPresetRequest {
            action: QcPresetAction::Edit,
            raw: None,
            spec: None,
            clear: None,
            operations: Some(vec![PresetEditOp::SetParam {
                row: 0,
                column: 2,
                param: ParamSelector::Name("GAIN REDUCTION".into()),
                value: -6.0,
                device_hash: None,
                normalized: None,
            }]),
            save: Some(false),
            save_name: None,
        })
        .await
        .unwrap();
    assert_eq!(meter_write.is_error, Some(true));

    harness.server.shutdown().await.unwrap();
}

