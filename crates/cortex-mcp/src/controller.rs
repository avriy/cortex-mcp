//! High-level Quad Cortex session controller, protobuf command dispatcher, atomic
//! preset batch engine (`tla/PresetEdit.tla`), directory cache, and audio leveling coordinator.

use std::collections::BTreeMap;
use std::path::Path;
use std::sync::Arc;
use std::time::{Duration, Instant};

use qc_audio::{
    AnalysisOptions, ArmConfig, DEFAULT_DI_CHANNELS, DEFAULT_MEASURE_CHANNELS,
    DEFAULT_REAMP_CHANNELS, DEFAULT_TARGET_LUFS, DEFAULT_TOLERANCE_LU, GAIN_MAX_DB, GAIN_MIN_DB,
    LevelConfig, PresetCaptureInput, TRUE_PEAK_CEILING_DBTP, analyze_buffer, clamp_gain_block_db,
    compare_presets, compute_trim_step, suggest_levels,
};
use qc_hid::{CMD_CPU_LOAD, HidError, HidSession, SessionEvent, SessionState};
use qc_proto::{
    Catalog, JsonOptions, NAME_TO_CMD, ProtocolVersion, decode_dynamic,
    dynamic_to_json_with_options, encode_json_message, io_level_from_db, message_descriptor,
};
use serde::{Deserialize, Serialize};
use serde_json::{Map as JsonMap, Value as JsonValue, json};
use tokio::sync::Mutex;
use tokio::task::JoinHandle;
use tracing::{debug, info, warn};

use crate::audio::{AudioBackend, CpalAudioBackend};
use crate::directory::DirectoryCatalog;
use crate::error::{McpAppError, McpResult};
use crate::preset::{
    CAPTURE_FILE_NAME_PARAM, CAPTURE_V1_HASH, CAPTURE_V2_HASH, DEFAULT_USER_SETLIST,
    GAIN_BLOCK_HASH, GAIN_LEVEL_PARAM, GLOBAL_EQ_MODEL_HASH, GRID_COLS, GRID_ROWS,
    IN_PORT_MAIN, IN_PORT_USB_5_6, INPUT_GATE_CONTROL_HASH, IO_SETTINGS_MODEL_HASH,
    IR_NAME_PARAM, IR_PATH_PARAM, IR_SINGLE_MONO_HASH, IR_SINGLE_STEREO_HASH,
    LANE_OUTPUT_CONTROL_HASH, LaneOutputScenes, ModeInput, OUT_PORT_MAIN, OUT_PORT_USB_5_6,
    ParamSelector, PresetBuildSpec, PresetEditOp, SCENES, SceneInput, bank_label, block_info_at,
    encode_stomp_momentary_field, find_gain_block_col, footswitch_name, lane_ports,
    measurement_rows, mode_name, parse_footswitch, preset_summary, read_gain_trim_db,
    resolve_model_hash, to_wire_param_value, validate_grid_cell,
};

const CMD_FILE: u16 = 4;
const CMD_IO_METER: u16 = 5;
const CMD_RECENTS_FAVORITES: u16 = 20;
const CMD_GENERIC_ERROR: u16 = 56;

/// Formal transaction states from `tla/PresetEdit.tla`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum TxState {
    Idle,
    Applying,
    CommittingSave,
    RollingBack,
    Committed,
    Aborted,
    RecoveryPending,
}

impl TxState {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Idle => "Idle",
            Self::Applying => "Applying",
            Self::CommittingSave => "CommittingSave",
            Self::RollingBack => "RollingBack",
            Self::Committed => "Committed",
            Self::Aborted => "Aborted",
            Self::RecoveryPending => "RecoveryPending",
        }
    }
}

/// Timing and verification knobs for [`QcController`].
#[derive(Debug, Clone)]
pub struct ControllerConfig {
    pub request_timeout: Duration,
    pub preset_read_timeout: Duration,
    pub model_preset_timeout: Duration,
    pub directory_max_timeout: Duration,
    pub directory_quiet_timeout: Duration,
    pub op_pace: Duration,
    pub stomp_settle: Duration,
    pub settings_settle: Duration,
    pub routing_settle: Duration,
    pub meter_hold_default: Duration,
    pub cpu_hold_timeout: Duration,
}

impl Default for ControllerConfig {
    fn default() -> Self {
        Self {
            request_timeout: Duration::from_millis(10000),
            preset_read_timeout: Duration::from_millis(10000),
            model_preset_timeout: Duration::from_millis(15000),
            directory_max_timeout: Duration::from_millis(25000),
            directory_quiet_timeout: Duration::from_millis(1200),
            op_pace: Duration::from_millis(35),
            stomp_settle: Duration::from_millis(250),
            settings_settle: Duration::from_millis(400),
            routing_settle: Duration::from_millis(350),
            meter_hold_default: Duration::from_millis(250),
            cpu_hold_timeout: Duration::from_millis(600),
        }
    }
}

impl ControllerConfig {
    /// Fast deterministic configuration for unit and integration tests.
    pub fn fast_for_tests() -> Self {
        Self {
            request_timeout: Duration::from_millis(250),
            preset_read_timeout: Duration::from_millis(300),
            model_preset_timeout: Duration::from_millis(300),
            directory_max_timeout: Duration::from_millis(300),
            directory_quiet_timeout: Duration::from_millis(25),
            op_pace: Duration::from_millis(12),
            stomp_settle: Duration::ZERO,
            settings_settle: Duration::ZERO,
            routing_settle: Duration::ZERO,
            meter_hold_default: Duration::from_millis(20),
            cpu_hold_timeout: Duration::from_millis(30),
        }
    }
}

#[derive(Debug, Clone)]
struct DeviceIdentity {
    firmware: Option<String>,
    custom_name: String,
    device_type: Option<String>,
    serial_number: String,
    protocol_version: ProtocolVersion,
    protocol_verified: bool,
    raw_version_fields: JsonValue,
}

impl Default for DeviceIdentity {
    fn default() -> Self {
        Self {
            firmware: None,
            custom_name: String::new(),
            device_type: None,
            serial_number: String::new(),
            protocol_version: ProtocolVersion::LATEST,
            protocol_verified: false,
            raw_version_fields: json!({}),
        }
    }
}

#[derive(Debug)]
struct BatchTracker {
    tx_state: TxState,
    snapshot: Option<JsonValue>,
    baseline_saved: Option<JsonValue>,
    host_view: Option<JsonValue>,
}

impl Default for BatchTracker {
    fn default() -> Self {
        Self {
            tx_state: TxState::Idle,
            snapshot: None,
            baseline_saved: None,
            host_view: None,
        }
    }
}

#[derive(Debug, Default)]
struct DirectoryCache {
    catalog: Option<DirectoryCatalog>,
    source: &'static str,
}

/// Thread-safe coordinator backing all 6 `cortex-mcp` tools.
#[derive(Clone)]
pub struct QcController {
    inner: Arc<QcControllerInner>,
}

struct QcControllerInner {
    session: HidSession,
    audio: Arc<dyn AudioBackend>,
    config: ControllerConfig,
    identity: Mutex<DeviceIdentity>,
    batch: Mutex<BatchTracker>,
    op_mutex: Mutex<()>,
    directory: Mutex<DirectoryCache>,
    recovery_task: Mutex<Option<JoinHandle<()>>>,
}

impl QcController {
    /// Construct a production `QcController` on macOS using `HidSession::macos_default()` and `CpalAudioBackend`.
    #[cfg(target_os = "macos")]
    pub fn macos_default() -> Self {
        Self::new(
            HidSession::macos_default(),
            Arc::new(CpalAudioBackend::new()),
            ControllerConfig::default(),
        )
    }

    /// Construct a `QcController` with explicit `HidSession`, `AudioBackend`, and `ControllerConfig`.
    pub fn new(
        session: HidSession,
        audio: Arc<dyn AudioBackend>,
        config: ControllerConfig,
    ) -> Self {
        let inner = Arc::new(QcControllerInner {
            session,
            audio,
            config,
            identity: Mutex::new(DeviceIdentity::default()),
            batch: Mutex::new(BatchTracker::default()),
            op_mutex: Mutex::new(()),
            directory: Mutex::new(DirectoryCache {
                catalog: None,
                source: "empty",
            }),
            recovery_task: Mutex::new(None),
        });

        let controller = Self {
            inner: Arc::clone(&inner),
        };
        controller.spawn_recovery_watcher();
        controller
    }

    fn spawn_recovery_watcher(&self) {
        let mut events = self.inner.session.subscribe_events();
        let weak_inner = Arc::downgrade(&self.inner);
        let handle = tokio::spawn(async move {
            while let Ok(ev) = events.recv().await {
                if let SessionEvent::StateChanged {
                    to: SessionState::Online,
                    ..
                } = ev
                {
                    let Some(strong) = weak_inner.upgrade() else {
                        break;
                    };
                    let ctl = QcController { inner: strong };
                    let needs_recovery =
                        ctl.inner.batch.lock().await.tx_state == TxState::RecoveryPending;
                    if needs_recovery {
                        info!("session reconnected with RecoveryPending batch; rolling back to pre-batch snapshot");
                        let _ = ctl.complete_pending_recovery_if_online().await;
                    }
                }
            }
        });

        if let Ok(mut guard) = self.inner.recovery_task.try_lock() {
            *guard = Some(handle);
        }
    }

    /// Access the underlying `HidSession`.
    pub fn session(&self) -> &HidSession {
        &self.inner.session
    }

    /// Access the underlying `AudioBackend`.
    pub fn audio(&self) -> &Arc<dyn AudioBackend> {
        &self.inner.audio
    }

    /// Read the current `TxState` (`tla/PresetEdit.tla`).
    pub async fn tx_state(&self) -> TxState {
        self.inner.batch.lock().await.tx_state
    }

    /// Read the authoritative committed `host_view` preset snapshot (`tla/PresetEdit.tla`).
    pub async fn host_view(&self) -> Option<JsonValue> {
        self.inner.batch.lock().await.host_view.clone()
    }

    /// Active negotiated `ProtocolVersion`.
    pub async fn protocol_version(&self) -> ProtocolVersion {
        self.inner.identity.lock().await.protocol_version
    }

    /// Clean idempotent shutdown: aborts background watcher, discards active `Sampler` take,
    /// and shuts down `HidSession` (stopping `KeepAlive` + sending `Connection(false)` + closing IOKit).
    pub async fn shutdown(&self) -> McpResult<()> {
        if let Some(handle) = self.inner.recovery_task.lock().await.take() {
            handle.abort();
            let _ = handle.await;
        }
        let _ = self.inner.audio.sample_discard();
        self.inner.session.shutdown().await?;
        Ok(())
    }

    fn require_online(&self) -> McpResult<()> {
        match self.inner.session.state() {
            SessionState::Online => Ok(()),
            SessionState::Reconnecting => Err(McpAppError::Reconnecting),
            SessionState::Disconnected | SessionState::Connecting => Err(McpAppError::NotConnected),
        }
    }

    async fn complete_pending_recovery_if_online(&self) -> McpResult<()> {
        let snapshot_opt = {
            let mut batch = self.inner.batch.lock().await;
            if batch.tx_state != TxState::RecoveryPending {
                return Ok(());
            }
            if self.inner.session.state() != SessionState::Online {
                return Err(McpAppError::RecoveryPending);
            }
            batch.tx_state = TxState::RollingBack;
            batch.snapshot.clone()
        };

        if let Some(snapshot) = snapshot_opt {
            match self.restore_preset_snapshot(&snapshot).await {
                Ok(()) => {
                    let mut batch = self.inner.batch.lock().await;
                    batch.host_view = Some(snapshot);
                    batch.tx_state = TxState::Aborted;
                    Ok(())
                }
                Err(err) => {
                    let mut batch = self.inner.batch.lock().await;
                    batch.tx_state = TxState::RecoveryPending;
                    Err(err)
                }
            }
        } else {
            let mut batch = self.inner.batch.lock().await;
            batch.tx_state = TxState::Aborted;
            Ok(())
        }
    }

    async fn ensure_ready_for_device_op(&self) -> McpResult<()> {
        if self.inner.batch.lock().await.tx_state == TxState::RecoveryPending {
            self.complete_pending_recovery_if_online().await?;
        }
        self.require_online()
    }

    // ========================================================================
    // Low-level Protobuf <-> Wire Helpers
    // ========================================================================

    async fn decode_envelope_json(
        &self,
        _command_id: u16,
        raw_frame: &[u8],
        include_defaults: bool,
    ) -> McpResult<JsonValue> {
        let ver = self.protocol_version().await;
        let (_cmd, dyn_msg, _hash) = decode_dynamic(raw_frame, ver)?;
        Ok(dynamic_to_json_with_options(
            &dyn_msg,
            JsonOptions {
                include_defaults,
                enums_as_ints: false,
            },
        ))
    }

    async fn request_json(
        &self,
        command_name: &str,
        body: JsonValue,
        timeout: Duration,
        include_defaults: bool,
    ) -> McpResult<JsonValue> {
        self.request_json_inner(command_name, body, timeout, include_defaults, true)
            .await
    }

    async fn request_json_inner(
        &self,
        command_name: &str,
        mut body: JsonValue,
        timeout: Duration,
        include_defaults: bool,
        reset_on_timeout: bool,
    ) -> McpResult<JsonValue> {
        let ver = self.protocol_version().await;
        let cmd = *NAME_TO_CMD.get(command_name).ok_or_else(|| {
            McpAppError::Protocol(format!("unknown QC command name {command_name:?}"))
        })?;
        let desc = message_descriptor(cmd, ver)?;
        let req_id = self.inner.session.next_request_id();
        if desc.get_field_by_name("request_id").is_some()
            && let Some(obj) = body.as_object_mut()
        {
            obj.insert("request_id".into(), json!(req_id));
        }

        let wire = encode_json_message(cmd, &body, ver)?;
        match self
            .inner
            .session
            .request_raw_with_id(req_id, Some(cmd), wire, timeout)
            .await
        {
            Ok(env) => {
                self.decode_envelope_json(env.command_id, &env.raw_frame, include_defaults)
                    .await
            }
            Err(HidError::Timeout {
                request_id,
                timeout_ms,
            }) => {
                if reset_on_timeout && self.inner.session.state() == SessionState::Online {
                    warn!(
                        command = command_name,
                        timeout_ms,
                        "request timed out while Online; resetting USB-HID handle so subsequent calls do not wedge"
                    );
                    self.reset_wedged_handle().await;
                }
                Err(McpAppError::from(HidError::Timeout {
                    request_id,
                    timeout_ms,
                }))
            }
            Err(other) => Err(McpAppError::from(other)),
        }
    }

    /// Cycle a wedged USB-HID handle via `HidSession::reconnect()` so a stalled IOKit reader
    /// recovers cleanly instead of wedging all subsequent tool calls.
    async fn reset_wedged_handle(&self) {
        let _ = self.inner.session.reconnect().await;
    }

    async fn send_json(&self, command_name: &str, mut body: JsonValue) -> McpResult<u64> {
        let ver = self.protocol_version().await;
        let cmd = *NAME_TO_CMD.get(command_name).ok_or_else(|| {
            McpAppError::Protocol(format!("unknown QC command name {command_name:?}"))
        })?;
        let desc = message_descriptor(cmd, ver)?;
        let req_id = self.inner.session.next_request_id();
        if desc.get_field_by_name("request_id").is_some()
            && let Some(obj) = body.as_object_mut()
        {
            obj.insert("request_id".into(), json!(req_id));
        }

        let wire = encode_json_message(cmd, &body, ver)?;
        self.inner.session.send_raw_message(wire).await?;
        Ok(req_id)
    }

    async fn check_generic_error(&self) -> McpResult<()> {
        let errs = self
            .inner
            .session
            .drain_broadcasts(Some(CMD_GENERIC_ERROR))
            .await?;
        if let Some(last) = errs.last() {
            let decoded = self
                .decode_envelope_json(CMD_GENERIC_ERROR, &last.raw_frame, false)
                .await
                .unwrap_or_else(|_| json!({}));
            return Err(McpAppError::DeviceRefused(format!(
                "device reported GenericError: {decoded}"
            )));
        }
        Ok(())
    }

    async fn send_grid_delta(&self, body: JsonValue) -> McpResult<()> {
        // Clear any stale GenericError before sending this delta.
        let _ = self
            .inner
            .session
            .drain_broadcasts(Some(CMD_GENERIC_ERROR))
            .await;
        self.send_json("Grid", body).await?;
        if !self.inner.config.op_pace.is_zero() {
            tokio::time::sleep(self.inner.config.op_pace).await;
        } else {
            // Yield briefly so mock/async RX pump can surface immediate GenericError frames.
            tokio::task::yield_now().await;
        }
        self.check_generic_error().await
    }

    // ========================================================================
    // 1. `cortex_device` Operations
    // ========================================================================

    /// Open USB-HID session (probing `KeepAlive` + `Version` liveness when already `Online` and
    /// automatically resetting wedged handles), negotiate CorOS protocol generation, and return device summary.
    pub async fn connect(&self) -> McpResult<JsonValue> {
        let closes_before = self
            .inner
            .session
            .stats()
            .await
            .map(|s| s.reconnect_count)
            .unwrap_or(0);

        // `HidSession::connect()` probes liveness (`KeepAlive` + `Version` READ) when already Online
        // and automatically re-opens + re-handshakes if the handle was stale/wedged.
        let mut dev_info = self.inner.session.connect().await?;

        // If the handshake already captured a `Version` reply (in `broadcasts` or `stats.firmware_version`),
        // reuse it directly rather than issuing a redundant `Version` READ while the device is flushing
        // initial state subscriptions.
        let mut version_reply = None;
        if let Ok(ver_frames) = self
            .inner
            .session
            .drain_broadcasts(Some(qc_hid::CMD_VERSION))
            .await
            && let Some(last) = ver_frames.last()
            && let Ok(decoded) = self
                .decode_envelope_json(last.command_id, &last.raw_frame, false)
                .await
        {
            version_reply = Some(decoded);
        }
        let has_handshake_fw = self
            .inner
            .session
            .stats()
            .await
            .ok()
            .and_then(|s| s.firmware_version)
            .is_some();

        if version_reply.is_none() && !has_handshake_fw {
            version_reply = match self
                .request_json_inner(
                    "Version",
                    json!({ "action": "READ" }),
                    self.inner.config.request_timeout,
                    false,
                    false,
                )
                .await
            {
                Ok(v) => Some(v),
                Err(_) => {
                    // Handle wedged right after open: force an explicit `HidSession::reconnect()` once.
                    dev_info = self.inner.session.reconnect().await?;
                    let v2 = self
                        .request_json_inner(
                            "Version",
                            json!({ "action": "READ" }),
                            self.inner.config.request_timeout,
                            false,
                            false,
                        )
                        .await?;
                    Some(v2)
                }
            };
        }

        let identity = self.apply_version_reply(version_reply).await;
        let _ = self.complete_pending_recovery_if_online().await;

        let stats = self.inner.session.stats().await?;
        let reconnected = stats.reconnect_count > closes_before;
        Ok(json!({
            "status": "connected",
            "reconnected": reconnected,
            "state": format!("{:?}", stats.state),
            "usb_device": {
                "vid": format!("0x{:04x}", dev_info.vid),
                "pid": format!("0x{:04x}", dev_info.pid),
                "product_name": dev_info.product_name,
            },
            "firmware": identity.firmware.clone().unwrap_or_else(|| "unknown".into()),
            "device_name": identity.custom_name,
            "device_type": identity.device_type.clone().unwrap_or_else(|| "QC".into()),
            "protocol_generation": identity.protocol_version.as_str(),
            "protocol_generation_verified": identity.protocol_verified,
            "features": Self::supported_features_map(identity.protocol_version),
        }))
    }

    /// Cleanly disconnect from the Quad Cortex so Cortex Control can use the device.
    pub async fn disconnect(&self) -> McpResult<JsonValue> {
        self.inner.session.disconnect().await?;
        Ok(json!({
            "status": "disconnected",
            "state": format!("{:?}", self.inner.session.state()),
        }))
    }

    async fn negotiate_version(&self) -> DeviceIdentity {
        let version_reply = self
            .request_json_inner(
                "Version",
                json!({ "action": "READ" }),
                self.inner.config.request_timeout,
                false,
                false,
            )
            .await
            .ok();
        self.apply_version_reply(version_reply).await
    }

    async fn apply_version_reply(&self, version_reply: Option<JsonValue>) -> DeviceIdentity {
        let stats_fw = self
            .inner
            .session
            .stats()
            .await
            .ok()
            .and_then(|s| s.firmware_version);

        let mut ident = DeviceIdentity::default();
        if let Some(v) = version_reply {
            let zenos = v
                .get("zenos_git_hash")
                .and_then(JsonValue::as_str)
                .unwrap_or("")
                .to_string();
            let app_fw = v
                .get("app_fw_version")
                .and_then(JsonValue::as_str)
                .unwrap_or("")
                .to_string();
            let fw = if looks_like_semver(&zenos) {
                Some(zenos)
            } else if looks_like_semver(&app_fw) {
                Some(app_fw)
            } else {
                stats_fw
            };

            ident.protocol_version = match fw.as_deref() {
                Some(f) => ProtocolVersion::from_firmware(f),
                None => ProtocolVersion::LATEST,
            };
            ident.protocol_verified = fw.is_some();
            ident.firmware = fw;
            ident.custom_name = v
                .get("custom_name")
                .and_then(JsonValue::as_str)
                .unwrap_or("")
                .to_string();
            ident.device_type = v
                .get("device_type")
                .and_then(JsonValue::as_str)
                .map(ToOwned::to_owned);
            ident.serial_number = v
                .get("device_serial_number")
                .and_then(JsonValue::as_str)
                .unwrap_or("")
                .to_string();
            ident.raw_version_fields = v;
        } else if let Some(fw) = stats_fw {
            ident.protocol_version = ProtocolVersion::from_firmware(&fw);
            ident.protocol_verified = true;
            ident.firmware = Some(fw);
        }

        *self.inner.identity.lock().await = ident.clone();
        ident
    }

    fn supported_features_map(ver: ProtocolVersion) -> JsonValue {
        let mut map = JsonMap::new();
        for feat in [
            "dual_footswitch",
            "favorites_by_type",
            "midi_clock_readout",
            "model_presets",
        ] {
            map.insert(
                feat.to_string(),
                JsonValue::Bool(ver.supports(feat).unwrap_or(false)),
            );
        }
        JsonValue::Object(map)
    }

    /// Consolidated `cortex_device` `status` query: connection state, device info, CPU load,
    /// output meter, tempo, mode, and current preset position.
    pub async fn status(&self, detail: bool, meter_hold_ms: Option<u64>) -> McpResult<JsonValue> {
        let state = self.inner.session.state();
        let tx_state = self.tx_state().await;
        let stats_opt = self.inner.session.stats().await.ok();

        if state != SessionState::Online {
            let hint = match state {
                SessionState::Reconnecting => {
                    "Quad Cortex USB link is currently reconnecting. Wait a moment and retry."
                }
                _ => "Not connected to Quad Cortex. Call `cortex_device` with `{\"action\": \"connect\"}` first.",
            };
            return Ok(json!({
                "connection": {
                    "state": format!("{state:?}"),
                    "connected": false,
                    "tx_state": tx_state.as_str(),
                    "reconnect_count": stats_opt.as_ref().map(|s| s.reconnect_count).unwrap_or(0),
                    "rx_buffered": stats_opt.as_ref().map(|s| s.rx_buffered).unwrap_or(0),
                    "rx_dropped": stats_opt.as_ref().map(|s| s.rx_dropped).unwrap_or(0),
                },
                "device_info": JsonValue::Null,
                "cpu_load": JsonValue::Null,
                "output_meter": JsonValue::Null,
                "tempo": JsonValue::Null,
                "mode": JsonValue::Null,
                "preset_position": JsonValue::Null,
                "hint": hint,
            }));
        }

        let _ = self.complete_pending_recovery_if_online().await;

        let ident = {
            let cur = self.inner.identity.lock().await.clone();
            if cur.firmware.is_none() {
                self.negotiate_version().await
            } else {
                cur
            }
        };

        let device_info = json!({
            "firmware": ident.firmware.clone().unwrap_or_else(|| "?".into()),
            "device_name": ident.custom_name,
            "device_type": ident.device_type.clone().unwrap_or_else(|| "QC".into()),
            "serial_number": ident.serial_number,
            "protocol_generation": ident.protocol_version.as_str(),
            "protocol_generation_verified": ident.protocol_verified,
            "connected_device": stats_opt.as_ref().and_then(|s| s.connected_device.clone()),
            "features": Self::supported_features_map(ident.protocol_version),
        });

        let cpu_load = self.read_cpu_load(detail).await;
        let hold = meter_hold_ms
            .map(Duration::from_millis)
            .unwrap_or(self.inner.config.meter_hold_default);
        let output_meter = self.read_output_meter(hold, detail).await;
        let tempo = self.read_tempo(ident.protocol_version).await;
        let mode = self.read_mode().await.unwrap_or_else(|e| json!({ "note": e.to_string() }));
        let preset_position = self
            .read_setlist_position_summary(ident.device_type.as_deref())
            .await
            .unwrap_or_else(|e| json!({ "note": e.to_string() }));

        Ok(json!({
            "connection": {
                "state": "Online",
                "connected": true,
                "tx_state": self.tx_state().await.as_str(),
                "heartbeats_sent": stats_opt.as_ref().map(|s| s.heartbeats_sent).unwrap_or(0),
                "reconnect_count": stats_opt.as_ref().map(|s| s.reconnect_count).unwrap_or(0),
                "pending_requests": stats_opt.as_ref().map(|s| s.pending_requests).unwrap_or(0),
                "rx_buffered": stats_opt.as_ref().map(|s| s.rx_buffered).unwrap_or(0),
                "rx_dropped": stats_opt.as_ref().map(|s| s.rx_dropped).unwrap_or(0),
            },
            "device_info": device_info,
            "cpu_load": cpu_load,
            "output_meter": output_meter,
            "tempo": tempo,
            "mode": mode,
            "preset_position": preset_position,
        }))
    }

    async fn read_cpu_load(&self, detail: bool) -> JsonValue {
        let mut envs = self
            .inner
            .session
            .drain_broadcasts(Some(CMD_CPU_LOAD))
            .await
            .unwrap_or_default();

        if envs.is_empty() && !self.inner.config.cpu_hold_timeout.is_zero() {
            let mut rx = self.inner.session.subscribe_broadcasts();
            let wait = tokio::time::timeout(self.inner.config.cpu_hold_timeout, async {
                while let Ok(env) = rx.recv().await {
                    if env.command_id == CMD_CPU_LOAD {
                        return Some(env);
                    }
                }
                None
            })
            .await;
            if let Ok(Some(env)) = wait {
                envs.push(env);
            }
            // Drain any remaining queued CPU broadcasts so we take the freshest frame.
            let _ = self.inner.session.drain_broadcasts(Some(CMD_CPU_LOAD)).await;
        }

        let Some(latest) = envs.last() else {
            return json!({ "note": "no CPULoad telemetry frame captured yet" });
        };

        let Ok(msg) = self
            .decode_envelope_json(CMD_CPU_LOAD, &latest.raw_frame, false)
            .await
        else {
            return json!({ "note": "failed to decode CPULoad telemetry frame" });
        };

        let total = msg
            .get("cpu_total_load")
            .and_then(JsonValue::as_f64)
            .unwrap_or(0.0);
        let total_rounded = (total * 10.0).round() / 10.0;
        if !detail {
            return json!({ "total_percent": total_rounded });
        }

        let catalog = Catalog::embedded();
        let mut block_names: BTreeMap<(usize, usize), String> = BTreeMap::new();
        let cached_preset = self.host_view().await;
        if let Some(ref bp) = cached_preset
            && let Some(chains) = bp.get("chains").and_then(JsonValue::as_array)
        {
            for (r_idx, ch) in chains.iter().enumerate() {
                if let Some(models) = ch.get("models").and_then(JsonValue::as_array) {
                    for (c_idx, m) in models.iter().enumerate() {
                        let h = m.get("hash").and_then(JsonValue::as_u64).unwrap_or(0) as u32;
                        if h > 0
                            && let Some(entry) = catalog.lookup(h)
                        {
                            block_names.insert((r_idx, c_idx), entry.name.clone());
                        }
                    }
                }
            }
        }

        let mut core1 = 0.0f64;
        let mut core2 = 0.0f64;
        let mut blocks = Vec::new();
        if let Some(chains) = msg.get("chains").and_then(JsonValue::as_array) {
            for (r_idx, ch) in chains.iter().enumerate() {
                if let Some(cols) = ch.get("columns").and_then(JsonValue::as_array) {
                    for (c_idx, col) in cols.iter().enumerate() {
                        let load = col
                            .get("cpu_load")
                            .and_then(JsonValue::as_f64)
                            .unwrap_or(0.0);
                        let rounded = (load * 10_000.0).round() / 10_000.0;
                        if rounded <= 0.0 {
                            continue;
                        }
                        let on_core2 = col
                            .get("is_on_core2")
                            .and_then(JsonValue::as_bool)
                            .unwrap_or(false);
                        if on_core2 {
                            core2 += rounded;
                        } else {
                            core1 += rounded;
                        }
                        blocks.push((
                            rounded,
                            json!({
                                "row": r_idx,
                                "col": c_idx,
                                "cpu": rounded,
                                "core": if on_core2 { 2 } else { 1 },
                                "name": block_names.get(&(r_idx, c_idx)).cloned().unwrap_or_default(),
                            }),
                        ));
                    }
                }
            }
        }
        blocks.sort_by(|a, b| b.0.partial_cmp(&a.0).unwrap_or(std::cmp::Ordering::Equal));
        let sorted_blocks: Vec<JsonValue> = blocks.into_iter().map(|(_, v)| v).collect();

        json!({
            "total_percent": total_rounded,
            "by_core_weight": {
                "core1": (core1 * 1000.0).round() / 1000.0,
                "core2": (core2 * 1000.0).round() / 1000.0,
            },
            "blocks": sorted_blocks,
            "hint": "Delete (not bypass) blocks to reduce DSP load; prefer mono over stereo where possible.",
        })
    }

    async fn read_output_meter(&self, hold: Duration, detail: bool) -> JsonValue {
        let mut envs = self
            .inner
            .session
            .drain_broadcasts(Some(CMD_IO_METER))
            .await
            .unwrap_or_default();

        if envs.is_empty() {
            // Subscribe via IOMeter CREATE if nothing is streaming yet.
            let mut rx = self.inner.session.subscribe_broadcasts();
            let _ = self.send_json("IOMeter", json!({ "action": "CREATE" })).await;
            if !hold.is_zero() {
                let deadline = Instant::now() + hold;
                while Instant::now() < deadline {
                    let rem = deadline.saturating_duration_since(Instant::now());
                    match tokio::time::timeout(rem, rx.recv()).await {
                        Ok(Ok(env)) if env.command_id == CMD_IO_METER => envs.push(env),
                        Ok(Ok(_)) => continue,
                        _ => break,
                    }
                }
            } else {
                tokio::task::yield_now().await;
                envs.extend(
                    self.inner
                        .session
                        .drain_broadcasts(Some(CMD_IO_METER))
                        .await
                        .unwrap_or_default(),
                );
            }
        }

        if envs.is_empty() {
            return json!({
                "note": "no IOMeter update captured",
                "subscribed": true,
                "hint": "The Quad Cortex only emits IOMeter frames while audio is actively moving; play a note to observe peak levels.",
            });
        }

        let mut msgs = Vec::with_capacity(envs.len());
        for env in &envs {
            if let Ok(m) = self
                .decode_envelope_json(CMD_IO_METER, &env.raw_frame, false)
                .await
            {
                msgs.push(m);
            }
        }
        if msgs.is_empty() {
            return json!({ "note": "no decodable IOMeter frames" });
        }

        let meter_db = |lvl: f64| -> JsonValue {
            if lvl <= 0.0 || !lvl.is_finite() {
                JsonValue::Null
            } else {
                let db = (20.0 * lvl.log10()).max(-40.0);
                json!((db * 10.0).round() / 10.0)
            }
        };

        let fold_field = |field: &str| -> JsonValue {
            let mut peak = 0.0f64;
            let mut last = 0.0f64;
            for m in &msgs {
                let v = m.get(field).and_then(JsonValue::as_f64).unwrap_or(0.0);
                if v > peak {
                    peak = v;
                }
                last = v;
            }
            json!({
                "peak": (peak * 100_000.0).round() / 100_000.0,
                "last": (last * 100_000.0).round() / 100_000.0,
                "peak_db": meter_db(peak),
                "last_db": meter_db(last),
            })
        };

        const PORTS: &[(&str, Option<&str>)] = &[
            ("input_1", None),
            ("input_2", None),
            ("return_1", None),
            ("return_2", None),
            ("xlr_1", Some("xlr_1_limiter")),
            ("xlr_2", Some("xlr_2_limiter")),
            ("out_3", Some("out_3_limiter")),
            ("out_4", Some("out_4_limiter")),
            ("send_1", None),
            ("send_2", None),
            ("hp_l", None),
            ("hp_r", None),
        ];

        let mut ports_map = JsonMap::new();
        let mut limiters_map = JsonMap::new();
        for &(port_name, lim_field) in PORTS {
            ports_map.insert(port_name.to_string(), fold_field(port_name));
            if let Some(lim) = lim_field {
                let active = msgs
                    .iter()
                    .any(|m| m.get(lim).and_then(JsonValue::as_f64).unwrap_or(0.0) > 0.0);
                limiters_map.insert(port_name.to_string(), JsonValue::Bool(active));
            }
        }
        let hp_lim = msgs.iter().any(|m| {
            m.get("hp_limiter_active")
                .and_then(JsonValue::as_bool)
                .unwrap_or(false)
        });
        limiters_map.insert("hp".into(), JsonValue::Bool(hp_lim));
        let any_limiting = limiters_map.values().any(|v| v.as_bool().unwrap_or(false));

        let mut out = json!({
            "samples": msgs.len(),
            "hold_ms": hold.as_millis() as u64,
            "ports": ports_map,
            "limiters": limiters_map,
            "any_limiting": any_limiting,
            "scale": { "raw": "linear amplitude 0..1", "db_floor": -40.0, "db_ceiling": 12.0 },
        });

        if detail && let Some(obj) = out.as_object_mut() {
            let mut grid_map = JsonMap::new();
            for g in [
                "grid_xlr_1",
                "grid_xlr_2",
                "grid_out_3",
                "grid_out_4",
                "grid_send_1",
                "grid_send_2",
            ] {
                grid_map.insert(g.to_string(), fold_field(g));
            }
            obj.insert("grid".into(), JsonValue::Object(grid_map));
        }

        out
    }

    async fn read_tempo(&self, version: ProtocolVersion) -> JsonValue {
        let mut out = JsonMap::new();
        if let Ok(tempo_msg) = self
            .request_json(
                "GlobalTempo",
                json!({ "action": "READ" }),
                self.inner.config.request_timeout,
                false,
            )
            .await
        {
            let vals: Vec<f64> = tempo_msg
                .get("params")
                .and_then(JsonValue::as_array)
                .map(|arr| {
                    arr.iter()
                        .filter_map(|p| {
                            p.get("param_values")
                                .and_then(JsonValue::as_array)
                                .and_then(|pvs| pvs.first())
                                .and_then(|pv| pv.get("float_value").and_then(JsonValue::as_f64))
                                .map(|v| (v * 10_000.0).round() / 10_000.0)
                        })
                        .collect()
                })
                .unwrap_or_default();
            out.insert("tempo_params".into(), json!(vals));
        } else {
            out.insert("tempo_params".into(), JsonValue::Null);
        }

        if let Some(bp) = self.host_view().await
            && let Some(bpm) = bp.get("tempo").and_then(JsonValue::as_u64)
            && bpm > 0
        {
            out.insert("preset_tempo_bpm".into(), json!(bpm));
        }

        if version.supports("midi_clock_readout").unwrap_or(false)
            && let Ok(settings) = self
                .request_json(
                    "GeneralSettings",
                    json!({ "action": "READ" }),
                    self.inner.config.request_timeout,
                    false,
                )
                .await
        {
            let ext_bpm = settings
                .get("external_midi_clock_tempo")
                .and_then(JsonValue::as_f64)
                .unwrap_or(0.0);
            let out_of_range = settings
                .get("external_midi_clock_out_of_range")
                .and_then(JsonValue::as_bool)
                .unwrap_or(false);
            let rounded_bpm = (ext_bpm * 1000.0).round() / 1000.0;
            out.insert("external_midi_clock_bpm".into(), json!(rounded_bpm));
            out.insert(
                "external_midi_clock_out_of_range".into(),
                json!(out_of_range),
            );
            out.insert("external_clock_present".into(), json!(rounded_bpm > 0.0));
        }

        JsonValue::Object(out)
    }

    async fn read_mode(&self) -> McpResult<JsonValue> {
        let msg = self
            .request_json(
                "Mode",
                json!({ "action": "READ" }),
                self.inner.config.request_timeout,
                false,
            )
            .await?;
        let active = msg.get("mode").and_then(JsonValue::as_u64).unwrap_or(0) as u32;
        let avail: Vec<u32> = msg
            .get("available_modes")
            .and_then(|am| am.get("modes"))
            .and_then(JsonValue::as_array)
            .map(|arr| {
                arr.iter()
                    .filter_map(|x| x.as_u64().map(|v| v as u32))
                    .collect()
            })
            .unwrap_or_default();
        let cycle: Vec<String> = avail.iter().map(|&id| mode_name(id)).collect();
        Ok(json!({
            "mode": active,
            "mode_name": mode_name(active),
            "available_modes": avail,
            "cycle": cycle,
        }))
    }

    async fn read_setlist_position_raw(&self) -> McpResult<(String, u32, bool)> {
        let msg = self
            .request_json(
                "SetlistPosition",
                json!({ "action": "READ" }),
                self.inner.config.request_timeout,
                false,
            )
            .await?;
        let folder = msg
            .get("folder_key")
            .and_then(JsonValue::as_str)
            .unwrap_or("")
            .to_string();
        let pos = msg.get("position").and_then(JsonValue::as_u64).unwrap_or(0) as u32;
        let is_factory = msg
            .get("is_factory")
            .and_then(JsonValue::as_bool)
            .unwrap_or(false);
        Ok((folder, pos, is_factory))
    }

    async fn read_setlist_position_summary(&self, dev_type: Option<&str>) -> McpResult<JsonValue> {
        let (folder, pos, is_factory) = self.read_setlist_position_raw().await?;
        Ok(json!({
            "folder_key": folder,
            "position": pos,
            "slot": bank_label(pos, dev_type),
            "is_factory": is_factory,
        }))
    }

    /// Set performance mode (`mode`) and/or footswitch mode cycle (`mode_cycle`).
    pub async fn set_mode(
        &self,
        mode: Option<ModeInput>,
        mode_cycle: Option<Vec<ModeInput>>,
    ) -> McpResult<JsonValue> {
        self.ensure_ready_for_device_op().await?;
        if mode.is_none() && mode_cycle.is_none() {
            return Err(McpAppError::InvalidParams(
                "`set_mode` requires `mode` and/or `mode_cycle`".into(),
            ));
        }

        if let Some(cycle_inputs) = mode_cycle {
            if cycle_inputs.is_empty() {
                return Err(McpAppError::InvalidParams(
                    "`mode_cycle` must contain at least one performance mode".into(),
                ));
            }
            let mut ids = Vec::with_capacity(cycle_inputs.len());
            for item in &cycle_inputs {
                ids.push(item.resolve()?);
            }
            self.send_json(
                "Mode",
                json!({
                    "action": "UPDATE",
                    "available_modes": { "modes": ids },
                }),
            )
            .await?;
            if !self.inner.config.op_pace.is_zero() {
                tokio::time::sleep(self.inner.config.op_pace).await;
            }
        }

        if let Some(target_input) = mode {
            let target_id = target_input.resolve()?;
            let current = self.read_mode().await?;
            if let Some(avail) = current
                .get("available_modes")
                .and_then(JsonValue::as_array)
                && !avail.is_empty()
                && !avail
                    .iter()
                    .any(|x| x.as_u64() == Some(u64::from(target_id)))
            {
                return Err(McpAppError::DeviceRefused(format!(
                    "mode {target_id} ({}) is not in this preset's mode cycle {avail:?}; pass `mode_cycle` to include it first",
                    mode_name(target_id)
                )));
            }
            self.send_json(
                "Mode",
                json!({
                    "action": "UPDATE",
                    "mode": target_id,
                }),
            )
            .await?;
        }

        self.read_mode().await
    }

    /// Set the Quad Cortex global physical Master Volume (`0.0..=1.0`).
    pub async fn set_volume(&self, volume: f64, engaged: bool) -> McpResult<JsonValue> {
        self.ensure_ready_for_device_op().await?;
        if !volume.is_finite() || !(0.0..=1.0).contains(&volume) {
            return Err(McpAppError::InvalidParams(format!(
                "master volume must be between 0.0 and 1.0, got {volume}"
            )));
        }
        self.send_json(
            "MasterVolume",
            json!({
                "action": "UPDATE",
                "volume": volume,
                "engaged": engaged,
            }),
        )
        .await?;
        Ok(json!({
            "status": "updated",
            "volume": volume,
            "engaged": engaged,
        }))
    }

    // ========================================================================
    // 2. `cortex_preset` & `cortex_preset_nav` Operations
    // ========================================================================

    async fn fetch_live_binary_preset(&self) -> McpResult<JsonValue> {
        let reply = self
            .request_json(
                "RecallPreset",
                json!({ "action": "READ" }),
                self.inner.config.preset_read_timeout,
                false,
            )
            .await?;
        let preset = reply.get("preset").cloned().ok_or_else(|| {
            McpAppError::Protocol("RecallPreset READ returned no `preset` payload".into())
        })?;
        Ok(preset)
    }

    /// Read the currently loaded preset (`cortex_preset` `action = "get"`).
    pub async fn get_preset(&self, raw: bool) -> McpResult<JsonValue> {
        let _guard = self.inner.op_mutex.lock().await;
        self.ensure_ready_for_device_op().await?;

        let bp = self.fetch_live_binary_preset().await?;
        {
            let mut batch = self.inner.batch.lock().await;
            if matches!(
                batch.tx_state,
                TxState::Idle | TxState::Committed | TxState::Aborted
            ) {
                batch.host_view = Some(bp.clone());
            }
        }

        let mut summary = preset_summary(&bp, Catalog::embedded());
        if raw && let Some(obj) = summary.as_object_mut() {
            obj.insert("raw_preset".into(), bp);
        }
        Ok(summary)
    }

    /// Switch active scene (`0..=7` / `"A".."H"`) and confirm via `Scene` READ.
    pub async fn switch_scene(&self, scene: SceneInput) -> McpResult<JsonValue> {
        self.ensure_ready_for_device_op().await?;
        let idx = scene.resolve()?;
        self.set_and_await_scene(idx).await?;
        Ok(json!({
            "scene": idx,
            "scene_letter": footswitch_name(idx),
        }))
    }

    async fn set_and_await_scene(&self, scene: u32) -> McpResult<()> {
        self.send_json(
            "Scene",
            json!({
                "action": "UPDATE",
                "selected_scene": scene,
            }),
        )
        .await?;
        let deadline = Instant::now() + self.inner.config.request_timeout;
        loop {
            let reply = self
                .request_json(
                    "Scene",
                    json!({ "action": "READ" }),
                    self.inner.config.request_timeout,
                    false,
                )
                .await?;
            let current = reply
                .get("selected_scene")
                .and_then(JsonValue::as_u64)
                .unwrap_or(0) as u32;
            if current == scene {
                return Ok(());
            }
            if Instant::now() >= deadline {
                return Err(McpAppError::DeviceRefused(format!(
                    "scene switch to {scene} ({}) was not confirmed by device (reported scene {current})",
                    footswitch_name(scene)
                )));
            }
            tokio::time::sleep(Duration::from_millis(15)).await;
        }
    }

    /// Recall a preset by setlist slot (`position` + `setlist_key`), `downloads_cloud_id`, or `plugin_key`.
    pub async fn recall_preset(
        &self,
        position: u32,
        setlist_key: Option<&str>,
        is_factory: bool,
        downloads_cloud_id: Option<&str>,
        plugin_key: Option<&str>,
    ) -> McpResult<JsonValue> {
        let _guard = self.inner.op_mutex.lock().await;
        self.ensure_ready_for_device_op().await?;
        self.recall_preset_locked(
            position,
            setlist_key,
            is_factory,
            downloads_cloud_id,
            plugin_key,
        )
        .await
    }

    async fn recall_preset_locked(
        &self,
        position: u32,
        setlist_key: Option<&str>,
        is_factory: bool,
        downloads_cloud_id: Option<&str>,
        plugin_key: Option<&str>,
    ) -> McpResult<JsonValue> {
        let dl = downloads_cloud_id.unwrap_or("").trim();
        let pk = plugin_key.unwrap_or("").trim();

        let effective_folder = if dl.is_empty() && pk.is_empty() {
            let given = setlist_key.unwrap_or("").trim();
            if !given.is_empty() {
                given.to_string()
            } else if !is_factory {
                let (cur_folder, _, _) = self
                    .read_setlist_position_raw()
                    .await
                    .unwrap_or_else(|_| (DEFAULT_USER_SETLIST.to_string(), 0, false));
                if cur_folder.is_empty() {
                    DEFAULT_USER_SETLIST.to_string()
                } else {
                    cur_folder
                }
            } else {
                String::new()
            }
        } else {
            String::new()
        };

        let update_body = if !dl.is_empty() {
            json!({
                "action": "UPDATE",
                "is_downloads": true,
                "key_in_downloads": dl,
            })
        } else if !pk.is_empty() {
            json!({
                "action": "UPDATE",
                "is_plugin": true,
                "key_in_plugin_folder": pk,
            })
        } else {
            json!({
                "action": "UPDATE",
                "folder_key": effective_folder,
                "position": position,
                "is_factory": is_factory,
            })
        };

        self.send_json("SetlistPosition", update_body).await?;
        if !self.inner.config.op_pace.is_zero() {
            tokio::time::sleep(self.inner.config.op_pace).await;
        }

        if dl.is_empty() && pk.is_empty() {
            let (now_folder, now_pos, _) = self.read_setlist_position_raw().await?;
            if now_pos != position {
                return Err(McpAppError::DeviceRefused(format!(
                    "device refused preset recall to position {position} in {effective_folder:?} (still at position {now_pos} in {now_folder:?})"
                )));
            }
        }

        let bp = self.fetch_live_binary_preset().await?;
        {
            let mut batch = self.inner.batch.lock().await;
            batch.host_view = Some(bp.clone());
            batch.baseline_saved = Some(bp.clone());
            batch.tx_state = TxState::Idle;
        }

        let dev_type = self.inner.identity.lock().await.device_type.clone();
        Ok(json!({
            "recalled_position": position,
            "slot": bank_label(position, dev_type.as_deref()),
            "setlist_key": effective_folder,
            "is_factory": is_factory,
            "preset": preset_summary(&bp, Catalog::embedded()),
        }))
    }

    /// Load a preset onto the Quad Cortex: either push an in-memory `BinaryPreset` JSON object
    /// onto the live grid (`preset_payload`) or switch presets by setlist/downloads/plugin address.
    pub async fn load_preset(
        &self,
        preset_payload: Option<JsonValue>,
        position: Option<u32>,
        setlist_key: Option<&str>,
        is_factory: bool,
        downloads_cloud_id: Option<&str>,
        plugin_key: Option<&str>,
    ) -> McpResult<JsonValue> {
        if let Some(payload) = preset_payload {
            let _guard = self.inner.op_mutex.lock().await;
            self.ensure_ready_for_device_op().await?;
            self.send_grid_delta(json!({
                "action": "UPDATE",
                "preset": payload,
            }))
            .await?;
            let bp = self.fetch_live_binary_preset().await?;
            self.inner.batch.lock().await.host_view = Some(bp.clone());
            return Ok(json!({
                "loaded": true,
                "source": "grid_payload",
                "preset": preset_summary(&bp, Catalog::embedded()),
            }));
        }

        let pos = position.unwrap_or(0);
        let folder = setlist_key.or(Some(DEFAULT_USER_SETLIST));
        let recalled = self
            .recall_preset(pos, folder, is_factory, downloads_cloud_id, plugin_key)
            .await?;
        Ok(json!({
            "loaded": true,
            "position": pos,
            "setlist_key": recalled.get("setlist_key").cloned().unwrap_or(json!("")),
            "preset": recalled.get("preset").cloned().unwrap_or(JsonValue::Null),
        }))
    }

    /// Clear all grid blocks, collapse all parallel splits, and restore clean single-chain routing.
    pub async fn clear_grid(&self) -> McpResult<JsonValue> {
        let _guard = self.inner.op_mutex.lock().await;
        self.ensure_ready_for_device_op().await?;
        let cleared = self.clear_grid_locked().await?;
        let bp = self.fetch_live_binary_preset().await?;
        self.inner.batch.lock().await.host_view = Some(bp.clone());
        Ok(json!({
            "cleared_blocks": cleared,
            "preset": preset_summary(&bp, Catalog::embedded()),
        }))
    }

    async fn clear_grid_locked(&self) -> McpResult<usize> {
        let bp = self.fetch_live_binary_preset().await?;
        let mut removed = 0usize;
        if let Some(chains) = bp.get("chains").and_then(JsonValue::as_array) {
            for (r_idx, ch) in chains.iter().enumerate() {
                if let Some(models) = ch.get("models").and_then(JsonValue::as_array) {
                    for (c_idx, m) in models.iter().enumerate() {
                        let h = m.get("hash").and_then(JsonValue::as_u64).unwrap_or(0);
                        if h > 0 {
                            let col = if models.len() < GRID_COLS as usize {
                                m.get("column")
                                    .and_then(JsonValue::as_u64)
                                    .unwrap_or(c_idx as u64) as u32
                            } else {
                                c_idx as u32
                            };
                            self.send_grid_delta(json!({
                                "action": "DELETE",
                                "preset": {
                                    "chains": [{ "row": r_idx as u32, "models": [{ "column": col }] }]
                                }
                            }))
                            .await?;
                            removed += 1;
                        }
                    }
                }
                self.send_grid_delta(json!({
                    "action": "UPDATE",
                    "preset": {
                        "chains": [{
                            "row": r_idx as u32,
                            "split_control_points": [{ "split": -1, "mix": -1 }]
                        }]
                    }
                }))
                .await?;
            }
        }

        self.send_grid_delta(json!({
            "action": "UPDATE",
            "preset": {
                "chains": [{
                    "row": 0,
                    "in_portid": IN_PORT_MAIN,
                    "out_portid": OUT_PORT_MAIN,
                }]
            }
        }))
        .await?;
        for r in 1..GRID_ROWS {
            self.send_grid_delta(json!({
                "action": "UPDATE",
                "preset": {
                    "chains": [{
                        "row": r,
                        "in_portid": 0,
                        "out_portid": 0,
                    }]
                }
            }))
            .await?;
        }
        Ok(removed)
    }

    /// Save the working grid to the currently loaded slot via `File` `CREATE` (`PROTOCOL.md` §6).
    pub async fn save_preset(&self, name: Option<&str>) -> McpResult<JsonValue> {
        let _guard = self.inner.op_mutex.lock().await;
        self.ensure_ready_for_device_op().await?;
        self.save_preset_locked(name).await
    }

    async fn save_preset_locked(&self, name: Option<&str>) -> McpResult<JsonValue> {
        let (raw_folder, position, _) = self.read_setlist_position_raw().await?;
        let folder = if raw_folder.is_empty() {
            DEFAULT_USER_SETLIST.to_string()
        } else {
            raw_folder
        };

        let explicit = name.unwrap_or("").trim();
        let resolved_name = if !explicit.is_empty() {
            explicit.to_string()
        } else {
            let dir = self.ensure_directory(false).await.ok();
            let occ_name = dir
                .as_ref()
                .and_then(|d| d.slot_occupant(&folder, position))
                .map(|f| f.name.trim().to_string())
                .filter(|s| !s.is_empty());
            if let Some(n) = occ_name {
                n
            } else {
                let bp = self.fetch_live_binary_preset().await?;
                let bp_name = bp
                    .get("name")
                    .and_then(JsonValue::as_str)
                    .unwrap_or("")
                    .trim()
                    .to_string();
                if bp_name.is_empty() || bp_name.eq_ignore_ascii_case("unsaved") {
                    return Err(McpAppError::InvalidParams(
                        "Current slot is Unsaved and has no preset name; pass `name` explicitly to avoid creating an untitled preset."
                            .into(),
                    ));
                }
                bp_name
            }
        };

        self.write_preset_file(&folder, position, &resolved_name)
            .await?;

        Ok(json!({
            "saved": resolved_name,
            "setlist": folder,
            "position": position,
        }))
    }

    /// Save the working grid to an explicit `(setlist_key, position)` with clobber protection.
    pub async fn save_preset_as(
        &self,
        name: &str,
        setlist_key: Option<&str>,
        position: Option<u32>,
        overwrite: bool,
    ) -> McpResult<JsonValue> {
        let _guard = self.inner.op_mutex.lock().await;
        self.ensure_ready_for_device_op().await?;

        let clean_name = name.trim();
        if clean_name.is_empty() {
            return Err(McpAppError::InvalidParams(
                "`save_as` requires a non-empty `name`".into(),
            ));
        }

        let (cur_folder, cur_pos, _) = self
            .read_setlist_position_raw()
            .await
            .unwrap_or_else(|_| (DEFAULT_USER_SETLIST.to_string(), 0, false));
        let folder = setlist_key
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .map(ToOwned::to_owned)
            .unwrap_or_else(|| {
                if cur_folder.is_empty() {
                    DEFAULT_USER_SETLIST.to_string()
                } else {
                    cur_folder
                }
            });
        let idx = position.unwrap_or(cur_pos);
        if idx >= 256 {
            return Err(McpAppError::InvalidParams(format!(
                "setlist position {idx} out of range (expected 0..=255)"
            )));
        }

        let mut replaced: Option<String> = None;
        if let Ok(dir) = self.ensure_directory(false).await
            && let Some(occ) = dir.slot_occupant(&folder, idx)
            && !occ.name.trim().is_empty()
        {
            if occ.name != clean_name && !overwrite {
                return Err(McpAppError::SlotOccupied {
                    folder_key: folder,
                    position: idx,
                    occupant: occ.name.clone(),
                });
            }
            replaced = Some(occ.name.clone());
        }

        self.write_preset_file(&folder, idx, clean_name).await?;
        Ok(json!({
            "saved_as": clean_name,
            "setlist": folder,
            "position": idx,
            "replaced": replaced,
        }))
    }

    async fn write_preset_file(
        &self,
        folder_key: &str,
        position: u32,
        name: &str,
    ) -> McpResult<()> {
        let _ = self
            .inner
            .session
            .drain_broadcasts(Some(CMD_GENERIC_ERROR))
            .await;
        self.send_json(
            "File",
            json!({
                "action": "CREATE",
                "folder": {
                    "key": folder_key,
                    "files": [{
                        "index": position as i32,
                        "name": name,
                    }]
                }
            }),
        )
        .await?;
        if !self.inner.config.op_pace.is_zero() {
            tokio::time::sleep(self.inner.config.op_pace).await;
        } else {
            tokio::task::yield_now().await;
        }
        self.check_generic_error().await?;

        if let Some(ref mut cat) = self.inner.directory.lock().await.catalog {
            cat.record_saved_preset(folder_key, position, name);
        }
        if let Ok(bp) = self.fetch_live_binary_preset().await {
            let mut batch = self.inner.batch.lock().await;
            batch.baseline_saved = Some(bp.clone());
            batch.host_view = Some(bp);
        }
        Ok(())
    }

    /// List empty (`"Unsaved"`) slots in `setlist_key`.
    pub async fn list_empty_slots(
        &self,
        setlist_key: Option<&str>,
        limit: usize,
        refresh: bool,
    ) -> McpResult<JsonValue> {
        self.ensure_ready_for_device_op().await?;
        let target_folder = setlist_key
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .unwrap_or(DEFAULT_USER_SETLIST);
        let dir = self.ensure_directory(refresh).await?;
        let source = self.inner.directory.lock().await.source;
        let dev_type = self.inner.identity.lock().await.device_type.clone();
        let current_open = self
            .read_setlist_position_raw()
            .await
            .ok()
            .and_then(|(f, p, is_fact)| (f == target_folder && !is_fact).then_some(p));

        dir.list_empty_slots(
            target_folder,
            current_open,
            dev_type.as_deref(),
            limit.clamp(1, 256),
            source,
        )
        .ok_or_else(|| {
            McpAppError::InvalidParams(format!(
                "setlist folder {target_folder:?} not found in device directory (source={source})"
            ))
        })
    }

    // ========================================================================
    // 3. Atomic Preset Batch Engine (`cortex_preset` `build` & `edit`, `PresetEdit.tla`)
    // ========================================================================

    /// Build a complete preset declaratively (`cortex_preset` `action = "build"`) under full snapshot/rollback protection.
    pub async fn build_preset(
        &self,
        spec: PresetBuildSpec,
        clear: bool,
        save: bool,
        save_name: Option<String>,
    ) -> McpResult<JsonValue> {
        let effective_save_name = save_name.or_else(|| spec.name.clone());
        let ops = spec.into_edit_ops();
        self.execute_atomic_batch(ops, clear, save, effective_save_name)
            .await
    }

    /// Apply a sequence of declarative edits atomically (`cortex_preset` `action = "edit"`).
    pub async fn edit_preset(
        &self,
        ops: Vec<PresetEditOp>,
        save: bool,
        save_name: Option<String>,
    ) -> McpResult<JsonValue> {
        if ops.is_empty() {
            return Err(McpAppError::InvalidParams(
                "`edit` requires at least one operation in `operations`".into(),
            ));
        }
        self.execute_atomic_batch(ops, false, save, save_name).await
    }

    async fn execute_atomic_batch(
        &self,
        ops: Vec<PresetEditOp>,
        clear_first: bool,
        save: bool,
        save_name: Option<String>,
    ) -> McpResult<JsonValue> {
        let _guard = self.inner.op_mutex.lock().await;
        self.ensure_ready_for_device_op().await?;

        let catalog = Catalog::embedded();
        let version = self.protocol_version().await;
        for op in &ops {
            op.validate(catalog, version)?;
        }

        // 1. `BeginBatch`: capture pre-batch `snapshot` while keeping `host_view = snapshot`.
        let snapshot = self.fetch_live_binary_preset().await?;
        {
            let mut batch = self.inner.batch.lock().await;
            batch.snapshot = Some(snapshot.clone());
            if batch.baseline_saved.is_none() {
                batch.baseline_saved = Some(snapshot.clone());
            }
            batch.host_view = Some(snapshot.clone());
            batch.tx_state = TxState::Applying;
        }

        // Track current block hashes at (row, col) as edits progress so `set_param("GAIN")`
        // works even on blocks added earlier in the SAME batch!
        let mut live_hashes = Self::seed_block_hash_map(&snapshot);

        if clear_first {
            if let Err(err) = self.clear_grid_locked().await {
                return self.handle_batch_failure(0, err, &snapshot).await;
            }
            live_hashes.clear();
        }

        // 2. `StepApply`: apply operations `0..ops.len()` sequentially.
        for (idx, op) in ops.iter().enumerate() {
            if let Err(err) = self
                .apply_single_edit_op(op, &mut live_hashes, catalog, version)
                .await
            {
                return self.handle_batch_failure(idx, err, &snapshot).await;
            }
        }

        // Verify live grid after all deltas.
        let updated_grid = match self.fetch_live_binary_preset().await {
            Ok(bp) => bp,
            Err(err) => {
                return self
                    .handle_batch_failure(ops.len().saturating_sub(1), err, &snapshot)
                    .await;
            }
        };

        // 3. `StepCommitSave` (only if `save == true` and ALL deltas succeeded).
        let mut saved_result = JsonValue::Null;
        if save {
            self.inner.batch.lock().await.tx_state = TxState::CommittingSave;
            match self.save_preset_locked(save_name.as_deref()).await {
                Ok(sv) => {
                    saved_result = sv;
                }
                Err(err) => {
                    return self.handle_batch_failure(ops.len(), err, &snapshot).await;
                }
            }
        }

        // 4. `Committed`: publish `updated_grid` into `host_view`.
        let final_grid = if save {
            self.fetch_live_binary_preset()
                .await
                .unwrap_or(updated_grid)
        } else {
            updated_grid
        };
        {
            let mut batch = self.inner.batch.lock().await;
            batch.host_view = Some(final_grid.clone());
            if save {
                batch.baseline_saved = Some(final_grid.clone());
            }
            batch.tx_state = TxState::Committed;
        }

        Ok(json!({
            "status": "committed",
            "tx_state": TxState::Committed.as_str(),
            "applied_ops": ops.len(),
            "cleared_first": clear_first,
            "saved": if save { saved_result } else { json!(false) },
            "preset": preset_summary(&final_grid, catalog),
        }))
    }

    fn seed_block_hash_map(preset_json: &JsonValue) -> BTreeMap<(u32, u32), u32> {
        let mut map = BTreeMap::new();
        if let Some(chains) = preset_json.get("chains").and_then(JsonValue::as_array) {
            for (r_idx, ch) in chains.iter().enumerate() {
                if let Some(models) = ch.get("models").and_then(JsonValue::as_array) {
                    for (c_idx, m) in models.iter().enumerate() {
                        let h = m.get("hash").and_then(JsonValue::as_u64).unwrap_or(0) as u32;
                        if h > 0 {
                            let col = if models.len() < GRID_COLS as usize {
                                m.get("column")
                                    .and_then(JsonValue::as_u64)
                                    .map(|c| c as u32)
                                    .unwrap_or(c_idx as u32)
                            } else {
                                c_idx as u32
                            };
                            map.insert((r_idx as u32, col), h);
                        }
                    }
                }
            }
        }
        map
    }

    async fn handle_batch_failure(
        &self,
        failed_op_index: usize,
        err: McpAppError,
        snapshot: &JsonValue,
    ) -> McpResult<JsonValue> {
        let reason = err.to_string();
        if self.inner.session.state() != SessionState::Online {
            warn!(
                failed_op_index,
                reason = %reason,
                "mid-batch USB disconnect detected; quarantining batch in RecoveryPending"
            );
            let mut batch = self.inner.batch.lock().await;
            batch.tx_state = TxState::RecoveryPending;
            batch.host_view = Some(snapshot.clone());
            return Err(McpAppError::BatchDisconnected {
                failed_op_index,
                reason,
            });
        }

        warn!(
            failed_op_index,
            reason = %reason,
            "batch operation failed while Online; rolling back working_grid to pre-batch snapshot"
        );
        self.inner.batch.lock().await.tx_state = TxState::RollingBack;
        match self.restore_preset_snapshot(snapshot).await {
            Ok(()) => {
                let mut batch = self.inner.batch.lock().await;
                batch.host_view = Some(snapshot.clone());
                batch.tx_state = TxState::Aborted;
                Err(McpAppError::BatchRolledBack {
                    failed_op_index,
                    reason,
                    rolled_back: true,
                })
            }
            Err(rb_err) => {
                warn!(error = %rb_err, "rollback interrupted by USB fault; entering RecoveryPending");
                let mut batch = self.inner.batch.lock().await;
                batch.host_view = Some(snapshot.clone());
                batch.tx_state = TxState::RecoveryPending;
                Err(McpAppError::BatchDisconnected {
                    failed_op_index,
                    reason: format!("{reason} (rollback deferred due to: {rb_err})"),
                })
            }
        }
    }

    /// Compensating rollback restoring the device's live `working_grid` to `snapshot`.
    async fn restore_preset_snapshot(&self, snapshot: &JsonValue) -> McpResult<()> {
        let snapshot_hashes = Self::seed_block_hash_map(snapshot);

        // Delete any block currently on the working grid that was empty in `snapshot`.
        if let Ok(current) = self.fetch_live_binary_preset().await {
            let current_hashes = Self::seed_block_hash_map(&current);
            for &(row, col) in current_hashes.keys() {
                if !snapshot_hashes.contains_key(&(row, col)) {
                    self.send_json(
                        "Grid",
                        json!({
                            "action": "DELETE",
                            "preset": {
                                "chains": [{ "row": row, "models": [{ "column": col }] }]
                            }
                        }),
                    )
                    .await?;
                }
            }

            // Remove any stomp assignment added during the aborted batch.
            if let Some(cur_stomps) = current
                .get("stomp_mode_assignments")
                .and_then(JsonValue::as_array)
            {
                let snap_stomps = snapshot
                    .get("stomp_mode_assignments")
                    .and_then(JsonValue::as_array)
                    .cloned()
                    .unwrap_or_default();
                for st in cur_stomps {
                    if !snap_stomps.contains(st) {
                        self.send_json(
                            "Grid",
                            json!({
                                "action": "DELETE",
                                "preset": { "stomp_mode_assignments": [st] }
                            }),
                        )
                        .await?;
                    }
                }
            }
        }

        // Restore each chain's routing + split geometry, then push full `snapshot` BinaryPreset.
        if let Some(chains) = snapshot.get("chains").and_then(JsonValue::as_array) {
            for (r_idx, ch) in chains.iter().enumerate() {
                let row = r_idx as u32;
                let ip = ch.get("in_portid").and_then(JsonValue::as_u64).unwrap_or(0) as u32;
                let op = ch
                    .get("out_portid")
                    .and_then(JsonValue::as_u64)
                    .unwrap_or(0) as u32;
                self.send_json(
                    "Grid",
                    json!({
                        "action": "UPDATE",
                        "preset": {
                            "chains": [{
                                "row": row,
                                "in_portid": ip,
                                "out_portid": op,
                                "split_control_points": ch.get("split_control_points")
                                    .cloned()
                                    .unwrap_or_else(|| json!([{ "split": -1, "mix": -1 }]))
                            }]
                        }
                    }),
                )
                .await?;
            }
        }

        self.send_json(
            "Grid",
            json!({
                "action": "UPDATE",
                "preset": snapshot,
            }),
        )
        .await?;

        // Restore `scene_labels` and `scene_colors` via their dedicated wire commands (`PROTOCOL.md` §7).
        if let Some(labels) = snapshot.get("scene_labels").and_then(JsonValue::as_array) {
            for (idx, lbl_val) in labels.iter().take(SCENES).enumerate() {
                if let Some(lbl) = lbl_val.as_str() {
                    self.send_json(
                        "SceneLabel",
                        json!({
                            "action": "UPDATE",
                            "index": idx as i32,
                            "label": lbl,
                        }),
                    )
                    .await?;
                }
            }
        }
        if let Some(colors) = snapshot.get("scene_colors").and_then(JsonValue::as_array) {
            for (idx, col_val) in colors.iter().take(SCENES).enumerate() {
                if let Some(col) = col_val.as_u64() {
                    self.send_json(
                        "SceneColor",
                        json!({
                            "action": "UPDATE",
                            "index": idx as i32,
                            "color": col as u32,
                        }),
                    )
                    .await?;
                }
            }
        }
        Ok(())
    }

    async fn apply_single_edit_op(
        &self,
        op: &PresetEditOp,
        live_hashes: &mut BTreeMap<(u32, u32), u32>,
        catalog: &Catalog,
        version: ProtocolVersion,
    ) -> McpResult<()> {
        match op {
            PresetEditOp::AddBlock {
                row,
                column,
                device_hash,
                model,
                params,
                normalized,
            } => {
                let hash = match (device_hash, model) {
                    (Some(h), _) if *h > 0 => *h,
                    (_, Some(m)) => resolve_model_hash(m, catalog).ok_or_else(|| {
                        McpAppError::InvalidParams(format!("unknown catalog model {m:?}"))
                    })?,
                    _ => {
                        return Err(McpAppError::InvalidParams(
                            "`add_block` missing `device_hash` or `model`".into(),
                        ));
                    }
                };
                // Pre-validate and convert all requested parameters BEFORE placing the block on the grid
                // so invalid parameter names/values fail fast without dirtying DSP state.
                let mut resolved_params: Vec<(u32, f64)> = Vec::new();
                if let Some(p_map) = params {
                    let is_norm = normalized.unwrap_or(false);
                    for (k, &val) in p_map {
                        let selector = ParamSelector::Name(k.clone());
                        let pidx = selector.resolve(hash, catalog)?;
                        let nv = to_wire_param_value(hash, pidx, val, is_norm, catalog)?;
                        resolved_params.push((pidx, nv));
                    }
                }

                // Always place the block via a standalone Grid UPDATE first (`add_block`), then apply
                // each parameter via dedicated `set_parameter` Grid UPDATEs (`Solid State Comp` 5004 rule).
                self.send_grid_delta(json!({
                    "action": "UPDATE",
                    "preset": {
                        "chains": [{
                            "row": row,
                            "models": [{ "hash": hash, "column": column }]
                        }]
                    }
                }))
                .await?;
                live_hashes.insert((*row, *column), hash);

                if !resolved_params.is_empty() {
                    if !self.inner.config.op_pace.is_zero() {
                        tokio::time::sleep(self.inner.config.op_pace).await;
                    }
                    for (pidx, nv) in resolved_params {
                        let param_delta = json!({
                            "action": "UPDATE",
                            "preset": {
                                "chains": [{
                                    "row": row,
                                    "models": [{
                                        "column": column,
                                        "params": [{
                                            "index": pidx,
                                            "param_values": [{ "float_value": nv }]
                                        }]
                                    }]
                                }]
                            }
                        });
                        if let Err(first_err) = self.send_grid_delta(param_delta.clone()).await {
                            // If DSP rejected the immediate parameter write while instantiating the new block,
                            // wait briefly for block placement to settle and retry `set_parameter` once.
                            if self.inner.session.state() == SessionState::Online
                                && matches!(first_err, McpAppError::DeviceRefused(_))
                            {
                                tokio::time::sleep(
                                    self.inner
                                        .config
                                        .op_pace
                                        .max(Duration::from_millis(20)),
                                )
                                .await;
                                self.send_grid_delta(param_delta).await?;
                            } else {
                                return Err(first_err);
                            }
                        }
                    }
                }
                Ok(())
            }
            PresetEditOp::RemoveBlock { row, column } => {
                self.send_grid_delta(json!({
                    "action": "DELETE",
                    "preset": {
                        "chains": [{
                            "row": row,
                            "models": [{ "column": column }]
                        }]
                    }
                }))
                .await?;
                live_hashes.remove(&(*row, *column));
                Ok(())
            }
            PresetEditOp::AddCapture {
                row,
                column,
                capture_key,
                capture_name,
                version: cap_ver,
                query,
            } => {
                let (key, name) = if let Some(k) = capture_key
                    .as_deref()
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                {
                    (
                        k.to_string(),
                        capture_name.clone().unwrap_or_default(),
                    )
                } else {
                    let q = query.as_deref().unwrap_or("").trim();
                    let dir = self.ensure_directory(false).await?;
                    let hits = dir.search(Some(q), Some("captures"), 1);
                    let first = hits.first().ok_or_else(|| {
                        McpAppError::InvalidParams(format!(
                            "no on-device Neural Capture matches {q:?}"
                        ))
                    })?;
                    (first.key.clone(), first.name.clone())
                };

                let hash = if cap_ver
                    .as_deref()
                    .is_some_and(|v| v.eq_ignore_ascii_case("v2") || v == "2")
                {
                    CAPTURE_V2_HASH
                } else {
                    CAPTURE_V1_HASH
                };

                self.send_grid_delta(json!({
                    "action": "UPDATE",
                    "preset": {
                        "chains": [{
                            "row": row,
                            "models": [{ "hash": hash, "column": column }]
                        }]
                    }
                }))
                .await?;
                live_hashes.insert((*row, *column), hash);

                self.send_grid_delta(json!({
                    "action": "UPDATE",
                    "preset": {
                        "chains": [{
                            "row": row,
                            "models": [{
                                "column": column,
                                "params": [{
                                    "index": CAPTURE_FILE_NAME_PARAM,
                                    "param_values": [{ "string_value": format!("{key}{name}") }]
                                }]
                            }]
                        }]
                    }
                }))
                .await
            }
            PresetEditOp::AddIr {
                row,
                column,
                ir_key,
                ir_name,
                stereo,
                query,
            } => {
                let (key, name) = if let Some(k) =
                    ir_key.as_deref().map(str::trim).filter(|s| !s.is_empty())
                {
                    (k.to_string(), ir_name.clone().unwrap_or_default())
                } else {
                    let q = query.as_deref().unwrap_or("").trim();
                    let dir = self.ensure_directory(false).await?;
                    let hits = dir.search(Some(q), Some("irs"), 1);
                    let first = hits.first().ok_or_else(|| {
                        McpAppError::InvalidParams(format!("no on-device IR matches {q:?}"))
                    })?;
                    (first.key.clone(), first.name.clone())
                };

                let hash = if stereo.unwrap_or(false) {
                    IR_SINGLE_STEREO_HASH
                } else {
                    IR_SINGLE_MONO_HASH
                };

                self.send_grid_delta(json!({
                    "action": "UPDATE",
                    "preset": {
                        "chains": [{
                            "row": row,
                            "models": [{ "hash": hash, "column": column }]
                        }]
                    }
                }))
                .await?;
                live_hashes.insert((*row, *column), hash);

                self.send_grid_delta(json!({
                    "action": "UPDATE",
                    "preset": {
                        "chains": [{
                            "row": row,
                            "models": [{
                                "column": column,
                                "params": [
                                    {
                                        "index": IR_PATH_PARAM,
                                        "param_values": [{ "string_value": key }]
                                    },
                                    {
                                        "index": IR_NAME_PARAM,
                                        "param_values": [{ "string_value": name }]
                                    }
                                ]
                            }]
                        }]
                    }
                }))
                .await
            }
            PresetEditOp::SetSplit {
                row,
                split_col,
                mix_col,
            } => {
                self.send_grid_delta(json!({
                    "action": "UPDATE",
                    "preset": {
                        "chains": [{
                            "row": row,
                            "split_control_points": [{ "split": split_col, "mix": mix_col }]
                        }]
                    }
                }))
                .await
            }
            PresetEditOp::RemoveSplit { row } => {
                self.send_grid_delta(json!({
                    "action": "UPDATE",
                    "preset": {
                        "chains": [{
                            "row": row,
                            "split_control_points": [{ "split": -1, "mix": -1 }]
                        }]
                    }
                }))
                .await
            }
            PresetEditOp::SetParam {
                row,
                column,
                param,
                value,
                device_hash,
                normalized,
            } => {
                let hash = self
                    .resolve_slot_model_hash(*row, *column, *device_hash, live_hashes)
                    .await?;
                let pidx = param.resolve(hash, catalog)?;
                let is_norm = normalized.unwrap_or(false);
                let nv = to_wire_param_value(hash, pidx, *value, is_norm, catalog)?;

                self.send_grid_delta(json!({
                    "action": "UPDATE",
                    "preset": {
                        "chains": [{
                            "row": row,
                            "models": [{
                                "column": column,
                                "params": [{
                                    "index": pidx,
                                    "param_values": [{ "float_value": nv }]
                                }]
                            }]
                        }]
                    }
                }))
                .await
            }
            PresetEditOp::SetSceneParams {
                row,
                column,
                param,
                values,
                device_hash,
                normalized,
            } => {
                let hash = self
                    .resolve_slot_model_hash(*row, *column, *device_hash, live_hashes)
                    .await?;
                let pidx = param.resolve(hash, catalog)?;
                let is_norm = normalized.unwrap_or(false);
                let mut wire_vals = Vec::with_capacity(values.len().min(SCENES));
                for &v in values.iter().take(SCENES) {
                    wire_vals.push(to_wire_param_value(hash, pidx, v, is_norm, catalog)?);
                }

                self.write_param_scenes(*row, *column, pidx, &wire_vals)
                    .await
            }
            PresetEditOp::SetLaneRouting {
                row,
                in_port,
                out_port,
            } => {
                if in_port.is_none() && out_port.is_none() {
                    return Err(McpAppError::InvalidParams(
                        "`set_lane_routing` requires `in_port` and/or `out_port`".into(),
                    ));
                }
                let mut ch = JsonMap::new();
                ch.insert("row".into(), json!(row));
                if let Some(ip) = in_port {
                    ch.insert("in_portid".into(), json!(ip));
                }
                if let Some(op) = out_port {
                    ch.insert("out_portid".into(), json!(op));
                }
                self.send_grid_delta(json!({
                    "action": "UPDATE",
                    "preset": { "chains": [JsonValue::Object(ch)] }
                }))
                .await
            }
            PresetEditOp::SetLaneInput {
                row,
                noise_reduction,
                input_gain_db,
                bypass,
                noise_reduction_scenes,
                input_gain_scenes,
                bypass_scenes,
                normalized,
            } => {
                let is_norm = normalized.unwrap_or(false);
                let mut any = false;

                // Input Gate Control (#28000): 0 = NOISE REDUCTION (0..100%), 1 = BYPASS (0/1), 3 = INPUT GAIN (-24..+24 dB)
                if let Some(nr) = noise_reduction {
                    any = true;
                    let nv = to_wire_param_value(INPUT_GATE_CONTROL_HASH, 0, *nr, is_norm, catalog)?;
                    self.write_lane_subblock_param(*row, "input_control", 0, 0, nv)
                        .await?;
                }
                if let Some(byp) = bypass {
                    any = true;
                    self.write_lane_subblock_param(
                        *row,
                        "input_control",
                        0,
                        1,
                        if *byp { 1.0 } else { 0.0 },
                    )
                    .await?;
                }
                if let Some(gain) = input_gain_db {
                    any = true;
                    let nv =
                        to_wire_param_value(INPUT_GATE_CONTROL_HASH, 3, *gain, is_norm, catalog)?;
                    self.write_lane_subblock_param(*row, "input_control", 0, 3, nv)
                        .await?;
                }
                if let Some(nr_sc) = noise_reduction_scenes {
                    any = true;
                    let mut vals = Vec::with_capacity(nr_sc.len().min(SCENES));
                    for &v in nr_sc.iter().take(SCENES) {
                        vals.push(to_wire_param_value(
                            INPUT_GATE_CONTROL_HASH,
                            0,
                            v,
                            is_norm,
                            catalog,
                        )?);
                    }
                    self.write_lane_subblock_scenes(*row, "input_control", 0, &vals)
                        .await?;
                }
                if let Some(byp_sc) = bypass_scenes {
                    any = true;
                    let vals: Vec<f64> = byp_sc
                        .iter()
                        .take(SCENES)
                        .map(|&b| if b { 1.0 } else { 0.0 })
                        .collect();
                    self.write_lane_subblock_scenes(*row, "input_control", 1, &vals)
                        .await?;
                }
                if let Some(ig_sc) = input_gain_scenes {
                    any = true;
                    let mut vals = Vec::with_capacity(ig_sc.len().min(SCENES));
                    for &v in ig_sc.iter().take(SCENES) {
                        vals.push(to_wire_param_value(
                            INPUT_GATE_CONTROL_HASH,
                            3,
                            v,
                            is_norm,
                            catalog,
                        )?);
                    }
                    self.write_lane_subblock_scenes(*row, "input_control", 3, &vals)
                        .await?;
                }

                if !any {
                    return Err(McpAppError::InvalidParams(
                        "`set_lane_input` requires at least one Input Gate Control parameter (`noise_reduction`, `input_gain_db`, `bypass`, or `*_scenes`)"
                            .into(),
                    ));
                }
                Ok(())
            }
            PresetEditOp::SetLaneOutput {
                row,
                volume,
                volume_db,
                pan,
                mute,
                solo,
                volume_scenes,
                volume_db_scenes,
                pan_scenes,
                mute_scenes,
                scenes,
            } => {
                // LaneOutputControl (#23000): 0 = VOLUME (-40..+12 dB), 1 = PAN (0..1), 2 = MUTE (0/1), 3 = SOLO (0/1)
                let resolved_vol = match (volume, volume_db) {
                    (Some(v), _) => Some(to_wire_param_value(
                        LANE_OUTPUT_CONTROL_HASH,
                        0,
                        *v,
                        true,
                        catalog,
                    )?),
                    (None, Some(db)) => Some(to_wire_param_value(
                        LANE_OUTPUT_CONTROL_HASH,
                        0,
                        *db,
                        false,
                        catalog,
                    )?),
                    (None, None) => None,
                };

                let mut eff_vol_scenes = volume_scenes.clone();
                let mut eff_mute_scenes = mute_scenes.clone();
                if let Some(shorthand) = scenes {
                    match shorthand {
                        LaneOutputScenes::Mute(flags) => {
                            if eff_mute_scenes.is_none() {
                                eff_mute_scenes = Some(flags.clone());
                            }
                        }
                        LaneOutputScenes::Volume(vals) => {
                            if eff_vol_scenes.is_none() {
                                eff_vol_scenes = Some(vals.clone());
                            }
                        }
                    }
                }

                let updates: [(u32, Option<f64>); 4] = [
                    (0, resolved_vol),
                    (1, *pan),
                    (2, mute.map(|b| if b { 1.0 } else { 0.0 })),
                    (3, solo.map(|b| if b { 1.0 } else { 0.0 })),
                ];
                let mut any = false;
                for (pidx, val_opt) in updates {
                    if let Some(val) = val_opt {
                        any = true;
                        self.write_lane_subblock_param(*row, "output_control", 0, pidx, val)
                            .await?;
                    }
                }

                if let Some(vs) = eff_vol_scenes {
                    any = true;
                    let mut wire_vals = Vec::with_capacity(vs.len().min(SCENES));
                    for &v in vs.iter().take(SCENES) {
                        wire_vals.push(to_wire_param_value(
                            LANE_OUTPUT_CONTROL_HASH,
                            0,
                            v,
                            true,
                            catalog,
                        )?);
                    }
                    self.write_lane_subblock_scenes(*row, "output_control", 0, &wire_vals)
                        .await?;
                }
                if let Some(vdbs) = volume_db_scenes {
                    any = true;
                    let mut wire_vals = Vec::with_capacity(vdbs.len().min(SCENES));
                    for &db in vdbs.iter().take(SCENES) {
                        wire_vals.push(to_wire_param_value(
                            LANE_OUTPUT_CONTROL_HASH,
                            0,
                            db,
                            false,
                            catalog,
                        )?);
                    }
                    self.write_lane_subblock_scenes(*row, "output_control", 0, &wire_vals)
                        .await?;
                }
                if let Some(ps) = pan_scenes {
                    any = true;
                    let wire_vals: Vec<f64> =
                        ps.iter().take(SCENES).map(|&p| p.clamp(0.0, 1.0)).collect();
                    self.write_lane_subblock_scenes(*row, "output_control", 1, &wire_vals)
                        .await?;
                }
                if let Some(ms) = eff_mute_scenes {
                    any = true;
                    let wire_vals: Vec<f64> = ms
                        .iter()
                        .take(SCENES)
                        .map(|&m| if m { 1.0 } else { 0.0 })
                        .collect();
                    self.write_lane_subblock_scenes(*row, "output_control", 2, &wire_vals)
                        .await?;
                }

                if !any {
                    return Err(McpAppError::InvalidParams(
                        "`set_lane_output` requires at least one parameter (`volume`, `volume_db`, `pan`, `mute`, `solo`, or per-scene `*_scenes` / `scenes`)"
                            .into(),
                    ));
                }
                Ok(())
            }
            PresetEditOp::SetMixer {
                row,
                column,
                level_a,
                pan_a,
                level_b,
                pan_b,
                phase,
                mixer_level,
            } => {
                let col = column.unwrap_or(0);
                let updates: [(u32, Option<f64>); 6] = [
                    (0, *level_a),
                    (1, *pan_a),
                    (2, *level_b),
                    (3, *pan_b),
                    (4, phase.map(|b| if b { 1.0 } else { 0.0 })),
                    (5, *mixer_level),
                ];
                let mut any = false;
                for (pidx, val_opt) in updates {
                    if let Some(val) = val_opt {
                        any = true;
                        self.send_grid_delta(json!({
                            "action": "UPDATE",
                            "preset": {
                                "chains": [{
                                    "row": row,
                                    "mixer": [{
                                        "column": col,
                                        "params": [{
                                            "index": pidx,
                                            "param_values": [{ "float_value": val }]
                                        }]
                                    }]
                                }]
                            }
                        }))
                        .await?;
                    }
                }
                if !any {
                    return Err(McpAppError::InvalidParams(
                        "`set_mixer` requires at least one mixer parameter".into(),
                    ));
                }
                Ok(())
            }
            PresetEditOp::SetBypass {
                row,
                column,
                bypassed,
                scenes,
            } => {
                if let Some(scene_flags) = scenes {
                    if scene_flags.is_empty() || scene_flags.len() > SCENES {
                        return Err(McpAppError::InvalidParams(
                            "`set_bypass` `scenes` must have 1..=8 booleans".into(),
                        ));
                    }
                    let bp = self.fetch_live_binary_preset().await?;
                    let (_hash, param_count) =
                        block_info_at(&bp, *row, *column).ok_or_else(|| {
                            McpAppError::InvalidParams(format!(
                                "no block at row {row}, column {column} to bypass"
                            ))
                        })?;
                    let bypass_param_idx = param_count as u32;
                    // 1. Assign bypass param (`len(model.params)`) to scenes.
                    self.send_grid_delta(json!({
                        "action": "UPDATE",
                        "preset": {
                            "chains": [{
                                "row": row,
                                "models": [{
                                    "column": column,
                                    "params": [{ "index": bypass_param_idx, "scene_mode": true }]
                                }]
                            }]
                        }
                    }))
                    .await?;
                    // 2. Confirm each scene switch and write single-flag bypass.
                    for (sc, &flag) in scene_flags.iter().take(SCENES).enumerate() {
                        self.set_and_await_scene(sc as u32).await?;
                        self.send_grid_delta(json!({
                            "action": "UPDATE",
                            "preset": {
                                "bypass": [{
                                    "row": row,
                                    "colBypass": [{
                                        "column": column,
                                        "sceneBypass": [{ "bypass": flag }]
                                    }]
                                }]
                            }
                        }))
                        .await?;
                    }
                    self.set_and_await_scene(0).await?;
                } else {
                    let want = bypassed.unwrap_or(true);
                    self.send_grid_delta(json!({
                        "action": "UPDATE",
                        "preset": {
                            "bypass": [{
                                "row": row,
                                "colBypass": [{
                                    "column": column,
                                    "sceneBypass": [{ "bypass": want }]
                                }]
                            }]
                        }
                    }))
                    .await?;
                }
                Ok(())
            }
            PresetEditOp::AssignStomp {
                row,
                column,
                footswitch,
                kind,
                momentary,
            } => {
                if !live_hashes.contains_key(&(*row, *column)) {
                    let bp = self.fetch_live_binary_preset().await?;
                    if block_info_at(&bp, *row, *column).is_none() {
                        return Err(McpAppError::InvalidParams(format!(
                            "no block at row {row}, column {column} for stomp assignment"
                        )));
                    }
                }
                let idx = parse_footswitch(footswitch).ok_or_else(|| {
                    McpAppError::InvalidParams(format!("invalid footswitch {footswitch:?}"))
                })?;
                let k = kind.as_deref().unwrap_or("primary");
                let mut assignment = json!({
                    "row": row,
                    "column": column,
                    "stomp_index": idx,
                });
                if version.supports("dual_footswitch").unwrap_or(false)
                    && let Some(obj) = assignment.as_object_mut()
                {
                    obj.insert(
                        "type".into(),
                        json!(if k == "secondary" { 1 } else { 0 }),
                    );
                }

                self.send_grid_delta(json!({
                    "action": "UPDATE",
                    "preset": { "stomp_mode_assignments": [assignment] }
                }))
                .await?;
                if !self.inner.config.stomp_settle.is_zero() {
                    tokio::time::sleep(self.inner.config.stomp_settle).await;
                }

                if let Some(mom) = momentary {
                    let mom_field = encode_stomp_momentary_field(idx, *mom, version);
                    self.send_grid_delta(json!({
                        "action": "UPDATE",
                        "preset": { "stomp_is_momentary": mom_field }
                    }))
                    .await?;
                }
                Ok(())
            }
            PresetEditOp::UnassignStomp {
                row,
                column,
                footswitch,
            } => {
                let idx = parse_footswitch(footswitch).ok_or_else(|| {
                    McpAppError::InvalidParams(format!("invalid footswitch {footswitch:?}"))
                })?;
                self.send_grid_delta(json!({
                    "action": "DELETE",
                    "preset": {
                        "stomp_mode_assignments": [{
                            "row": row,
                            "column": column,
                            "stomp_index": idx,
                        }]
                    }
                }))
                .await
            }
            PresetEditOp::AssignExpression {
                row,
                column,
                param,
                expression,
                expr_min,
                expr_max,
            } => {
                let hash = self
                    .resolve_slot_model_hash(*row, *column, None, live_hashes)
                    .await
                    .unwrap_or(0);
                let pidx = param.resolve(hash, catalog)?;
                self.send_grid_delta(json!({
                    "action": "UPDATE",
                    "preset": {
                        "chains": [{
                            "row": row,
                            "models": [{
                                "column": column,
                                "params": [{
                                    "index": pidx,
                                    "expression": expression,
                                    "expression_min": expr_min.unwrap_or(0.0),
                                    "expression_max": expr_max.unwrap_or(1.0),
                                }]
                            }]
                        }]
                    }
                }))
                .await
            }
            PresetEditOp::SetMeta {
                tempo,
                default_scene,
                scene_labels,
                scene_colors,
            } => {
                if let Some(labels) = scene_labels {
                    for (idx, lbl_opt) in labels.iter().take(SCENES).enumerate() {
                        if let Some(lbl) = lbl_opt {
                            self.send_json(
                                "SceneLabel",
                                json!({
                                    "action": "UPDATE",
                                    "index": idx as i32,
                                    "label": lbl,
                                }),
                            )
                            .await?;
                        }
                    }
                }
                if let Some(colors) = scene_colors {
                    for (idx, col_opt) in colors.iter().take(SCENES).enumerate() {
                        if let Some(col) = col_opt {
                            self.send_json(
                                "SceneColor",
                                json!({
                                    "action": "UPDATE",
                                    "index": idx as i32,
                                    "color": col,
                                }),
                            )
                            .await?;
                        }
                    }
                }
                if tempo.is_some() || default_scene.is_some() {
                    let mut p = JsonMap::new();
                    if let Some(t) = tempo {
                        p.insert("tempo".into(), json!(t));
                    }
                    if let Some(ds) = default_scene {
                        p.insert("default_scene".into(), json!(ds));
                    }
                    self.send_grid_delta(json!({
                        "action": "UPDATE",
                        "preset": JsonValue::Object(p),
                    }))
                    .await?;
                }
                Ok(())
            }
        }
    }

    async fn resolve_slot_model_hash(
        &self,
        row: u32,
        column: u32,
        explicit_hash: Option<u32>,
        live_hashes: &mut BTreeMap<(u32, u32), u32>,
    ) -> McpResult<u32> {
        if let Some(h) = explicit_hash.filter(|&h| h > 0) {
            return Ok(h);
        }
        if let Some(&h) = live_hashes.get(&(row, column)) {
            return Ok(h);
        }
        let bp = self.fetch_live_binary_preset().await?;
        if let Some((h, _)) = block_info_at(&bp, row, column) {
            live_hashes.insert((row, column), h);
            return Ok(h);
        }
        Ok(0)
    }

    async fn write_lane_subblock_param(
        &self,
        row: u32,
        sub_field: &str,
        column: u32,
        param_index: u32,
        norm_value: f64,
    ) -> McpResult<()> {
        let mut ch = JsonMap::new();
        ch.insert("row".into(), json!(row));
        ch.insert(
            sub_field.to_string(),
            json!([{
                "column": column,
                "params": [{
                    "index": param_index,
                    "param_values": [{ "float_value": norm_value }]
                }]
            }]),
        );
        self.send_grid_delta(json!({
            "action": "UPDATE",
            "preset": { "chains": [JsonValue::Object(ch)] }
        }))
        .await
    }

    async fn write_lane_subblock_scenes(
        &self,
        row: u32,
        sub_field: &str,
        param_index: u32,
        norm_values: &[f64],
    ) -> McpResult<()> {
        if norm_values.is_empty() || norm_values.len() > SCENES {
            return Err(McpAppError::InvalidParams(format!(
                "per-scene `{sub_field}` values must contain 1..=8 entries, got {}",
                norm_values.len()
            )));
        }

        // 1. Assign sub-block parameter (`input_control` / `output_control`) to scenes (`scene_mode: true`).
        let mut assign_ch = JsonMap::new();
        assign_ch.insert("row".into(), json!(row));
        assign_ch.insert(
            sub_field.to_string(),
            json!([{
                "column": 0,
                "params": [{ "index": param_index, "scene_mode": true }]
            }]),
        );
        self.send_grid_delta(json!({
            "action": "UPDATE",
            "preset": { "chains": [JsonValue::Object(assign_ch)] }
        }))
        .await?;

        // 2. Switch + confirm each scene and write active scene value.
        for (sc, &nv) in norm_values.iter().take(SCENES).enumerate() {
            self.set_and_await_scene(sc as u32).await?;
            self.write_lane_subblock_param(row, sub_field, 0, param_index, nv)
                .await?;
        }
        self.set_and_await_scene(0).await
    }

    async fn write_param_scenes(
        &self,
        row: u32,
        column: u32,
        param_index: u32,
        norm_values: &[f64],
    ) -> McpResult<()> {
        // 1. Assign param to scenes (`scene_mode: true`, no `param_values`).
        self.send_grid_delta(json!({
            "action": "UPDATE",
            "preset": {
                "chains": [{
                    "row": row,
                    "models": [{
                        "column": column,
                        "params": [{ "index": param_index, "scene_mode": true }]
                    }]
                }]
            }
        }))
        .await?;

        // 2. Confirm each scene switch via `Scene` READ, then write active scene's value.
        for (sc, &nv) in norm_values.iter().take(SCENES).enumerate() {
            self.set_and_await_scene(sc as u32).await?;
            self.send_grid_delta(json!({
                "action": "UPDATE",
                "preset": {
                    "chains": [{
                        "row": row,
                        "models": [{
                            "column": column,
                            "params": [{
                                "index": param_index,
                                "param_values": [{ "float_value": nv }]
                            }]
                        }]
                    }]
                }
            }))
            .await?;
        }
        self.set_and_await_scene(0).await
    }

    // ========================================================================
    // 4. `cortex_catalog` Operations
    // ========================================================================

    async fn ensure_directory(&self, refresh: bool) -> McpResult<DirectoryCatalog> {
        if !refresh && let Some(ref cached) = self.inner.directory.lock().await.catalog {
            return Ok(cached.clone());
        }

        if self.inner.session.state() == SessionState::Online {
            let mut rx = self.inner.session.subscribe_broadcasts();
            let _ = self.inner.session.drain_broadcasts(Some(CMD_FILE)).await;
            self.send_json("File", json!({ "action": "READ" })).await?;

            let mut file_msgs = Vec::new();
            let max_deadline = Instant::now() + self.inner.config.directory_max_timeout;
            let mut last_rx = Instant::now();

            let first_msg_timeout = self
                .inner
                .config
                .request_timeout
                .min(self.inner.config.directory_max_timeout);

            while Instant::now() < max_deadline {
                let quiet_limit = if file_msgs.is_empty() {
                    first_msg_timeout
                } else {
                    self.inner.config.directory_quiet_timeout
                };
                let quiet_left = quiet_limit.saturating_sub(last_rx.elapsed());
                let wait_dur = quiet_left
                    .min(max_deadline.saturating_duration_since(Instant::now()))
                    .max(Duration::from_millis(5));
                match tokio::time::timeout(wait_dur, rx.recv()).await {
                    Ok(Ok(env)) if env.command_id == CMD_FILE => {
                        if let Ok(m) = self
                            .decode_envelope_json(CMD_FILE, &env.raw_frame, false)
                            .await
                            && m.get("folder").is_some()
                        {
                            file_msgs.push(m);
                            last_rx = Instant::now();
                        }
                    }
                    Ok(Ok(_)) => continue,
                    _ => {
                        if last_rx.elapsed() >= quiet_limit {
                            break;
                        }
                    }
                }
            }

            let live_cat = DirectoryCatalog::from_file_messages(&file_msgs);
            if live_cat.total_files() > 0 || !file_msgs.is_empty() {
                let mut cache = self.inner.directory.lock().await;
                cache.catalog = Some(live_cat.clone());
                cache.source = "device";
                return Ok(live_cat);
            }
        }

        // Optional disk snapshot fallback (`QC_CATALOG_JSON`).
        if let Ok(snap_path) = std::env::var("QC_CATALOG_JSON")
            && !snap_path.is_empty()
            && let Ok(raw) = std::fs::read_to_string(&snap_path)
            && let Ok(snap_cat) = serde_json::from_str::<DirectoryCatalog>(&raw)
        {
            let mut cache = self.inner.directory.lock().await;
            cache.catalog = Some(snap_cat.clone());
            cache.source = "snapshot";
            return Ok(snap_cat);
        }

        if self.inner.session.state() != SessionState::Online {
            return Err(McpAppError::NotConnected);
        }

        let empty = DirectoryCatalog::default();
        let mut cache = self.inner.directory.lock().await;
        cache.catalog = Some(empty.clone());
        cache.source = "empty";
        Ok(empty)
    }

    /// `cortex_catalog` `action = "summary"`: embedded `ModelRepo.xml` summary + on-device directory counts.
    pub async fn catalog_summary(&self, refresh: bool) -> McpResult<JsonValue> {
        let catalog = Catalog::embedded();
        let categories = catalog.categories();
        let directory_json = match self.ensure_directory(refresh).await {
            Ok(dir) => {
                let src = self.inner.directory.lock().await.source;
                let mut counts = dir.summary_counts();
                if let Some(obj) = counts.as_object_mut() {
                    obj.insert("source".into(), json!(src));
                }
                counts
            }
            Err(McpAppError::NotConnected) => json!({
                "source": "disconnected",
                "note": "Connect with `cortex_device` (`action: \"connect\"`) to include on-device presets, IRs, and Neural Captures.",
            }),
            Err(other) => return Err(other),
        };

        Ok(json!({
            "models_catalog": {
                "total_models": catalog.len(),
                "category_count": categories.len(),
                "categories": categories,
            },
            "directory": directory_json,
        }))
    }

    /// `cortex_catalog` `action = "search"`: searches virtual device models (`ModelRepo.xml`)
    /// and/or on-device directory (`presets`, `irs`, `captures`).
    pub async fn catalog_search(
        &self,
        scope: Option<&str>,
        query: Option<&str>,
        category: Option<&str>,
        limit: usize,
        refresh: bool,
        include_params: bool,
    ) -> McpResult<JsonValue> {
        let cap_limit = limit.clamp(1, 200);
        let cat_lower = category.unwrap_or("").trim().to_ascii_lowercase();
        let is_dir_category = matches!(cat_lower.as_str(), "presets" | "irs" | "captures");

        let effective_scope = match scope.map(|s| s.trim().to_ascii_lowercase()).as_deref() {
            Some("directory") => "directory",
            Some("models") => "models",
            Some("all") => "all",
            Some(other) => {
                return Err(McpAppError::InvalidParams(format!(
                    "unknown catalog search `scope` {other:?}; expected 'models', 'directory', or 'all'"
                )));
            }
            None if is_dir_category => "directory",
            None => "all",
        };

        let mut models_out = Vec::new();
        if effective_scope == "models" || effective_scope == "all" {
            let model_cat = if is_dir_category { None } else { category };
            let hits = Catalog::embedded().search(query, model_cat);
            for m in hits.into_iter().take(cap_limit) {
                let mut item = json!({
                    "hash": m.hash,
                    "name": m.name,
                    "category": m.category,
                    "based_on": m.tm,
                });
                if include_params && let Some(obj) = item.as_object_mut() {
                    let params: Vec<JsonValue> = m
                        .parameters
                        .iter()
                        .map(|p| {
                            json!({
                                "index": p.index,
                                "name": p.name,
                                "type": p.param_type,
                                "min": p.min,
                                "max": p.max,
                                "units": p.units,
                            })
                        })
                        .collect();
                    obj.insert("parameters".into(), json!(params));
                }
                models_out.push(item);
            }
        }

        let mut directory_out = JsonValue::Null;
        if effective_scope == "directory" {
            let dir = self.ensure_directory(refresh).await?;
            let dir_cat = if is_dir_category { category } else { None };
            directory_out = json!(dir.search(query, dir_cat, cap_limit));
        } else if effective_scope == "all"
            && self.inner.session.state() == SessionState::Online
            && let Ok(dir) = self.ensure_directory(refresh).await
        {
            let dir_cat = if is_dir_category { category } else { None };
            directory_out = json!(dir.search(query, dir_cat, cap_limit));
        }

        Ok(json!({
            "scope": effective_scope,
            "models": models_out,
            "directory": directory_out,
        }))
    }

    /// `cortex_catalog` `action = "favorites"`: list device Favorites (`favorites = true`) or Recents (`false`).
    pub async fn list_favorites(&self, favorites: bool, kind: &str) -> McpResult<JsonValue> {
        self.ensure_ready_for_device_op().await?;
        let ver = self.protocol_version().await;
        let kind_id = match kind.trim().to_ascii_lowercase().as_str() {
            "" | "preset" | "presets" => 0,
            "ir" | "irs" => 1,
            "capture" | "captures" => 2,
            other => {
                return Err(McpAppError::InvalidParams(format!(
                    "`kind` must be 'preset', 'ir', or 'capture', got {other:?}"
                )));
            }
        };

        let mut req = json!({
            "action": "READ",
            "is_favorites": favorites,
        });
        if ver.supports("favorites_by_type").unwrap_or(false)
            && let Ok(desc) = message_descriptor(CMD_RECENTS_FAVORITES, ver)
            && desc.get_field_by_name("type").is_some()
            && let Some(obj) = req.as_object_mut()
        {
            obj.insert("type".into(), json!(kind_id));
        }

        let reply = self
            .request_json(
                "RecentsFavorites",
                req,
                self.inner.config.request_timeout,
                false,
            )
            .await?;

        let items: Vec<JsonValue> = reply
            .get("items")
            .and_then(JsonValue::as_array)
            .map(|arr| {
                arr.iter()
                    .map(|it| {
                        json!({
                            "name": it.get("name").and_then(JsonValue::as_str).unwrap_or(""),
                            "folder_name": it.get("folder_name").and_then(JsonValue::as_str).unwrap_or(""),
                            "setlist_key": it.get("folder_key").and_then(JsonValue::as_str).unwrap_or(""),
                            "is_factory": it.get("is_factory").and_then(JsonValue::as_bool).unwrap_or(false),
                            "is_plugin": it.get("is_plugin").and_then(JsonValue::as_bool).unwrap_or(false),
                            "product_key": it.get("product_key").and_then(JsonValue::as_str).unwrap_or(""),
                        })
                    })
                    .collect()
            })
            .unwrap_or_default();

        Ok(json!({
            "list": if favorites { "favorites" } else { "recents" },
            "kind": kind,
            "count": items.len(),
            "items": items,
        }))
    }

    async fn fetch_model_presets(&self, filter_hash: Option<u32>) -> McpResult<Vec<JsonValue>> {
        let ver = self.protocol_version().await;
        ver.require("model_presets", Some("Device presets"))?;

        let reply = self
            .request_json(
                "ModelPreset",
                json!({ "action": "READ" }),
                self.inner.config.model_preset_timeout,
                false,
            )
            .await?;

        let mut out = Vec::new();
        if let Some(arr) = reply.get("presets").and_then(JsonValue::as_array) {
            for pr in arr {
                let id_obj = pr.get("id");
                let h = id_obj
                    .and_then(|o| o.get("hash"))
                    .and_then(JsonValue::as_u64)
                    .unwrap_or(0) as u32;
                if let Some(want_h) = filter_hash
                    && h != want_h
                {
                    continue;
                }
                let id_val = id_obj
                    .and_then(|o| o.get("value"))
                    .and_then(JsonValue::as_str)
                    .unwrap_or("");
                let is_factory = id_obj
                    .and_then(|o| o.get("is_factory"))
                    .and_then(JsonValue::as_bool)
                    .unwrap_or(false);
                let name = pr.get("name").and_then(JsonValue::as_str).unwrap_or("");
                let is_default = pr
                    .get("is_default")
                    .and_then(JsonValue::as_bool)
                    .unwrap_or(false);
                out.push(json!({
                    "id": id_val,
                    "name": name,
                    "model_hash": h,
                    "is_factory": is_factory,
                    "is_default": is_default,
                }));
            }
        }
        Ok(out)
    }

    /// `cortex_catalog` `action = "device_presets"` (CorOS 4.1+).
    pub async fn list_device_presets(
        &self,
        model: Option<&str>,
        limit: usize,
    ) -> McpResult<JsonValue> {
        self.ensure_ready_for_device_op().await?;
        let catalog = Catalog::embedded();
        let cap_limit = limit.clamp(1, 200);

        if let Some(m_str) = model.map(str::trim).filter(|s| !s.is_empty()) {
            let hash = resolve_model_hash(m_str, catalog).ok_or_else(|| {
                McpAppError::InvalidParams(format!(
                    "no catalog model matches {m_str:?}; use `cortex_catalog` (`action: \"search\"`) to find a model"
                ))
            })?;
            let presets = self.fetch_model_presets(Some(hash)).await?;
            let model_name = catalog
                .lookup(hash)
                .map(|e| e.name.clone())
                .unwrap_or_else(|| format!("#{hash}"));
            let truncated: Vec<JsonValue> = presets.iter().take(cap_limit).cloned().collect();
            return Ok(json!({
                "model": model_name,
                "model_hash": hash,
                "count": presets.len(),
                "presets": truncated,
            }));
        }

        let all = self.fetch_model_presets(None).await?;
        let mut by_model: BTreeMap<u32, Vec<String>> = BTreeMap::new();
        for p in &all {
            let h = p.get("model_hash").and_then(JsonValue::as_u64).unwrap_or(0) as u32;
            let n = p
                .get("name")
                .and_then(JsonValue::as_str)
                .unwrap_or("")
                .to_string();
            by_model.entry(h).or_default().push(n);
        }
        let mut rows: Vec<(u32, Vec<String>)> = by_model.into_iter().collect();
        rows.sort_by_key(|a| std::cmp::Reverse(a.1.len()));

        let top: Vec<JsonValue> = rows
            .iter()
            .take(cap_limit)
            .map(|(h, names)| {
                let model_name = catalog
                    .lookup(*h)
                    .map(|e| e.name.clone())
                    .unwrap_or_else(|| format!("#{h}"));
                let examples: Vec<&String> = names.iter().take(5).collect();
                json!({
                    "model_hash": h,
                    "model": model_name,
                    "count": names.len(),
                    "examples": examples,
                })
            })
            .collect();

        Ok(json!({
            "total_presets": all.len(),
            "models_with_presets": rows.len(),
            "top": top,
        }))
    }

    /// `cortex_catalog` `action = "load_device_preset"` (CorOS 4.1+).
    pub async fn load_device_preset(
        &self,
        row: u32,
        column: u32,
        preset: &str,
        model: Option<&str>,
    ) -> McpResult<JsonValue> {
        let _guard = self.inner.op_mutex.lock().await;
        self.ensure_ready_for_device_op().await?;
        validate_grid_cell(row, column)?;
        self.protocol_version()
            .await
            .require("model_presets", Some("Device presets"))?;

        let catalog = Catalog::embedded();
        let bp_before = self.fetch_live_binary_preset().await?;
        let (slot_hash, _) = block_info_at(&bp_before, row, column).ok_or_else(|| {
            McpAppError::InvalidParams(format!("no block at row {row}, column {column}"))
        })?;
        let model_hash = match model.map(str::trim).filter(|s| !s.is_empty()) {
            Some(m_str) => resolve_model_hash(m_str, catalog).ok_or_else(|| {
                McpAppError::InvalidParams(format!("no catalog model matches {m_str:?}"))
            })?,
            None => slot_hash,
        };

        let choices = self.fetch_model_presets(Some(model_hash)).await?;
        let target_clean = preset.trim();
        let matched = choices
            .iter()
            .find(|c| {
                c.get("id").and_then(JsonValue::as_str) == Some(target_clean)
                    || c.get("name")
                        .and_then(JsonValue::as_str)
                        .is_some_and(|n| n.eq_ignore_ascii_case(target_clean))
            })
            .ok_or_else(|| {
                let avail: Vec<&str> = choices
                    .iter()
                    .take(20)
                    .filter_map(|c| c.get("name").and_then(JsonValue::as_str))
                    .collect();
                McpAppError::InvalidParams(format!(
                    "model #{model_hash} has no device preset {target_clean:?}; available: {avail:?}"
                ))
            })?;

        let preset_id = matched
            .get("id")
            .and_then(JsonValue::as_str)
            .unwrap_or("");
        let preset_name = matched
            .get("name")
            .and_then(JsonValue::as_str)
            .unwrap_or("");
        let is_factory = matched
            .get("is_factory")
            .and_then(JsonValue::as_bool)
            .unwrap_or(true);

        let before_summary = preset_summary(&bp_before, catalog);

        self.send_grid_delta(json!({
            "action": "UPDATE",
            "update_type": 1,
            "model_preset_to_load": {
                "value": preset_id,
                "is_factory": is_factory,
                "hash": model_hash,
            },
            "preset": {
                "chains": [{
                    "row": row,
                    "models": [{ "hash": model_hash, "column": column }]
                }]
            }
        }))
        .await?;

        if !self.inner.config.settings_settle.is_zero() {
            tokio::time::sleep(self.inner.config.settings_settle).await;
        }

        let bp_after = self.fetch_live_binary_preset().await?;
        self.inner.batch.lock().await.host_view = Some(bp_after.clone());
        let after_summary = preset_summary(&bp_after, catalog);

        Ok(json!({
            "loaded": preset_name,
            "id": preset_id,
            "model_hash": model_hash,
            "row": row,
            "column": column,
            "params_changed": before_summary != after_summary,
            "preset": after_summary,
        }))
    }

    /// `cortex_catalog` `action = "save_device_preset"` (CorOS 4.1+).
    pub async fn save_device_preset(
        &self,
        row: u32,
        column: u32,
        name: &str,
        is_default: bool,
    ) -> McpResult<JsonValue> {
        let _guard = self.inner.op_mutex.lock().await;
        self.ensure_ready_for_device_op().await?;
        validate_grid_cell(row, column)?;
        self.protocol_version()
            .await
            .require("model_presets", Some("Device presets"))?;

        let clean_name = name.trim();
        if clean_name.is_empty() {
            return Err(McpAppError::InvalidParams(
                "`save_device_preset` requires a non-empty `name`".into(),
            ));
        }

        let bp = self.fetch_live_binary_preset().await?;
        let (model_hash, _) = block_info_at(&bp, row, column).ok_or_else(|| {
            McpAppError::InvalidParams(format!("no block at row {row}, column {column}"))
        })?;

        // Step 1: Select slot via `ModelPreset` (CREATE=0) `{ loaded_row, loaded_column }`.
        let _ = self
            .request_json(
                "ModelPreset",
                json!({
                    "loaded_row": row as i32,
                    "loaded_column": column as i32,
                }),
                self.inner.config.request_timeout,
                false,
            )
            .await?;

        // Step 2: Snapshot block into user device preset (`is_factory: false`).
        let reply = self
            .request_json(
                "ModelPreset",
                json!({
                    "presets": [{
                        "id": { "is_factory": false, "hash": model_hash },
                        "name": clean_name,
                        "is_default": is_default,
                    }]
                }),
                self.inner.config.request_timeout,
                false,
            )
            .await?;

        let created = reply
            .get("presets")
            .and_then(JsonValue::as_array)
            .and_then(|arr| {
                arr.iter().find(|pr| {
                    !pr.get("id")
                        .and_then(|o| o.get("is_factory"))
                        .and_then(JsonValue::as_bool)
                        .unwrap_or(false)
                })
            })
            .ok_or_else(|| {
                McpAppError::DeviceRefused(
                    "device refused device-preset save (parameters already match an existing preset for this model)"
                        .into(),
                )
            })?;

        let id_val = created
            .get("id")
            .and_then(|o| o.get("value"))
            .and_then(JsonValue::as_str)
            .unwrap_or("");
        let model_name = Catalog::embedded()
            .lookup(model_hash)
            .map(|e| e.name.clone());

        Ok(json!({
            "saved": created.get("name").and_then(JsonValue::as_str).unwrap_or(clean_name),
            "id": id_val,
            "block": model_name,
            "model_hash": model_hash,
            "row": row,
            "column": column,
            "is_default": is_default,
        }))
    }

    /// `cortex_catalog` `action = "delete_device_preset"` (CorOS 4.1+).
    pub async fn delete_device_preset(&self, preset: &str, model: &str) -> McpResult<JsonValue> {
        self.ensure_ready_for_device_op().await?;
        self.protocol_version()
            .await
            .require("model_presets", Some("Device presets"))?;

        let catalog = Catalog::embedded();
        let model_hash = resolve_model_hash(model, catalog).ok_or_else(|| {
            McpAppError::InvalidParams(format!("no catalog model matches {model:?}"))
        })?;
        let choices = self.fetch_model_presets(Some(model_hash)).await?;
        let clean = preset.trim();
        let matched = choices
            .iter()
            .find(|p| {
                !p.get("is_factory")
                    .and_then(JsonValue::as_bool)
                    .unwrap_or(false)
                    && (p.get("id").and_then(JsonValue::as_str) == Some(clean)
                        || p.get("name")
                            .and_then(JsonValue::as_str)
                            .is_some_and(|n| n.eq_ignore_ascii_case(clean)))
            })
            .ok_or_else(|| {
                let user_presets: Vec<&str> = choices
                    .iter()
                    .filter(|p| {
                        !p.get("is_factory")
                            .and_then(JsonValue::as_bool)
                            .unwrap_or(false)
                    })
                    .filter_map(|p| p.get("name").and_then(JsonValue::as_str))
                    .collect();
                McpAppError::InvalidParams(format!(
                    "no user device preset {clean:?} on model #{model_hash} (factory presets cannot be deleted); user presets: {user_presets:?}"
                ))
            })?;

        let id_val = matched
            .get("id")
            .and_then(JsonValue::as_str)
            .unwrap_or("")
            .to_string();
        let del_name = matched
            .get("name")
            .and_then(JsonValue::as_str)
            .unwrap_or("")
            .to_string();

        self.send_json(
            "ModelPreset",
            json!({
                "action": "DELETE",
                "presets": [{
                    "id": {
                        "value": id_val,
                        "is_factory": false,
                        "hash": model_hash,
                    }
                }]
            }),
        )
        .await?;

        if !self.inner.config.settings_settle.is_zero() {
            tokio::time::sleep(self.inner.config.settings_settle).await;
        }

        let remaining: Vec<String> = self
            .fetch_model_presets(Some(model_hash))
            .await?
            .into_iter()
            .filter(|p| {
                !p.get("is_factory")
                    .and_then(JsonValue::as_bool)
                    .unwrap_or(false)
            })
            .filter_map(|p| p.get("name").and_then(JsonValue::as_str).map(ToOwned::to_owned))
            .collect();

        Ok(json!({
            "deleted": del_name,
            "gone": !remaining.contains(&del_name),
            "your_presets_left": remaining,
        }))
    }

    fn settings_model_hash(target: &str) -> McpResult<(&'static str, u32)> {
        match target.trim().to_ascii_lowercase().as_str() {
            "global_eq" => Ok(("global_eq", GLOBAL_EQ_MODEL_HASH)),
            "io_settings" => Ok(("io_settings", IO_SETTINGS_MODEL_HASH)),
            other => Err(McpAppError::InvalidParams(format!(
                "`target` must be 'global_eq' or 'io_settings', got {other:?}"
            ))),
        }
    }

    /// `cortex_catalog` `action = "settings_presets"` (CorOS 4.1+).
    pub async fn list_settings_presets(&self, target: &str) -> McpResult<JsonValue> {
        self.ensure_ready_for_device_op().await?;
        let (canonical, model_hash) = Self::settings_model_hash(target)?;
        let presets = self.fetch_model_presets(Some(model_hash)).await?;
        Ok(json!({
            "target": canonical,
            "model_hash": model_hash,
            "count": presets.len(),
            "presets": presets,
        }))
    }

    /// `cortex_catalog` `action = "load_settings_preset"` (CorOS 4.1+, with `confirm` gate & undo snapshot).
    pub async fn load_settings_preset(
        &self,
        target: &str,
        preset: &str,
        confirm: bool,
    ) -> McpResult<JsonValue> {
        self.ensure_ready_for_device_op().await?;
        let (canonical, model_hash) = Self::settings_model_hash(target)?;
        let choices = self.fetch_model_presets(Some(model_hash)).await?;
        let clean = preset.trim();
        let matched = choices
            .iter()
            .find(|c| {
                c.get("id").and_then(JsonValue::as_str) == Some(clean)
                    || c.get("name")
                        .and_then(JsonValue::as_str)
                        .is_some_and(|n| n.eq_ignore_ascii_case(clean))
            })
            .ok_or_else(|| {
                let avail: Vec<&str> = choices
                    .iter()
                    .take(20)
                    .filter_map(|c| c.get("name").and_then(JsonValue::as_str))
                    .collect();
                McpAppError::InvalidParams(format!(
                    "no {canonical} preset matches {clean:?}; available: {avail:?}"
                ))
            })?;

        let preset_id = matched.get("id").and_then(JsonValue::as_str).unwrap_or("");
        let preset_name = matched
            .get("name")
            .and_then(JsonValue::as_str)
            .unwrap_or("");
        let is_factory = matched
            .get("is_factory")
            .and_then(JsonValue::as_bool)
            .unwrap_or(true);

        if canonical == "io_settings" && !confirm {
            return Err(McpAppError::InvalidParams(format!(
                "loading I/O Settings preset {preset_name:?} overwrites hardware input levels, impedance, and types across ALL presets. Pass `confirm: true` to proceed."
            )));
        }

        let before = if canonical == "io_settings" {
            self.capture_io_undo_snapshot().await?
        } else {
            self.read_global_eq_json().await?
        };

        if canonical == "global_eq" {
            self.send_json(
                "GlobalEQ",
                json!({
                    "action": "UPDATE",
                    "model_preset_to_load": {
                        "value": preset_id,
                        "is_factory": is_factory,
                        "hash": model_hash,
                    }
                }),
            )
            .await?;
        } else {
            self.send_json(
                "IOSettings",
                json!({
                    "action": "UPDATE",
                    "preset_to_load": {
                        "value": preset_id,
                        "is_factory": is_factory,
                        "hash": model_hash,
                    }
                }),
            )
            .await?;
        }

        if !self.inner.config.settings_settle.is_zero() {
            tokio::time::sleep(self.inner.config.settings_settle).await;
        }

        let after = if canonical == "io_settings" {
            self.capture_io_undo_snapshot().await?
        } else {
            self.read_global_eq_json().await?
        };

        let undo_hint = if canonical == "global_eq" {
            "Restore via `cortex_io` (`action: \"set_global_eq\"`) using `previous.global_eq` and `previous.bypassed`."
        } else {
            "Restore via `cortex_io` (`action: \"set_port\"`, `kind: \"in\"`) for each port in `previous.in_ports`."
        };

        Ok(json!({
            "loaded": preset_name,
            "target": canonical,
            "changed": before != after,
            "previous": before,
            "note": undo_hint,
        }))
    }

    // ========================================================================
    // 5. `cortex_io` Operations
    // ========================================================================

    async fn capture_io_undo_snapshot(&self) -> McpResult<JsonValue> {
        let io = self
            .request_json(
                "IOSettings",
                json!({ "action": "READ" }),
                self.inner.config.request_timeout,
                false,
            )
            .await?;
        let settings = io.get("settings").ok_or_else(|| {
            McpAppError::Protocol("IOSettings READ returned no `settings` field".into())
        })?;
        let in_ports: Vec<JsonValue> = settings
            .get("in_port")
            .and_then(JsonValue::as_array)
            .map(|arr| {
                arr.iter()
                    .map(|p| {
                        json!({
                            "port": p.get("input_port_id").and_then(JsonValue::as_u64).unwrap_or(0),
                            "level": round6(p.get("level").and_then(JsonValue::as_f64).unwrap_or(0.0)),
                            "impedance": round6(p.get("input_zmode").and_then(JsonValue::as_f64).unwrap_or(0.0)),
                            "type": round6(p.get("input_type").and_then(JsonValue::as_f64).unwrap_or(0.0)),
                            "ground_lift": round6(p.get("ground_lift").and_then(JsonValue::as_f64).unwrap_or(0.0)),
                        })
                    })
                    .collect()
            })
            .unwrap_or_default();

        Ok(json!({
            "in_ports": in_ports,
            "xlr1_2_linked": io.get("xlr1_2_linked").and_then(JsonValue::as_bool).unwrap_or(false),
            "out3_4_linked": io.get("out3_4_linked").and_then(JsonValue::as_bool).unwrap_or(false),
        }))
    }

    async fn read_global_eq_json(&self) -> McpResult<JsonValue> {
        let eq = self
            .request_json(
                "GlobalEQ",
                json!({ "action": "READ" }),
                self.inner.config.request_timeout,
                false,
            )
            .await?;
        let params: Vec<JsonValue> = eq
            .get("parameters")
            .and_then(JsonValue::as_array)
            .map(|arr| {
                arr.iter()
                    .map(|p| {
                        let idx = p
                            .get("parameter_index")
                            .and_then(JsonValue::as_i64)
                            .unwrap_or(0);
                        let val =
                            round6(p.get("value").and_then(JsonValue::as_f64).unwrap_or(0.0));
                        json!([idx, val])
                    })
                    .collect()
            })
            .unwrap_or_default();
        let bypassed = eq
            .get("bypassed")
            .and_then(JsonValue::as_bool)
            .unwrap_or(false);
        Ok(json!({
            "global_eq": params,
            "bypassed": bypassed,
        }))
    }

    /// `cortex_io` `action = "get"`: read hardware I/O settings and Global EQ state.
    pub async fn get_io(&self, include_global_eq: bool) -> McpResult<JsonValue> {
        self.ensure_ready_for_device_op().await?;
        let io = self
            .request_json(
                "IOSettings",
                json!({ "action": "READ" }),
                self.inner.config.request_timeout,
                false,
            )
            .await?;
        let s = io.get("settings").cloned().unwrap_or_else(|| json!({}));

        let input_type_name = |val: f64| -> String {
            if val.abs() < 0.01 {
                "instrument".into()
            } else if (val - 1.0).abs() < 0.01 {
                "mic".into()
            } else {
                format!("unknown({val:.3})")
            }
        };

        let inputs: Vec<JsonValue> = s
            .get("in_port")
            .and_then(JsonValue::as_array)
            .map(|arr| {
                arr.iter()
                    .map(|p| {
                        let it = p.get("input_type").and_then(JsonValue::as_f64).unwrap_or(0.0);
                        json!({
                            "port": p.get("input_port_id").and_then(JsonValue::as_u64).unwrap_or(0),
                            "plugged": p.get("plugged").and_then(JsonValue::as_bool).unwrap_or(false),
                            "level": round3_f64(p.get("level").and_then(JsonValue::as_f64).unwrap_or(0.0)),
                            "type": input_type_name(it),
                            "impedance": round3_f64(p.get("input_zmode").and_then(JsonValue::as_f64).unwrap_or(0.0)),
                            "ground_lift": p.get("ground_lift").and_then(JsonValue::as_f64).unwrap_or(0.0) > 0.0,
                        })
                    })
                    .collect()
            })
            .unwrap_or_default();

        let outputs: Vec<JsonValue> = s
            .get("out_port")
            .and_then(JsonValue::as_array)
            .map(|arr| {
                arr.iter()
                    .map(|p| {
                        json!({
                            "port": p.get("output_port_id").and_then(JsonValue::as_u64).unwrap_or(0),
                            "plugged": p.get("plugged").and_then(JsonValue::as_bool).unwrap_or(false),
                            "level": round3_f64(p.get("level").and_then(JsonValue::as_f64).unwrap_or(0.0)),
                            "mute": p.get("mute").and_then(JsonValue::as_bool).unwrap_or(false),
                            "ground_lift": p.get("ground_lift").and_then(JsonValue::as_f64).unwrap_or(0.0) > 0.0,
                        })
                    })
                    .collect()
            })
            .unwrap_or_default();

        let headphones = s.get("hp_port").map(|hp| {
            json!({
                "level": round3_f64(hp.get("level").and_then(JsonValue::as_f64).unwrap_or(0.0)),
                "plugged": hp.get("plugged").and_then(JsonValue::as_bool).unwrap_or(false),
            })
        });
        let usb = s.get("usb_port").map(|u| {
            json!({
                "level": round3_f64(u.get("level").and_then(JsonValue::as_f64).unwrap_or(0.0)),
                "dry_wet": round3_f64(u.get("dry_wet").and_then(JsonValue::as_f64).unwrap_or(0.0)),
            })
        });

        let mut out = json!({
            "input_pairing_xlr1_2": io.get("xlr1_2_linked").and_then(JsonValue::as_bool).unwrap_or(false),
            "output_pairing_3_4": io.get("out3_4_linked").and_then(JsonValue::as_bool).unwrap_or(false),
            "inputs": inputs,
            "outputs": outputs,
            "headphones": headphones,
            "usb": usb,
        });

        if include_global_eq
            && let Ok(eq) = self.read_global_eq_json().await
            && let Some(obj) = out.as_object_mut()
        {
            obj.insert("global_eq".into(), eq);
        }

        Ok(out)
    }

    /// `cortex_io` `action = "set_port"`: sends ONLY explicitly provided fields (`PROTOCOL.md` §12a).
    #[allow(clippy::too_many_arguments)]
    pub async fn set_io_port(
        &self,
        kind: &str,
        port: u32,
        level: Option<f64>,
        level_db: Option<f64>,
        impedance: Option<f64>,
        input_type: Option<f64>,
        ground_lift: Option<f64>,
        mute: Option<bool>,
    ) -> McpResult<JsonValue> {
        self.ensure_ready_for_device_op().await?;
        let clean_kind = kind.trim().to_ascii_lowercase();
        if clean_kind != "in" && clean_kind != "out" {
            return Err(McpAppError::InvalidParams(format!(
                "`kind` must be 'in' or 'out', got {kind:?}"
            )));
        }

        let effective_level = match (level, level_db) {
            (Some(l), _) => Some(l),
            (None, Some(db)) if clean_kind == "in" => {
                io_level_from_db(0, db, IO_SETTINGS_MODEL_HASH)
            }
            (None, Some(_)) => {
                return Err(McpAppError::InvalidParams(
                    "`level_db` is calibrated for input preamps (`kind: \"in\"`); pass normalized `level` (0.0..=1.0) for output ports"
                        .into(),
                ));
            }
            (None, None) => None,
        };

        let mut port_obj = JsonMap::new();
        let mut applied_fields = JsonMap::new();

        if clean_kind == "in" {
            if mute.is_some() {
                return Err(McpAppError::InvalidParams(
                    "`mute` is only valid on output ports (`kind: \"out\"`)".into(),
                ));
            }
            port_obj.insert("input_port_id".into(), json!(port));
            if let Some(v) = effective_level {
                port_obj.insert("level".into(), json!(v));
                applied_fields.insert("level".into(), json!(v));
            }
            if let Some(v) = impedance {
                port_obj.insert("input_zmode".into(), json!(v));
                applied_fields.insert("input_zmode".into(), json!(v));
            }
            if let Some(v) = input_type {
                port_obj.insert("input_type".into(), json!(v));
                applied_fields.insert("input_type".into(), json!(v));
            }
            if let Some(v) = ground_lift {
                port_obj.insert("ground_lift".into(), json!(v));
                applied_fields.insert("ground_lift".into(), json!(v));
            }
        } else {
            if impedance.is_some() || input_type.is_some() {
                return Err(McpAppError::InvalidParams(
                    "`impedance` and `input_type` are only valid on input ports (`kind: \"in\"`)"
                        .into(),
                ));
            }
            port_obj.insert("output_port_id".into(), json!(port));
            if let Some(v) = effective_level {
                port_obj.insert("level".into(), json!(v));
                applied_fields.insert("level".into(), json!(v));
            }
            if let Some(v) = ground_lift {
                port_obj.insert("ground_lift".into(), json!(v));
                applied_fields.insert("ground_lift".into(), json!(v));
            }
            if let Some(m) = mute {
                port_obj.insert("mute".into(), json!(m));
                applied_fields.insert("mute".into(), json!(m));
            }
        }

        if applied_fields.is_empty() {
            return Err(McpAppError::InvalidParams(
                "`set_port` requires at least one field to modify (`level`, `impedance`, `input_type`, `ground_lift`, or `mute`)"
                    .into(),
            ));
        }

        let settings_field = if clean_kind == "in" {
            "in_port"
        } else {
            "out_port"
        };
        self.send_json(
            "IOSettings",
            json!({
                "action": "UPDATE",
                "settings": {
                    settings_field: [JsonValue::Object(port_obj)]
                }
            }),
        )
        .await?;

        if !self.inner.config.settings_settle.is_zero() {
            tokio::time::sleep(self.inner.config.settings_settle).await;
        }

        let now = self.capture_io_undo_snapshot().await?;
        Ok(json!({
            "set": applied_fields,
            "kind": clean_kind,
            "port": port,
            "now": now,
        }))
    }

    /// `cortex_io` `action = "set_global_eq"`: write Global EQ `[index, value]` pairs and optional `bypassed` flag.
    pub async fn set_global_eq(
        &self,
        pairs: &[(i32, f64)],
        bypassed: Option<bool>,
    ) -> McpResult<JsonValue> {
        self.ensure_ready_for_device_op().await?;
        if pairs.is_empty() && bypassed.is_none() {
            return Err(McpAppError::InvalidParams(
                "`set_global_eq` requires non-empty `parameters` and/or `bypassed`".into(),
            ));
        }

        let params_json: Vec<JsonValue> = pairs
            .iter()
            .map(|&(idx, val)| {
                json!({
                    "parameter_index": idx,
                    "value": val,
                })
            })
            .collect();

        let mut msg = json!({
            "action": "UPDATE",
            "parameters": params_json,
        });
        if let Some(b) = bypassed
            && let Some(obj) = msg.as_object_mut()
        {
            obj.insert("bypassed".into(), json!(b));
        }

        self.send_json("GlobalEQ", msg).await?;
        if !self.inner.config.settings_settle.is_zero() {
            tokio::time::sleep(self.inner.config.settings_settle).await;
        }

        let now = self.read_global_eq_json().await?;
        let mut applied_map = BTreeMap::new();
        if let Some(arr) = now.get("global_eq").and_then(JsonValue::as_array) {
            for item in arr {
                if let Some(pair) = item.as_array()
                    && pair.len() == 2
                    && let (Some(i), Some(v)) = (pair[0].as_i64(), pair[1].as_f64())
                {
                    applied_map.insert(i as i32, v);
                }
            }
        }
        let matches = pairs
            .iter()
            .all(|&(i, v)| applied_map.get(&i).is_some_and(|&got| (got - v).abs() < 1e-3));

        Ok(json!({
            "set": pairs.len(),
            "bypassed": now.get("bypassed").and_then(JsonValue::as_bool).unwrap_or(false),
            "matches_request": matches,
            "global_eq": now.get("global_eq").cloned().unwrap_or_else(|| json!([])),
        }))
    }

    // ========================================================================
    // 6. `cortex_audio` Operations (`devices`, `sample`, `measure`, `compare`, `level`)
    // ========================================================================

    /// `cortex_audio` `action = "devices"`.
    pub fn audio_devices(&self) -> McpResult<JsonValue> {
        let inv = self.inner.audio.device_inventory()?;
        let mut out = json!({
            "devices": inv.devices,
            "quad_cortex": inv.quad_cortex,
        });
        if inv.quad_cortex.is_none()
            && let Some(obj) = out.as_object_mut()
        {
            obj.insert(
                "hint".into(),
                json!("No Quad Cortex USB audio interface found — connect the Quad Cortex over USB and check macOS Audio MIDI Setup."),
            );
        }
        Ok(out)
    }

    /// `cortex_audio` `action = "sample"` (`sample_action` = `"arm" | "status" | "stop" | "discard"`).
    #[allow(clippy::too_many_arguments)]
    pub fn audio_sample(
        &self,
        sample_action: &str,
        threshold_dbfs: Option<f32>,
        max_seconds: Option<f32>,
        silence_seconds: Option<f32>,
        channels: Option<Vec<u16>>,
        device_hint: Option<String>,
        path: Option<&str>,
        trim: Option<bool>,
    ) -> McpResult<JsonValue> {
        match sample_action.trim().to_ascii_lowercase().as_str() {
            "arm" => {
                let cfg = ArmConfig {
                    threshold_dbfs: threshold_dbfs.unwrap_or(-40.0),
                    max_seconds: max_seconds.unwrap_or(30.0),
                    silence_seconds: silence_seconds.unwrap_or(1.5),
                    channels: channels.unwrap_or_else(|| DEFAULT_DI_CHANNELS.to_vec()),
                    device_hint,
                };
                let status = self.inner.audio.sample_arm(cfg)?;
                Ok(serde_json::to_value(status).unwrap_or_else(|_| json!({})))
            }
            "status" => {
                let status = self.inner.audio.sample_status();
                Ok(serde_json::to_value(status).unwrap_or_else(|_| json!({})))
            }
            "stop" => {
                let save_path = path
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                    .map(Path::new);
                let res = self.inner.audio.sample_stop(save_path, trim.unwrap_or(true))?;
                Ok(json!({
                    "state": res.state,
                    "path": res.path,
                    "channels": res.channels,
                    "sample_rate": res.sample_rate,
                    "duration_s": res.duration_s,
                    "trimmed_lead_s": res.trimmed_lead_s,
                    "trimmed_tail_s": res.trimmed_tail_s,
                    "peak_dbfs": res.peak_dbfs,
                    "lufs": res.lufs,
                    "true_peak_dbtp": res.true_peak_dbtp,
                    "peaks": res.peaks,
                }))
            }
            "discard" => {
                let res = self.inner.audio.sample_discard();
                Ok(serde_json::to_value(res).unwrap_or_else(|_| json!({})))
            }
            other => Err(McpAppError::InvalidParams(format!(
                "unknown `sample_action` {other:?}; expected 'arm', 'status', 'stop', or 'discard'"
            ))),
        }
    }

    /// Temporarily route `(in_row -> USB 5/6 in, out_row -> USB 5/6 out)`, run `op`, and ALWAYS restore
    /// original ports before returning (even if `op` returns an error).
    async fn with_reamp_routing<F, Fut, T>(
        &self,
        in_row: u32,
        out_row: u32,
        op: F,
    ) -> McpResult<T>
    where
        F: FnOnce() -> Fut,
        Fut: std::future::Future<Output = McpResult<T>>,
    {
        let bp = self.fetch_live_binary_preset().await?;
        let (orig_in, _) = lane_ports(&bp, in_row).unwrap_or((IN_PORT_MAIN, OUT_PORT_MAIN));
        let (_, orig_out) = lane_ports(&bp, out_row).unwrap_or((IN_PORT_MAIN, OUT_PORT_MAIN));

        self.send_grid_delta(json!({
            "action": "UPDATE",
            "preset": {
                "chains": [{ "row": in_row, "in_portid": IN_PORT_USB_5_6 }]
            }
        }))
        .await?;
        self.send_grid_delta(json!({
            "action": "UPDATE",
            "preset": {
                "chains": [{ "row": out_row, "out_portid": OUT_PORT_USB_5_6 }]
            }
        }))
        .await?;

        if !self.inner.config.routing_settle.is_zero() {
            tokio::time::sleep(self.inner.config.routing_settle).await;
        }

        let res = op().await;

        // Unconditionally restore original lane ports (`autolevel.py::reamp_routing` `finally`).
        let _ = self
            .send_json(
                "Grid",
                json!({
                    "action": "UPDATE",
                    "preset": {
                        "chains": [{ "row": in_row, "in_portid": orig_in }]
                    }
                }),
            )
            .await;
        let _ = self
            .send_json(
                "Grid",
                json!({
                    "action": "UPDATE",
                    "preset": {
                        "chains": [{ "row": out_row, "out_portid": orig_out }]
                    }
                }),
            )
            .await;

        res
    }

    async fn reamp_measure_once(
        &self,
        di_path: Option<&str>,
        in_channels: &[u16],
        out_channels: &[u16],
        device_hint: Option<&str>,
        compute_spectrum: bool,
    ) -> McpResult<(String, f64, qc_audio::LoudnessReport)> {
        let p_opt = di_path
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .map(Path::new);
        let (resolved_path, stim) = self.inner.audio.load_stimulus(p_opt)?;
        let stim_dur = (stim.duration_s() * 100.0).round() / 100.0;
        let rec = self
            .inner
            .audio
            .play_and_record_reamp(&stim, out_channels, in_channels, device_hint)?;
        let report = analyze_buffer(
            &rec,
            &AnalysisOptions {
                trim_silence: true,
                compute_spectrum,
            },
        );
        Ok((resolved_path.display().to_string(), stim_dur, report))
    }

    /// `cortex_audio` `action = "measure"` (`mode` = `"live" | "reamp"`).
    #[allow(clippy::too_many_arguments)]
    pub async fn audio_measure(
        &self,
        mode: Option<&str>,
        seconds: Option<f32>,
        channels: Option<Vec<u16>>,
        in_channels: Option<Vec<u16>>,
        out_channels: Option<Vec<u16>>,
        di_path: Option<&str>,
        device_hint: Option<&str>,
        compute_spectrum: bool,
    ) -> McpResult<JsonValue> {
        let effective_mode = match mode.map(|m| m.trim().to_ascii_lowercase()).as_deref() {
            Some("reamp") => "reamp",
            Some("live") => "live",
            Some(other) => {
                return Err(McpAppError::InvalidParams(format!(
                    "unknown `measure` mode {other:?}; expected 'live' or 'reamp'"
                )));
            }
            None if di_path.is_some_and(|p| !p.trim().is_empty()) => "reamp",
            None => "live",
        };

        if effective_mode == "live" {
            let chans = channels.unwrap_or_else(|| DEFAULT_MEASURE_CHANNELS.to_vec());
            let dur = seconds.unwrap_or(6.0);
            let buf = self.inner.audio.record_live(dur, &chans, device_hint)?;
            let mut report = analyze_buffer(
                &buf,
                &AnalysisOptions {
                    trim_silence: true,
                    compute_spectrum,
                },
            );
            if report.silent && chans.iter().all(|&c| c >= 5) {
                let chan_str = chans
                    .iter()
                    .map(u16::to_string)
                    .collect::<Vec<_>>()
                    .join("/");
                report.error = Some(format!(
                    "digital silence on USB {chan_str}. Grid USB channels 5-8 carry signal only when a lane's out_port is routed to 14 (USB 5/6) — use mode='reamp' or route the lane first; if routed and still silent, check macOS Microphone permission."
                ));
            }
            let mut val = serde_json::to_value(&report).unwrap_or_else(|_| json!({}));
            if let Some(obj) = val.as_object_mut() {
                obj.insert("mode".into(), json!("live"));
                obj.insert("channels_recorded".into(), json!(chans));
            }
            return Ok(val);
        }

        // `reamp` mode: temporarily route preset through USB 5/6, play DI riff, measure, restore.
        let _guard = self.inner.op_mutex.lock().await;
        self.ensure_ready_for_device_op().await?;

        let bp = self.fetch_live_binary_preset().await?;
        let (in_row, out_row) = measurement_rows(&bp);
        let in_ch = in_channels.unwrap_or_else(|| DEFAULT_MEASURE_CHANNELS.to_vec());
        let out_ch = out_channels.unwrap_or_else(|| DEFAULT_REAMP_CHANNELS.to_vec());

        let (stim_path, stim_s, report) = self
            .with_reamp_routing(in_row, out_row, || {
                self.reamp_measure_once(di_path, &in_ch, &out_ch, device_hint, true)
            })
            .await?;

        let mut val = serde_json::to_value(&report).unwrap_or_else(|_| json!({}));
        if let Some(obj) = val.as_object_mut() {
            obj.insert("mode".into(), json!("reamp"));
            obj.insert("stimulus".into(), json!(stim_path));
            obj.insert("stimulus_s".into(), json!(stim_s));
            obj.insert("in_row".into(), json!(in_row));
            obj.insert("out_row".into(), json!(out_row));
        }
        Ok(val)
    }

    /// `cortex_audio` `action = "compare"`: compare candidate presets against a reference preset
    /// (9-band spectral balance + `Match | Level | Tone | Both` verdict).
    pub async fn audio_compare(
        &self,
        reference_position: Option<i32>,
        positions: &[u32],
        setlist_key: Option<&str>,
        di_path: Option<&str>,
        device_hint: Option<&str>,
    ) -> McpResult<JsonValue> {
        let _guard = self.inner.op_mutex.lock().await;
        self.ensure_ready_for_device_op().await?;

        let ref_pos = reference_position.unwrap_or(-1);
        if ref_pos >= 0 {
            self.recall_preset_locked(ref_pos as u32, setlist_key, false, None, None)
                .await?;
        }

        let ref_bp = self.fetch_live_binary_preset().await?;
        let ref_name = ref_bp
            .get("name")
            .and_then(JsonValue::as_str)
            .filter(|s| !s.is_empty())
            .map(ToOwned::to_owned);
        let (ref_in, ref_out) = measurement_rows(&ref_bp);

        let (_, _, ref_report) = self
            .with_reamp_routing(ref_in, ref_out, || {
                self.reamp_measure_once(
                    di_path,
                    &DEFAULT_MEASURE_CHANNELS,
                    &DEFAULT_REAMP_CHANNELS,
                    device_hint,
                    true,
                )
            })
            .await?;

        if let Some(ref err) = ref_report.error {
            return Err(McpAppError::Audio(format!(
                "reference preset measurement failed: {err}"
            )));
        }

        let ref_id = if ref_pos >= 0 {
            ref_pos.to_string()
        } else {
            "current".to_string()
        };
        let ref_input = PresetCaptureInput {
            id: ref_id,
            name: ref_name,
            report: ref_report,
        };

        let mut cand_inputs = Vec::with_capacity(positions.len());
        for &pos in positions {
            self.recall_preset_locked(pos, setlist_key, false, None, None)
                .await?;
            let cand_bp = self.fetch_live_binary_preset().await?;
            let cand_name = cand_bp
                .get("name")
                .and_then(JsonValue::as_str)
                .filter(|s| !s.is_empty())
                .map(ToOwned::to_owned);
            let (c_in, c_out) = measurement_rows(&cand_bp);
            let (_, _, c_report) = self
                .with_reamp_routing(c_in, c_out, || {
                    self.reamp_measure_once(
                        di_path,
                        &DEFAULT_MEASURE_CHANNELS,
                        &DEFAULT_REAMP_CHANNELS,
                        device_hint,
                        true,
                    )
                })
                .await?;
            cand_inputs.push(PresetCaptureInput {
                id: pos.to_string(),
                name: cand_name,
                report: c_report,
            });
        }

        let cmp = compare_presets(&ref_input, &cand_inputs);
        let mut out = serde_json::to_value(cmp).unwrap_or_else(|_| json!({}));
        if let Some(obj) = out.as_object_mut() {
            obj.insert(
                "note".into(),
                json!("report only — routing was restored after every measurement and nothing was saved"),
            );
        }
        Ok(out)
    }

    async fn ensure_gain_trim_block(&self, row: u32) -> McpResult<(u32, bool)> {
        let bp = self.fetch_live_binary_preset().await?;
        if let Some(col) = find_gain_block_col(&bp, row) {
            return Ok((col, false));
        }

        let mut used_cols = Vec::new();
        if let Some(chains) = bp.get("chains").and_then(JsonValue::as_array)
            && let Some(ch) = chains.get(row as usize)
            && let Some(models) = ch.get("models").and_then(JsonValue::as_array)
        {
            for (idx, m) in models.iter().enumerate() {
                if m.get("hash").and_then(JsonValue::as_u64).unwrap_or(0) > 0 {
                    let c = if models.len() < GRID_COLS as usize {
                        m.get("column")
                            .and_then(JsonValue::as_u64)
                            .map(|v| v as u32)
                            .unwrap_or(idx as u32)
                    } else {
                        idx as u32
                    };
                    used_cols.push(c);
                }
            }
        }

        let target_col = used_cols.into_iter().max().map_or(0, |m| m + 1);
        if target_col >= GRID_COLS {
            return Err(McpAppError::DeviceRefused(format!(
                "lane {row} has no free column (all 8 slots occupied) to append a Gain trim block"
            )));
        }

        self.send_grid_delta(json!({
            "action": "UPDATE",
            "preset": {
                "chains": [{
                    "row": row,
                    "models": [{ "hash": GAIN_BLOCK_HASH, "column": target_col }]
                }]
            }
        }))
        .await?;
        Ok((target_col, true))
    }

    async fn write_gain_trim_db(&self, row: u32, col: u32, db: f64) -> McpResult<f64> {
        let clamped = clamp_gain_block_db(db);
        let norm =
            Catalog::embedded().to_norm(GAIN_BLOCK_HASH, GAIN_LEVEL_PARAM as usize, clamped);
        self.send_grid_delta(json!({
            "action": "UPDATE",
            "preset": {
                "chains": [{
                    "row": row,
                    "models": [{
                        "column": col,
                        "params": [{
                            "index": GAIN_LEVEL_PARAM,
                            "param_values": [{ "float_value": norm }]
                        }]
                    }]
                }]
            }
        }))
        .await?;
        Ok(clamped)
    }

    #[allow(clippy::too_many_arguments)]
    async fn level_current_preset_locked(
        &self,
        cfg: &LevelConfig,
        max_iterations: usize,
        row: u32,
        di_path: Option<&str>,
        device_hint: Option<&str>,
        apply: bool,
        save: bool,
    ) -> McpResult<JsonValue> {
        let bp = self.fetch_live_binary_preset().await?;
        let (in_row, out_row) = measurement_rows(&bp);

        let mut out = self
            .with_reamp_routing(in_row, out_row, || async {
                let mut iterations = Vec::new();
                let (_, _, first_rep) = self
                    .reamp_measure_once(
                        di_path,
                        &DEFAULT_MEASURE_CHANNELS,
                        &DEFAULT_REAMP_CHANNELS,
                        device_hint,
                        false,
                    )
                    .await?;

                let step1 = compute_trim_step(0.0, &first_rep, cfg);
                iterations.push(json!({
                    "n": 1,
                    "measured_lufs": step1.measured_lufs,
                    "delta_db": step1.delta_db,
                    "true_peak_dbtp": step1.true_peak_dbtp,
                    "wrote_db": JsonValue::Null,
                }));

                if let Some(err) = step1.error {
                    return Ok(json!({
                        "target_lufs": cfg.target_lufs,
                        "tolerance_lu": cfg.tolerance_lu,
                        "row": row,
                        "in_row": in_row,
                        "out_row": out_row,
                        "written": false,
                        "converged": false,
                        "error": err,
                        "iterations": iterations,
                    }));
                }

                if !apply {
                    return Ok(json!({
                        "target_lufs": cfg.target_lufs,
                        "tolerance_lu": cfg.tolerance_lu,
                        "row": row,
                        "in_row": in_row,
                        "out_row": out_row,
                        "written": false,
                        "suggested_db": step1.next_trim_db.or(step1.delta_db),
                        "over_ceiling": step1.over_ceiling,
                        "limited_by": step1.limited_by,
                        "iterations": iterations,
                    }));
                }

                if step1.converged {
                    return Ok(json!({
                        "target_lufs": cfg.target_lufs,
                        "tolerance_lu": cfg.tolerance_lu,
                        "row": row,
                        "in_row": in_row,
                        "out_row": out_row,
                        "written": false,
                        "converged": true,
                        "over_ceiling": step1.over_ceiling,
                        "final_delta_db": step1.delta_db,
                        "iterations": iterations,
                    }));
                }

                let (gain_col, added) = self.ensure_gain_trim_block(row).await?;
                let live_bp = self.fetch_live_binary_preset().await?;
                let mut current_trim =
                    read_gain_trim_db(&live_bp, row, gain_col, Catalog::embedded());
                let mut latest_outcome = compute_trim_step(current_trim, &first_rep, cfg);
                let mut converged = false;
                let mut limited = false;
                let mut limited_by = None;

                for iter_n in 2..=(max_iterations.clamp(1, 8) + 1) {
                    let Some(target_trim) = latest_outcome.next_trim_db else {
                        break;
                    };
                    let pinned = latest_outcome.limited_by.is_some();
                    current_trim = self.write_gain_trim_db(row, gain_col, target_trim).await?;

                    let (_, _, rep) = self
                        .reamp_measure_once(
                            di_path,
                            &DEFAULT_MEASURE_CHANNELS,
                            &DEFAULT_REAMP_CHANNELS,
                            device_hint,
                            false,
                        )
                        .await?;

                    // Post-write true-peak guard: never leave preset above ceiling.
                    if let Some(tp) = rep.true_peak_dbtp
                        && tp > cfg.true_peak_ceiling_dbtp
                    {
                        let backoff =
                            clamp_gain_block_db(current_trim - (tp - cfg.true_peak_ceiling_dbtp));
                        current_trim = self.write_gain_trim_db(row, gain_col, backoff).await?;
                        limited = true;
                        limited_by = Some(json!("true_peak"));
                        iterations.push(json!({
                            "n": iter_n,
                            "measured_lufs": rep.lufs_integrated,
                            "true_peak_dbtp": tp,
                            "wrote_db": target_trim,
                            "backed_off_to_db": current_trim,
                            "limited_by": "true_peak",
                        }));
                        break;
                    }

                    latest_outcome = compute_trim_step(current_trim, &rep, cfg);
                    iterations.push(json!({
                        "n": iter_n,
                        "measured_lufs": latest_outcome.measured_lufs,
                        "delta_db": latest_outcome.delta_db,
                        "true_peak_dbtp": latest_outcome.true_peak_dbtp,
                        "wrote_db": current_trim,
                        "limited_by": if pinned { json!("range") } else { JsonValue::Null },
                    }));

                    if latest_outcome.converged {
                        converged = true;
                        break;
                    }
                    if pinned {
                        limited = true;
                        limited_by = Some(json!("range"));
                        break;
                    }
                }

                Ok(json!({
                    "target_lufs": cfg.target_lufs,
                    "tolerance_lu": cfg.tolerance_lu,
                    "row": row,
                    "in_row": in_row,
                    "out_row": out_row,
                    "trim_block": { "row": row, "column": gain_col, "added": added },
                    "written": true,
                    "converged": converged,
                    "limited": limited,
                    "limited_by": limited_by,
                    "final_delta_db": latest_outcome.delta_db,
                    "final_trim_db": current_trim,
                    "iterations": iterations,
                }))
            })
            .await?;

        if save
            && out
                .get("written")
                .and_then(JsonValue::as_bool)
                .unwrap_or(false)
            && out.get("error").is_none()
            && let Some(obj) = out.as_object_mut()
        {
            match self.save_preset_locked(None).await {
                Ok(sv) => {
                    obj.insert("saved".into(), sv);
                }
                Err(e) => {
                    obj.insert("save_error".into(), json!(e.to_string()));
                }
            }
        }

        if let Ok(bp_now) = self.fetch_live_binary_preset().await {
            self.inner.batch.lock().await.host_view = Some(bp_now);
        }
        Ok(out)
    }

    #[allow(clippy::too_many_arguments)]
    async fn level_scenes_locked(
        &self,
        cfg: &LevelConfig,
        scenes: Option<&[u32]>,
        row: u32,
        di_path: Option<&str>,
        device_hint: Option<&str>,
        apply: bool,
        save: bool,
    ) -> McpResult<JsonValue> {
        let wanted: Vec<u32> = match scenes {
            Some(s) if !s.is_empty() => s.iter().copied().filter(|&x| x < SCENES as u32).collect(),
            _ => (0..SCENES as u32).collect(),
        };
        let bp = self.fetch_live_binary_preset().await?;
        let (in_row, out_row) = measurement_rows(&bp);

        let mut out = self
            .with_reamp_routing(in_row, out_row, || async {
                let mut gain_col_opt = None;
                let mut added = false;
                if apply {
                    let (c, a) = self.ensure_gain_trim_block(row).await?;
                    gain_col_opt = Some(c);
                    added = a;
                }
                let live_bp = self.fetch_live_binary_preset().await?;
                let base_db = gain_col_opt
                    .map(|c| read_gain_trim_db(&live_bp, row, c, Catalog::embedded()))
                    .unwrap_or(0.0);
                let mut trims_db = [base_db; SCENES];
                let mut scene_rows = Vec::with_capacity(wanted.len());
                let mut any_measured = false;

                for sc in wanted {
                    if let Err(e) = self.set_and_await_scene(sc).await {
                        scene_rows.push(json!({ "scene": sc, "skipped": e.to_string() }));
                        continue;
                    }
                    let (_, _, rep) = self
                        .reamp_measure_once(
                            di_path,
                            &DEFAULT_MEASURE_CHANNELS,
                            &DEFAULT_REAMP_CHANNELS,
                            device_hint,
                            false,
                        )
                        .await?;
                    let step = compute_trim_step(base_db, &rep, cfg);
                    if let Some(err) = step.error {
                        scene_rows.push(json!({ "scene": sc, "skipped": err }));
                        continue;
                    }
                    if let Some(next_db) = step.next_trim_db {
                        trims_db[sc as usize] = next_db;
                        any_measured = true;
                    }
                    scene_rows.push(json!({
                        "scene": sc,
                        "scene_letter": footswitch_name(sc),
                        "measured_lufs": step.measured_lufs,
                        "delta_db": step.delta_db,
                        "true_peak_dbtp": step.true_peak_dbtp,
                        "trim_db": step.next_trim_db,
                        "limited_by": step.limited_by,
                    }));
                }

                let mut written = false;
                if apply
                    && any_measured
                    && let Some(gain_col) = gain_col_opt
                {
                    let catalog = Catalog::embedded();
                    let norm_vals: Vec<f64> = trims_db
                        .iter()
                        .map(|&db| {
                            catalog.to_norm(GAIN_BLOCK_HASH, GAIN_LEVEL_PARAM as usize, db)
                        })
                        .collect();
                    self.write_param_scenes(row, gain_col, GAIN_LEVEL_PARAM, &norm_vals)
                        .await?;
                    written = true;
                } else {
                    let _ = self.set_and_await_scene(0).await;
                }

                Ok(json!({
                    "target_lufs": cfg.target_lufs,
                    "row": row,
                    "trim_block": gain_col_opt.map(|c| json!({ "row": row, "column": c, "added": added })),
                    "written": written,
                    "scenes": scene_rows,
                }))
            })
            .await?;

        if save
            && out
                .get("written")
                .and_then(JsonValue::as_bool)
                .unwrap_or(false)
            && let Some(obj) = out.as_object_mut()
            && let Ok(sv) = self.save_preset_locked(None).await
        {
            obj.insert("saved".into(), sv);
        }
        Ok(out)
    }

    /// `cortex_audio` `action = "level"`: supports dry-run `suggest_levels` (`apply = false`),
    /// closed-loop `level_preset` (`apply = true`), `level_scenes` (`per_scene = true`),
    /// and multi-preset `level_setlist` (`positions` non-empty).
    #[allow(clippy::too_many_arguments)]
    pub async fn audio_level(
        &self,
        positions: Option<&[u32]>,
        setlist_key: Option<&str>,
        target_lufs: Option<f64>,
        tolerance: Option<f64>,
        max_iterations: Option<usize>,
        row: Option<u32>,
        per_scene: bool,
        scenes: Option<&[u32]>,
        di_path: Option<&str>,
        device_hint: Option<&str>,
        apply: bool,
        save: bool,
    ) -> McpResult<JsonValue> {
        let _guard = self.inner.op_mutex.lock().await;
        self.ensure_ready_for_device_op().await?;

        let trim_row = row.unwrap_or(0);
        if trim_row >= GRID_ROWS {
            return Err(McpAppError::InvalidParams(format!(
                "grid row {trim_row} out of range (0..=3)"
            )));
        }

        let cfg = LevelConfig {
            target_lufs: target_lufs.unwrap_or(DEFAULT_TARGET_LUFS),
            tolerance_lu: tolerance.unwrap_or(DEFAULT_TOLERANCE_LU),
            true_peak_ceiling_dbtp: TRUE_PEAK_CEILING_DBTP,
            min_trim_db: GAIN_MIN_DB,
            max_trim_db: GAIN_MAX_DB,
        };
        let max_iter = max_iterations.unwrap_or(4);

        // Multi-preset setlist mode (`suggest_levels` when `!apply`, `level_setlist` when `apply`).
        if let Some(pos_list) = positions.filter(|s| !s.is_empty()) {
            if !apply {
                let mut captures = Vec::with_capacity(pos_list.len());
                for &pos in pos_list {
                    self.recall_preset_locked(pos, setlist_key, false, None, None)
                        .await?;
                    let bp = self.fetch_live_binary_preset().await?;
                    let pname = bp
                        .get("name")
                        .and_then(JsonValue::as_str)
                        .filter(|s| !s.is_empty())
                        .map(ToOwned::to_owned);
                    let (in_r, out_r) = measurement_rows(&bp);
                    let (_, _, rep) = self
                        .with_reamp_routing(in_r, out_r, || {
                            self.reamp_measure_once(
                                di_path,
                                &DEFAULT_MEASURE_CHANNELS,
                                &DEFAULT_REAMP_CHANNELS,
                                device_hint,
                                false,
                            )
                        })
                        .await?;
                    captures.push(PresetCaptureInput {
                        id: pos.to_string(),
                        name: pname,
                        report: rep,
                    });
                }
                let suggestions = suggest_levels(&captures, &cfg);
                let mut val = serde_json::to_value(suggestions).unwrap_or_else(|_| json!({}));
                if let Some(obj) = val.as_object_mut() {
                    obj.insert(
                        "note".into(),
                        json!("report only (`apply: false`) — nothing was written to the device"),
                    );
                }
                return Ok(val);
            }

            // `level_setlist`: stops at first device error and reports completed items.
            let mut done = Vec::new();
            let mut aborted_at: Option<String> = None;
            for &pos in pos_list {
                let step_res = async {
                    self.recall_preset_locked(pos, setlist_key, false, None, None)
                        .await?;
                    if per_scene {
                        self.level_scenes_locked(
                            &cfg,
                            scenes,
                            trim_row,
                            di_path,
                            device_hint,
                            true,
                            save,
                        )
                        .await
                    } else {
                        self.level_current_preset_locked(
                            &cfg,
                            max_iter,
                            trim_row,
                            di_path,
                            device_hint,
                            true,
                            save,
                        )
                        .await
                    }
                }
                .await;

                match step_res {
                    Ok(res) => {
                        let err_opt = res
                            .get("error")
                            .and_then(JsonValue::as_str)
                            .map(ToOwned::to_owned);
                        done.push(json!({
                            "position": pos,
                            "result": res,
                        }));
                        if let Some(err_msg) = err_opt {
                            aborted_at = Some(format!("preset {pos}: {err_msg}"));
                            break;
                        }
                    }
                    Err(err) => {
                        aborted_at = Some(format!("preset {pos}: {err}"));
                        break;
                    }
                }
            }

            return Ok(json!({
                "target_lufs": cfg.target_lufs,
                "per_scene": per_scene,
                "presets": done,
                "aborted_at": aborted_at,
                "note": "reamp routing was restored after every preset",
            }));
        }

        // Single current-preset mode
        if per_scene {
            self.level_scenes_locked(&cfg, scenes, trim_row, di_path, device_hint, apply, save)
                .await
        } else {
            self.level_current_preset_locked(
                &cfg,
                max_iter,
                trim_row,
                di_path,
                device_hint,
                apply,
                save,
            )
            .await
        }
    }
}

fn looks_like_semver(text: &str) -> bool {
    let trimmed = text.trim();
    trimmed.contains('.') && trimmed.chars().any(|c| c.is_ascii_digit())
}

fn round3_f64(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

fn round6(v: f64) -> f64 {
    (v * 1_000_000.0).round() / 1_000_000.0
}

// Keep `debug!` imported cleanly for diagnostic traces.
const _: fn() = || {
    debug!("controller module linked");
};
