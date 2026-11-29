//! Embedded Quad Cortex protobuf descriptor pools (`4.0` and `4.1`), command ID/name
//! tables, protocol version negotiation, and `DynamicMessage` <-> `serde_json::Value` codecs.

use std::collections::HashMap;
use std::sync::LazyLock;

use bytes::Bytes;
use prost::Message;
use prost_reflect::{
    DescriptorPool, DynamicMessage, EnumDescriptor, FieldDescriptor, Kind, MapKey,
    MessageDescriptor, ReflectMessage, Value as ProstValue,
};
use serde::{Deserialize, Serialize};
use serde_json::{Map as JsonMap, Value as JsonValue};

use crate::error::{ProtoError, Result};
use crate::framing::{DecodedMessage, decode_message, encode_message};

/// Primary protobuf package name for Quad Cortex control messages.
pub const PACKAGE: &str = "cortex_protobuf_v2";

/// Embedded `FileDescriptorSet` bytes for CorOS 4.0.x.
pub const DESCRIPTORS_4_0_BYTES: &[u8] =
    include_bytes!("../../../assets/descriptors/qc_descriptors-4.0.pb");

/// Embedded `FileDescriptorSet` bytes for CorOS 4.1.x.
pub const DESCRIPTORS_4_1_BYTES: &[u8] =
    include_bytes!("../../../assets/descriptors/qc_descriptors-4.1.pb");

/// Supported Quad Cortex wire protocol generations.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize, Default)]
pub enum ProtocolVersion {
    /// CorOS 4.0.x wire schema (commands `0..=70`).
    #[serde(rename = "4.0")]
    V4_0,
    /// CorOS 4.1.x wire schema (commands `0..=72`, adds `ModelPreset` & `RemoteControl`).
    #[serde(rename = "4.1")]
    #[default]
    V4_1,
}

impl ProtocolVersion {
    /// Latest shipped protocol generation.
    pub const LATEST: Self = Self::V4_1;

    /// Canonical version string (`"4.0"` or `"4.1"`).
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::V4_0 => "4.0",
            Self::V4_1 => "4.1",
        }
    }

    /// Map a firmware version string (e.g. `"4.0.1"`, `"4.1.0"`, `"v4.2"`) to the
    /// newest shipped schema generation `<= firmware`.
    ///
    /// Mirrors `protocol.generation()` in `qc-mcp`:
    /// - Unparseable / empty strings default to [`Self::LATEST`] (`4.1`).
    /// - Firmware older than `4.0` falls back to `4.0`.
    /// - Firmware newer than `4.1` uses `4.1`.
    pub fn from_firmware(firmware: &str) -> Self {
        let Some((major, minor)) = parse_major_minor(firmware) else {
            return Self::LATEST;
        };
        if (major, minor) >= (4, 1) {
            Self::V4_1
        } else {
            Self::V4_0
        }
    }

    /// Check whether a named capability (`"model_presets"`, `"dual_footswitch"`,
    /// `"favorites_by_type"`, `"midi_clock_readout"`) or version string (`"4.0"`, `"4.1"`)
    /// is supported on this generation.
    pub fn supports(self, feature: &str) -> Result<bool> {
        let required = required_version_for(feature)?;
        Ok(self >= required)
    }

    /// Return `Ok(())` if `feature` is supported on `self`, or an informative
    /// [`ProtoError::UnsupportedFeature`] error suitable for returning to MCP callers.
    pub fn require(self, feature: &str, what: Option<&str>) -> Result<()> {
        let required = required_version_for(feature)?;
        if self >= required {
            Ok(())
        } else {
            Err(ProtoError::UnsupportedFeature {
                what: what.unwrap_or(feature).to_string(),
                required: required.as_str(),
                active: self.as_str(),
            })
        }
    }

    /// Whether a given `command` ID exists in this protocol generation.
    pub fn supports_command(self, command: u16) -> bool {
        if !CMD_TO_NAME.contains_key(&command) {
            return false;
        }
        match command {
            71 | 72 => self >= Self::V4_1,
            _ => true,
        }
    }

    /// Return the cached `prost_reflect::DescriptorPool` for this generation.
    pub fn pool(self) -> &'static DescriptorPool {
        descriptor_pool(self)
    }
}

fn required_version_for(feature: &str) -> Result<ProtocolVersion> {
    match feature {
        "model_presets" | "dual_footswitch" | "favorites_by_type" | "midi_clock_readout" => {
            Ok(ProtocolVersion::V4_1)
        }
        _ => {
            let Some((maj, min)) = parse_major_minor(feature) else {
                return Err(ProtoError::UnknownFeature(feature.to_string()));
            };
            if (maj, min) <= (4, 0) {
                Ok(ProtocolVersion::V4_0)
            } else {
                Ok(ProtocolVersion::V4_1)
            }
        }
    }
}

fn parse_major_minor(text: &str) -> Option<(u32, u32)> {
    let mut nums = Vec::with_capacity(2);
    let mut cur: Option<u32> = None;
    for ch in text.chars() {
        if let Some(d) = ch.to_digit(10) {
            cur = Some(cur.unwrap_or(0).saturating_mul(10).saturating_add(d));
        } else if let Some(n) = cur.take() {
            nums.push(n);
            if nums.len() == 2 {
                break;
            }
        }
    }
    if nums.len() < 2
        && let Some(n) = cur
    {
        nums.push(n);
    }
    if nums.is_empty() {
        None
    } else {
        Some((nums[0], nums.get(1).copied().unwrap_or(0)))
    }
}

/// Complete `(command_id, command_name)` table (`CortexMessageType.Enum` `0..=72`).
pub const COMMAND_TABLE: &[(u16, &str)] = &[
    (0, "Undefined"),
    (1, "Grid"),
    (2, "SetlistPosition"),
    (3, "IOSettings"),
    (4, "File"),
    (5, "IOMeter"),
    (6, "Tuner"),
    (7, "Diagnostics"),
    (8, "MIDISettings"),
    (9, "GeneralSettings"),
    (10, "Version"),
    (11, "ProductionAutomationMode"),
    (12, "GridMove"),
    (13, "Scene"),
    (14, "Mode"),
    (15, "RecallPreset"),
    (16, "EnableCaptureOut"),
    (17, "MasterVolume"),
    (18, "CloudLogin"),
    (19, "DefaultParameters"),
    (20, "RecentsFavorites"),
    (21, "UndoRedo"),
    (22, "SceneCopy"),
    (23, "SceneLabel"),
    (24, "ShowGigView"),
    (25, "Screenshot"),
    (26, "CPULoad"),
    (27, "ShowTuner"),
    (28, "Looper"),
    (29, "ProductForward"),
    (30, "BackupsForward"),
    (31, "LogsForward"),
    (32, "KeepAlive"),
    (33, "GlobalTempo"),
    (34, "PresetDirty"),
    (35, "ModuleStats"),
    (36, "NeuralCapture"),
    (37, "GridModelMeter"),
    (38, "GlobalEQ"),
    (39, "RecentSearches"),
    (40, "LocalBackup"),
    (41, "CloudBackup"),
    (42, "CompilerInhibitedModules"),
    (43, "SystemTimeSync"),
    (44, "Logs"),
    (45, "ProcessDownloadsQueue"),
    (46, "CloudProduct"),
    (47, "Confirmation"),
    (48, "SceneColor"),
    (49, "Connection"),
    (50, "NewModels"),
    (51, "ModelRepo"),
    (52, "ResetCommsBuffers"),
    (53, "SuspendConnection"),
    (54, "PinnedModels"),
    (55, "GigViewButton"),
    (56, "GenericError"),
    (57, "BulkOperation"),
    (58, "License"),
    (59, "PresetSpeedTest"),
    (60, "Updater"),
    (61, "UpdaterForward"),
    (62, "GainCalibration"),
    (63, "NeuralCapture2"),
    (64, "Serialization"),
    (65, "TestFarm"),
    (66, "ProductionTest"),
    (67, "LoadAutomatedTestPreset"),
    (68, "SetTestPresetInputOutputPorts"),
    (69, "SetTestPresetSplitMixPoints"),
    (70, "GenerateTestPreset"),
    (71, "ModelPreset"),
    (72, "RemoteControl"),
];

/// `MessageAction.Enum` integer constants.
pub mod action {
    pub const CREATE: i32 = 0;
    pub const UPDATE: i32 = 1;
    pub const DELETE: i32 = 2;
    pub const READ: i32 = 3;
    pub const MOVE: i32 = 4;
    pub const COPY: i32 = 5;
    pub const UPLOAD: i32 = 6;
    pub const DOWNLOAD: i32 = 7;
    pub const SWAP: i32 = 8;
}

/// Complete `(action_name, action_value)` table (`MessageAction.Enum`).
pub const ACTION_TABLE: &[(&str, i32)] = &[
    ("CREATE", action::CREATE),
    ("UPDATE", action::UPDATE),
    ("DELETE", action::DELETE),
    ("READ", action::READ),
    ("MOVE", action::MOVE),
    ("COPY", action::COPY),
    ("UPLOAD", action::UPLOAD),
    ("DOWNLOAD", action::DOWNLOAD),
    ("SWAP", action::SWAP),
];

/// Map of `CortexMessageType.Enum` command ID -> command name.
pub static CMD_TO_NAME: LazyLock<HashMap<u16, &'static str>> =
    LazyLock::new(|| COMMAND_TABLE.iter().copied().collect());

/// Map of `CortexMessageType.Enum` command name -> command ID.
pub static NAME_TO_CMD: LazyLock<HashMap<&'static str, u16>> =
    LazyLock::new(|| COMMAND_TABLE.iter().map(|&(id, name)| (name, id)).collect());

/// Map of `MessageAction.Enum` action name -> enum integer value.
pub static ACTION: LazyLock<HashMap<&'static str, i32>> =
    LazyLock::new(|| ACTION_TABLE.iter().copied().collect());

/// Look up a command name by numeric ID (`0..=72`).
pub fn cmd_to_name(cmd: u16) -> Option<&'static str> {
    CMD_TO_NAME.get(&cmd).copied()
}

/// Look up a numeric command ID by command name (e.g. `"Grid"` -> `Some(1)`).
pub fn name_to_cmd(name: &str) -> Option<u16> {
    NAME_TO_CMD.get(name).copied()
}

/// Look up a `MessageAction.Enum` value by name (e.g. `"READ"` -> `Some(3)`).
pub fn action_by_name(name: &str) -> Option<i32> {
    ACTION.get(name).copied()
}

/// Look up a `MessageAction.Enum` name by integer value.
pub fn action_name(value: i32) -> Option<&'static str> {
    ACTION_TABLE
        .iter()
        .find_map(|&(name, v)| (v == value).then_some(name))
}

static POOL_4_0: LazyLock<DescriptorPool> = LazyLock::new(|| {
    load_descriptor_pool(DESCRIPTORS_4_0_BYTES)
        .expect("embedded qc_descriptors-4.0.pb must be valid")
});

static POOL_4_1: LazyLock<DescriptorPool> = LazyLock::new(|| {
    load_descriptor_pool(DESCRIPTORS_4_1_BYTES)
        .expect("embedded qc_descriptors-4.1.pb must be valid")
});

/// Decode a `DescriptorPool` from raw `FileDescriptorSet` bytes.
pub fn load_descriptor_pool(bytes: &[u8]) -> Result<DescriptorPool> {
    // `DescriptorPool::new()` includes `google.protobuf.*` well-known types in prost-reflect 0.14
    // when decoded onto a pool or via `DescriptorPool::decode`. Try `decode` first, and if the
    // descriptor set references well-known types without bundling them, seed from `global()`.
    match DescriptorPool::decode(bytes) {
        Ok(pool) => Ok(pool),
        Err(_) => {
            let mut pool = DescriptorPool::global().clone();
            pool.decode_file_descriptor_set(bytes)?;
            Ok(pool)
        }
    }
}

/// Return the cached embedded [`DescriptorPool`] for the given [`ProtocolVersion`].
pub fn descriptor_pool(version: ProtocolVersion) -> &'static DescriptorPool {
    match version {
        ProtocolVersion::V4_0 => &POOL_4_0,
        ProtocolVersion::V4_1 => &POOL_4_1,
    }
}

/// Look up the protobuf [`MessageDescriptor`] for a numeric command ID (`1..=72`).
pub fn message_descriptor(command: u16, version: ProtocolVersion) -> Result<MessageDescriptor> {
    let name = cmd_to_name(command).ok_or(ProtoError::UnknownCommandId(command))?;
    if !version.supports_command(command) {
        return Err(ProtoError::UnsupportedFeature {
            what: name.to_string(),
            required: ProtocolVersion::V4_1.as_str(),
            active: version.as_str(),
        });
    }
    message_descriptor_by_name(name, version)
}

/// Look up a protobuf [`MessageDescriptor`] by command name (`"Grid"`), message short name
/// (`"GridMessage"`, `"BinaryPreset"`), or full protobuf name (`"cortex_protobuf_v2.GridMessage"`).
pub fn message_descriptor_by_name(
    name: &str,
    version: ProtocolVersion,
) -> Result<MessageDescriptor> {
    let pool = descriptor_pool(version);
    let candidates = [
        format!("{PACKAGE}.{name}Message"),
        format!("{PACKAGE}.{name}"),
        name.to_string(),
    ];
    for candidate in &candidates {
        if let Some(desc) = pool.get_message_by_name(candidate) {
            return Ok(desc);
        }
    }
    Err(ProtoError::MessageDescriptorNotFound(
        name.to_string(),
        version.as_str(),
    ))
}

/// Serialization options when converting a [`DynamicMessage`] into [`serde_json::Value`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct JsonOptions {
    /// Emit all schema fields including unset/default proto3 fields.
    pub include_defaults: bool,
    /// Emit enum fields as `i32` numbers rather than enum variant names.
    pub enums_as_ints: bool,
}

/// Convert a [`DynamicMessage`] into a [`serde_json::Value`] object (populated fields, enum names).
pub fn dynamic_to_json(msg: &DynamicMessage) -> JsonValue {
    dynamic_to_json_with_options(msg, JsonOptions::default())
}

/// Convert a [`DynamicMessage`] into a [`serde_json::Value`] object with explicit [`JsonOptions`].
pub fn dynamic_to_json_with_options(msg: &DynamicMessage, opts: JsonOptions) -> JsonValue {
    let mut obj = JsonMap::new();
    if opts.include_defaults {
        let desc = msg.descriptor();
        for field in desc.fields() {
            let val = msg.get_field(&field);
            obj.insert(
                field.name().to_string(),
                prost_value_to_json(&val, &field, opts),
            );
        }
    } else {
        for (field, val) in msg.fields() {
            obj.insert(
                field.name().to_string(),
                prost_value_to_json(val, &field, opts),
            );
        }
    }
    JsonValue::Object(obj)
}

fn prost_value_to_json(val: &ProstValue, field: &FieldDescriptor, opts: JsonOptions) -> JsonValue {
    match val {
        ProstValue::Bool(b) => JsonValue::Bool(*b),
        ProstValue::I32(v) => JsonValue::Number((*v).into()),
        ProstValue::I64(v) => JsonValue::Number((*v).into()),
        ProstValue::U32(v) => JsonValue::Number((*v).into()),
        ProstValue::U64(v) => JsonValue::Number((*v).into()),
        ProstValue::F32(v) => serde_json::to_value(*v).unwrap_or(JsonValue::Null),
        ProstValue::F64(v) => serde_json::to_value(*v).unwrap_or(JsonValue::Null),
        ProstValue::String(s) => JsonValue::String(s.clone()),
        ProstValue::Bytes(b) => JsonValue::String(base64_encode(b)),
        ProstValue::EnumNumber(n) => {
            if !opts.enums_as_ints
                && let Kind::Enum(enum_desc) = field.kind()
                && let Some(ev) = enum_desc.get_value(*n)
            {
                return JsonValue::String(ev.name().to_string());
            }
            JsonValue::Number((*n).into())
        }
        ProstValue::Message(m) => dynamic_to_json_with_options(m, opts),
        ProstValue::List(items) => JsonValue::Array(
            items
                .iter()
                .map(|item| prost_value_to_json(item, field, opts))
                .collect(),
        ),
        ProstValue::Map(entries) => {
            let Kind::Message(entry_desc) = field.kind() else {
                return JsonValue::Object(JsonMap::new());
            };
            let val_field = entry_desc.map_entry_value_field();
            // Sort keys deterministically for stable JSON output.
            let mut pairs: Vec<(String, JsonValue)> = entries
                .iter()
                .map(|(k, v)| {
                    (
                        map_key_to_string(k),
                        prost_value_to_json(v, &val_field, opts),
                    )
                })
                .collect();
            pairs.sort_by(|a, b| a.0.cmp(&b.0));
            let mut map = JsonMap::with_capacity(pairs.len());
            for (k, v) in pairs {
                map.insert(k, v);
            }
            JsonValue::Object(map)
        }
    }
}

fn map_key_to_string(key: &MapKey) -> String {
    match key {
        MapKey::Bool(b) => b.to_string(),
        MapKey::I32(v) => v.to_string(),
        MapKey::I64(v) => v.to_string(),
        MapKey::U32(v) => v.to_string(),
        MapKey::U64(v) => v.to_string(),
        MapKey::String(s) => s.clone(),
    }
}

/// Construct a [`DynamicMessage`] for `desc` from a [`serde_json::Value`] JSON object.
///
/// Accepts:
/// - Both `snake_case` protobuf field names and `camelCase` JSON field names.
/// - Enum values by variant name (`"UPDATE"`, `"READ"`) or integer (`1`, `3`).
/// - Integer fields as JSON numbers or decimal strings.
/// - `bytes` fields as base64 strings or JSON arrays of `u8` (`[1, 2, 3]`).
pub fn json_to_dynamic(desc: &MessageDescriptor, json: &JsonValue) -> Result<DynamicMessage> {
    let JsonValue::Object(map) = json else {
        return Err(ProtoError::JsonConversion {
            context: desc.full_name().to_string(),
            reason: "expected a JSON object".into(),
        });
    };

    let mut msg = DynamicMessage::new(desc.clone());
    for (key, val) in map {
        if val.is_null() {
            continue;
        }
        let field = desc
            .get_field_by_name(key)
            .or_else(|| desc.get_field_by_json_name(key))
            .ok_or_else(|| ProtoError::UnknownField {
                message: desc.full_name().to_string(),
                field: key.clone(),
            })?;

        let ctx = format!("{}.{}", desc.full_name(), field.name());
        let prost_val = json_to_field_value(&field, val, &ctx)?;
        msg.try_set_field(&field, prost_val)
            .map_err(|e| ProtoError::JsonConversion {
                context: ctx,
                reason: e.to_string(),
            })?;
    }

    Ok(msg)
}

fn json_to_field_value(
    field: &FieldDescriptor,
    val: &JsonValue,
    ctx: &str,
) -> Result<ProstValue> {
    if field.is_map() {
        let Kind::Message(entry_desc) = field.kind() else {
            return Err(ProtoError::JsonConversion {
                context: ctx.to_string(),
                reason: "map field missing map entry descriptor".into(),
            });
        };
        let key_field = entry_desc.map_entry_key_field();
        let val_field = entry_desc.map_entry_value_field();
        let JsonValue::Object(obj) = val else {
            return Err(ProtoError::JsonConversion {
                context: ctx.to_string(),
                reason: "expected JSON object for protobuf map field".into(),
            });
        };
        let mut out = HashMap::with_capacity(obj.len());
        for (k_str, v_json) in obj {
            let map_key = parse_map_key(&key_field.kind(), k_str, ctx)?;
            let sub_ctx = format!("{ctx}[{k_str:?}]");
            let map_val = json_to_singular_value(&val_field.kind(), v_json, &sub_ctx)?;
            out.insert(map_key, map_val);
        }
        return Ok(ProstValue::Map(out));
    }

    if field.is_list() {
        let JsonValue::Array(arr) = val else {
            return Err(ProtoError::JsonConversion {
                context: ctx.to_string(),
                reason: "expected JSON array for repeated field".into(),
            });
        };
        // Note: in recovered Preset.proto, map-like `repeated *Entry` fields may also be passed
        // as arrays of `{"key": ..., "value": ...}` objects (handled automatically by Kind::Message).
        let mut items = Vec::with_capacity(arr.len());
        for (idx, elem) in arr.iter().enumerate() {
            let elem_ctx = format!("{ctx}[{idx}]");
            items.push(json_to_singular_value(&field.kind(), elem, &elem_ctx)?);
        }
        return Ok(ProstValue::List(items));
    }

    json_to_singular_value(&field.kind(), val, ctx)
}

fn parse_map_key(kind: &Kind, s: &str, ctx: &str) -> Result<MapKey> {
    let parse_err = |ty: &str| ProtoError::JsonConversion {
        context: ctx.to_string(),
        reason: format!("invalid {ty} map key {s:?}"),
    };
    match kind {
        Kind::Bool => s
            .parse::<bool>()
            .map(MapKey::Bool)
            .map_err(|_| parse_err("bool")),
        Kind::Int32 | Kind::Sint32 | Kind::Sfixed32 => s
            .parse::<i32>()
            .map(MapKey::I32)
            .map_err(|_| parse_err("i32")),
        Kind::Int64 | Kind::Sint64 | Kind::Sfixed64 => s
            .parse::<i64>()
            .map(MapKey::I64)
            .map_err(|_| parse_err("i64")),
        Kind::Uint32 | Kind::Fixed32 => s
            .parse::<u32>()
            .map(MapKey::U32)
            .map_err(|_| parse_err("u32")),
        Kind::Uint64 | Kind::Fixed64 => s
            .parse::<u64>()
            .map(MapKey::U64)
            .map_err(|_| parse_err("u64")),
        Kind::String => Ok(MapKey::String(s.to_string())),
        other => Err(ProtoError::JsonConversion {
            context: ctx.to_string(),
            reason: format!("unsupported map key kind {other:?}"),
        }),
    }
}

fn json_to_singular_value(kind: &Kind, val: &JsonValue, ctx: &str) -> Result<ProstValue> {
    match kind {
        Kind::Bool => val
            .as_bool()
            .map(ProstValue::Bool)
            .ok_or_else(|| err_type(ctx, "bool")),
        Kind::Int32 | Kind::Sint32 | Kind::Sfixed32 => {
            parse_json_i64(val, ctx).and_then(|v| {
                i32::try_from(v)
                    .map(ProstValue::I32)
                    .map_err(|_| err_range(ctx, "i32"))
            })
        }
        Kind::Int64 | Kind::Sint64 | Kind::Sfixed64 => {
            parse_json_i64(val, ctx).map(ProstValue::I64)
        }
        Kind::Uint32 | Kind::Fixed32 => parse_json_u64(val, ctx).and_then(|v| {
            u32::try_from(v)
                .map(ProstValue::U32)
                .map_err(|_| err_range(ctx, "u32"))
        }),
        Kind::Uint64 | Kind::Fixed64 => parse_json_u64(val, ctx).map(ProstValue::U64),
        Kind::Float => parse_json_f64(val, ctx).map(|v| ProstValue::F32(v as f32)),
        Kind::Double => parse_json_f64(val, ctx).map(ProstValue::F64),
        Kind::String => val
            .as_str()
            .map(|s| ProstValue::String(s.to_string()))
            .ok_or_else(|| err_type(ctx, "string")),
        Kind::Bytes => match val {
            JsonValue::String(s) => {
                let decoded = base64_decode(s).map_err(|reason| ProtoError::JsonConversion {
                    context: ctx.to_string(),
                    reason,
                })?;
                Ok(ProstValue::Bytes(Bytes::from(decoded)))
            }
            JsonValue::Array(arr) => {
                let mut bytes = Vec::with_capacity(arr.len());
                for item in arr {
                    let b = item
                        .as_u64()
                        .and_then(|n| u8::try_from(n).ok())
                        .ok_or_else(|| err_type(ctx, "u8 byte array element"))?;
                    bytes.push(b);
                }
                Ok(ProstValue::Bytes(Bytes::from(bytes)))
            }
            _ => Err(err_type(ctx, "base64 string or u8 array")),
        },
        Kind::Enum(enum_desc) => parse_json_enum(enum_desc, val, ctx).map(ProstValue::EnumNumber),
        Kind::Message(sub_desc) => json_to_dynamic(sub_desc, val).map(ProstValue::Message),
    }
}

fn parse_json_enum(enum_desc: &EnumDescriptor, val: &JsonValue, ctx: &str) -> Result<i32> {
    match val {
        JsonValue::Number(n) => n
            .as_i64()
            .and_then(|v| i32::try_from(v).ok())
            .ok_or_else(|| err_range(ctx, "enum i32")),
        JsonValue::String(name) => {
            if let Some(ev) = enum_desc.get_value_by_name(name) {
                return Ok(ev.number());
            }
            if let Some(ev) = enum_desc
                .values()
                .find(|v| v.name().eq_ignore_ascii_case(name))
            {
                return Ok(ev.number());
            }
            if let Ok(num) = name.parse::<i32>() {
                return Ok(num);
            }
            Err(ProtoError::JsonConversion {
                context: ctx.to_string(),
                reason: format!(
                    "unknown enum variant {name:?} for {}",
                    enum_desc.full_name()
                ),
            })
        }
        _ => Err(err_type(ctx, "enum string or integer")),
    }
}

fn parse_json_i64(val: &JsonValue, ctx: &str) -> Result<i64> {
    match val {
        JsonValue::Number(n) => n.as_i64().ok_or_else(|| err_type(ctx, "signed integer")),
        JsonValue::String(s) => s
            .parse::<i64>()
            .map_err(|_| err_type(ctx, "signed integer string")),
        _ => Err(err_type(ctx, "signed integer")),
    }
}

fn parse_json_u64(val: &JsonValue, ctx: &str) -> Result<u64> {
    match val {
        JsonValue::Number(n) => n.as_u64().ok_or_else(|| err_type(ctx, "unsigned integer")),
        JsonValue::String(s) => s
            .parse::<u64>()
            .map_err(|_| err_type(ctx, "unsigned integer string")),
        _ => Err(err_type(ctx, "unsigned integer")),
    }
}

fn parse_json_f64(val: &JsonValue, ctx: &str) -> Result<f64> {
    match val {
        JsonValue::Number(n) => n.as_f64().ok_or_else(|| err_type(ctx, "float")),
        JsonValue::String(s) => s.parse::<f64>().map_err(|_| err_type(ctx, "float string")),
        _ => Err(err_type(ctx, "float")),
    }
}

fn err_type(ctx: &str, expected: &str) -> ProtoError {
    ProtoError::JsonConversion {
        context: ctx.to_string(),
        reason: format!("expected {expected}"),
    }
}

fn err_range(ctx: &str, ty: &str) -> ProtoError {
    ProtoError::JsonConversion {
        context: ctx.to_string(),
        reason: format!("integer out of range for {ty}"),
    }
}

/// Encode a [`DynamicMessage`] + 8-byte trailer into a logical QC wire frame.
pub fn encode_dynamic(command: u16, msg: &DynamicMessage, hash: u16) -> Vec<u8> {
    let proto_bytes = msg.encode_to_vec();
    encode_message(command, &proto_bytes, hash)
}

/// Decode a logical QC wire frame (with trailer & optional GZIP) into `(command_id, DynamicMessage, hash)`.
pub fn decode_dynamic(
    frame: &[u8],
    version: ProtocolVersion,
) -> Result<(u16, DynamicMessage, u16)> {
    let DecodedMessage {
        command,
        payload,
        hash,
    } = decode_message(frame)?;
    let desc = message_descriptor(command, version)?;
    let msg = DynamicMessage::decode(desc, payload.as_slice())?;
    Ok((command, msg, hash))
}

/// Encode a JSON object into a logical QC wire frame for `command`.
pub fn encode_json_message(
    command: u16,
    json: &JsonValue,
    version: ProtocolVersion,
) -> Result<Vec<u8>> {
    let desc = message_descriptor(command, version)?;
    let msg = json_to_dynamic(&desc, json)?;
    Ok(encode_dynamic(command, &msg, 0))
}

/// Decode a logical QC wire frame into `(command_id, serde_json::Value, hash)`.
pub fn decode_json_message(
    frame: &[u8],
    version: ProtocolVersion,
) -> Result<(u16, JsonValue, u16)> {
    let (cmd, msg, hash) = decode_dynamic(frame, version)?;
    Ok((cmd, dynamic_to_json(&msg), hash))
}

/// Read `request_id` (on QC control messages) if the message schema defines a `request_id` field.
pub fn get_request_id(msg: &DynamicMessage) -> Option<u64> {
    let desc = msg.descriptor();
    let field = desc.get_field_by_name("request_id")?;
    if !msg.has_field(&field) {
        return Some(0);
    }
    match msg.get_field(&field).as_ref() {
        ProstValue::U64(v) => Some(*v),
        ProstValue::U32(v) => Some(*v as u64),
        ProstValue::I64(v) if *v >= 0 => Some(*v as u64),
        _ => None,
    }
}

/// Set `request_id` (field 2) on a [`DynamicMessage`].
pub fn set_request_id(msg: &mut DynamicMessage, request_id: u64) -> Result<()> {
    let desc = msg.descriptor();
    let field = desc
        .get_field_by_name("request_id")
        .ok_or_else(|| ProtoError::UnknownField {
            message: desc.full_name().to_string(),
            field: "request_id".into(),
        })?;
    msg.try_set_field(&field, ProstValue::U64(request_id))
        .map_err(|e| ProtoError::JsonConversion {
            context: format!("{}.request_id", desc.full_name()),
            reason: e.to_string(),
        })
}

/// Extract `(command_id, request_id)` from a raw logical QC message frame for session correlation.
pub fn extract_request_id(frame: &[u8], version: ProtocolVersion) -> Result<(u16, Option<u64>)> {
    let (cmd, msg, _hash) = decode_dynamic(frame, version)?;
    Ok((cmd, get_request_id(&msg)))
}

/// Build an encoded `KeepAlive` (`32`) heartbeat frame (`{action: UPDATE, is_online: true}`).
pub fn build_keep_alive(version: ProtocolVersion) -> Result<Vec<u8>> {
    let cmd = NAME_TO_CMD["KeepAlive"];
    encode_json_message(
        cmd,
        &serde_json::json!({
            "action": "UPDATE",
            "is_online": true,
        }),
        version,
    )
}

/// Build an encoded `ResetCommsBuffers` (`52`) handshake frame (`{request_id, session_id}`).
pub fn build_reset_comms_buffers(
    session_id: &str,
    request_id: u64,
    version: ProtocolVersion,
) -> Result<Vec<u8>> {
    let cmd = NAME_TO_CMD["ResetCommsBuffers"];
    encode_json_message(
        cmd,
        &serde_json::json!({
            "request_id": request_id,
            "session_id": session_id,
        }),
        version,
    )
}

/// Build an encoded `Connection` (`49`) session state frame (`{request_id, connected}`).
pub fn build_connection(
    connected: bool,
    request_id: u64,
    version: ProtocolVersion,
) -> Result<Vec<u8>> {
    let cmd = NAME_TO_CMD["Connection"];
    encode_json_message(
        cmd,
        &serde_json::json!({
            "request_id": request_id,
            "connected": connected,
        }),
        version,
    )
}

/// Build a generic `READ` request frame (`{action: READ, request_id}`) for `command`.
pub fn build_read_request(
    command: u16,
    request_id: u64,
    version: ProtocolVersion,
) -> Result<Vec<u8>> {
    encode_json_message(
        command,
        &serde_json::json!({
            "action": "READ",
            "request_id": request_id,
        }),
        version,
    )
}

// --- Pure-Rust RFC 4648 Base64 codec for protobuf `bytes` JSON fields ---

const B64_CHARS: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

fn base64_encode(input: &[u8]) -> String {
    if input.is_empty() {
        return String::new();
    }
    let mut out = String::with_capacity(input.len().div_ceil(3) * 4);
    for chunk in input.chunks(3) {
        let b0 = chunk[0] as u32;
        let b1 = chunk.get(1).copied().unwrap_or(0) as u32;
        let b2 = chunk.get(2).copied().unwrap_or(0) as u32;
        let triple = (b0 << 16) | (b1 << 8) | b2;

        out.push(B64_CHARS[((triple >> 18) & 0x3f) as usize] as char);
        out.push(B64_CHARS[((triple >> 12) & 0x3f) as usize] as char);
        if chunk.len() > 1 {
            out.push(B64_CHARS[((triple >> 6) & 0x3f) as usize] as char);
        } else {
            out.push('=');
        }
        if chunk.len() > 2 {
            out.push(B64_CHARS[(triple & 0x3f) as usize] as char);
        } else {
            out.push('=');
        }
    }
    out
}

fn base64_decode(input: &str) -> std::result::Result<Vec<u8>, String> {
    let clean: Vec<u8> = input
        .bytes()
        .filter(|b| !b.is_ascii_whitespace())
        .collect();
    if clean.is_empty() {
        return Ok(Vec::new());
    }

    let decode_val = |b: u8| -> std::result::Result<u8, String> {
        match b {
            b'A'..=b'Z' => Ok(b - b'A'),
            b'a'..=b'z' => Ok(b - b'a' + 26),
            b'0'..=b'9' => Ok(b - b'0' + 52),
            b'+' | b'-' => Ok(62),
            b'/' | b'_' => Ok(63),
            _ => Err(format!("invalid base64 character {:?}", b as char)),
        }
    };

    let unpadded = clean.strip_suffix(b"==").unwrap_or_else(|| {
        clean.strip_suffix(b"=").unwrap_or(clean.as_slice())
    });
    if unpadded.len() % 4 == 1 {
        return Err("invalid base64 length".into());
    }

    let mut out = Vec::with_capacity(unpadded.len() * 3 / 4);
    for chunk in unpadded.chunks(4) {
        let v0 = decode_val(chunk[0])? as u32;
        let v1 = decode_val(chunk[1])? as u32;
        out.push(((v0 << 2) | (v1 >> 4)) as u8);
        if chunk.len() > 2 {
            let v2 = decode_val(chunk[2])? as u32;
            out.push((((v1 & 0x0f) << 4) | (v2 >> 2)) as u8);
            if chunk.len() > 3 {
                let v3 = decode_val(chunk[3])? as u32;
                out.push((((v2 & 0x03) << 6) | v3) as u8);
            }
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn command_and_action_maps_are_consistent() {
        assert_eq!(COMMAND_TABLE.len(), 73);
        assert_eq!(CMD_TO_NAME.len(), 73);
        assert_eq!(NAME_TO_CMD.len(), 73);

        for &(id, name) in COMMAND_TABLE {
            assert_eq!(CMD_TO_NAME.get(&id), Some(&name));
            assert_eq!(NAME_TO_CMD.get(name), Some(&id));
            assert_eq!(cmd_to_name(id), Some(name));
            assert_eq!(name_to_cmd(name), Some(id));
        }

        assert_eq!(ACTION["CREATE"], 0);
        assert_eq!(ACTION["UPDATE"], 1);
        assert_eq!(ACTION["DELETE"], 2);
        assert_eq!(ACTION["READ"], 3);
        assert_eq!(ACTION["SWAP"], 8);
        assert_eq!(action_name(3), Some("READ"));
    }

    #[test]
    fn protocol_version_negotiation_and_feature_gates() {
        assert_eq!(ProtocolVersion::from_firmware("4.0.1"), ProtocolVersion::V4_0);
        assert_eq!(ProtocolVersion::from_firmware("3.9.0"), ProtocolVersion::V4_0);
        assert_eq!(ProtocolVersion::from_firmware("4.1.0"), ProtocolVersion::V4_1);
        assert_eq!(ProtocolVersion::from_firmware("v4.2.0"), ProtocolVersion::V4_1);
        assert_eq!(ProtocolVersion::from_firmware(""), ProtocolVersion::V4_1);

        assert!(!ProtocolVersion::V4_0.supports("model_presets").unwrap());
        assert!(ProtocolVersion::V4_1.supports("model_presets").unwrap());
        assert!(ProtocolVersion::V4_0.require("model_presets", Some("Device presets")).is_err());
        assert!(ProtocolVersion::V4_1.require("model_presets", Some("Device presets")).is_ok());
        assert!(ProtocolVersion::V4_1.supports("nonexistent_feature").is_err());
    }

    #[test]
    fn both_descriptor_pools_load_and_resolve_all_commands() {
        // Commands 1..=70 must resolve in CorOS 4.0.
        for cmd in 1..=70u16 {
            let desc = message_descriptor(cmd, ProtocolVersion::V4_0)
                .unwrap_or_else(|e| panic!("4.0 command {cmd} failed: {e}"));
            assert!(desc.full_name().starts_with("cortex_protobuf_v2."));
        }
        // Commands 71 & 72 are gated out on 4.0 and present on 4.1.
        assert!(message_descriptor(71, ProtocolVersion::V4_0).is_err());
        assert!(message_descriptor(72, ProtocolVersion::V4_0).is_err());

        for cmd in 1..=72u16 {
            let desc = message_descriptor(cmd, ProtocolVersion::V4_1)
                .unwrap_or_else(|e| panic!("4.1 command {cmd} failed: {e}"));
            assert!(desc.full_name().starts_with("cortex_protobuf_v2."));
        }

        // Preset.proto root-package types also resolve.
        let preset_desc =
            message_descriptor_by_name("BinaryPreset", ProtocolVersion::V4_1).unwrap();
        assert_eq!(preset_desc.full_name(), "BinaryPreset");
    }

    #[test]
    fn global_eq_field_5_differs_between_4_0_and_4_1() {
        let eq_40 = message_descriptor(NAME_TO_CMD["GlobalEQ"], ProtocolVersion::V4_0).unwrap();
        let eq_41 = message_descriptor(NAME_TO_CMD["GlobalEQ"], ProtocolVersion::V4_1).unwrap();

        let f5_40 = eq_40.get_field(5).expect("GlobalEQ 4.0 field 5");
        let f5_41 = eq_41.get_field(5).expect("GlobalEQ 4.1 field 5");
        assert_eq!(f5_40.name(), "has_user_defaults");
        assert_eq!(f5_41.name(), "model_preset_to_load");
    }

    #[test]
    fn json_dynamic_message_wire_roundtrip_nested_grid() {
        let grid_cmd = NAME_TO_CMD["Grid"];
        let input = json!({
            "action": "UPDATE",
            "request_id": 0x51c0_0042u64,
            "preset": {
                "name": "Lead Rig",
                "tempo": 120,
                "volume": 0.85,
                "chains": [
                    {
                        "row": 0,
                        "in_portid": 1,
                        "out_portid": 19,
                        "models": [
                            {
                                "hash": 1001,
                                "column": 2,
                                "params": [
                                    {
                                        "index": 0,
                                        "param_values": [
                                            { "float_value": 0.625 }
                                        ]
                                    }
                                ]
                            }
                        ]
                    }
                ]
            }
        });

        let frame = encode_json_message(grid_cmd, &input, ProtocolVersion::V4_1)
            .expect("encode Grid JSON");
        let (cmd, req_id) = extract_request_id(&frame, ProtocolVersion::V4_1).unwrap();
        assert_eq!(cmd, grid_cmd);
        assert_eq!(req_id, Some(0x51c0_0042));

        let (decoded_cmd, out, hash) =
            decode_json_message(&frame, ProtocolVersion::V4_1).expect("decode Grid JSON");
        assert_eq!(decoded_cmd, grid_cmd);
        assert_eq!(hash, 0);
        assert_eq!(out["action"], "UPDATE");
        assert_eq!(out["request_id"], 0x51c0_0042u64);
        assert_eq!(out["preset"]["name"], "Lead Rig");
        assert_eq!(out["preset"]["tempo"], 120);
        assert_eq!(out["preset"]["chains"][0]["out_portid"], 19);
        assert_eq!(out["preset"]["chains"][0]["models"][0]["hash"], 1001);
        let fv = out["preset"]["chains"][0]["models"][0]["params"][0]["param_values"][0]
            ["float_value"]
            .as_f64()
            .unwrap();
        assert!((fv - 0.625).abs() < 1e-6);
    }

    #[test]
    fn bytes_and_camel_case_and_numeric_enums_supported() {
        let ver_desc = message_descriptor(NAME_TO_CMD["Version"], ProtocolVersion::V4_1).unwrap();
        let dyn_msg = json_to_dynamic(
            &ver_desc,
            &json!({
                "action": 1,
                "requestId": "999",
                "zenosGitHash": "4.1.0",
                "commsVersion": [1, 2, 3, 4],
                "deviceType": "ATMA"
            }),
        )
        .expect("camelCase + byte array + numeric enum");

        let as_json = dynamic_to_json(&dyn_msg);
        assert_eq!(as_json["action"], "UPDATE");
        assert_eq!(as_json["request_id"], 999);
        assert_eq!(as_json["zenos_git_hash"], "4.1.0");
        assert_eq!(as_json["device_type"], "ATMA");
        assert_eq!(as_json["comms_version"], "AQIDBA==");

        // Roundtrip the base64 bytes string back into DynamicMessage.
        let roundtripped = json_to_dynamic(&ver_desc, &as_json).expect("roundtrip base64 bytes");
        assert_eq!(dyn_msg, roundtripped);
    }

    #[test]
    fn session_helper_builders_produce_valid_frames() {
        let ka = build_keep_alive(ProtocolVersion::V4_1).unwrap();
        let (cmd, json, _) = decode_json_message(&ka, ProtocolVersion::V4_1).unwrap();
        assert_eq!(cmd, 32);
        assert_eq!(json["action"], "UPDATE");
        assert_eq!(json["is_online"], true);

        let rcb = build_reset_comms_buffers("sess123", 42, ProtocolVersion::V4_1).unwrap();
        let (cmd2, _json2, _) = decode_json_message(&rcb, ProtocolVersion::V4_1).unwrap();
        assert_eq!(cmd2, 52);

        let conn = build_connection(true, 43, ProtocolVersion::V4_1).unwrap();
        let (cmd3, json3, _) = decode_json_message(&conn, ProtocolVersion::V4_1).unwrap();
        assert_eq!(cmd3, 49);
        assert_eq!(json3["connected"], true);

        let rd = build_read_request(NAME_TO_CMD["Scene"], 44, ProtocolVersion::V4_1).unwrap();
        let (cmd4, json4, _) = decode_json_message(&rd, ProtocolVersion::V4_1).unwrap();
        assert_eq!(cmd4, 13);
        assert_eq!(json4["action"], "READ");
        assert_eq!(json4["request_id"], 44);
    }
}
