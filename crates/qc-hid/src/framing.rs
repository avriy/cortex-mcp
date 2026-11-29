//! USB-HID chunk framing, bounded message reassembly, and `request_id` wire helpers.
//!
//! Wire stack (see `PROTOCOL.md` §2):
//! - HID report (129 bytes incl. report ID): `[report_id][chunk_len][flags][payload...]`
//! - Logical wire message: `<protobuf payload> + [command: u16 LE][reserved: u32 LE][hash: u16 LE]`

use serde::{Deserialize, Serialize};

use crate::error::{HidError, HidResult};

/// Input report ID (Quad Cortex -> Host).
pub const REPORT_QC_TO_HOST: u8 = 0x01;

/// Output report ID (Host -> Quad Cortex).
pub const REPORT_HOST_TO_QC: u8 = 0x02;

/// Report data bytes excluding the leading report ID byte.
pub const REPORT_SIZE: usize = 128;

/// Full HID report buffer length including the leading report ID byte.
pub const RAW_REPORT_LEN: usize = REPORT_SIZE + 1;

/// Maximum payload bytes carried in a single 128-byte HID report (`128 - 2`).
pub const CHUNK_MAX: usize = REPORT_SIZE - 2;

/// Continuation chunk flag (`0x00`).
pub const FLAG_MIDDLE: u8 = 0x00;

/// First chunk of a multi-report message (`0x40`).
pub const FLAG_FIRST: u8 = 0x40;

/// Final chunk of a multi-report message (`0x80`).
pub const FLAG_LAST: u8 = 0x80;

/// Single-report complete message (`FLAG_FIRST | FLAG_LAST = 0xC0`).
pub const FLAG_SINGLE: u8 = 0xC0;

/// Length of the `[command: u16 LE][reserved: u32 LE][hash: u16 LE]` message trailer.
pub const TRAILER_LEN: usize = 8;

/// Default upper bound on reassembled wire message size (2 MiB) so malformed streams cannot leak.
pub const DEFAULT_MAX_MESSAGE_BYTES: usize = 2 * 1024 * 1024;

// --- Core CortexMessageType command IDs used by session management ---
pub const CMD_GRID: u16 = 1;
pub const CMD_SETLIST_POSITION: u16 = 2;
pub const CMD_IO_SETTINGS: u16 = 3;
pub const CMD_GENERAL_SETTINGS: u16 = 9;
pub const CMD_VERSION: u16 = 10;
pub const CMD_SCENE: u16 = 13;
pub const CMD_MODE: u16 = 14;
pub const CMD_RECALL_PRESET: u16 = 15;
pub const CMD_MASTER_VOLUME: u16 = 17;
pub const CMD_UNDO_REDO: u16 = 21;
pub const CMD_CPU_LOAD: u16 = 26;
pub const CMD_KEEP_ALIVE: u16 = 32;
pub const CMD_GLOBAL_TEMPO: u16 = 33;
pub const CMD_PRESET_DIRTY: u16 = 34;
pub const CMD_MODULE_STATS: u16 = 35;
pub const CMD_GLOBAL_EQ: u16 = 38;
pub const CMD_CONNECTION: u16 = 49;
pub const CMD_MODEL_REPO: u16 = 51;
pub const CMD_RESET_COMMS_BUFFERS: u16 = 52;

/// Default state commands queried during a full `CortexControl` handshake.
pub const HANDSHAKE_STATE_SUBSCRIPTIONS: &[u16] = &[
    CMD_MODEL_REPO,
    CMD_MODULE_STATS,
    CMD_UNDO_REDO,
    CMD_IO_SETTINGS,
    CMD_GENERAL_SETTINGS,
    CMD_MODE,
    CMD_GLOBAL_EQ,
    CMD_MASTER_VOLUME,
    CMD_GLOBAL_TEMPO,
    CMD_SCENE,
    CMD_PRESET_DIRTY,
    CMD_SETLIST_POSITION,
];

// --- MessageAction.Enum values ---
pub const ACTION_CREATE: u32 = 0;
pub const ACTION_UPDATE: u32 = 1;
pub const ACTION_DELETE: u32 = 2;
pub const ACTION_READ: u32 = 3;

/// Decoded envelope of a reassembled Quad Cortex wire message.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct WireEnvelope {
    /// `CortexMessageType.Enum` command ID from the 8-byte trailer.
    pub command_id: u16,
    /// Solicited correlation `request_id` (`None` when absent or `0`, e.g. unsolicited broadcasts).
    pub request_id: Option<u64>,
    /// Optional `MessageAction.Enum` value (`field 1` on action-bearing messages).
    pub action: Option<u32>,
    /// Payload hash from the 8-byte trailer (`0` on host->QC requests).
    pub payload_hash: u16,
    /// Raw protobuf payload bytes (excluding the 8-byte trailer).
    pub payload: Vec<u8>,
    /// Full wire message bytes (`payload + 8-byte trailer`), ready for `qc_proto::decode_message`.
    pub raw_frame: Vec<u8>,
}

/// Pluggable wire framing and `request_id` correlation codec for [`crate::session::HidSession`].
pub trait WireCodec: Send + Sync + 'static {
    /// Encodes `(command_id, proto_payload, payload_hash)` into a full wire message (`payload + trailer`).
    fn encode_wire_message(&self, command_id: u16, payload: &[u8], payload_hash: u16) -> Vec<u8> {
        encode_wire_message(command_id, payload, payload_hash)
    }

    /// Splits a full wire message (`payload + trailer`) into 129-byte output HID reports.
    fn message_to_reports(&self, wire_message: &[u8]) -> Vec<Vec<u8>> {
        message_to_reports(wire_message, REPORT_HOST_TO_QC)
    }

    /// Injects or overwrites `request_id` in a protobuf payload for `command_id`.
    fn set_request_id(&self, command_id: u16, payload: &[u8], request_id: u64) -> Vec<u8> {
        with_request_id(command_id, payload, request_id)
    }

    /// Decodes a reassembled raw wire message (`payload + trailer`) into a [`WireEnvelope`].
    fn decode_envelope(&self, raw_frame: Vec<u8>) -> HidResult<WireEnvelope>;
}

/// Default Quad Cortex wire codec using raw protobuf varint scanning for `request_id` correlation.
#[derive(Debug, Clone, Default)]
pub struct DefaultWireCodec;

impl WireCodec for DefaultWireCodec {
    fn decode_envelope(&self, raw_frame: Vec<u8>) -> HidResult<WireEnvelope> {
        let decoded = qc_proto::decode_message(&raw_frame)
            .map_err(|e| HidError::MalformedFrame(e.to_string()))?;
        let command_id = decoded.command;
        let payload_hash = decoded.hash;
        let payload = decoded.payload;
        let request_id = extract_request_id(command_id, &payload);
        let action = extract_action(command_id, &payload);
        Ok(WireEnvelope {
            command_id,
            request_id,
            action,
            payload_hash,
            payload,
            raw_frame,
        })
    }
}

/// Appends the 8-byte `[command: u16 LE][reserved: u32 LE = 0][hash: u16 LE]` trailer.
pub fn encode_wire_message(command_id: u16, proto_payload: &[u8], payload_hash: u16) -> Vec<u8> {
    let mut out = Vec::with_capacity(proto_payload.len() + TRAILER_LEN);
    out.extend_from_slice(proto_payload);
    out.extend_from_slice(&command_id.to_le_bytes());
    out.extend_from_slice(&0u32.to_le_bytes());
    out.extend_from_slice(&payload_hash.to_le_bytes());
    out
}

/// Splits a raw wire message into `(command_id, proto_payload_slice, payload_hash)`.
pub fn decode_wire_trailer(raw_message: &[u8]) -> HidResult<(u16, &[u8], u16)> {
    if raw_message.len() < TRAILER_LEN {
        return Err(HidError::MalformedFrame(format!(
            "wire message shorter than {TRAILER_LEN}-byte trailer ({} bytes)",
            raw_message.len()
        )));
    }
    let split = raw_message.len() - TRAILER_LEN;
    let payload = &raw_message[..split];
    let trailer = &raw_message[split..];
    let cmd = u16::from_le_bytes([trailer[0], trailer[1]]);
    let hash = u16::from_le_bytes([trailer[6], trailer[7]]);
    Ok((cmd, payload, hash))
}

/// Chunks a full wire message into 129-byte HID reports (`[report_id, chunk_len, flags, payload...]`).
pub fn message_to_reports(wire_message: &[u8], report_id: u8) -> Vec<Vec<u8>> {
    if wire_message.len() <= CHUNK_MAX {
        let mut buf = vec![0u8; RAW_REPORT_LEN];
        buf[0] = report_id;
        buf[1] = wire_message.len() as u8;
        buf[2] = FLAG_SINGLE;
        buf[3..3 + wire_message.len()].copy_from_slice(wire_message);
        return vec![buf];
    }

    let total_chunks = wire_message.len().div_ceil(CHUNK_MAX);
    let mut reports = Vec::with_capacity(total_chunks);
    let mut offset = 0;
    while offset < wire_message.len() {
        let end = (offset + CHUNK_MAX).min(wire_message.len());
        let part = &wire_message[offset..end];
        let flag = if offset == 0 {
            FLAG_FIRST
        } else if end >= wire_message.len() {
            FLAG_LAST
        } else {
            FLAG_MIDDLE
        };
        let mut buf = vec![0u8; RAW_REPORT_LEN];
        buf[0] = report_id;
        buf[1] = part.len() as u8;
        buf[2] = flag;
        buf[3..3 + part.len()].copy_from_slice(part);
        reports.push(buf);
        offset = end;
    }
    reports
}

/// Bounded multi-report HID frame reassembler.
///
/// Enforces a strict `max_message_bytes` ceiling and ignores orphan `MIDDLE`/`LAST` chunks
/// when not inside a frame started by `FLAG_FIRST`, preventing unbounded memory growth.
#[derive(Debug, Clone)]
pub struct BoundedReassembler {
    buf: Vec<u8>,
    in_frame: bool,
    max_message_bytes: usize,
}

impl Default for BoundedReassembler {
    fn default() -> Self {
        Self::new(DEFAULT_MAX_MESSAGE_BYTES)
    }
}

impl BoundedReassembler {
    /// Creates a bounded reassembler with a hard maximum message size in bytes.
    pub fn new(max_message_bytes: usize) -> Self {
        Self {
            buf: Vec::new(),
            in_frame: false,
            max_message_bytes: max_message_bytes.max(CHUNK_MAX),
        }
    }

    /// Resets any partially reassembled frame and releases excess buffer capacity.
    pub fn reset(&mut self) {
        self.buf.clear();
        self.buf.shrink_to(1024);
        self.in_frame = false;
    }

    /// Current number of accumulated partial bytes.
    pub fn buffered_bytes(&self) -> usize {
        self.buf.len()
    }

    /// Maximum allowed reassembled message size in bytes.
    pub fn max_message_bytes(&self) -> usize {
        self.max_message_bytes
    }

    /// Feeds a `(report_id, data)` tuple captured from `HidIo`.
    ///
    /// Automatically strips the leading `report_id` byte when `data` is a 129-byte raw report
    /// (or prefixed with `report_id`), while also accepting 128-byte report-body buffers.
    pub fn feed_report(&mut self, report_id: u8, data: &[u8]) -> HidResult<Option<Vec<u8>>> {
        let has_report_id = if data.len() == RAW_REPORT_LEN {
            true
        } else if data.len() == REPORT_SIZE {
            false
        } else {
            data.len() >= 3
                && data[0] == report_id
                && (data[1] as usize) <= CHUNK_MAX
                && matches!(
                    data[2],
                    FLAG_FIRST | FLAG_MIDDLE | FLAG_LAST | FLAG_SINGLE
                )
                && data.len() >= 3 + (data[1] as usize)
        };
        self.feed(data, has_report_id)
    }

    /// Feeds a single HID input report buffer; returns `Ok(Some(message))` when `FLAG_LAST` completes.
    pub fn feed(&mut self, report: &[u8], has_report_id: bool) -> HidResult<Option<Vec<u8>>> {
        let body = if has_report_id {
            if report.is_empty() {
                return Err(HidError::MalformedFrame("empty HID report".into()));
            }
            &report[1..]
        } else {
            report
        };

        if body.len() < 2 {
            return Err(HidError::MalformedFrame(format!(
                "HID report body too short ({} bytes)",
                body.len()
            )));
        }

        let chunk_len = body[0] as usize;
        let flags = body[1];

        if chunk_len > CHUNK_MAX {
            self.reset();
            return Err(HidError::MalformedFrame(format!(
                "invalid chunk_len {chunk_len} > {CHUNK_MAX}"
            )));
        }

        if !matches!(flags, FLAG_FIRST | FLAG_MIDDLE | FLAG_LAST | FLAG_SINGLE) {
            self.reset();
            return Err(HidError::MalformedFrame(format!(
                "invalid chunk flags 0x{flags:02x}"
            )));
        }

        if body.len() < 2 + chunk_len {
            self.reset();
            return Err(HidError::MalformedFrame(format!(
                "truncated chunk: declared {chunk_len} bytes, only {} available",
                body.len() - 2
            )));
        }

        let payload = &body[2..2 + chunk_len];

        if (flags & FLAG_FIRST) != 0 {
            self.buf.clear();
            self.in_frame = true;
        } else if !self.in_frame {
            // Orphan continuation/end chunk (e.g. attached mid-stream): ignore safely.
            return Ok(None);
        }

        if self.buf.len().saturating_add(payload.len()) > self.max_message_bytes {
            let max_bytes = self.max_message_bytes;
            self.reset();
            return Err(HidError::FrameTooLarge { max_bytes });
        }

        self.buf.extend_from_slice(payload);

        if (flags & FLAG_LAST) != 0 {
            self.in_frame = false;
            let completed = std::mem::take(&mut self.buf);
            return Ok(Some(completed));
        }

        Ok(None)
    }
}

/// Returns the protobuf field number carrying `request_id` for `command_id`
/// (verified across all message types in `ProductionAutomation.proto` for CorOS 4.0 and 4.1).
pub const fn request_id_field_number(command_id: u16) -> u32 {
    match command_id {
        11 | 12 | 16 | 47 | 49 | 52 | 53 | 56 => 1,
        _ => 2,
    }
}

/// Returns `true` if `command_id` carries `MessageAction.Enum action = 1`.
pub const fn command_has_action_field(command_id: u16) -> bool {
    request_id_field_number(command_id) == 2
}

/// Extracts the non-zero `request_id` from an uncompressed protobuf payload for `command_id`.
pub fn extract_request_id(command_id: u16, proto_payload: &[u8]) -> Option<u64> {
    let target_field = request_id_field_number(command_id);
    extract_varint_field(proto_payload, target_field).filter(|&rid| rid != 0)
}

/// Extracts `action` (`field 1`) from an uncompressed protobuf payload if `command_id` has one.
pub fn extract_action(command_id: u16, proto_payload: &[u8]) -> Option<u32> {
    if !command_has_action_field(command_id) {
        return None;
    }
    extract_varint_field(proto_payload, 1).map(|v| v as u32)
}

/// Returns a copy of `proto_payload` with `request_id` encoded in the appropriate field for `command_id`.
///
/// Any pre-existing `request_id` field on `proto_payload` is stripped first so repeated calls
/// remain canonical and minimal.
pub fn with_request_id(command_id: u16, proto_payload: &[u8], request_id: u64) -> Vec<u8> {
    let target_field = request_id_field_number(command_id);
    let mut out = strip_field(proto_payload, target_field);
    if request_id != 0 {
        encode_varint_field(&mut out, target_field, request_id);
    }
    out
}

/// Encodes `KeepAlive { action: UPDATE(1), is_online: true }` protobuf payload (`4` bytes).
pub const fn encode_keep_alive_payload() -> [u8; 4] {
    // field 1 (action) = 1 (UPDATE) -> 0x08, 0x01
    // field 3 (is_online) = true (1) -> 0x18, 0x01
    [0x08, 0x01, 0x18, 0x01]
}

/// Encodes the full wire `KeepAlive` (`cmd = 32`) message including 8-byte trailer.
pub fn encode_keep_alive_message() -> Vec<u8> {
    encode_wire_message(CMD_KEEP_ALIVE, &encode_keep_alive_payload(), 0)
}

/// Encodes `ConnectionMessage` (`cmd = 49`) with `connected = true` or `connected = false`.
pub fn encode_connection_message(connected: bool) -> Vec<u8> {
    // ConnectionMessage: uint64 request_id = 1; bool connected = 2;
    let payload: &[u8] = if connected { &[0x10, 0x01] } else { &[] };
    encode_wire_message(CMD_CONNECTION, payload, 0)
}

/// Encodes `ResetCommsBuffersMessage` (`cmd = 52`) with `session_id` (`field 2`).
pub fn encode_reset_comms_buffers_message(session_id: &str) -> Vec<u8> {
    let mut payload = Vec::with_capacity(2 + session_id.len());
    if !session_id.is_empty() {
        encode_bytes_field(&mut payload, 2, session_id.as_bytes());
    }
    encode_wire_message(CMD_RESET_COMMS_BUFFERS, &payload, 0)
}

/// Encodes `VersionMessage` (`cmd = 10`) READ (`action = READ(3)`).
pub fn encode_version_read_message(request_id: u64) -> Vec<u8> {
    encode_state_read_message(CMD_VERSION, request_id)
}

/// Encodes `VersionMessage` (`cmd = 10`) UPDATE announcing `cortex_control_version` (`field 11`).
pub fn encode_version_announce_message(request_id: u64, client_version: &str) -> Vec<u8> {
    let mut payload = Vec::with_capacity(8 + client_version.len());
    encode_varint_field(&mut payload, 1, ACTION_UPDATE as u64);
    if request_id != 0 {
        encode_varint_field(&mut payload, 2, request_id);
    }
    if !client_version.is_empty() {
        encode_bytes_field(&mut payload, 11, client_version.as_bytes());
    }
    encode_wire_message(CMD_VERSION, &payload, 0)
}

/// Encodes a standard `READ` message (`action = READ(3)`, `request_id`) for `command_id`.
pub fn encode_state_read_message(command_id: u16, request_id: u64) -> Vec<u8> {
    let mut payload = Vec::with_capacity(12);
    if command_has_action_field(command_id) {
        encode_varint_field(&mut payload, 1, ACTION_READ as u64);
    }
    if request_id != 0 {
        encode_varint_field(&mut payload, request_id_field_number(command_id), request_id);
    }
    encode_wire_message(command_id, &payload, 0)
}

/// Extracts the CorOS firmware version string from a `VersionMessage` (`cmd = 10`) protobuf payload.
///
/// Mirrors `transport.py`: prefers `zenos_git_hash` (`field 4`, e.g. `"4.1.0"`) over
/// `app_fw_version` (`field 7`, usually a build hash), accepting values that contain a version digit.
pub fn extract_version_firmware(proto_payload: &[u8]) -> Option<String> {
    for field_num in [4u32, 7u32] {
        if let Some(raw) = extract_bytes_field(proto_payload, field_num)
            && let Ok(text) = std::str::from_utf8(raw)
        {
            let trimmed = text.trim();
            if looks_like_semver(trimmed) {
                return Some(trimmed.to_owned());
            }
        }
    }
    None
}

fn looks_like_semver(s: &str) -> bool {
    let mut parts = s.trim_start_matches('v').split('.');
    match (parts.next(), parts.next()) {
        (Some(maj), Some(min)) => {
            !maj.is_empty()
                && maj.chars().all(|c| c.is_ascii_digit())
                && !min.is_empty()
                && min.chars().take_while(|c| c.is_ascii_digit()).count() > 0
        }
        _ => false,
    }
}

// --- Minimal bounded protobuf wire helpers (zero panics, O(n) single pass) ---

pub(crate) fn encode_varint(buf: &mut Vec<u8>, mut value: u64) {
    while value >= 0x80 {
        buf.push(((value as u8) & 0x7f) | 0x80);
        value >>= 7;
    }
    buf.push(value as u8);
}

pub(crate) fn encode_varint_field(buf: &mut Vec<u8>, field_number: u32, value: u64) {
    let tag = u64::from(field_number) << 3;
    encode_varint(buf, tag);
    encode_varint(buf, value);
}

pub(crate) fn encode_bytes_field(buf: &mut Vec<u8>, field_number: u32, bytes: &[u8]) {
    let tag = (u64::from(field_number) << 3) | 2;
    encode_varint(buf, tag);
    encode_varint(buf, bytes.len() as u64);
    buf.extend_from_slice(bytes);
}

fn decode_varint(input: &[u8], pos: &mut usize) -> Option<u64> {
    let mut result = 0u64;
    let mut shift = 0u32;
    while *pos < input.len() && shift < 64 {
        let byte = input[*pos];
        *pos += 1;
        result |= u64::from(byte & 0x7f) << shift;
        if (byte & 0x80) == 0 {
            return Some(result);
        }
        shift += 7;
    }
    None
}

fn skip_wire_value(input: &[u8], wire_type: u8, pos: &mut usize) -> Option<()> {
    match wire_type {
        0 => {
            let _ = decode_varint(input, pos)?;
            Some(())
        }
        1 => {
            *pos = pos.checked_add(8)?;
            (*pos <= input.len()).then_some(())
        }
        2 => {
            let len = usize::try_from(decode_varint(input, pos)?).ok()?;
            *pos = pos.checked_add(len)?;
            (*pos <= input.len()).then_some(())
        }
        5 => {
            *pos = pos.checked_add(4)?;
            (*pos <= input.len()).then_some(())
        }
        _ => None,
    }
}

fn extract_varint_field(input: &[u8], target_field: u32) -> Option<u64> {
    let mut pos = 0usize;
    let mut found = None;
    while pos < input.len() {
        let Some(tag) = decode_varint(input, &mut pos) else {
            break;
        };
        let field_number = (tag >> 3) as u32;
        let wire_type = (tag & 0x07) as u8;
        if field_number == 0 {
            break;
        }
        if field_number == target_field && wire_type == 0 {
            let Some(val) = decode_varint(input, &mut pos) else {
                break;
            };
            found = Some(val);
        } else if skip_wire_value(input, wire_type, &mut pos).is_none() {
            break;
        }
    }
    found
}

fn extract_bytes_field(input: &[u8], target_field: u32) -> Option<&[u8]> {
    let mut pos = 0usize;
    let mut found = None;
    while pos < input.len() {
        let Some(tag) = decode_varint(input, &mut pos) else {
            break;
        };
        let field_number = (tag >> 3) as u32;
        let wire_type = (tag & 0x07) as u8;
        if field_number == 0 {
            break;
        }
        if field_number == target_field && wire_type == 2 {
            let Some(len_u64) = decode_varint(input, &mut pos) else {
                break;
            };
            let Ok(len) = usize::try_from(len_u64) else {
                break;
            };
            let Some(end) = pos.checked_add(len) else {
                break;
            };
            if end > input.len() {
                break;
            }
            found = Some(&input[pos..end]);
            pos = end;
        } else if skip_wire_value(input, wire_type, &mut pos).is_none() {
            break;
        }
    }
    found
}

fn strip_field(input: &[u8], target_field: u32) -> Vec<u8> {
    let mut out = Vec::with_capacity(input.len() + 12);
    let mut pos = 0usize;
    while pos < input.len() {
        let field_start = pos;
        let Some(tag) = decode_varint(input, &mut pos) else {
            out.extend_from_slice(&input[field_start..]);
            break;
        };
        let field_number = (tag >> 3) as u32;
        let wire_type = (tag & 0x07) as u8;
        if field_number == 0 || skip_wire_value(input, wire_type, &mut pos).is_none() {
            out.extend_from_slice(&input[field_start..]);
            break;
        }
        if field_number != target_field {
            out.extend_from_slice(&input[field_start..pos]);
        }
    }
    out
}
