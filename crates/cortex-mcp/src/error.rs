//! Structured, actionable error types for `cortex-mcp` tool execution.

use qc_audio::AudioError;
use qc_hid::{HidError, SessionState};
use qc_proto::ProtoError;
use rmcp::model::{CallToolResult, Content};
use serde::{Deserialize, Serialize};
use thiserror::Error;

/// Result alias used throughout `cortex-mcp`.
pub type McpResult<T> = std::result::Result<T, McpAppError>;

/// Actionable application-level errors returned by Quad Cortex MCP tools.
#[derive(Debug, Error)]
pub enum McpAppError {
    #[error(
        "Quad Cortex is not connected. Call `cortex_device` with `action: \"connect\"` first (ensure the unit is plugged in over USB and Cortex Control is closed)."
    )]
    NotConnected,

    #[error(
        "Quad Cortex USB link is currently reconnecting after a transient USB interruption. Wait a moment and retry, or check the USB cable."
    )]
    Reconnecting,

    #[error(
        "Quad Cortex USB device is not attached ({detail}). Connect the Quad Cortex via USB-B, verify it is powered on, and quit Cortex Control (macOS IOKit requires exclusive USB-HID access)."
    )]
    DeviceNotAttached { detail: String },

    #[error(
        "A previous batched preset edit experienced a mid-batch USB disconnect and is completing automatic rollback (`RecoveryPending`). Wait for the session to return Online and retry."
    )]
    RecoveryPending,

    #[error("Invalid parameters: {0}")]
    InvalidParams(String),

    #[error("{0}")]
    UnsupportedFeature(String),

    #[error(
        "Preset slot {position} in {folder_key:?} already holds {occupant:?}. Choose an empty position via `cortex_preset_nav` (`action: \"list_empty\"`) or pass `overwrite: true`."
    )]
    SlotOccupied {
        folder_key: String,
        position: u32,
        occupant: String,
    },

    #[error(
        "Atomic preset batch failed at operation #{failed_op_index} ({reason}); live working grid was rolled back to the pre-batch snapshot (rolled_back={rolled_back})."
    )]
    BatchRolledBack {
        failed_op_index: usize,
        reason: String,
        rolled_back: bool,
    },

    #[error(
        "Atomic preset batch encountered a USB disconnect at operation #{failed_op_index} ({reason}); transaction quarantined in `RecoveryPending` and will automatically roll back upon reconnect."
    )]
    BatchDisconnected {
        failed_op_index: usize,
        reason: String,
    },

    #[error("Device request timed out: {0}")]
    Timeout(String),

    #[error("Device rejected operation: {0}")]
    DeviceRefused(String),

    #[error("Protocol error: {0}")]
    Protocol(String),

    #[error("Audio error: {0}")]
    Audio(String),

    #[error("Session has been shut down.")]
    Shutdown,
}

/// Structured JSON payload serialized into error `CallToolResult` content.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ToolErrorPayload {
    pub error: String,
    pub code: &'static str,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub hint: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub failed_op_index: Option<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub rolled_back: Option<bool>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub tx_state: Option<String>,
}

impl McpAppError {
    /// Machine-readable error code for structured diagnostics.
    pub fn code(&self) -> &'static str {
        match self {
            Self::NotConnected => "not_connected",
            Self::Reconnecting => "reconnecting",
            Self::DeviceNotAttached { .. } => "device_not_attached",
            Self::RecoveryPending => "recovery_pending",
            Self::InvalidParams(_) => "invalid_params",
            Self::UnsupportedFeature(_) => "unsupported_firmware_feature",
            Self::SlotOccupied { .. } => "slot_occupied",
            Self::BatchRolledBack { .. } => "batch_rolled_back",
            Self::BatchDisconnected { .. } => "batch_disconnected_quarantined",
            Self::Timeout(_) => "timeout",
            Self::DeviceRefused(_) => "device_refused",
            Self::Protocol(_) => "protocol_error",
            Self::Audio(_) => "audio_error",
            Self::Shutdown => "shutdown",
        }
    }

    /// Actionable remediation hint paired with this error.
    pub fn hint(&self) -> Option<String> {
        match self {
            Self::NotConnected => Some(
                "Run `cortex_device` with `{\"action\": \"connect\"}` before issuing device commands."
                    .into(),
            ),
            Self::Reconnecting => Some(
                "Check `cortex_device` (`{\"action\": \"status\"}`) to verify when the session returns Online."
                    .into(),
            ),
            Self::DeviceNotAttached { .. } => Some(
                "Plug in the Quad Cortex USB-B cable, ensure the unit has finished booting, and quit Cortex Control.app so USB-HID seize succeeds."
                    .into(),
            ),
            Self::RecoveryPending => Some(
                "Ensure the Quad Cortex USB cable is firmly connected so supervised reconnect can finish restoring the pre-batch snapshot."
                    .into(),
            ),
            Self::SlotOccupied { .. } => Some(
                "Use `cortex_preset_nav` with `{\"action\": \"list_empty\"}` to find a safe empty slot, or explicitly set `\"overwrite\": true`."
                    .into(),
            ),
            Self::Timeout(_) => Some(
                "Ensure the Quad Cortex is not frozen on a modal dialog and the USB session is Online (`cortex_device` `action: \"status\"`)."
                    .into(),
            ),
            Self::Audio(msg) if msg.contains("no audio device matching") => Some(
                "Connect the Quad Cortex over USB and check macOS Audio MIDI Setup (48 kHz, 8-in / 8-out). Run `cortex_audio` with `{\"action\": \"devices\"}` to inspect available interfaces."
                    .into(),
            ),
            Self::Audio(msg) if msg.contains("reference sample") => Some(
                "Capture a dry DI riff first: call `cortex_audio` with `{\"action\": \"sample\", \"sample_action\": \"arm\"}`, play a riff, then `{\"action\": \"sample\", \"sample_action\": \"stop\"}`."
                    .into(),
            ),
            _ => None,
        }
    }

    /// Convert into an `rmcp::model::CallToolResult` with `is_error = Some(true)` and structured JSON text.
    pub fn into_call_tool_result(self) -> CallToolResult {
        let mut failed_op_index = None;
        let mut rolled_back = None;
        let mut tx_state = None;

        match &self {
            Self::BatchRolledBack {
                failed_op_index: idx,
                rolled_back: rb,
                ..
            } => {
                failed_op_index = Some(*idx);
                rolled_back = Some(*rb);
                tx_state = Some(if *rb { "Aborted" } else { "RecoveryPending" }.to_string());
            }
            Self::BatchDisconnected {
                failed_op_index: idx,
                ..
            } => {
                failed_op_index = Some(*idx);
                rolled_back = Some(false);
                tx_state = Some("RecoveryPending".to_string());
            }
            Self::RecoveryPending => {
                tx_state = Some("RecoveryPending".to_string());
            }
            _ => {}
        }

        let payload = ToolErrorPayload {
            error: self.to_string(),
            code: self.code(),
            hint: self.hint(),
            failed_op_index,
            rolled_back,
            tx_state,
        };

        let text = serde_json::to_string_pretty(&payload)
            .unwrap_or_else(|_| format!("{{\"error\": {:?}}}", payload.error));
        CallToolResult::error(vec![Content::text(text)])
    }
}

impl From<HidError> for McpAppError {
    fn from(err: HidError) -> Self {
        match err {
            HidError::DeviceNotFound { detail, .. } => Self::DeviceNotAttached { detail },
            HidError::Disconnected => Self::NotConnected,
            HidError::InvalidState {
                actual: SessionState::Disconnected | SessionState::Connecting,
                ..
            } => Self::NotConnected,
            HidError::InvalidState {
                actual: SessionState::Reconnecting,
                ..
            } => Self::Reconnecting,
            HidError::IoKit { op, code } => Self::DeviceNotAttached {
                detail: format!("{op} returned IOKit code {code:#x} (device unplugged or seized by Cortex Control)"),
            },
            HidError::Transport(msg) => Self::DeviceNotAttached { detail: msg },
            HidError::Timeout {
                request_id,
                timeout_ms,
            } => Self::Timeout(format!(
                "no response within {timeout_ms}ms (request_id={request_id:?})"
            )),
            HidError::TooManyPendingRequests { max_pending } => Self::Protocol(format!(
                "device request queue is full ({max_pending} in-flight requests); wait for active operations to finish"
            )),
            HidError::Shutdown => Self::Shutdown,
            other => Self::Protocol(other.to_string()),
        }
    }
}

impl From<ProtoError> for McpAppError {
    fn from(err: ProtoError) -> Self {
        match err {
            ProtoError::UnsupportedFeature { .. } => Self::UnsupportedFeature(err.to_string()),
            other => Self::Protocol(other.to_string()),
        }
    }
}

impl From<AudioError> for McpAppError {
    fn from(err: AudioError) -> Self {
        match err {
            AudioError::DeviceNotFound(hint) => Self::DeviceNotAttached {
                detail: format!("no CoreAudio interface matching {hint:?}"),
            },
            AudioError::InvalidChannel(msg) => Self::InvalidParams(msg),
            other => Self::Audio(other.to_string()),
        }
    }
}

/// Format a serializable response value into a successful `CallToolResult`.
pub fn ok_json_result<T: Serialize>(value: &T) -> Result<CallToolResult, rmcp::Error> {
    let text = serde_json::to_string_pretty(value).map_err(|e| {
        rmcp::Error::internal_error(format!("failed to serialize tool output: {e}"), None)
    })?;
    Ok(CallToolResult::success(vec![Content::text(text)]))
}

/// Convert a `McpResult<T>` into an MCP `Result<CallToolResult, rmcp::Error>`,
/// turning domain errors into structured `is_error = true` tool results rather than transport faults.
pub fn into_tool_response<T: Serialize>(res: McpResult<T>) -> Result<CallToolResult, rmcp::Error> {
    match res {
        Ok(val) => ok_json_result(&val),
        Err(err) => Ok(err.into_call_tool_result()),
    }
}
