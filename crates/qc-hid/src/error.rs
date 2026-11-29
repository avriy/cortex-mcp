//! Error types for the `qc-hid` USB-HID transport and session state machine.

use serde::{Deserialize, Serialize};
use thiserror::Error;

///Connection states of the supervised Quad Cortex HID session.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum SessionState {
    /// No active HID connection and no reconnect in progress.
    Disconnected,
    /// Opening HID handle and running session handshake.
    Connecting,
    /// Active session with periodic `KeepAlive` heartbeat and RPC routing.
    Online,
    /// Recovering from a USB I/O failure, unplug event, or missed heartbeat.
    Reconnecting,
}

impl std::fmt::Display for SessionState {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let label = match self {
            Self::Disconnected => "Disconnected",
            Self::Connecting => "Connecting",
            Self::Online => "Online",
            Self::Reconnecting => "Reconnecting",
        };
        f.write_str(label)
    }
}

/// Errors produced by `qc-hid` transport and session operations.
#[derive(Debug, Clone, PartialEq, Eq, Error)]
pub enum HidError {
    /// No matching Quad Cortex USB-HID device was found on the bus.
    #[error("no Quad Cortex HID device found (VIDs={vids:?}, PIDs={pids:?}): {detail}")]
    DeviceNotFound {
        vids: Vec<u16>,
        pids: Vec<u16>,
        detail: String,
    },

    /// macOS IOKit returned a non-benign `IOReturn` error code.
    #[error("IOKit {op} failed with code 0x{:08x}", *.code as u32)]
    IoKit { op: &'static str, code: i32 },

    /// Transport-level failure (mock fault injection or OS backend failure).
    #[error("HID transport error: {0}")]
    Transport(String),

    /// Device handle is closed or was unplugged.
    #[error("HID device disconnected")]
    Disconnected,

    /// Session supervisor has been shut down.
    #[error("HID session is shut down")]
    Shutdown,

    /// Operation is invalid in the current session state.
    #[error("session is {actual}, expected {expected}")]
    InvalidState {
        expected: &'static str,
        actual: SessionState,
    },

    /// Solicited request timed out waiting for a matching `request_id` response.
    #[error("request {request_id:?} timed out after {timeout_ms}ms")]
    Timeout {
        request_id: Option<u64>,
        timeout_ms: u64,
    },

    /// In-flight pending request map reached `MAX_PENDING`.
    #[error("too many pending requests (limit {max_pending})")]
    TooManyPendingRequests { max_pending: usize },

    /// Malformed HID chunk header or wire trailer.
    #[error("malformed HID frame: {0}")]
    MalformedFrame(String),

    /// Reassembled multi-report frame exceeded configured maximum byte cap.
    #[error("reassembled HID frame exceeded max size of {max_bytes} bytes")]
    FrameTooLarge { max_bytes: usize },
}

/// Convenience result alias for `qc-hid`.
pub type HidResult<T> = Result<T, HidError>;
