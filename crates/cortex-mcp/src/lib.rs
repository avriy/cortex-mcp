//! `cortex-mcp`: Resilient Rust MCP server (`rmcp` 0.1.5) for Neural DSP Quad Cortex.
//!
//! Consolidates Quad Cortex USB-HID control, preset building/atomic editing, catalog &
//! directory search, hardware I/O, and CoreAudio BS.1770 LUFS measurement/auto-leveling
//! into 6 structured tools (`cortex_device`, `cortex_preset_nav`, `cortex_preset`, `cortex_catalog`,
//! `cortex_io`, `cortex_audio`).

pub mod audio;
pub mod controller;
pub mod directory;
pub mod error;
pub mod preset;
pub mod server;
pub mod tools;

pub use audio::{AudioBackend, CpalAudioBackend, SyntheticAudioBackend};
pub use controller::{ControllerConfig, QcController, TxState};
pub use directory::{DirectoryCatalog, DirectoryFile, DirectoryFolder, DirectoryHit};
pub use error::{McpAppError, McpResult, ToolErrorPayload};
pub use preset::{
    INPUT_GATE_CONTROL_HASH, LANE_OUTPUT_CONTROL_HASH, LaneInputSpec, LaneOutputScenes,
    LaneOutputSpec, ModeInput, ParamSelector, PresetBlockSpec, PresetBuildSpec, PresetChainSpec,
    PresetEditOp, SceneInput, preset_summary, resolve_param_bounds, to_display_param_value,
    to_wire_param_value,
};
pub use server::{CortexMcpServer, serve_with_shutdown, wait_for_os_shutdown_signal};
pub use tools::{
    GlobalEqParamEntry, QcAudioAction, QcAudioRequest, QcCatalogAction, QcCatalogRequest,
    QcDeviceAction, QcDeviceRequest, QcIoAction, QcIoRequest, QcPresetAction, QcPresetNavAction,
    QcPresetNavRequest, QcPresetRequest, QcSampleAction,
};

#[cfg(target_os = "macos")]
pub use server::run_stdio_server;
