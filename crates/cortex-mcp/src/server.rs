//! `rmcp` 0.1.5 MCP server implementation exposing the 6 consolidated Quad Cortex tools
//! (`cortex_device`, `cortex_preset_nav`, `cortex_preset`, `cortex_catalog`, `cortex_io`, `cortex_audio`) and
//! signal/EOF-resilient stdio lifecycle management.

use std::future::Future;

use rmcp::model::{CallToolResult, Implementation, ProtocolVersion, ServerCapabilities, ServerInfo};
use rmcp::service::QuitReason;
use rmcp::transport::IntoTransport;
use rmcp::{RoleServer, ServerHandler, ServiceExt, tool};
use tokio_util::sync::CancellationToken;
use tracing::info;

use crate::controller::QcController;
use crate::error::{McpAppError, McpResult, into_tool_response};
use crate::tools::{
    QcAudioAction, QcAudioRequest, QcCatalogAction, QcCatalogRequest, QcDeviceAction,
    QcDeviceRequest, QcIoAction, QcIoRequest, QcPresetAction, QcPresetNavAction,
    QcPresetNavRequest, QcPresetRequest, QcSampleAction,
};

const SERVER_INSTRUCTIONS: &str = "\
Controls a Neural DSP Quad Cortex over USB-HID and CoreAudio via 6 consolidated, resilient tools:
1. `cortex_device`: connect, disconnect, status (connection + firmware + CPU + meters + tempo + mode + position), set_mode, set_volume.
2. `cortex_preset_nav`: load, recall, save, save_as (clobber-guarded), switch_scene, list_empty, clear.
3. `cortex_preset`: get, build (declarative rig spec), edit (atomic batched edits with snapshot rollback on fault/disconnect).
4. `cortex_catalog`: search & summary (embedded 633-model catalog + on-device presets/IRs/captures), favorites, CorOS 4.1+ device_presets & settings_presets.
5. `cortex_io`: get, set_port (minimal single-field hardware I/O updates), set_global_eq.
6. `cortex_audio`: devices, sample (arm/status/stop/discard bounded DI capture), measure (BS.1770 LUFS), compare (9-band spectrum + verdict), level (auto-leveling with -1.0 dBTP true-peak guard).";

/// Resilient Quad Cortex MCP server handler (`rmcp` 0.1.5).
#[derive(Clone)]
pub struct CortexMcpServer {
    controller: QcController,
}

impl CortexMcpServer {
    /// Construct a `CortexMcpServer` wrapping an existing [`QcController`].
    pub fn new(controller: QcController) -> Self {
        Self { controller }
    }

    /// Construct the default macOS hardware-backed `CortexMcpServer`.
    #[cfg(target_os = "macos")]
    pub fn macos_default() -> Self {
        Self::new(QcController::macos_default())
    }

    /// Access the underlying [`QcController`].
    pub fn controller(&self) -> &QcController {
        &self.controller
    }

    /// Idempotently shut down USB-HID supervision (`HidSession::shutdown()`) and discard
    /// any active audio capture (`Sampler::discard()`).
    pub async fn shutdown(&self) -> McpResult<()> {
        self.controller.shutdown().await
    }
}

#[tool(tool_box)]
impl CortexMcpServer {
    #[tool(
        name = "cortex_device",
        description = "Manage Quad Cortex USB-HID connection (`connect`, `disconnect`), read consolidated `status` (connection state, firmware/device info, DSP CPU load, output meters, tempo, performance mode, and active preset slot), or update `set_mode` / `set_volume`."
    )]
    pub async fn cortex_device(
        &self,
        #[tool(aggr)] req: QcDeviceRequest,
    ) -> Result<CallToolResult, rmcp::Error> {
        let res = match req.action {
            QcDeviceAction::Connect => self.controller.connect().await,
            QcDeviceAction::Disconnect => self.controller.disconnect().await,
            QcDeviceAction::Status => {
                self.controller
                    .status(req.detail.unwrap_or(true), req.meter_hold_ms)
                    .await
            }
            QcDeviceAction::SetMode => self.controller.set_mode(req.mode, req.mode_cycle).await,
            QcDeviceAction::SetVolume => {
                let Some(vol) = req.volume else {
                    return into_tool_response::<serde_json::Value>(Err(
                        McpAppError::InvalidParams(
                            "`set_volume` requires `volume` (0.0..=1.0)".into(),
                        ),
                    ));
                };
                self.controller
                    .set_volume(vol, req.engaged.unwrap_or(true))
                    .await
            }
        };
        into_tool_response(res)
    }

    #[tool(
        name = "cortex_preset_nav",
        description = "Navigate and persist Quad Cortex presets and scenes: `load`, `recall`, `save` (File CREATE), `save_as` (clobber-guarded), `switch_scene` (0-7 / A-H), `list_empty` (safe Unsaved slots), and `clear`."
    )]
    pub async fn cortex_preset_nav(
        &self,
        #[tool(aggr)] req: QcPresetNavRequest,
    ) -> Result<CallToolResult, rmcp::Error> {
        let res = match req.action {
            QcPresetNavAction::Load => {
                self.controller
                    .load_preset(
                        req.preset,
                        req.position,
                        req.setlist_key.as_deref(),
                        req.is_factory.unwrap_or(false),
                        req.downloads_cloud_id.as_deref(),
                        req.plugin_key.as_deref(),
                    )
                    .await
            }
            QcPresetNavAction::Recall => {
                if req.position.is_none()
                    && req.downloads_cloud_id.as_deref().unwrap_or("").is_empty()
                    && req.plugin_key.as_deref().unwrap_or("").is_empty()
                {
                    Err(McpAppError::InvalidParams(
                        "`recall` requires `position` (0..=255), `downloads_cloud_id`, or `plugin_key`"
                            .into(),
                    ))
                } else {
                    self.controller
                        .recall_preset(
                            req.position.unwrap_or(0),
                            req.setlist_key.as_deref(),
                            req.is_factory.unwrap_or(false),
                            req.downloads_cloud_id.as_deref(),
                            req.plugin_key.as_deref(),
                        )
                        .await
                }
            }
            QcPresetNavAction::Save => self.controller.save_preset(req.name.as_deref()).await,
            QcPresetNavAction::SaveAs => {
                let Some(ref name) = req.name else {
                    return into_tool_response::<serde_json::Value>(Err(
                        McpAppError::InvalidParams("`save_as` requires `name`".into()),
                    ));
                };
                self.controller
                    .save_preset_as(
                        name,
                        req.setlist_key.as_deref(),
                        req.position,
                        req.overwrite.unwrap_or(false),
                    )
                    .await
            }
            QcPresetNavAction::SwitchScene => {
                let Some(scene) = req.scene else {
                    return into_tool_response::<serde_json::Value>(Err(
                        McpAppError::InvalidParams(
                            "`switch_scene` requires `scene` (0..=7 or 'A'..'H')".into(),
                        ),
                    ));
                };
                self.controller.switch_scene(scene).await
            }
            QcPresetNavAction::ListEmpty => {
                self.controller
                    .list_empty_slots(
                        req.setlist_key.as_deref(),
                        req.limit.unwrap_or(8),
                        req.refresh.unwrap_or(false),
                    )
                    .await
            }
            QcPresetNavAction::Clear => self.controller.clear_grid().await,
        };
        into_tool_response(res)
    }

    #[tool(
        name = "cortex_preset",
        description = "Inspect (`get`), declaratively construct (`build`), or atomically modify (`edit`) the Quad Cortex signal-chain grid (blocks, Neural Captures, IRs, splits, mixer, lane routing/output, parameters, per-scene parameters, bypass, stomps, and expression pedals) with automatic rollback on partial failure."
    )]
    pub async fn cortex_preset(
        &self,
        #[tool(aggr)] req: QcPresetRequest,
    ) -> Result<CallToolResult, rmcp::Error> {
        let res = match req.action {
            QcPresetAction::Get => self.controller.get_preset(req.raw.unwrap_or(false)).await,
            QcPresetAction::Build => {
                let Some(spec) = req.spec else {
                    return into_tool_response::<serde_json::Value>(Err(
                        McpAppError::InvalidParams("`build` requires `spec`".into()),
                    ));
                };
                self.controller
                    .build_preset(
                        spec,
                        req.clear.unwrap_or(true),
                        req.save.unwrap_or(false),
                        req.save_name,
                    )
                    .await
            }
            QcPresetAction::Edit => {
                let Some(ops) = req.operations else {
                    return into_tool_response::<serde_json::Value>(Err(
                        McpAppError::InvalidParams(
                            "`edit` requires `operations` (non-empty list of declarative edit ops)"
                                .into(),
                        ),
                    ));
                };
                self.controller
                    .edit_preset(ops, req.save.unwrap_or(false), req.save_name)
                    .await
            }
        };
        into_tool_response(res)
    }

    #[tool(
        name = "cortex_catalog",
        description = "Search and inspect the 633-device virtual model catalog and on-device directory (`search`, `summary`), `favorites`/recents, and CorOS 4.1+ `device_presets` (`load_device_preset`, `save_device_preset`, `delete_device_preset`) and global `settings_presets` (`load_settings_preset`)."
    )]
    pub async fn cortex_catalog(
        &self,
        #[tool(aggr)] req: QcCatalogRequest,
    ) -> Result<CallToolResult, rmcp::Error> {
        let res = match req.action {
            QcCatalogAction::Summary => {
                self.controller
                    .catalog_summary(req.refresh.unwrap_or(false))
                    .await
            }
            QcCatalogAction::Search => {
                self.controller
                    .catalog_search(
                        req.scope.as_deref(),
                        req.query.as_deref(),
                        req.category.as_deref(),
                        req.limit.unwrap_or(30),
                        req.refresh.unwrap_or(false),
                        req.include_params.unwrap_or(false),
                    )
                    .await
            }
            QcCatalogAction::Favorites => {
                self.controller
                    .list_favorites(
                        req.favorites.unwrap_or(true),
                        req.kind.as_deref().unwrap_or("preset"),
                    )
                    .await
            }
            QcCatalogAction::DevicePresets => {
                self.controller
                    .list_device_presets(req.model.as_deref(), req.limit.unwrap_or(40))
                    .await
            }
            QcCatalogAction::LoadDevicePreset => {
                let (Some(row), Some(col), Some(preset)) =
                    (req.row, req.column, req.preset.as_deref())
                else {
                    return into_tool_response::<serde_json::Value>(Err(
                        McpAppError::InvalidParams(
                            "`load_device_preset` requires `row`, `column`, and `preset`".into(),
                        ),
                    ));
                };
                self.controller
                    .load_device_preset(row, col, preset, req.model.as_deref())
                    .await
            }
            QcCatalogAction::SaveDevicePreset => {
                let (Some(row), Some(col), Some(name)) = (req.row, req.column, req.name.as_deref())
                else {
                    return into_tool_response::<serde_json::Value>(Err(
                        McpAppError::InvalidParams(
                            "`save_device_preset` requires `row`, `column`, and `name`".into(),
                        ),
                    ));
                };
                self.controller
                    .save_device_preset(row, col, name, req.is_default.unwrap_or(false))
                    .await
            }
            QcCatalogAction::DeleteDevicePreset => {
                let (Some(preset), Some(model)) = (req.preset.as_deref(), req.model.as_deref())
                else {
                    return into_tool_response::<serde_json::Value>(Err(
                        McpAppError::InvalidParams(
                            "`delete_device_preset` requires `preset` and `model`".into(),
                        ),
                    ));
                };
                self.controller.delete_device_preset(preset, model).await
            }
            QcCatalogAction::SettingsPresets => {
                self.controller
                    .list_settings_presets(req.target.as_deref().unwrap_or("global_eq"))
                    .await
            }
            QcCatalogAction::LoadSettingsPreset => {
                let (Some(target), Some(preset)) = (req.target.as_deref(), req.preset.as_deref())
                else {
                    return into_tool_response::<serde_json::Value>(Err(
                        McpAppError::InvalidParams(
                            "`load_settings_preset` requires `target` ('global_eq' | 'io_settings') and `preset`"
                                .into(),
                        ),
                    ));
                };
                self.controller
                    .load_settings_preset(target, preset, req.confirm.unwrap_or(false))
                    .await
            }
        };
        into_tool_response(res)
    }

    #[tool(
        name = "cortex_io",
        description = "Read and configure Quad Cortex global hardware I/O settings (`get`, `set_port`) and 5-band Global EQ (`set_global_eq`)."
    )]
    pub async fn cortex_io(
        &self,
        #[tool(aggr)] req: QcIoRequest,
    ) -> Result<CallToolResult, rmcp::Error> {
        let res = match req.action {
            QcIoAction::Get => {
                self.controller
                    .get_io(req.include_global_eq.unwrap_or(true))
                    .await
            }
            QcIoAction::SetPort => {
                let (Some(kind), Some(port)) = (req.kind.as_deref(), req.port) else {
                    return into_tool_response::<serde_json::Value>(Err(
                        McpAppError::InvalidParams(
                            "`set_port` requires `kind` ('in' | 'out') and `port`".into(),
                        ),
                    ));
                };
                self.controller
                    .set_io_port(
                        kind,
                        port,
                        req.level,
                        req.level_db,
                        req.impedance,
                        req.input_type,
                        req.ground_lift,
                        req.mute,
                    )
                    .await
            }
            QcIoAction::SetGlobalEq => {
                let mut pairs = Vec::new();
                if let Some(entries) = req.parameters {
                    for entry in entries {
                        match entry.into_pair() {
                            Ok(pair) => pairs.push(pair),
                            Err(err) => return into_tool_response::<serde_json::Value>(Err(err)),
                        }
                    }
                }
                self.controller.set_global_eq(&pairs, req.bypassed).await
            }
        };
        into_tool_response(res)
    }

    #[tool(
        name = "cortex_audio",
        description = "CoreAudio / USB audio tools: enumerate `devices`, record bounded dry DI reference riffs (`sample`: arm/status/stop/discard), `measure` ITU-R BS.1770 LUFS & true peak, `compare` presets (9-band spectrum + level/tone verdict), and auto-`level` presets/scenes/setlists."
    )]
    pub async fn cortex_audio(
        &self,
        #[tool(aggr)] req: QcAudioRequest,
    ) -> Result<CallToolResult, rmcp::Error> {
        let res = match req.action {
            QcAudioAction::Devices => self.controller.audio_devices(),
            QcAudioAction::Sample => {
                let sub = req.sample_action.unwrap_or(QcSampleAction::Status);
                self.controller.audio_sample(
                    sub.as_str(),
                    req.threshold_dbfs,
                    req.max_seconds,
                    req.silence_seconds,
                    req.channels,
                    req.device_hint,
                    req.path.as_deref(),
                    req.trim,
                )
            }
            QcAudioAction::Measure => {
                self.controller
                    .audio_measure(
                        req.mode.as_deref(),
                        req.seconds,
                        req.channels,
                        req.in_channels,
                        req.out_channels,
                        req.di_path.as_deref(),
                        req.device_hint.as_deref(),
                        req.compute_spectrum.unwrap_or(false),
                    )
                    .await
            }
            QcAudioAction::Compare => {
                let positions = req.positions.unwrap_or_default();
                self.controller
                    .audio_compare(
                        req.reference_position,
                        &positions,
                        req.setlist_key.as_deref(),
                        req.di_path.as_deref(),
                        req.device_hint.as_deref(),
                    )
                    .await
            }
            QcAudioAction::Level => {
                self.controller
                    .audio_level(
                        req.positions.as_deref(),
                        req.setlist_key.as_deref(),
                        req.target_lufs,
                        req.tolerance,
                        req.max_iterations,
                        req.row,
                        req.per_scene.unwrap_or(false),
                        req.scenes.as_deref(),
                        req.di_path.as_deref(),
                        req.device_hint.as_deref(),
                        req.apply.unwrap_or(false),
                        req.save.unwrap_or(false),
                    )
                    .await
            }
        };
        into_tool_response(res)
    }
}

#[tool(tool_box)]
impl ServerHandler for CortexMcpServer {
    fn get_info(&self) -> ServerInfo {
        ServerInfo {
            protocol_version: ProtocolVersion::default(),
            capabilities: ServerCapabilities::builder().enable_tools().build(),
            server_info: Implementation {
                name: "cortex-mcp".into(),
                version: env!("CARGO_PKG_VERSION").into(),
            },
            instructions: Some(SERVER_INSTRUCTIONS.into()),
        }
    }
}

/// Serve `CortexMcpServer` over any `rmcp` transport (`stdio()`, `tokio::io::duplex`, etc.)
/// until either:
/// - the peer closes the transport (`stdin` EOF -> `QuitReason::Closed`), or
/// - `shutdown_signal` resolves (`SIGINT` / `SIGTERM` -> cancels `rmcp` loop),
///
/// and **unconditionally** run `server.shutdown().await` (`HidSession::shutdown()` +
/// `Sampler::discard()`) before returning.
pub async fn serve_with_shutdown<T, E, A, F>(
    server: CortexMcpServer,
    transport: T,
    shutdown_signal: F,
) -> anyhow::Result<Option<QuitReason>>
where
    T: IntoTransport<RoleServer, E, A>,
    E: std::error::Error + From<std::io::Error> + Send + Sync + 'static,
    F: Future<Output = ()> + Send,
{
    tokio::pin!(shutdown_signal);
    let ct = CancellationToken::new();

    let serve_init = tokio::select! {
        res = server.clone().serve_with_ct(transport, ct.clone()) => Some(res),
        () = &mut shutdown_signal => {
            ct.cancel();
            None
        }
    };

    let mut quit_reason = None;
    let mut init_err: Option<anyhow::Error> = None;

    match serve_init {
        Some(Ok(running)) => {
            let mut wait_fut = std::pin::pin!(running.waiting());
            tokio::select! {
                res = &mut wait_fut => {
                    quit_reason = res.ok();
                }
                () = &mut shutdown_signal => {
                    info!("received shutdown signal; cancelling MCP transport and releasing Quad Cortex resources");
                    ct.cancel();
                    quit_reason = wait_fut.await.ok();
                }
            }
        }
        Some(Err(err)) => {
            // If stdin hit immediate EOF before `initialize`, still run full hardware cleanup!
            let is_eof = err
                .to_string()
                .to_ascii_lowercase()
                .contains("expect initialize request");
            if !is_eof {
                init_err = Some(anyhow::Error::new(err));
            }
        }
        None => {
            info!("shutdown signal arrived prior to MCP initialization");
        }
    }

    // Unconditional cleanup guarantee: stop KeepAlive heartbeat, send Connection(false),
    // close IOKit HID handle, and discard any active audio capture buffer.
    let _ = server.shutdown().await;

    if let Some(err) = init_err {
        return Err(err);
    }
    Ok(quit_reason)
}

/// Wait for OS `SIGINT` (`Ctrl+C`) or `SIGTERM` (process termination).
pub async fn wait_for_os_shutdown_signal() {
    #[cfg(unix)]
    {
        use tokio::signal::unix::{SignalKind, signal};
        match signal(SignalKind::terminate()) {
            Ok(mut sigterm) => {
                tokio::select! {
                    _ = tokio::signal::ctrl_c() => {}
                    _ = sigterm.recv() => {}
                }
            }
            Err(_) => {
                let _ = tokio::signal::ctrl_c().await;
            }
        }
    }
    #[cfg(not(unix))]
    {
        let _ = tokio::signal::ctrl_c().await;
    }
}

/// Run the production `stdio` MCP server with `SIGINT` / `SIGTERM` / `stdin`-EOF cleanup.
#[cfg(target_os = "macos")]
pub async fn run_stdio_server() -> anyhow::Result<()> {
    let server = CortexMcpServer::macos_default();
    let _ = serve_with_shutdown(
        server,
        rmcp::transport::io::stdio(),
        wait_for_os_shutdown_signal(),
    )
    .await?;
    Ok(())
}
