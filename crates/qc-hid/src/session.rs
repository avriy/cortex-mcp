//! Supervised Quad Cortex USB-HID session state machine (`Disconnected -> Connecting -> Online -> Reconnecting`).
//!
//! Guarantees:
//! - Periodic `KeepAlive` (`200ms`) runs **only** while `SessionState::Online` and `owns_session == true`.
//! - Bounded in-flight RPC map (`pending.len() <= max_pending`, default `MAX_PENDING = 64`).
//! - Strict `request_id` correlation (`NoPhantomSuccess`) with bounded timeouts (no infinite loops).
//! - Bounded unsolicited broadcast buffer (`broadcasts.len() <= broadcast_capacity`, default `128`).
//! - Automatic reconnect with exponential backoff on USB read/write error, unplug, or missed heartbeat.
//! - Clean idempotent `shutdown()` that halts heartbeat, sends `Connection { connected: false }` if owned,
//!   closes the underlying `HidIo` handle, and joins the supervisor task.

use std::collections::{HashMap, VecDeque};
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::Duration;

use serde::{Deserialize, Serialize};
use tokio::sync::{Mutex, broadcast, mpsc, oneshot, watch};
use tokio::task::JoinHandle;
use tokio::time::{Instant, Interval, MissedTickBehavior, sleep_until};
use tracing::{debug, info, trace, warn};

use crate::error::{HidError, HidResult, SessionState};
use crate::framing::{
    BoundedReassembler, CMD_VERSION, DEFAULT_MAX_MESSAGE_BYTES, DefaultWireCodec,
    HANDSHAKE_STATE_SUBSCRIPTIONS, REPORT_HOST_TO_QC, WireCodec, WireEnvelope,
    encode_connection_message, encode_keep_alive_message, encode_reset_comms_buffers_message,
    encode_state_read_message, encode_version_announce_message, encode_version_read_message,
    extract_version_firmware,
};
use crate::transport::{ConnectedDeviceInfo, HidIo};

/// Default `KeepAlive` heartbeat cadence (`200ms`, matching Cortex Control).
pub const DEFAULT_HEARTBEAT_INTERVAL: Duration = Duration::from_millis(200);

/// Default RPC request timeout (`2000ms`).
pub const DEFAULT_REQUEST_TIMEOUT: Duration = Duration::from_millis(2000);

/// Default upper bound on concurrent in-flight correlated requests (`MAX_PENDING`).
pub const MAX_PENDING: usize = 64;

/// Default capacity of the unsolicited broadcast ring buffer and channel.
pub const DEFAULT_BROADCAST_CAP: usize = 128;

/// Default capacity of the recorded state-transition history ring buffer.
pub const STATE_HISTORY_CAP: usize = 64;

/// High `request_id` base (`0x51C0_0000`, "QC") avoiding collision with small app IDs.
pub const DEFAULT_REQUEST_ID_BASE: u64 = 0x51C0_0000;

/// Default `ResetCommsBuffers.session_id` value.
pub const DEFAULT_SESSION_ID: &str = "cortexmcp00000000000000000000000";

/// Handshake sequence executed during `Connecting` / `Reconnecting` before entering `Online`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum HandshakeMode {
    /// Do not send handshake frames (raw framing tests or riding an externally managed session).
    None,
    /// Send `ResetCommsBuffers` + `Connection { connected: true }`.
    Minimal,
    /// Full Cortex Control connect sequence (`ResetCommsBuffers`, `Version` probe + announce,
    /// `Connection { connected: true }`, and initial state subscription `READ`s).
    CortexControl {
        /// Whether to emit the 12 initial live-state `READ` subscriptions after `Connection`.
        subscribe_live_state: bool,
    },
}

impl Default for HandshakeMode {
    fn default() -> Self {
        Self::CortexControl {
            subscribe_live_state: true,
        }
    }
}

/// Cause of an automatic transition from `Online` to `Reconnecting`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ReconnectReason {
    /// Outbound `write_report` failed during an RPC or one-way send.
    UsbWriteError,
    /// Inbound `recv_reports` failed or reported USB unplug.
    UsbReadError,
    /// Outbound `KeepAlive` write failed or inbound heartbeat/activity watchdog expired.
    MissedHeartbeat,
    /// A solicited request timed out on a silent/wedged handle, triggering handle reset.
    RequestTimeout,
}

/// Observable lifecycle events emitted by [`HidSession`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum SessionEvent {
    /// Session transitioned from `from` to `to`.
    StateChanged {
        from: SessionState,
        to: SessionState,
    },
    /// Session entered `Reconnecting` due to `reason`.
    ReconnectTriggered {
        reason: ReconnectReason,
        error: String,
    },
    /// Detected CorOS firmware version during `Version` negotiation.
    FirmwareDetected { version: String },
}

/// Configuration for [`HidSession`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SessionConfig {
    /// Session identifier sent in `ResetCommsBuffers`.
    pub session_id: String,
    /// Whether this client owns the device session (controls `KeepAlive` heartbeat and
    /// sending `Connection { connected: false }` on disconnect/shutdown).
    pub owns_session: bool,
    /// Handshake sequence run upon opening the HID transport.
    pub handshake: HandshakeMode,
    /// Bounded wait for the device's `Version` reply during `HandshakeMode::CortexControl`.
    pub handshake_version_timeout: Duration,
    /// Interval between `KeepAlive` frames while `Online` (default `200ms`).
    pub heartbeat_interval: Duration,
    /// Consecutive failed `KeepAlive` writes tolerated before triggering reconnect (default `1`).
    pub max_missed_heartbeats: u32,
    /// Optional inbound activity watchdog while `Online`; if `Some(d)` and zero reports arrive
    /// from the device within `d`, triggers reconnect (`ReconnectReason::MissedHeartbeat`).
    pub inbound_watchdog_timeout: Option<Duration>,
    /// Timeout for the `Version` READ liveness probe when `connect()` is called while already `Online`.
    pub liveness_probe_timeout: Duration,
    /// Override whether `connect()` while `Online` performs a `Version` READ round-trip probe
    /// (`None` = enabled automatically when `handshake` is `HandshakeMode::CortexControl`).
    pub probe_version_on_connect: Option<bool>,
    /// Whether a correlated request timeout while `Online` triggers `Reconnecting` / handle reset
    /// so a silently wedged IOKit handle cannot wedge all subsequent calls (default `true`).
    pub reconnect_on_request_timeout: bool,
    /// Default timeout for `request()` calls.
    pub default_request_timeout: Duration,
    /// Maximum number of concurrent pending `request_id` entries (`MAX_PENDING`).
    pub max_pending: usize,
    /// Bounded capacity for unsolicited broadcast messages (`request_id == 0`).
    pub broadcast_capacity: usize,
    /// Maximum reassembled wire frame size in bytes.
    pub max_message_bytes: usize,
    /// Automatically transition `Online -> Reconnecting` on USB error or missed heartbeat.
    pub auto_reconnect: bool,
    /// Initial backoff delay before the first reconnect attempt.
    pub reconnect_initial_backoff: Duration,
    /// Maximum backoff delay between reconnect attempts.
    pub reconnect_max_backoff: Duration,
    /// Maximum reconnect attempts before transitioning `Reconnecting -> Disconnected` (`None` = unlimited).
    pub max_reconnect_attempts: Option<u32>,
    /// Poll quantum for `HidIo::recv_reports` inside the `Online` select loop.
    pub rx_poll_interval: Duration,
    /// Optional brief pause after sending `Connection { connected: false }` before closing `HidIo`.
    pub disconnect_drain_delay: Duration,
}

impl Default for SessionConfig {
    fn default() -> Self {
        Self {
            session_id: DEFAULT_SESSION_ID.to_owned(),
            owns_session: true,
            handshake: HandshakeMode::default(),
            handshake_version_timeout: Duration::from_millis(1500),
            heartbeat_interval: DEFAULT_HEARTBEAT_INTERVAL,
            max_missed_heartbeats: 1,
            inbound_watchdog_timeout: None,
            liveness_probe_timeout: Duration::from_millis(1500),
            probe_version_on_connect: None,
            reconnect_on_request_timeout: true,
            default_request_timeout: DEFAULT_REQUEST_TIMEOUT,
            max_pending: MAX_PENDING,
            broadcast_capacity: DEFAULT_BROADCAST_CAP,
            max_message_bytes: DEFAULT_MAX_MESSAGE_BYTES,
            auto_reconnect: true,
            reconnect_initial_backoff: Duration::from_millis(100),
            reconnect_max_backoff: Duration::from_millis(2000),
            max_reconnect_attempts: Some(10),
            rx_poll_interval: Duration::from_millis(25),
            disconnect_drain_delay: Duration::from_millis(10),
        }
    }
}

/// Point-in-time diagnostic snapshot of [`HidSession`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct SessionStats {
    pub state: SessionState,
    pub state_history: Vec<SessionState>,
    pub heartbeats_sent: u64,
    pub reconnect_count: u64,
    pub write_errors: u64,
    pub pending_requests: usize,
    pub rx_buffered: usize,
    pub rx_dropped: u64,
    pub broadcasts_buffered: usize,
    pub firmware_version: Option<String>,
    pub connected_device: Option<ConnectedDeviceInfo>,
}

enum SessionCommand {
    Connect {
        force_reset: bool,
        reply: oneshot::Sender<HidResult<ConnectedDeviceInfo>>,
    },
    ProbeLiveness {
        timeout: Duration,
        reply: oneshot::Sender<HidResult<bool>>,
    },
    Disconnect {
        reply: oneshot::Sender<HidResult<()>>,
    },
    Shutdown {
        reply: oneshot::Sender<HidResult<()>>,
    },
    SendWire {
        wire_message: Vec<u8>,
        reply: oneshot::Sender<HidResult<()>>,
    },
    RequestWire {
        request_id: u64,
        expected_command: Option<u16>,
        wire_message: Vec<u8>,
        timeout: Duration,
        reply: oneshot::Sender<HidResult<WireEnvelope>>,
    },
    RequestTimedOut {
        request_id: u64,
        timeout_ms: u64,
        ack: oneshot::Sender<()>,
    },
    CancelPending {
        request_id: u64,
    },
    DrainBroadcasts {
        command_filter: Option<u16>,
        reply: oneshot::Sender<Vec<WireEnvelope>>,
    },
    Stats {
        reply: oneshot::Sender<SessionStats>,
    },
}

struct PendingEntry {
    expected_command: Option<u16>,
    deadline: Instant,
    timeout_ms: u64,
    reply: oneshot::Sender<HidResult<WireEnvelope>>,
}

/// Drop guard that removes a cancelled/timed-out request from `SessionActor::pending`.
struct PendingCleanupGuard {
    request_id: u64,
    completed: bool,
    cmd_tx: mpsc::Sender<SessionCommand>,
}

impl Drop for PendingCleanupGuard {
    fn drop(&mut self) {
        if !self.completed {
            let _ = self.cmd_tx.try_send(SessionCommand::CancelPending {
                request_id: self.request_id,
            });
        }
    }
}

/// Handle to a supervised Quad Cortex USB-HID session.
///
/// Cheaply shareable via `Arc<HidSession>` or `.clone()`, backed by a single supervised Tokio task.
#[derive(Clone)]
pub struct HidSession {
    inner: Arc<HidSessionInner>,
}

struct HidSessionInner {
    io: Arc<dyn HidIo>,
    codec: Arc<dyn WireCodec>,
    config: SessionConfig,
    next_req_id: AtomicU64,
    cmd_tx: mpsc::Sender<SessionCommand>,
    state_rx: watch::Receiver<SessionState>,
    broadcast_tx: broadcast::Sender<WireEnvelope>,
    event_tx: broadcast::Sender<SessionEvent>,
    join_handle: Mutex<Option<JoinHandle<()>>>,
}

impl std::fmt::Debug for HidSession {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("HidSession")
            .field("state", &self.state())
            .field("owns_session", &self.inner.config.owns_session)
            .finish()
    }
}

impl HidSession {
    /// Spawns a new supervised session (initially [`SessionState::Disconnected`]) using [`DefaultWireCodec`].
    pub fn new(io: Arc<dyn HidIo>, config: SessionConfig) -> Self {
        Self::with_codec(io, Arc::new(DefaultWireCodec), config)
    }

    /// Spawns a new supervised session with a custom [`WireCodec`].
    pub fn with_codec(
        io: Arc<dyn HidIo>,
        codec: Arc<dyn WireCodec>,
        config: SessionConfig,
    ) -> Self {
        let cmd_cap = config.max_pending.saturating_mul(2).max(64);
        let bcast_cap = config.broadcast_capacity.max(16);
        let (cmd_tx, cmd_rx) = mpsc::channel(cmd_cap);
        let (state_tx, state_rx) = watch::channel(SessionState::Disconnected);
        let (broadcast_tx, _) = broadcast::channel(bcast_cap);
        let (event_tx, _) = broadcast::channel(STATE_HISTORY_CAP);

        let mut actor = SessionActor::new(
            Arc::clone(&io),
            Arc::clone(&codec),
            config.clone(),
            cmd_rx,
            state_tx,
            broadcast_tx.clone(),
            event_tx.clone(),
        );

        let handle = tokio::spawn(async move {
            actor.run().await;
        });

        Self {
            inner: Arc::new(HidSessionInner {
                io,
                codec,
                config,
                next_req_id: AtomicU64::new(DEFAULT_REQUEST_ID_BASE),
                cmd_tx,
                state_rx,
                broadcast_tx,
                event_tx,
                join_handle: Mutex::new(Some(handle)),
            }),
        }
    }

    /// Convenience constructor wrapping a concrete `HidIo` implementation.
    pub fn with_transport<I: HidIo + 'static>(io: I, config: SessionConfig) -> Self {
        Self::new(Arc::new(io), config)
    }

    /// Constructs a macOS `MacHidIo`-backed session with default configuration.
    #[cfg(target_os = "macos")]
    pub fn macos_default() -> Self {
        Self::with_transport(crate::transport::MacHidIo::default(), SessionConfig::default())
    }

    /// Returns the current [`SessionState`].
    pub fn state(&self) -> SessionState {
        *self.inner.state_rx.borrow()
    }

    /// Subscribes to live [`SessionState`] changes via a `tokio::sync::watch::Receiver`.
    pub fn subscribe_state(&self) -> watch::Receiver<SessionState> {
        self.inner.state_rx.clone()
    }

    /// Subscribes to [`SessionEvent`] lifecycle transitions (never coalesced, bounded ring).
    pub fn subscribe_events(&self) -> broadcast::Receiver<SessionEvent> {
        self.inner.event_tx.subscribe()
    }

    /// Subscribes to unsolicited broadcast messages (`request_id == 0`, e.g. `CPULoad`, `IOMeter`, `GlobalTempo`).
    pub fn subscribe_broadcasts(&self) -> broadcast::Receiver<WireEnvelope> {
        self.inner.broadcast_tx.subscribe()
    }

    /// Waits up to `timeout` for the session to reach `target` state.
    pub async fn wait_for_state(&self, target: SessionState, timeout: Duration) -> HidResult<()> {
        let mut rx = self.subscribe_state();
        if *rx.borrow_and_update() == target {
            return Ok(());
        }
        let wait_fut = async {
            loop {
                rx.changed().await.map_err(|_| HidError::Shutdown)?;
                if *rx.borrow_and_update() == target {
                    return Ok(());
                }
            }
        };
        tokio::time::timeout(timeout, wait_fut)
            .await
            .map_err(|_| HidError::Timeout {
                request_id: None,
                timeout_ms: timeout.as_millis() as u64,
            })?
    }

    /// Allocates the next non-zero correlation `request_id`.
    pub fn next_request_id(&self) -> u64 {
        loop {
            let prev = self.inner.next_req_id.fetch_add(1, Ordering::Relaxed);
            let id = prev.wrapping_add(1);
            if id != 0 {
                return id;
            }
        }
    }

    /// Opens the HID transport, executes the configured handshake, and transitions `Disconnected -> Connecting -> Online`.
    ///
    /// If already `Online`, probes handle liveness (`is_open` + `KeepAlive` write + `Version` READ round-trip
    /// when `CortexControl` handshake is active); if the handle is stale or wedged, automatically closes it,
    /// re-opens the USB-HID device, and re-runs the session handshake.
    pub async fn connect(&self) -> HidResult<ConnectedDeviceInfo> {
        let (tx, rx) = oneshot::channel();
        self.inner
            .cmd_tx
            .send(SessionCommand::Connect {
                force_reset: false,
                reply: tx,
            })
            .await
            .map_err(|_| HidError::Shutdown)?;
        rx.await.map_err(|_| HidError::Shutdown)?
    }

    /// Unconditionally resets the current HID handle, re-opens the transport, and re-runs the handshake.
    pub async fn reconnect(&self) -> HidResult<ConnectedDeviceInfo> {
        let (tx, rx) = oneshot::channel();
        self.inner
            .cmd_tx
            .send(SessionCommand::Connect {
                force_reset: true,
                reply: tx,
            })
            .await
            .map_err(|_| HidError::Shutdown)?;
        rx.await.map_err(|_| HidError::Shutdown)?
    }

    /// Explicitly probes whether an `Online` handle is responsive via `KeepAlive` + `Version` READ round-trip.
    pub async fn probe_liveness(&self, timeout: Duration) -> HidResult<bool> {
        let (tx, rx) = oneshot::channel();
        self.inner
            .cmd_tx
            .send(SessionCommand::ProbeLiveness { timeout, reply: tx })
            .await
            .map_err(|_| HidError::Shutdown)?;
        rx.await.map_err(|_| HidError::Shutdown)?
    }

    /// Cleanly disconnects the active session (`* -> Disconnected`), stopping the heartbeat and
    /// closing the `HidIo` handle while keeping the supervisor task alive for a future `connect()`.
    pub async fn disconnect(&self) -> HidResult<()> {
        let (tx, rx) = oneshot::channel();
        self.inner
            .cmd_tx
            .send(SessionCommand::Disconnect { reply: tx })
            .await
            .map_err(|_| HidError::Shutdown)?;
        rx.await.map_err(|_| HidError::Shutdown)?
    }

    /// Permanently shuts down the session idempotently:
    /// 1. Stops the `KeepAlive` heartbeat immediately.
    /// 2. Sends `Connection { connected: false }` if currently `Online` and `owns_session == true`.
    /// 3. Safely closes the underlying `HidIo` handle (`IOHIDDevice` / `CFRunLoop`).
    /// 4. Awaits termination of the background supervisor task.
    pub async fn shutdown(&self) -> HidResult<()> {
        if let Ok(tx_res) = {
            let (tx, rx) = oneshot::channel();
            match self
                .inner
                .cmd_tx
                .send(SessionCommand::Shutdown { reply: tx })
                .await
            {
                Ok(()) => Ok(rx.await),
                Err(_) => Err(()),
            }
        } {
            let _ = tx_res;
        } else {
            // Supervisor already exited; ensure underlying handle is closed idempotently.
            self.inner.io.close();
        }

        let join = self.inner.join_handle.lock().await.take();
        if let Some(handle) = join {
            let _ = handle.await;
        }
        Ok(())
    }

    /// Sends a one-way message (`command_id` + `proto_payload`) without waiting for a reply.
    pub async fn send(&self, command_id: u16, proto_payload: &[u8]) -> HidResult<()> {
        let wire = self.inner.codec.encode_wire_message(command_id, proto_payload, 0);
        self.send_raw_message(wire).await
    }

    /// Sends a pre-encoded wire message (`proto_payload + 8-byte trailer`) without waiting for a reply.
    pub async fn send_raw_message(&self, wire_message: impl Into<Vec<u8>>) -> HidResult<()> {
        let (tx, rx) = oneshot::channel();
        self.inner
            .cmd_tx
            .send(SessionCommand::SendWire {
                wire_message: wire_message.into(),
                reply: tx,
            })
            .await
            .map_err(|_| HidError::Shutdown)?;
        rx.await.map_err(|_| HidError::Shutdown)?
    }

    /// Sends a correlated request using the configured `default_request_timeout`.
    pub async fn request_default(
        &self,
        command_id: u16,
        proto_payload: &[u8],
    ) -> HidResult<WireEnvelope> {
        self.request(
            command_id,
            proto_payload,
            self.inner.config.default_request_timeout,
        )
        .await
    }

    /// Allocates a fresh `request_id`, injects it into `proto_payload`, transmits the request,
    /// and waits up to `timeout` for the reply carrying that exact `request_id` and `command_id`.
    pub async fn request(
        &self,
        command_id: u16,
        proto_payload: &[u8],
        timeout: Duration,
    ) -> HidResult<WireEnvelope> {
        let request_id = self.next_request_id();
        self.request_with_id(
            command_id,
            request_id,
            Some(command_id),
            proto_payload,
            timeout,
        )
        .await
    }

    /// Transmits a request with an explicit `request_id` and optional `expected_command` filter.
    pub async fn request_with_id(
        &self,
        command_id: u16,
        request_id: u64,
        expected_command: Option<u16>,
        proto_payload: &[u8],
        timeout: Duration,
    ) -> HidResult<WireEnvelope> {
        if request_id == 0 {
            return Err(HidError::MalformedFrame(
                "correlated request requires non-zero request_id".into(),
            ));
        }
        let tagged_payload = self
            .inner
            .codec
            .set_request_id(command_id, proto_payload, request_id);
        let wire = self
            .inner
            .codec
            .encode_wire_message(command_id, &tagged_payload, 0);
        self.request_raw_with_id(request_id, expected_command, wire, timeout)
            .await
    }

    /// Transmits a pre-encoded wire message (`payload + 8-byte trailer`) that already embeds `request_id`
    /// and waits up to `timeout` for the matching response.
    pub async fn request_raw_with_id(
        &self,
        request_id: u64,
        expected_command: Option<u16>,
        wire_message: impl Into<Vec<u8>>,
        timeout: Duration,
    ) -> HidResult<WireEnvelope> {
        if request_id == 0 {
            return Err(HidError::MalformedFrame(
                "correlated request requires non-zero request_id".into(),
            ));
        }
        let timeout_ms = timeout.as_millis().min(u128::from(u64::MAX)) as u64;
        let (tx, rx) = oneshot::channel();
        self.inner
            .cmd_tx
            .send(SessionCommand::RequestWire {
                request_id,
                expected_command,
                wire_message: wire_message.into(),
                timeout,
                reply: tx,
            })
            .await
            .map_err(|_| HidError::Shutdown)?;

        let mut guard = PendingCleanupGuard {
            request_id,
            completed: false,
            cmd_tx: self.inner.cmd_tx.clone(),
        };

        match tokio::time::timeout(timeout, rx).await {
            Ok(Ok(result)) => {
                guard.completed = true;
                result
            }
            Ok(Err(_closed)) => {
                guard.completed = true;
                Err(HidError::Shutdown)
            }
            Err(_elapsed) => {
                guard.completed = true;
                let (ack_tx, ack_rx) = oneshot::channel();
                if self
                    .inner
                    .cmd_tx
                    .send(SessionCommand::RequestTimedOut {
                        request_id,
                        timeout_ms,
                        ack: ack_tx,
                    })
                    .await
                    .is_ok()
                {
                    let _ = ack_rx.await;
                }
                Err(HidError::Timeout {
                    request_id: Some(request_id),
                    timeout_ms,
                })
            }
        }
    }

    /// Drains buffered unsolicited broadcast messages (optionally filtered by `command_id`).
    pub async fn drain_broadcasts(&self, command_filter: Option<u16>) -> HidResult<Vec<WireEnvelope>> {
        let (tx, rx) = oneshot::channel();
        self.inner
            .cmd_tx
            .send(SessionCommand::DrainBroadcasts {
                command_filter,
                reply: tx,
            })
            .await
            .map_err(|_| HidError::Shutdown)?;
        rx.await.map_err(|_| HidError::Shutdown)
    }

    /// Returns a diagnostic snapshot of session state, counters, and bounded buffer occupancy.
    pub async fn stats(&self) -> HidResult<SessionStats> {
        let (tx, rx) = oneshot::channel();
        self.inner
            .cmd_tx
            .send(SessionCommand::Stats { reply: tx })
            .await
            .map_err(|_| HidError::Shutdown)?;
        rx.await.map_err(|_| HidError::Shutdown)
    }
}

// ============================================================================
// Supervised single-actor state machine
// ============================================================================

struct SessionActor {
    io: Arc<dyn HidIo>,
    codec: Arc<dyn WireCodec>,
    config: SessionConfig,
    cmd_rx: mpsc::Receiver<SessionCommand>,
    state: SessionState,
    state_history: VecDeque<SessionState>,
    state_tx: watch::Sender<SessionState>,
    broadcast_tx: broadcast::Sender<WireEnvelope>,
    broadcast_ring: VecDeque<WireEnvelope>,
    event_tx: broadcast::Sender<SessionEvent>,
    reassembler: BoundedReassembler,
    pending: HashMap<u64, PendingEntry>,
    heartbeat: Interval,
    heartbeats_sent: u64,
    missed_heartbeats: u32,
    reconnect_count: u64,
    reconnect_attempt: u32,
    reconnect_deadline: Instant,
    write_errors: u64,
    last_rx_at: Instant,
    handshake_seq: u64,
    firmware_version: Option<String>,
    connected_device: Option<ConnectedDeviceInfo>,
}

impl SessionActor {
    fn new(
        io: Arc<dyn HidIo>,
        codec: Arc<dyn WireCodec>,
        config: SessionConfig,
        cmd_rx: mpsc::Receiver<SessionCommand>,
        state_tx: watch::Sender<SessionState>,
        broadcast_tx: broadcast::Sender<WireEnvelope>,
        event_tx: broadcast::Sender<SessionEvent>,
    ) -> Self {
        let mut history = VecDeque::with_capacity(STATE_HISTORY_CAP);
        history.push_back(SessionState::Disconnected);
        let heartbeat = Self::make_heartbeat_interval(config.heartbeat_interval);
        let reassembler = BoundedReassembler::new(config.max_message_bytes);
        let bcast_cap = config.broadcast_capacity.max(1);
        let now = Instant::now();

        Self {
            io,
            codec,
            config,
            cmd_rx,
            state: SessionState::Disconnected,
            state_history: history,
            state_tx,
            broadcast_tx,
            broadcast_ring: VecDeque::with_capacity(bcast_cap),
            event_tx,
            reassembler,
            pending: HashMap::new(),
            heartbeat,
            heartbeats_sent: 0,
            missed_heartbeats: 0,
            reconnect_count: 0,
            reconnect_attempt: 0,
            reconnect_deadline: now,
            write_errors: 0,
            last_rx_at: now,
            handshake_seq: 0x51C8_0000,
            firmware_version: None,
            connected_device: None,
        }
    }

    fn make_heartbeat_interval(period: Duration) -> Interval {
        let safe_period = period.max(Duration::from_millis(5));
        let mut iv = tokio::time::interval(safe_period);
        iv.set_missed_tick_behavior(MissedTickBehavior::Delay);
        iv
    }

    fn set_state(&mut self, next: SessionState) {
        if self.state == next {
            return;
        }
        let prev = self.state;
        self.state = next;
        while self.state_history.len() >= STATE_HISTORY_CAP {
            self.state_history.pop_front();
        }
        self.state_history.push_back(next);
        let _ = self.state_tx.send(next);
        let _ = self
            .event_tx
            .send(SessionEvent::StateChanged { from: prev, to: next });
        info!(%prev, %next, "qc-hid session state transition");
    }

    fn fail_all_pending(&mut self, err: HidError) {
        for (_, entry) in self.pending.drain() {
            let _ = entry.reply.send(Err(err.clone()));
        }
    }

    fn push_broadcast(&mut self, env: WireEnvelope) {
        let cap = self.config.broadcast_capacity.max(1);
        while self.broadcast_ring.len() >= cap {
            self.broadcast_ring.pop_front();
        }
        let _ = self.broadcast_tx.send(env.clone());
        self.broadcast_ring.push_back(env);
    }

    fn build_stats(&self) -> SessionStats {
        SessionStats {
            state: self.state,
            state_history: self.state_history.iter().copied().collect(),
            heartbeats_sent: self.heartbeats_sent,
            reconnect_count: self.reconnect_count,
            write_errors: self.write_errors,
            pending_requests: self.pending.len(),
            rx_buffered: self.io.rx_len(),
            rx_dropped: self.io.rx_dropped(),
            broadcasts_buffered: self.broadcast_ring.len(),
            firmware_version: self.firmware_version.clone(),
            connected_device: self.connected_device.clone(),
        }
    }

    fn write_wire_message(&mut self, wire_message: &[u8]) -> HidResult<()> {
        trace!(
            len = wire_message.len(),
            hex = %wire_message.iter().map(|b| format!("{b:02x}")).collect::<Vec<_>>().join(""),
            "write_wire_message"
        );
        let reports = self.codec.message_to_reports(wire_message);
        for rpt in reports {
            if let Err(err) = self.io.write_report(REPORT_HOST_TO_QC, &rpt) {
                self.write_errors = self.write_errors.saturating_add(1);
                return Err(err);
            }
        }
        Ok(())
    }

    fn next_handshake_req_id(&mut self) -> u64 {
        self.handshake_seq = self.handshake_seq.wrapping_add(1);
        if self.handshake_seq == 0 {
            self.handshake_seq = 1;
        }
        self.handshake_seq
    }

    /// Executes `io.open()` plus the configured handshake sequence with strictly bounded waits.
    async fn establish_connection(&mut self) -> HidResult<ConnectedDeviceInfo> {
        let info = self.io.open()?;
        self.reassembler.reset();

        if !self.config.owns_session {
            return Ok(info);
        }

        match self.config.handshake {
            HandshakeMode::None => {}
            HandshakeMode::Minimal => {
                let rcb = encode_reset_comms_buffers_message(&self.config.session_id);
                self.write_wire_message(&rcb)?;
                let conn = encode_connection_message(true);
                self.write_wire_message(&conn)?;
            }
            HandshakeMode::CortexControl {
                subscribe_live_state,
            } => {
                let rcb = encode_reset_comms_buffers_message(&self.config.session_id);
                self.write_wire_message(&rcb)?;

                let v_read_id = self.next_handshake_req_id();
                let v_read = encode_version_read_message(v_read_id);
                self.write_wire_message(&v_read)?;

                // Bounded probe for device Version reply so we mirror its firmware generation.
                let probe_deadline = Instant::now() + self.config.handshake_version_timeout;
                let mut detected_fw: Option<String> = None;
                while detected_fw.is_none() {
                    let now = Instant::now();
                    if now >= probe_deadline {
                        break;
                    }
                    let remaining = probe_deadline.saturating_duration_since(now);
                    let reports = self.io.recv_reports(remaining).await?;
                    if reports.is_empty() {
                        break;
                    }
                    for (report_id, data) in reports {
                        if let Ok(Some(raw)) = self.reassembler.feed_report(report_id, &data)
                            && let Ok(env) = self.codec.decode_envelope(raw)
                            && env.command_id == CMD_VERSION
                            && let Some(fw) = extract_version_firmware(&env.payload)
                        {
                            detected_fw = Some(fw);
                            self.push_broadcast(env);
                        }
                    }
                }

                if let Some(ref fw) = detected_fw {
                    self.firmware_version = Some(fw.clone());
                    let _ = self.event_tx.send(SessionEvent::FirmwareDetected {
                        version: fw.clone(),
                    });
                }

                let announce_ver = detected_fw.as_deref().unwrap_or("4.1.0");
                let v_upd_id = self.next_handshake_req_id();
                let v_upd = encode_version_announce_message(v_upd_id, announce_ver);
                self.write_wire_message(&v_upd)?;

                let conn = encode_connection_message(true);
                self.write_wire_message(&conn)?;

                if subscribe_live_state {
                    for &st_cmd in HANDSHAKE_STATE_SUBSCRIPTIONS {
                        let sid = self.next_handshake_req_id();
                        let msg = encode_state_read_message(st_cmd, sid);
                        self.write_wire_message(&msg)?;
                    }
                }
            }
        }

        Ok(info)
    }

    fn compute_reconnect_backoff(&self, attempt_index: u32) -> Duration {
        let shift = attempt_index.min(10);
        let mult = 1u32 << shift;
        let scaled = self.config.reconnect_initial_backoff.saturating_mul(mult);
        scaled.min(self.config.reconnect_max_backoff)
    }

    fn enter_reconnecting(&mut self, reason: ReconnectReason, err: &HidError) {
        let _ = self.event_tx.send(SessionEvent::ReconnectTriggered {
            reason,
            error: err.to_string(),
        });
        warn!(?reason, error = %err, "USB-HID fault while Online; transitioning to filter/reconnect");

        self.fail_all_pending(HidError::Disconnected);
        self.reassembler.reset();
        self.io.close();
        self.connected_device = None;

        if !self.config.auto_reconnect || self.config.max_reconnect_attempts == Some(0) {
            self.set_state(SessionState::Disconnected);
            return;
        }

        self.reconnect_attempt = 0;
        let delay = self.compute_reconnect_backoff(0);
        self.reconnect_deadline = Instant::now() + delay;
        self.set_state(SessionState::Reconnecting);
    }

    async fn graceful_teardown(&mut self, final_pending_err: HidError) {
        let was_online = self.state == SessionState::Online;
        // Leaving Online immediately ensures no further KeepAlive ticks can ever fire.
        if was_online && self.config.owns_session {
            let bye = encode_connection_message(false);
            if self.write_wire_message(&bye).is_ok() && !self.config.disconnect_drain_delay.is_zero()
            {
                tokio::time::sleep(self.config.disconnect_drain_delay).await;
            }
        }
        self.fail_all_pending(final_pending_err);
        self.reassembler.reset();
        self.connected_device = None;
        self.io.close();
        self.set_state(SessionState::Disconnected);
    }

    fn earliest_pending_deadline(&self) -> Option<Instant> {
        self.pending.values().map(|e| e.deadline).min()
    }

    fn sweep_expired_pending(&mut self) {
        let now = Instant::now();
        let grace = now + Duration::from_millis(25);
        let first_expired = self
            .pending
            .iter()
            .find_map(|(&rid, entry)| (now >= entry.deadline).then_some((rid, entry.timeout_ms)));
        let Some((first_rid, first_timeout_ms)) = first_expired else {
            return;
        };

        let expired_ids: Vec<u64> = self
            .pending
            .iter()
            .filter_map(|(&rid, entry)| (grace >= entry.deadline).then_some(rid))
            .collect();
        for rid in expired_ids {
            if let Some(entry) = self.pending.remove(&rid) {
                let _ = entry.reply.send(Err(HidError::Timeout {
                    request_id: Some(rid),
                    timeout_ms: entry.timeout_ms,
                }));
            }
        }

        if self.state == SessionState::Online && self.config.reconnect_on_request_timeout {
            let err = HidError::Timeout {
                request_id: Some(first_rid),
                timeout_ms: first_timeout_ms,
            };
            self.enter_reconnecting(ReconnectReason::RequestTimeout, &err);
        }
    }

    fn handle_caller_request_timeout(&mut self, request_id: u64, timeout_ms: u64) {
        let was_active = self.pending.remove(&request_id).is_some();
        if !was_active {
            return;
        }
        // Expire any near-simultaneous pending requests in this epoch with Timeout before resetting.
        let grace = Instant::now() + Duration::from_millis(25);
        let co_expired: Vec<u64> = self
            .pending
            .iter()
            .filter_map(|(&rid, entry)| (grace >= entry.deadline).then_some(rid))
            .collect();
        for rid in co_expired {
            if let Some(entry) = self.pending.remove(&rid) {
                let _ = entry.reply.send(Err(HidError::Timeout {
                    request_id: Some(rid),
                    timeout_ms: entry.timeout_ms,
                }));
            }
        }

        if self.state == SessionState::Online && self.config.reconnect_on_request_timeout {
            let err = HidError::Timeout {
                request_id: Some(request_id),
                timeout_ms,
            };
            self.enter_reconnecting(ReconnectReason::RequestTimeout, &err);
        }
    }

    /// Verifies that an `Online` handle is genuinely alive (`is_open`, `KeepAlive` write, and
    /// optional `Version` READ round-trip) without dropping unrelated concurrent inbound traffic.
    async fn verify_online_liveness(&mut self, probe_version: bool, timeout: Duration) -> bool {
        if self.state != SessionState::Online || !self.io.is_open() {
            return false;
        }
        if self.config.owns_session {
            let ka = encode_keep_alive_message();
            if self.write_wire_message(&ka).is_err() {
                return false;
            }
            self.heartbeats_sent = self.heartbeats_sent.saturating_add(1);
        }
        if !probe_version {
            return true;
        }

        let probe_req_id = self.next_handshake_req_id();
        let v_read = encode_version_read_message(probe_req_id);
        if self.write_wire_message(&v_read).is_err() {
            return false;
        }

        let deadline = Instant::now() + timeout.max(Duration::from_millis(20));
        loop {
            let now = Instant::now();
            if now >= deadline {
                return false;
            }
            let remaining = deadline.saturating_duration_since(now);
            let Ok(reports) = self.io.recv_reports(remaining).await else {
                return false;
            };
            if reports.is_empty() {
                if Instant::now() >= deadline {
                    return false;
                }
                continue;
            }
            self.last_rx_at = Instant::now();
            let mut probe_satisfied = false;
            for (report_id, bytes) in reports {
                if let Ok(Some(raw_frame)) = self.reassembler.feed_report(report_id, &bytes)
                    && let Ok(env) = self.codec.decode_envelope(raw_frame)
                {
                    if env.command_id == CMD_VERSION
                        && (env.request_id == Some(probe_req_id)
                            || extract_version_firmware(&env.payload).is_some())
                    {
                        if let Some(fw) = extract_version_firmware(&env.payload) {
                            self.firmware_version = Some(fw);
                        }
                        probe_satisfied = true;
                    } else {
                        self.route_envelope(env);
                    }
                }
            }
            if probe_satisfied {
                return true;
            }
        }
    }

    fn inbound_watchdog_deadline(&self) -> Option<Instant> {
        if self.state != SessionState::Online {
            return None;
        }
        self.config
            .inbound_watchdog_timeout
            .map(|d| self.last_rx_at + d)
    }

    fn process_inbound_reports(&mut self, reports: Vec<(u8, Vec<u8>)>) {
        if reports.is_empty() {
            return;
        }
        self.last_rx_at = Instant::now();

        for (report_id, bytes) in reports {
            match self.reassembler.feed_report(report_id, &bytes) {
                Ok(Some(raw_frame)) => match self.codec.decode_envelope(raw_frame) {
                    Ok(env) => self.route_envelope(env),
                    Err(err) => {
                        debug!(error = %err, "ignoring undecodable wire message");
                    }
                },
                Ok(None) => {}
                Err(err) => {
                    debug!(error = %err, "discarding malformed/oversized HID report sequence");
                }
            }
        }
    }

    fn route_envelope(&mut self, env: WireEnvelope) {
        if let Some(rid) = env.request_id.filter(|&id| id != 0) {
            let matches_pending = self
                .pending
                .get(&rid)
                .is_some_and(|entry| entry.expected_command.is_none_or(|c| c == env.command_id));
            if matches_pending {
                if let Some(entry) = self.pending.remove(&rid) {
                    let _ = entry.reply.send(Ok(env));
                }
                return;
            }
            trace!(
                request_id = rid,
                command_id = env.command_id,
                "unmatched solicited reply forwarded to broadcast buffer"
            );
        }
        self.push_broadcast(env);
    }

    /// Returns `true` if the actor should terminate (`Shutdown` or channel closed).
    async fn handle_command(&mut self, cmd: Option<SessionCommand>) -> bool {
        let Some(cmd) = cmd else {
            // All `HidSession` handles dropped; tear down cleanly.
            self.graceful_teardown(HidError::Shutdown).await;
            return true;
        };

        match cmd {
            SessionCommand::Connect { force_reset, reply } => {
                if !force_reset
                    && self.state == SessionState::Online
                    && self.connected_device.is_some()
                {
                    let probe_version = self.config.probe_version_on_connect.unwrap_or(matches!(
                        self.config.handshake,
                        HandshakeMode::CortexControl { .. }
                    ));
                    let probe_timeout = self
                        .config
                        .liveness_probe_timeout
                        .min(self.config.default_request_timeout.max(Duration::from_millis(50)));

                    if self.verify_online_liveness(probe_version, probe_timeout).await
                        && let Some(ref info) = self.connected_device
                    {
                        let _ = reply.send(Ok(info.clone()));
                        return false;
                    }

                    warn!(
                        "Online HID handle failed liveness probe on connect(); closing stale handle and re-opening"
                    );
                }

                let resetting_existing =
                    self.state != SessionState::Disconnected || self.io.is_open();
                if resetting_existing {
                    self.fail_all_pending(HidError::Disconnected);
                    self.reassembler.reset();
                    self.io.close();
                    self.connected_device = None;
                }

                self.set_state(SessionState::Connecting);
                match self.establish_connection().await {
                    Ok(info) => {
                        if resetting_existing {
                            self.reconnect_count = self.reconnect_count.saturating_add(1);
                        }
                        self.connected_device = Some(info.clone());
                        self.missed_heartbeats = 0;
                        self.reconnect_attempt = 0;
                        self.last_rx_at = Instant::now();
                        self.heartbeat = Self::make_heartbeat_interval(self.config.heartbeat_interval);
                        self.set_state(SessionState::Online);
                        let _ = reply.send(Ok(info));
                    }
                    Err(err) => {
                        self.io.close();
                        self.connected_device = None;
                        self.set_state(SessionState::Disconnected);
                        let _ = reply.send(Err(err));
                    }
                }
            }
            SessionCommand::ProbeLiveness { timeout, reply } => {
                let alive = self.verify_online_liveness(true, timeout).await;
                let _ = reply.send(Ok(alive));
            }
            SessionCommand::Disconnect { reply } => {
                self.graceful_teardown(HidError::Disconnected).await;
                let _ = reply.send(Ok(()));
            }
            SessionCommand::Shutdown { reply } => {
                self.graceful_teardown(HidError::Shutdown).await;
                let _ = reply.send(Ok(()));
                return true;
            }
            SessionCommand::SendWire {
                wire_message,
                reply,
            } => {
                if self.state != SessionState::Online {
                    let _ = reply.send(Err(HidError::InvalidState {
                        expected: "Online",
                        actual: self.state,
                    }));
                    return false;
                }
                match self.write_wire_message(&wire_message) {
                    Ok(()) => {
                        let _ = reply.send(Ok(()));
                    }
                    Err(err) => {
                        let _ = reply.send(Err(err.clone()));
                        self.enter_reconnecting(ReconnectReason::UsbWriteError, &err);
                    }
                }
            }
            SessionCommand::RequestWire {
                request_id,
                expected_command,
                wire_message,
                timeout,
                reply,
            } => {
                self.sweep_expired_pending();
                if self.state != SessionState::Online {
                    let _ = reply.send(Err(HidError::InvalidState {
                        expected: "Online",
                        actual: self.state,
                    }));
                    return false;
                }
                if self.pending.len() >= self.config.max_pending {
                    let _ = reply.send(Err(HidError::TooManyPendingRequests {
                        max_pending: self.config.max_pending,
                    }));
                    return false;
                }
                match self.write_wire_message(&wire_message) {
                    Ok(()) => {
                        let timeout_ms = timeout.as_millis().min(u128::from(u64::MAX)) as u64;
                        self.pending.insert(
                            request_id,
                            PendingEntry {
                                expected_command,
                                deadline: Instant::now() + timeout,
                                timeout_ms,
                                reply,
                            },
                        );
                    }
                    Err(err) => {
                        let _ = reply.send(Err(err.clone()));
                        self.enter_reconnecting(ReconnectReason::UsbWriteError, &err);
                    }
                }
            }
            SessionCommand::RequestTimedOut {
                request_id,
                timeout_ms,
                ack,
            } => {
                self.handle_caller_request_timeout(request_id, timeout_ms);
                let _ = ack.send(());
            }
            SessionCommand::CancelPending { request_id } => {
                self.pending.remove(&request_id);
            }
            SessionCommand::DrainBroadcasts {
                command_filter,
                reply,
            } => {
                let drained = match command_filter {
                    None => self.broadcast_ring.drain(..).collect(),
                    Some(want) => {
                        let mut matched = Vec::new();
                        let mut keep = VecDeque::with_capacity(self.broadcast_ring.len());
                        while let Some(item) = self.broadcast_ring.pop_front() {
                            if item.command_id == want {
                                matched.push(item);
                            } else {
                                keep.push_back(item);
                            }
                        }
                        self.broadcast_ring = keep;
                        matched
                    }
                };
                let _ = reply.send(drained);
            }
            SessionCommand::Stats { reply } => {
                let _ = reply.send(self.build_stats());
            }
        }
        false
    }

    async fn step_online_heartbeat(&mut self) {
        debug_assert_eq!(self.state, SessionState::Online);
        let ka = encode_keep_alive_message();
        match self.write_wire_message(&ka) {
            Ok(()) => {
                self.heartbeats_sent = self.heartbeats_sent.saturating_add(1);
                self.missed_heartbeats = 0;
                trace!(count = self.heartbeats_sent, "sent KeepAlive heartbeat");
            }
            Err(err) => {
                self.missed_heartbeats = self.missed_heartbeats.saturating_add(1);
                if self.missed_heartbeats >= self.config.max_missed_heartbeats.max(1) {
                    self.enter_reconnecting(ReconnectReason::MissedHeartbeat, &err);
                }
            }
        }
    }

    async fn step_reconnect_attempt(&mut self) {
        debug_assert_eq!(self.state, SessionState::Reconnecting);
        self.reconnect_attempt = self.reconnect_attempt.saturating_add(1);
        debug!(attempt = self.reconnect_attempt, "attempting USB-HID reconnect");

        match self.establish_connection().await {
            Ok(info) => {
                self.connected_device = Some(info);
                self.reconnect_count = self.reconnect_count.saturating_add(1);
                self.reconnect_attempt = 0;
                self.missed_heartbeats = 0;
                self.last_rx_at = Instant::now();
                self.heartbeat = Self::make_heartbeat_interval(self.config.heartbeat_interval);
                self.set_state(SessionState::Online);
            }
            Err(err) => {
                self.io.close();
                self.connected_device = None;
                if let Some(max_attempts) = self.config.max_reconnect_attempts
                    && self.reconnect_attempt >= max_attempts
                {
                    warn!(
                        attempts = self.reconnect_attempt,
                        error = %err,
                        "exhausted max reconnect attempts; transitioning to Disconnected"
                    );
                    self.set_state(SessionState::Disconnected);
                } else {
                    let backoff = self.compute_reconnect_backoff(self.reconnect_attempt);
                    self.reconnect_deadline = Instant::now() + backoff;
                }
            }
        }
    }

    async fn run(&mut self) {
        loop {
            match self.state {
                SessionState::Disconnected | SessionState::Connecting => {
                    let cmd = self.cmd_rx.recv().await;
                    if self.handle_command(cmd).await {
                        break;
                    }
                }
                SessionState::Online => {
                    let pending_dl = self.earliest_pending_deadline();
                    let watchdog_dl = self.inbound_watchdog_deadline();
                    let owns = self.config.owns_session;
                    let poll_interval = self.config.rx_poll_interval;

                    enum OnlineWake {
                        Command(Option<SessionCommand>),
                        Heartbeat,
                        PendingExpired,
                        InboundWatchdog(Duration),
                        Rx(HidResult<Vec<(u8, Vec<u8>)>>),
                    }

                    let wake = {
                        let rx_fut = self.io.recv_reports(poll_interval);
                        tokio::select! {
                            biased;
                            cmd = self.cmd_rx.recv() => OnlineWake::Command(cmd),
                            _ = self.heartbeat.tick(), if owns => OnlineWake::Heartbeat,
                            _ = async {
                                match pending_dl {
                                    Some(dl) => sleep_until(dl).await,
                                    None => std::future::pending::<()>().await,
                                }
                            }, if pending_dl.is_some() => OnlineWake::PendingExpired,
                            _ = async {
                                match watchdog_dl {
                                    Some(dl) => sleep_until(dl).await,
                                    None => std::future::pending::<()>().await,
                                }
                            }, if watchdog_dl.is_some() => {
                                OnlineWake::InboundWatchdog(
                                    self.config.inbound_watchdog_timeout.unwrap_or_default()
                                )
                            }
                            res = rx_fut => OnlineWake::Rx(res),
                        }
                    };

                    match wake {
                        OnlineWake::Command(cmd) => {
                            if self.handle_command(cmd).await {
                                break;
                            }
                        }
                        OnlineWake::Heartbeat => {
                            self.step_online_heartbeat().await;
                        }
                        OnlineWake::PendingExpired => {
                            self.sweep_expired_pending();
                        }
                        OnlineWake::InboundWatchdog(win) => {
                            let err = HidError::Timeout {
                                request_id: None,
                                timeout_ms: win.as_millis() as u64,
                            };
                            self.enter_reconnecting(ReconnectReason::MissedHeartbeat, &err);
                        }
                        OnlineWake::Rx(Ok(reports)) => {
                            self.process_inbound_reports(reports);
                        }
                        OnlineWake::Rx(Err(err)) => {
                            self.enter_reconnecting(ReconnectReason::UsbReadError, &err);
                        }
                    }
                }
                SessionState::Reconnecting => {
                    let deadline = self.reconnect_deadline;
                    tokio::select! {
                        biased;
                        cmd = self.cmd_rx.recv() => {
                            if self.handle_command(cmd).await {
                                break;
                            }
                        }
                        _ = sleep_until(deadline) => {
                            self.step_reconnect_attempt().await;
                        }
                    }
                }
            }
        }
    }
}
