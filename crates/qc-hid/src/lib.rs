//! Resilient USB-HID transport and supervised session state machine for Neural DSP Quad Cortex.
//!
//! # Architecture
//! - [`transport`]: Defines [`HidIo`], the bounded [`RxRingBuffer`] (`RX_CAP = 512`, evicting oldest
//!   reports in `O(1)` so idle telemetry streaming never leaks memory), deterministic [`MockHidIo`],
//!   and macOS IOKit [`MacHidIo`].
//! - [`framing`]: 128-byte HID chunking, bounded multi-report [`BoundedReassembler`], 8-byte trailer
//!   encoding/decoding, and protobuf `request_id` correlation helpers.
//! - [`session`]: Supervised Tokio connection state machine (`Disconnected -> Connecting -> Online -> Reconnecting`)
//!   with `Online`-only `KeepAlive` heartbeats (`200ms`), `MAX_PENDING`-bounded RPC correlation,
//!   bounded timeouts, automatic reconnect with backoff, and idempotent `shutdown()`.

// Link sibling `qc-proto` crate cleanly regardless of parallel build order.
use qc_proto as _;

pub mod error;
pub mod framing;
pub mod session;
pub mod transport;

pub use error::{HidError, HidResult, SessionState};
pub use framing::{
    ACTION_CREATE, ACTION_DELETE, ACTION_READ, ACTION_UPDATE, BoundedReassembler, CHUNK_MAX,
    CMD_CONNECTION, CMD_CPU_LOAD, CMD_GENERAL_SETTINGS, CMD_GLOBAL_EQ, CMD_GLOBAL_TEMPO, CMD_GRID,
    CMD_IO_SETTINGS, CMD_KEEP_ALIVE, CMD_MASTER_VOLUME, CMD_MODE, CMD_MODEL_REPO,
    CMD_MODULE_STATS, CMD_PRESET_DIRTY, CMD_RECALL_PRESET, CMD_RESET_COMMS_BUFFERS, CMD_SCENE,
    CMD_SETLIST_POSITION, CMD_UNDO_REDO, CMD_VERSION, DEFAULT_MAX_MESSAGE_BYTES, DefaultWireCodec,
    FLAG_FIRST, FLAG_LAST, FLAG_MIDDLE, FLAG_SINGLE, RAW_REPORT_LEN, REPORT_HOST_TO_QC,
    REPORT_QC_TO_HOST, REPORT_SIZE, TRAILER_LEN, WireCodec, WireEnvelope, decode_wire_trailer,
    encode_connection_message, encode_keep_alive_message, encode_keep_alive_payload,
    encode_reset_comms_buffers_message, encode_state_read_message, encode_version_announce_message,
    encode_version_read_message, encode_wire_message, extract_action, extract_request_id,
    extract_version_firmware, message_to_reports, request_id_field_number, with_request_id,
};
pub use session::{
    DEFAULT_BROADCAST_CAP, DEFAULT_HEARTBEAT_INTERVAL, DEFAULT_REQUEST_ID_BASE,
    DEFAULT_REQUEST_TIMEOUT, DEFAULT_SESSION_ID, HandshakeMode, HidSession, MAX_PENDING,
    ReconnectReason, STATE_HISTORY_CAP, SessionConfig, SessionEvent, SessionStats,
};
pub use transport::{
    BENIGN_MACOS_WRITE_CODE, BoxFuture, ConnectedDeviceInfo, DEFAULT_QC_PIDS, DEFAULT_QC_VIDS,
    HidIo, HidReport, MockHidIo, NEURAL_DSP_VID, QC_PID_QUAD_CORTEX, QC_PID_QUAD_CORTEX_MINI,
    QC_VID, RX_CAP, RxRingBuffer, device_model_name, probe_device,
};

#[cfg(target_os = "macos")]
pub use transport::{MacHidConfig, MacHidIo};

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Arc;
    use std::sync::Mutex as StdMutex;
    use std::time::Duration;

    fn fast_test_config() -> SessionConfig {
        SessionConfig {
            handshake: HandshakeMode::None,
            heartbeat_interval: Duration::from_millis(40),
            rx_poll_interval: Duration::from_millis(10),
            reconnect_initial_backoff: Duration::from_millis(25),
            reconnect_max_backoff: Duration::from_millis(100),
            max_reconnect_attempts: Some(4),
            disconnect_drain_delay: Duration::ZERO,
            default_request_timeout: Duration::from_millis(250),
            ..SessionConfig::default()
        }
    }

    #[test]
    fn rx_ring_buffer_evicts_oldest_across_100k_reports() {
        let mut ring = RxRingBuffer::new();
        assert_eq!(ring.capacity(), RX_CAP);
        assert_eq!(RX_CAP, 512);

        for i in 0u32..100_000 {
            let evicted = ring.push(REPORT_QC_TO_HOST, i.to_le_bytes().to_vec());
            assert!(ring.len() <= RX_CAP, "ring len {} exceeded RX_CAP", ring.len());
            if (i as usize) < RX_CAP {
                assert!(!evicted);
            } else {
                assert!(evicted);
            }
        }

        assert_eq!(ring.len(), RX_CAP);
        assert_eq!(ring.dropped_count(), (100_000 - RX_CAP) as u64);

        let remaining = ring.drain_all();
        assert_eq!(remaining.len(), RX_CAP);
        let first_val = u32::from_le_bytes(remaining[0].1.as_slice().try_into().unwrap());
        let last_val =
            u32::from_le_bytes(remaining[RX_CAP - 1].1.as_slice().try_into().unwrap());
        assert_eq!(first_val, (100_000 - RX_CAP) as u32);
        assert_eq!(last_val, 99_999);
        assert!(ring.is_empty());
    }

    #[test]
    fn mock_hid_io_idle_streaming_100k_reports_stays_bounded() {
        let io = MockHidIo::new();
        io.open().expect("mock open");

        for i in 0u32..100_000 {
            let mut rpt = vec![0u8; RAW_REPORT_LEN];
            rpt[0] = REPORT_QC_TO_HOST;
            rpt[1..5].copy_from_slice(&i.to_le_bytes());
            io.push_rx_report(REPORT_QC_TO_HOST, rpt);
            assert!(io.rx_len() <= RX_CAP);
        }

        assert_eq!(io.rx_len(), RX_CAP);
        assert_eq!(io.rx_dropped(), (100_000 - RX_CAP) as u64);

        let drained = io.drain_reports().expect("drain");
        assert_eq!(drained.len(), RX_CAP);
        assert_eq!(io.rx_len(), 0);
    }

    #[test]
    fn bounded_reassembler_multi_chunk_and_cap_enforcement() {
        let mut reasm = BoundedReassembler::new(512);

        // Multi-chunk round-trip (350 bytes -> 3 reports: FIRST, MIDDLE, LAST)
        let original_payload: Vec<u8> = (0..340).map(|i| (i % 251) as u8).collect();
        let wire = encode_wire_message(CMD_RECALL_PRESET, &original_payload, 0xABCD);
        let reports = message_to_reports(&wire, REPORT_QC_TO_HOST);
        assert_eq!(reports.len(), 3);

        // Orphan MIDDLE chunk before FIRST is ignored safely
        let mut orphan = reports[1].clone();
        orphan[2] = FLAG_MIDDLE;
        assert_eq!(reasm.feed_report(REPORT_QC_TO_HOST, &orphan).unwrap(), None);
        assert_eq!(reasm.buffered_bytes(), 0);

        assert_eq!(
            reasm.feed_report(REPORT_QC_TO_HOST, &reports[0]).unwrap(),
            None
        );
        assert_eq!(
            reasm.feed_report(REPORT_QC_TO_HOST, &reports[1]).unwrap(),
            None
        );
        let assembled = reasm
            .feed_report(REPORT_QC_TO_HOST, &reports[2])
            .unwrap()
            .expect("complete message on FLAG_LAST");
        assert_eq!(assembled, wire);

        // Oversized unterminated multi-chunk stream is rejected and buffer cleared
        let mut first = vec![0u8; RAW_REPORT_LEN];
        first[0] = REPORT_QC_TO_HOST;
        first[1] = CHUNK_MAX as u8;
        first[2] = FLAG_FIRST;
        reasm.feed_report(REPORT_QC_TO_HOST, &first).unwrap();

        let mut mid = vec![0u8; RAW_REPORT_LEN];
        mid[0] = REPORT_QC_TO_HOST;
        mid[1] = CHUNK_MAX as u8;
        mid[2] = FLAG_MIDDLE;

        let mut hit_cap = false;
        for _ in 0..10 {
            match reasm.feed_report(REPORT_QC_TO_HOST, &mid) {
                Ok(_) => {}
                Err(HidError::FrameTooLarge { max_bytes: 512 }) => {
                    hit_cap = true;
                    break;
                }
                Err(other) => panic!("unexpected error: {other}"),
            }
        }
        assert!(hit_cap, "expected FrameTooLarge error");
        assert_eq!(reasm.buffered_bytes(), 0);
    }

    #[tokio::test]
    async fn heartbeat_only_runs_while_online_and_stops_on_disconnect() {
        let io = Arc::new(MockHidIo::new());
        let cfg = fast_test_config();
        let session = HidSession::new(io.clone(), cfg);

        assert_eq!(session.state(), SessionState::Disconnected);
        tokio::time::sleep(Duration::from_millis(90)).await;
        assert_eq!(
            io.tx_report_count(),
            0,
            "heartbeat must NEVER send while Disconnected"
        );

        session.connect().await.expect("connect");
        assert_eq!(session.state(), SessionState::Online);

        tokio::time::sleep(Duration::from_millis(105)).await;
        let stats_online = session.stats().await.unwrap();
        assert!(
            stats_online.heartbeats_sent >= 2,
            "expected periodic KeepAlive while Online, got {}",
            stats_online.heartbeats_sent
        );

        // Verify outbound wire messages while Online are KeepAlive (cmd = 32)
        let sent_online = io.take_tx_reports();
        assert!(!sent_online.is_empty());
        let mut reasm = BoundedReassembler::default();
        for (rid, rpt) in sent_online {
            assert_eq!(rid, REPORT_HOST_TO_QC);
            if let Some(raw) = reasm.feed(&rpt, true).unwrap() {
                let (cmd, payload, _) = decode_wire_trailer(&raw).unwrap();
                assert_eq!(cmd, CMD_KEEP_ALIVE);
                assert_eq!(payload, &encode_keep_alive_payload());
            }
        }

        // Disconnect cleanly: sends Connection(false) once and stops all heartbeats
        session.disconnect().await.expect("disconnect");
        assert_eq!(session.state(), SessionState::Disconnected);
        let _ = io.take_tx_reports();

        tokio::time::sleep(Duration::from_millis(100)).await;
        assert_eq!(
            io.tx_report_count(),
            0,
            "no KeepAlive reports may be sent after disconnect"
        );

        session.shutdown().await.expect("shutdown");
    }

    #[tokio::test]
    async fn request_correlation_no_phantom_success_and_out_of_order_replies() {
        let io = Arc::new(MockHidIo::new());

        // Auto-responder inspects outbound Scene / Mode requests and answers out-of-order,
        // interspersed with unsolicited GlobalTempo (request_id=0) and wrong-request_id decoys.
        let out_reasm = Arc::new(StdMutex::new(BoundedReassembler::default()));
        let captured_reqs: Arc<StdMutex<Vec<(u16, u64)>>> = Arc::new(StdMutex::new(Vec::new()));
        let captured_clone = Arc::clone(&captured_reqs);
        let out_reasm_clone = Arc::clone(&out_reasm);

        io.set_on_write(Some(move |mock: &MockHidIo, _rid: u8, rpt: &[u8]| {
            let mut r = out_reasm_clone.lock().unwrap();
            if let Ok(Some(raw)) = r.feed(rpt, true)
                && let Ok((cmd, payload, _)) = decode_wire_trailer(&raw)
                && cmd != CMD_KEEP_ALIVE
                && cmd != CMD_CONNECTION
                && let Some(req_id) = extract_request_id(cmd, payload)
            {
                // Push an unsolicited telemetry broadcast (request_id = 0)
                let tempo_bcast = encode_wire_message(CMD_GLOBAL_TEMPO, &[0x08, 0x01], 0);
                mock.push_rx_wire_message(&tempo_bcast);

                // Push a decoy reply for the SAME command with a DIFFERENT request_id
                let mut decoy_payload = with_request_id(cmd, &[0x08, 0x01, 0x18, 0x07], req_id + 999);
                decoy_payload.push(0x00); // ensure non-empty
                let _ = decoy_payload.pop();
                let decoy_wire = encode_wire_message(cmd, &decoy_payload, 0);
                mock.push_rx_wire_message(&decoy_wire);

                let mut reqs = captured_clone.lock().unwrap();
                reqs.push((cmd, req_id));
                // Once two RPCs are in flight, reply in REVERSE order!
                if reqs.len() == 2 {
                    for &(c, id) in reqs.iter().rev() {
                        // Encode marker value = (id & 0x7f) in field 3
                        let marker = (id & 0x7f) as u8;
                        let body = with_request_id(c, &[0x08, 0x01, 0x18, marker], id);
                        let reply = encode_wire_message(c, &body, 0);
                        mock.push_rx_wire_message(&reply);
                    }
                }
            }
        }));

        let session = HidSession::new(io.clone(), fast_test_config());
        session.connect().await.expect("connect");

        let s1 = session.clone();
        let s2 = session.clone();
        let id1 = session.next_request_id();
        let id2 = session.next_request_id();

        let (res1, res2) = tokio::join!(
            s1.request_with_id(
                CMD_SCENE,
                id1,
                Some(CMD_SCENE),
                &[0x08, ACTION_READ as u8],
                Duration::from_millis(500),
            ),
            s2.request_with_id(
                CMD_MODE,
                id2,
                Some(CMD_MODE),
                &[0x08, ACTION_READ as u8],
                Duration::from_millis(500),
            )
        );

        let env1 = res1.expect("scene reply");
        let env2 = res2.expect("mode reply");

        assert_eq!(env1.command_id, CMD_SCENE);
        assert_eq!(env1.request_id, Some(id1));
        assert!(env1.payload.contains(&((id1 & 0x7f) as u8)));

        assert_eq!(env2.command_id, CMD_MODE);
        assert_eq!(env2.request_id, Some(id2));
        assert!(env2.payload.contains(&((id2 & 0x7f) as u8)));

        // Unsolicited GlobalTempo + unmatched decoys landed in the bounded broadcast buffer
        let bcasts = session.drain_broadcasts(Some(CMD_GLOBAL_TEMPO)).await.unwrap();
        assert!(!bcasts.is_empty());

        session.shutdown().await.expect("shutdown");
    }

    #[tokio::test]
    async fn request_timeout_and_max_pending_bound() {
        let io = Arc::new(MockHidIo::new());
        let mut cfg = fast_test_config();
        cfg.max_pending = 2;
        let session = HidSession::new(io, cfg);
        session.connect().await.expect("connect");

        // Launch 2 unanswered requests to fill MAX_PENDING = 2
        let s_a = session.clone();
        let f_a = tokio::spawn(async move {
            s_a.request(CMD_SCENE, &[0x08, 0x03], Duration::from_millis(120))
                .await
        });
        let s_b = session.clone();
        let f_b = tokio::spawn(async move {
            s_b.request(CMD_MODE, &[0x08, 0x03], Duration::from_millis(120))
                .await
        });

        // Give both tasks a moment to register in `pending`
        tokio::time::sleep(Duration::from_millis(20)).await;
        let st = session.stats().await.unwrap();
        assert_eq!(st.pending_requests, 2);

        // 3rd concurrent request must immediately fail with TooManyPendingRequests
        let third = session
            .request(CMD_MASTER_VOLUME, &[0x08, 0x03], Duration::from_millis(120))
            .await;
        assert_eq!(
            third,
            Err(HidError::TooManyPendingRequests { max_pending: 2 })
        );

        // Both unanswered requests must time out cleanly and free `pending`
        let r_a = f_a.await.unwrap();
        let r_b = f_b.await.unwrap();
        assert!(matches!(r_a, Err(HidError::Timeout { request_id: Some(_), .. })));
        assert!(matches!(r_b, Err(HidError::Timeout { request_id: Some(_), .. })));

        let st_after = session.stats().await.unwrap();
        assert_eq!(st_after.pending_requests, 0);

        session.shutdown().await.expect("shutdown");
    }

    #[tokio::test]
    async fn automatic_reconnect_on_usb_error_and_state_transitions() {
        let io = Arc::new(MockHidIo::new());
        let cfg = fast_test_config();
        let session = HidSession::new(io.clone(), cfg);
        let mut events = session.subscribe_events();

        session.connect().await.expect("initial connect");
        assert_eq!(session.state(), SessionState::Online);

        // Simulate a transient USB disconnect + 1 failed reopen before recovery succeeds
        io.fail_next_opens(
            1,
            HidError::DeviceNotFound {
                vids: vec![QC_VID],
                pids: vec![QC_PID_QUAD_CORTEX],
                detail: "cable replugging".into(),
            },
        );
        io.fail_next_writes(
            1,
            HidError::IoKit {
                op: "IOHIDDeviceSetReport",
                code: -536870211, // kIOReturnNotAttached
            },
        );

        // Next KeepAlive or send hits the USB write error -> Online -> Reconnecting -> Online
        session
            .wait_for_state(SessionState::Reconnecting, Duration::from_millis(300))
            .await
            .expect("entered Reconnecting");

        session
            .wait_for_state(SessionState::Online, Duration::from_millis(500))
            .await
            .expect("recovered back to Online");

        let stats = session.stats().await.unwrap();
        assert_eq!(stats.reconnect_count, 1);
        assert!(
            stats.state_history.windows(4).any(|w| {
                w == [
                    SessionState::Disconnected,
                    SessionState::Connecting,
                    SessionState::Online,
                    SessionState::Reconnecting,
                ]
            }),
            "unexpected state history: {:?}",
            stats.state_history
        );
        assert_eq!(stats.state_history.last(), Some(&SessionState::Online));

        // Drain lifecycle events and verify StateChanged events were published
        let mut saw_reconnecting_event = false;
        while let Ok(ev) = events.try_recv() {
            if ev
                == (SessionEvent::StateChanged {
                    from: SessionState::Online,
                    to: SessionState::Reconnecting,
                })
            {
                saw_reconnecting_event = true;
            }
        }
        assert!(saw_reconnecting_event);

        session.shutdown().await.expect("shutdown");
        assert_eq!(session.state(), SessionState::Disconnected);
    }

    #[tokio::test]
    async fn automatic_reconnect_on_missed_inbound_heartbeat_and_exhaustion() {
        let io = Arc::new(MockHidIo::new());
        let mut cfg = fast_test_config();
        cfg.inbound_watchdog_timeout = Some(Duration::from_millis(60));
        cfg.max_reconnect_attempts = Some(2);
        cfg.reconnect_initial_backoff = Duration::from_millis(20);

        let session = HidSession::new(io.clone(), cfg);
        session.connect().await.expect("connect");

        // Make device stay unplugged so reconnect attempts exhaust `max_reconnect_attempts = 2`
        io.set_open_error(Some(HidError::Disconnected));

        // Quiet wire triggers inbound missed-heartbeat watchdog -> Reconnecting -> Disconnected
        session
            .wait_for_state(SessionState::Reconnecting, Duration::from_millis(300))
            .await
            .expect("watchdog triggered Reconnecting");

        session
            .wait_for_state(SessionState::Disconnected, Duration::from_millis(500))
            .await
            .expect("exhausted retries transitioned to Disconnected");

        session.shutdown().await.expect("shutdown");
    }

    #[tokio::test]
    async fn cortex_control_handshake_detects_firmware_and_clean_shutdown_ends_session() {
        let io = Arc::new(MockHidIo::new());
        let out_reasm = Arc::new(StdMutex::new(BoundedReassembler::default()));
        let out_reasm_clone = Arc::clone(&out_reasm);

        // Answer Version READ (cmd = 10, action = READ) with zenos_git_hash = "4.1.0"
        io.set_on_write(Some(move |mock: &MockHidIo, _rid: u8, rpt: &[u8]| {
            let mut r = out_reasm_clone.lock().unwrap();
            if let Ok(Some(raw)) = r.feed(rpt, true)
                && let Ok((cmd, payload, _)) = decode_wire_trailer(&raw)
                && cmd == CMD_VERSION
                && extract_action(cmd, payload) == Some(ACTION_READ)
            {
                // VersionMessage: action=UPDATE(1), zenos_git_hash(field 4)="4.1.0"
                let mut v_reply = vec![0x08, 0x01];
                framing::encode_bytes_field(&mut v_reply, 4, b"4.1.0");
                let wire = encode_wire_message(CMD_VERSION, &v_reply, 0);
                mock.push_rx_wire_message(&wire);
            }
        }));

        let mut cfg = fast_test_config();
        cfg.handshake = HandshakeMode::CortexControl {
            subscribe_live_state: false,
        };
        cfg.handshake_version_timeout = Duration::from_millis(100);

        let session = HidSession::new(io.clone(), cfg);
        session.connect().await.expect("connect with CortexControl handshake");

        let stats = session.stats().await.unwrap();
        assert_eq!(stats.firmware_version.as_deref(), Some("4.1.0"));

        // Clear TX log before shutdown so we inspect exact shutdown frames
        let _ = io.take_tx_reports();
        let closes_before = io.close_count();

        session.shutdown().await.expect("first shutdown");
        // Calling shutdown() a second time is completely idempotent
        session.shutdown().await.expect("second idempotent shutdown");

        assert!(!io.is_open());
        assert!(io.close_count() > closes_before);

        // Verify Connection { connected: false } (cmd = 49, empty payload) was sent on owned shutdown
        let shutdown_tx = io.take_tx_reports();
        let mut check_reasm = BoundedReassembler::default();
        let mut saw_disconnect_frame = false;
        for (_, rpt) in shutdown_tx {
            if let Some(raw) = check_reasm.feed(&rpt, true).unwrap() {
                let (cmd, payload, _) = decode_wire_trailer(&raw).unwrap();
                if cmd == CMD_CONNECTION && payload.is_empty() {
                    saw_disconnect_frame = true;
                }
            }
        }
        assert!(
            saw_disconnect_frame,
            "shutdown() must send Connection(connected=false) when session is owned"
        );
    }

    #[tokio::test]
    async fn gzipped_multi_chunk_reply_correlates_by_request_id() {
        let io = Arc::new(MockHidIo::new());
        let out_reasm = Arc::new(StdMutex::new(BoundedReassembler::default()));
        let out_reasm_clone = Arc::clone(&out_reasm);

        io.set_on_write(Some(move |mock: &MockHidIo, _rid: u8, rpt: &[u8]| {
            let mut r = out_reasm_clone.lock().unwrap();
            if let Ok(Some(raw)) = r.feed(rpt, true)
                && let Ok((cmd, payload, _)) = decode_wire_trailer(&raw)
                && cmd == CMD_RECALL_PRESET
                && let Some(req_id) = extract_request_id(cmd, payload)
            {
                // Construct a large RecallPreset reply payload with matching request_id,
                // then gzip-compress it before the 8-byte trailer just like real QC hardware.
                let mut inner = vec![0x08, ACTION_UPDATE as u8];
                framing::encode_varint_field(&mut inner, 2, req_id);
                let dummy_preset = vec![0x42u8; 600];
                framing::encode_bytes_field(&mut inner, 3, &dummy_preset);
                let compressed = qc_proto::gzip_bytes(&inner);
                assert!(compressed.starts_with(&qc_proto::GZIP_MAGIC));
                let wire = encode_wire_message(CMD_RECALL_PRESET, &compressed, 0x1234);
                mock.push_rx_wire_message(&wire);
            }
        }));

        let session = HidSession::new(io, fast_test_config());
        session.connect().await.expect("connect");

        let env = session
            .request(
                CMD_RECALL_PRESET,
                &[0x08, ACTION_READ as u8],
                Duration::from_millis(500),
            )
            .await
            .expect("gzipped RecallPreset reply correlated");

        assert_eq!(env.command_id, CMD_RECALL_PRESET);
        assert_eq!(env.payload_hash, 0x1234);
        assert!(env.request_id.is_some());
        assert!(env.payload.len() > 600);

        session.shutdown().await.expect("shutdown");
    }

    #[tokio::test]
    async fn connect_on_wedged_online_handle_probes_liveness_and_reopens() {
        use std::sync::atomic::{AtomicBool, Ordering as AtomicOrdering};

        let io = Arc::new(MockHidIo::new());
        let wedged_first_handle = Arc::new(AtomicBool::new(false));
        let wedged_flag = Arc::clone(&wedged_first_handle);
        let out_reasm = Arc::new(StdMutex::new(BoundedReassembler::default()));
        let out_reasm_clone = Arc::clone(&out_reasm);

        io.set_on_write(Some(move |mock: &MockHidIo, _rid: u8, rpt: &[u8]| {
            let mut r = out_reasm_clone.lock().unwrap();
            if let Ok(Some(raw)) = r.feed(rpt, true)
                && let Ok((cmd, payload, _)) = decode_wire_trailer(&raw)
            {
                // Simulate a wedged first handle (open_count == 1 while wedged_flag is true):
                // writes succeed (like macOS benign 0xe0005000), yet zero input reports come back
                // until the handle is closed and reopened (open_count >= 2).
                if wedged_flag.load(AtomicOrdering::Acquire) && mock.open_count() < 2 {
                    return;
                }
                if cmd == CMD_VERSION && extract_action(cmd, payload) == Some(ACTION_READ) {
                    let req_id = extract_request_id(cmd, payload).unwrap_or(0);
                    let mut v_reply = with_request_id(CMD_VERSION, &[0x08, 0x01], req_id);
                    framing::encode_bytes_field(&mut v_reply, 4, b"4.1.1");
                    let wire = encode_wire_message(CMD_VERSION, &v_reply, 0);
                    mock.push_rx_wire_message(&wire);
                } else if cmd == CMD_SCENE && extract_action(cmd, payload) == Some(ACTION_READ) {
                    let req_id = extract_request_id(cmd, payload).unwrap_or(0);
                    let body = with_request_id(CMD_SCENE, &[0x08, 0x01, 0x18, 0x02], req_id);
                    mock.push_rx_wire_message(&encode_wire_message(CMD_SCENE, &body, 0));
                }
            }
        }));

        let mut cfg = fast_test_config();
        cfg.handshake = HandshakeMode::CortexControl {
            subscribe_live_state: false,
        };
        cfg.handshake_version_timeout = Duration::from_millis(50);
        cfg.liveness_probe_timeout = Duration::from_millis(60);

        let session = HidSession::new(io.clone(), cfg);
        session.connect().await.expect("initial connect");
        assert_eq!(io.open_count(), 1);

        // Calling connect() while healthy runs Version liveness probe and keeps open_count == 1
        session.connect().await.expect("healthy re-connect check");
        assert_eq!(io.open_count(), 1);

        // Now wedge handle #1 silently (writes still return Ok(()), replies stop arriving)
        wedged_first_handle.store(true, AtomicOrdering::Release);
        assert!(
            !session
                .probe_liveness(Duration::from_millis(50))
                .await
                .unwrap()
        );

        // Calling connect() on the wedged Online handle detects failure, closes & reopens handle #2!
        session
            .connect()
            .await
            .expect("connect() reset wedged handle");
        assert_eq!(io.open_count(), 2);
        assert_eq!(session.state(), SessionState::Online);

        // Subsequent RPCs succeed immediately on fresh handle #2
        let reply = session
            .request(
                CMD_SCENE,
                &[0x08, ACTION_READ as u8],
                Duration::from_millis(200),
            )
            .await
            .expect("Scene READ after wedged handle recovery");
        assert_eq!(reply.command_id, CMD_SCENE);

        session.shutdown().await.expect("shutdown");
    }

    #[tokio::test]
    async fn request_timeout_triggers_reconnecting_and_resets_wedged_handle() {
        let io = Arc::new(MockHidIo::new());
        let out_reasm = Arc::new(StdMutex::new(BoundedReassembler::default()));
        let out_reasm_clone = Arc::clone(&out_reasm);

        // Handle #1 (open_count == 1) silently drops Scene READs (wedged input callback),
        // while Handle #2 (open_count >= 2, after automatic reconnect) answers normally!
        io.set_on_write(Some(move |mock: &MockHidIo, _rid: u8, rpt: &[u8]| {
            let mut r = out_reasm_clone.lock().unwrap();
            if let Ok(Some(raw)) = r.feed(rpt, true)
                && let Ok((cmd, payload, _)) = decode_wire_trailer(&raw)
                && cmd == CMD_SCENE
                && mock.open_count() >= 2
                && let Some(req_id) = extract_request_id(cmd, payload)
            {
                let body = with_request_id(CMD_SCENE, &[0x08, 0x01, 0x18, 0x05], req_id);
                mock.push_rx_wire_message(&encode_wire_message(CMD_SCENE, &body, 0));
            }
        }));

        let session = HidSession::new(io.clone(), fast_test_config());
        session.connect().await.expect("initial connect");
        assert_eq!(io.open_count(), 1);

        // First request on wedged handle #1 times out AND triggers automatic handle reset!
        let first = session
            .request(
                CMD_SCENE,
                &[0x08, ACTION_READ as u8],
                Duration::from_millis(80),
            )
            .await;
        assert!(matches!(first, Err(HidError::Timeout { .. })));

        // Wait for Reconnecting -> Online to finish reopening handle #2
        session
            .wait_for_state(SessionState::Online, Duration::from_millis(500))
            .await
            .expect("recovered to Online after request timeout");
        assert!(io.open_count() >= 2, "expected handle reopen on timeout");

        // Next request succeeds cleanly instead of staying wedged!
        let second = session
            .request(
                CMD_SCENE,
                &[0x08, ACTION_READ as u8],
                Duration::from_millis(250),
            )
            .await
            .expect("second request succeeds on fresh handle");
        assert_eq!(second.command_id, CMD_SCENE);

        let stats = session.stats().await.unwrap();
        assert!(stats.reconnect_count >= 1);

        session.shutdown().await.expect("shutdown");
    }
}
