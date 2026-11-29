# TLA+ Formal Specifications for `cortex-mcp`

This directory contains formal **TLA+** specifications and **TLC** model-checking configurations verifying the memory-safety, connection-resilience, correlation, and preset-atomicity guarantees of `cortex-mcp`.

## Motivation

Communicating with a Neural DSP Quad Cortex over USB-HID (interface 5, 128-byte input/output reports) exposes two critical classes of reliability hazards:

1. **Unbounded Idle Telemetry & Session Faults (`HidSession.tla`):**
   Once a session handshake (`ResetCommsBuffers` → `Version` → `Connection` + 200 ms `KeepAlive` heartbeat) is active, the Quad Cortex continuously broadcasts unsolicited telemetry (such as ~4 Hz `IOMeter` frames with `request_id = 0`) even when the MCP client is completely idle. In the legacy Python implementation, an unbounded receive queue grew to **23 GB** during long idle sessions. At the same time, physical USB cable unplugs, IOKit seize errors, and late/out-of-order responses require strict correlation and bounded reconnection.
2. **Non-Transactional Wire Edits (`PresetEdit.tla`):**
   As documented in `../PROTOCOL.md` §§5–6, `Grid(1) UPDATE` commands mutate the Quad Cortex's live DSP `working_grid` in RAM one delta at a time, while `File(4) CREATE` (`save_preset`) commits `working_grid` to persistent flash storage (`<folder>/<name>.pb`). There is no native multi-operation transaction on the USB wire. Without pre-batch snapshotting, commit gating, and compensating rollback, a mid-batch error or USB disconnect leaves the rig in a torn state.

---

## Specifications

### 1. `HidSession.tla` & `HidSession.cfg`

Models the `qc-hid` supervised connection state machine (`Disconnected`, `Connecting`, `Online`, `Reconnecting`), the 200 ms `KeepAlive` heartbeat task, asynchronous USB unplug/replug faults, the bounded RX ring buffer (`VecDeque` capacity `RX_CAP`, evicting the oldest report via `Tail(rx)` when full), the bounded in-flight request correlation map (`MAX_PENDING`), and per-request discrete timeouts (`REQ_TIMEOUT`).

#### State Machine Overview

```
               StartConnect                  CompleteConnect (usb_plugged)
Disconnected ───────────────► Connecting ─────────────────────────────────► Online
     ▲                             │                                        │  ▲
     │                             │ CompleteConnect (~usb_plugged)         │  │
     │                             ▼                                        │  │ ReconnectAttempt
     │ ReconnectGiveUp       Reconnecting ◄─────────────────────────────────┘  │   (usb_plugged)
     └─────────────────────── (retries++)          TransportFault              │
       (retries = MAX_RETRIES)     │                                           │
                                   └───────────────────────────────────────────┘
```

#### Safety Invariants (`INVARIANTS`)

| Invariant | Guarantee |
|---|---|
| `TypeOK` | All 12 state variables remain within their finite domains, and `pending` matches `{r \in ReqIds : req_status[r] = "Pending"}`. |
| `BoundedRxBuffer` | `Len(rx) <= RX_CAP` holds in every reachable state—even under infinite unsolicited `IOMeter` (`req_id = 0`) telemetry floods while idle—proving the 23 GB Python memory leak is impossible. |
| `BoundedPending` | `Cardinality(pending) <= MAX_PENDING` bounds concurrent in-flight request state via backpressure. |
| `NoHeartbeatWhenDisconnected` | `KeepAlive` heartbeats are never armed (`~hb_active`) when `Disconnected` (and only armed/transmitted when `state = "Online"`). |
| `NoPhantomSuccess` | A request `r` transitions to `"Completed"` only if `r` was sent by the host, answered by the device, and matched by `DrainRx` against a `"Response"` frame carrying `req_id = r` (never telemetry `req_id = 0`, another request's ID, or after timing out). |

#### Liveness / Temporal Properties (`PROPERTIES`, under Weak Fairness)

| Property | Temporal Formula & Meaning |
|---|---|
| `RequestsEventuallyResolve` | `\A r \in ReqIds : (r \in pending) ~> (req_status[r] \in {"Completed", "TimedOut"})` — Every in-flight request eventually completes or times out, even if its response is evicted from a full RX buffer by heavy telemetry or lost to a USB disconnect. |
| `PendingAlwaysClears` | `\A r \in ReqIds : []<>(r \notin pending)` — No request remains stuck in `pending` forever. |
| `ReconnectingEventuallySettles` | `(state = "Reconnecting") ~> (state \in {"Online", "Disconnected"})` — Supervised reconnection never livelocks, even under adversarial USB unplug/replug flapping. |

#### Default `HidSession.cfg` Parameters & State Space

- `RX_CAP = 3`, `MAX_PENDING = 2`, `MAX_RETRIES = 2`, `REQ_TIMEOUT = 2`, `ReqIds = {1, 2}`
- Reachable states: **47,408** (235,456 transitions, 0 deadlocks).

---

### 2. `PresetEdit.tla` & `PresetEdit.cfg`

Models batched/atomic `qc_preset` edits (`batch` of length `1..MAX_BATCH_LEN`, with optional `save_mode` persistent commit) against Quad Cortex device state (`working_grid`, `saved_preset`, `preset_dirty`) and MCP host cache (`host_view`) across mid-batch NACK/timeout faults (`OpFault`, `CommitSaveFault`) and asynchronous USB disconnects.

#### Batch Transaction Lifecycle

1. **`BeginBatch`**: Captures `snapshot := working_grid` and `baseline_saved := saved_preset`; enters `Applying` at `cursor = 1`.
2. **`StepApply`**: Applies `batch[cursor]` to `working_grid` while keeping `host_view = snapshot` isolated. After `Len(batch)` deltas succeed, moves to `CommittingSave` (if `save_mode = TRUE`) or `Committed` (if live-only).
3. **`StepCommitSave`**: Issues `File(4) CREATE` only after all grid deltas succeeded, atomically updating `saved_preset := working_grid` and `host_view := working_grid`.
4. **`OpFault` / `CommitSaveFault` → `StepRollback`**: Any mid-batch failure aborts forward progress, restores `working_grid := snapshot`, and transitions to `Aborted`.
5. **USB Disconnect Quarantine (`RecoveryPending`)**: If USB drops during `Applying`, `CommittingSave`, or `RollingBack`, the transaction enters `RecoveryPending` (never prematurely claiming `Committed` or `Aborted`). Upon reconnect, the session automatically transitions `RecoveryPending -> RollingBack -> Aborted`, scrubbing any partial edits from `working_grid`.

#### Safety Invariants (`INVARIANTS`)

| Invariant | Guarantee |
|---|---|
| `TypeOK` | All 13 state variables remain well-typed, and active execution states (`Applying`, `CommittingSave`, `RollingBack`) require `conn = "Online"`. |
| `FlashPresetAtomic` | Persistent flash storage (`saved_preset`) is **never** partially written: it equals `baseline_saved` in every non-committed state, and equals `ApplyBatch(snapshot, batch)` on `Committed` iff `save_mode = TRUE`. |
| `NoTornCommit` | `tx_state = "Committed"` implies both `working_grid` and `host_view` equal the full batch result `ApplyBatch(snapshot, batch)`. |
| `RollbackConsistency` | `tx_state = "Aborted"` implies `working_grid = snapshot`, `host_view = snapshot`, and `saved_preset = baseline_saved`. |
| `UncommittedIsolation` | Uncommitted or partially-applied deltas never leak into `host_view`, and during `Applying`, `working_grid = ApplyPrefix(snapshot, batch, cursor - 1)`. |
| `SettledCoherence` | Whenever `tx_state \in {"Idle", "Committed", "Aborted"}`, `host_view = working_grid` and `preset_dirty <=> (working_grid /= saved_preset)`. |

#### Liveness / Temporal Properties (`PROPERTIES`, under Weak Fairness)

| Property | Temporal Formula & Meaning |
|---|---|
| `BatchEventuallySettles` | `(tx_state \in {"Applying", "CommittingSave", "RollingBack"}) ~> (tx_state \in {"Committed", "Aborted", "RecoveryPending"})` |
| `ReconnectingEventuallySettles` | `(conn = "Reconnecting") ~> (conn \in {"Online", "Disconnected"})` |
| `PluggedRecoveryCompletes` | `(<>[](usb_plugged)) => ((tx_state = "RecoveryPending") ~> (tx_state = "Aborted"))` — Once USB stays connected, any quarantined mid-disconnect batch automatically reconnects and finishes rolling back to `Aborted`. |

#### Default `PresetEdit.cfg` Parameters & State Space

- `Slots = {1, 2}`, `Values = {0, 1}`, `InitVal = 0`, `MAX_BATCH_LEN = 2`, `MAX_RETRIES = 2`
- Reachable states: **38,794** (159,354 transitions, 0 deadlocks).

---

## Running SANY and TLC

### Prerequisites

1. **Java Runtime (JDK 11+):**
   On macOS with Homebrew OpenJDK:
   ```sh
   export PATH="/opt/homebrew/opt/openjdk/bin:$PATH"
   java -version
   ```
2. **`tla2tools.jar` (TLA+ Toolbox / TLC v1.8+):**
   Download the latest standalone `tla2tools.jar` release into `tla/` (or any directory on your classpath):
   ```sh
   curl -L -o tla/tla2tools.jar \
     https://github.com/tlaplus/tlaplus/releases/latest/download/tla2tools.jar
   ```

### Parse Only (SANY Syntax & Semantic Analyzer)

From `/Users/avriy/Developer/cortex-mcp/tla`:

```sh
java -cp tla2tools.jar tla2sany.SANY HidSession.tla
java -cp tla2tools.jar tla2sany.SANY PresetEdit.tla
```

### Full Model Checking (Safety Invariants + Deadlock + Temporal Liveness)

From `/Users/avriy/Developer/cortex-mcp/tla`:

```sh
# Verify qc-hid session state machine, bounded RX ring buffer, correlation & liveness
java -XX:+UseParallelGC -cp tla2tools.jar tlc2.TLC -workers auto -config HidSession.cfg HidSession.tla

# Verify atomic qc_preset batching, flash atomicity & rollback consistency
java -XX:+UseParallelGC -cp tla2tools.jar tlc2.TLC -workers auto -config PresetEdit.cfg PresetEdit.tla
```

Both models complete full breadth-first state exploration and temporal tableau checking in a few seconds on modern hardware (`Model checking completed. No error has been found.`).

### Scaling Model Constants

To explore deeper buffers or larger preset batches (at the cost of larger state spaces), override constants in a copy of `.cfg`:

- **`HidSession.cfg`**: Increase `RX_CAP` (e.g. `4` or `5`), `MAX_PENDING` (`3`), or `ReqIds` (`{1, 2, 3}`) with `-lncheck final` or safety-only verification (`java -XX:+UseParallelGC -cp tla2tools.jar tlc2.TLC -workers auto -config HidSession.cfg HidSession.tla`).
- **`PresetEdit.cfg`**: Increase `Slots` (`{1, 2, 3}`), `Values` (`{0, 1, 2}`), or `MAX_BATCH_LEN` (`3`).
