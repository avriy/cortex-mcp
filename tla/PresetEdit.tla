------------------------------ MODULE PresetEdit ------------------------------
(***************************************************************************)
(* Formal TLA+ specification of batched/atomic qc_preset edits in          *)
(* cortex-mcp against Quad Cortex device state (PROTOCOL.md §§5-6).        *)
(*                                                                         *)
(* Protocol reality:                                                       *)
(*  - Quad Cortex Grid(1) UPDATE commands mutate the live working_grid     *)
(*    in device RAM one delta at a time (setting PresetDirty). There is    *)
(*    no native multi-block hardware transaction on the wire.              *)
(*  - Persistent flash storage (saved_preset) is committed separately via  *)
(*    File(4) CREATE (save_preset), which snapshots working_grid to disk.  *)
(*                                                                         *)
(* cortex-mcp Atomicity & Rollback Protocol:                               *)
(*  1. Capture pre-batch snapshot (and baseline_saved) before applying ops.*)
(*  2. Apply batch operations 1..Len(batch) sequentially while keeping     *)
(*     host_view isolated at snapshot until full commit.                   *)
(*  3. Only issue File(4) CREATE (if save_mode = TRUE) after ALL deltas    *)
(*     in batch have succeeded on working_grid.                            *)
(*  4. On partial failure (device NACK/timeout at op k) or save failure,   *)
(*     roll back working_grid to snapshot before transitioning to Aborted. *)
(*  5. On mid-batch USB disconnect, quarantine transaction in              *)
(*     RecoveryPending (never claiming Committed or Aborted early) and     *)
(*     automatically roll back working_grid to snapshot upon reconnect.    *)
(***************************************************************************)

EXTENDS Naturals, Sequences, FiniteSets

CONSTANTS
    Slots,          \* Finite set of grid coordinates / parameter slots (e.g., {1, 2})
    Values,         \* Finite set of slot state values (e.g., {0, 1})
    InitVal,        \* Initial clean preset value in Values (e.g., 0)
    MAX_BATCH_LEN,  \* Max delta operations per atomic qc_preset batch
    MAX_RETRIES     \* Max automatic reconnect attempts before Disconnected

ASSUME
    /\ IsFiniteSet(Slots)
    /\ Slots /= {}
    /\ IsFiniteSet(Values)
    /\ InitVal \in Values
    /\ MAX_BATCH_LEN \in Nat \ {0}
    /\ MAX_RETRIES \in Nat \ {0}

VARIABLES
    conn,           \* Transport state: "Online" | "Reconnecting" | "Disconnected"
    usb_plugged,    \* Physical USB cable presence (BOOLEAN)
    retries,        \* Reconnect attempt counter in 0..MAX_RETRIES
    working_grid,   \* Quad Cortex live DSP working buffer: [Slots -> Values]
    saved_preset,   \* Quad Cortex persistent flash preset: [Slots -> Values]
    preset_dirty,   \* Quad Cortex PresetDirty indicator (BOOLEAN)
    host_view,      \* cortex-mcp authoritative committed preset view: [Slots -> Values]
    tx_state,       \* Batch transaction state in TxStates
    batch,          \* Active sequence of EditOp deltas (<<>> when Idle)
    cursor,         \* Index of next op in batch to apply: 0..(MAX_BATCH_LEN + 1)
    save_mode,      \* TRUE if batch also commits via File(4) CREATE save_preset
    snapshot,       \* Pre-batch working_grid snapshot for exact rollback
    baseline_saved  \* Pre-batch saved_preset baseline for flash atomicity verification

vars ==
    << conn, usb_plugged, retries, working_grid, saved_preset, preset_dirty,
       host_view, tx_state, batch, cursor, save_mode, snapshot, baseline_saved >>

-----------------------------------------------------------------------------
(* Domains and Pure Grid Helper Operators *)

ConnStates == {"Online", "Reconnecting", "Disconnected"}

TxStates == {
    "Idle",
    "Applying",
    "CommittingSave",
    "RollingBack",
    "Committed",
    "Aborted",
    "RecoveryPending"
}

GridState == [Slots -> Values]
EditOp == [slot : Slots, val : Values]

\* Finite bounded sequence sets (avoids infinite Seq(EditOp) enumeration in TLC).
BoundedBatches == UNION { [1..n -> EditOp] : n \in 0..MAX_BATCH_LEN }
NonEmptyBatches == UNION { [1..n -> EditOp] : n \in 1..MAX_BATCH_LEN }

\* Pure functional application of the first k operations of ops onto grid g.
RECURSIVE ApplyPrefix(_, _, _)
ApplyPrefix(g, ops, k) ==
    IF k = 0
    THEN g
    ELSE LET prev == ApplyPrefix(g, ops, k - 1)
             op   == ops[k]
         IN  [prev EXCEPT ![op.slot] = op.val]

ApplyBatch(g, ops) == ApplyPrefix(g, ops, Len(ops))

InitGrid == [s \in Slots |-> InitVal]

-----------------------------------------------------------------------------
(* Initial State *)

Init ==
    /\ conn = "Online"
    /\ usb_plugged = TRUE
    /\ retries = 0
    /\ working_grid = InitGrid
    /\ saved_preset = InitGrid
    /\ preset_dirty = FALSE
    /\ host_view = InitGrid
    /\ tx_state = "Idle"
    /\ batch = <<>>
    /\ cursor = 0
    /\ save_mode = FALSE
    /\ snapshot = InitGrid
    /\ baseline_saved = InitGrid

-----------------------------------------------------------------------------
(* Atomic Preset Batch Transitions *)

\* Start a new atomic qc_preset batch edit (optionally with persistent save).
BeginBatch(b, do_save) ==
    /\ tx_state \in {"Idle", "Committed", "Aborted"}
    /\ conn = "Online"
    /\ usb_plugged = TRUE
    /\ tx_state' = "Applying"
    /\ batch' = b
    /\ cursor' = 1
    /\ save_mode' = do_save
    /\ snapshot' = working_grid
    /\ baseline_saved' = saved_preset
    /\ UNCHANGED << conn, usb_plugged, retries, working_grid,
                    saved_preset, preset_dirty, host_view >>

\* Attempt to send and apply batch[cursor] via Grid(1) UPDATE:
\* - If USB is attached, mutates working_grid; on final op transitions to
\*   CommittingSave (if save_mode) or Committed (if live-only).
\* - If USB was unplugged, enters Reconnecting + RecoveryPending without committing.
StepApply ==
    /\ tx_state = "Applying"
    /\ cursor >= 1
    /\ cursor <= Len(batch)
    /\ conn = "Online"
    /\ IF usb_plugged
       THEN LET op        == batch[cursor]
                next_grid == [working_grid EXCEPT ![op.slot] = op.val]
            IN  /\ working_grid' = next_grid
                /\ preset_dirty' = (next_grid /= saved_preset)
                /\ cursor' = cursor + 1
                /\ conn' = "Online"
                /\ retries' = 0
                /\ IF cursor < Len(batch)
                   THEN /\ tx_state' = "Applying"
                        /\ host_view' = host_view
                   ELSE IF save_mode
                        THEN /\ tx_state' = "CommittingSave"
                             /\ host_view' = host_view
                        ELSE /\ tx_state' = "Committed"
                             /\ host_view' = next_grid
       ELSE /\ conn' = "Reconnecting"
            /\ retries' = 0
            /\ tx_state' = "RecoveryPending"
            /\ UNCHANGED << working_grid, preset_dirty, cursor, host_view >>
    /\ UNCHANGED << usb_plugged, saved_preset, batch, save_mode,
                    snapshot, baseline_saved >>

\* Partial failure on batch[cursor] while Online (device NACK, echo mismatch, or timeout).
\* Immediately aborts forward progress and triggers compensating rollback.
OpFault ==
    /\ tx_state = "Applying"
    /\ cursor >= 1
    /\ cursor <= Len(batch)
    /\ conn = "Online"
    /\ tx_state' = "RollingBack"
    /\ UNCHANGED << conn, usb_plugged, retries, working_grid, saved_preset,
                    preset_dirty, host_view, batch, cursor, save_mode,
                    snapshot, baseline_saved >>

\* Commit live working_grid to flash via File(4) CREATE after all deltas succeeded.
StepCommitSave ==
    /\ tx_state = "CommittingSave"
    /\ conn = "Online"
    /\ IF usb_plugged
       THEN /\ saved_preset' = working_grid
            /\ preset_dirty' = FALSE
            /\ host_view' = working_grid
            /\ tx_state' = "Committed"
            /\ conn' = "Online"
            /\ retries' = 0
       ELSE /\ conn' = "Reconnecting"
            /\ retries' = 0
            /\ tx_state' = "RecoveryPending"
            /\ UNCHANGED << saved_preset, preset_dirty, host_view >>
    /\ UNCHANGED << usb_plugged, working_grid, batch, cursor,
                    save_mode, snapshot, baseline_saved >>

\* Failure of File(4) CREATE (e.g., read-only slot refusal or timeout):
\* Flash remains untouched; roll back working_grid so edit+save stays atomic.
CommitSaveFault ==
    /\ tx_state = "CommittingSave"
    /\ conn = "Online"
    /\ tx_state' = "RollingBack"
    /\ UNCHANGED << conn, usb_plugged, retries, working_grid, saved_preset,
                    preset_dirty, host_view, batch, cursor, save_mode,
                    snapshot, baseline_saved >>

\* Compensating rollback while Online: restores working_grid to pre-batch snapshot
\* (via SetlistPosition recall when snapshot = saved_preset, or compensating Grid deltas).
StepRollback ==
    /\ tx_state = "RollingBack"
    /\ conn = "Online"
    /\ IF usb_plugged
       THEN /\ working_grid' = snapshot
            /\ preset_dirty' = (snapshot /= saved_preset)
            /\ host_view' = snapshot
            /\ tx_state' = "Aborted"
            /\ conn' = "Online"
            /\ retries' = 0
       ELSE /\ conn' = "Reconnecting"
            /\ retries' = 0
            /\ tx_state' = "RecoveryPending"
            /\ UNCHANGED << working_grid, preset_dirty, host_view >>
    /\ UNCHANGED << usb_plugged, saved_preset, batch, cursor,
                    save_mode, snapshot, baseline_saved >>

-----------------------------------------------------------------------------
(* Transport Supervision and USB Fault Transitions *)

\* Asynchronous disconnect detection when USB cable is unplugged.
TransportDisconnect ==
    /\ conn = "Online"
    /\ usb_plugged = FALSE
    /\ conn' = "Reconnecting"
    /\ retries' = 0
    /\ tx_state' =
        IF tx_state \in {"Applying", "CommittingSave", "RollingBack"}
        THEN "RecoveryPending"
        ELSE tx_state
    /\ UNCHANGED << usb_plugged, working_grid, saved_preset, preset_dirty,
                    host_view, batch, cursor, save_mode, snapshot, baseline_saved >>

\* Supervised reconnect attempt; if RecoveryPending, resumes RollingBack upon Online.
ReconnectAttempt ==
    /\ conn = "Reconnecting"
    /\ retries < MAX_RETRIES
    /\ IF usb_plugged
       THEN /\ conn' = "Online"
            /\ retries' = 0
            /\ tx_state' =
                IF tx_state = "RecoveryPending" THEN "RollingBack" ELSE tx_state
       ELSE /\ conn' = "Reconnecting"
            /\ retries' = retries + 1
            /\ tx_state' = tx_state
    /\ UNCHANGED << usb_plugged, working_grid, saved_preset, preset_dirty,
                    host_view, batch, cursor, save_mode, snapshot, baseline_saved >>

\* Exhausted automatic retries: enters Disconnected while keeping RecoveryPending quarantined.
ReconnectGiveUp ==
    /\ conn = "Reconnecting"
    /\ retries = MAX_RETRIES
    /\ conn' = "Disconnected"
    /\ retries' = 0
    /\ UNCHANGED << usb_plugged, working_grid, saved_preset, preset_dirty,
                    host_view, tx_state, batch, cursor, save_mode,
                    snapshot, baseline_saved >>

\* Re-opening session once USB is plugged back in resumes pending rollback automatically.
ReopenWhenPlugged ==
    /\ conn = "Disconnected"
    /\ usb_plugged = TRUE
    /\ conn' = "Online"
    /\ retries' = 0
    /\ tx_state' =
        IF tx_state = "RecoveryPending" THEN "RollingBack" ELSE tx_state
    /\ UNCHANGED << usb_plugged, working_grid, saved_preset, preset_dirty,
                    host_view, batch, cursor, save_mode, snapshot, baseline_saved >>

UsbUnplug ==
    /\ usb_plugged = TRUE
    /\ usb_plugged' = FALSE
    /\ UNCHANGED << conn, retries, working_grid, saved_preset, preset_dirty,
                    host_view, tx_state, batch, cursor, save_mode,
                    snapshot, baseline_saved >>

UsbReplug ==
    /\ usb_plugged = FALSE
    /\ usb_plugged' = TRUE
    /\ UNCHANGED << conn, retries, working_grid, saved_preset, preset_dirty,
                    host_view, tx_state, batch, cursor, save_mode,
                    snapshot, baseline_saved >>

-----------------------------------------------------------------------------
(* Next-State Relation and Fairness Specification *)

Next ==
    \/ \E b \in NonEmptyBatches, do_save \in BOOLEAN : BeginBatch(b, do_save)
    \/ StepApply
    \/ OpFault
    \/ StepCommitSave
    \/ CommitSaveFault
    \/ StepRollback
    \/ TransportDisconnect
    \/ ReconnectAttempt
    \/ ReconnectGiveUp
    \/ ReopenWhenPlugged
    \/ UsbUnplug
    \/ UsbReplug

Fairness ==
    /\ WF_vars(StepApply)
    /\ WF_vars(StepCommitSave)
    /\ WF_vars(StepRollback)
    /\ WF_vars(ReconnectAttempt)
    /\ WF_vars(ReconnectGiveUp)
    /\ WF_vars(ReopenWhenPlugged)

Spec == Init /\ [][Next]_vars /\ Fairness

-----------------------------------------------------------------------------
(* Safety Invariants *)

TypeOK ==
    /\ conn \in ConnStates
    /\ usb_plugged \in BOOLEAN
    /\ retries \in 0..MAX_RETRIES
    /\ working_grid \in GridState
    /\ saved_preset \in GridState
    /\ preset_dirty \in BOOLEAN
    /\ host_view \in GridState
    /\ tx_state \in TxStates
    /\ batch \in BoundedBatches
    /\ cursor \in 0..(MAX_BATCH_LEN + 1)
    /\ save_mode \in BOOLEAN
    /\ snapshot \in GridState
    /\ baseline_saved \in GridState
    /\ (tx_state \in {"Applying", "CommittingSave", "RollingBack"} => conn = "Online")

\* Persistent flash preset is NEVER partially written (no torn saves on File(4) CREATE).
FlashPresetAtomic ==
    /\ (tx_state /= "Committed" => saved_preset = baseline_saved)
    /\ (tx_state = "Committed" =>
            IF save_mode
            THEN saved_preset = ApplyBatch(snapshot, batch)
            ELSE saved_preset = baseline_saved)

\* All-or-nothing commit: Committed guarantees every op in batch landed on device and host_view.
NoTornCommit ==
    tx_state = "Committed" =>
        /\ working_grid = ApplyBatch(snapshot, batch)
        /\ host_view = ApplyBatch(snapshot, batch)

\* Exact rollback: Aborted guarantees device working_grid, host_view, and flash match pre-batch state.
RollbackConsistency ==
    tx_state = "Aborted" =>
        /\ working_grid = snapshot
        /\ host_view = snapshot
        /\ saved_preset = baseline_saved

\* Isolation: uncommitted or partially-applied edits never leak into host_view,
\* and mid-batch working_grid strictly equals the applied prefix 1..(cursor - 1).
UncommittedIsolation ==
    /\ (tx_state \in {"Applying", "CommittingSave", "RollingBack", "RecoveryPending"} =>
            host_view = snapshot)
    /\ (tx_state = "Applying" =>
            /\ cursor \in 1..Len(batch)
            /\ working_grid = ApplyPrefix(snapshot, batch, cursor - 1))

\* Settled coherence: whenever no transaction is in flight, host_view matches device working_grid.
SettledCoherence ==
    tx_state \in {"Idle", "Committed", "Aborted"} =>
        /\ host_view = working_grid
        /\ (preset_dirty <=> (working_grid /= saved_preset))

-----------------------------------------------------------------------------
(* Liveness / Temporal Properties (under Weak Fairness) *)

\* Every active batch eventually settles to Committed, Aborted, or quarantined RecoveryPending.
BatchEventuallySettles ==
    (tx_state \in {"Applying", "CommittingSave", "RollingBack"}) ~>
        (tx_state \in {"Committed", "Aborted", "RecoveryPending"})

\* Supervised Reconnecting state eventually reaches Online or Disconnected.
ReconnectingEventuallySettles ==
    (conn = "Reconnecting") ~> (conn \in {"Online", "Disconnected"})

\* Once USB remains stably plugged in, any quarantined RecoveryPending batch finishes
\* reconnecting and rolling back to a clean Aborted state.
PluggedRecoveryCompletes ==
    (<>[](usb_plugged)) => ((tx_state = "RecoveryPending") ~> (tx_state = "Aborted"))

=============================================================================
