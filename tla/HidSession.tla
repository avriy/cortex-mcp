------------------------------ MODULE HidSession ------------------------------
(***************************************************************************)
(* Formal TLA+ specification of cortex-mcp's qc-hid supervised USB-HID     *)
(* transport and session state machine for the Neural DSP Quad Cortex.     *)
(*                                                                         *)
(* Models:                                                                 *)
(*  - Connection state machine: Disconnected, Connecting, Online,          *)
(*    Reconnecting, with bounded retry backoff and clean shutdown.         *)
(*  - KeepAlive 200ms heartbeat discipline (active strictly while Online). *)
(*  - Asynchronous USB unplug/replug hardware faults and session faults.   *)
(*  - Bounded RX ring buffer (capacity RX_CAP, dropping oldest report when *)
(*    full) proving that unbounded memory growth under idle 4 Hz IOMeter   *)
(*    telemetry is impossible.                                             *)
(*  - Bounded pending request map (capacity MAX_PENDING) with request_id   *)
(*    correlation, spurious/late frame rejection, and discrete timeouts.   *)
(***************************************************************************)

EXTENDS Naturals, Sequences, FiniteSets

CONSTANTS
    RX_CAP,         \* Max reports buffered in RX ring buffer (512 in qc-hid)
    MAX_PENDING,    \* Max concurrent in-flight requests
    MAX_RETRIES,    \* Max reconnect attempts before giving up to Disconnected
    REQ_TIMEOUT,    \* Max age ticks before a pending request times out
    ReqIds          \* Finite set of non-zero request IDs (e.g., {1, 2})

ASSUME
    /\ RX_CAP \in Nat \ {0}
    /\ MAX_PENDING \in Nat \ {0}
    /\ MAX_RETRIES \in Nat \ {0}
    /\ REQ_TIMEOUT \in Nat \ {0}
    /\ IsFiniteSet(ReqIds)
    /\ ReqIds /= {}
    /\ ReqIds \subseteq (Nat \ {0})

VARIABLES
    state,          \* Session state: "Disconnected" | "Connecting" | "Online" | "Reconnecting"
    usb_plugged,    \* Physical USB-HID device presence (BOOLEAN)
    hb_active,      \* Whether KeepAlive heartbeat loop is armed (BOOLEAN)
    last_tx,        \* Most recent outbound HID transmission [kind, sent_state]
    retries,        \* Reconnect retry counter in 0..MAX_RETRIES
    rx,             \* Bounded RX ring buffer: Seq(RxFrame) with Len(rx) <= RX_CAP
    pending,        \* Set of active in-flight request_ids (subset of ReqIds)
    req_status,     \* Per-request lifecycle state: [ReqIds -> ReqStatuses]
    req_age,        \* Per-request elapsed timeout ticks: [ReqIds -> 0..REQ_TIMEOUT]
    sent_reqs,      \* Set of request_ids transmitted by the host
    replied_reqs,   \* Set of request_ids for which the QC emitted a response
    completed_with  \* Exact frame that completed each request (or NoFrame)

vars ==
    << state, usb_plugged, hb_active, last_tx, retries, rx,
       pending, req_status, req_age, sent_reqs, replied_reqs, completed_with >>

-----------------------------------------------------------------------------
(* Domains and Helper Operators *)

States == {"Disconnected", "Connecting", "Online", "Reconnecting"}

TxKinds == {"None", "Handshake", "Heartbeat", "Request"}
TxRecord == [kind : TxKinds, sent_state : States]

FrameKinds == {"None", "Telemetry", "Response"}
AllFrameIds == {0} \cup ReqIds

\* Telemetry broadcasts (e.g., 4 Hz IOMeter) carry req_id = 0; responses carry r \in ReqIds.
RxFrame ==
    { [kind |-> "Telemetry", req_id |-> 0] }
    \cup { [kind |-> "Response", req_id |-> r] : r \in ReqIds }

MaybeFrame == [kind : FrameKinds, req_id : AllFrameIds]
NoFrame == [kind |-> "None", req_id |-> 0]

ReqStatuses == {"Idle", "Pending", "Completed", "TimedOut"}

\* Finite set of RX sequences up to RX_CAP (avoids enumerating infinite Seq(RxFrame)).
BoundedRxSeq == UNION { [1..n -> RxFrame] : n \in 0..RX_CAP }

\* Ring-buffer enqueue matching VecDeque capacity eviction:
\* If Len(buf) = RX_CAP, drops the oldest frame (Head) via Tail(buf) before appending.
EnqueueRx(buf, frame) ==
    IF Len(buf) < RX_CAP
    THEN Append(buf, frame)
    ELSE Append(Tail(buf), frame)

\* Fail all currently pending requests as TimedOut (used on terminal session close).
FailAllPendingStatuses(status_fn, pend) ==
    [r \in ReqIds |-> IF r \in pend THEN "TimedOut" ELSE status_fn[r]]

ResetAges == [r \in ReqIds |-> 0]

-----------------------------------------------------------------------------
(* Initial State *)

Init ==
    /\ state = "Disconnected"
    /\ usb_plugged \in BOOLEAN
    /\ hb_active = FALSE
    /\ last_tx = [kind |-> "None", sent_state |-> "Disconnected"]
    /\ retries = 0
    /\ rx = <<>>
    /\ pending = {}
    /\ req_status = [r \in ReqIds |-> "Idle"]
    /\ req_age = ResetAges
    /\ sent_reqs = {}
    /\ replied_reqs = {}
    /\ completed_with = [r \in ReqIds |-> NoFrame]

-----------------------------------------------------------------------------
(* Session State Machine Transitions *)

\* Supervisor initiates a new connection when Disconnected and USB device is present.
StartConnect ==
    /\ state = "Disconnected"
    /\ usb_plugged = TRUE
    /\ state' = "Connecting"
    /\ hb_active' = FALSE
    /\ last_tx' = [kind |-> "Handshake", sent_state |-> state]
    /\ retries' = 0
    /\ UNCHANGED << usb_plugged, rx, pending, req_status, req_age,
                    sent_reqs, replied_reqs, completed_with >>

\* Handshake step (ResetCommsBuffers -> Version -> Connection):
\* Succeeds to Online (flushing stale RX buffers) if USB remains attached;
\* enters Reconnecting if unplugged mid-open.
CompleteConnect ==
    /\ state = "Connecting"
    /\ IF usb_plugged
       THEN /\ state' = "Online"
            /\ hb_active' = TRUE
            /\ last_tx' = [kind |-> "Handshake", sent_state |-> state]
            /\ retries' = 0
            /\ rx' = <<>>
       ELSE /\ state' = "Reconnecting"
            /\ hb_active' = FALSE
            /\ last_tx' = last_tx
            /\ retries' = 0
            /\ rx' = rx
    /\ UNCHANGED << usb_plugged, pending, req_status, req_age,
                    sent_reqs, replied_reqs, completed_with >>

\* Periodic 200ms KeepAlive { action: UPDATE, is_online: true } heartbeat.
\* Strictly gated on state = "Online" and hb_active = TRUE.
SendHeartbeat ==
    /\ state = "Online"
    /\ hb_active = TRUE
    /\ usb_plugged = TRUE
    /\ last_tx' = [kind |-> "Heartbeat", sent_state |-> state]
    /\ UNCHANGED << state, usb_plugged, hb_active, retries, rx,
                    pending, req_status, req_age, sent_reqs,
                    replied_reqs, completed_with >>

\* Transport fault while Online (USB cable pulled, IOKit error, or missed heartbeat).
\* Immediately disarms KeepAlive heartbeat and enters supervised Reconnecting state.
TransportFault ==
    /\ state = "Online"
    /\ state' = "Reconnecting"
    /\ hb_active' = FALSE
    /\ retries' = 0
    /\ UNCHANGED << usb_plugged, last_tx, rx, pending, req_status, req_age,
                    sent_reqs, replied_reqs, completed_with >>

\* Supervised reconnect attempt while retries < MAX_RETRIES:
\* Re-establishes session (Online) if USB is present, otherwise increments retry counter.
ReconnectAttempt ==
    /\ state = "Reconnecting"
    /\ retries < MAX_RETRIES
    /\ IF usb_plugged
       THEN /\ state' = "Online"
            /\ hb_active' = TRUE
            /\ last_tx' = [kind |-> "Handshake", sent_state |-> state]
            /\ retries' = 0
            /\ rx' = <<>>
       ELSE /\ state' = "Reconnecting"
            /\ hb_active' = FALSE
            /\ last_tx' = last_tx
            /\ retries' = retries + 1
            /\ rx' = rx
    /\ UNCHANGED << usb_plugged, pending, req_status, req_age,
                    sent_reqs, replied_reqs, completed_with >>

\* Exhausted MAX_RETRIES in Reconnecting: transition cleanly to Disconnected,
\* flush RX buffer, and terminate any lingering pending requests as TimedOut.
ReconnectGiveUp ==
    /\ state = "Reconnecting"
    /\ retries = MAX_RETRIES
    /\ state' = "Disconnected"
    /\ hb_active' = FALSE
    /\ retries' = 0
    /\ rx' = <<>>
    /\ pending' = {}
    /\ req_status' = FailAllPendingStatuses(req_status, pending)
    /\ req_age' = ResetAges
    /\ UNCHANGED << usb_plugged, last_tx, sent_reqs, replied_reqs, completed_with >>

\* Explicit clean shutdown(): stops heartbeat, closes handle, cancels pending requests.
Shutdown ==
    /\ state \in {"Connecting", "Online", "Reconnecting"}
    /\ state' = "Disconnected"
    /\ hb_active' = FALSE
    /\ retries' = 0
    /\ rx' = <<>>
    /\ pending' = {}
    /\ req_status' = FailAllPendingStatuses(req_status, pending)
    /\ req_age' = ResetAges
    /\ UNCHANGED << usb_plugged, last_tx, sent_reqs, replied_reqs, completed_with >>

-----------------------------------------------------------------------------
(* Request, Bounded RX Ring Buffer, Correlation, and Timeout Transitions *)

\* Host issues a new request r while Online, subject to MAX_PENDING backpressure.
SendRequest(r) ==
    /\ state = "Online"
    /\ usb_plugged = TRUE
    /\ req_status[r] = "Idle"
    /\ Cardinality(pending) < MAX_PENDING
    /\ pending' = pending \cup {r}
    /\ req_status' = [req_status EXCEPT ![r] = "Pending"]
    /\ req_age' = [req_age EXCEPT ![r] = 0]
    /\ sent_reqs' = sent_reqs \cup {r}
    /\ last_tx' = [kind |-> "Request", sent_state |-> state]
    /\ UNCHANGED << state, usb_plugged, hb_active, retries, rx,
                    replied_reqs, completed_with >>

\* Quad Cortex pushes unsolicited telemetry (e.g., 4 Hz IOMeter, req_id = 0) into RX.
\* Can fire arbitrarily often while idle; EnqueueRx enforces RX_CAP ring eviction.
ReceiveTelemetry ==
    /\ usb_plugged = TRUE
    /\ state \in {"Connecting", "Online", "Reconnecting"}
    /\ rx' = EnqueueRx(rx, [kind |-> "Telemetry", req_id |-> 0])
    /\ UNCHANGED << state, usb_plugged, hb_active, last_tx, retries,
                    pending, req_status, req_age, sent_reqs,
                    replied_reqs, completed_with >>

\* Quad Cortex emits a response echoing a previously transmitted request r \in sent_reqs.
\* May arrive in-order, out-of-order relative to other pending requests, duplicated,
\* or late after r has already timed out.
ReceiveResponse(r) ==
    /\ usb_plugged = TRUE
    /\ state = "Online"
    /\ r \in sent_reqs
    /\ rx' = EnqueueRx(rx, [kind |-> "Response", req_id |-> r])
    /\ replied_reqs' = replied_reqs \cup {r}
    /\ UNCHANGED << state, usb_plugged, hb_active, last_tx, retries,
                    pending, req_status, req_age, sent_reqs, completed_with >>

\* Session reader drains Head(rx) and correlates by request_id:
\* - Telemetry (req_id = 0) and stale/spurious responses (req_id \notin pending) are dropped.
\* - Matching response for r \in pending resolves r to "Completed".
DrainRx ==
    /\ state = "Online"
    /\ Len(rx) > 0
    /\ LET frame == Head(rx)
           rid   == frame.req_id
       IN  /\ rx' = Tail(rx)
           /\ IF frame.kind = "Response" /\ rid \in pending
              THEN /\ pending' = pending \ {rid}
                   /\ req_status' = [req_status EXCEPT ![rid] = "Completed"]
                   /\ req_age' = [req_age EXCEPT ![rid] = 0]
                   /\ completed_with' = [completed_with EXCEPT ![rid] = frame]
              ELSE UNCHANGED << pending, req_status, req_age, completed_with >>
    /\ UNCHANGED << state, usb_plugged, hb_active, last_tx, retries,
                    sent_reqs, replied_reqs >>

\* Per-request timeout clock tick while r remains Pending.
TickRequestAge(r) ==
    /\ r \in pending
    /\ req_age[r] < REQ_TIMEOUT
    /\ req_age' = [req_age EXCEPT ![r] = @ + 1]
    /\ UNCHANGED << state, usb_plugged, hb_active, last_tx, retries, rx,
                    pending, req_status, sent_reqs, replied_reqs, completed_with >>

\* Bounded timeout expiration: a pending request reaching REQ_TIMEOUT resolves to TimedOut.
TimeoutRequest(r) ==
    /\ r \in pending
    /\ req_age[r] = REQ_TIMEOUT
    /\ pending' = pending \ {r}
    /\ req_status' = [req_status EXCEPT ![r] = "TimedOut"]
    /\ req_age' = [req_age EXCEPT ![r] = 0]
    /\ UNCHANGED << state, usb_plugged, hb_active, last_tx, retries, rx,
                    sent_reqs, replied_reqs, completed_with >>

-----------------------------------------------------------------------------
(* Physical USB Fault Environment Transitions (Unfair) *)

UsbUnplug ==
    /\ usb_plugged = TRUE
    /\ usb_plugged' = FALSE
    /\ UNCHANGED << state, hb_active, last_tx, retries, rx,
                    pending, req_status, req_age, sent_reqs,
                    replied_reqs, completed_with >>

UsbReplug ==
    /\ usb_plugged = FALSE
    /\ usb_plugged' = TRUE
    /\ UNCHANGED << state, hb_active, last_tx, retries, rx,
                    pending, req_status, req_age, sent_reqs,
                    replied_reqs, completed_with >>

-----------------------------------------------------------------------------
(* Next-State Relation and Fairness Specification *)

Next ==
    \/ StartConnect
    \/ CompleteConnect
    \/ SendHeartbeat
    \/ TransportFault
    \/ ReconnectAttempt
    \/ ReconnectGiveUp
    \/ Shutdown
    \/ ReceiveTelemetry
    \/ DrainRx
    \/ UsbUnplug
    \/ UsbReplug
    \/ \E r \in ReqIds :
        \/ SendRequest(r)
        \/ ReceiveResponse(r)
        \/ TickRequestAge(r)
        \/ TimeoutRequest(r)

Fairness ==
    /\ WF_vars(CompleteConnect)
    /\ WF_vars(ReconnectAttempt)
    /\ WF_vars(ReconnectGiveUp)
    /\ WF_vars(DrainRx)
    /\ \A r \in ReqIds : WF_vars(TickRequestAge(r))
    /\ \A r \in ReqIds : WF_vars(TimeoutRequest(r))

Spec == Init /\ [][Next]_vars /\ Fairness

-----------------------------------------------------------------------------
(* Safety Invariants *)

TypeOK ==
    /\ state \in States
    /\ usb_plugged \in BOOLEAN
    /\ hb_active \in BOOLEAN
    /\ last_tx \in TxRecord
    /\ retries \in 0..MAX_RETRIES
    /\ rx \in BoundedRxSeq
    /\ pending \subseteq ReqIds
    /\ req_status \in [ReqIds -> ReqStatuses]
    /\ req_age \in [ReqIds -> 0..REQ_TIMEOUT]
    /\ sent_reqs \subseteq ReqIds
    /\ replied_reqs \subseteq ReqIds
    /\ completed_with \in [ReqIds -> MaybeFrame]
    /\ pending = {r \in ReqIds : req_status[r] = "Pending"}

\* Proves the 23 GB unbounded Python queue leak is impossible: RX never exceeds RX_CAP.
BoundedRxBuffer ==
    Len(rx) <= RX_CAP

\* Proves in-flight request correlation map is strictly bounded by MAX_PENDING.
BoundedPending ==
    Cardinality(pending) <= MAX_PENDING

\* Proves KeepAlive heartbeats are never armed or sent when Disconnected (only Online).
NoHeartbeatWhenDisconnected ==
    /\ (state = "Disconnected" => ~hb_active)
    /\ (hb_active => state = "Online")
    /\ (last_tx.kind = "Heartbeat" => last_tx.sent_state = "Online")

\* Proves a request only completes if it was genuinely sent, answered by the device,
\* and correlated with a Response frame bearing its exact request_id.
NoPhantomSuccess ==
    \A r \in ReqIds :
        req_status[r] = "Completed" =>
            /\ r \notin pending
            /\ r \in sent_reqs
            /\ r \in replied_reqs
            /\ completed_with[r] = [kind |-> "Response", req_id |-> r]

-----------------------------------------------------------------------------
(* Liveness / Temporal Properties (under Weak Fairness) *)

\* Every pending request eventually either completes or times out.
RequestsEventuallyResolve ==
    \A r \in ReqIds :
        (r \in pending) ~> (req_status[r] \in {"Completed", "TimedOut"})

\* Equivalent []<> formulation: no request stays pending forever.
PendingAlwaysClears ==
    \A r \in ReqIds : []<>(r \notin pending)

\* Supervised Reconnecting state never livelocks: eventually reaches Online or Disconnected.
ReconnectingEventuallySettles ==
    (state = "Reconnecting") ~> (state \in {"Online", "Disconnected"})

=============================================================================
