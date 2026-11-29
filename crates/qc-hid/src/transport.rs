//! Resilient USB-HID transport trait, bounded RX ring buffer, mock backend, and macOS IOKit backend.

use std::collections::VecDeque;
use std::future::Future;
use std::pin::Pin;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use anyhow::Context as _;
use serde::{Deserialize, Serialize};
use tokio::sync::Notify;
use tracing::{debug, trace, warn};

use crate::error::{HidError, HidResult};
use crate::framing::{RAW_REPORT_LEN, REPORT_HOST_TO_QC, REPORT_QC_TO_HOST, REPORT_SIZE, message_to_reports};

/// Hard capacity of the inbound HID report ring buffer (`512` reports = ~64 KiB max).
///
/// When full, pushing a new report evicts the oldest report in `O(1)` so continuous
/// unsolicited device telemetry (`GlobalTempo`, `CPULoad`, `IOMeter`) can NEVER leak memory.
pub const RX_CAP: usize = 512;

/// USB Vendor ID used on Quad Cortex and Quad Cortex Mini hardware (Thesycon USB middleware).
pub const QC_VID: u16 = 0x152A;

/// Neural DSP registered USB Vendor ID (supported alongside [`QC_VID`] for family compatibility).
pub const NEURAL_DSP_VID: u16 = 0x3205;

/// Default USB Vendor IDs matched by [`MacHidIo`].
pub const DEFAULT_QC_VIDS: &[u16] = &[QC_VID, NEURAL_DSP_VID];

/// USB Product ID for Neural DSP Quad Cortex (`Version.device_type == QC`).
pub const QC_PID_QUAD_CORTEX: u16 = 0x880A;

/// USB Product ID for Neural DSP Quad Cortex Mini (`Version.device_type == ATMA`).
pub const QC_PID_QUAD_CORTEX_MINI: u16 = 0x892F;

/// Default USB Product IDs matched in priority order by [`MacHidIo`].
pub const DEFAULT_QC_PIDS: &[u16] = &[QC_PID_QUAD_CORTEX, QC_PID_QUAD_CORTEX_MINI];

/// Benign `IOReturn` code (`0xe0005000`) returned by `IOHIDDeviceSetReport` on Quad Cortex
/// even when the output report is delivered (also ignored by Cortex Control).
pub const BENIGN_MACOS_WRITE_CODE: u32 = 0xE000_5000;

/// Boxed `Send` future alias used by [`HidIo::recv_reports`].
pub type BoxFuture<'a, T> = Pin<Box<dyn Future<Output = T> + Send + 'a>>;

/// Single captured `(report_id, raw_bytes)` HID report tuple.
pub type HidReport = (u8, Vec<u8>);

/// Returns a human-readable model label for a Quad Cortex family USB Product ID.
pub fn device_model_name(pid: u16) -> &'static str {
    match pid {
        QC_PID_QUAD_CORTEX => "Quad Cortex",
        QC_PID_QUAD_CORTEX_MINI => "Quad Cortex Mini",
        _ => "Neural DSP HID Device",
    }
}

/// Metadata describing an opened Quad Cortex USB-HID device.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ConnectedDeviceInfo {
    pub vid: u16,
    pub pid: u16,
    pub product_name: String,
}

/// Strictly bounded FIFO ring buffer of `(report_id, raw_bytes)` input HID reports.
///
/// Guarantees `self.len() <= self.capacity()` as an invariant across all operations by
/// evicting the oldest entry (`pop_front`) whenever full.
#[derive(Debug)]
pub struct RxRingBuffer {
    buf: VecDeque<(u8, Vec<u8>)>,
    cap: usize,
    dropped: u64,
}

impl Default for RxRingBuffer {
    fn default() -> Self {
        Self::new()
    }
}

impl RxRingBuffer {
    /// Creates a new bounded ring buffer with capacity [`RX_CAP`] (`512`).
    pub fn new() -> Self {
        Self::with_capacity(RX_CAP)
    }

    /// Creates a new bounded ring buffer with a custom non-zero capacity.
    pub fn with_capacity(cap: usize) -> Self {
        let cap = cap.max(1);
        Self {
            buf: VecDeque::with_capacity(cap),
            cap,
            dropped: 0,
        }
    }

    /// Appends `(report_id, data)`, dropping the oldest buffered report if already at capacity.
    ///
    /// Returns `true` if an older report was evicted to maintain `len() <= capacity()`.
    pub fn push(&mut self, report_id: u8, data: Vec<u8>) -> bool {
        let mut evicted = false;
        while self.buf.len() >= self.cap {
            let _ = self.buf.pop_front();
            self.dropped = self.dropped.saturating_add(1);
            evicted = true;
        }
        self.buf.push_back((report_id, data));
        debug_assert!(self.buf.len() <= self.cap);
        evicted
    }

    /// Pops the oldest `(report_id, data)` report if non-empty.
    pub fn pop(&mut self) -> Option<(u8, Vec<u8>)> {
        self.buf.pop_front()
    }

    /// Drains all currently queued reports in FIFO order (oldest first).
    pub fn drain_all(&mut self) -> Vec<(u8, Vec<u8>)> {
        self.buf.drain(..).collect()
    }

    /// Clears all buffered reports (preserving drop counter).
    pub fn clear(&mut self) {
        self.buf.clear();
    }

    /// Number of currently queued reports (`<= capacity()`).
    pub fn len(&self) -> usize {
        self.buf.len()
    }

    /// Returns `true` when no reports are currently queued.
    pub fn is_empty(&self) -> bool {
        self.buf.is_empty()
    }

    /// Hard capacity bound of this ring buffer.
    pub fn capacity(&self) -> usize {
        self.cap
    }

    /// Total number of oldest reports evicted due to capacity saturation.
    pub fn dropped_count(&self) -> u64 {
        self.dropped
    }

    /// Read-only view of the underlying `VecDeque<(u8, Vec<u8>)>`.
    pub fn as_deque(&self) -> &VecDeque<(u8, Vec<u8>)> {
        &self.buf
    }
}

/// Platform-agnostic USB-HID I/O abstraction for real hardware (`MacHidIo`) and deterministic tests (`MockHidIo`).
pub trait HidIo: Send + Sync {
    /// Opens the HID device handle and begins capturing input reports into the bounded RX ring buffer.
    fn open(&self) -> HidResult<ConnectedDeviceInfo>;

    /// Closes the HID device handle idempotently and releases any reader thread / OS handle.
    fn close(&self);

    /// Returns `true` if a live, non-removed device handle is currently open.
    fn is_open(&self) -> bool;

    /// Writes a single HID output report (`report_id` = `0x02` for host->QC).
    fn write_report(&self, report_id: u8, data: &[u8]) -> HidResult<()>;

    /// Drains all currently buffered `(report_id, data)` input reports without blocking.
    fn drain_reports(&self) -> HidResult<Vec<HidReport>>;

    /// Waits up to `timeout` for at least one input report (or disconnect), then drains queued reports.
    fn recv_reports(&self, timeout: Duration) -> BoxFuture<'_, HidResult<Vec<HidReport>>>;

    /// Current number of buffered reports in the RX ring buffer (`<= RX_CAP`).
    fn rx_len(&self) -> usize;

    /// Total number of RX reports dropped due to bounded ring-buffer eviction.
    fn rx_dropped(&self) -> u64;
}

/// Diagnostic probe helper that opens and immediately closes `io` to verify hardware reachability.
pub fn probe_device<I: HidIo>(io: &I) -> anyhow::Result<ConnectedDeviceInfo> {
    let info = io
        .open()
        .context("failed to open Quad Cortex USB-HID transport during probe")?;
    io.close();
    Ok(info)
}

// ============================================================================
// MockHidIo (deterministic in-memory transport for unit & integration tests)
// ============================================================================

type WriteHook = Arc<dyn Fn(&MockHidIo, u8, &[u8]) + Send + Sync>;

#[derive(Debug, Default)]
struct MockFaultState {
    persistent_open_err: Option<HidError>,
    transient_open_errs: VecDeque<HidError>,
    persistent_write_err: Option<HidError>,
    transient_write_errs: VecDeque<HidError>,
    persistent_read_err: Option<HidError>,
}

/// Deterministic, thread-safe mock implementation of [`HidIo`] using [`RxRingBuffer`].
pub struct MockHidIo {
    device_info: ConnectedDeviceInfo,
    open_flag: AtomicBool,
    removed_flag: AtomicBool,
    open_calls: Mutex<u64>,
    close_calls: Mutex<u64>,
    rx: Mutex<RxRingBuffer>,
    tx: Mutex<Vec<(u8, Vec<u8>)>>,
    faults: Mutex<MockFaultState>,
    on_write: Mutex<Option<WriteHook>>,
    notify: Notify,
}

impl std::fmt::Debug for MockHidIo {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("MockHidIo")
            .field("device_info", &self.device_info)
            .field("is_open", &self.is_open())
            .field("rx_len", &self.rx_len())
            .field("rx_dropped", &self.rx_dropped())
            .finish()
    }
}

impl Default for MockHidIo {
    fn default() -> Self {
        Self::new()
    }
}

impl MockHidIo {
    /// Creates a new mock Quad Cortex transport with [`RX_CAP`] (`512`) RX capacity.
    pub fn new() -> Self {
        Self::with_capacity(RX_CAP)
    }

    /// Creates a new mock transport with a custom RX ring-buffer capacity.
    pub fn with_capacity(rx_cap: usize) -> Self {
        Self {
            device_info: ConnectedDeviceInfo {
                vid: QC_VID,
                pid: QC_PID_QUAD_CORTEX,
                product_name: device_model_name(QC_PID_QUAD_CORTEX).to_owned(),
            },
            open_flag: AtomicBool::new(false),
            removed_flag: AtomicBool::new(false),
            open_calls: Mutex::new(0),
            close_calls: Mutex::new(0),
            rx: Mutex::new(RxRingBuffer::with_capacity(rx_cap)),
            tx: Mutex::new(Vec::new()),
            faults: Mutex::new(MockFaultState::default()),
            on_write: Mutex::new(None),
            notify: Notify::new(),
        }
    }

    /// Injects a single raw input report into the bounded RX ring buffer and wakes waiters.
    pub fn push_rx_report(&self, report_id: u8, data: Vec<u8>) -> bool {
        let evicted = self
            .rx
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .push(report_id, data);
        self.notify.notify_waiters();
        evicted
    }

    /// Chunks a full wire message (`payload + 8-byte trailer`) into 129-byte `0x01` reports and pushes them.
    pub fn push_rx_wire_message(&self, wire_message: &[u8]) {
        let reports = message_to_reports(wire_message, REPORT_QC_TO_HOST);
        {
            let mut rx = self.rx.lock().unwrap_or_else(|e| e.into_inner());
            for rpt in reports {
                rx.push(REPORT_QC_TO_HOST, rpt);
            }
        }
        self.notify.notify_waiters();
    }

    /// Takes and clears all outbound `(report_id, data)` reports written since the last call.
    pub fn take_tx_reports(&self) -> Vec<(u8, Vec<u8>)> {
        std::mem::take(&mut *self.tx.lock().unwrap_or_else(|e| e.into_inner()))
    }

    /// Clones all outbound `(report_id, data)` reports without clearing them.
    pub fn snapshot_tx_reports(&self) -> Vec<(u8, Vec<u8>)> {
        self.tx.lock().unwrap_or_else(|e| e.into_inner()).clone()
    }

    /// Number of outbound HID reports recorded so far.
    pub fn tx_report_count(&self) -> usize {
        self.tx.lock().unwrap_or_else(|e| e.into_inner()).len()
    }

    /// Installs or clears an optional callback invoked after each successful `write_report`.
    pub fn set_on_write<F>(&self, hook: Option<F>)
    where
        F: Fn(&MockHidIo, u8, &[u8]) + Send + Sync + 'static,
    {
        let mut guard = self.on_write.lock().unwrap_or_else(|e| e.into_inner());
        *guard = hook.map(|f| Arc::new(f) as WriteHook);
    }

    /// Simulates yanking the USB cable while open, immediately waking `recv_reports`.
    pub fn simulate_disconnect(&self) {
        self.removed_flag.store(true, Ordering::Release);
        self.notify.notify_waiters();
    }

    /// Configures the next `count` calls to `open()` to fail with `err`.
    pub fn fail_next_opens(&self, count: usize, err: HidError) {
        let mut f = self.faults.lock().unwrap_or_else(|e| e.into_inner());
        for _ in 0..count {
            f.transient_open_errs.push_back(err.clone());
        }
    }

    /// Sets or clears a persistent `open()` error.
    pub fn set_open_error(&self, err: Option<HidError>) {
        self.faults
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .persistent_open_err = err;
    }

    /// Configures the next `count` calls to `write_report()` to fail with `err`.
    pub fn fail_next_writes(&self, count: usize, err: HidError) {
        let mut f = self.faults.lock().unwrap_or_else(|e| e.into_inner());
        for _ in 0..count {
            f.transient_write_errs.push_back(err.clone());
        }
        self.notify.notify_waiters();
    }

    /// Sets or clears a persistent `write_report()` error.
    pub fn set_write_error(&self, err: Option<HidError>) {
        self.faults
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .persistent_write_err = err;
    }

    /// Sets or clears a persistent `drain_reports` / `recv_reports` error.
    pub fn set_read_error(&self, err: Option<HidError>) {
        self.faults
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .persistent_read_err = err;
        self.notify.notify_waiters();
    }

    /// Number of times `open()` was invoked.
    pub fn open_count(&self) -> u64 {
        *self.open_calls.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// Number of times `close()` was invoked.
    pub fn close_count(&self) -> u64 {
        *self.close_calls.lock().unwrap_or_else(|e| e.into_inner())
    }
}

impl HidIo for MockHidIo {
    fn open(&self) -> HidResult<ConnectedDeviceInfo> {
        *self.open_calls.lock().unwrap_or_else(|e| e.into_inner()) += 1;
        {
            let mut f = self.faults.lock().unwrap_or_else(|e| e.into_inner());
            if let Some(err) = f.transient_open_errs.pop_front() {
                return Err(err);
            }
            if let Some(err) = f.persistent_open_err.clone() {
                return Err(err);
            }
        }
        self.removed_flag.store(false, Ordering::Release);
        self.open_flag.store(true, Ordering::Release);
        Ok(self.device_info.clone())
    }

    fn close(&self) {
        *self.close_calls.lock().unwrap_or_else(|e| e.into_inner()) += 1;
        self.open_flag.store(false, Ordering::Release);
        self.removed_flag.store(false, Ordering::Release);
        self.rx.lock().unwrap_or_else(|e| e.into_inner()).clear();
        self.notify.notify_waiters();
    }

    fn is_open(&self) -> bool {
        self.open_flag.load(Ordering::Acquire) && !self.removed_flag.load(Ordering::Acquire)
    }

    fn write_report(&self, report_id: u8, data: &[u8]) -> HidResult<()> {
        if !self.is_open() {
            return Err(HidError::Disconnected);
        }
        {
            let mut f = self.faults.lock().unwrap_or_else(|e| e.into_inner());
            if let Some(err) = f.transient_write_errs.pop_front() {
                return Err(err);
            }
            if let Some(err) = f.persistent_write_err.clone() {
                return Err(err);
            }
        }

        let normalized = normalize_output_report(report_id, data, REPORT_SIZE);
        self.tx
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .push((report_id, normalized.clone()));

        let hook = self
            .on_write
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .clone();
        if let Some(cb) = hook {
            cb(self, report_id, &normalized);
        }
        Ok(())
    }

    fn drain_reports(&self) -> HidResult<Vec<(u8, Vec<u8>)>> {
        if !self.is_open() {
            return Err(HidError::Disconnected);
        }
        if let Some(err) = self
            .faults
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .persistent_read_err
            .clone()
        {
            return Err(err);
        }
        Ok(self
            .rx
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .drain_all())
    }

    fn recv_reports(&self, timeout: Duration) -> BoxFuture<'_, HidResult<Vec<(u8, Vec<u8>)>>> {
        Box::pin(async move {
            let notified = self.notify.notified();
            tokio::pin!(notified);
            notified.as_mut().enable();

            let initial = self.drain_reports()?;
            if !initial.is_empty() || timeout.is_zero() {
                return Ok(initial);
            }

            let _ = tokio::time::timeout(timeout, notified).await;
            self.drain_reports()
        })
    }

    fn rx_len(&self) -> usize {
        self.rx.lock().unwrap_or_else(|e| e.into_inner()).len()
    }

    fn rx_dropped(&self) -> u64 {
        self.rx
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .dropped_count()
    }
}

/// Ensures an output report buffer has the 129-byte `[report_id, ...report_size]` layout expected by IOKit.
fn normalize_output_report(report_id: u8, data: &[u8], report_size: usize) -> Vec<u8> {
    let full_len = report_size + 1;
    if data.len() == full_len && data[0] == report_id {
        return data.to_vec();
    }
    let mut out = vec![0u8; full_len];
    out[0] = report_id;
    let copy_len = data.len().min(report_size);
    out[1..1 + copy_len].copy_from_slice(&data[..copy_len]);
    out
}

// ============================================================================
// MacHidIo (macOS IOKit IOHIDManager / IOHIDDevice implementation)
// ============================================================================

#[cfg(target_os = "macos")]
mod macos {
    use super::*;
    use std::ffi::c_void;
    use std::sync::mpsc;
    use std::thread::JoinHandle;

    use core_foundation::array::CFArray;
    use core_foundation::base::{
        CFIndex, CFRelease, CFRetain, CFType, CFTypeRef, TCFType, kCFAllocatorDefault,
    };
    use core_foundation::dictionary::CFDictionary;
    use core_foundation::number::{
        CFNumber, CFNumberGetValue, CFNumberRef, kCFNumberSInt32Type,
    };
    use core_foundation::runloop::{CFRunLoop, kCFRunLoopDefaultMode};
    use core_foundation::set::{CFSetGetCount, CFSetGetValues};
    use core_foundation::string::CFString;
    use io_kit_sys::hid::base::IOHIDDeviceRef;
    use io_kit_sys::hid::device::{
        IOHIDDeviceClose, IOHIDDeviceGetProperty, IOHIDDeviceOpen,
        IOHIDDeviceRegisterInputReportCallback, IOHIDDeviceRegisterRemovalCallback,
        IOHIDDeviceScheduleWithRunLoop, IOHIDDeviceSetReport, IOHIDDeviceUnscheduleFromRunLoop,
    };
    use io_kit_sys::hid::keys::{
        IOHIDReportType, kIOHIDOptionsTypeNone, kIOHIDOptionsTypeSeizeDevice,
        kIOHIDReportTypeOutput,
    };
    use io_kit_sys::hid::manager::{
        IOHIDManagerClose, IOHIDManagerCopyDevices, IOHIDManagerCreate, IOHIDManagerOpen,
        IOHIDManagerRef, IOHIDManagerSetDeviceMatchingMultiple, kIOHIDManagerOptionNone,
    };
    use io_kit_sys::ret::IOReturn;

    /// Configuration for [`MacHidIo`].
    #[derive(Debug, Clone, Serialize, Deserialize)]
    pub struct MacHidConfig {
        /// Accepted USB Vendor IDs (defaults to `[0x152A, 0x3205]`).
        pub vids: Vec<u16>,
        /// Accepted USB Product IDs in priority order (defaults to `[0x880A, 0x892F]`).
        pub pids: Vec<u16>,
        /// HID report payload size excluding report ID byte (defaults to `128`).
        pub report_size: usize,
        /// Open with `kIOHIDOptionsTypeSeizeDevice` for exclusive control (defaults to `true`).
        pub seize: bool,
        /// Bounded RX ring-buffer capacity (defaults to [`RX_CAP`] = `512`).
        pub rx_capacity: usize,
    }

    impl Default for MacHidConfig {
        fn default() -> Self {
            Self {
                vids: DEFAULT_QC_VIDS.to_vec(),
                pids: DEFAULT_QC_PIDS.to_vec(),
                report_size: REPORT_SIZE,
                seize: true,
                rx_capacity: RX_CAP,
            }
        }
    }

    #[derive(Copy, Clone)]
    struct SendDevicePtr(IOHIDDeviceRef);
    // SAFETY: `IOHIDDeviceRef` is a CoreFoundation reference-counted handle whose calls are
    // synchronized via `MacHidIo::handles` mutex and retained independently on the reader runloop.
    unsafe impl Send for SendDevicePtr {}
    impl SendDevicePtr {
        fn raw(self) -> IOHIDDeviceRef {
            self.0
        }
    }

    struct OpenMacHandles {
        mgr: IOHIDManagerRef,
        dev: IOHIDDeviceRef,
        info: ConnectedDeviceInfo,
    }
    // SAFETY: Access to `mgr` and `dev` is serialized behind `Mutex<Option<OpenMacHandles>>`.
    unsafe impl Send for OpenMacHandles {}

    struct ReaderThreadControl {
        runloop: CFRunLoop,
        join: JoinHandle<()>,
    }

    struct CallbackShared {
        rx: Mutex<RxRingBuffer>,
        notify: Notify,
        removed: AtomicBool,
        stop_requested: AtomicBool,
    }

    impl CallbackShared {
        fn new(cap: usize) -> Self {
            Self {
                rx: Mutex::new(RxRingBuffer::with_capacity(cap)),
                notify: Notify::new(),
                removed: AtomicBool::new(false),
                stop_requested: AtomicBool::new(false),
            }
        }
    }

    /// Resilient macOS IOKit USB-HID transport (`IOHIDManager` + `CFRunLoop` reader thread).
    ///
    /// Replicates `iohid.py` with strict `RX_CAP = 512` ring-buffer eviction, USB unplug detection,
    /// and memory-safe shutdown synchronization so closing never dereferences NULL.
    pub struct MacHidIo {
        config: MacHidConfig,
        shared: Arc<CallbackShared>,
        handles: Mutex<Option<OpenMacHandles>>,
        reader: Mutex<Option<ReaderThreadControl>>,
    }

    impl std::fmt::Debug for MacHidIo {
        fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            f.debug_struct("MacHidIo")
                .field("config", &self.config)
                .field("is_open", &self.is_open())
                .field("rx_len", &self.rx_len())
                .field("rx_dropped", &self.rx_dropped())
                .finish()
        }
    }

    impl Default for MacHidIo {
        fn default() -> Self {
            Self::new(MacHidConfig::default())
        }
    }

    impl MacHidIo {
        /// Constructs an unopened [`MacHidIo`] with the provided configuration.
        pub fn new(config: MacHidConfig) -> Self {
            let cap = config.rx_capacity.max(1);
            Self {
                config,
                shared: Arc::new(CallbackShared::new(cap)),
                handles: Mutex::new(None),
                reader: Mutex::new(None),
            }
        }

        /// Returns the active [`MacHidConfig`].
        pub fn config(&self) -> &MacHidConfig {
            &self.config
        }

        /// Returns metadata for the currently opened device, if any.
        pub fn connected_device(&self) -> Option<ConnectedDeviceInfo> {
            self.handles
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .as_ref()
                .map(|h| h.info.clone())
        }
    }

    impl Drop for MacHidIo {
        fn drop(&mut self) {
            self.close();
        }
    }

    unsafe extern "C" fn input_report_callback(
        context: *mut c_void,
        result: IOReturn,
        _sender: *mut c_void,
        _report_type: IOHIDReportType,
        report_id: u32,
        report: *mut u8,
        report_length: CFIndex,
    ) {
        if context.is_null() {
            return;
        }
        // SAFETY: `context` points to `CallbackShared` held alive in an `Arc` on the reader thread
        // stack for the entire duration that the device is scheduled on this thread's `CFRunLoop`.
        let shared = unsafe { &*(context as *const CallbackShared) };
        if result != 0 {
            trace!(code = format_args!("0x{:08x}", result as u32), "IOHID input callback error");
            return;
        }
        if report.is_null() || report_length <= 0 {
            return;
        }
        let len = (report_length as usize).min(RAW_REPORT_LEN * 4);
        // SAFETY: IOKit guarantees `report[0..report_length]` is valid for the duration of the callback.
        let bytes = unsafe { std::slice::from_raw_parts(report, len) }.to_vec();
        let evicted = shared
            .rx
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .push(report_id as u8, bytes);
        if evicted {
            trace!("RX ring buffer full (cap reached); evicted oldest report");
        }
        shared.notify.notify_one();
    }

    unsafe extern "C" fn device_removal_callback(
        context: *mut c_void,
        _result: IOReturn,
        _sender: *mut c_void,
    ) {
        if context.is_null() {
            return;
        }
        // SAFETY: `context` points to `CallbackShared` kept alive on the reader thread stack.
        let shared = unsafe { &*(context as *const CallbackShared) };
        shared.removed.store(true, Ordering::Release);
        shared.stop_requested.store(true, Ordering::Release);
        shared.notify.notify_waiters();
        CFRunLoop::get_current().stop();
    }

    fn read_device_int_property(dev: IOHIDDeviceRef, key_name: &'static str) -> Option<i32> {
        let key = CFString::from_static_string(key_name);
        // SAFETY: `dev` is a valid `IOHIDDeviceRef` from `IOHIDManagerCopyDevices`.
        // `IOHIDDeviceGetProperty` follows CoreFoundation's Get rule (unowned reference).
        unsafe {
            let prop_ref = IOHIDDeviceGetProperty(dev, key.as_concrete_TypeRef());
            if prop_ref.is_null() {
                return None;
            }
            let mut val: i32 = 0;
            let ok = CFNumberGetValue(
                prop_ref as CFNumberRef,
                kCFNumberSInt32Type,
                &mut val as *mut i32 as *mut c_void,
            );
            ok.then_some(val)
        }
    }

    impl HidIo for MacHidIo {
        fn open(&self) -> HidResult<ConnectedDeviceInfo> {
            // Ensure any stale handle/thread is cleanly torn down first.
            self.close();

            self.shared.removed.store(false, Ordering::Release);
            self.shared.stop_requested.store(false, Ordering::Release);
            self.shared
                .rx
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .clear();

            // SAFETY: Create IOHIDManager and configure VendorID matching dictionaries.
            let mgr = unsafe { IOHIDManagerCreate(kCFAllocatorDefault, kIOHIDManagerOptionNone) };
            if mgr.is_null() {
                return Err(HidError::Transport("IOHIDManagerCreate returned NULL".into()));
            }

            let vendor_key = CFString::from_static_string("VendorID");
            let match_dicts: Vec<CFType> = self
                .config
                .vids
                .iter()
                .map(|&vid| {
                    let vid_num = CFNumber::from(i32::from(vid));
                    let dict = CFDictionary::from_CFType_pairs(&[(
                        vendor_key.as_CFType(),
                        vid_num.as_CFType(),
                    )]);
                    dict.as_CFType()
                })
                .collect();

            unsafe {
                if match_dicts.is_empty() {
                    IOHIDManagerSetDeviceMatchingMultiple(mgr, std::ptr::null());
                } else {
                    let arr = CFArray::from_CFTypes(&match_dicts);
                    IOHIDManagerSetDeviceMatchingMultiple(mgr, arr.as_concrete_TypeRef());
                }

                let open_rc = IOHIDManagerOpen(mgr, kIOHIDManagerOptionNone);
                if open_rc != 0 {
                    CFRelease(mgr as CFTypeRef);
                    return Err(HidError::IoKit {
                        op: "IOHIDManagerOpen",
                        code: open_rc,
                    });
                }

                let devset = IOHIDManagerCopyDevices(mgr);
                if devset.is_null() {
                    let _ = IOHIDManagerClose(mgr, kIOHIDManagerOptionNone);
                    CFRelease(mgr as CFTypeRef);
                    return Err(HidError::DeviceNotFound {
                        vids: self.config.vids.clone(),
                        pids: self.config.pids.clone(),
                        detail: "IOHIDManagerCopyDevices returned no devices".into(),
                    });
                }

                let count = CFSetGetCount(devset);
                if count <= 0 {
                    CFRelease(devset as CFTypeRef);
                    let _ = IOHIDManagerClose(mgr, kIOHIDManagerOptionNone);
                    CFRelease(mgr as CFTypeRef);
                    return Err(HidError::DeviceNotFound {
                        vids: self.config.vids.clone(),
                        pids: self.config.pids.clone(),
                        detail: "device set empty".into(),
                    });
                }

                let mut raw_devs: Vec<*const c_void> = vec![std::ptr::null(); count as usize];
                CFSetGetValues(devset, raw_devs.as_mut_ptr());

                // Filter and deterministically rank matching devices by (vid_order, pid_order).
                let mut candidates: Vec<(usize, usize, u16, u16, IOHIDDeviceRef)> = Vec::new();
                for ptr in raw_devs {
                    if ptr.is_null() {
                        continue;
                    }
                    let d = ptr as IOHIDDeviceRef;
                    let Some(vid_i32) = read_device_int_property(d, "VendorID") else {
                        continue;
                    };
                    let Some(pid_i32) = read_device_int_property(d, "ProductID") else {
                        continue;
                    };
                    let Ok(vid) = u16::try_from(vid_i32) else {
                        continue;
                    };
                    let Ok(pid) = u16::try_from(pid_i32) else {
                        continue;
                    };

                    let vid_pos = if self.config.vids.is_empty() {
                        Some(0)
                    } else {
                        self.config.vids.iter().position(|&v| v == vid)
                    };
                    let pid_pos = if self.config.pids.is_empty() {
                        Some(0)
                    } else {
                        self.config.pids.iter().position(|&p| p == pid)
                    };

                    if let (Some(vp), Some(pp)) = (vid_pos, pid_pos) {
                        candidates.push((vp, pp, vid, pid, d));
                    }
                }

                candidates.sort_by_key(|&(vp, pp, _, _, _)| (vp, pp));

                let Some(&(_, _, vid, pid, selected_dev)) = candidates.first() else {
                    CFRelease(devset as CFTypeRef);
                    let _ = IOHIDManagerClose(mgr, kIOHIDManagerOptionNone);
                    CFRelease(mgr as CFTypeRef);
                    return Err(HidError::DeviceNotFound {
                        vids: self.config.vids.clone(),
                        pids: self.config.pids.clone(),
                        detail: "no attached device matched Quad Cortex VID/PID set".into(),
                    });
                };

                // Retain `selected_dev` before releasing `devset`.
                CFRetain(selected_dev as CFTypeRef);
                CFRelease(devset as CFTypeRef);

                let opts = if self.config.seize {
                    kIOHIDOptionsTypeSeizeDevice
                } else {
                    kIOHIDOptionsTypeNone
                };
                let dev_rc = IOHIDDeviceOpen(selected_dev, opts);
                if dev_rc != 0 {
                    CFRelease(selected_dev as CFTypeRef);
                    let _ = IOHIDManagerClose(mgr, kIOHIDManagerOptionNone);
                    CFRelease(mgr as CFTypeRef);
                    return Err(HidError::IoKit {
                        op: "IOHIDDeviceOpen",
                        code: dev_rc,
                    });
                }

                // Retain a second reference exclusively for the dedicated CFRunLoop reader thread.
                CFRetain(selected_dev as CFTypeRef);
                let thread_dev = SendDevicePtr(selected_dev);
                let thread_shared = Arc::clone(&self.shared);
                let report_buf_len = self.config.report_size + 1;
                let (ready_tx, ready_rx) = mpsc::sync_channel::<CFRunLoop>(1);

                let join = std::thread::Builder::new()
                    .name("qc-hid-runloop".into())
                    .spawn(move || {
                        let dev_ptr = thread_dev.raw();
                        let mut report_buf = vec![0u8; report_buf_len].into_boxed_slice();
                        let ctx_ptr = Arc::as_ptr(&thread_shared) as *mut c_void;
                        let runloop = CFRunLoop::get_current();

                        IOHIDDeviceRegisterInputReportCallback(
                            dev_ptr,
                            report_buf.as_mut_ptr(),
                            report_buf.len() as CFIndex,
                            input_report_callback,
                            ctx_ptr,
                        );
                        IOHIDDeviceRegisterRemovalCallback(
                            dev_ptr,
                            device_removal_callback,
                            ctx_ptr,
                        );
                        IOHIDDeviceScheduleWithRunLoop(
                            dev_ptr,
                            runloop.as_concrete_TypeRef(),
                            kCFRunLoopDefaultMode,
                        );

                        let _ = ready_tx.send(runloop.clone());

                        while !thread_shared.stop_requested.load(Ordering::Acquire)
                            && !thread_shared.removed.load(Ordering::Acquire)
                        {
                            let _ = CFRunLoop::run_in_mode(
                                kCFRunLoopDefaultMode,
                                Duration::from_millis(100),
                                false,
                            );
                        }

                        IOHIDDeviceUnscheduleFromRunLoop(
                            dev_ptr,
                            runloop.as_concrete_TypeRef(),
                            kCFRunLoopDefaultMode,
                        );
                        CFRelease(dev_ptr as CFTypeRef);
                        drop(report_buf);
                        drop(thread_shared);
                    })
                    .map_err(|e| HidError::Transport(format!("failed to spawn runloop thread: {e}")))?;

                let runloop = ready_rx
                    .recv_timeout(Duration::from_secs(2))
                    .map_err(|_| HidError::Transport("timed out waiting for IOKit reader runloop".into()))?;

                let info = ConnectedDeviceInfo {
                    vid,
                    pid,
                    product_name: device_model_name(pid).to_owned(),
                };

                *self.handles.lock().unwrap_or_else(|e| e.into_inner()) = Some(OpenMacHandles {
                    mgr,
                    dev: selected_dev,
                    info: info.clone(),
                });
                *self.reader.lock().unwrap_or_else(|e| e.into_inner()) =
                    Some(ReaderThreadControl { runloop, join });

                debug!(
                    vid = format_args!("0x{vid:04x}"),
                    pid = format_args!("0x{pid:04x}"),
                    model = %info.product_name,
                    "opened macOS IOKit HID device"
                );
                Ok(info)
            }
        }

        fn close(&self) {
            self.shared.stop_requested.store(true, Ordering::Release);

            // Stop and join the reader thread FIRST so it unschedules from CFRunLoop before
            // we close/release the underlying IOHIDDevice.
            let reader_ctl = self.reader.lock().unwrap_or_else(|e| e.into_inner()).take();
            if let Some(ctl) = reader_ctl {
                ctl.runloop.stop();
                let _ = ctl.join.join();
            }

            let open_handles = self
                .handles
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .take();
            if let Some(h) = open_handles {
                unsafe {
                    if !self.shared.removed.load(Ordering::Acquire) {
                        let _ = IOHIDDeviceClose(h.dev, kIOHIDOptionsTypeNone);
                    }
                    CFRelease(h.dev as CFTypeRef);
                    let _ = IOHIDManagerClose(h.mgr, kIOHIDManagerOptionNone);
                    CFRelease(h.mgr as CFTypeRef);
                }
                debug!("closed macOS IOKit HID device cleanly");
            }

            self.shared
                .rx
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .clear();
            self.shared.notify.notify_waiters();
        }

        fn is_open(&self) -> bool {
            !self.shared.removed.load(Ordering::Acquire)
                && !self.shared.stop_requested.load(Ordering::Acquire)
                && self
                    .handles
                    .lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .is_some()
        }

        fn write_report(&self, report_id: u8, data: &[u8]) -> HidResult<()> {
            if self.shared.removed.load(Ordering::Acquire)
                || self.shared.stop_requested.load(Ordering::Acquire)
            {
                return Err(HidError::Disconnected);
            }

            let buf = normalize_output_report(report_id, data, self.config.report_size);
            let guard = self.handles.lock().unwrap_or_else(|e| e.into_inner());
            let Some(h) = guard.as_ref() else {
                return Err(HidError::Disconnected);
            };
            if h.dev.is_null() || self.shared.removed.load(Ordering::Acquire) {
                return Err(HidError::Disconnected);
            }

            // SAFETY: `h.dev` is non-null, retained, open, and protected by `self.handles` mutex.
            let rc = unsafe {
                IOHIDDeviceSetReport(
                    h.dev,
                    kIOHIDReportTypeOutput,
                    CFIndex::from(report_id),
                    buf.as_ptr(),
                    buf.len() as CFIndex,
                )
            };

            let rc_u32 = rc as u32;
            if rc == 0 || rc_u32 == BENIGN_MACOS_WRITE_CODE {
                Ok(())
            } else {
                warn!(
                    report_id,
                    code = format_args!("0x{rc_u32:08x}"),
                    "IOHIDDeviceSetReport returned non-benign error"
                );
                Err(HidError::IoKit {
                    op: "IOHIDDeviceSetReport",
                    code: rc,
                })
            }
        }

        fn drain_reports(&self) -> HidResult<Vec<(u8, Vec<u8>)>> {
            if !self.is_open() {
                return Err(HidError::Disconnected);
            }
            Ok(self
                .shared
                .rx
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .drain_all())
        }

        fn recv_reports(&self, timeout: Duration) -> BoxFuture<'_, HidResult<Vec<(u8, Vec<u8>)>>> {
            Box::pin(async move {
                let notified = self.shared.notify.notified();
                tokio::pin!(notified);
                notified.as_mut().enable();

                let initial = self.drain_reports()?;
                if !initial.is_empty() || timeout.is_zero() {
                    return Ok(initial);
                }

                let _ = tokio::time::timeout(timeout, notified).await;
                self.drain_reports()
            })
        }

        fn rx_len(&self) -> usize {
            self.shared
                .rx
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .len()
        }

        fn rx_dropped(&self) -> u64 {
            self.shared
                .rx
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .dropped_count()
        }
    }
}

#[cfg(target_os = "macos")]
pub use macos::{MacHidConfig, MacHidIo};

// Keep REPORT_HOST_TO_QC referenced when checking cross-module ergonomics.
const _: u8 = REPORT_HOST_TO_QC;
