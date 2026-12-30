//! Single-owner background device worker thread with centralized `LiveStreamMode` lease.
//!
//! Safety invariants:
//! - Exclusively owns `HidrawTransport` (zero concurrent fd access / `drain_stale()` races).
//! - Centralized `StreamLease` state machine guarantees `0x0A/0x02 = Off` when leaving live tabs,
//!   before every config read/write/save/backup/restore transaction, on `SIGINT`/`SIGTERM`,
//!   and on window close (`on_close_requested`).
//! - ZERO `invoke_from_event_loop` from the 125 Hz HID loop: samples only update
//!   `Arc<Mutex<SharedLiveState>>` and bump monotonic `seq: u64`, pulled by the UI's 60 Hz timer.
//! - Discrete low-frequency `WorkerEvent`s invoke `wake_ui` so static tabs keep idle CPU at ~0%.

use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, SyncSender, TryRecvError};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use supernova_core::POLLING_HZ;
use supernova_core::error::CoreError;
use supernova_core::fleet::{FirmwareCompat, FleetRegistry, evaluate_fw_compat, resolve_target};
use supernova_core::hotplug::{
    DEFAULT_HOTPLUG_DEBOUNCE, HidrawWatcher, HotplugWaitOutcome, HotplugWaker,
};
use supernova_core::ipc::{GUI_LOCK_TIMEOUT, StatusSnapshot, is_disconnect_error, now_epoch_ms};
use supernova_core::model::{ConnectionKind, DeviceInfo, LiveState, StateReportMode, format_mac};
use supernova_core::ops::{
    WriteOptions, clear_macro, default_backup_dir, default_backup_dir_for_mac, replace_macro,
    restore_backup, save_config_page, test_vibrate, update_dpad_param, update_key_mapping,
    update_light_color, update_light_param, update_motion_curve, update_motion_mapping,
    update_stick_curve, update_stick_mapping, update_trigger_param, update_vibrate,
};
use supernova_core::protocol::parse_live_state;
use supernova_core::safety::AllowedOpcode;
use supernova_core::snapshot::{
    FullStatus, diff_snapshots, load_backup_json, read_snapshot, read_status, save_backup_json,
};
use supernova_core::transport::{
    DEFAULT_TIMEOUT, DiscoveredDevice, HidrawTransport, Link, discover_devices,
};
use supernova_core::update::{check_for_updates, execute_update};

use crate::state::{
    EditableConfig, SharedLiveState, WorkerCmd, WorkerEvent, diagnose_disconnect_hint_with_env_at,
};

const STREAM_POLL_TIMEOUT: Duration = Duration::from_millis(16);
const DEMO_TICK: Duration = Duration::from_millis(1000 / POLLING_HZ as u64); // 8 ms = 125 Hz
const TEST_PULSE_DURATION: Duration = Duration::from_millis(300);
const BATTERY_HEARTBEAT_INTERVAL: Duration = Duration::from_secs(60);

pub type WakeFn = Arc<dyn Fn() + Send + Sync>;

/// Explicit stream mode mirroring wire `0x0A/0x02` (`StateReportMode`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum LiveStreamMode {
    #[default]
    Off,
    Raw,
    Mapped,
}

impl From<StateReportMode> for LiveStreamMode {
    fn from(mode: StateReportMode) -> Self {
        match mode {
            StateReportMode::Off => Self::Off,
            StateReportMode::Raw => Self::Raw,
            StateReportMode::Mapped => Self::Mapped,
        }
    }
}

impl From<LiveStreamMode> for StateReportMode {
    fn from(mode: LiveStreamMode) -> Self {
        match mode {
            LiveStreamMode::Off => Self::Off,
            LiveStreamMode::Raw => Self::Raw,
            LiveStreamMode::Mapped => Self::Mapped,
        }
    }
}

/// Centralized lease state machine guaranteeing `0x0A/0x02 = Off` on every safety boundary.
#[derive(Debug, Clone, Copy, Default)]
pub struct StreamLease {
    desired: LiveStreamMode,
    paused_for_tx: bool,
    closing: bool,
    hw_mode: LiveStreamMode,
}

impl StreamLease {
    #[must_use]
    pub const fn new() -> Self {
        Self {
            desired: LiveStreamMode::Off,
            paused_for_tx: false,
            closing: false,
            hw_mode: LiveStreamMode::Off,
        }
    }

    #[must_use]
    pub const fn is_active(&self) -> bool {
        !matches!(self.hw_mode, LiveStreamMode::Off)
    }

    #[must_use]
    pub const fn effective_target(&self) -> LiveStreamMode {
        if self.closing || self.paused_for_tx {
            LiveStreamMode::Off
        } else {
            self.desired
        }
    }

    /// Requests a new desired stream mode; returns `Some(target)` when hardware must change.
    pub fn set_desired(&mut self, mode: LiveStreamMode) -> Option<LiveStreamMode> {
        self.desired = if self.closing {
            LiveStreamMode::Off
        } else {
            mode
        };
        let eff = self.effective_target();
        if eff != self.hw_mode { Some(eff) } else { None }
    }

    /// Pauses live streaming before any config read/write/save/backup/restore transaction.
    pub fn begin_tx(&mut self) -> Option<LiveStreamMode> {
        self.paused_for_tx = true;
        if self.hw_mode != LiveStreamMode::Off {
            Some(LiveStreamMode::Off)
        } else {
            None
        }
    }

    /// Ends a config transaction and returns the mode to restore (if still desired and not closing).
    pub fn end_tx(&mut self) -> Option<LiveStreamMode> {
        self.paused_for_tx = false;
        let eff = self.effective_target();
        if eff != self.hw_mode { Some(eff) } else { None }
    }

    /// Transitions irrevocably to shutdown (`0x0A/0x02 = Off`).
    pub fn begin_shutdown(&mut self) -> Option<LiveStreamMode> {
        self.closing = true;
        self.desired = LiveStreamMode::Off;
        if self.hw_mode != LiveStreamMode::Off {
            Some(LiveStreamMode::Off)
        } else {
            None
        }
    }

    pub fn mark_hw_applied(&mut self, mode: LiveStreamMode) {
        self.hw_mode = mode;
    }
}

enum TxError {
    Disconnected(String),
    Other(String),
}

fn tx_err(prefix: &str, err: CoreError) -> TxError {
    let msg = format!("{prefix}: {err}");
    if is_disconnect_error(&err) {
        TxError::Disconnected(msg)
    } else {
        TxError::Other(msg)
    }
}

fn clear_status_disconnected(s: &mut StatusSnapshot) {
    s.connected = false;
    s.busy = false;
    s.connection = None;
    s.battery_percent = None;
    s.charging = false;
    s.pad_fw = None;
    s.dongle_fw = None;
    s.layout = None;
    s.brightness = None;
    s.vibration_level = None;
    s.dirty_ram = false;
    s.pad_mac = None;
    s.alias = None;
    s.active_hidraw = None;
    s.active_usb_phys = None;
    s.dongle_mac = None;
    s.fw_unverified = false;
    s.devices.clear();
}

/// Returns `true` when the worker should pause its active 125 Hz live stream
/// briefly to refresh battery/charging telemetry via `read_status()`.
#[must_use]
fn should_poll_battery_heartbeat(
    session_connected: bool,
    demo: bool,
    lease_active: bool,
    elapsed_since_last: Duration,
) -> bool {
    session_connected && !demo && lease_active && elapsed_since_last >= BATTERY_HEARTBEAT_INTERVAL
}

fn max_grip_vibration(cfg: &EditableConfig) -> u8 {
    cfg.vibrate
        .left_grip
        .get()
        .max(cfg.vibrate.right_grip.get())
}

/// Returns `true` when the GUI worker should keep holding `/dev/hidrawN` and `HidLock`.
/// When idle (no live stream and no active vibration pulse), the transport is released
/// immediately so `supernova-cli` and `supernova-tray` can acquire the device without contention.
#[must_use]
pub const fn should_hold_transport(
    lease_active: bool,
    pulse_active: bool,
    tx_active: bool,
) -> bool {
    lease_active || pulse_active || tx_active
}

fn check_fw_write_gate(
    compat: Option<FirmwareCompat>,
    fw: Option<&str>,
    allow_unverified: bool,
) -> Result<(), String> {
    if let Some(c) = compat
        && !c.allows_writes_by_default()
        && !allow_unverified
    {
        let ver = fw.unwrap_or("unknown");
        return Err(format!(
            "FW {ver} is older than verified V1.1.9; click 'Allow writes' to unlock for this session"
        ));
    }
    Ok(())
}

/// Returns `true` when `device_cache` for the active MAC must be invalidated after a transaction
/// event: every config-mutating write invalidates unconditionally (even when `dirty: false`),
/// while non-mutating operations (e.g. `TestPulse`, `SaveBackup`) invalidate only if `dirty: true`.
const fn should_invalidate_cache_after_event(mutates_config: bool, evt: &WorkerEvent) -> bool {
    mutates_config || matches!(evt, WorkerEvent::OpOk { dirty: true, .. })
}

/// Returns `true` when the active connected `/dev/hidrawN` still exists in `devs`
/// (and matches the recorded `usb_phys` when available, guarding against path reuse).
pub(crate) fn is_active_device_present(
    active_path: &Path,
    active_phys: Option<&str>,
    devs: &[DiscoveredDevice],
) -> bool {
    devs.iter().any(|d| {
        d.hidraw_path == active_path
            && active_phys.is_none_or(|phys| d.usb_phys.as_deref() == Some(phys))
    })
}

/// Handle owned by the UI controller; guarantees orderly `Shutdown` + `join()` on exit/drop.
pub struct WorkerHandle {
    tx: SyncSender<WorkerCmd>,
    rx: Receiver<WorkerEvent>,
    live: Arc<Mutex<SharedLiveState>>,
    join: Option<JoinHandle<()>>,
    hotplug_stop: Arc<AtomicBool>,
    hotplug_waker: Option<HotplugWaker>,
    hotplug_join: Option<JoinHandle<()>>,
}

fn spawn_hotplug_watcher(
    cmd_tx: SyncSender<WorkerCmd>,
    stop_flag: Arc<AtomicBool>,
) -> (Option<HotplugWaker>, Option<JoinHandle<()>>) {
    let watcher = match HidrawWatcher::new() {
        Ok(w) => w,
        Err(err) => {
            eprintln!("supernova-gui: hotplug watcher unavailable ({err}); manual refresh only");
            return (None, None);
        }
    };
    let waker = watcher.waker();
    let join = thread::Builder::new()
        .name("supernova-hotplug".to_owned())
        .spawn(move || {
            while !stop_flag.load(Ordering::Acquire) {
                match watcher.wait_event(Duration::from_secs(60), DEFAULT_HOTPLUG_DEBOUNCE) {
                    HotplugWaitOutcome::Changed => {
                        if stop_flag.load(Ordering::Acquire) {
                            break;
                        }
                        if let Err(mpsc::TrySendError::Disconnected(_)) =
                            cmd_tx.try_send(WorkerCmd::HotplugChanged)
                        {
                            break;
                        }
                    }
                    HotplugWaitOutcome::Woken => break,
                    HotplugWaitOutcome::Timeout => {}
                    HotplugWaitOutcome::Error => {
                        eprintln!("supernova-gui: hotplug watcher stopped after poll error");
                        break;
                    }
                }
            }
        });
    match join {
        Ok(handle) => (Some(waker), Some(handle)),
        Err(err) => {
            eprintln!("supernova-gui: failed to spawn hotplug thread ({err})");
            (None, None)
        }
    }
}

impl WorkerHandle {
    pub fn spawn(
        demo: bool,
        initial_device: Option<String>,
        interrupt: &'static AtomicBool,
        status_snapshot: Arc<Mutex<StatusSnapshot>>,
        wake_ui: WakeFn,
    ) -> Self {
        let (cmd_tx, cmd_rx) = mpsc::sync_channel::<WorkerCmd>(32);
        let (evt_tx, evt_rx) = mpsc::channel::<WorkerEvent>();
        let live = Arc::new(Mutex::new(SharedLiveState::default()));
        let live_clone = Arc::clone(&live);
        let hotplug_stop = Arc::new(AtomicBool::new(false));
        let (hotplug_waker, hotplug_join) = if demo {
            (None, None)
        } else {
            spawn_hotplug_watcher(cmd_tx.clone(), Arc::clone(&hotplug_stop))
        };

        let join = thread::Builder::new()
            .name("supernova-io".to_owned())
            .spawn(move || {
                let mut runner = WorkerRunner {
                    cmd_rx,
                    evt_tx,
                    live: live_clone,
                    status_snapshot,
                    interrupt,
                    wake_ui,
                    demo,
                    selected_device: initial_device,
                    active_fw_compat: None,
                    active_fw_str: None,
                    active_mac: None,
                    active_hidraw_path: None,
                    active_usb_phys: None,
                    allow_unverified_fw: false,
                    session_connected: false,
                    transport: None,
                    lease: StreamLease::new(),
                    session_backup_done: false,
                    device_cache: DeviceStateCache::default(),
                    update_busy: Arc::new(AtomicBool::new(false)),
                    pulse_deadline: None,
                    last_status_poll_at: Instant::now(),
                    demo_start: Instant::now(),
                    last_demo_tick: Instant::now(),
                };
                runner.run();
            })
            .ok();

        Self {
            tx: cmd_tx,
            rx: evt_rx,
            live,
            join,
            hotplug_stop,
            hotplug_waker,
            hotplug_join,
        }
    }

    pub fn send(&self, cmd: WorkerCmd) {
        let _ = self.tx.try_send(cmd);
    }

    pub fn poll_events(&self) -> Vec<WorkerEvent> {
        let mut out = Vec::new();
        while let Ok(evt) = self.rx.try_recv() {
            out.push(evt);
        }
        out
    }

    #[must_use]
    pub fn live_arc(&self) -> &Arc<Mutex<SharedLiveState>> {
        &self.live
    }

    pub fn shutdown(&mut self) {
        self.hotplug_stop.store(true, Ordering::Release);
        if let Some(waker) = self.hotplug_waker.take() {
            waker.wake();
        }
        if let Some(handle) = self.hotplug_join.take() {
            let _ = handle.join();
        }
        let _ = self.tx.send(WorkerCmd::Shutdown);
        if let Some(handle) = self.join.take() {
            let _ = handle.join();
        }
    }
}

impl Drop for WorkerHandle {
    fn drop(&mut self) {
        self.shutdown();
    }
}

#[derive(Clone)]
struct CachedDeviceState {
    config: EditableConfig,
    backup_done: bool,
}

#[derive(Default)]
struct DeviceStateCache {
    entries: HashMap<[u8; 6], CachedDeviceState>,
}

impl DeviceStateCache {
    fn get(&self, mac: &[u8; 6]) -> Option<&CachedDeviceState> {
        if *mac == [0_u8; 6] {
            return None;
        }
        self.entries.get(mac)
    }

    fn insert(&mut self, mac: [u8; 6], state: CachedDeviceState) {
        if mac == [0_u8; 6] {
            return;
        }
        self.entries.insert(mac, state);
    }

    fn invalidate(&mut self, mac: &[u8; 6]) -> bool {
        self.entries.remove(mac).is_some()
    }
}

struct WorkerRunner {
    cmd_rx: Receiver<WorkerCmd>,
    evt_tx: mpsc::Sender<WorkerEvent>,
    live: Arc<Mutex<SharedLiveState>>,
    status_snapshot: Arc<Mutex<StatusSnapshot>>,
    interrupt: &'static AtomicBool,
    wake_ui: WakeFn,
    demo: bool,
    selected_device: Option<String>,
    active_fw_compat: Option<FirmwareCompat>,
    active_fw_str: Option<String>,
    active_mac: Option<[u8; 6]>,
    active_hidraw_path: Option<PathBuf>,
    active_usb_phys: Option<String>,
    allow_unverified_fw: bool,
    session_connected: bool,
    transport: Option<HidrawTransport>,
    lease: StreamLease,
    session_backup_done: bool,
    device_cache: DeviceStateCache,
    update_busy: Arc<AtomicBool>,
    pulse_deadline: Option<Instant>,
    last_status_poll_at: Instant,
    demo_start: Instant,
    last_demo_tick: Instant,
}

impl WorkerRunner {
    fn run(&mut self) {
        self.handle_connect();

        loop {
            if self.interrupt.load(Ordering::Relaxed) {
                self.stop_pulse_and_stream();
                (self.wake_ui)();
                break;
            }

            if let Some(deadline) = self.pulse_deadline
                && Instant::now() >= deadline
            {
                self.stop_pulse();
            }

            let mut should_exit = false;
            loop {
                match self.cmd_rx.try_recv() {
                    Ok(WorkerCmd::Shutdown) => {
                        should_exit = true;
                        break;
                    }
                    Ok(cmd) => self.handle_cmd(cmd),
                    Err(TryRecvError::Empty) => break,
                    Err(TryRecvError::Disconnected) => {
                        should_exit = true;
                        break;
                    }
                }
            }
            if should_exit {
                self.stop_pulse_and_stream();
                break;
            }

            if self.demo {
                if self.lease.is_active() {
                    let now = Instant::now();
                    if now.duration_since(self.last_demo_tick) >= DEMO_TICK {
                        self.last_demo_tick = now;
                        self.push_demo_sample(now);
                    }
                    thread::sleep(Duration::from_millis(4));
                } else {
                    self.wait_for_cmd(Duration::from_millis(50));
                }
            } else if self.lease.is_active() {
                if should_poll_battery_heartbeat(
                    self.session_connected,
                    self.demo,
                    self.lease.is_active(),
                    self.last_status_poll_at.elapsed(),
                ) {
                    self.poll_battery_heartbeat();
                } else {
                    self.poll_hid_stream();
                }
            } else {
                let wait = self.pulse_deadline.map_or(Duration::from_millis(50), |d| {
                    d.saturating_duration_since(Instant::now())
                        .min(Duration::from_millis(50))
                });
                self.wait_for_cmd(wait);
            }
        }
    }

    fn wait_for_cmd(&mut self, timeout: Duration) {
        match self.cmd_rx.recv_timeout(timeout) {
            Ok(WorkerCmd::Shutdown) => {
                self.stop_pulse_and_stream();
                self.interrupt.store(true, Ordering::Relaxed);
            }
            Ok(cmd) => self.handle_cmd(cmd),
            Err(mpsc::RecvTimeoutError::Timeout) => {}
            Err(mpsc::RecvTimeoutError::Disconnected) => {
                self.stop_pulse_and_stream();
                self.interrupt.store(true, Ordering::Relaxed);
            }
        }
    }

    /// Emits a rare discrete lifecycle/command event and wakes the Slint event loop.
    /// NEVER called from the 125 Hz live-stream path.
    fn emit(&self, evt: WorkerEvent) {
        let _ = self.evt_tx.send(evt);
        (self.wake_ui)();
    }

    fn update_status_snapshot<F: FnOnce(&mut StatusSnapshot)>(&self, f: F) {
        let mut snap = self
            .status_snapshot
            .lock()
            .unwrap_or_else(|e| e.into_inner());
        f(&mut snap);
        snap.updated_at_epoch_ms = now_epoch_ms();
    }

    fn open_selected_transport(
        &mut self,
    ) -> Result<HidrawTransport, supernova_core::error::CoreError> {
        let Some(ref sel) = self.selected_device else {
            return HidrawTransport::open_first_wait(GUI_LOCK_TIMEOUT);
        };
        let fleet = FleetRegistry::load_default().unwrap_or_default();
        let devs = discover_devices()?;
        let target = match resolve_target(&devs, Some(sel.as_str()), &fleet) {
            Ok(dev) => dev.clone(),
            Err(CoreError::DeviceNotFound) if devs.len() == 1 => {
                self.selected_device = None;
                devs[0].clone()
            }
            Err(err) => return Err(err),
        };
        HidrawTransport::open_with_lock_timeout(target, DEFAULT_TIMEOUT, GUI_LOCK_TIMEOUT)
    }

    fn ensure_transport(&mut self) -> Result<(), supernova_core::error::CoreError> {
        if self.transport.is_some() {
            return Ok(());
        }
        match self.open_selected_transport() {
            Ok(link) => {
                self.transport = Some(link);
                self.update_status_snapshot(|s| s.busy = true);
                Ok(())
            }
            Err(err) => Err(err),
        }
    }

    fn release_transport(&mut self) {
        if self.transport.take().is_some() {
            self.lease.mark_hw_applied(LiveStreamMode::Off);
            self.update_status_snapshot(|s| s.busy = false);
        }
    }

    fn release_transport_if_idle(&mut self) {
        if !should_hold_transport(self.lease.is_active(), self.pulse_deadline.is_some(), false) {
            self.release_transport();
        }
    }

    fn invalidate_active_cache(&mut self) {
        if let Some(mac) = self.active_mac {
            self.device_cache.invalidate(&mac);
        }
    }

    fn emit_disconnected(&mut self, reason: String) {
        self.session_connected = false;
        self.active_fw_compat = None;
        self.active_fw_str = None;
        self.active_mac = None;
        self.active_hidraw_path = None;
        self.active_usb_phys = None;
        self.allow_unverified_fw = false;
        self.release_transport();
        self.update_status_snapshot(clear_status_disconnected);
        let env = supernova_core::usb_env::probe_usbc_env();
        let hint =
            diagnose_disconnect_hint_with_env_at(Path::new("/sys/bus/usb/devices"), &env, &reason);
        self.emit(WorkerEvent::Disconnected { reason, hint });
    }

    fn handle_hotplug_changed(&mut self) {
        if self.demo {
            return;
        }
        let Ok(devs) = discover_devices() else {
            return;
        };
        if self.session_connected
            && let Some(active_path) = self.active_hidraw_path.clone()
            && !is_active_device_present(&active_path, self.active_usb_phys.as_deref(), &devs)
        {
            self.emit_disconnected(format!("Device unplugged ({})", active_path.display()));
        }
        let fleet = FleetRegistry::load_default().unwrap_or_default();
        self.emit(WorkerEvent::FleetChanged {
            devices: devs,
            fleet: Box::new(fleet),
        });
    }

    fn emit_err(&self, msg: impl Into<String>) {
        self.emit(WorkerEvent::Error {
            message: msg.into(),
        });
    }

    fn apply_hw_stream(&mut self, mode: LiveStreamMode) {
        self.apply_hw_stream_with_tx(mode, false);
    }

    fn apply_hw_stream_with_tx(&mut self, mode: LiveStreamMode, tx_active: bool) {
        let enable = !matches!(mode, LiveStreamMode::Off);
        if self.demo {
            self.lease.mark_hw_applied(mode);
            self.update_status_snapshot(|s| s.busy = enable);
            if let Ok(mut live) = self.live.lock() {
                if self.lease.is_active() {
                    live.on_stream_resumed(Instant::now());
                } else if tx_active {
                    live.pause_stream_for_tx();
                } else {
                    live.mark_stream_off();
                }
            }
            return;
        }

        if enable
            && self.session_connected
            && let Err(err) = self.ensure_transport()
        {
            self.lease.mark_hw_applied(LiveStreamMode::Off);
            if let Ok(mut live) = self.live.lock() {
                live.mark_stream_off();
            }
            if matches!(err, supernova_core::error::CoreError::DeviceNotFound) {
                self.emit_disconnected(format!("Device disconnected: {err}"));
            } else {
                self.emit_err(format!("Cannot start live stream: {err}"));
            }
            return;
        }

        if let Some(link) = self.transport.as_mut() {
            let wire_mode = StateReportMode::from(mode) as u8;
            if let Err(err) = link.request(AllowedOpcode::SetGamepadStateReport, &[wire_mode]) {
                self.lease.mark_hw_applied(LiveStreamMode::Off);
                if is_disconnect_error(&err) {
                    if let Ok(mut live) = self.live.lock() {
                        live.mark_stream_off();
                    }
                    self.emit_disconnected(format!("Device disconnected: {err}"));
                    return;
                }
                if enable {
                    self.emit_err(format!("Failed to toggle 0x0A/0x02 stream: {err}"));
                }
            } else {
                self.lease.mark_hw_applied(mode);
            }
        } else {
            self.lease.mark_hw_applied(LiveStreamMode::Off);
        }

        if !enable
            && !should_hold_transport(
                self.lease.is_active(),
                self.pulse_deadline.is_some(),
                tx_active,
            )
        {
            self.release_transport();
        }

        if let Ok(mut live) = self.live.lock() {
            if self.lease.is_active() {
                live.on_stream_resumed(Instant::now());
            } else if tx_active {
                live.pause_stream_for_tx();
            } else {
                live.mark_stream_off();
            }
        }
    }

    fn stop_pulse(&mut self) {
        self.pulse_deadline = None;
        if !self.demo
            && let Some(link) = self.transport.as_mut()
        {
            let _ = test_vibrate(link, 0, 0, 0, 0);
        }
        self.release_transport_if_idle();
    }

    fn stop_pulse_and_stream(&mut self) {
        self.pulse_deadline = None;
        if !self.demo
            && let Some(link) = self.transport.as_mut()
        {
            let _ = test_vibrate(link, 0, 0, 0, 0);
        }
        if let Some(target) = self.lease.begin_shutdown() {
            self.apply_hw_stream(target);
        } else if let Ok(mut live) = self.live.lock() {
            live.mark_stream_off();
        }
        self.release_transport();
    }

    fn with_paused_stream_for_write<F>(&mut self, f: F)
    where
        F: FnOnce(&mut HidrawTransport, &mut bool) -> Result<Option<WorkerEvent>, TxError>,
    {
        self.with_paused_stream_for_write_inner(true, f);
    }

    fn with_paused_stream_for_write_inner<F>(&mut self, mutates_config: bool, f: F)
    where
        F: FnOnce(&mut HidrawTransport, &mut bool) -> Result<Option<WorkerEvent>, TxError>,
    {
        if let Err(msg) = check_fw_write_gate(
            self.active_fw_compat,
            self.active_fw_str.as_deref(),
            self.allow_unverified_fw,
        ) {
            self.emit_err(msg);
            return;
        }
        self.with_paused_stream_inner(mutates_config, f);
    }

    /// Runs a config transaction with `0x0A/0x02 = Off` enforced by `StreamLease`,
    /// acquires `HidLock` on demand if idle, restores streaming if still desired,
    /// and releases `Transport` / `HidLock` again when returning to idle.
    fn with_paused_stream<F>(&mut self, f: F)
    where
        F: FnOnce(&mut HidrawTransport, &mut bool) -> Result<Option<WorkerEvent>, TxError>,
    {
        self.with_paused_stream_inner(false, f);
    }

    fn with_paused_stream_inner<F>(&mut self, mutates_config: bool, f: F)
    where
        F: FnOnce(&mut HidrawTransport, &mut bool) -> Result<Option<WorkerEvent>, TxError>,
    {
        if !self.session_connected {
            self.emit_err("No device connected");
            return;
        }
        if let Err(err) = self.ensure_transport() {
            if is_disconnect_error(&err) {
                self.emit_disconnected(format!("Device disconnected: {err}"));
            } else {
                self.emit_err(err.to_string());
            }
            return;
        }
        if let Some(off) = self.lease.begin_tx() {
            self.apply_hw_stream_with_tx(off, true);
            if !self.session_connected {
                let _ = self.lease.end_tx();
                return;
            }
        }
        let result = if let Some(link) = self.transport.as_mut() {
            f(link, &mut self.session_backup_done)
        } else {
            Err(TxError::Disconnected("Device disconnected".to_owned()))
        };
        match result {
            Ok(Some(evt)) => {
                if matches!(evt, WorkerEvent::OpOk { dirty: true, .. }) {
                    self.update_status_snapshot(|s| s.dirty_ram = true);
                }
                if should_invalidate_cache_after_event(mutates_config, &evt) {
                    self.invalidate_active_cache();
                }
                self.emit(evt);
            }
            Ok(None) => {
                if mutates_config {
                    self.invalidate_active_cache();
                }
            }
            Err(TxError::Disconnected(msg)) => {
                self.invalidate_active_cache();
                let _ = self.lease.end_tx();
                if let Ok(mut live) = self.live.lock() {
                    live.mark_stream_off();
                }
                self.emit_disconnected(msg);
                return;
            }
            Err(TxError::Other(msg)) => {
                self.invalidate_active_cache();
                self.emit_err(msg);
            }
        }
        if let Some(restore) = self.lease.end_tx()
            && self.transport.is_some()
        {
            self.apply_hw_stream(restore);
        }
        self.release_transport_if_idle();
    }

    fn sync_status_from_config(&self, cfg: &EditableConfig, dirty_ram: Option<bool>) {
        let vib_level = max_grip_vibration(cfg);
        self.update_status_snapshot(|s| {
            if !s.connected {
                return;
            }
            s.layout = Some(cfg.dpad.layout);
            s.brightness = Some(cfg.light_param.brightness.get());
            s.vibration_level = Some(vib_level);
            if let Some(dirty) = dirty_ram {
                s.dirty_ram = dirty;
            }
        });
    }

    fn handle_connect(&mut self) {
        if self.demo {
            let status = FullStatus {
                connection: ConnectionKind::WiredUsbC,
                device_info: DeviceInfo {
                    device_type: 3,
                    fw_major: 1,
                    fw_minor: 2,
                    fw_patch: 4,
                    mac: [0xDE, 0xAD, 0xBE, 0xEF, 0x00, 0x01],
                    battery_percent: None,
                    charging: true,
                    theme_id: 0,
                },
                dongle_version: None,
                dongle_mac: None,
                stick_trigger_cal_status: 1,
                gyro_cal_status: 1,
            };
            let cfg = EditableConfig::demo_default();
            self.session_connected = true;
            self.update_status_snapshot(|s| {
                s.connected = true;
                s.demo = true;
                s.busy = false;
                s.connection = Some(status.connection);
                s.battery_percent = status.device_info.battery_percent;
                s.charging = status.device_info.charging;
                s.pad_fw = Some(status.device_info.firmware_string());
                s.dongle_fw = None;
                s.layout = Some(cfg.dpad.layout);
                s.brightness = Some(cfg.light_param.brightness.get());
                s.vibration_level = Some(max_grip_vibration(&cfg));
                s.dirty_ram = false;
            });
            self.demo_start = Instant::now();
            self.emit(WorkerEvent::Connected {
                status,
                config: Box::new(cfg),
                demo: true,
            });
            if let Some(mode) = self.lease.set_desired(self.lease.desired) {
                self.apply_hw_stream(mode);
            } else {
                // Ensure demo starts streaming if desired was already set before connect.
                let eff = self.lease.effective_target();
                if eff != LiveStreamMode::Off {
                    self.apply_hw_stream(eff);
                }
            }
            return;
        }

        if let Some(off) = self.lease.begin_tx() {
            self.apply_hw_stream(off);
        }
        self.session_connected = false;
        self.active_fw_compat = None;
        self.active_fw_str = None;
        self.active_mac = None;
        self.active_hidraw_path = None;
        self.active_usb_phys = None;
        self.allow_unverified_fw = false;
        self.release_transport();
        self.session_backup_done = false;

        match self.open_selected_transport() {
            Ok(mut link) => {
                let _ = link.request(
                    AllowedOpcode::SetGamepadStateReport,
                    &[StateReportMode::Off as u8],
                );
                // `read_status` calls `GetDeviceInfo` -> `parse_device_info` -> `assert_is_super_nova`.
                let status = match read_status(&mut link) {
                    Ok(s) => s,
                    Err(err) => {
                        self.emit_disconnected(format!("Failed to read device status: {err}"));
                        let _ = self.lease.end_tx();
                        return;
                    }
                };
                let mac = status.device_info.mac;
                let (cfg, backup_done) = if let Some(cached) = self.device_cache.get(&mac) {
                    (cached.config.clone(), cached.backup_done)
                } else {
                    let snap = match read_snapshot(&mut link, true) {
                        Ok(b) => b,
                        Err(err) => {
                            self.emit_disconnected(format!(
                                "Failed to read config snapshot: {err}"
                            ));
                            let _ = self.lease.end_tx();
                            return;
                        }
                    };
                    let cfg = match EditableConfig::from_backup(&snap) {
                        Ok(c) => c,
                        Err(err) => {
                            self.emit_disconnected(format!(
                                "Failed to parse config snapshot: {err}"
                            ));
                            let _ = self.lease.end_tx();
                            return;
                        }
                    };
                    self.device_cache.insert(
                        mac,
                        CachedDeviceState {
                            config: cfg.clone(),
                            backup_done: false,
                        },
                    );
                    (cfg, false)
                };
                let fw_compat = evaluate_fw_compat(&status.device_info);
                let fw_str = status.device_info.firmware_string();
                let active_path = link.device().hidraw_path.clone();
                let active_phys = link.device().usb_phys.clone();
                let active_hidraw_str = active_path.display().to_string();
                let dongle_mac_str = status.dongle_mac.as_ref().map(format_mac);
                self.transport = Some(link);
                self.active_fw_compat = Some(fw_compat);
                self.active_fw_str = Some(fw_str);
                self.active_mac = Some(mac);
                self.active_hidraw_path = Some(active_path);
                self.active_usb_phys = active_phys.clone();
                self.session_backup_done = backup_done;
                self.allow_unverified_fw = false;
                self.session_connected = true;
                self.last_status_poll_at = Instant::now();
                let fleet = FleetRegistry::load_default().unwrap_or_default();
                let alias = fleet
                    .find_by_controller_mac(status.device_info.mac)
                    .map(|e| e.alias.clone());
                self.update_status_snapshot(|s| {
                    s.connected = true;
                    s.demo = false;
                    s.busy = true;
                    s.connection = Some(status.connection);
                    s.battery_percent = status.device_info.battery_percent;
                    s.charging = status.device_info.charging;
                    s.pad_fw = Some(status.device_info.firmware_string());
                    s.dongle_fw = status.dongle_version.map(|v| v.firmware_hex());
                    s.layout = Some(cfg.dpad.layout);
                    s.brightness = Some(cfg.light_param.brightness.get());
                    s.vibration_level = Some(max_grip_vibration(&cfg));
                    s.dirty_ram = false;
                    s.pad_mac = Some(status.device_info.mac_string());
                    s.alias = alias;
                    s.active_hidraw = Some(active_hidraw_str);
                    s.active_usb_phys = active_phys;
                    s.dongle_mac = dongle_mac_str;
                    s.fw_unverified = fw_compat.is_unverified();
                    s.devices.clear();
                });
                let discovered = discover_devices().unwrap_or_default();
                self.emit(WorkerEvent::FleetChanged {
                    devices: discovered,
                    fleet: Box::new(fleet),
                });
                self.emit(WorkerEvent::Connected {
                    status,
                    config: Box::new(cfg),
                    demo: false,
                });
                if let Some(restore) = self.lease.end_tx() {
                    self.apply_hw_stream(restore);
                }
                // Immediately release `HidrawTransport`/`HidLock` if no stream is active.
                self.release_transport_if_idle();
            }
            Err(err) => {
                let _ = self.lease.end_tx();
                self.emit_disconnected(format!("{err}"));
            }
        }
    }

    fn maybe_session_backup(
        link: &mut HidrawTransport,
        session_backup_done: &mut bool,
    ) -> Result<(), TxError> {
        if *session_backup_done {
            return Ok(());
        }
        let snap = read_snapshot(link, true).map_err(|e| tx_err("auto-backup read", e))?;
        let ts = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default()
            .as_secs();
        let dir = snap
            .pad_mac
            .as_deref()
            .and_then(|s| supernova_core::fleet::parse_mac_str(s).ok())
            .map_or_else(default_backup_dir, default_backup_dir_for_mac);
        let path = dir.join(format!("gui-session-{ts}.json"));
        save_backup_json(&path, &snap)
            .map_err(|e| TxError::Other(format!("auto-backup write: {e}")))?;
        *session_backup_done = true;
        Ok(())
    }

    fn write_opts() -> WriteOptions {
        WriteOptions {
            save: false,
            auto_backup: false,
        }
    }

    fn handle_cmd(&mut self, cmd: WorkerCmd) {
        match cmd {
            WorkerCmd::Connect => self.handle_connect(),
            WorkerCmd::SelectDevice(sel) => {
                self.selected_device = Some(sel);
                self.allow_unverified_fw = false;
                self.handle_connect();
            }
            WorkerCmd::SetAllowUnverifiedFw(allow) => {
                self.allow_unverified_fw = allow;
                self.emit(WorkerEvent::OpOk {
                    message: if allow {
                        "Writes unlocked for unverified FW (this session only)".to_owned()
                    } else {
                        "Writes locked for unverified FW".to_owned()
                    },
                    dirty: false,
                });
            }
            WorkerCmd::SetStreamMode(mode) => {
                let target = LiveStreamMode::from(mode);
                if let Some(next) = self.lease.set_desired(target) {
                    self.apply_hw_stream(next);
                }
            }
            WorkerCmd::Reload => {
                if self.demo {
                    self.emit(WorkerEvent::ConfigReloaded(Box::new(
                        EditableConfig::demo_default(),
                    )));
                    self.emit(WorkerEvent::OpOk {
                        message: "Reloaded demo defaults".to_owned(),
                        dirty: false,
                    });
                    return;
                }
                self.invalidate_active_cache();
                let mut new_cfg = None;
                self.with_paused_stream(|link, _| {
                    let snap = read_snapshot(link, true).map_err(|e| tx_err("Reload failed", e))?;
                    let cfg = EditableConfig::from_backup(&snap).map_err(TxError::Other)?;
                    new_cfg = Some(cfg.clone());
                    Ok(Some(WorkerEvent::ConfigReloaded(Box::new(cfg))))
                });
                if let Some(cfg) = new_cfg.as_ref() {
                    if let Some(mac) = self.active_mac {
                        self.device_cache.insert(
                            mac,
                            CachedDeviceState {
                                config: cfg.clone(),
                                backup_done: self.session_backup_done,
                            },
                        );
                    }
                    self.sync_status_from_config(cfg, Some(false));
                }
            }
            WorkerCmd::ApplyKeyMapping(km) => {
                if self.demo {
                    self.emit(WorkerEvent::OpOk {
                        message: format!("[demo] Updated key 0x{:02x} in RAM", km.source_key),
                        dirty: true,
                    });
                    return;
                }
                self.with_paused_stream_for_write(|link, backed_up| {
                    Self::maybe_session_backup(link, backed_up)?;
                    let res = update_key_mapping(link, km.source_key, Self::write_opts(), |dst| {
                        dst.toggle = km.toggle;
                        dst.turbo_mode = km.turbo_mode;
                        dst.turbo_times = km.turbo_times;
                        dst.mapping_type = km.mapping_type;
                        dst.count = km.count;
                        dst.codes = km.codes;
                        Ok(())
                    })
                    .map_err(|e| tx_err("Key mapping write failed", e))?;
                    Ok(Some(WorkerEvent::OpOk {
                        message: if res.changed {
                            format!("Applied key 0x{:02x} (RMW + read-back OK)", km.source_key)
                        } else {
                            format!("Key 0x{:02x} unchanged", km.source_key)
                        },
                        dirty: res.changed,
                    }))
                });
            }
            WorkerCmd::ApplyDpad(dp) => {
                if self.demo {
                    self.emit(WorkerEvent::OpOk {
                        message: "[demo] Updated D-pad & Layout in RAM".to_owned(),
                        dirty: true,
                    });
                    return;
                }
                let mut applied_layout = None;
                self.with_paused_stream_for_write(|link, backed_up| {
                    Self::maybe_session_backup(link, backed_up)?;
                    let res = update_dpad_param(link, Self::write_opts(), |dst| {
                        dst.dpad_type = dp.dpad_type;
                        dst.mode = dp.mode;
                        dst.layout = dp.layout;
                        dst.smart_start_stop = dp.smart_start_stop;
                        dst.fast_trigger = dp.fast_trigger;
                        Ok(())
                    })
                    .map_err(|e| tx_err("D-pad write failed", e))?;
                    applied_layout = Some(res.after.layout);
                    Ok(Some(WorkerEvent::OpOk {
                        message: "Applied D-pad & Layout (RMW + read-back OK)".to_owned(),
                        dirty: res.changed,
                    }))
                });
                if let Some(layout) = applied_layout {
                    self.update_status_snapshot(|s| {
                        if s.connected {
                            s.layout = Some(layout);
                        }
                    });
                }
            }
            WorkerCmd::ApplyMacro { key, steps } => {
                if self.demo {
                    self.emit(WorkerEvent::OpOk {
                        message: format!(
                            "[demo] Saved {} macro step(s) on 0x{key:02x}",
                            steps.len()
                        ),
                        dirty: true,
                    });
                    return;
                }
                self.with_paused_stream_for_write(|link, backed_up| {
                    Self::maybe_session_backup(link, backed_up)?;
                    replace_macro(link, key, &steps, Self::write_opts())
                        .map_err(|e| tx_err("Macro replace failed", e))?;
                    Ok(Some(WorkerEvent::OpOk {
                        message: format!("Applied {} macro step(s) on 0x{key:02x} OK", steps.len()),
                        dirty: true,
                    }))
                });
            }
            WorkerCmd::ClearMacro { key } => {
                if self.demo {
                    self.emit(WorkerEvent::OpOk {
                        message: format!("[demo] Cleared macro 0x{key:02x} (restored Self)"),
                        dirty: true,
                    });
                    return;
                }
                self.with_paused_stream_for_write(|link, backed_up| {
                    Self::maybe_session_backup(link, backed_up)?;
                    let rep = clear_macro(link, key, false, Self::write_opts())
                        .map_err(|e| tx_err("Clear macro failed", e))?;
                    Ok(Some(WorkerEvent::OpOk {
                        message: if rep.keymap_restored_to_self {
                            format!("Cleared macro 0x{key:02x} and restored Self mapping")
                        } else {
                            format!("Cleared macro 0x{key:02x}")
                        },
                        dirty: true,
                    }))
                });
            }
            WorkerCmd::ApplyStick { mapping, curve } => {
                if self.demo {
                    self.emit(WorkerEvent::OpOk {
                        message: format!("[demo] Updated stick {} in RAM", mapping.stick),
                        dirty: true,
                    });
                    return;
                }
                self.with_paused_stream_for_write(|link, backed_up| {
                    Self::maybe_session_backup(link, backed_up)?;
                    let c_res = update_stick_curve(link, curve.stick, Self::write_opts(), |dst| {
                        dst.shape = curve.shape;
                        dst.axis_ratio = curve.axis_ratio;
                        dst.points = curve.points;
                        dst.curve_type = curve.curve_type;
                        dst.curvature = curve.curvature;
                        Ok(())
                    })
                    .map_err(|e| tx_err("Stick curve write failed", e))?;
                    let m_res =
                        update_stick_mapping(link, mapping.stick, Self::write_opts(), |dst| {
                            dst.angle = mapping.angle;
                            dst.inner_trigger_range = mapping.inner_trigger_range;
                            dst.outer_trigger_range = mapping.outer_trigger_range;
                            dst.invert_x = mapping.invert_x;
                            dst.invert_y = mapping.invert_y;
                            dst.mode = mapping.mode;
                            dst.state = mapping.state;
                            dst.mouse_sens_x = mapping.mouse_sens_x;
                            dst.mouse_sens_y = mapping.mouse_sens_y;
                            dst.mouse_invert_x = mapping.mouse_invert_x;
                            dst.mouse_invert_y = mapping.mouse_invert_y;
                            Ok(())
                        })
                        .map_err(|e| tx_err("Stick mapping write failed", e))?;
                    let label = if mapping.stick == 0 { "Left" } else { "Right" };
                    Ok(Some(WorkerEvent::OpOk {
                        message: format!("Applied {label} Stick (RMW + read-back OK)"),
                        dirty: c_res.changed || m_res.changed,
                    }))
                });
            }
            WorkerCmd::ApplyTrigger(tp) => {
                if self.demo {
                    self.emit(WorkerEvent::OpOk {
                        message: format!(
                            "[demo] Updated trigger {} in RAM",
                            if tp.trigger == 0 { "LT" } else { "RT" }
                        ),
                        dirty: true,
                    });
                    return;
                }
                self.with_paused_stream_for_write(|link, backed_up| {
                    Self::maybe_session_backup(link, backed_up)?;
                    let res = update_trigger_param(link, tp.trigger, Self::write_opts(), |dst| {
                        dst.hair_mode = tp.hair_mode;
                        dst.hair_begin = tp.hair_begin;
                        dst.hair_end = tp.hair_end;
                        dst.points = tp.points;
                        dst.curve_type = tp.curve_type;
                        dst.curvature = tp.curvature;
                        Ok(())
                    })
                    .map_err(|e| tx_err("Trigger write failed", e))?;
                    let label = if tp.trigger == 0 { "LT" } else { "RT" };
                    Ok(Some(WorkerEvent::OpOk {
                        message: format!("Applied {label} (RMW + read-back OK)"),
                        dirty: res.changed,
                    }))
                });
            }
            WorkerCmd::ApplyMotion { mapping, curve } => {
                if self.demo {
                    self.emit(WorkerEvent::OpOk {
                        message: "[demo] Updated Motion/Gyro in RAM".to_owned(),
                        dirty: true,
                    });
                    return;
                }
                self.with_paused_stream_for_write(|link, backed_up| {
                    Self::maybe_session_backup(link, backed_up)?;
                    let c_res = update_motion_curve(link, Self::write_opts(), |dst| {
                        dst.axis_ratio = curve.axis_ratio;
                        dst.points = curve.points;
                        dst.curve_type = curve.curve_type;
                        dst.curvature = curve.curvature;
                        Ok(())
                    })
                    .map_err(|e| tx_err("Motion curve write failed", e))?;
                    let m_res = update_motion_mapping(link, Self::write_opts(), |dst| {
                        dst.angle = mapping.angle;
                        dst.output_trigger_range = mapping.output_trigger_range;
                        dst.mode = mapping.mode;
                        dst.sensor_type = mapping.sensor_type;
                        dst.shooting_mode = mapping.shooting_mode;
                        dst.key = mapping.key;
                        dst.trigger = mapping.trigger;
                        dst.stick_sens_x = mapping.stick_sens_x;
                        dst.stick_sens_y = mapping.stick_sens_y;
                        dst.invert_x = mapping.invert_x;
                        dst.invert_y = mapping.invert_y;
                        Ok(())
                    })
                    .map_err(|e| tx_err("Motion mapping write failed", e))?;
                    Ok(Some(WorkerEvent::OpOk {
                        message: "Applied Motion/Gyro (RMW + read-back OK)".to_owned(),
                        dirty: c_res.changed || m_res.changed,
                    }))
                });
            }
            WorkerCmd::ApplyVibrate(vib) => {
                if self.demo {
                    self.emit(WorkerEvent::OpOk {
                        message: "[demo] Updated vibration in RAM".to_owned(),
                        dirty: true,
                    });
                    return;
                }
                let mut applied_vib = None;
                self.with_paused_stream_for_write(|link, backed_up| {
                    Self::maybe_session_backup(link, backed_up)?;
                    let res = update_vibrate(link, Self::write_opts(), |dst| {
                        *dst = vib;
                        Ok(())
                    })
                    .map_err(|e| tx_err("Vibration write failed", e))?;
                    applied_vib = Some(res.after.left_grip.get().max(res.after.right_grip.get()));
                    Ok(Some(WorkerEvent::OpOk {
                        message: "Applied vibration (RMW + read-back OK)".to_owned(),
                        dirty: res.changed,
                    }))
                });
                if let Some(vib_level) = applied_vib {
                    self.update_status_snapshot(|s| {
                        if s.connected {
                            s.vibration_level = Some(vib_level);
                        }
                    });
                }
            }
            WorkerCmd::TestPulse { left, right } => {
                if self.demo {
                    self.pulse_deadline = Some(Instant::now() + TEST_PULSE_DURATION);
                    self.emit(WorkerEvent::OpOk {
                        message: format!("[demo] Test pulse L={left}% R={right}% (300 ms)"),
                        dirty: false,
                    });
                    return;
                }
                // Arm deadline before `with_paused_stream` so the transport lock stays held
                // until `stop_pulse()` sends 0/0/0/0 (zero unlock/relock bounce).
                self.pulse_deadline = Some(Instant::now() + TEST_PULSE_DURATION);
                let mut armed = false;
                self.with_paused_stream_for_write_inner(false, |link, _| {
                    test_vibrate(link, left, right, 0, 0)
                        .map_err(|e| tx_err("Test pulse failed", e))?;
                    armed = true;
                    Ok(Some(WorkerEvent::OpOk {
                        message: format!("Test pulse L={left}% R={right}% (auto-stop 300 ms)"),
                        dirty: false,
                    }))
                });
                if !armed {
                    self.pulse_deadline = None;
                    self.release_transport_if_idle();
                }
            }
            WorkerCmd::ApplyLightParam(lp) => {
                if self.demo {
                    self.emit(WorkerEvent::OpOk {
                        message: "[demo] Updated light animation in RAM".to_owned(),
                        dirty: true,
                    });
                    return;
                }
                let mut applied_lp = None;
                self.with_paused_stream_for_write(|link, backed_up| {
                    Self::maybe_session_backup(link, backed_up)?;
                    let res = update_light_param(link, Self::write_opts(), |dst| {
                        *dst = lp;
                        Ok(())
                    })
                    .map_err(|e| tx_err("Light param write failed", e))?;
                    applied_lp = Some(res.after.brightness.get());
                    Ok(Some(WorkerEvent::OpOk {
                        message: "Applied RGB animation (RMW + read-back OK)".to_owned(),
                        dirty: res.changed,
                    }))
                });
                if let Some(brightness) = applied_lp {
                    self.update_status_snapshot(|s| {
                        if s.connected {
                            s.brightness = Some(brightness);
                        }
                    });
                }
            }
            WorkerCmd::ApplyLightColor(lc) => {
                if self.demo {
                    self.emit(WorkerEvent::OpOk {
                        message: format!("[demo] Updated LED zone {} in RAM", lc.zone),
                        dirty: true,
                    });
                    return;
                }
                self.with_paused_stream_for_write(|link, backed_up| {
                    Self::maybe_session_backup(link, backed_up)?;
                    let res = update_light_color(link, lc.zone, Self::write_opts(), |dst| {
                        dst.leds = lc.leds;
                        Ok(())
                    })
                    .map_err(|e| tx_err(&format!("Light zone {} write failed", lc.zone), e))?;
                    Ok(Some(WorkerEvent::OpOk {
                        message: format!("Applied LED zone {} (RMW + read-back OK)", lc.zone),
                        dirty: res.changed,
                    }))
                });
            }
            WorkerCmd::SaveToPad => {
                if self.demo {
                    self.emit(WorkerEvent::SavedToPad);
                    return;
                }
                let mut saved_ok = false;
                self.with_paused_stream_for_write(|link, _| {
                    save_config_page(link).map_err(|e| tx_err("SaveConfigPage failed", e))?;
                    saved_ok = true;
                    Ok(Some(WorkerEvent::SavedToPad))
                });
                if saved_ok {
                    let saved_at = now_epoch_ms();
                    self.update_status_snapshot(|s| {
                        s.dirty_ram = false;
                        s.last_saved_epoch_ms = s.last_saved_epoch_ms.max(saved_at);
                    });
                }
            }
            WorkerCmd::SaveBackup(path) => {
                if self.demo {
                    let snap = EditableConfig::demo_default().snapshot;
                    match save_backup_json(&path, &snap) {
                        Ok(()) => self.emit(WorkerEvent::BackupSaved(path)),
                        Err(e) => self.emit_err(format!("Backup save failed: {e}")),
                    }
                    return;
                }
                self.with_paused_stream(|link, _| {
                    let snap =
                        read_snapshot(link, true).map_err(|e| tx_err("Backup read failed", e))?;
                    save_backup_json(&path, &snap)
                        .map_err(|e| TxError::Other(format!("Backup save failed: {e}")))?;
                    Ok(Some(WorkerEvent::BackupSaved(path)))
                });
            }
            WorkerCmd::PreviewRestore(path) => {
                self.preview_restore(&path);
            }
            WorkerCmd::RestoreBackup(path) => {
                if self.demo {
                    self.emit(WorkerEvent::Restored {
                        message: format!("[demo] Would restore {}", path.display()),
                        config: Box::new(EditableConfig::demo_default()),
                    });
                    return;
                }
                self.invalidate_active_cache();
                let mut restored_cfg = None;
                self.with_paused_stream_for_write(|link, _| {
                    let target = load_backup_json(&path)
                        .map_err(|e| TxError::Other(format!("Load backup failed: {e}")))?;
                    let opts = WriteOptions {
                        save: true,
                        auto_backup: true,
                    };
                    let report = restore_backup(link, &target, opts, false)
                        .map_err(|e| tx_err("Restore failed", e))?;
                    let fresh =
                        read_snapshot(link, true).map_err(|e| tx_err("Reload after restore", e))?;
                    let cfg = EditableConfig::from_backup(&fresh).map_err(TxError::Other)?;
                    restored_cfg = Some(cfg.clone());
                    Ok(Some(WorkerEvent::Restored {
                        message: format!(
                            "Restored {} changed block(s) ({} unchanged), saved={}",
                            report.changed_blocks.len(),
                            report.unchanged_blocks,
                            report.saved
                        ),
                        config: Box::new(cfg),
                    }))
                });
                if let Some(cfg) = restored_cfg.as_ref() {
                    if let Some(mac) = self.active_mac {
                        self.device_cache.insert(
                            mac,
                            CachedDeviceState {
                                config: cfg.clone(),
                                backup_done: self.session_backup_done,
                            },
                        );
                    }
                    self.sync_status_from_config(cfg, Some(false));
                    let saved_at = now_epoch_ms();
                    self.update_status_snapshot(|s| {
                        s.last_saved_epoch_ms = s.last_saved_epoch_ms.max(saved_at);
                    });
                }
            }
            WorkerCmd::CheckUpdate { force } => self.spawn_update_check(force),
            WorkerCmd::InstallUpdate { running_version } => {
                self.spawn_update_install(running_version);
            }
            WorkerCmd::HotplugChanged => self.handle_hotplug_changed(),
            WorkerCmd::Shutdown => {}
        }
    }

    fn spawn_update_check(&self, force: bool) {
        if self
            .update_busy
            .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
            .is_err()
        {
            return;
        }
        let busy = Arc::clone(&self.update_busy);
        let evt_tx = self.evt_tx.clone();
        let wake = Arc::clone(&self.wake_ui);
        let res = thread::Builder::new()
            .name("supernova-update-check".to_owned())
            .spawn(move || {
                struct ResetBusy(Arc<AtomicBool>);
                impl Drop for ResetBusy {
                    fn drop(&mut self) {
                        self.0.store(false, Ordering::Release);
                    }
                }
                let _guard = ResetBusy(busy);
                let (report, _) = check_for_updates(env!("CARGO_PKG_VERSION"), force);
                let _ = evt_tx.send(WorkerEvent::UpdateChecked {
                    report: Box::new(report),
                    silent: !force,
                });
                (wake)();
            });
        if let Err(err) = res {
            self.update_busy.store(false, Ordering::Release);
            if force {
                self.emit(WorkerEvent::UpdateCheckFailed {
                    message: format!("Failed to start update check: {err}"),
                });
            }
        }
    }

    fn spawn_update_install(&self, running_version: String) {
        if self
            .update_busy
            .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
            .is_err()
        {
            self.emit(WorkerEvent::UpdateInstallFinished(Err(
                "Another update operation is already in progress.".to_owned(),
            )));
            return;
        }
        let busy = Arc::clone(&self.update_busy);
        let evt_tx = self.evt_tx.clone();
        let wake = Arc::clone(&self.wake_ui);
        let res = thread::Builder::new()
            .name("supernova-update-install".to_owned())
            .spawn(move || {
                struct ResetBusy(Arc<AtomicBool>);
                impl Drop for ResetBusy {
                    fn drop(&mut self) {
                        self.0.store(false, Ordering::Release);
                    }
                }
                let _guard = ResetBusy(busy);
                let _ = evt_tx.send(WorkerEvent::UpdatePhase {
                    message: "Downloading, verifying SHA-256 & ZERO-GL, installing…".to_owned(),
                });
                (wake)();
                let outcome = execute_update(&running_version, false).map_err(|e| e.to_string());
                let _ = evt_tx.send(WorkerEvent::UpdateInstallFinished(outcome));
                (wake)();
            });
        if let Err(err) = res {
            self.update_busy.store(false, Ordering::Release);
            self.emit(WorkerEvent::UpdateInstallFinished(Err(format!(
                "Failed to start update installer: {err}"
            ))));
        }
    }

    fn preview_restore(&mut self, path: &Path) {
        let target = match load_backup_json(path) {
            Ok(b) => b,
            Err(e) => {
                self.emit_err(format!("Failed to load backup '{}': {e}", path.display()));
                return;
            }
        };
        if self.demo {
            let cur = EditableConfig::demo_default().snapshot;
            let diffs = diff_snapshots(&cur, &target);
            self.emit(WorkerEvent::RestorePreview {
                path: path.to_path_buf(),
                diffs,
            });
            return;
        }
        let path_buf = path.to_path_buf();
        self.with_paused_stream(|link, _| {
            let current =
                read_snapshot(link, true).map_err(|e| tx_err("Read current failed", e))?;
            let diffs = diff_snapshots(&current, &target);
            Ok(Some(WorkerEvent::RestorePreview {
                path: path_buf,
                diffs,
            }))
        });
    }

    fn poll_battery_heartbeat(&mut self) {
        self.last_status_poll_at = Instant::now();
        if let Some(target) = self.lease.begin_tx() {
            self.apply_hw_stream_with_tx(target, true);
        }
        let res = match self.transport.as_mut() {
            Some(link) => read_status(link),
            None => {
                if let Some(restore) = self.lease.end_tx() {
                    self.apply_hw_stream(restore);
                }
                return;
            }
        };
        match res {
            Ok(st) => {
                let pct = st.device_info.battery_percent;
                let charging = st.device_info.charging;
                self.update_status_snapshot(|s| {
                    if s.connected {
                        s.battery_percent = pct;
                        s.charging = charging;
                    }
                });
                self.emit(WorkerEvent::BatteryUpdated {
                    battery_percent: pct,
                    charging,
                });
            }
            Err(err) if is_disconnect_error(&err) => {
                let _ = self.lease.end_tx();
                self.emit_disconnected(format!("Battery heartbeat disconnect: {err}"));
                return;
            }
            Err(err) => {
                eprintln!("supernova-gui: battery heartbeat skipped ({err})");
            }
        }
        if let Some(restore) = self.lease.end_tx() {
            self.apply_hw_stream(restore);
        }
        self.release_transport_if_idle();
    }

    /// Reads 125 Hz `0x0A/0x03` report and writes directly to `SharedLiveState`.
    /// ZERO `invoke_from_event_loop` calls on this hot path!
    fn poll_hid_stream(&mut self) {
        let report = match self.transport.as_mut() {
            Some(link) => link.read_raw_report(STREAM_POLL_TIMEOUT),
            None => return,
        };
        match report {
            Ok(Some(raw)) => {
                if let Some(state) = parse_live_state(&raw) {
                    let now = Instant::now();
                    if let Ok(mut live) = self.live.lock() {
                        live.push_sample(state, Some(&raw), now);
                    }
                }
            }
            Ok(None) => {}
            Err(err) => {
                self.lease.mark_hw_applied(LiveStreamMode::Off);
                if let Ok(mut live) = self.live.lock() {
                    live.mark_stream_off();
                }
                self.emit_disconnected(format!("Stream read error (device unplugged?): {err}"));
            }
        }
    }

    /// Generates synthetic 125 Hz telemetry for `--demo`. ZERO `invoke_from_event_loop`!
    fn push_demo_sample(&mut self, now: Instant) {
        let t = now.duration_since(self.demo_start).as_secs_f32();
        let ls_x = (127.5 + (t * 2.1).cos() * 116.0).clamp(0.0, 255.0) as u8;
        let ls_y = (127.5 + (t * 2.1).sin() * 116.0).clamp(0.0, 255.0) as u8;
        let rs_x = (127.5 + (t * 1.3 + 0.8).cos() * 96.0).clamp(0.0, 255.0) as u8;
        let rs_y = (127.5 + (t * 1.9).sin() * 96.0).clamp(0.0, 255.0) as u8;
        let lt = (((t * 1.6).sin() * 0.5 + 0.5) * 255.0) as u8;
        let rt = (((t * 1.2 + 1.4).sin() * 0.5 + 0.5) * 255.0) as u8;
        let beat = (t * 1.5) as u32 % 4;
        let btn_b10 = match beat {
            0 => 1 << 1,              // A
            1 => 1 << 2,              // Y
            2 => (1 << 1) | (1 << 5), // A + LT
            _ => 0,
        };
        let btn_b13 = if beat == 2 { 1 << 0 } else { 0 }; // L4
        let sample = LiveState {
            ls_x,
            ls_y,
            rs_x,
            rs_y,
            lt,
            rt,
            btn_b10,
            btn_b11: if beat == 1 { 1 << 5 } else { 0 }, // Right
            btn_b12: 0,
            btn_b13,
            btn_b14: 0,
            accel: [
                ((t * 3.1).sin() * 2400.0) as i16,
                ((t * 2.3).cos() * 1800.0) as i16,
                (4096.0 + (t * 4.0).sin() * 900.0) as i16,
            ],
            gyro: [
                ((t * 4.4).sin() * 3200.0) as i16,
                ((t * 2.9).cos() * 2600.0) as i16,
                ((t * 5.2).sin() * 1400.0) as i16,
            ],
        };
        if let Ok(mut live) = self.live.lock() {
            live.push_sample(sample, None, now);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn should_hold_transport_releases_only_when_idle() {
        assert!(!should_hold_transport(false, false, false));
        assert!(should_hold_transport(true, false, false));
        assert!(should_hold_transport(false, true, false));
        assert!(should_hold_transport(false, false, true));
        assert!(should_hold_transport(true, true, false));
        assert!(should_hold_transport(true, false, true));
        assert!(should_hold_transport(false, true, true));
        assert!(should_hold_transport(true, true, true));
    }

    #[test]
    fn stream_lease_pause_keeps_transport_held_during_tx() {
        let mut lease = StreamLease::new();
        assert_eq!(
            lease.set_desired(LiveStreamMode::Raw),
            Some(LiveStreamMode::Raw)
        );
        lease.mark_hw_applied(LiveStreamMode::Raw);
        assert!(should_hold_transport(lease.is_active(), false, false));

        // Delta-1 regression guard: pausing stream for an active config tx drops `lease.is_active()`
        // to false while `tx_active == true` MUST keep the transport/HidLock alive until `end_tx()`.
        assert_eq!(lease.begin_tx(), Some(LiveStreamMode::Off));
        lease.mark_hw_applied(LiveStreamMode::Off);
        assert!(!lease.is_active());
        assert!(should_hold_transport(lease.is_active(), false, true));
        assert!(!should_hold_transport(lease.is_active(), false, false));

        assert_eq!(lease.end_tx(), Some(LiveStreamMode::Raw));
        lease.mark_hw_applied(LiveStreamMode::Raw);
        assert!(should_hold_transport(lease.is_active(), false, false));

        // Verify SharedLiveState lossless TX pause + resume behavior matching apply_hw_stream_with_tx.
        let mut live = SharedLiveState::default();
        let t0 = Instant::now();
        let sample = LiveState {
            ls_x: 128,
            ls_y: 128,
            rs_x: 128,
            rs_y: 128,
            lt: 0,
            rt: 0,
            btn_b10: 0,
            btn_b11: 0,
            btn_b12: 0,
            btn_b13: 0,
            btn_b14: 0,
            accel: [0; 3],
            gyro: [0; 3],
        };
        live.on_stream_resumed(t0);
        for i in 0..=16u64 {
            live.push_sample(sample, None, t0 + Duration::from_millis(i * 8));
        }
        assert_eq!(live.diag_intervals.active_len(), 16);
        assert!((live.hz_estimate - 125.0).abs() < 0.1);
        live.pause_stream_for_tx();
        assert!(!live.stream_active);
        assert_eq!(live.diag_intervals.active_len(), 16);
        assert!((live.hz_estimate - 125.0).abs() < 0.1);
        live.on_stream_resumed(t0 + Duration::from_millis(300));
        assert!(live.stream_active);
        live.push_sample(sample, None, t0 + Duration::from_millis(302));
        assert_eq!(live.diag_intervals.idle_gaps(), 0);
        live.mark_stream_off();
        assert!(!live.stream_active);
        assert_eq!(live.diag_intervals.active_len(), 0);

        assert_eq!(
            lease.set_desired(LiveStreamMode::Off),
            Some(LiveStreamMode::Off)
        );
        lease.mark_hw_applied(LiveStreamMode::Off);
        assert!(!should_hold_transport(lease.is_active(), false, false));

        // Direct WorkerRunner::apply_hw_stream_with_tx test in demo mode.
        static TEST_INTERRUPT: AtomicBool = AtomicBool::new(false);
        let (_cmd_tx, cmd_rx) = mpsc::channel();
        let (evt_tx, _evt_rx) = mpsc::channel();
        let live_arc = Arc::new(Mutex::new(SharedLiveState::default()));
        let snap_arc = Arc::new(Mutex::new(StatusSnapshot::default()));
        let mut runner = WorkerRunner {
            cmd_rx,
            evt_tx,
            live: Arc::clone(&live_arc),
            status_snapshot: snap_arc,
            interrupt: &TEST_INTERRUPT,
            wake_ui: Arc::new(|| {}),
            demo: true,
            selected_device: None,
            active_fw_compat: None,
            active_fw_str: None,
            active_mac: None,
            active_hidraw_path: None,
            active_usb_phys: None,
            allow_unverified_fw: false,
            session_connected: true,
            transport: None,
            lease: StreamLease::new(),
            session_backup_done: false,
            device_cache: DeviceStateCache::default(),
            update_busy: Arc::new(AtomicBool::new(false)),
            pulse_deadline: None,
            last_status_poll_at: Instant::now(),
            demo_start: Instant::now(),
            last_demo_tick: Instant::now(),
        };
        runner.apply_hw_stream_with_tx(LiveStreamMode::Raw, false);
        assert!(runner.lease.is_active());
        assert!(live_arc.lock().expect("live").stream_active);
        {
            let mut l = live_arc.lock().expect("live");
            for i in 0..=10u64 {
                l.push_sample(sample, None, t0 + Duration::from_millis(i * 8));
            }
        }
        runner.apply_hw_stream_with_tx(LiveStreamMode::Off, true);
        assert!(!runner.lease.is_active());
        {
            let l = live_arc.lock().expect("live");
            assert!(!l.stream_active);
            assert_eq!(l.diag_intervals.active_len(), 10);
        }
        runner.apply_hw_stream_with_tx(LiveStreamMode::Raw, false);
        assert!(live_arc.lock().expect("live").stream_active);
        runner.apply_hw_stream_with_tx(LiveStreamMode::Off, false);
        {
            let l = live_arc.lock().expect("live");
            assert!(!l.stream_active);
            assert_eq!(l.diag_intervals.active_len(), 0);
        }
    }

    #[test]
    fn stream_lease_enforces_off_on_tx_and_shutdown() {
        let mut lease = StreamLease::new();
        assert_eq!(lease.effective_target(), LiveStreamMode::Off);

        // Enter live tab (Raw).
        assert_eq!(
            lease.set_desired(LiveStreamMode::Raw),
            Some(LiveStreamMode::Raw)
        );
        lease.mark_hw_applied(LiveStreamMode::Raw);
        assert!(lease.is_active());

        // Switching Raw -> Mapped while active.
        assert_eq!(
            lease.set_desired(LiveStreamMode::Mapped),
            Some(LiveStreamMode::Mapped)
        );
        lease.mark_hw_applied(LiveStreamMode::Mapped);

        // Config transaction forces Off and restores Mapped afterwards.
        assert_eq!(lease.begin_tx(), Some(LiveStreamMode::Off));
        lease.mark_hw_applied(LiveStreamMode::Off);
        assert!(!lease.is_active());
        assert_eq!(lease.end_tx(), Some(LiveStreamMode::Mapped));
        lease.mark_hw_applied(LiveStreamMode::Mapped);

        // Leaving live tab sends Off.
        assert_eq!(
            lease.set_desired(LiveStreamMode::Off),
            Some(LiveStreamMode::Off)
        );
        lease.mark_hw_applied(LiveStreamMode::Off);
        assert!(!lease.is_active());

        // Re-enter then shutdown irreversibly forces Off.
        assert_eq!(
            lease.set_desired(LiveStreamMode::Raw),
            Some(LiveStreamMode::Raw)
        );
        lease.mark_hw_applied(LiveStreamMode::Raw);
        assert_eq!(lease.begin_shutdown(), Some(LiveStreamMode::Off));
        lease.mark_hw_applied(LiveStreamMode::Off);
        assert_eq!(lease.set_desired(LiveStreamMode::Raw), None);
        assert_eq!(lease.effective_target(), LiveStreamMode::Off);
    }

    #[test]
    fn disconnect_error_detection_and_snapshot_clear() {
        assert!(is_disconnect_error(&CoreError::DeviceNotFound));
        assert!(is_disconnect_error(&CoreError::Io {
            context: "write".to_owned(),
            source: std::io::Error::from(std::io::ErrorKind::BrokenPipe),
        }));
        assert!(is_disconnect_error(&CoreError::Io {
            context: "read".to_owned(),
            source: std::io::Error::from(std::io::ErrorKind::UnexpectedEof),
        }));
        assert!(!is_disconnect_error(&CoreError::DeviceBusy {
            waited_ms: 0
        }));
        assert!(!is_disconnect_error(&CoreError::Timeout {
            group: 0x09,
            op: 0x01,
            timeout_ms: 800,
        }));
        assert!(!is_disconnect_error(&CoreError::Io {
            context: "open".to_owned(),
            source: std::io::Error::from(std::io::ErrorKind::PermissionDenied),
        }));

        let mut snap = StatusSnapshot {
            connected: true,
            demo: false,
            busy: true,
            connection: Some(ConnectionKind::Dongle24Ghz),
            battery_percent: Some(65),
            charging: true,
            pad_fw: Some("V1.2.4".to_owned()),
            dongle_fw: Some("0250917A".to_owned()),
            layout: Some(supernova_core::model::DpadLayout::BayxSwitch),
            brightness: Some(50),
            vibration_level: Some(100),
            dirty_ram: true,
            last_saved_epoch_ms: 5000,
            updated_at_epoch_ms: 6000,
            active_hidraw: Some("/dev/hidraw5".to_owned()),
            active_usb_phys: Some("usb-0/input1".to_owned()),
            dongle_mac: Some("10:20:30:40:50:60".to_owned()),
            fw_unverified: true,
            ..StatusSnapshot::default()
        };
        clear_status_disconnected(&mut snap);
        assert!(!snap.connected);
        assert!(!snap.busy);
        assert_eq!(snap.connection, None);
        assert_eq!(snap.battery_percent, None);
        assert!(!snap.charging);
        assert_eq!(snap.pad_fw, None);
        assert_eq!(snap.dongle_fw, None);
        assert_eq!(snap.layout, None);
        assert_eq!(snap.brightness, None);
        assert_eq!(snap.vibration_level, None);
        assert!(!snap.dirty_ram);
        assert_eq!(snap.active_hidraw, None);
        assert_eq!(snap.active_usb_phys, None);
        assert_eq!(snap.dongle_mac, None);
        assert!(!snap.fw_unverified);
        assert_eq!(snap.last_saved_epoch_ms, 5000);

        assert!(!should_poll_battery_heartbeat(
            false,
            false,
            true,
            BATTERY_HEARTBEAT_INTERVAL
        ));
        assert!(!should_poll_battery_heartbeat(
            true,
            true,
            true,
            BATTERY_HEARTBEAT_INTERVAL
        ));
        assert!(!should_poll_battery_heartbeat(
            true,
            false,
            false,
            BATTERY_HEARTBEAT_INTERVAL
        ));
        assert!(!should_poll_battery_heartbeat(
            true,
            false,
            true,
            BATTERY_HEARTBEAT_INTERVAL - Duration::from_millis(1)
        ));
        assert!(should_poll_battery_heartbeat(
            true,
            false,
            true,
            BATTERY_HEARTBEAT_INTERVAL
        ));
    }

    #[test]
    fn check_fw_write_gate_blocks_unverified_until_unlocked() {
        assert!(check_fw_write_gate(None, None, false).is_ok());
        assert!(
            check_fw_write_gate(Some(FirmwareCompat::FullVerified), Some("V1.2.4"), false).is_ok()
        );
        assert!(
            check_fw_write_gate(Some(FirmwareCompat::ReadVerified), Some("V1.1.9"), false).is_ok()
        );
        let err = check_fw_write_gate(Some(FirmwareCompat::UnverifiedOlder), Some("V1.1.8"), false)
            .expect_err("must block unverified FW by default");
        assert!(err.contains("V1.1.8"));
        assert!(err.contains("Allow writes"));
        assert!(
            check_fw_write_gate(Some(FirmwareCompat::UnverifiedOlder), Some("V1.1.8"), true)
                .is_ok()
        );
    }

    #[test]
    fn device_state_cache_hit_miss_and_invalidation() {
        let mut cache = DeviceStateCache::default();
        let mac_zero = [0_u8; 6];
        let mac_a = [0x02, 0x00, 0x00, 0x00, 0x00, 0x01];
        let mac_b = [0x02, 0x00, 0x00, 0x00, 0x00, 0x02];
        assert!(cache.get(&mac_a).is_none());

        // All-zero MAC is rejected fail-closed to prevent cross-controller aliasing.
        cache.insert(
            mac_zero,
            CachedDeviceState {
                config: EditableConfig::demo_default(),
                backup_done: true,
            },
        );
        assert!(cache.get(&mac_zero).is_none());
        assert!(!cache.invalidate(&mac_zero));

        cache.insert(
            mac_a,
            CachedDeviceState {
                config: EditableConfig::demo_default(),
                backup_done: true,
            },
        );
        assert!(cache.get(&mac_a).is_some_and(|c| c.backup_done));
        assert!(cache.get(&mac_b).is_none());
        assert!(!cache.invalidate(&mac_b));
        assert!(cache.invalidate(&mac_a));
        assert!(cache.get(&mac_a).is_none());
    }

    #[test]
    fn cache_invalidation_covers_mutating_writes_even_when_not_dirty() {
        let dirty_ok = WorkerEvent::OpOk {
            message: "changed".to_owned(),
            dirty: true,
        };
        let clean_ok = WorkerEvent::OpOk {
            message: "unchanged".to_owned(),
            dirty: false,
        };
        assert!(should_invalidate_cache_after_event(true, &clean_ok));
        assert!(should_invalidate_cache_after_event(true, &dirty_ok));
        assert!(should_invalidate_cache_after_event(
            true,
            &WorkerEvent::SavedToPad
        ));
        assert!(!should_invalidate_cache_after_event(false, &clean_ok));
        assert!(should_invalidate_cache_after_event(false, &dirty_ok));
        assert!(!should_invalidate_cache_after_event(
            false,
            &WorkerEvent::SavedToPad
        ));
        assert!(!should_invalidate_cache_after_event(
            false,
            &WorkerEvent::BackupSaved(std::path::PathBuf::from("/tmp/b.json"))
        ));

        let mut cache = DeviceStateCache::default();
        let mac = [0x02, 0x00, 0x00, 0x00, 0x00, 0x09];
        cache.insert(
            mac,
            CachedDeviceState {
                config: EditableConfig::demo_default(),
                backup_done: true,
            },
        );
        if should_invalidate_cache_after_event(false, &clean_ok) {
            cache.invalidate(&mac);
        }
        assert!(
            cache.get(&mac).is_some(),
            "non-mutating TestPulse (dirty: false) must preserve cache"
        );
        if should_invalidate_cache_after_event(true, &clean_ok) {
            cache.invalidate(&mac);
        }
        assert!(
            cache.get(&mac).is_none(),
            "mutating write (dirty: false) must invalidate cache"
        );
    }

    #[test]
    fn active_device_presence_checks_path_and_phys() {
        let dev0 = DiscoveredDevice {
            hidraw_path: PathBuf::from("/dev/hidraw0"),
            pid: supernova_core::PID_WIRED,
            kind: ConnectionKind::WiredUsbC,
            usb_serial: None,
            usb_phys: Some("usb-0000:00:14.0-1/input3".to_owned()),
        };
        let dev1 = DiscoveredDevice {
            hidraw_path: PathBuf::from("/dev/hidraw1"),
            pid: supernova_core::PID_DONGLE,
            kind: ConnectionKind::Dongle24Ghz,
            usb_serial: None,
            usb_phys: Some("usb-0000:00:14.0-2/input3".to_owned()),
        };
        let devs = [dev0, dev1];

        assert!(is_active_device_present(
            Path::new("/dev/hidraw0"),
            Some("usb-0000:00:14.0-1/input3"),
            &devs
        ));
        assert!(is_active_device_present(
            Path::new("/dev/hidraw1"),
            None,
            &devs
        ));
        // Path reused by a different physical port must be treated as disconnected.
        assert!(!is_active_device_present(
            Path::new("/dev/hidraw0"),
            Some("usb-0000:00:14.0-9/input3"),
            &devs
        ));
        assert!(!is_active_device_present(
            Path::new("/dev/hidraw2"),
            None,
            &devs
        ));
        assert!(!is_active_device_present(
            Path::new("/dev/hidraw0"),
            None,
            &[]
        ));
    }
}
