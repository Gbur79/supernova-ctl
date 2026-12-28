//! ZERO-GL Multi-SNI StatusNotifierItem tray daemon for the GameSir Super Nova (`T4NPro`).

#![forbid(unsafe_code)]

mod backend;
mod icon;
mod state;
mod tray;

use std::collections::{BTreeMap, BTreeSet};
use std::env;
use std::fs::{File, TryLockError};
use std::path::PathBuf;
use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, RecvTimeoutError};
use std::sync::{Arc, Condvar, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use ksni::blocking::{Handle, TrayMethods};
use supernova_core::fleet::FleetRegistry;
use supernova_core::hotplug::{
    DEFAULT_HOTPLUG_DEBOUNCE, HidrawWatcher, HotplugWaitOutcome, HotplugWaker,
};
use supernova_core::ipc::{current_euid, gui_socket_path, now_epoch_ms, tray_lock_path};
use supernova_core::ops::{install_interrupt_handler, open_owner_lock_file};
use supernova_core::update::{
    check_for_updates, default_prefs_path, is_update_disabled_by_env, now_epoch_secs,
    read_update_prefs_at,
};

use crate::backend::{
    ActionOutcome, LivePollPort, PollOutcome, apply_brightness_ram, apply_layout_ram,
    apply_vibration_ram, commit_save_to_pad, identify_pad, open_or_spawn_gui_for_device,
    poll_with_fallback_mode, send_notification,
};
use crate::state::{
    FleetAlertTracker, MenuAction, TraySnapshot, build_assigned_pads,
    carry_forward_busy_device_telemetry, collect_pad_meta, extract_available_update,
    format_battery_alert, is_busy_mode, next_poll_interval, should_poll_update_cache,
    watcher_backoff_delay,
};
use crate::tray::{IdleTray, PadTray};

const STOP_SLICE: Duration = Duration::from_millis(200);
const WATCHER_STABLE_RESET: Duration = Duration::from_secs(30);

type SharedSnapshot = Arc<(Mutex<(u64, TraySnapshot)>, Condvar)>;

struct IdleHandle {
    started: Instant,
    handle: Handle<IdleTray>,
    last_busy: bool,
    last_access_hint: Option<String>,
    last_error: Option<String>,
    last_available_update: Option<String>,
}

struct PadHandle {
    started: Instant,
    handle: Handle<PadTray>,
    last_pad: crate::state::AssignedPad,
    last_demo: bool,
    last_error: Option<String>,
    last_available_update: Option<String>,
}

struct TrayManager {
    idle: Option<IdleHandle>,
    pads: BTreeMap<u8, PadHandle>,
    action_tx: mpsc::Sender<MenuAction>,
    backoff_attempt: usize,
    retry_after: Option<Instant>,
}

impl TrayManager {
    fn new(action_tx: mpsc::Sender<MenuAction>) -> Self {
        Self {
            idle: None,
            pads: BTreeMap::new(),
            action_tx,
            backoff_attempt: 0,
            retry_after: None,
        }
    }

    fn shutdown_all(&mut self) {
        if let Some(entry) = self.idle.take()
            && !entry.handle.is_closed()
        {
            entry.handle.shutdown().wait();
        }
        let handles = std::mem::take(&mut self.pads);
        for (_, entry) in handles {
            if !entry.handle.is_closed() {
                entry.handle.shutdown().wait();
            }
        }
    }

    fn record_failure(&mut self, msg: String) {
        let delay = watcher_backoff_delay(self.backoff_attempt);
        self.backoff_attempt = self.backoff_attempt.saturating_add(1);
        self.retry_after = Some(Instant::now() + delay);
        eprintln!("supernova-tray: {msg}, retrying in {}s", delay.as_secs());
    }

    fn can_spawn(&self) -> bool {
        self.retry_after.is_none_or(|t| Instant::now() >= t)
    }

    fn sync(&mut self, snapshot: &TraySnapshot) {
        let mut saw_unexpected_close = false;
        if let Some(ref entry) = self.idle
            && entry.handle.is_closed()
        {
            if entry.started.elapsed() >= WATCHER_STABLE_RESET {
                self.backoff_attempt = 0;
            }
            self.idle = None;
            saw_unexpected_close = true;
        }
        let closed_slots: Vec<u8> = self
            .pads
            .iter()
            .filter_map(|(&slot, e)| e.handle.is_closed().then_some(slot))
            .collect();
        for slot in closed_slots {
            if let Some(entry) = self.pads.remove(&slot)
                && entry.started.elapsed() >= WATCHER_STABLE_RESET
            {
                self.backoff_attempt = 0;
            }
            saw_unexpected_close = true;
        }
        if saw_unexpected_close {
            self.record_failure("tray handle closed unexpectedly".to_owned());
        }

        let assigned = build_assigned_pads(snapshot);

        if assigned.is_empty() {
            let old_pads = std::mem::take(&mut self.pads);
            for (_, entry) in old_pads {
                if !entry.handle.is_closed() {
                    entry.handle.shutdown().wait();
                }
            }
            if let Some(ref mut entry) = self.idle {
                if entry.last_busy != snapshot.busy
                    || entry.last_access_hint != snapshot.access_hint
                    || entry.last_error != snapshot.last_error
                    || entry.last_available_update != snapshot.available_update
                {
                    entry.last_busy = snapshot.busy;
                    entry.last_access_hint = snapshot.access_hint.clone();
                    entry.last_error = snapshot.last_error.clone();
                    entry.last_available_update = snapshot.available_update.clone();
                    let next = snapshot.clone();
                    let _ = entry.handle.update(move |t| t.state = next);
                }
            } else if self.can_spawn() {
                let item = IdleTray::new(snapshot.clone(), self.action_tx.clone());
                match item.assume_sni_available(true).spawn() {
                    Ok(handle) => {
                        self.idle = Some(IdleHandle {
                            started: Instant::now(),
                            handle,
                            last_busy: snapshot.busy,
                            last_access_hint: snapshot.access_hint.clone(),
                            last_error: snapshot.last_error.clone(),
                            last_available_update: snapshot.available_update.clone(),
                        });
                        self.retry_after = None;
                    }
                    Err(err) => {
                        self.record_failure(format!("D-Bus/SNI idle init failed ({err})"));
                    }
                }
            }
            return;
        }

        if let Some(entry) = self.idle.take()
            && !entry.handle.is_closed()
        {
            entry.handle.shutdown().wait();
        }

        let active_slots: BTreeSet<u8> = assigned.iter().map(|p| p.slot).collect();
        let stale_slots: Vec<u8> = self
            .pads
            .keys()
            .copied()
            .filter(|s| !active_slots.contains(s))
            .collect();
        for slot in stale_slots {
            if let Some(entry) = self.pads.remove(&slot)
                && !entry.handle.is_closed()
            {
                entry.handle.shutdown().wait();
            }
        }

        let demo = snapshot.demo;
        let available_update = snapshot.available_update.clone();
        for pad in assigned {
            let slot = pad.slot;
            let last_error = snapshot.last_error.clone();
            if let Some(entry) = self.pads.get_mut(&slot) {
                if entry.last_pad != pad
                    || entry.last_demo != demo
                    || entry.last_error != last_error
                    || entry.last_available_update != available_update
                {
                    entry.last_pad = pad.clone();
                    entry.last_demo = demo;
                    entry.last_error = last_error.clone();
                    entry.last_available_update = available_update.clone();
                    let upd = available_update.clone();
                    let _ = entry
                        .handle
                        .update(move |t| t.apply_update(pad, demo, last_error, upd));
                }
            } else if self.can_spawn() {
                let item = PadTray::new(
                    pad.clone(),
                    demo,
                    last_error.clone(),
                    available_update.clone(),
                    self.action_tx.clone(),
                );
                match item.assume_sni_available(true).spawn() {
                    Ok(handle) => {
                        self.pads.insert(
                            slot,
                            PadHandle {
                                started: Instant::now(),
                                handle,
                                last_pad: pad,
                                last_demo: demo,
                                last_error,
                                last_available_update: available_update.clone(),
                            },
                        );
                        self.retry_after = None;
                    }
                    Err(err) => {
                        self.record_failure(format!("D-Bus/SNI pad-{slot} init failed ({err})"));
                        break;
                    }
                }
            }
        }
    }
}

fn main() -> ExitCode {
    let mut args = env::args().skip(1);
    if let Some(arg) = args.next() {
        match arg.as_str() {
            "-h" | "--help" => {
                println!(
                    "supernova-tray {}\nZERO-GL Multi-SNI StatusNotifierItem tray for GameSir Super Nova (T4NPro).\n\nUsage:\n  supernova-tray\n  supernova-tray --help\n  supernova-tray --version",
                    env!("CARGO_PKG_VERSION")
                );
                return ExitCode::SUCCESS;
            }
            "-V" | "--version" => {
                println!("supernova-tray {}", env!("CARGO_PKG_VERSION"));
                return ExitCode::SUCCESS;
            }
            other => {
                eprintln!("supernova-tray: unknown option '{other}' (try --help)");
                return ExitCode::from(2);
            }
        }
    }

    if current_euid() == 0 {
        eprintln!("supernova-tray: refusing to run as root (euid == 0)");
        return ExitCode::FAILURE;
    }

    let _tray_lock = match acquire_tray_single_instance() {
        Ok(Some(lock)) => lock,
        Ok(None) => {
            eprintln!("supernova-tray: another instance is already running");
            return ExitCode::SUCCESS;
        }
        Err(err) => {
            eprintln!("supernova-tray: {err}");
            return ExitCode::FAILURE;
        }
    };

    let sock_path = match gui_socket_path() {
        Ok(p) => p,
        Err(err) => {
            eprintln!("supernova-tray: {err}");
            return ExitCode::FAILURE;
        }
    };

    let sig_stop = match install_interrupt_handler() {
        Ok(flag) => flag,
        Err(err) => {
            eprintln!("supernova-tray: failed to install signal handler: {err}");
            return ExitCode::FAILURE;
        }
    };

    let quit_flag = Arc::new(AtomicBool::new(false));
    let shared_state: SharedSnapshot =
        Arc::new((Mutex::new((0_u64, TraySnapshot::default())), Condvar::new()));
    let (action_tx, action_rx) = mpsc::channel::<MenuAction>();

    let worker_state = Arc::clone(&shared_state);
    let worker_quit = Arc::clone(&quit_flag);
    let hotplug_action_tx = action_tx.clone();
    let worker = thread::Builder::new()
        .name("tray-worker".to_owned())
        .spawn(move || {
            run_worker(
                sock_path,
                hotplug_action_tx,
                action_rx,
                worker_state,
                sig_stop,
                worker_quit,
            );
        });
    let worker = match worker {
        Ok(h) => h,
        Err(err) => {
            eprintln!("supernova-tray: failed to spawn worker thread: {err}");
            return ExitCode::FAILURE;
        }
    };

    run_watcher_loop(&shared_state, action_tx, sig_stop, &quit_flag);

    quit_flag.store(true, Ordering::Release);
    let _ = worker.join();
    ExitCode::SUCCESS
}

fn acquire_tray_single_instance() -> Result<Option<File>, String> {
    let lock_path: PathBuf = tray_lock_path().map_err(|e| e.to_string())?;
    let file = open_owner_lock_file(&lock_path)
        .map_err(|e| format!("failed to open single-instance lock: {e}"))?;
    match file.try_lock() {
        Ok(()) => Ok(Some(file)),
        Err(TryLockError::WouldBlock) => Ok(None),
        Err(TryLockError::Error(err)) => Err(format!("single-instance flock failed: {err}")),
    }
}

fn is_stopping(sig_stop: &AtomicBool, quit_flag: &AtomicBool) -> bool {
    sig_stop.load(Ordering::Relaxed) || quit_flag.load(Ordering::Relaxed)
}

fn run_watcher_loop(
    shared_state: &SharedSnapshot,
    action_tx: mpsc::Sender<MenuAction>,
    sig_stop: &AtomicBool,
    quit_flag: &AtomicBool,
) {
    let mut manager = TrayManager::new(action_tx);
    let (lock, cvar) = &**shared_state;
    let mut last_rev: u64 = 0;

    while !is_stopping(sig_stop, quit_flag) {
        let (rev, snapshot) = lock.lock().map_or_else(
            |_| (last_rev, TraySnapshot::default()),
            |g| (g.0, g.1.clone()),
        );
        last_rev = rev;
        manager.sync(&snapshot);

        if is_stopping(sig_stop, quit_flag) {
            break;
        }
        if let Ok(guard) = lock.lock() {
            if guard.0 == last_rev && !is_stopping(sig_stop, quit_flag) {
                let _ = cvar.wait_timeout(guard, STOP_SLICE);
            }
        } else {
            thread::sleep(STOP_SLICE);
        }
    }

    manager.shutdown_all();
}

fn push_snapshot(shared_state: &SharedSnapshot, snapshot: &TraySnapshot) {
    let (lock, cvar) = &**shared_state;
    if let Ok(mut guard) = lock.lock() {
        guard.0 = guard.0.wrapping_add(1);
        guard.1 = snapshot.clone();
        cvar.notify_one();
    }
}

fn resolve_pad_gui_selector(state: &TraySnapshot, device_id: &str) -> Option<String> {
    build_assigned_pads(state)
        .into_iter()
        .find(|p| p.device.id == device_id)
        .and_then(|p| p.gui_selector)
}

fn resolve_pad_write_target(state: &TraySnapshot, device_id: &str) -> Option<String> {
    state
        .target_selectors
        .get(device_id)
        .cloned()
        .or_else(|| Some(device_id.to_owned()))
}

fn resolve_pad_accent(state: &TraySnapshot, device_id: &str) -> [u8; 3] {
    build_assigned_pads(state)
        .into_iter()
        .find(|p| p.device.id == device_id)
        .map_or([0x38, 0xBD, 0xF8], |p| p.accent_rgb)
}

fn spawn_hotplug_thread(
    action_tx: mpsc::Sender<MenuAction>,
    stop_flag: Arc<AtomicBool>,
) -> Option<(HotplugWaker, thread::JoinHandle<()>)> {
    let watcher = match HidrawWatcher::new() {
        Ok(w) => w,
        Err(err) => {
            eprintln!(
                "supernova-tray: hotplug watcher unavailable ({err}); falling back to timer polling"
            );
            return None;
        }
    };
    let waker = watcher.waker();
    let join = thread::Builder::new()
        .name("tray-hotplug".to_owned())
        .spawn(move || {
            while !stop_flag.load(Ordering::Acquire) {
                match watcher.wait_event(Duration::from_secs(60), DEFAULT_HOTPLUG_DEBOUNCE) {
                    HotplugWaitOutcome::Changed => {
                        if stop_flag.load(Ordering::Acquire) {
                            break;
                        }
                        if action_tx.send(MenuAction::RefreshNow).is_err() {
                            break;
                        }
                    }
                    HotplugWaitOutcome::Woken => break,
                    HotplugWaitOutcome::Timeout => {}
                    HotplugWaitOutcome::Error => {
                        eprintln!(
                            "supernova-tray: hotplug watcher stopped after poll error; falling back to timer polling"
                        );
                        break;
                    }
                }
            }
        });
    match join {
        Ok(handle) => Some((waker, handle)),
        Err(err) => {
            eprintln!(
                "supernova-tray: failed to spawn hotplug thread ({err}); using timer polling"
            );
            None
        }
    }
}

fn maybe_spawn_update_check(
    last_check: &mut Option<u64>,
    now_secs: u64,
    state: &mut TraySnapshot,
    action_tx: &mpsc::Sender<MenuAction>,
    shared_state: &SharedSnapshot,
) {
    if !should_poll_update_cache(*last_check, now_secs) {
        return;
    }
    *last_check = Some(now_secs);
    if is_update_disabled_by_env() || !read_update_prefs_at(&default_prefs_path()).auto_check {
        if state.available_update.take().is_some() {
            push_snapshot(shared_state, state);
        }
        return;
    }
    let tx = action_tx.clone();
    if let Err(err) = thread::Builder::new()
        .name("tray-update-check".to_owned())
        .spawn(move || {
            let (report, _) = check_for_updates(env!("CARGO_PKG_VERSION"), false);
            let _ = tx.send(MenuAction::UpdateCheckResult {
                version: extract_available_update(&report),
            });
        })
    {
        eprintln!("supernova-tray: failed to spawn update check thread: {err}");
    }
}

fn run_worker(
    sock_path: PathBuf,
    hotplug_action_tx: mpsc::Sender<MenuAction>,
    action_rx: Receiver<MenuAction>,
    shared_state: SharedSnapshot,
    sig_stop: &AtomicBool,
    quit_flag: Arc<AtomicBool>,
) {
    let port = LivePollPort::new(&sock_path);
    let mut state = TraySnapshot::default();
    let mut alerts = FleetAlertTracker::default();
    let mut consecutive_misses: u32 = 0;
    let mut last_update_check_epoch: Option<u64> = None;

    let update_action_tx = hotplug_action_tx.clone();
    let hotplug_stop = Arc::new(AtomicBool::new(false));
    let hotplug = spawn_hotplug_thread(hotplug_action_tx, Arc::clone(&hotplug_stop));

    do_poll(
        &port,
        &mut state,
        &mut alerts,
        &mut consecutive_misses,
        true,
    );
    push_snapshot(&shared_state, &state);
    maybe_spawn_update_check(
        &mut last_update_check_epoch,
        now_epoch_secs(),
        &mut state,
        &update_action_tx,
        &shared_state,
    );

    let mut next_poll_at = Instant::now() + next_poll_interval(&state, consecutive_misses);

    while !is_stopping(sig_stop, &quit_flag) {
        let wait = next_poll_at
            .saturating_duration_since(Instant::now())
            .min(STOP_SLICE);
        match action_rx.recv_timeout(wait) {
            Ok(MenuAction::Quit) => {
                quit_flag.store(true, Ordering::Release);
                let (lock, cvar) = &*shared_state;
                let _guard = lock.lock();
                cvar.notify_one();
                break;
            }
            Ok(MenuAction::OpenGui) => {
                if let Err(err) = open_or_spawn_gui_for_device(&sock_path, None) {
                    eprintln!("supernova-tray: {err}");
                    send_notification("SuperNova GUI", &err, false);
                }
            }
            Ok(MenuAction::OpenGuiForPad { slot, device_id }) => {
                let selector = resolve_pad_gui_selector(&state, &device_id);
                if let Err(err) = open_or_spawn_gui_for_device(&sock_path, selector.as_deref()) {
                    let msg = format!("Pad {slot}: {err}");
                    eprintln!("supernova-tray: {msg}");
                    send_notification("SuperNova GUI", &msg, false);
                }
            }
            Ok(MenuAction::IdentifyPad { device_id }) => {
                let target = resolve_pad_write_target(&state, &device_id);
                let accent = resolve_pad_accent(&state, &device_id);
                handle_action(
                    Some(&device_id),
                    identify_pad(target.as_deref(), accent),
                    &port,
                    &mut state,
                    &mut alerts,
                    &mut consecutive_misses,
                );
                push_snapshot(&shared_state, &state);
                next_poll_at = Instant::now() + next_poll_interval(&state, consecutive_misses);
            }
            Ok(MenuAction::RefreshNow) => {
                do_poll(
                    &port,
                    &mut state,
                    &mut alerts,
                    &mut consecutive_misses,
                    true,
                );
                push_snapshot(&shared_state, &state);
                next_poll_at = Instant::now() + next_poll_interval(&state, consecutive_misses);
            }
            Ok(MenuAction::UpdateCheckResult { version }) => {
                if state.available_update != version {
                    state.available_update = version;
                    push_snapshot(&shared_state, &state);
                }
            }
            Ok(MenuAction::SetLayout { device_id, layout }) => {
                let target = resolve_pad_write_target(&state, &device_id);
                handle_action(
                    Some(&device_id),
                    apply_layout_ram(layout, target.as_deref()),
                    &port,
                    &mut state,
                    &mut alerts,
                    &mut consecutive_misses,
                );
                push_snapshot(&shared_state, &state);
                next_poll_at = Instant::now() + next_poll_interval(&state, consecutive_misses);
            }
            Ok(MenuAction::SetBrightness { device_id, percent }) => {
                let target = resolve_pad_write_target(&state, &device_id);
                handle_action(
                    Some(&device_id),
                    apply_brightness_ram(percent, target.as_deref()),
                    &port,
                    &mut state,
                    &mut alerts,
                    &mut consecutive_misses,
                );
                push_snapshot(&shared_state, &state);
                next_poll_at = Instant::now() + next_poll_interval(&state, consecutive_misses);
            }
            Ok(MenuAction::SetVibration { device_id, percent }) => {
                let target = resolve_pad_write_target(&state, &device_id);
                handle_action(
                    Some(&device_id),
                    apply_vibration_ram(percent, target.as_deref()),
                    &port,
                    &mut state,
                    &mut alerts,
                    &mut consecutive_misses,
                );
                push_snapshot(&shared_state, &state);
                next_poll_at = Instant::now() + next_poll_interval(&state, consecutive_misses);
            }
            Ok(MenuAction::SaveToPad { device_id }) => {
                let target = resolve_pad_write_target(&state, &device_id);
                handle_action(
                    Some(&device_id),
                    commit_save_to_pad(target.as_deref()),
                    &port,
                    &mut state,
                    &mut alerts,
                    &mut consecutive_misses,
                );
                push_snapshot(&shared_state, &state);
                next_poll_at = Instant::now() + next_poll_interval(&state, consecutive_misses);
            }
            Err(RecvTimeoutError::Timeout) => {
                if Instant::now() >= next_poll_at {
                    do_poll(
                        &port,
                        &mut state,
                        &mut alerts,
                        &mut consecutive_misses,
                        false,
                    );
                    push_snapshot(&shared_state, &state);
                    maybe_spawn_update_check(
                        &mut last_update_check_epoch,
                        now_epoch_secs(),
                        &mut state,
                        &update_action_tx,
                        &shared_state,
                    );
                    next_poll_at = Instant::now() + next_poll_interval(&state, consecutive_misses);
                }
            }
            Err(RecvTimeoutError::Disconnected) => break,
        }
    }

    hotplug_stop.store(true, Ordering::Release);
    if let Some((waker, handle)) = hotplug {
        waker.wake();
        let _ = handle.join();
    }
}

fn select_primary_pad_id(snap: &TraySnapshot) -> Option<&str> {
    if let Some(target_mac) = snap.pad_mac.as_deref()
        && let Some(dev) = snap.devices.iter().find(|d| {
            d.mode.as_deref() == Some("xinput") && d.pad_mac.as_deref() == Some(target_mac)
        })
    {
        return Some(dev.id.as_str());
    }
    snap.devices
        .iter()
        .find(|d| d.mode.as_deref() == Some("xinput"))
        .map(|d| d.id.as_str())
}

fn do_poll(
    port: &LivePollPort<'_>,
    state: &mut TraySnapshot,
    alerts: &mut FleetAlertTracker,
    consecutive_misses: &mut u32,
    force_full: bool,
) {
    let prev_dirty = state.dirty_ram;
    let prev_dirty_since = state.local_dirty_since_ms;
    let prev_saved_ms = state.last_seen_saved_ms;
    let prev_per_pad = state.per_pad_state.clone();
    let prev_devices = state.devices.clone();
    let prev_available_update = state.available_update.clone();
    let warm_ids: BTreeSet<String> = state
        .devices
        .iter()
        .filter(|d| {
            d.mode.as_deref() == Some("xinput")
                && state.per_pad_state.get(&d.id).is_some_and(|st| {
                    st.layout.is_some() && st.brightness.is_some() && st.vibration_level.is_some()
                })
        })
        .map(|d| d.id.clone())
        .collect();
    match poll_with_fallback_mode(port, force_full, &warm_ids) {
        PollOutcome::DirectHardware(mut snap) => {
            snap.dirty_ram = prev_dirty;
            snap.local_dirty_since_ms = prev_dirty_since;
            snap.last_seen_saved_ms = prev_saved_ms;
            snap.available_update = prev_available_update;
            carry_forward_busy_device_telemetry(&mut snap.devices, &prev_devices);
            let busy_ids: BTreeSet<String> = snap
                .devices
                .iter()
                .filter(|d| is_busy_mode(d.mode.as_deref()))
                .map(|d| d.id.clone())
                .collect();
            for (id, pad_st) in &mut snap.per_pad_state {
                if let Some(prev) = prev_per_pad.get(id) {
                    pad_st.layout = pad_st.layout.or(prev.layout);
                    pad_st.brightness = pad_st.brightness.or(prev.brightness);
                    pad_st.vibration_level = pad_st.vibration_level.or(prev.vibration_level);
                    if busy_ids.contains(id) {
                        pad_st.dirty_ram |= prev.local_dirty_since_ms.is_some();
                    } else {
                        pad_st.dirty_ram = prev.dirty_ram;
                    }
                    pad_st.local_dirty_since_ms = prev.local_dirty_since_ms;
                    pad_st.last_seen_saved_ms = prev.last_seen_saved_ms;
                }
            }
            if let Some(primary_id) = select_primary_pad_id(&snap)
                && let Some(first_st) = snap.per_pad_state.get(primary_id)
            {
                snap.layout = snap.layout.or(first_st.layout);
                snap.brightness = snap.brightness.or(first_st.brightness);
                snap.vibration_level = snap.vibration_level.or(first_st.vibration_level);
            }
            for dev in &snap.devices {
                if busy_ids.contains(&dev.id)
                    && !snap.per_pad_state.contains_key(&dev.id)
                    && let Some(prev) = prev_per_pad.get(&dev.id)
                {
                    snap.per_pad_state.insert(dev.id.clone(), prev.clone());
                }
            }
            *state = snap;
            *consecutive_misses = 0;
        }
        PollOutcome::IpcStatus(status) => {
            let fleet = FleetRegistry::load_default().unwrap_or_default();
            state.apply_ipc_status(status);
            state.target_selectors.clear();
            state.pad_meta = collect_pad_meta(&state.devices, &fleet);
            let active_ids: BTreeSet<String> = state.devices.iter().map(|d| d.id.clone()).collect();
            state.per_pad_state.retain(|k, _| active_ids.contains(k));
            if let [only] = state.devices.as_slice() {
                state.per_pad_state.insert(
                    only.id.clone(),
                    crate::state::PerPadState {
                        layout: state.layout,
                        brightness: state.brightness,
                        vibration_level: state.vibration_level,
                        dirty_ram: state.dirty_ram,
                        local_dirty_since_ms: state.local_dirty_since_ms,
                        last_seen_saved_ms: state.last_seen_saved_ms,
                    },
                );
            }
            if state.connected {
                *consecutive_misses = 0;
            } else {
                *consecutive_misses = consecutive_misses.saturating_add(1);
            }
        }
        PollOutcome::BusyUnavailable(err) => {
            state.busy = true;
            state.last_error = Some(err);
            *consecutive_misses = consecutive_misses.saturating_add(1);
        }
        PollOutcome::Disconnected { hint, error } => {
            state.connected = false;
            state.demo = false;
            state.busy = false;
            state.connection = None;
            state.battery_percent = None;
            state.charging = false;
            state.pad_fw = None;
            state.dongle_fw = None;
            state.layout = None;
            state.brightness = None;
            state.vibration_level = None;
            state.dirty_ram = false;
            state.local_dirty_since_ms = None;
            state.access_hint = hint;
            state.last_error = error;
            state.pad_mac = None;
            state.alias = None;
            state.selected_target = None;
            state.target_selectors.clear();
            state.pad_meta.clear();
            state.per_pad_state.clear();
            state.devices.clear();
            *consecutive_misses = consecutive_misses.saturating_add(1);
        }
    }

    if !state.demo {
        if state.devices.is_empty() {
            if state.connected {
                let normalized_mac = state.pad_mac.as_deref().map(|m| m.replace(':', ""));
                let key = normalized_mac
                    .as_deref()
                    .or(state.alias.as_deref())
                    .unwrap_or("primary");
                alerts.mark_missing_disconnected(&[key]);
                if let Some(event) =
                    alerts.update_device(key, true, state.charging, state.battery_percent)
                {
                    let (base_summary, body, critical) = format_battery_alert(event);
                    let summary = if let Some(ref alias) = state.alias {
                        format!("{base_summary} ({alias})")
                    } else {
                        base_summary.to_owned()
                    };
                    send_notification(&summary, &body, critical);
                }
            } else {
                alerts.mark_missing_disconnected(&[]);
            }
        } else {
            let active_keys: Vec<&str> = state.devices.iter().map(|d| d.id.as_str()).collect();
            alerts.mark_missing_disconnected(&active_keys);
            for dev in &state.devices {
                if dev.battery_percent.is_none() && !dev.charging {
                    continue;
                }
                if let Some(event) =
                    alerts.update_device(&dev.id, true, dev.charging, dev.battery_percent)
                {
                    let (base_summary, body, critical) = format_battery_alert(event);
                    let summary = if let Some(ref alias) = dev.alias {
                        format!("{base_summary} ({alias})")
                    } else {
                        base_summary.to_owned()
                    };
                    send_notification(&summary, &body, critical);
                }
            }
        }
    }
}

fn handle_action(
    device_id: Option<&str>,
    outcome: ActionOutcome,
    port: &LivePollPort<'_>,
    state: &mut TraySnapshot,
    alerts: &mut FleetAlertTracker,
    consecutive_misses: &mut u32,
) {
    match outcome {
        ActionOutcome::Applied { dirty_ram, message } => {
            if dirty_ram {
                let now = now_epoch_ms();
                if let Some(id) = device_id {
                    state
                        .per_pad_state
                        .entry(id.to_owned())
                        .or_default()
                        .mark_local_dirty(now);
                }
                state.mark_local_dirty(now);
            }
            state.last_error = None;
            do_poll(port, state, alerts, consecutive_misses, true);
            eprintln!("supernova-tray: {message}");
        }
        ActionOutcome::Saved { message } => {
            let now = now_epoch_ms();
            if let Some(id) = device_id {
                state
                    .per_pad_state
                    .entry(id.to_owned())
                    .or_default()
                    .mark_saved(now);
            }
            state.mark_saved(now);
            state.last_error = None;
            do_poll(port, state, alerts, consecutive_misses, true);
            send_notification("SuperNova Saved", &message, false);
        }
        ActionOutcome::Busy(msg) => {
            state.busy = true;
            send_notification("SuperNova Busy", &msg, false);
        }
        ActionOutcome::Error(err) => {
            state.last_error = Some(err.clone());
            send_notification("SuperNova Action Failed", &err, false);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use supernova_core::ipc::DeviceSummary;

    fn mk_dev(id: &str, mode: Option<&str>, pad_mac: Option<&str>) -> DeviceSummary {
        DeviceSummary {
            id: id.to_owned(),
            alias: None,
            pad_mac: pad_mac.map(str::to_owned),
            pad_fw: None,
            dongle_fw: None,
            connection: None,
            mode: mode.map(str::to_owned),
            battery_percent: None,
            charging: false,
            fw_unverified: false,
        }
    }

    #[test]
    fn select_primary_pad_id_prefers_matching_xinput_then_first_xinput() {
        let mut snap = TraySnapshot::default();
        assert_eq!(select_primary_pad_id(&snap), None);

        snap.pad_mac = Some("aa:bb:cc:dd:ee:02".to_owned());
        snap.devices = vec![
            mk_dev("hidraw0", Some("ds4"), Some("aa:bb:cc:dd:ee:02")),
            mk_dev("hidraw1", Some("switch_pro"), Some("aa:bb:cc:dd:ee:02")),
        ];
        assert_eq!(select_primary_pad_id(&snap), None);

        snap.devices = vec![
            mk_dev("hidraw0", Some("ds4"), Some("aa:bb:cc:dd:ee:02")),
            mk_dev("hidraw1", Some("xinput"), Some("aa:bb:cc:dd:ee:01")),
            mk_dev("hidraw2", Some("xinput"), Some("aa:bb:cc:dd:ee:02")),
        ];
        assert_eq!(select_primary_pad_id(&snap), Some("hidraw2"));

        snap.pad_mac = Some("aa:bb:cc:dd:ee:99".to_owned());
        assert_eq!(select_primary_pad_id(&snap), Some("hidraw1"));

        snap.pad_mac = None;
        snap.devices = vec![
            mk_dev("hidraw1", Some("xinput"), Some("aa:bb:cc:dd:ee:01")),
            mk_dev("hidraw2", Some("xinput"), None),
        ];
        assert_eq!(select_primary_pad_id(&snap), Some("hidraw1"));
    }
}
