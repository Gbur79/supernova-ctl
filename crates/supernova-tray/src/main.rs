//! ZERO-GL StatusNotifierItem tray daemon for the GameSir Super Nova (`T4NPro`).

#![forbid(unsafe_code)]

mod backend;
mod icon;
mod state;
mod tray;

use std::env;
use std::fs::{File, TryLockError};
use std::path::PathBuf;
use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, RecvTimeoutError};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use ksni::blocking::{Handle, TrayMethods};
use supernova_core::ipc::{current_euid, gui_socket_path, now_epoch_ms, tray_lock_path};
use supernova_core::ops::{install_interrupt_handler, open_owner_lock_file};

use crate::backend::{
    ActionOutcome, LivePollPort, PollOutcome, apply_brightness_ram, apply_layout_ram,
    apply_vibration_ram, commit_save_to_pad, open_or_spawn_gui, poll_with_fallback,
    send_notification,
};
use crate::state::{
    BatteryAlertState, MenuAction, TraySnapshot, format_battery_alert, next_poll_interval,
    watcher_backoff_delay,
};
use crate::tray::SuperNovaTray;

const STOP_SLICE: Duration = Duration::from_millis(200);
const WATCHER_STABLE_RESET: Duration = Duration::from_secs(30);

fn main() -> ExitCode {
    let mut args = env::args().skip(1);
    if let Some(arg) = args.next() {
        match arg.as_str() {
            "-h" | "--help" => {
                println!(
                    "supernova-tray {}\nZERO-GL StatusNotifierItem tray for GameSir Super Nova (T4NPro).\n\nUsage:\n  supernova-tray\n  supernova-tray --help\n  supernova-tray --version",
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
    let shared_state = Arc::new(Mutex::new(TraySnapshot::default()));
    let active_handle: Arc<Mutex<Option<Handle<SuperNovaTray>>>> = Arc::new(Mutex::new(None));
    let (action_tx, action_rx) = mpsc::channel::<MenuAction>();

    let worker_state = Arc::clone(&shared_state);
    let worker_handle = Arc::clone(&active_handle);
    let worker_quit = Arc::clone(&quit_flag);
    let worker = thread::Builder::new()
        .name("tray-worker".to_owned())
        .spawn(move || {
            run_worker(
                sock_path,
                action_rx,
                worker_state,
                worker_handle,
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

    run_watcher_loop(
        &shared_state,
        &active_handle,
        &action_tx,
        sig_stop,
        &quit_flag,
    );

    quit_flag.store(true, Ordering::Release);
    let _ = action_tx.send(MenuAction::Quit);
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

fn sleep_interruptible(duration: Duration, sig_stop: &AtomicBool, quit_flag: &AtomicBool) {
    let deadline = Instant::now() + duration;
    while !is_stopping(sig_stop, quit_flag) {
        let rem = deadline.saturating_duration_since(Instant::now());
        if rem.is_zero() {
            break;
        }
        thread::sleep(rem.min(STOP_SLICE));
    }
}

fn run_watcher_loop(
    shared_state: &Arc<Mutex<TraySnapshot>>,
    active_handle: &Arc<Mutex<Option<Handle<SuperNovaTray>>>>,
    action_tx: &mpsc::Sender<MenuAction>,
    sig_stop: &AtomicBool,
    quit_flag: &AtomicBool,
) {
    let mut attempt: usize = 0;

    while !is_stopping(sig_stop, quit_flag) {
        let initial = shared_state
            .lock()
            .map_or_else(|_| TraySnapshot::default(), |g| g.clone());
        let tray = SuperNovaTray::new(initial, action_tx.clone());

        match tray.assume_sni_available(true).spawn() {
            Ok(handle) => {
                let started = Instant::now();
                if let Ok(mut slot) = active_handle.lock() {
                    *slot = Some(handle.clone());
                }
                if let Some(latest) = shared_state.lock().ok().map(|g| g.clone()) {
                    let _ = handle.update(move |t| t.state = latest);
                }

                while !is_stopping(sig_stop, quit_flag) && !handle.is_closed() {
                    thread::sleep(STOP_SLICE);
                }

                if let Ok(mut slot) = active_handle.lock() {
                    *slot = None;
                }
                if !handle.is_closed() {
                    handle.shutdown().wait();
                }

                if is_stopping(sig_stop, quit_flag) {
                    break;
                }

                if started.elapsed() >= WATCHER_STABLE_RESET {
                    attempt = 0;
                }
                let delay = watcher_backoff_delay(attempt);
                attempt = attempt.saturating_add(1);
                eprintln!(
                    "supernova-tray: tray handle closed unexpectedly, retrying in {}s",
                    delay.as_secs()
                );
                sleep_interruptible(delay, sig_stop, quit_flag);
            }
            Err(err) => {
                let delay = watcher_backoff_delay(attempt);
                attempt = attempt.saturating_add(1);
                eprintln!(
                    "supernova-tray: D-Bus/SNI init failed ({err}), retrying in {}s",
                    delay.as_secs()
                );
                sleep_interruptible(delay, sig_stop, quit_flag);
            }
        }
    }
}

fn push_snapshot(
    shared_state: &Arc<Mutex<TraySnapshot>>,
    active_handle: &Arc<Mutex<Option<Handle<SuperNovaTray>>>>,
    snapshot: &TraySnapshot,
) {
    if let Ok(mut guard) = shared_state.lock() {
        *guard = snapshot.clone();
    }
    let handle = active_handle.lock().ok().and_then(|g| g.clone());
    if let Some(h) = handle {
        let next = snapshot.clone();
        let _ = h.update(move |t| t.state = next);
    }
}

fn run_worker(
    sock_path: PathBuf,
    action_rx: Receiver<MenuAction>,
    shared_state: Arc<Mutex<TraySnapshot>>,
    active_handle: Arc<Mutex<Option<Handle<SuperNovaTray>>>>,
    sig_stop: &AtomicBool,
    quit_flag: Arc<AtomicBool>,
) {
    let port = LivePollPort::new(&sock_path);
    let mut state = TraySnapshot::default();
    let mut alerts = BatteryAlertState::default();
    let mut consecutive_misses: u32 = 0;

    // Initial poll before waiting for timer/menu actions.
    do_poll(&port, &mut state, &mut alerts, &mut consecutive_misses);
    push_snapshot(&shared_state, &active_handle, &state);

    let mut next_poll_at = Instant::now() + next_poll_interval(&state, consecutive_misses);

    while !is_stopping(sig_stop, &quit_flag) {
        let wait = next_poll_at
            .saturating_duration_since(Instant::now())
            .min(STOP_SLICE);
        match action_rx.recv_timeout(wait) {
            Ok(MenuAction::Quit) => {
                quit_flag.store(true, Ordering::Release);
                break;
            }
            Ok(MenuAction::OpenGui) => {
                if let Err(err) = open_or_spawn_gui(&sock_path) {
                    eprintln!("supernova-tray: {err}");
                    send_notification("SuperNova GUI", &err, false);
                }
            }
            Ok(MenuAction::RefreshNow) => {
                do_poll(&port, &mut state, &mut alerts, &mut consecutive_misses);
                push_snapshot(&shared_state, &active_handle, &state);
                next_poll_at = Instant::now() + next_poll_interval(&state, consecutive_misses);
            }
            Ok(MenuAction::SetLayout(layout)) => {
                handle_action(
                    apply_layout_ram(layout),
                    &port,
                    &mut state,
                    &mut alerts,
                    &mut consecutive_misses,
                );
                push_snapshot(&shared_state, &active_handle, &state);
                next_poll_at = Instant::now() + next_poll_interval(&state, consecutive_misses);
            }
            Ok(MenuAction::SetBrightness(pct)) => {
                handle_action(
                    apply_brightness_ram(pct),
                    &port,
                    &mut state,
                    &mut alerts,
                    &mut consecutive_misses,
                );
                push_snapshot(&shared_state, &active_handle, &state);
                next_poll_at = Instant::now() + next_poll_interval(&state, consecutive_misses);
            }
            Ok(MenuAction::SetVibration(pct)) => {
                handle_action(
                    apply_vibration_ram(pct),
                    &port,
                    &mut state,
                    &mut alerts,
                    &mut consecutive_misses,
                );
                push_snapshot(&shared_state, &active_handle, &state);
                next_poll_at = Instant::now() + next_poll_interval(&state, consecutive_misses);
            }
            Ok(MenuAction::SaveToPad) => {
                handle_action(
                    commit_save_to_pad(),
                    &port,
                    &mut state,
                    &mut alerts,
                    &mut consecutive_misses,
                );
                push_snapshot(&shared_state, &active_handle, &state);
                next_poll_at = Instant::now() + next_poll_interval(&state, consecutive_misses);
            }
            Err(RecvTimeoutError::Timeout) => {
                if Instant::now() >= next_poll_at {
                    do_poll(&port, &mut state, &mut alerts, &mut consecutive_misses);
                    push_snapshot(&shared_state, &active_handle, &state);
                    next_poll_at = Instant::now() + next_poll_interval(&state, consecutive_misses);
                }
            }
            Err(RecvTimeoutError::Disconnected) => break,
        }
    }
}

fn do_poll(
    port: &LivePollPort<'_>,
    state: &mut TraySnapshot,
    alerts: &mut BatteryAlertState,
    consecutive_misses: &mut u32,
) {
    let prev_dirty = state.dirty_ram;
    let prev_dirty_since = state.local_dirty_since_ms;
    let prev_saved_ms = state.last_seen_saved_ms;
    match poll_with_fallback(port) {
        PollOutcome::DirectHardware(mut snap) => {
            // Preserve local RAM-dirty indicator while GUI is not reporting authoritative state.
            snap.dirty_ram = prev_dirty;
            snap.local_dirty_since_ms = prev_dirty_since;
            snap.last_seen_saved_ms = prev_saved_ms;
            *state = snap;
            *consecutive_misses = 0;
        }
        PollOutcome::IpcStatus(status) => {
            state.apply_ipc_status(status);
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
            *consecutive_misses = consecutive_misses.saturating_add(1);
        }
    }

    if !state.demo
        && let Some(event) = alerts.update(state.connected, state.charging, state.battery_percent)
    {
        let (summary, body, critical) = format_battery_alert(event);
        send_notification(summary, &body, critical);
    }
}

fn handle_action(
    outcome: ActionOutcome,
    port: &LivePollPort<'_>,
    state: &mut TraySnapshot,
    alerts: &mut BatteryAlertState,
    consecutive_misses: &mut u32,
) {
    match outcome {
        ActionOutcome::Applied { dirty_ram, message } => {
            if dirty_ram {
                state.mark_local_dirty(now_epoch_ms());
            }
            state.last_error = None;
            do_poll(port, state, alerts, consecutive_misses);
            eprintln!("supernova-tray: {message}");
        }
        ActionOutcome::Saved { message } => {
            state.mark_saved(now_epoch_ms());
            state.last_error = None;
            do_poll(port, state, alerts, consecutive_misses);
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
