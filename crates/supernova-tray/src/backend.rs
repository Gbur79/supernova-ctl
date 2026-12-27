//! Hardware/IPC coexistence backend, safe GUI launcher (`Delta-4`),
//! RAM-only quick writes (`Delta-3`), and bounded D-Bus desktop notifications.

use std::collections::HashMap;
use std::io::ErrorKind;
use std::path::Path;
use std::sync::Mutex;
use std::time::Duration;

use supernova_core::error::CoreError;
use supernova_core::fleet::{
    FleetRegistry, ensure_device_fw_writable, evaluate_fw_compat, resolve_target,
};
use supernova_core::ipc::{
    DeviceSummary, GUI_LOCK_TIMEOUT, StatusSnapshot, diagnose_device_access, now_epoch_ms,
    query_status, send_show, send_show_device, spawn_sibling_detached, spawn_sibling_detached_args,
    validate_device_selector,
};
use supernova_core::model::{DpadLayout, LightZone, Percent, format_mac, mac_hex};
use supernova_core::ops::{
    WriteOptions, apply_identity_panel_color, read_dpad_param, read_light_color, read_light_param,
    read_vibrate, save_config_page, test_vibrate, update_dpad_param, update_light_color,
    update_light_param, update_vibrate,
};
use supernova_core::snapshot::read_status;
use supernova_core::transport::{
    DEFAULT_TIMEOUT, HidrawTransport, discover_alt_mode_devices, discover_devices,
};
use zbus::zvariant::Value;

use crate::state::{
    PerPadState, TraySnapshot, collect_pad_meta, is_busy_mode, normalize_mac_key, xml_escape,
};

/// Short flock wait used by background tray polls so transient CLI/GUI operations
/// (e.g., `supernova-ctl fleet list`) do not cause spurious `busy` states.
pub const TRAY_POLL_LOCK_TIMEOUT: Duration = Duration::from_millis(200);

/// Merges read-only GUI IPC status fields exclusively into matching `busy` device entries
/// (strictly matched by normalized 12-hex `pad_mac`). Never mixes telemetry across controllers.
/// Marks the matched entry as `"gui_busy"` when `ipc.busy` is confirmed by GUI IPC.
/// Returns `true` if at least one busy device entry was updated.
pub fn merge_gui_status_into_busy_devices(
    devices: &mut [DeviceSummary],
    per_pad_state: &mut std::collections::BTreeMap<String, PerPadState>,
    ipc: &StatusSnapshot,
) -> bool {
    if !ipc.connected || ipc.demo {
        return false;
    }
    let Some(ipc_mac_raw) = ipc.pad_mac.as_deref() else {
        return false;
    };
    let ipc_mac = normalize_mac_key(ipc_mac_raw);
    if ipc_mac.len() != 12 {
        return false;
    }

    let mut merged = false;
    for dev in devices {
        if !is_busy_mode(dev.mode.as_deref()) {
            continue;
        }
        let dev_mac = dev.pad_mac.as_deref().map(normalize_mac_key);
        if dev_mac.as_deref() != Some(ipc_mac.as_str()) {
            continue;
        }
        if ipc.battery_percent.is_some() {
            dev.battery_percent = ipc.battery_percent;
        }
        dev.charging = ipc.charging;
        if ipc.connection.is_some() {
            dev.connection = ipc.connection;
        }
        if ipc.pad_fw.is_some() {
            dev.pad_fw = ipc.pad_fw.clone();
        }
        if ipc.dongle_fw.is_some() {
            dev.dongle_fw = ipc.dongle_fw.clone();
        }
        if ipc.busy {
            dev.mode = Some("gui_busy".to_owned());
        }
        let entry = per_pad_state.entry(dev.id.clone()).or_default();
        if ipc.layout.is_some() {
            entry.layout = ipc.layout;
        }
        if ipc.brightness.is_some() {
            entry.brightness = ipc.brightness;
        }
        if ipc.vibration_level.is_some() {
            entry.vibration_level = ipc.vibration_level;
        }
        entry.dirty_ram = ipc.dirty_ram;
        merged = true;
    }
    merged
}

/// RAM-only write options for all quick tray actions (`Delta-3`).
/// Flash persistence (`0x08/03`) happens strictly via explicit `Save to Pad`.
pub const RAM_ONLY_OPTS: WriteOptions = WriteOptions {
    save: false,
    auto_backup: false,
};

const DBUS_NOTIFY_TIMEOUT: Duration = Duration::from_secs(2);

type NotifyPayload<'a> = (
    &'a str,
    u32,
    &'a str,
    &'a str,
    &'a str,
    &'a [&'a str],
    HashMap<&'a str, Value<'a>>,
    i32,
);

static NOTIFY_CONN: Mutex<Option<zbus::blocking::Connection>> = Mutex::new(None);

/// Result of a non-blocking poll cycle (`LOCK_NB` -> `STATUS\n` fallback).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PollOutcome {
    DirectHardware(TraySnapshot),
    IpcStatus(StatusSnapshot),
    BusyUnavailable(String),
    Disconnected {
        hint: Option<String>,
        error: Option<String>,
    },
}

/// Result of a user-initiated quick action.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ActionOutcome {
    Applied { dirty_ram: bool, message: String },
    Saved { message: String },
    Busy(String),
    Error(String),
}

/// Injectable port for unit-testing `LOCK_NB` -> `STATUS\n` fallback without hardware or sockets.
pub trait PollPort {
    fn try_poll_hardware(&self) -> Result<TraySnapshot, CoreError>;
    fn query_gui_status(&self) -> Result<StatusSnapshot, CoreError>;
    fn diagnose_access_hint(&self) -> Option<String>;
}

/// Production poll port backed by `HidrawTransport::open_first()` (`LOCK_NB`, `Delta-1`)
/// and read-only `STATUS\n` on `supernova-gui.sock` (`Delta-2`).
pub struct LivePollPort<'a> {
    sock_path: &'a Path,
}

impl<'a> LivePollPort<'a> {
    #[must_use]
    pub const fn new(sock_path: &'a Path) -> Self {
        Self { sock_path }
    }
}

impl PollPort for LivePollPort<'_> {
    fn try_poll_hardware(&self) -> Result<TraySnapshot, CoreError> {
        let fleet = FleetRegistry::load_default().unwrap_or_default();
        let xinput = discover_devices()?;
        let alt = discover_alt_mode_devices();
        let mut devices = Vec::with_capacity(xinput.len() + alt.len());
        let mut target_selectors = std::collections::BTreeMap::new();
        let mut per_pad_state = std::collections::BTreeMap::new();
        let mut primary: Option<TraySnapshot> = None;
        let mut saw_busy = false;
        let mut last_err: Option<CoreError> = None;

        for dev in xinput {
            let entry_hint = fleet.match_discovered(&dev);
            match HidrawTransport::open_with_lock_timeout(
                dev.clone(),
                DEFAULT_TIMEOUT,
                TRAY_POLL_LOCK_TIMEOUT,
            ) {
                Ok(mut transport) => match read_status(&mut transport) {
                    Ok(status) => {
                        let matched = fleet
                            .find_by_controller_mac(status.device_info.mac)
                            .or(entry_hint);
                        let alias = matched.map(|e| e.alias.clone());
                        let fw_compat = evaluate_fw_compat(&status.device_info);
                        let pad_mac = status.device_info.mac_string();
                        let pad_fw = status.device_info.firmware_string();
                        let dongle_fw = status.dongle_version.map(|v| v.firmware_hex());

                        let dev_id = mac_hex(&status.device_info.mac);
                        target_selectors.insert(
                            dev_id.clone(),
                            dev.hidraw_path.to_string_lossy().into_owned(),
                        );
                        let dpad = read_dpad_param(&mut transport).ok();
                        let light = read_light_param(&mut transport).ok();
                        let vibrate = read_vibrate(&mut transport).ok();
                        let layout = dpad.map(|d| d.layout);
                        let brightness = light.map(|l| l.brightness.get());
                        let vibration_level =
                            vibrate.map(|v| v.left_grip.get().max(v.right_grip.get()));
                        per_pad_state.insert(
                            dev_id.clone(),
                            PerPadState {
                                layout,
                                brightness,
                                vibration_level,
                                dirty_ram: false,
                                local_dirty_since_ms: None,
                                last_seen_saved_ms: 0,
                            },
                        );
                        devices.push(DeviceSummary {
                            id: dev_id,
                            alias: alias.clone(),
                            pad_mac: Some(pad_mac.clone()),
                            pad_fw: Some(pad_fw.clone()),
                            dongle_fw: dongle_fw.clone(),
                            connection: Some(status.connection),
                            mode: Some("xinput".to_owned()),
                            battery_percent: status.device_info.battery_percent,
                            charging: status.device_info.charging,
                            fw_unverified: fw_compat.is_unverified(),
                        });

                        if primary.is_none() {
                            primary = Some(TraySnapshot {
                                connected: true,
                                demo: false,
                                busy: false,
                                connection: Some(status.connection),
                                battery_percent: status.device_info.battery_percent,
                                charging: status.device_info.charging,
                                pad_fw: Some(pad_fw),
                                dongle_fw,
                                layout,
                                brightness,
                                vibration_level,
                                dirty_ram: false,
                                local_dirty_since_ms: None,
                                last_seen_saved_ms: 0,
                                access_hint: None,
                                last_error: None,
                                available_update: None,
                                updated_at_epoch_ms: now_epoch_ms(),
                                pad_mac: Some(pad_mac),
                                alias,
                                selected_target: None,
                                target_selectors: std::collections::BTreeMap::new(),
                                pad_meta: std::collections::BTreeMap::new(),
                                per_pad_state: std::collections::BTreeMap::new(),
                                devices: Vec::new(),
                            });
                        }
                    }
                    Err(err) => {
                        last_err = Some(err);
                    }
                },
                Err(CoreError::DeviceBusy { .. }) => {
                    saw_busy = true;
                    let fallback_id = dev
                        .hidraw_path
                        .file_name()
                        .and_then(|n| n.to_str())
                        .unwrap_or("busy")
                        .to_owned();
                    devices.push(DeviceSummary {
                        id: entry_hint
                            .and_then(|e| e.controller_mac.as_ref().map(mac_hex))
                            .unwrap_or(fallback_id),
                        alias: entry_hint.map(|e| e.alias.clone()),
                        pad_mac: entry_hint.and_then(|e| e.controller_mac.as_ref().map(format_mac)),
                        pad_fw: entry_hint.and_then(|e| e.last_fw.clone()),
                        dongle_fw: entry_hint.and_then(|e| e.last_dongle_fw.clone()),
                        connection: None,
                        mode: Some("busy".to_owned()),
                        battery_percent: None,
                        charging: false,
                        fw_unverified: false,
                    });
                }
                Err(err) => {
                    last_err = Some(err);
                }
            }
        }

        for dev in alt {
            let matched = fleet.match_alt_mode(&dev);
            devices.push(DeviceSummary {
                id: dev
                    .hidraw_path
                    .file_name()
                    .and_then(|n| n.to_str())
                    .unwrap_or("alt")
                    .to_owned(),
                alias: matched.map(|e| e.alias.clone()),
                pad_mac: matched.and_then(|e| {
                    e.controller_mac
                        .as_ref()
                        .map(supernova_core::model::format_mac)
                }),
                pad_fw: matched.and_then(|e| e.last_fw.clone()),
                dongle_fw: matched.and_then(|e| e.last_dongle_fw.clone()),
                connection: None,
                mode: Some(dev.kind.as_str().to_owned()),
                battery_percent: None,
                charging: false,
                fw_unverified: false,
            });
        }

        if let Some(mut snap) = primary {
            if saw_busy && let Ok(ipc_status) = self.query_gui_status() {
                let _ = merge_gui_status_into_busy_devices(
                    &mut devices,
                    &mut per_pad_state,
                    &ipc_status,
                );
            }
            snap.pad_meta = collect_pad_meta(&devices, &fleet);
            snap.per_pad_state = per_pad_state;
            snap.devices = devices;
            snap.target_selectors = target_selectors;
            return Ok(snap);
        }
        if saw_busy {
            return Err(CoreError::DeviceBusy {
                waited_ms: u64::try_from(TRAY_POLL_LOCK_TIMEOUT.as_millis()).unwrap_or(u64::MAX),
            });
        }
        if let Some(err) = last_err {
            return Err(err);
        }
        Err(CoreError::DeviceNotFound)
    }

    fn query_gui_status(&self) -> Result<StatusSnapshot, CoreError> {
        query_status(self.sock_path)
    }

    fn diagnose_access_hint(&self) -> Option<String> {
        let diag = diagnose_device_access();
        if diag.hint.is_empty() {
            None
        } else {
            Some(diag.hint)
        }
    }
}

/// Pure coexistence poll algorithm:
/// 1. Attempts non-blocking hardware read (`LOCK_NB` inside `HidrawTransport::open_first()`).
/// 2. On `DeviceBusy`, falls back strictly to read-only `STATUS\n` over `supernova-gui.sock`.
/// 3. On `DeviceNotFound`, populates passive `diagnose_device_access()` hint.
#[must_use]
pub fn poll_with_fallback(port: &impl PollPort) -> PollOutcome {
    match port.try_poll_hardware() {
        Ok(snap) => PollOutcome::DirectHardware(snap),
        Err(CoreError::DeviceBusy { .. }) => match port.query_gui_status() {
            Ok(status) => PollOutcome::IpcStatus(status),
            Err(err) => PollOutcome::BusyUnavailable(err.to_string()),
        },
        Err(CoreError::DeviceNotFound) => PollOutcome::Disconnected {
            hint: port.diagnose_access_hint(),
            error: None,
        },
        Err(err) => PollOutcome::Disconnected {
            hint: port.diagnose_access_hint(),
            error: Some(err.to_string()),
        },
    }
}

fn open_target_for_write(selector: Option<&str>) -> Result<HidrawTransport, CoreError> {
    let fleet = FleetRegistry::load_default().unwrap_or_default();
    let devs = discover_devices()?;
    let target = resolve_target(&devs, selector, &fleet)?.clone();
    let mut transport =
        HidrawTransport::open_with_lock_timeout(target, DEFAULT_TIMEOUT, GUI_LOCK_TIMEOUT)?;
    ensure_device_fw_writable(&mut transport, false)?;
    Ok(transport)
}

/// Applies a RAM-only layout change (`0x09/0x01`, `save: false`, `Delta-3`).
pub fn apply_layout_ram(layout: DpadLayout, target: Option<&str>) -> ActionOutcome {
    let mut transport = match open_target_for_write(target) {
        Ok(t) => t,
        Err(CoreError::DeviceBusy { .. }) => {
            return ActionOutcome::Busy(
                "SuperNova GUI is busy with the controller. Please try again in a moment."
                    .to_owned(),
            );
        }
        Err(err) => return ActionOutcome::Error(err.to_string()),
    };
    match update_dpad_param(&mut transport, RAM_ONLY_OPTS, |d| {
        d.layout = layout;
        Ok(())
    }) {
        Ok(res) => {
            let label = match layout {
                DpadLayout::AbxyXbox => "ABXY (Xbox)",
                DpadLayout::BayxSwitch => "BAYX (Switch)",
            };
            ActionOutcome::Applied {
                dirty_ram: res.changed,
                message: format!("Layout set to {label} in RAM (use Save to Pad to persist)"),
            }
        }
        Err(err) => ActionOutcome::Error(err.to_string()),
    }
}

/// Applies a RAM-only RGB brightness change (`0x07/0x01`, `save: false`, `Delta-3`).
pub fn apply_brightness_ram(percent: u8, target: Option<&str>) -> ActionOutcome {
    let pct = match Percent::new(percent) {
        Ok(p) => p,
        Err(err) => return ActionOutcome::Error(err.to_string()),
    };
    let mut transport = match open_target_for_write(target) {
        Ok(t) => t,
        Err(CoreError::DeviceBusy { .. }) => {
            return ActionOutcome::Busy(
                "SuperNova GUI is busy with the controller. Please try again in a moment."
                    .to_owned(),
            );
        }
        Err(err) => return ActionOutcome::Error(err.to_string()),
    };
    match update_light_param(&mut transport, RAM_ONLY_OPTS, |l| {
        l.brightness = pct;
        Ok(())
    }) {
        Ok(res) => ActionOutcome::Applied {
            dirty_ram: res.changed,
            message: format!("RGB brightness set to {percent}% in RAM"),
        },
        Err(err) => ActionOutcome::Error(err.to_string()),
    }
}

/// Applies a RAM-only grip vibration level (`0x06/0x01`, `save: false`, `Delta-3`).
pub fn apply_vibration_ram(percent: u8, target: Option<&str>) -> ActionOutcome {
    let pct = match Percent::new(percent) {
        Ok(p) => p,
        Err(err) => return ActionOutcome::Error(err.to_string()),
    };
    let mut transport = match open_target_for_write(target) {
        Ok(t) => t,
        Err(CoreError::DeviceBusy { .. }) => {
            return ActionOutcome::Busy(
                "SuperNova GUI is busy with the controller. Please try again in a moment."
                    .to_owned(),
            );
        }
        Err(err) => return ActionOutcome::Error(err.to_string()),
    };
    match update_vibrate(&mut transport, RAM_ONLY_OPTS, |v| {
        v.left_grip = pct;
        v.right_grip = pct;
        Ok(())
    }) {
        Ok(res) => ActionOutcome::Applied {
            dirty_ram: res.changed,
            message: format!("Vibration set to {percent}% in RAM"),
        },
        Err(err) => ActionOutcome::Error(err.to_string()),
    }
}

/// Explicitly commits RAM changes to controller Flash (`0x08/03`).
pub fn commit_save_to_pad(target: Option<&str>) -> ActionOutcome {
    let mut transport = match open_target_for_write(target) {
        Ok(t) => t,
        Err(CoreError::DeviceBusy { .. }) => {
            return ActionOutcome::Busy(
                "SuperNova GUI is busy with the controller. Save skipped.".to_owned(),
            );
        }
        Err(err) => return ActionOutcome::Error(err.to_string()),
    };
    match save_config_page(&mut transport) {
        Ok(()) => ActionOutcome::Saved {
            message: "Configuration saved to controller Flash (0x08/03).".to_owned(),
        },
        Err(err) => ActionOutcome::Error(err.to_string()),
    }
}

/// Performs a RAM-only controller identification pulse (panel color flash + 200 ms rumble),
/// strictly gated by `ensure_device_fw_writable()`. Never calls `SaveConfigPage`.
pub fn identify_pad(target: Option<&str>, flash_rgb: [u8; 3]) -> ActionOutcome {
    let mut transport = match open_target_for_write(target) {
        Ok(t) => t,
        Err(CoreError::DeviceBusy { .. }) => {
            return ActionOutcome::Busy(
                "SuperNova GUI is busy with the controller. Identify skipped.".to_owned(),
            );
        }
        Err(err) => return ActionOutcome::Error(err.to_string()),
    };

    let original_color = read_light_color(&mut transport, LightZone::Panel as u8).ok();
    let flash_res = apply_identity_panel_color(&mut transport, flash_rgb);
    let rumble_res = test_vibrate(&mut transport, 40, 40, 0, 0);
    if flash_res.is_ok() || rumble_res.is_ok() {
        std::thread::sleep(Duration::from_millis(200));
    }
    if rumble_res.is_ok() {
        let _ = test_vibrate(&mut transport, 0, 0, 0, 0);
    }

    let mut restore_failed = false;
    if flash_res.is_ok() {
        match original_color {
            Some(orig) => {
                if update_light_color(
                    &mut transport,
                    LightZone::Panel as u8,
                    RAM_ONLY_OPTS,
                    |lc| {
                        lc.leds = orig.leds;
                        Ok(())
                    },
                )
                .is_err()
                {
                    restore_failed = true;
                }
            }
            None => restore_failed = true,
        }
    }

    if let Err(err) = flash_res.and(rumble_res) {
        return ActionOutcome::Error(err.to_string());
    }

    ActionOutcome::Applied {
        dirty_ram: restore_failed,
        message: if restore_failed {
            "Identified pad (warning: panel color restore failed in RAM)".to_owned()
        } else {
            "Identified pad (RAM-only flash + 200 ms pulse)".to_owned()
        },
    }
}

/// Raises an existing `supernova-gui` instance via `SHOW\n` (or `SHOW <selector>\n` when a
/// validated non-alias selector is supplied), or safely spawns the sibling binary (`Delta-4`).
pub fn open_or_spawn_gui_for_device(
    sock_path: &Path,
    selector: Option<&str>,
) -> Result<(), String> {
    let clean_sel = match selector {
        Some(raw) => Some(validate_device_selector(raw).map_err(|e| e.to_string())?),
        None => None,
    };
    let send_res = match clean_sel.as_deref() {
        Some(sel) => send_show_device(sock_path, sel),
        None => send_show(sock_path),
    };
    match send_res {
        Ok(()) => return Ok(()),
        Err(CoreError::Io { ref source, .. })
            if matches!(
                source.kind(),
                ErrorKind::NotFound | ErrorKind::ConnectionRefused
            ) => {}
        Err(err) => return Err(format!("failed to raise existing supernova-gui: {err}")),
    }

    match clean_sel.as_deref() {
        Some(sel) => spawn_sibling_detached_args("supernova-gui", &["--device", sel])
            .map_err(|err| err.to_string()),
        None => spawn_sibling_detached("supernova-gui").map_err(|err| err.to_string()),
    }
}

fn build_notification_connection() -> Result<zbus::blocking::Connection, String> {
    zbus::blocking::connection::Builder::session()
        .map_err(|err| format!("session bus builder failed: {err}"))?
        .method_timeout(DBUS_NOTIFY_TIMEOUT)
        .build()
        .map_err(|err| format!("notification bus unavailable: {err}"))
}

#[must_use]
fn should_retry_notify(reused_cached: bool, conn_closed: bool, err: &zbus::Error) -> bool {
    if !reused_cached {
        return false;
    }
    if conn_closed {
        return true;
    }
    // `Connection::is_closed()` loads with `Ordering::Relaxed` and can lag behind the
    // background reader exiting; retry disconnect I/O errors, but never `TimedOut`
    // (which `zbus` also wraps in `Error::InputOutput` on `method_timeout`).
    matches!(
        err,
        zbus::Error::InputOutput(io_err)
            if matches!(
                io_err.kind(),
                ErrorKind::BrokenPipe
                    | ErrorKind::ConnectionReset
                    | ErrorKind::ConnectionAborted
                    | ErrorKind::NotConnected
                    | ErrorKind::UnexpectedEof
            )
    )
}

fn call_notify(
    conn: &zbus::blocking::Connection,
    payload: &NotifyPayload<'_>,
) -> zbus::Result<zbus::message::Message> {
    conn.call_method(
        Some("org.freedesktop.Notifications"),
        "/org/freedesktop/Notifications",
        Some("org.freedesktop.Notifications"),
        "Notify",
        payload,
    )
}

/// Sends a bounded best-effort desktop notification via `org.freedesktop.Notifications`,
/// caching one `zbus::blocking::Connection` and reconnecting only on error/disconnect.
/// `body` is XML-escaped (`&`, `<`, `>`) strictly at the transport boundary.
pub fn send_notification(summary: &str, body: &str, critical: bool) {
    let escaped_body = xml_escape(body);
    let urgency: u8 = if critical { 2 } else { 1 };
    let mut hints: HashMap<&str, Value<'_>> = HashMap::new();
    hints.insert("urgency", Value::from(urgency));
    let actions: &[&str] = &[];
    let expire_ms: i32 = if critical { 0 } else { 6000 };
    let payload: NotifyPayload<'_> = (
        "supernova-tray",
        0u32,
        "supernova-gui",
        summary,
        escaped_body.as_str(),
        actions,
        hints,
        expire_ms,
    );

    let cached = NOTIFY_CONN
        .lock()
        .unwrap_or_else(|e| e.into_inner())
        .take()
        .filter(|c| !c.is_closed());
    let reused_cached = cached.is_some();

    let conn = match cached {
        Some(c) => c,
        None => match build_notification_connection() {
            Ok(c) => c,
            Err(err) => {
                eprintln!("supernova-tray: {err}");
                return;
            }
        },
    };

    match call_notify(&conn, &payload) {
        Ok(_) => {
            *NOTIFY_CONN.lock().unwrap_or_else(|e| e.into_inner()) = Some(conn);
        }
        Err(err) => {
            if should_retry_notify(reused_cached, conn.is_closed(), &err) {
                match build_notification_connection() {
                    Ok(fresh) => match call_notify(&fresh, &payload) {
                        Ok(_) => {
                            *NOTIFY_CONN.lock().unwrap_or_else(|e| e.into_inner()) = Some(fresh);
                        }
                        Err(retry_err) => {
                            eprintln!("supernova-tray: notification failed: {retry_err}");
                        }
                    },
                    Err(conn_err) => {
                        eprintln!("supernova-tray: {conn_err}");
                    }
                }
            } else {
                eprintln!("supernova-tray: notification failed: {err}");
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use supernova_core::model::ConnectionKind;

    struct FakePort {
        hw_result: fn() -> Result<TraySnapshot, CoreError>,
        ipc_result: fn() -> Result<StatusSnapshot, CoreError>,
        hint: Option<&'static str>,
    }

    impl PollPort for FakePort {
        fn try_poll_hardware(&self) -> Result<TraySnapshot, CoreError> {
            (self.hw_result)()
        }

        fn query_gui_status(&self) -> Result<StatusSnapshot, CoreError> {
            (self.ipc_result)()
        }

        fn diagnose_access_hint(&self) -> Option<String> {
            self.hint.map(str::to_owned)
        }
    }

    #[test]
    fn poll_fallback_uses_ipc_status_when_lock_nb_busy() {
        let port = FakePort {
            hw_result: || Err(CoreError::DeviceBusy { waited_ms: 0 }),
            ipc_result: || {
                Ok(StatusSnapshot {
                    connected: true,
                    busy: true,
                    connection: Some(ConnectionKind::Dongle24Ghz),
                    battery_percent: Some(64),
                    dirty_ram: true,
                    ..Default::default()
                })
            },
            hint: None,
        };

        match poll_with_fallback(&port) {
            PollOutcome::IpcStatus(st) => {
                assert!(st.connected);
                assert_eq!(st.battery_percent, Some(64));
                assert!(st.dirty_ram);
            }
            other => panic!("expected IpcStatus fallback, got {other:?}"),
        }
    }

    #[test]
    fn poll_fallback_reports_busy_unavailable_when_ipc_also_fails() {
        let port = FakePort {
            hw_result: || Err(CoreError::DeviceBusy { waited_ms: 0 }),
            ipc_result: || {
                Err(CoreError::InvalidFrame {
                    reason: "IPC timeout",
                })
            },
            hint: None,
        };

        assert!(matches!(
            poll_with_fallback(&port),
            PollOutcome::BusyUnavailable(_)
        ));
    }

    #[test]
    fn poll_fallback_returns_access_hint_when_disconnected() {
        let port = FakePort {
            hw_result: || Err(CoreError::DeviceNotFound),
            ipc_result: || Err(CoreError::DeviceNotFound),
            hint: Some("udev rule needed"),
        };

        match poll_with_fallback(&port) {
            PollOutcome::Disconnected { hint, error } => {
                assert_eq!(hint.as_deref(), Some("udev rule needed"));
                assert!(error.is_none());
            }
            other => panic!("expected Disconnected with hint, got {other:?}"),
        }
    }

    #[test]
    fn poll_fallback_prefers_direct_hardware_when_lock_acquired() {
        let port = FakePort {
            hw_result: || {
                Ok(TraySnapshot {
                    connected: true,
                    battery_percent: Some(88),
                    ..Default::default()
                })
            },
            ipc_result: || {
                Err(CoreError::InvalidFrame {
                    reason: "should not be called",
                })
            },
            hint: None,
        };

        match poll_with_fallback(&port) {
            PollOutcome::DirectHardware(snap) => {
                assert!(snap.connected);
                assert_eq!(snap.battery_percent, Some(88));
            }
            other => panic!("expected DirectHardware, got {other:?}"),
        }
    }

    #[test]
    fn ram_only_opts_never_auto_saves_to_flash() {
        const {
            assert!(!RAM_ONLY_OPTS.save);
            assert!(!RAM_ONLY_OPTS.auto_backup);
        }
    }

    #[test]
    fn notify_payload_dbus_signature_matches_spec() {
        const NOTIFY_SIGNATURE: &str = "susssasa{sv}i";
        assert_eq!(
            <NotifyPayload<'_> as zbus::zvariant::Type>::SIGNATURE,
            NOTIFY_SIGNATURE
        );
    }

    #[test]
    fn notify_retry_only_on_closed_reused_connection() {
        let non_io = zbus::Error::InvalidField;
        assert!(should_retry_notify(true, true, &non_io));
        assert!(!should_retry_notify(true, false, &non_io));
        assert!(!should_retry_notify(false, true, &non_io));
        assert!(!should_retry_notify(false, false, &non_io));
    }

    #[test]
    fn notify_retry_on_disconnect_io_errors_before_is_closed_flips() {
        for kind in [
            ErrorKind::BrokenPipe,
            ErrorKind::ConnectionReset,
            ErrorKind::ConnectionAborted,
            ErrorKind::NotConnected,
            ErrorKind::UnexpectedEof,
        ] {
            let err = zbus::Error::from(std::io::Error::from(kind));
            assert!(
                should_retry_notify(true, false, &err),
                "expected retry on reused conn for {kind:?}"
            );
            assert!(
                !should_retry_notify(false, false, &err),
                "must not retry on fresh conn for {kind:?}"
            );
        }
    }

    #[test]
    fn notify_retry_skips_timeout_and_non_disconnect_io_errors() {
        for kind in [
            ErrorKind::TimedOut,
            ErrorKind::WouldBlock,
            ErrorKind::Interrupted,
            ErrorKind::PermissionDenied,
            ErrorKind::Other,
        ] {
            let err = zbus::Error::from(std::io::Error::from(kind));
            assert!(
                !should_retry_notify(true, false, &err),
                "must not retry on non-disconnect I/O error {kind:?}"
            );
            assert!(
                should_retry_notify(true, true, &err),
                "closed reused conn should still retry even for {kind:?}"
            );
        }
    }

    #[test]
    fn merge_gui_status_updates_only_matching_busy_mac() {
        let mut devices = vec![
            DeviceSummary {
                id: "aabbccddeeff".to_owned(),
                alias: Some("PadAlpha".to_owned()),
                pad_mac: Some("AA:BB:CC:DD:EE:FF".to_owned()),
                mode: Some("busy".to_owned()),
                ..Default::default()
            },
            DeviceSummary {
                id: "112233445566".to_owned(),
                alias: Some("PadBeta".to_owned()),
                pad_mac: Some("11:22:33:44:55:66".to_owned()),
                mode: Some("xinput".to_owned()),
                battery_percent: Some(93),
                connection: Some(ConnectionKind::WiredUsbC),
                ..Default::default()
            },
        ];
        let mut per_pad = std::collections::BTreeMap::new();
        let ipc = StatusSnapshot {
            connected: true,
            demo: false,
            busy: true,
            pad_mac: Some("aa-bb-cc-dd-ee-ff".to_owned()),
            battery_percent: Some(97),
            charging: true,
            connection: Some(ConnectionKind::Dongle24Ghz),
            pad_fw: Some("V1.2.4".to_owned()),
            dongle_fw: Some("0250917A".to_owned()),
            layout: Some(DpadLayout::BayxSwitch),
            brightness: Some(50),
            vibration_level: Some(100),
            dirty_ram: true,
            ..Default::default()
        };

        assert!(merge_gui_status_into_busy_devices(
            &mut devices,
            &mut per_pad,
            &ipc
        ));
        assert_eq!(devices[0].mode.as_deref(), Some("gui_busy"));
        assert_eq!(devices[0].battery_percent, Some(97));
        assert!(devices[0].charging);
        assert_eq!(devices[0].connection, Some(ConnectionKind::Dongle24Ghz));
        assert_eq!(devices[0].pad_fw.as_deref(), Some("V1.2.4"));
        assert_eq!(devices[0].dongle_fw.as_deref(), Some("0250917A"));
        let merged_pad = per_pad.get("aabbccddeeff").expect("merged per_pad entry");
        assert!(merged_pad.dirty_ram);
        assert_eq!(merged_pad.layout, Some(DpadLayout::BayxSwitch));
        assert_eq!(merged_pad.brightness, Some(50));
        assert_eq!(merged_pad.vibration_level, Some(100));

        // Healthy second pad must stay completely untouched.
        assert_eq!(devices[1].mode.as_deref(), Some("xinput"));
        assert_eq!(devices[1].battery_percent, Some(93));
        assert!(!devices[1].charging);
        assert_eq!(devices[1].connection, Some(ConnectionKind::WiredUsbC));
        assert!(!per_pad.contains_key("112233445566"));

        // Mismatched MAC, disconnected, demo, or missing MAC must NOT merge.
        for bad_ipc in [
            StatusSnapshot {
                pad_mac: Some("de:ad:be:ef:00:01".to_owned()),
                ..ipc.clone()
            },
            StatusSnapshot {
                connected: false,
                ..ipc.clone()
            },
            StatusSnapshot {
                demo: true,
                ..ipc.clone()
            },
            StatusSnapshot {
                pad_mac: None,
                ..ipc.clone()
            },
            StatusSnapshot {
                pad_mac: Some("aa:bb".to_owned()),
                ..ipc.clone()
            },
        ] {
            let mut untouched = vec![DeviceSummary {
                id: "aabbccddeeff".to_owned(),
                pad_mac: Some("aa:bb:cc:dd:ee:ff".to_owned()),
                mode: Some("busy".to_owned()),
                ..Default::default()
            }];
            let mut untouched_per = std::collections::BTreeMap::new();
            assert!(!merge_gui_status_into_busy_devices(
                &mut untouched,
                &mut untouched_per,
                &bad_ipc
            ));
            assert_eq!(untouched[0].mode.as_deref(), Some("busy"));
            assert_eq!(untouched[0].battery_percent, None);
            assert!(untouched_per.is_empty());
        }

        // IPC connected with busy=false merges telemetry without claiming gui_busy,
        // and dirty_ram=false explicitly clears stale GUI dirty state so do_poll does not stick it.
        let mut non_busy_ipc_dev = vec![DeviceSummary {
            id: "aabbccddeeff".to_owned(),
            pad_mac: Some("aa:bb:cc:dd:ee:ff".to_owned()),
            mode: Some("busy".to_owned()),
            ..Default::default()
        }];
        let mut non_busy_per = std::collections::BTreeMap::from([(
            "aabbccddeeff".to_owned(),
            PerPadState {
                layout: Some(DpadLayout::AbxyXbox),
                brightness: Some(25),
                vibration_level: Some(50),
                dirty_ram: true,
                ..Default::default()
            },
        )]);
        let open_idle_ipc = StatusSnapshot {
            busy: false,
            dirty_ram: false,
            layout: None,
            brightness: None,
            vibration_level: None,
            ..ipc
        };
        assert!(merge_gui_status_into_busy_devices(
            &mut non_busy_ipc_dev,
            &mut non_busy_per,
            &open_idle_ipc
        ));
        assert_eq!(non_busy_ipc_dev[0].mode.as_deref(), Some("busy"));
        assert_eq!(non_busy_ipc_dev[0].battery_percent, Some(97));
        let updated_pad = non_busy_per
            .get("aabbccddeeff")
            .expect("updated per_pad entry");
        assert!(!updated_pad.dirty_ram);
        assert_eq!(updated_pad.layout, Some(DpadLayout::AbxyXbox));
        assert_eq!(updated_pad.brightness, Some(25));
        assert_eq!(updated_pad.vibration_level, Some(50));
    }
}
