//! Hardware/IPC coexistence backend, safe GUI launcher (`Delta-4`),
//! RAM-only quick writes (`Delta-3`), and bounded D-Bus desktop notifications.

use std::collections::HashMap;
use std::io::ErrorKind;
use std::path::Path;
use std::sync::Mutex;
use std::time::Duration;

use supernova_core::error::CoreError;
use supernova_core::ipc::{
    GUI_LOCK_TIMEOUT, StatusSnapshot, diagnose_device_access, now_epoch_ms, query_status,
    send_show, spawn_sibling_detached,
};
use supernova_core::model::{DpadLayout, Percent};
use supernova_core::ops::{
    WriteOptions, ensure_super_nova, read_dpad_param, read_light_param, read_vibrate,
    save_config_page, update_dpad_param, update_light_param, update_vibrate,
};
use supernova_core::snapshot::read_status;
use supernova_core::transport::HidrawTransport;
use zbus::zvariant::Value;

use crate::state::{TraySnapshot, xml_escape};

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
        let mut transport = HidrawTransport::open_first()?;
        let status = read_status(&mut transport)?;
        let dpad = read_dpad_param(&mut transport).ok();
        let light = read_light_param(&mut transport).ok();
        let vibrate = read_vibrate(&mut transport).ok();

        Ok(TraySnapshot {
            connected: true,
            demo: false,
            busy: false,
            connection: Some(status.connection),
            battery_percent: status.device_info.battery_percent,
            charging: status.device_info.charging,
            pad_fw: Some(status.device_info.firmware_string()),
            dongle_fw: status.dongle_version.map(|v| v.firmware_hex()),
            layout: dpad.map(|d| d.layout),
            brightness: light.map(|l| l.brightness.get()),
            vibration_level: vibrate.map(|v| v.left_grip.get().max(v.right_grip.get())),
            dirty_ram: false,
            local_dirty_since_ms: None,
            last_seen_saved_ms: 0,
            access_hint: None,
            last_error: None,
            updated_at_epoch_ms: now_epoch_ms(),
        })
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

/// Applies a RAM-only layout change (`0x09/0x01`, `save: false`, `Delta-3`).
pub fn apply_layout_ram(layout: DpadLayout) -> ActionOutcome {
    let mut transport = match HidrawTransport::open_first_wait(GUI_LOCK_TIMEOUT) {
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
pub fn apply_brightness_ram(percent: u8) -> ActionOutcome {
    let pct = match Percent::new(percent) {
        Ok(p) => p,
        Err(err) => return ActionOutcome::Error(err.to_string()),
    };
    let mut transport = match HidrawTransport::open_first_wait(GUI_LOCK_TIMEOUT) {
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
pub fn apply_vibration_ram(percent: u8) -> ActionOutcome {
    let pct = match Percent::new(percent) {
        Ok(p) => p,
        Err(err) => return ActionOutcome::Error(err.to_string()),
    };
    let mut transport = match HidrawTransport::open_first_wait(GUI_LOCK_TIMEOUT) {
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
pub fn commit_save_to_pad() -> ActionOutcome {
    let mut transport = match HidrawTransport::open_first_wait(GUI_LOCK_TIMEOUT) {
        Ok(t) => t,
        Err(CoreError::DeviceBusy { .. }) => {
            return ActionOutcome::Busy(
                "SuperNova GUI is busy with the controller. Save skipped.".to_owned(),
            );
        }
        Err(err) => return ActionOutcome::Error(err.to_string()),
    };
    if let Err(err) = ensure_super_nova(&mut transport) {
        return ActionOutcome::Error(err.to_string());
    }
    match save_config_page(&mut transport) {
        Ok(()) => ActionOutcome::Saved {
            message: "Configuration saved to controller Flash (0x08/03).".to_owned(),
        },
        Err(err) => ActionOutcome::Error(err.to_string()),
    }
}

/// Raises an existing `supernova-gui` instance via `SHOW\n`, or safely spawns
/// the sibling binary via `supernova_core::ipc::spawn_sibling_detached` (`Delta-4`).
pub fn open_or_spawn_gui(sock_path: &Path) -> Result<(), String> {
    match send_show(sock_path) {
        Ok(()) => return Ok(()),
        Err(CoreError::Io { ref source, .. })
            if matches!(
                source.kind(),
                ErrorKind::NotFound | ErrorKind::ConnectionRefused
            ) => {}
        Err(err) => return Err(format!("failed to raise existing supernova-gui: {err}")),
    }

    spawn_sibling_detached("supernova-gui").map_err(|err| err.to_string())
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
}
