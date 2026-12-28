//! Headless IPC contract, runtime-dir validation, RAII `flock` coordination,
//! passive device access diagnostics, and sibling binary resolution.
//!
//! Strictly free of GUI/Slint and D-Bus dependencies so `supernova-gui`,
//! `supernova-cli`, and future `supernova-tray` share one single source of truth.

use crate::error::CoreError;
use crate::model::{ConnectionKind, DpadLayout};
use crate::ops::open_owner_lock_file;
use crate::safety::{PID_DONGLE, PID_WIRED, VENDOR_ID, is_allowed_usb_interface};
use crate::transport::{parse_hid_id, probe_hidraw_config_descriptor, read_usb_interface_num};
use crate::usb_env::{
    DS4_PID, DS4_VID, ForeignPersonality, SWITCH_PRO_PID, SWITCH_PRO_VID, UsbcEnv,
    X360_GENERIC_PID, X360_GENERIC_VID, classify_foreign_usb, format_ds4_recovery_hint,
    format_x360_recovery_hint, probe_usbc_env, switch_pro_lock_summary,
};
use serde::{Deserialize, Serialize};
use std::fs::{self, File, OpenOptions};
use std::io::{self, BufRead, BufReader, ErrorKind, Read, Write};
use std::os::fd::AsRawFd;
use std::os::unix::fs::{FileTypeExt, MetadataExt, OpenOptionsExt};
use std::os::unix::net::UnixStream;
use std::os::unix::process::CommandExt;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

pub const GUI_SOCKET_NAME: &str = "supernova-gui.sock";
pub const GUI_LOCK_NAME: &str = "supernova-gui.sock.lock";
pub const TRAY_LOCK_NAME: &str = "supernova-tray.lock";

pub const CMD_SHOW: &[u8] = b"SHOW\n";
pub const CMD_STATUS: &[u8] = b"STATUS\n";
pub const REPLY_OK: &[u8] = b"OK\n";
pub const REPLY_ERR: &[u8] = b"ERR\n";

pub const MAX_IPC_CMD_BYTES: usize = 64;
pub const MAX_DEVICE_SELECTOR_LEN: usize = 48;
pub const MAX_STATUS_BYTES: usize = 4096;

pub const IPC_IO_TIMEOUT: Duration = Duration::from_millis(500);
pub const CLI_LOCK_TIMEOUT: Duration = Duration::from_secs(2);
pub const GUI_LOCK_TIMEOUT: Duration = Duration::from_millis(500);
pub const CONNECT_RETRY_WINDOW: Duration = Duration::from_millis(600);

const LOCK_POLL_STEP: Duration = Duration::from_millis(20);
const CONNECT_RETRY_STEP: Duration = Duration::from_millis(25);

pub const FALLBACK_GUI_BINARY: &str = "/usr/bin/supernova-gui";

const SYS_HIDRAW: &str = "/sys/class/hidraw";
const SYS_USB_DEVICES: &str = "/sys/bus/usb/devices";
const DEV_ROOT: &str = "/dev";

/// Returns the current process effective UID.
#[must_use]
pub fn current_euid() -> u32 {
    // SAFETY: `geteuid()` has no preconditions and cannot fail.
    unsafe { libc::geteuid() }
}

/// Converts a raw POSIX return code (`-1` on error) into `io::Result`.
pub fn check_posix_rc(rc: libc::c_int) -> io::Result<libc::c_int> {
    if rc < 0 {
        Err(io::Error::last_os_error())
    } else {
        Ok(rc)
    }
}

/// Returns current Unix timestamp in milliseconds.
#[must_use]
pub fn now_epoch_ms() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .ok()
        .and_then(|d| u64::try_from(d.as_millis()).ok())
        .unwrap_or(0)
}

/// Resolves and validates `$XDG_RUNTIME_DIR` (`uid == euid`, `0700`, `O_NOFOLLOW`).
pub fn runtime_dir() -> Result<PathBuf, CoreError> {
    let raw = std::env::var_os("XDG_RUNTIME_DIR").ok_or_else(|| CoreError::Io {
        context: "XDG_RUNTIME_DIR is not set (refusing unsafe runtime path)".to_owned(),
        source: io::Error::new(ErrorKind::NotFound, "XDG_RUNTIME_DIR unset"),
    })?;
    validate_runtime_dir(Path::new(&raw))
}

/// Validates that `dir` is an absolute, non-symlink directory owned by `euid`
/// with no group/other permissions (`mode & 0o077 == 0`), opened via `O_NOFOLLOW`.
pub fn validate_runtime_dir(dir: &Path) -> Result<PathBuf, CoreError> {
    if !dir.is_absolute() {
        return Err(CoreError::Io {
            context: format!("XDG_RUNTIME_DIR must be absolute, got '{}'", dir.display()),
            source: io::Error::new(ErrorKind::InvalidInput, "relative runtime dir"),
        });
    }
    let dir_file = OpenOptions::new()
        .read(true)
        .custom_flags(libc::O_NOFOLLOW | libc::O_CLOEXEC | libc::O_DIRECTORY)
        .open(dir)
        .map_err(|source| CoreError::Io {
            context: format!("failed to open XDG_RUNTIME_DIR '{}'", dir.display()),
            source,
        })?;
    let meta = dir_file.metadata().map_err(|source| CoreError::Io {
        context: format!("failed to stat XDG_RUNTIME_DIR '{}'", dir.display()),
        source,
    })?;
    let euid = current_euid();
    if !meta.is_dir() || meta.uid() != euid || (meta.mode() & 0o077) != 0 {
        return Err(CoreError::Io {
            context: format!(
                "XDG_RUNTIME_DIR '{}' must be a 0700 directory owned by uid {euid} (got uid {} mode {:o})",
                dir.display(),
                meta.uid(),
                meta.mode() & 0o777
            ),
            source: io::Error::new(ErrorKind::PermissionDenied, "insecure runtime dir"),
        });
    }
    Ok(dir.to_path_buf())
}

/// Returns `$XDG_RUNTIME_DIR/supernova-gui.sock` after validating `$XDG_RUNTIME_DIR`.
pub fn gui_socket_path() -> Result<PathBuf, CoreError> {
    Ok(runtime_dir()?.join(GUI_SOCKET_NAME))
}

/// Returns `$XDG_RUNTIME_DIR/supernova-gui.sock.lock` after validating `$XDG_RUNTIME_DIR`.
pub fn gui_lock_path() -> Result<PathBuf, CoreError> {
    Ok(runtime_dir()?.join(GUI_LOCK_NAME))
}

/// Returns `$XDG_RUNTIME_DIR/supernova-tray.lock` after validating `$XDG_RUNTIME_DIR`.
pub fn tray_lock_path() -> Result<PathBuf, CoreError> {
    Ok(runtime_dir()?.join(TRAY_LOCK_NAME))
}

/// Returns `<dir>/supernova-gui.sock` after validating `dir`.
pub fn gui_socket_path_in_dir(dir: &Path) -> Result<PathBuf, CoreError> {
    Ok(validate_runtime_dir(dir)?.join(GUI_SOCKET_NAME))
}

/// Returns `<dir>/supernova-tray.lock` after validating `dir`.
pub fn tray_lock_path_in_dir(dir: &Path) -> Result<PathBuf, CoreError> {
    Ok(validate_runtime_dir(dir)?.join(TRAY_LOCK_NAME))
}

/// Validates a per-device lock key (`[A-Za-z0-9_-]{1,64}`), rejecting path traversal.
pub fn sanitize_lock_key(key: &str) -> Result<String, CoreError> {
    if key.is_empty()
        || key.len() > 64
        || !key
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || b == b'-' || b == b'_')
    {
        return Err(CoreError::InvalidValue {
            field: "lock_key",
            detail: format!("invalid device lock key '{key}'"),
        });
    }
    Ok(key.to_owned())
}

/// Returns `$XDG_RUNTIME_DIR/supernova-hidraw-<key>.lock` after validating both dir and key.
pub fn hidraw_lock_path_for(dev_key: &str) -> Result<PathBuf, CoreError> {
    let dir = runtime_dir()?;
    hidraw_lock_path_for_in_dir(&dir, dev_key)
}

/// Returns `<dir>/supernova-hidraw-<key>.lock` after validating both `dir` and `dev_key`.
pub fn hidraw_lock_path_for_in_dir(dir: &Path, dev_key: &str) -> Result<PathBuf, CoreError> {
    let clean = sanitize_lock_key(dev_key)?;
    Ok(validate_runtime_dir(dir)?.join(format!("supernova-hidraw-{clean}.lock")))
}

/// Derives `<sock_path>.lock` for a given Unix socket path.
#[must_use]
pub fn lock_path_for(sock_path: &Path) -> PathBuf {
    let mut os = sock_path.as_os_str().to_os_string();
    os.push(".lock");
    PathBuf::from(os)
}

/// Exclusive RAII `flock(LOCK_EX)` guard coordinating access to `/dev/hidraw*`
/// across `supernova-gui`, `supernova-cli`, and `supernova-tray`.
pub struct HidLock {
    file: File,
}

impl HidLock {
    /// Non-blocking exclusive lock acquisition on an explicit owner-only lock path.
    pub fn try_acquire_at(path: &Path) -> Result<Self, CoreError> {
        let file = open_owner_lock_file(path)?;
        if try_flock_exclusive(&file, path)? {
            Ok(Self { file })
        } else {
            Err(CoreError::DeviceBusy { waited_ms: 0 })
        }
    }

    /// Bounded-timeout exclusive lock acquisition on an explicit owner-only lock path.
    pub fn acquire_timeout_at(path: &Path, timeout: Duration) -> Result<Self, CoreError> {
        let file = open_owner_lock_file(path)?;
        let start = Instant::now();
        let deadline = start + timeout;
        loop {
            if try_flock_exclusive(&file, path)? {
                return Ok(Self { file });
            }
            let remaining = deadline.saturating_duration_since(Instant::now());
            if remaining.is_zero() {
                let waited_ms = u64::try_from(start.elapsed().as_millis()).unwrap_or(u64::MAX);
                return Err(CoreError::DeviceBusy { waited_ms });
            }
            thread::sleep(remaining.min(LOCK_POLL_STEP));
        }
    }

    /// Non-blocking exclusive lock acquisition for a specific sanitized device key.
    pub fn try_acquire_for(dev_key: &str) -> Result<Self, CoreError> {
        let path = hidraw_lock_path_for(dev_key)?;
        Self::try_acquire_at(&path)
    }

    /// Bounded-timeout exclusive lock acquisition for a specific sanitized device key.
    pub fn acquire_timeout_for(dev_key: &str, timeout: Duration) -> Result<Self, CoreError> {
        let path = hidraw_lock_path_for(dev_key)?;
        Self::acquire_timeout_at(&path, timeout)
    }
}

impl Drop for HidLock {
    fn drop(&mut self) {
        // SAFETY: `self.file` holds a valid, live file descriptor owned exclusively by `self`.
        let _ = unsafe { libc::flock(self.file.as_raw_fd(), libc::LOCK_UN) };
    }
}

fn try_flock_exclusive(file: &File, path: &Path) -> Result<bool, CoreError> {
    // SAFETY: `file` holds a valid, live file descriptor owned by the caller.
    let rc = unsafe { libc::flock(file.as_raw_fd(), libc::LOCK_EX | libc::LOCK_NB) };
    match check_posix_rc(rc) {
        Ok(_) => Ok(true),
        Err(err)
            if err.kind() == ErrorKind::WouldBlock
                || err.raw_os_error() == Some(libc::EWOULDBLOCK)
                || err.raw_os_error() == Some(libc::EAGAIN) =>
        {
            Ok(false)
        }
        Err(source) => Err(CoreError::Io {
            context: format!("flock failed on '{}'", path.display()),
            source,
        }),
    }
}

/// Validates a device selector passed via `--device <selector>` or IPC `SHOW <selector>\n`.
/// Strictly rejects empty, oversized (`> 48` bytes), whitespace, control, or arbitrary path inputs;
/// permits either exact `/dev/hidraw<digits>` or `[A-Za-z0-9._:-]{1,48}`.
pub fn validate_device_selector(raw: &str) -> Result<String, CoreError> {
    if raw.is_empty() || raw.len() > MAX_DEVICE_SELECTOR_LEN {
        return Err(CoreError::InvalidValue {
            field: "device",
            detail: format!("device selector length must be 1..={MAX_DEVICE_SELECTOR_LEN} bytes"),
        });
    }
    let valid = if let Some(rest) = raw.strip_prefix("/dev/hidraw") {
        !rest.is_empty() && rest.len() <= 8 && rest.bytes().all(|b| b.is_ascii_digit())
    } else {
        raw != "."
            && raw != ".."
            && raw
                .bytes()
                .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'-' | b'_' | b'.' | b':'))
    };
    if !valid {
        return Err(CoreError::InvalidValue {
            field: "device",
            detail: format!("invalid device selector {raw:?}"),
        });
    }
    Ok(raw.to_owned())
}

/// Supported read-only / window-raise IPC commands (no write-proxy in v1).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum IpcCommand {
    Show,
    ShowDevice(String),
    Status,
}

/// Parses an inbound IPC command frame, rejecting oversized or unknown payloads.
#[must_use]
pub fn parse_ipc_command(raw: &[u8]) -> Option<IpcCommand> {
    if raw.is_empty() || raw.len() > MAX_IPC_CMD_BYTES {
        return None;
    }
    let trimmed = raw.trim_ascii();
    if trimmed == b"SHOW" {
        Some(IpcCommand::Show)
    } else if trimmed == b"STATUS" {
        Some(IpcCommand::Status)
    } else if let Some(rest) = trimmed.strip_prefix(b"SHOW ") {
        let sel = std::str::from_utf8(rest).ok()?;
        let clean = validate_device_selector(sel).ok()?;
        Some(IpcCommand::ShowDevice(clean))
    } else {
        None
    }
}

/// Formats a validated `SHOW <selector>\n` IPC frame guaranteed to fit within `MAX_IPC_CMD_BYTES`.
pub fn format_show_device_cmd(selector: &str) -> Result<Vec<u8>, CoreError> {
    let clean = validate_device_selector(selector)?;
    let mut out = Vec::with_capacity(5 + clean.len() + 1);
    out.extend_from_slice(b"SHOW ");
    out.extend_from_slice(clean.as_bytes());
    out.push(b'\n');
    Ok(out)
}

/// Per-device summary embedded inside `StatusSnapshot` and fleet tray/CLI views.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct DeviceSummary {
    pub id: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub alias: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pad_mac: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pad_fw: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub dongle_fw: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub connection: Option<ConnectionKind>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mode: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub battery_percent: Option<u8>,
    #[serde(default)]
    pub charging: bool,
    #[serde(default)]
    pub fw_unverified: bool,
}

/// Read-only cached status payload returned by `STATUS\n` on `supernova-gui.sock`.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct StatusSnapshot {
    pub connected: bool,
    pub demo: bool,
    pub busy: bool,
    pub connection: Option<ConnectionKind>,
    pub battery_percent: Option<u8>,
    pub charging: bool,
    pub pad_fw: Option<String>,
    pub dongle_fw: Option<String>,
    pub layout: Option<DpadLayout>,
    pub brightness: Option<u8>,
    #[serde(default)]
    pub vibration_level: Option<u8>,
    pub dirty_ram: bool,
    #[serde(default)]
    pub last_saved_epoch_ms: u64,
    pub updated_at_epoch_ms: u64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pad_mac: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub alias: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub active_hidraw: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub active_usb_phys: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub dongle_mac: Option<String>,
    #[serde(default)]
    pub fw_unverified: bool,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub devices: Vec<DeviceSummary>,
}

/// Normalizes a MAC address string to lowercase ASCII hex digits without separators.
#[must_use]
pub fn normalize_mac_key(raw: &str) -> String {
    raw.chars()
        .filter(char::is_ascii_hexdigit)
        .flat_map(char::to_lowercase)
        .collect()
}

/// Target identity fields used to match a busy device entry against a `StatusSnapshot`.
#[derive(Debug, Clone, Copy, Default)]
pub struct BusyMatchTarget<'a> {
    pub pad_mac: Option<&'a str>,
    pub hidraw_path: Option<&'a str>,
    pub usb_phys: Option<&'a str>,
}

/// Returns `true` when a connected, non-demo `StatusSnapshot` unambiguously matches `target`:
/// 1. Normalized 12-hex `pad_mac` equality (if both sides have a 12-hex MAC, this is decisive
///    and a mismatch NEVER falls through to `active_hidraw`), OR
/// 2. Exact `active_hidraw` equality (guarded by `active_usb_phys` equality when both are `Some`).
#[must_use]
pub fn status_matches_busy_target(ipc: &StatusSnapshot, target: &BusyMatchTarget<'_>) -> bool {
    if !ipc.connected || ipc.demo {
        return false;
    }
    let ipc_mac = ipc
        .pad_mac
        .as_deref()
        .map(normalize_mac_key)
        .filter(|m| m.len() == 12);
    let tgt_mac = target
        .pad_mac
        .map(normalize_mac_key)
        .filter(|m| m.len() == 12);
    if let (Some(im), Some(tm)) = (ipc_mac.as_deref(), tgt_mac.as_deref()) {
        return im == tm;
    }
    if let (Some(ipc_path), Some(tgt_path)) = (ipc.active_hidraw.as_deref(), target.hidraw_path)
        && ipc_path == tgt_path
    {
        if let (Some(ipc_phys), Some(tgt_phys)) = (ipc.active_usb_phys.as_deref(), target.usb_phys)
        {
            return ipc_phys == tgt_phys;
        }
        return true;
    }
    false
}

/// Merges cached read-only telemetry from `ipc` into a matching `DeviceSummary`
/// using `dev.pad_mac` plus optional `(hidraw_path, usb_phys)` metadata.
/// Returns `true` when `ipc` matched and updated `dev`.
pub fn merge_status_into_device_summary(
    dev: &mut DeviceSummary,
    ipc: &StatusSnapshot,
    hidraw_path: Option<&str>,
    usb_phys: Option<&str>,
) -> bool {
    let target = BusyMatchTarget {
        pad_mac: dev.pad_mac.as_deref(),
        hidraw_path,
        usb_phys,
    };
    if !status_matches_busy_target(ipc, &target) {
        return false;
    }
    if ipc.alias.is_some() {
        dev.alias = ipc.alias.clone();
    }
    if ipc.pad_mac.is_some() {
        dev.pad_mac = ipc.pad_mac.clone();
    }
    if ipc.pad_fw.is_some() {
        dev.pad_fw = ipc.pad_fw.clone();
    }
    if ipc.dongle_fw.is_some() {
        dev.dongle_fw = ipc.dongle_fw.clone();
    }
    if ipc.connection.is_some() {
        dev.connection = ipc.connection;
    }
    if ipc.battery_percent.is_some() {
        dev.battery_percent = ipc.battery_percent;
    }
    dev.charging = ipc.charging;
    dev.fw_unverified = ipc.fw_unverified;
    if ipc.busy {
        dev.mode = Some("gui_busy".to_owned());
    }
    true
}

/// Reads a single newline-delimited (or EOF-terminated) frame up to `max_bytes`
/// without waiting for peer EOF after `\n`. Fails closed if length exceeds `max_bytes`.
pub fn read_bounded_frame(reader: &mut impl Read, max_bytes: usize) -> Result<Vec<u8>, CoreError> {
    let cap = max_bytes.saturating_add(1);
    let mut buf = Vec::with_capacity(cap.min(MAX_STATUS_BYTES + 1));
    let mut limited = BufReader::new(reader.take(u64::try_from(cap).unwrap_or(u64::MAX)));
    limited
        .read_until(b'\n', &mut buf)
        .map_err(|source| CoreError::Io {
            context: "IPC read".to_owned(),
            source,
        })?;
    if buf.len() > max_bytes {
        return Err(CoreError::InvalidFrame {
            reason: "IPC frame exceeds maximum allowed size",
        });
    }
    Ok(buf)
}

/// Serializes a `StatusSnapshot` reply (`JSON\n`), enforcing `<= 4 KiB`.
pub fn encode_status_reply(snapshot: &StatusSnapshot) -> Result<Vec<u8>, CoreError> {
    let mut out = serde_json::to_vec(snapshot)?;
    out.push(b'\n');
    if out.len() > MAX_STATUS_BYTES {
        return Err(CoreError::InvalidFrame {
            reason: "STATUS reply exceeds 4 KiB limit",
        });
    }
    Ok(out)
}

/// Parses and validates a `STATUS\n` reply, enforcing `<= 4 KiB`.
pub fn decode_status_reply(raw: &[u8]) -> Result<StatusSnapshot, CoreError> {
    if raw.len() > MAX_STATUS_BYTES {
        return Err(CoreError::InvalidFrame {
            reason: "STATUS reply exceeds 4 KiB limit",
        });
    }
    let trimmed = raw.trim_ascii();
    if trimmed.is_empty() {
        return Err(CoreError::InvalidFrame {
            reason: "empty STATUS reply",
        });
    }
    if trimmed == REPLY_ERR.trim_ascii() {
        return Err(CoreError::InvalidFrame {
            reason: "server rejected STATUS request",
        });
    }
    Ok(serde_json::from_slice(trimmed)?)
}

fn validate_socket_target(sock_path: &Path) -> Result<(), CoreError> {
    let meta = fs::symlink_metadata(sock_path).map_err(|source| CoreError::Io {
        context: format!("stat socket '{}'", sock_path.display()),
        source,
    })?;
    let euid = current_euid();
    if meta.file_type().is_symlink() || !meta.file_type().is_socket() || meta.uid() != euid {
        return Err(CoreError::Io {
            context: format!(
                "refusing untrusted socket '{}' (must be a Unix socket owned by uid {euid})",
                sock_path.display()
            ),
            source: io::Error::new(ErrorKind::PermissionDenied, "invalid socket target"),
        });
    }
    Ok(())
}

/// Sends a bounded command over `sock_path` with `IPC_IO_TIMEOUT` (`500 ms`).
pub fn send_raw_command(
    sock_path: &Path,
    payload: &[u8],
    max_reply_bytes: usize,
) -> Result<Vec<u8>, CoreError> {
    if payload.len() > MAX_IPC_CMD_BYTES {
        return Err(CoreError::PayloadTooLong {
            found: payload.len(),
            max: MAX_IPC_CMD_BYTES,
        });
    }
    validate_socket_target(sock_path)?;
    let mut stream = UnixStream::connect(sock_path).map_err(|source| CoreError::Io {
        context: format!("connect socket '{}'", sock_path.display()),
        source,
    })?;
    stream
        .set_read_timeout(Some(IPC_IO_TIMEOUT))
        .map_err(|source| CoreError::Io {
            context: "set IPC read timeout".to_owned(),
            source,
        })?;
    stream
        .set_write_timeout(Some(IPC_IO_TIMEOUT))
        .map_err(|source| CoreError::Io {
            context: "set IPC write timeout".to_owned(),
            source,
        })?;
    stream.write_all(payload).map_err(|source| CoreError::Io {
        context: "IPC write".to_owned(),
        source,
    })?;
    stream.flush().map_err(|source| CoreError::Io {
        context: "IPC flush".to_owned(),
        source,
    })?;
    read_bounded_frame(&mut stream, max_reply_bytes)
}

/// Sends `SHOW\n` and requires `OK\n`.
pub fn send_show(sock_path: &Path) -> Result<(), CoreError> {
    let reply = send_raw_command(sock_path, CMD_SHOW, MAX_IPC_CMD_BYTES)?;
    if reply.trim_ascii() == REPLY_OK.trim_ascii() {
        Ok(())
    } else {
        Err(CoreError::InvalidFrame {
            reason: "existing instance rejected SHOW request",
        })
    }
}

/// Sends `SHOW <selector>\n` (after strict selector validation) and requires `OK\n`.
pub fn send_show_device(sock_path: &Path, selector: &str) -> Result<(), CoreError> {
    let payload = format_show_device_cmd(selector)?;
    let reply = send_raw_command(sock_path, &payload, MAX_IPC_CMD_BYTES)?;
    if reply.trim_ascii() == REPLY_OK.trim_ascii() {
        Ok(())
    } else {
        Err(CoreError::InvalidFrame {
            reason: "existing instance rejected SHOW device request",
        })
    }
}

/// Sends `SHOW\n` (or `SHOW <selector>\n` when `selector` is `Some`) with short backoff
/// while the primary instance finishes binding. Never retries validation/security failures.
pub fn send_show_device_with_retry(
    sock_path: &Path,
    selector: Option<&str>,
    retry_window: Duration,
) -> Result<(), CoreError> {
    let deadline = Instant::now() + retry_window;
    loop {
        let res = match selector {
            Some(sel) => send_show_device(sock_path, sel),
            None => send_show(sock_path),
        };
        match res {
            Ok(()) => return Ok(()),
            Err(CoreError::Io { ref source, .. })
                if matches!(
                    source.kind(),
                    ErrorKind::NotFound | ErrorKind::ConnectionRefused | ErrorKind::WouldBlock
                ) && Instant::now() < deadline =>
            {
                thread::sleep(CONNECT_RETRY_STEP);
            }
            Err(err) => return Err(err),
        }
    }
}

/// Sends `SHOW\n` with short backoff while the primary instance finishes binding.
/// Never retries security failures (`PermissionDenied`) or malformed replies.
pub fn send_show_with_retry(sock_path: &Path, retry_window: Duration) -> Result<(), CoreError> {
    send_show_device_with_retry(sock_path, None, retry_window)
}

/// Queries the read-only `STATUS\n` snapshot from `supernova-gui.sock` (`<= 4 KiB`, `500 ms`).
pub fn query_status(sock_path: &Path) -> Result<StatusSnapshot, CoreError> {
    let reply = send_raw_command(sock_path, CMD_STATUS, MAX_STATUS_BYTES)?;
    decode_status_reply(&reply)
}

/// Returns `true` when `err` indicates the controller/dongle disconnected or went away.
#[must_use]
pub fn is_disconnect_error(err: &CoreError) -> bool {
    match err {
        CoreError::DeviceNotFound => true,
        CoreError::Io { source, .. } => {
            matches!(
                source.kind(),
                ErrorKind::NotFound | ErrorKind::BrokenPipe | ErrorKind::UnexpectedEof
            ) || matches!(
                source.raw_os_error(),
                Some(libc::ENODEV | libc::ENXIO | libc::EIO | libc::ESHUTDOWN)
            )
        }
        _ => false,
    }
}

/// Passive read-only diagnosis state for `/sys` + `/dev/hidraw*`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum DeviceAccessState {
    Ready {
        hidraw_paths: Vec<PathBuf>,
    },
    PermissionDenied {
        hidraw_paths: Vec<PathBuf>,
        message: String,
    },
    WrongModeHint {
        mode_hint: String,
        message: String,
    },
    NotFound,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DeviceAccessDiagnosis {
    pub state: DeviceAccessState,
    pub hint: String,
}

/// Outcome of probing read/write access on a `/dev/hidraw*` node.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HidrawAccess {
    Ready,
    PermissionDenied,
    /// Node disappeared mid-hotplug (`ENOENT`, `ENODEV`, `ENXIO`); must not be misreported as udev denial.
    Missing,
    /// Non-permission, non-hotplug error (`ELOOP`, `EBUSY`, `EMFILE`, `EIO`, etc.).
    Unavailable,
}

fn classify_hidraw_open_error(err: &io::Error) -> HidrawAccess {
    if err.kind() == ErrorKind::NotFound
        || matches!(err.raw_os_error(), Some(libc::ENODEV) | Some(libc::ENXIO))
    {
        HidrawAccess::Missing
    } else if err.kind() == ErrorKind::PermissionDenied
        || matches!(err.raw_os_error(), Some(libc::EACCES) | Some(libc::EPERM))
    {
        HidrawAccess::PermissionDenied
    } else {
        HidrawAccess::Unavailable
    }
}

/// Summary of relevant GameSir / alternate-mode USB devices visible under `/sys/bus/usb/devices`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct UsbPresence {
    pub has_wired: bool,
    pub has_dongle: bool,
    pub has_ds4: bool,
    /// `057e:2009` with `bcdDevice == 0020` (genuine Nintendo Switch Pro controllers excluded).
    pub has_switch: bool,
    /// `045e:028e` (generic Xbox 360 wired compatibility mode).
    pub has_x360_generic: bool,
}

impl UsbPresence {
    #[must_use]
    pub const fn has_supernova(&self) -> bool {
        self.has_wired || self.has_dongle
    }
}

/// Scans a sysfs USB device directory for Super Nova XInput, DS4, Switch Pro boot-probe
/// (`bcdDevice == 0020` only), and generic Xbox 360 VID/PIDs.
#[must_use]
pub fn scan_usb_presence_at(usb_sysfs: &Path) -> UsbPresence {
    let mut found = UsbPresence::default();
    let Ok(entries) = fs::read_dir(usb_sysfs) else {
        return found;
    };
    for entry in entries.flatten() {
        let p = entry.path();
        let Ok(vid_raw) = fs::read_to_string(p.join("idVendor")) else {
            continue;
        };
        let Ok(pid_raw) = fs::read_to_string(p.join("idProduct")) else {
            continue;
        };
        let Ok(vid) = u16::from_str_radix(vid_raw.trim(), 16) else {
            continue;
        };
        let Ok(pid) = u16::from_str_radix(pid_raw.trim(), 16) else {
            continue;
        };
        if vid == VENDOR_ID && pid == PID_WIRED {
            found.has_wired = true;
        } else if vid == VENDOR_ID && pid == PID_DONGLE {
            found.has_dongle = true;
        } else {
            let bcd = fs::read_to_string(p.join("bcdDevice")).ok();
            match classify_foreign_usb(vid, pid, bcd.as_deref()) {
                Some(ForeignPersonality::Ds4Compat) => found.has_ds4 = true,
                Some(ForeignPersonality::SwitchProBootProbe) => found.has_switch = true,
                Some(ForeignPersonality::GenericX360Compat) => found.has_x360_generic = true,
                None => {}
            }
        }
    }
    found
}

/// Builds the canonical `(mode_hint, message)` pair when a foreign personality is detected
/// without assuming live kernel state.
#[must_use]
pub fn format_wrong_mode_hint(presence: UsbPresence) -> Option<(String, String)> {
    format_wrong_mode_hint_with_context(presence, &UsbcEnv::unknown(), None)
}

/// Builds the canonical `(mode_hint, message)` pair conditioned on `UsbcEnv`.
#[must_use]
pub fn format_wrong_mode_hint_with_env(
    presence: UsbPresence,
    env: &UsbcEnv,
) -> Option<(String, String)> {
    format_wrong_mode_hint_with_context(presence, env, None)
}

/// Builds the canonical, conditional `(mode_hint, message)` pair using `UsbcEnv` and an
/// optional matched `fleet.json` alias.
#[must_use]
pub fn format_wrong_mode_hint_with_context(
    presence: UsbPresence,
    env: &UsbcEnv,
    matched_alias: Option<&str>,
) -> Option<(String, String)> {
    if presence.has_supernova()
        || (!presence.has_ds4 && !presence.has_switch && !presence.has_x360_generic)
    {
        return None;
    }

    let mut labels = Vec::with_capacity(3);
    if presence.has_ds4 {
        labels.push(format!("DS4 ({DS4_VID:04x}:{DS4_PID:04x})"));
    }
    if presence.has_switch {
        labels.push(format!(
            "Switch Pro ({SWITCH_PRO_VID:04x}:{SWITCH_PRO_PID:04x}, bcdDevice=0020)"
        ));
    }
    if presence.has_x360_generic {
        labels.push(format!(
            "Generic Xbox 360 ({X360_GENERIC_VID:04x}:{X360_GENERIC_PID:04x})"
        ));
    }
    let mode_hint = labels.join(" / ");

    let mut parts = Vec::with_capacity(3);
    if presence.has_x360_generic {
        let prefix = matched_alias.map_or_else(
            || {
                "If this is your GameSir Super Nova in generic Xbox 360 mode (045e:028e):"
                    .to_owned()
            },
            |alias| {
                format!("Registered controller '{alias}' is in generic Xbox 360 mode (045e:028e):")
            },
        );
        parts.push(format_x360_recovery_hint(&prefix));
    }
    if presence.has_ds4 {
        let prefix = matched_alias.map_or_else(
            || "If this is your GameSir Super Nova in DS4 mode (054c:09cc):".to_owned(),
            |alias| format!("Registered controller '{alias}' is in DS4 mode (054c:09cc):"),
        );
        parts.push(format_ds4_recovery_hint(
            &prefix,
            env.quirk_057e_2009_i == Some(true),
            "Run `supernova-ctl doctor usb` (or see README.md)",
        ));
    }
    if presence.has_switch {
        let lock_reason = switch_pro_lock_summary(env.hid_nintendo);
        parts.push(format!(
            "Detected Switch Pro boot-probe ({SWITCH_PRO_VID:04x}:{SWITCH_PRO_PID:04x}, bcdDevice=0020): {lock_reason}. Run `supernova-ctl doctor usb` or see README.md."
        ));
    }

    Some((mode_hint, parts.join(" ")))
}

fn probe_hidraw_access_nofollow(path: &Path) -> HidrawAccess {
    match OpenOptions::new()
        .read(true)
        .write(true)
        .custom_flags(libc::O_NOFOLLOW | libc::O_CLOEXEC)
        .open(path)
    {
        Ok(_) => HidrawAccess::Ready,
        Err(err) => classify_hidraw_open_error(&err),
    }
}

/// Diagnoses GameSir Super Nova device presence and permissions using live `/sys` + `/dev`.
#[must_use]
pub fn diagnose_device_access() -> DeviceAccessDiagnosis {
    let env = probe_usbc_env();
    diagnose_device_access_probe_with_env(
        Path::new(SYS_HIDRAW),
        Path::new(SYS_USB_DEVICES),
        Path::new(DEV_ROOT),
        &env,
        probe_hidraw_access_nofollow,
    )
}

/// Diagnoses device presence and permissions against explicit sysfs/dev roots.
#[must_use]
pub fn diagnose_device_access_at(
    hidraw_sysfs: &Path,
    usb_sysfs: &Path,
    dev_root: &Path,
) -> DeviceAccessDiagnosis {
    diagnose_device_access_probe(
        hidraw_sysfs,
        usb_sysfs,
        dev_root,
        probe_hidraw_access_nofollow,
    )
}

/// Diagnoses device access using a boolean RW check (treats `false` as `PermissionDenied`).
#[must_use]
pub fn diagnose_device_access_with(
    hidraw_sysfs: &Path,
    usb_sysfs: &Path,
    dev_root: &Path,
    can_rw: impl Fn(&Path) -> bool,
) -> DeviceAccessDiagnosis {
    diagnose_device_access_probe(hidraw_sysfs, usb_sysfs, dev_root, |p| {
        if can_rw(p) {
            HidrawAccess::Ready
        } else {
            HidrawAccess::PermissionDenied
        }
    })
}

/// Diagnoses device access using an injectable tri-state probe (`Ready` / `PermissionDenied` / `Missing`).
#[must_use]
pub fn diagnose_device_access_probe(
    hidraw_sysfs: &Path,
    usb_sysfs: &Path,
    dev_root: &Path,
    probe: impl Fn(&Path) -> HidrawAccess,
) -> DeviceAccessDiagnosis {
    diagnose_device_access_probe_with_env(
        hidraw_sysfs,
        usb_sysfs,
        dev_root,
        &UsbcEnv::unknown(),
        probe,
    )
}

/// Diagnoses device access using an injectable tri-state probe and explicit `UsbcEnv`.
#[must_use]
pub fn diagnose_device_access_probe_with_env(
    hidraw_sysfs: &Path,
    usb_sysfs: &Path,
    dev_root: &Path,
    env: &UsbcEnv,
    probe: impl Fn(&Path) -> HidrawAccess,
) -> DeviceAccessDiagnosis {
    let mut ready_paths = Vec::new();
    let mut denied_paths = Vec::new();
    let mut unavailable_paths = Vec::new();

    if let Ok(entries) = fs::read_dir(hidraw_sysfs) {
        for entry in entries.flatten() {
            let sys_path = entry.path();
            let Some(name) = sys_path.file_name().and_then(|n| n.to_str()) else {
                continue;
            };
            let Ok(device_link) = fs::canonicalize(sys_path.join("device")) else {
                continue;
            };
            let Ok(uevent) = fs::read_to_string(device_link.join("uevent")) else {
                continue;
            };
            let Some((vid, pid)) = parse_hid_id(&uevent) else {
                continue;
            };
            let Some(iface_num) = read_usb_interface_num(&device_link) else {
                continue;
            };
            if !is_allowed_usb_interface(vid, pid, iface_num) {
                continue;
            }
            if !probe_hidraw_config_descriptor(&device_link) {
                continue;
            }
            let dev_path = dev_root.join(name);
            match probe(&dev_path) {
                HidrawAccess::Ready => ready_paths.push(dev_path),
                HidrawAccess::PermissionDenied => denied_paths.push(dev_path),
                HidrawAccess::Missing => {}
                HidrawAccess::Unavailable => unavailable_paths.push(dev_path),
            }
        }
    }

    ready_paths.sort();
    denied_paths.sort();
    unavailable_paths.sort();

    let presence = scan_usb_presence_at(usb_sysfs);
    let has_supernova_usb = presence.has_supernova();

    if !ready_paths.is_empty() {
        return DeviceAccessDiagnosis {
            state: DeviceAccessState::Ready {
                hidraw_paths: ready_paths,
            },
            hint: String::new(),
        };
    }

    if !denied_paths.is_empty() {
        let message = format!(
            "udev rule needed: no read/write access to {} for GameSir Super Nova ({VENDOR_ID:04x}:{PID_WIRED:04x}/{PID_DONGLE:04x})",
            denied_paths
                .iter()
                .map(|p| p.display().to_string())
                .collect::<Vec<_>>()
                .join(", ")
        );
        return DeviceAccessDiagnosis {
            state: DeviceAccessState::PermissionDenied {
                hidraw_paths: denied_paths,
                message: message.clone(),
            },
            hint: format!("{message}. Install udev/70-gamesir-supernova.rules and reload udevadm."),
        };
    }

    if !unavailable_paths.is_empty() {
        return DeviceAccessDiagnosis {
            state: DeviceAccessState::NotFound,
            hint: format!(
                "Matching Super Nova hidraw node(s) ({}) could not be opened (busy, symlink, or I/O error).",
                unavailable_paths
                    .iter()
                    .map(|p| p.display().to_string())
                    .collect::<Vec<_>>()
                    .join(", ")
            ),
        };
    }

    if let Some((mode_hint, message)) = format_wrong_mode_hint_with_env(presence, env) {
        return DeviceAccessDiagnosis {
            state: DeviceAccessState::WrongModeHint {
                mode_hint,
                message: message.clone(),
            },
            hint: message,
        };
    }

    if has_supernova_usb {
        return DeviceAccessDiagnosis {
            state: DeviceAccessState::NotFound,
            hint: "Super Nova USB device detected, but no matching 0xFFA0 if=1 hidraw node is accessible (udev rule needed or driver still binding).".to_owned(),
        };
    }

    DeviceAccessDiagnosis {
        state: DeviceAccessState::NotFound,
        hint: String::new(),
    }
}

fn is_safe_basename(name: &str) -> bool {
    !name.is_empty()
        && name != "."
        && name != ".."
        && !name.contains('/')
        && !name.contains('\\')
        && name
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || b == b'-' || b == b'_' || b == b'.')
}

fn is_safe_executable(path: &Path) -> bool {
    if !path.is_absolute() {
        return false;
    }
    let Ok(meta) = fs::symlink_metadata(path) else {
        return false;
    };
    let uid = meta.uid();
    let euid = current_euid();
    !meta.file_type().is_symlink()
        && meta.is_file()
        && (meta.mode() & 0o002) == 0
        && (meta.mode() & 0o111) != 0
        && (uid == 0 || uid == euid)
}

/// Resolves a sibling binary next to `current_exe()` without shell or `$PATH` lookup.
/// Falls back strictly to `/usr/bin/<name>` when valid (regular, non-symlink,
/// non-world-writable, executable, owned by root or current euid).
#[must_use]
pub fn resolve_sibling_binary(name: &str) -> Option<PathBuf> {
    if !is_safe_basename(name) {
        return None;
    }
    let exe = std::env::current_exe().ok()?;
    let fallback = if name == "supernova-gui" {
        PathBuf::from(FALLBACK_GUI_BINARY)
    } else {
        PathBuf::from("/usr/bin").join(name)
    };
    resolve_sibling_binary_at(&exe, name, &fallback)
}

/// Testable helper resolving `name` relative to `current_exe` or `fallback`.
#[must_use]
pub fn resolve_sibling_binary_at(
    current_exe: &Path,
    name: &str,
    fallback: &Path,
) -> Option<PathBuf> {
    if !is_safe_basename(name) {
        return None;
    }
    if let Some(dir) = current_exe.parent() {
        let candidate = dir.join(name);
        if is_safe_executable(&candidate) {
            return Some(candidate);
        }
    }
    if is_safe_executable(fallback) {
        return Some(fallback.to_path_buf());
    }
    None
}

fn build_detached_command(bin: &Path, args: &[&str]) -> Command {
    let mut cmd = Command::new(bin);
    cmd.args(args)
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .env_remove("LD_PRELOAD")
        .process_group(0);
    cmd
}

/// Safely spawns a sibling executable next to `current_exe()` (falling back to `/usr/bin/<name>`)
/// in its own process group with null stdio, stripped `LD_PRELOAD`, and a detached child reaper
/// thread (`Delta-4`). Never invokes a shell or searches `$PATH`.
pub fn spawn_sibling_detached(name: &str) -> Result<(), CoreError> {
    spawn_sibling_detached_args(name, &[])
}

/// Safely spawns a sibling executable with explicit CLI arguments (no shell, no `$PATH`).
pub fn spawn_sibling_detached_args(name: &str, args: &[&str]) -> Result<(), CoreError> {
    let bin = resolve_sibling_binary(name).ok_or_else(|| CoreError::Io {
        context: format!("could not locate a safe '{name}' executable"),
        source: io::Error::new(ErrorKind::NotFound, "sibling binary not found"),
    })?;
    spawn_executable_detached(&bin, args)
}

fn spawn_executable_detached(bin: &Path, args: &[&str]) -> Result<(), CoreError> {
    let mut child = build_detached_command(bin, args)
        .spawn()
        .map_err(|source| CoreError::Io {
            context: format!("failed to launch '{}'", bin.display()),
            source,
        })?;

    // Detached reaper guarantees the spawned sibling never lingers as a zombie (`Delta-4`).
    let _ = thread::Builder::new()
        .name("sibling-reaper".to_owned())
        .spawn(move || {
            let _ = child.wait();
        });

    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs::Permissions;
    use std::os::unix::fs::PermissionsExt;
    use std::os::unix::net::UnixListener;
    use std::sync::atomic::{AtomicU64, Ordering};

    static TEST_SEQ: AtomicU64 = AtomicU64::new(0);

    fn temp_dir(tag: &str) -> PathBuf {
        let seq = TEST_SEQ.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "supernova-core-ipc-{tag}-{}-{seq}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).expect("create temp dir");
        fs::set_permissions(&dir, Permissions::from_mode(0o700)).expect("chmod 0700");
        dir
    }

    #[test]
    fn check_posix_rc_maps_negative_zero_positive() {
        assert!(check_posix_rc(-1).is_err());
        assert_eq!(check_posix_rc(0).expect("0 ok"), 0);
        assert_eq!(check_posix_rc(3).expect("3 ok"), 3);
    }

    #[test]
    fn validate_runtime_dir_enforces_abs_0700_non_symlink() {
        let dir = temp_dir("rtdir");
        assert_eq!(validate_runtime_dir(&dir).expect("valid dir"), dir);
        assert!(validate_runtime_dir(Path::new("relative/dir")).is_err());

        let file = dir.join("not-a-dir");
        fs::write(&file, b"x").expect("write");
        assert!(validate_runtime_dir(&file).is_err());

        let link = dir.join("symlink");
        std::os::unix::fs::symlink(&dir, &link).expect("symlink");
        assert!(validate_runtime_dir(&link).is_err());

        let loose = dir.join("loose");
        fs::create_dir(&loose).expect("mkdir");
        fs::set_permissions(&loose, Permissions::from_mode(0o750)).expect("chmod 0750");
        assert!(validate_runtime_dir(&loose).is_err());

        assert_eq!(
            gui_socket_path_in_dir(&dir).expect("sock"),
            dir.join(GUI_SOCKET_NAME)
        );
        assert_eq!(
            tray_lock_path_in_dir(&dir).expect("tray lock"),
            dir.join(TRAY_LOCK_NAME)
        );
        assert_eq!(
            hidraw_lock_path_for_in_dir(&dir, "hidraw0").expect("per-device lock"),
            dir.join("supernova-hidraw-hidraw0.lock")
        );

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn hid_lock_contention_timeout_and_release() {
        let dir = temp_dir("flock");
        let lock_path = dir.join("supernova-hidraw-hidraw0.lock");

        let first = HidLock::try_acquire_at(&lock_path).expect("first lock");
        let err_nb = HidLock::try_acquire_at(&lock_path)
            .err()
            .expect("second NB must fail");
        assert!(matches!(err_nb, CoreError::DeviceBusy { waited_ms: 0 }));

        let t0 = Instant::now();
        let err_to = HidLock::acquire_timeout_at(&lock_path, Duration::from_millis(80))
            .err()
            .expect("timeout must fail");
        assert!(matches!(err_to, CoreError::DeviceBusy { .. }));
        assert!(t0.elapsed() >= Duration::from_millis(60));

        // Release in background thread so bounded wait succeeds.
        let lock_path_bg = lock_path.clone();
        let handle = thread::spawn(move || {
            thread::sleep(Duration::from_millis(60));
            drop(first);
        });
        let acquired = HidLock::acquire_timeout_at(&lock_path_bg, Duration::from_millis(500))
            .expect("acquire after drop");
        handle.join().expect("join");
        drop(acquired);

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn ipc_command_and_status_codec_reject_oversized_and_malformed() {
        assert_eq!(parse_ipc_command(CMD_SHOW), Some(IpcCommand::Show));
        assert_eq!(parse_ipc_command(CMD_STATUS), Some(IpcCommand::Status));
        assert_eq!(parse_ipc_command(b"  STATUS\r\n"), Some(IpcCommand::Status));
        assert_eq!(
            parse_ipc_command(b"SHOW PadAlpha\n"),
            Some(IpcCommand::ShowDevice("PadAlpha".to_owned()))
        );
        assert_eq!(
            parse_ipc_command(b"SHOW /dev/hidraw12\r\n"),
            Some(IpcCommand::ShowDevice("/dev/hidraw12".to_owned()))
        );
        assert_eq!(
            parse_ipc_command(b"SHOW 02:aa:bb:cc:dd:01\n"),
            Some(IpcCommand::ShowDevice("02:aa:bb:cc:dd:01".to_owned()))
        );
        assert_eq!(
            parse_ipc_command(b"SHOW 5566-7788_ab.1\n"),
            Some(IpcCommand::ShowDevice("5566-7788_ab.1".to_owned()))
        );
        // Trailing whitespace with no selector trims to plain SHOW (same boundary as `exact_cmd` below).
        assert_eq!(parse_ipc_command(b"SHOW \n"), Some(IpcCommand::Show));
        assert_eq!(parse_ipc_command(b"SHOW Pad Alpha\n"), None);
        assert_eq!(parse_ipc_command(b"SHOW  PadAlpha\n"), None);
        assert_eq!(parse_ipc_command(b"SHOW ../etc/passwd\n"), None);
        assert_eq!(parse_ipc_command(b"SHOW /dev/hidraw\n"), None);
        assert_eq!(parse_ipc_command(b"SHOW /dev/hidraw12x\n"), None);
        assert_eq!(parse_ipc_command(b"SHOW /dev/hidraw123456789\n"), None);
        assert_eq!(parse_ipc_command(b"SHOW /tmp/hidraw1\n"), None);
        assert_eq!(parse_ipc_command(b"SHOW PadAlpha;SAVE\n"), None);
        assert_eq!(parse_ipc_command(b"SHOW Pad\x00Alpha\n"), None);
        let max_sel = "A".repeat(MAX_DEVICE_SELECTOR_LEN);
        let max_frame = format_show_device_cmd(&max_sel).expect("max selector ok");
        assert_eq!(
            parse_ipc_command(&max_frame),
            Some(IpcCommand::ShowDevice(max_sel))
        );
        let too_long_sel = "A".repeat(MAX_DEVICE_SELECTOR_LEN + 1);
        assert!(validate_device_selector(&too_long_sel).is_err());
        assert!(format_show_device_cmd(&too_long_sel).is_err());
        assert!(validate_device_selector("").is_err());
        assert!(validate_device_selector("bad/path").is_err());
        assert!(validate_device_selector(".").is_err());
        assert!(validate_device_selector("..").is_err());
        assert!(validate_device_selector("/dev/hidraw12345678").is_ok());
        assert_eq!(parse_ipc_command(b""), None);
        assert_eq!(parse_ipc_command(b"SAVE\n"), None);
        assert_eq!(parse_ipc_command(b"SET_RGB 50\n"), None);
        let mut exact_cmd = vec![b' '; MAX_IPC_CMD_BYTES];
        exact_cmd[..4].copy_from_slice(b"SHOW");
        assert_eq!(parse_ipc_command(&exact_cmd), Some(IpcCommand::Show));
        let mut over_cmd = vec![b' '; MAX_IPC_CMD_BYTES + 1];
        over_cmd[..4].copy_from_slice(b"SHOW");
        assert_eq!(parse_ipc_command(&over_cmd), None);
        let mut over_cmd_2 = vec![b' '; MAX_IPC_CMD_BYTES + 2];
        over_cmd_2[..4].copy_from_slice(b"SHOW");
        assert_eq!(parse_ipc_command(&over_cmd_2), None);
        assert_eq!(parse_ipc_command(&[b'A'; MAX_IPC_CMD_BYTES]), None);
        assert_eq!(parse_ipc_command(&[b'A'; MAX_IPC_CMD_BYTES + 1]), None);

        let snap = StatusSnapshot {
            connected: true,
            demo: false,
            busy: false,
            connection: Some(ConnectionKind::Dongle24Ghz),
            battery_percent: Some(72),
            charging: false,
            pad_fw: Some("V1.2.4".to_owned()),
            dongle_fw: Some("0250917A".to_owned()),
            layout: Some(DpadLayout::AbxyXbox),
            brightness: Some(80),
            vibration_level: Some(75),
            dirty_ram: true,
            last_saved_epoch_ms: 12000,
            updated_at_epoch_ms: 12345,
            ..StatusSnapshot::default()
        };
        let encoded = encode_status_reply(&snap).expect("encode");
        assert!(encoded.ends_with(b"\n"));
        assert!(encoded.len() <= MAX_STATUS_BYTES);
        assert_eq!(decode_status_reply(&encoded).expect("decode"), snap);

        let mut padded_ok = encoded.clone();
        padded_ok.resize(MAX_STATUS_BYTES, b' ');
        assert_eq!(
            decode_status_reply(&padded_ok).expect("exact 4KiB ok"),
            snap
        );
        let mut padded_over = encoded.clone();
        padded_over.resize(MAX_STATUS_BYTES + 2, b' ');
        assert!(decode_status_reply(&padded_over).is_err());

        let mut exact_snap = snap.clone();
        let base_len = encode_status_reply(&exact_snap).expect("base").len();
        exact_snap.pad_fw = Some("x".repeat(
            exact_snap.pad_fw.as_deref().unwrap_or("").len() + (MAX_STATUS_BYTES - base_len),
        ));
        assert_eq!(
            encode_status_reply(&exact_snap).expect("exact 4KiB").len(),
            MAX_STATUS_BYTES
        );
        let mut plus_one = exact_snap;
        if let Some(s) = plus_one.pad_fw.as_mut() {
            s.push('x');
        }
        assert!(encode_status_reply(&plus_one).is_err());

        let mut big = snap;
        big.pad_fw = Some("x".repeat(MAX_STATUS_BYTES));
        assert!(encode_status_reply(&big).is_err());

        assert!(decode_status_reply(b"").is_err());
        assert!(decode_status_reply(REPLY_ERR).is_err());
        assert!(decode_status_reply(b"{broken").is_err());
        assert!(decode_status_reply(&[b' '; MAX_STATUS_BYTES + 1]).is_err());

        // Backwards compatibility: legacy STATUS JSON without vibration_level / last_saved_epoch_ms.
        let legacy = br#"{"connected":true,"demo":false,"busy":false,"connection":"Dongle24Ghz","battery_percent":50,"charging":false,"pad_fw":"V1.2.4","dongle_fw":null,"layout":"AbxyXbox","brightness":80,"dirty_ram":false,"updated_at_epoch_ms":1}"#;
        let legacy_snap = decode_status_reply(legacy).expect("legacy status decode");
        assert_eq!(legacy_snap.vibration_level, None);
        assert_eq!(legacy_snap.last_saved_epoch_ms, 0);

        let mut cur = io::Cursor::new(vec![b'z'; 10]);
        assert!(read_bounded_frame(&mut cur, 9).is_err());
        let mut cur_ok = io::Cursor::new(vec![b'z'; 9]);
        assert_eq!(read_bounded_frame(&mut cur_ok, 9).expect("ok").len(), 9);
    }

    #[test]
    fn socket_show_status_and_oversized_reply_rejection() {
        let dir = temp_dir("sock");
        let sock = dir.join(GUI_SOCKET_NAME);
        let listener = UnixListener::bind(&sock).expect("bind");
        fs::set_permissions(&sock, Permissions::from_mode(0o600)).expect("chmod 0600");

        let expected = StatusSnapshot {
            connected: true,
            battery_percent: Some(55),
            layout: Some(DpadLayout::BayxSwitch),
            ..StatusSnapshot::default()
        };
        let expected_bg = expected.clone();

        let srv = thread::spawn(move || {
            for idx in 0..4 {
                let (mut stream, _) = listener.accept().expect("accept");
                let frame = read_bounded_frame(&mut stream, MAX_IPC_CMD_BYTES).expect("read");
                match (idx, parse_ipc_command(&frame)) {
                    (0, Some(IpcCommand::Show)) => stream.write_all(REPLY_OK).expect("write ok"),
                    (1, Some(IpcCommand::ShowDevice(sel))) if sel == "PadBeta" => {
                        stream.write_all(REPLY_OK).expect("write ok device")
                    }
                    (2, Some(IpcCommand::Status)) => {
                        let out = encode_status_reply(&expected_bg).expect("enc");
                        stream.write_all(&out).expect("write status");
                    }
                    (3, Some(IpcCommand::Status)) => {
                        let oversized = vec![b'{'; MAX_STATUS_BYTES + 16];
                        stream.write_all(&oversized).expect("write oversized");
                    }
                    other => panic!("unexpected request: {other:?}"),
                }
            }
        });

        send_show_with_retry(&sock, Duration::from_millis(200)).expect("show");
        send_show_device_with_retry(&sock, Some("PadBeta"), Duration::from_millis(200))
            .expect("show device");
        assert!(
            send_show_device_with_retry(&sock, Some("../bad"), Duration::from_millis(200)).is_err()
        );
        assert_eq!(query_status(&sock).expect("status"), expected);
        assert!(query_status(&sock).is_err(), "oversized reply must fail");
        srv.join().expect("srv join");

        // Regular file pretending to be socket must fail closed.
        let fake = dir.join("fake.sock");
        fs::write(&fake, b"").expect("write fake");
        assert!(send_show(&fake).is_err());

        let _ = fs::remove_dir_all(&dir);
    }

    fn write_hidraw_fixture(hidraw_sysfs: &Path, name: &str, vid: u16, pid: u16, iface: u8) {
        let usb_dev = hidraw_sysfs
            .parent()
            .expect("parent")
            .join(format!("usb-{name}/1-1:1.{iface}"));
        let hid_dev = usb_dev.join("0003:hid");
        fs::create_dir_all(&hid_dev).expect("mkdir hid_dev");
        fs::write(usb_dev.join("bInterfaceNumber"), format!("{iface:02x}\n")).expect("iface");
        fs::write(
            hid_dev.join("uevent"),
            format!("DRIVER=hid-generic\nHID_ID=0003:{vid:08X}:{pid:08X}\n"),
        )
        .expect("uevent");
        fs::write(
            hid_dev.join("report_descriptor"),
            [
                0x06,
                0xA0,
                0xFF,
                0x85,
                crate::safety::REPORT_ID_IN,
                0x85,
                crate::safety::REPORT_ID_OUT,
            ],
        )
        .expect("report_descriptor");
        let entry = hidraw_sysfs.join(name);
        fs::create_dir_all(&entry).expect("mkdir entry");
        std::os::unix::fs::symlink(&hid_dev, entry.join("device")).expect("symlink device");
    }

    #[test]
    fn diagnose_device_access_handles_ready_udev_denied_and_wrong_mode() {
        let dir = temp_dir("diag");
        let hid_sys = dir.join("hidraw");
        let usb_sys = dir.join("usb");
        let dev_root = dir.join("dev");
        fs::create_dir_all(&hid_sys).expect("mkdir hid");
        fs::create_dir_all(&usb_sys).expect("mkdir usb");
        fs::create_dir_all(&dev_root).expect("mkdir dev");

        // Empty sysfs -> NotFound.
        let d_none = diagnose_device_access_with(&hid_sys, &usb_sys, &dev_root, |_| false);
        assert_eq!(d_none.state, DeviceAccessState::NotFound);
        assert!(d_none.hint.is_empty());

        // DS4 present without Super Nova -> WrongModeHint (conditional, points to doctor usb when quirk unknown/missing).
        let ds4 = usb_sys.join("1-2");
        fs::create_dir_all(&ds4).expect("mkdir ds4");
        fs::write(ds4.join("idVendor"), "054c\n").expect("vid");
        fs::write(ds4.join("idProduct"), "09cc\n").expect("pid");
        let d_ds4 = diagnose_device_access_with(&hid_sys, &usb_sys, &dev_root, |_| false);
        assert!(matches!(
            d_ds4.state,
            DeviceAccessState::WrongModeHint { .. }
        ));
        assert!(d_ds4.hint.contains("If this is your GameSir Super Nova"));
        assert!(d_ds4.hint.contains("usbcore.quirks=057e:2009:i"));
        assert!(d_ds4.hint.contains("supernova-ctl doctor usb"));
        assert!(!d_ds4.hint.contains("Switch Pro"));

        // Switch Pro genuine revision (0200) must be IGNORED!
        fs::write(ds4.join("idVendor"), "057e\n").expect("vid");
        fs::write(ds4.join("idProduct"), "2009\n").expect("pid");
        fs::write(ds4.join("bcdDevice"), "0200\n").expect("bcd");
        let d_real_sw = diagnose_device_access_with(&hid_sys, &usb_sys, &dev_root, |_| false);
        assert_eq!(d_real_sw.state, DeviceAccessState::NotFound);

        // Switch Pro boot-probe (0020) without Super Nova -> WrongModeHint.
        fs::write(ds4.join("bcdDevice"), "0020\n").expect("bcd");
        let d_sw = diagnose_device_access_with(&hid_sys, &usb_sys, &dev_root, |_| false);
        assert!(matches!(
            d_sw.state,
            DeviceAccessState::WrongModeHint { .. }
        ));
        assert!(d_sw.hint.contains("Switch Pro boot-probe"));
        assert!(d_sw.hint.contains("bcdDevice=0020"));
        assert!(!d_sw.hint.contains("DS4"));

        // Super Nova hidraw present, RW denied -> PermissionDenied ("udev rule needed").
        write_hidraw_fixture(&hid_sys, "hidraw7", VENDOR_ID, PID_DONGLE, 1);
        let d_denied = diagnose_device_access_with(&hid_sys, &usb_sys, &dev_root, |_| false);
        assert!(matches!(
            d_denied.state,
            DeviceAccessState::PermissionDenied { .. }
        ));
        assert!(d_denied.hint.contains("udev rule needed"));

        // Same fixture, RW granted -> Ready (overrides Switch Pro wrong-mode hint!).
        let d_ready = diagnose_device_access_with(&hid_sys, &usb_sys, &dev_root, |_| true);
        assert_eq!(
            d_ready.state,
            DeviceAccessState::Ready {
                hidraw_paths: vec![dev_root.join("hidraw7")],
            }
        );
        assert!(d_ready.hint.is_empty());

        // Hotplug vanish (ENOENT / ENODEV / ENXIO) must NOT be misreported as udev denial.
        assert_eq!(
            classify_hidraw_open_error(&io::Error::new(ErrorKind::NotFound, "gone")),
            HidrawAccess::Missing
        );
        assert_eq!(
            classify_hidraw_open_error(&io::Error::from_raw_os_error(libc::ENODEV)),
            HidrawAccess::Missing
        );
        assert_eq!(
            classify_hidraw_open_error(&io::Error::from_raw_os_error(libc::ENXIO)),
            HidrawAccess::Missing
        );
        assert_eq!(
            classify_hidraw_open_error(&io::Error::new(ErrorKind::PermissionDenied, "denied")),
            HidrawAccess::PermissionDenied
        );
        assert_eq!(
            classify_hidraw_open_error(&io::Error::from_raw_os_error(libc::EPERM)),
            HidrawAccess::PermissionDenied
        );
        assert_eq!(
            classify_hidraw_open_error(&io::Error::from_raw_os_error(libc::ELOOP)),
            HidrawAccess::Unavailable
        );
        assert_eq!(
            classify_hidraw_open_error(&io::Error::from_raw_os_error(libc::EBUSY)),
            HidrawAccess::Unavailable
        );
        assert!(is_disconnect_error(&CoreError::DeviceNotFound));
        for raw in [libc::ENODEV, libc::ENXIO, libc::EIO, libc::ESHUTDOWN] {
            assert!(is_disconnect_error(&CoreError::Io {
                context: "write".to_owned(),
                source: io::Error::from_raw_os_error(raw),
            }));
        }
        assert!(is_disconnect_error(&CoreError::Io {
            context: "write".to_owned(),
            source: io::Error::from(ErrorKind::BrokenPipe),
        }));
        assert!(is_disconnect_error(&CoreError::Io {
            context: "read".to_owned(),
            source: io::Error::from(ErrorKind::UnexpectedEof),
        }));
        assert!(!is_disconnect_error(&CoreError::DeviceBusy {
            waited_ms: 0
        }));
        assert!(!is_disconnect_error(&CoreError::Io {
            context: "open".to_owned(),
            source: io::Error::from(ErrorKind::PermissionDenied),
        }));
        let d_unavail = diagnose_device_access_probe(&hid_sys, &usb_sys, &dev_root, |_| {
            HidrawAccess::Unavailable
        });
        assert_eq!(d_unavail.state, DeviceAccessState::NotFound);
        assert!(d_unavail.hint.contains("could not be opened"));
        assert!(!d_unavail.hint.contains("udev rule needed"));
        let d_vanished =
            diagnose_device_access_probe(&hid_sys, &usb_sys, &dev_root, |_| HidrawAccess::Missing);
        assert!(
            matches!(d_vanished.state, DeviceAccessState::WrongModeHint { .. }),
            "vanished node must not emit PermissionDenied, got {:?}",
            d_vanished.state
        );
        assert!(!d_vanished.hint.contains("udev rule needed"));

        // Unreadable / missing report_descriptor must fail closed (NotFound), matching probe_hidraw_sysfs.
        let hid_no_desc = dir.join("hid_no_desc");
        let usb_empty = dir.join("usb_empty");
        fs::create_dir_all(&hid_no_desc).expect("mkdir hid_no_desc");
        fs::create_dir_all(&usb_empty).expect("mkdir usb_empty");
        write_hidraw_fixture(&hid_no_desc, "hidraw9", VENDOR_ID, PID_DONGLE, 1);
        let missing_desc = fs::canonicalize(hid_no_desc.join("hidraw9/device"))
            .expect("canon")
            .join("report_descriptor");
        fs::remove_file(&missing_desc).expect("remove descriptor");
        let d_no_desc = diagnose_device_access_probe(&hid_no_desc, &usb_empty, &dev_root, |_| {
            HidrawAccess::Ready
        });
        assert_eq!(d_no_desc.state, DeviceAccessState::NotFound);

        // Direct unit test for scan_usb_presence_at and format_wrong_mode_hint (including decoys, bcdDevice, and all alt modes).
        let usb_mix = dir.join("usb_mix");
        fs::create_dir_all(&usb_mix).expect("mkdir usb_mix");
        for (name, vid, pid, bcd) in [
            ("wired", "3537", "100e", None),
            ("dongle", "3537", "103e", None),
            ("ds4", "054c", "09cc", None),
            ("switch", "057e", "2009", Some("0020")),
            ("x360", "045e", "028e", None),
            ("decoy_vid", "1234", "100e", None),
            ("decoy_pid", "3537", "9999", None),
        ] {
            let p = usb_mix.join(name);
            fs::create_dir_all(&p).expect("mkdir dev");
            fs::write(p.join("idVendor"), format!("{vid}\n")).expect("vid");
            fs::write(p.join("idProduct"), format!("{pid}\n")).expect("pid");
            if let Some(b) = bcd {
                fs::write(p.join("bcdDevice"), format!("{b}\n")).expect("bcd");
            }
        }
        let mixed = scan_usb_presence_at(&usb_mix);
        assert_eq!(
            mixed,
            UsbPresence {
                has_wired: true,
                has_dongle: true,
                has_ds4: true,
                has_switch: true,
                has_x360_generic: true,
            }
        );
        assert_eq!(format_wrong_mode_hint(mixed), None);

        // Decoys and genuine Nintendo Switch Pro (0200/0210/missing bcdDevice) must match nothing.
        let usb_decoy = dir.join("usb_decoy");
        fs::create_dir_all(&usb_decoy).expect("mkdir usb_decoy");
        for (name, vid, pid, bcd) in [
            ("bad_vid_wired", "1234", "100e", None),
            ("bad_pid_sn", "3537", "9999", None),
            ("bad_vid_ds4", "1234", "09cc", None),
            ("bad_pid_ds4", "054c", "9999", None),
            ("bad_vid_sw", "1234", "2009", Some("0020")),
            ("bad_pid_sw", "057e", "9999", Some("0020")),
            ("real_sw_0200", "057e", "2009", Some("0200")),
            ("real_sw_0210", "057e", "2009", Some("0210")),
            ("sw_no_bcd", "057e", "2009", None),
            ("bad_vid_x360", "1234", "028e", None),
        ] {
            let p = usb_decoy.join(name);
            fs::create_dir_all(&p).expect("mkdir decoy");
            fs::write(p.join("idVendor"), format!("{vid}\n")).expect("vid");
            fs::write(p.join("idProduct"), format!("{pid}\n")).expect("pid");
            if let Some(b) = bcd {
                fs::write(p.join("bcdDevice"), format!("{b}\n")).expect("bcd");
            }
        }
        assert_eq!(scan_usb_presence_at(&usb_decoy), UsbPresence::default());

        // Single-device checks ensure wired and dongle flags are distinct.
        let usb_one = dir.join("usb_one");
        let p_one = usb_one.join("dev");
        fs::create_dir_all(&p_one).expect("mkdir one");
        fs::write(p_one.join("idVendor"), "3537\n").expect("vid");
        fs::write(p_one.join("idProduct"), "100e\n").expect("pid");
        let only_wired = scan_usb_presence_at(&usb_one);
        assert!(only_wired.has_wired && !only_wired.has_dongle);
        assert!(!only_wired.has_ds4 && !only_wired.has_switch && !only_wired.has_x360_generic);
        fs::write(p_one.join("idProduct"), "103e\n").expect("pid");
        let only_dongle = scan_usb_presence_at(&usb_one);
        assert!(!only_dongle.has_wired && only_dongle.has_dongle);
        assert!(!only_dongle.has_ds4 && !only_dongle.has_switch && !only_dongle.has_x360_generic);

        let both_alt = UsbPresence {
            has_wired: false,
            has_dongle: false,
            has_ds4: true,
            has_switch: true,
            has_x360_generic: false,
        };
        let (mode_both, msg_both) = format_wrong_mode_hint(both_alt).expect("both alt hint");
        assert_eq!(
            mode_both,
            "DS4 (054c:09cc) / Switch Pro (057e:2009, bcdDevice=0020)"
        );
        assert!(msg_both.contains("usbcore.quirks=057e:2009:i"));
        assert!(msg_both.contains("supernova-ctl doctor usb"));
        assert!(msg_both.contains("3537:103e"));

        let ds4_only = UsbPresence {
            has_ds4: true,
            ..UsbPresence::default()
        };
        let env_quirk_ok = UsbcEnv {
            quirk_057e_2009_i: Some(true),
            hid_nintendo: crate::usb_env::ModuleState::Loaded,
            kernel_release: Some("7.0.0".to_owned()),
        };
        let (mode_ds4, msg_ds4_q) =
            format_wrong_mode_hint_with_context(ds4_only, &env_quirk_ok, Some("Alpha"))
                .expect("ds4 hint with quirk");
        assert_eq!(mode_ds4, "DS4 (054c:09cc)");
        assert!(msg_ds4_q.contains("Registered controller 'Alpha'"));
        assert!(msg_ds4_q.contains("View (-) + Menu (+)"));
        assert!(msg_ds4_q.contains("2–3 s"));

        let (_, msg_ds4_no_q) =
            format_wrong_mode_hint_with_env(ds4_only, &UsbcEnv::unknown()).expect("ds4 no quirk");
        assert!(msg_ds4_no_q.contains("If this is your GameSir Super Nova"));
        assert!(msg_ds4_no_q.contains("usbcore.quirks=057e:2009:i"));
        assert!(!msg_ds4_no_q.contains("View (-) + Menu (+)"));

        let switch_only = UsbPresence {
            has_switch: true,
            ..UsbPresence::default()
        };
        for (st, needle) in [
            (
                crate::usb_env::ModuleState::Loaded,
                "hid_nintendo is loaded",
            ),
            (
                crate::usb_env::ModuleState::Builtin,
                "built into the kernel",
            ),
            (crate::usb_env::ModuleState::NotLoaded, "Steam Input"),
            (
                crate::usb_env::ModuleState::Unknown,
                "hid_nintendo or userspace",
            ),
        ] {
            let env = UsbcEnv {
                quirk_057e_2009_i: Some(true),
                hid_nintendo: st,
                kernel_release: None,
            };
            let (mode_sw, msg_sw) =
                format_wrong_mode_hint_with_env(switch_only, &env).expect("switch hint");
            assert_eq!(mode_sw, "Switch Pro (057e:2009, bcdDevice=0020)");
            assert!(msg_sw.contains(needle), "missing {needle:?} in {msg_sw}");
        }

        let x360_only = UsbPresence {
            has_x360_generic: true,
            ..UsbPresence::default()
        };
        let (mode_x, msg_x) = format_wrong_mode_hint(x360_only).expect("x360 hint");
        assert_eq!(mode_x, "Generic Xbox 360 (045e:028e)");
        assert!(msg_x.contains("If this is your GameSir Super Nova"));
        assert!(msg_x.contains("M + Home (3 s)"));
        let (_, msg_x_matched) =
            format_wrong_mode_hint_with_context(x360_only, &UsbcEnv::unknown(), Some("Beta"))
                .expect("x360 matched");
        assert!(msg_x_matched.contains("Registered controller 'Beta'"));
        assert!(msg_x_matched.contains("M + Home (3 s)"));

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn resolve_sibling_binary_validates_regular_non_world_writable_and_fallback() {
        let dir = temp_dir("bin");
        let fake_exe = dir.join("supernova-tray");
        let sibling = dir.join("supernova-gui");
        let fallback = dir.join("fallback-gui");
        fs::write(&fallback, b"#!/bin/sh\n").expect("write fallback");
        fs::set_permissions(&fallback, Permissions::from_mode(0o755)).expect("chmod fb");

        assert!(is_safe_basename("supernova-gui"));
        assert!(is_safe_basename("my_app.1"));
        assert!(!is_safe_basename(""));
        assert!(!is_safe_basename("."));
        assert!(!is_safe_basename(".."));
        assert!(!is_safe_basename("a/b"));
        assert!(!is_safe_basename("a\\b"));
        assert!(!is_safe_basename("foo$bar"));
        assert!(!is_safe_executable(Path::new("relative-bin")));
        assert!(!is_safe_executable(&dir));

        // Non-executable regular sibling rejected -> falls back.
        let non_exec = dir.join("non-exec-gui");
        fs::write(&non_exec, b"data").expect("write non-exec");
        fs::set_permissions(&non_exec, Permissions::from_mode(0o644)).expect("chmod 644");
        assert_eq!(
            resolve_sibling_binary_at(&fake_exe, "non-exec-gui", &fallback),
            Some(fallback.clone())
        );

        // No sibling -> fixed fallback.
        assert_eq!(
            resolve_sibling_binary_at(&fake_exe, "supernova-gui", &fallback),
            Some(fallback.clone())
        );

        // Path traversal / slash rejected even if fallback exists.
        assert_eq!(
            resolve_sibling_binary_at(&fake_exe, "../supernova-gui", &fallback),
            None
        );
        assert_eq!(resolve_sibling_binary_at(&fake_exe, "", &fallback), None);

        // Valid sibling wins over fallback.
        fs::write(&sibling, b"bin").expect("write sibling");
        fs::set_permissions(&sibling, Permissions::from_mode(0o755)).expect("chmod sib");
        assert_eq!(
            resolve_sibling_binary_at(&fake_exe, "supernova-gui", &fallback),
            Some(sibling.clone())
        );

        // World-writable sibling rejected -> falls back.
        fs::set_permissions(&sibling, Permissions::from_mode(0o777)).expect("chmod 777");
        assert_eq!(
            resolve_sibling_binary_at(&fake_exe, "supernova-gui", &fallback),
            Some(fallback.clone())
        );

        // Symlink sibling rejected -> falls back.
        fs::remove_file(&sibling).expect("rm sibling");
        std::os::unix::fs::symlink(&fallback, &sibling).expect("symlink sibling");
        assert_eq!(
            resolve_sibling_binary_at(&fake_exe, "supernova-gui", &fallback),
            Some(fallback)
        );

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn detached_command_strips_ld_preload_and_sets_program() {
        let bin = Path::new("/usr/bin/true");
        let cmd = build_detached_command(bin, &["--device", "/dev/hidraw0"]);
        assert_eq!(cmd.get_program(), bin.as_os_str());
        let args: Vec<&str> = cmd.get_args().filter_map(|a| a.to_str()).collect();
        assert_eq!(args, vec!["--device", "/dev/hidraw0"]);
        assert!(
            cmd.get_envs()
                .any(|(key, val)| key == "LD_PRELOAD" && val.is_none()),
            "LD_PRELOAD must be explicitly removed from detached sibling environment"
        );
    }

    #[test]
    fn spawn_sibling_detached_rejects_unsafe_and_missing_names() {
        assert!(spawn_sibling_detached("../supernova-tray").is_err());
        assert!(spawn_sibling_detached("").is_err());
        assert!(spawn_sibling_detached_args("../supernova-gui", &["--device", "hidraw0"]).is_err());
        let err = spawn_sibling_detached("supernova-nonexistent-sibling-test")
            .expect_err("missing sibling must fail");
        match err {
            CoreError::Io { source, .. } => assert_eq!(source.kind(), ErrorKind::NotFound),
            other => panic!("expected CoreError::Io(NotFound), got {other:?}"),
        }
        let missing = Path::new("/nonexistent-supernova-sibling-exe-test");
        let spawn_err = spawn_executable_detached(missing, &[])
            .expect_err("nonexistent executable must fail to spawn");
        match spawn_err {
            CoreError::Io { source, .. } => assert_eq!(source.kind(), ErrorKind::NotFound),
            other => panic!("expected CoreError::Io(NotFound), got {other:?}"),
        }
    }

    #[test]
    fn sanitize_lock_key_rejects_traversal_and_builds_per_device_path() {
        assert_eq!(sanitize_lock_key("hidraw5").expect("ok"), "hidraw5");
        assert_eq!(sanitize_lock_key("pad-a_0").expect("ok"), "pad-a_0");
        assert_eq!(
            sanitize_lock_key("021122334402").expect("ok"),
            "021122334402"
        );
        assert!(sanitize_lock_key(&"x".repeat(64)).is_ok());
        assert!(sanitize_lock_key("").is_err());
        assert!(sanitize_lock_key("../escape").is_err());
        assert!(sanitize_lock_key("a/b").is_err());
        assert!(sanitize_lock_key("a..b").is_err());
        assert!(sanitize_lock_key("bad key").is_err());
        assert!(sanitize_lock_key(&"x".repeat(65)).is_err());

        let dir =
            std::env::temp_dir().join(format!("supernova-per-dev-lock-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).expect("mkdir");
        fs::set_permissions(&dir, fs::Permissions::from_mode(0o700)).expect("chmod 0700");
        let p = hidraw_lock_path_for_in_dir(&dir, "hidraw7").expect("path");
        assert_eq!(p, dir.join("supernova-hidraw-hidraw7.lock"));
        assert!(hidraw_lock_path_for_in_dir(&dir, "../evil").is_err());
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn status_matches_and_merges_busy_targets_strictly() {
        let ipc = StatusSnapshot {
            connected: true,
            demo: false,
            busy: true,
            connection: Some(ConnectionKind::Dongle24Ghz),
            battery_percent: Some(82),
            charging: true,
            pad_fw: Some("V1.2.4".to_owned()),
            dongle_fw: Some("0250917A".to_owned()),
            pad_mac: Some("AA:BB:CC:DD:EE:FF".to_owned()),
            alias: Some("PadAlpha".to_owned()),
            active_hidraw: Some("/dev/hidraw7".to_owned()),
            active_usb_phys: Some("usb-0000:00:14.0-3/input1".to_owned()),
            dongle_mac: Some("10:20:30:40:50:60".to_owned()),
            fw_unverified: true,
            ..StatusSnapshot::default()
        };
        let encoded = encode_status_reply(&ipc).expect("encode enriched status");
        assert!(encoded.len() < MAX_STATUS_BYTES);
        assert_eq!(decode_status_reply(&encoded).expect("roundtrip"), ipc);

        assert_eq!(normalize_mac_key("AA:bb-CC:11:22:33"), "aabbcc112233");

        // MAC match succeeds even if hidraw path changed.
        assert!(status_matches_busy_target(
            &ipc,
            &BusyMatchTarget {
                pad_mac: Some("aa-bb-cc-dd-ee-ff"),
                hidraw_path: Some("/dev/hidraw9"),
                usb_phys: None,
            }
        ));
        // Decisive MAC mismatch MUST NOT fall through to matching hidraw_path.
        assert!(!status_matches_busy_target(
            &ipc,
            &BusyMatchTarget {
                pad_mac: Some("11:22:33:44:55:66"),
                hidraw_path: Some("/dev/hidraw7"),
                usb_phys: Some("usb-0000:00:14.0-3/input1"),
            }
        ));
        // Unregistered pad matches via hidraw_path + usb_phys.
        let unregistered = BusyMatchTarget {
            pad_mac: None,
            hidraw_path: Some("/dev/hidraw7"),
            usb_phys: Some("usb-0000:00:14.0-3/input1"),
        };
        assert!(status_matches_busy_target(&ipc, &unregistered));
        // Unregistered pad rejected on usb_phys mismatch.
        assert!(!status_matches_busy_target(
            &ipc,
            &BusyMatchTarget {
                pad_mac: None,
                hidraw_path: Some("/dev/hidraw7"),
                usb_phys: Some("usb-other/input1"),
            }
        ));
        // Unregistered pad matches when target usb_phys is absent.
        assert!(status_matches_busy_target(
            &ipc,
            &BusyMatchTarget {
                pad_mac: None,
                hidraw_path: Some("/dev/hidraw7"),
                usb_phys: None,
            }
        ));
        // Demo or disconnected snapshot never matches.
        assert!(!status_matches_busy_target(
            &StatusSnapshot {
                demo: true,
                ..ipc.clone()
            },
            &unregistered
        ));
        assert!(!status_matches_busy_target(
            &StatusSnapshot {
                connected: false,
                ..ipc.clone()
            },
            &unregistered
        ));

        let mut dev = DeviceSummary {
            id: "hidraw7".to_owned(),
            mode: Some("busy".to_owned()),
            ..DeviceSummary::default()
        };
        assert!(merge_status_into_device_summary(
            &mut dev,
            &ipc,
            unregistered.hidraw_path,
            unregistered.usb_phys
        ));
        assert_eq!(dev.alias.as_deref(), Some("PadAlpha"));
        assert_eq!(dev.pad_mac.as_deref(), Some("AA:BB:CC:DD:EE:FF"));
        assert_eq!(dev.pad_fw.as_deref(), Some("V1.2.4"));
        assert_eq!(dev.dongle_fw.as_deref(), Some("0250917A"));
        assert_eq!(dev.connection, Some(ConnectionKind::Dongle24Ghz));
        assert_eq!(dev.battery_percent, Some(82));
        assert!(dev.charging);
        assert!(dev.fw_unverified);
        assert_eq!(dev.mode.as_deref(), Some("gui_busy"));

        let mut untouched = DeviceSummary {
            id: "hidraw8".to_owned(),
            mode: Some("busy".to_owned()),
            ..DeviceSummary::default()
        };
        assert!(!merge_status_into_device_summary(
            &mut untouched,
            &ipc,
            Some("/dev/hidraw8"),
            None
        ));
        assert_eq!(untouched.mode.as_deref(), Some("busy"));
        assert_eq!(untouched.battery_percent, None);
    }
}
