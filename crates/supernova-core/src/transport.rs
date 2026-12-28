//! Transport abstraction + pure Linux `hidraw` implementation (zero C hidapi dep).
//!
//! Safety guarantees on discovery:
//! 1. Only opens `VID 0x3537`, `PID 0x103E` (dongle) or `0x100E` (wired).
//! 2. Requires `ID_USB_INTERFACE_NUM` / sysfs `bInterfaceNumber == 01` (never `MI_02`!).
//! 3. Requires raw `report_descriptor` to advertise Usage Page `0xFFA0` + Report IDs `0x06`/`0x07`.
//! 4. Opens `/dev/hidrawN` with `O_NOFOLLOW | O_CLOEXEC`.

use crate::error::CoreError;
use crate::ipc::HidLock;
use crate::model::ConnectionKind;
use crate::protocol::{IN_REPORT_LEN, decode_reply, encode_request};
use crate::safety::{
    AllowedOpcode, PID_DONGLE, PID_WIRED, descriptor_matches_config_channel,
    is_allowed_usb_interface,
};
use crate::usb_env::{
    DS4_PID, DS4_VID, SWITCH_PRO_PID, SWITCH_PRO_VID, is_supernova_switch_pro_bcd,
};
use std::fs::{self, File, OpenOptions};
use std::io::{Read, Write};
use std::os::fd::AsRawFd;
use std::os::unix::fs::OpenOptionsExt;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

const SYS_HIDRAW: &str = "/sys/class/hidraw";
const PLACEHOLDER_HID_UNIQ: &str = "000000000001";
pub const DEFAULT_TIMEOUT: Duration = Duration::from_millis(800);

/// Abstract request/reply link so snapshot & profile logic are testable without hardware.
pub trait Link {
    fn connection_kind(&self) -> ConnectionKind;
    fn request(&mut self, opcode: AllowedOpcode, payload: &[u8]) -> Result<Vec<u8>, CoreError>;
    fn read_raw_report(
        &mut self,
        timeout: Duration,
    ) -> Result<Option<[u8; IN_REPORT_LEN]>, CoreError>;
}

#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize)]
pub struct DiscoveredDevice {
    pub hidraw_path: PathBuf,
    pub pid: u16,
    pub kind: ConnectionKind,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub usb_serial: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub usb_phys: Option<String>,
}

impl DiscoveredDevice {
    /// Returns the sanitized per-device lock key derived from `hidrawN`.
    #[must_use]
    pub fn lock_key(&self) -> String {
        self.hidraw_path
            .file_name()
            .and_then(|n| n.to_str())
            .filter(|s| !s.is_empty() && s.bytes().all(|b| b.is_ascii_alphanumeric()))
            .unwrap_or("default")
            .to_owned()
    }
}

/// Alternate non-XInput HID modes observed for GameSir Super Nova pads.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum AltModeKind {
    Ds4,
    SwitchPro,
}

impl AltModeKind {
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Ds4 => "ds4",
            Self::SwitchPro => "switch_pro",
        }
    }

    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Ds4 => "DS4",
            Self::SwitchPro => "Switch Pro",
        }
    }
}

/// Read-only descriptor of a DS4 (`054c:09cc`) or Switch Pro (`057e:2009`) hidraw node.
#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize)]
pub struct AltModeDevice {
    pub hidraw_path: PathBuf,
    pub vid: u16,
    pub pid: u16,
    pub kind: AltModeKind,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub hid_uniq: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub usb_serial: Option<String>,
}

/// Normalizes a `HID_UNIQ` / USB `serial` string, returning `None` for empty values,
/// placeholder `000000000001`, or all-zero MACs (`00:00:00:00:00:00`).
#[must_use]
pub fn normalize_device_id_hint(raw: &str) -> Option<String> {
    let trimmed = raw.trim();
    if trimmed.is_empty()
        || trimmed == PLACEHOLDER_HID_UNIQ
        || trimmed.eq_ignore_ascii_case("00:00:00:00:00:00")
    {
        return None;
    }
    Some(trimmed.to_ascii_lowercase())
}

/// Scans `/sys/class/hidraw` for the GameSir Super Nova `0xFFA0` config interface (`if=1`).
pub fn discover_devices() -> Result<Vec<DiscoveredDevice>, CoreError> {
    discover_devices_at(Path::new(SYS_HIDRAW))
}

/// Scans an explicit sysfs hidraw directory for GameSir Super Nova `0xFFA0` config interfaces.
pub fn discover_devices_at(hidraw_sysfs: &Path) -> Result<Vec<DiscoveredDevice>, CoreError> {
    let entries = fs::read_dir(hidraw_sysfs).map_err(|source| CoreError::Io {
        context: hidraw_sysfs.display().to_string(),
        source,
    })?;
    let mut found = Vec::new();
    for entry in entries.flatten() {
        let sys_path = entry.path();
        if let Some(dev) = probe_hidraw_sysfs(&sys_path) {
            found.push(dev);
        }
    }
    found.sort_by(|a, b| {
        (a.pid != PID_DONGLE, &a.hidraw_path).cmp(&(b.pid != PID_DONGLE, &b.hidraw_path))
    });
    Ok(found)
}

/// Read-only scan for DS4 (`054c:09cc`) and Switch Pro (`057e:2009`) hidraw nodes.
/// Filters out placeholder `000000000001` from `hid_uniq` and `usb_serial`.
#[must_use]
pub fn discover_alt_mode_devices() -> Vec<AltModeDevice> {
    discover_alt_mode_devices_at(Path::new(SYS_HIDRAW))
}

/// Read-only alt-mode scan against an explicit sysfs hidraw directory.
#[must_use]
pub fn discover_alt_mode_devices_at(hidraw_sysfs: &Path) -> Vec<AltModeDevice> {
    let Ok(entries) = fs::read_dir(hidraw_sysfs) else {
        return Vec::new();
    };
    let mut found = Vec::new();
    for entry in entries.flatten() {
        let sys_path = entry.path();
        if let Some(dev) = probe_alt_mode_sysfs(&sys_path) {
            found.push(dev);
        }
    }
    found.sort_by(|a, b| a.hidraw_path.cmp(&b.hidraw_path));
    found
}

fn probe_alt_mode_sysfs(sys_path: &Path) -> Option<AltModeDevice> {
    let name = sys_path.file_name()?.to_str()?;
    let device_link = fs::canonicalize(sys_path.join("device")).ok()?;
    let uevent = fs::read_to_string(device_link.join("uevent")).ok()?;
    let (vid, pid) = parse_hid_id(&uevent)?;
    let kind = if vid == DS4_VID && pid == DS4_PID {
        AltModeKind::Ds4
    } else if vid == SWITCH_PRO_VID && pid == SWITCH_PRO_PID {
        let bcd = read_usb_bcd_device(&device_link)?;
        if !is_supernova_switch_pro_bcd(&bcd) {
            return None;
        }
        AltModeKind::SwitchPro
    } else {
        return None;
    };
    let hid_uniq =
        parse_uevent_field(&uevent, "HID_UNIQ").and_then(|s| normalize_device_id_hint(&s));
    let usb_serial = read_usb_serial(&device_link).and_then(|s| normalize_device_id_hint(&s));
    Some(AltModeDevice {
        hidraw_path: PathBuf::from("/dev").join(name),
        vid,
        pid,
        kind,
        hid_uniq,
        usb_serial,
    })
}

/// Reads `report_descriptor` under `device_link` and verifies it matches the
/// Super Nova `0xFFA0` config channel (`0x06`/`0x07`). Returns `false` when the
/// descriptor is missing or unreadable (fail-closed parity across discovery & diagnostics).
#[must_use]
pub(crate) fn probe_hidraw_config_descriptor(device_link: &Path) -> bool {
    fs::read(device_link.join("report_descriptor"))
        .is_ok_and(|desc| descriptor_matches_config_channel(&desc))
}

fn probe_hidraw_sysfs(sys_path: &Path) -> Option<DiscoveredDevice> {
    let name = sys_path.file_name()?.to_str()?;
    let device_link = fs::canonicalize(sys_path.join("device")).ok()?;
    let uevent = fs::read_to_string(device_link.join("uevent")).ok()?;
    let (vid, pid) = parse_hid_id(&uevent)?;
    let iface_num = read_usb_interface_num(&device_link)?;
    if !is_allowed_usb_interface(vid, pid, iface_num) {
        return None;
    }
    if !probe_hidraw_config_descriptor(&device_link) {
        return None;
    }
    let kind = if pid == PID_DONGLE {
        ConnectionKind::Dongle24Ghz
    } else if pid == PID_WIRED {
        ConnectionKind::WiredUsbC
    } else {
        return None;
    };
    let usb_serial = read_usb_serial(&device_link).and_then(|s| normalize_device_id_hint(&s));
    let usb_phys = parse_uevent_field(&uevent, "HID_PHYS").filter(|s| !s.is_empty());
    Some(DiscoveredDevice {
        hidraw_path: PathBuf::from("/dev").join(name),
        pid,
        kind,
        usb_serial,
        usb_phys,
    })
}

pub(crate) fn parse_uevent_field(uevent: &str, key: &str) -> Option<String> {
    for line in uevent.lines() {
        if let Some((k, v)) = line.split_once('=')
            && k == key
        {
            return Some(v.trim().to_owned());
        }
    }
    None
}

pub(crate) fn read_usb_bcd_device(device_dir: &Path) -> Option<String> {
    let mut cur = Some(device_dir);
    for _ in 0..4 {
        let dir = cur?;
        if let Ok(raw) = fs::read_to_string(dir.join("bcdDevice")) {
            let trimmed = raw.trim();
            if !trimmed.is_empty() {
                return Some(trimmed.to_owned());
            }
        }
        if dir.join("idVendor").is_file() && dir.join("idProduct").is_file() {
            return None;
        }
        cur = dir.parent();
    }
    None
}

pub(crate) fn read_usb_serial(device_dir: &Path) -> Option<String> {
    let mut cur = Some(device_dir);
    for _ in 0..4 {
        let dir = cur?;
        let is_usb_device = dir.join("idVendor").is_file() && dir.join("idProduct").is_file();
        if let Ok(raw) = fs::read_to_string(dir.join("serial")) {
            let trimmed = raw.trim();
            if !trimmed.is_empty() {
                return Some(trimmed.to_owned());
            }
        }
        // Stop at the first USB device node so we never walk up into a root hub
        // (`usbN/serial` holds the PCI bus address such as `0000:00:14.0`).
        if is_usb_device {
            return None;
        }
        cur = dir.parent();
    }
    None
}

pub(crate) fn parse_hid_id(uevent: &str) -> Option<(u16, u16)> {
    for line in uevent.lines() {
        if let Some(val) = line.strip_prefix("HID_ID=") {
            // Format: BUS:VID:PID (hex, zero-padded to 8 chars).
            let mut parts = val.split(':');
            let _bus = parts.next()?;
            let vid = u16::from_str_radix(parts.next()?, 16).ok()?;
            let pid = u16::from_str_radix(parts.next()?, 16).ok()?;
            return Some((vid, pid));
        }
    }
    None
}

pub(crate) fn read_usb_interface_num(device_dir: &Path) -> Option<u8> {
    let mut cur = Some(device_dir);
    for _ in 0..4 {
        let dir = cur?;
        if let Ok(raw) = fs::read_to_string(dir.join("bInterfaceNumber")) {
            return u8::from_str_radix(raw.trim(), 16).ok();
        }
        cur = dir.parent();
    }
    None
}

/// Pure Linux `/dev/hidrawN` transport holding an exclusive `HidLock`.
pub struct HidrawTransport {
    // INVARIANT (Delta-1): `file` MUST be declared before `_hid_lock` so Rust's
    // field drop order closes the `/dev/hidrawN` descriptor BEFORE releasing flock.
    file: File,
    device: DiscoveredDevice,
    timeout: Duration,
    _hid_lock: HidLock,
}

impl HidrawTransport {
    /// Non-blocking open (`LOCK_NB`) of the first matching `0xFFA0` config interface.
    pub fn open_first() -> Result<Self, CoreError> {
        Self::open_first_wait(Duration::ZERO)
    }

    /// Opens the first matching config interface while waiting up to `lock_timeout` for its per-device `HidLock`.
    pub fn open_first_wait(lock_timeout: Duration) -> Result<Self, CoreError> {
        let devs = discover_devices()?;
        let dev = devs.into_iter().next().ok_or(CoreError::DeviceNotFound)?;
        Self::open_with_lock_timeout(dev, DEFAULT_TIMEOUT, lock_timeout)
    }

    /// Non-blocking open (`LOCK_NB`) of an explicit discovered device.
    pub fn open(device: DiscoveredDevice, timeout: Duration) -> Result<Self, CoreError> {
        Self::open_with_lock_timeout(device, timeout, Duration::ZERO)
    }

    /// Opens an explicit discovered device while waiting up to `lock_timeout` for its per-device `HidLock`.
    pub fn open_with_lock_timeout(
        device: DiscoveredDevice,
        timeout: Duration,
        lock_timeout: Duration,
    ) -> Result<Self, CoreError> {
        let key = device.lock_key();
        let hid_lock = HidLock::acquire_timeout_for(&key, lock_timeout)?;
        Self::open_with_lock(device, timeout, hid_lock)
    }

    fn open_with_lock(
        device: DiscoveredDevice,
        timeout: Duration,
        hid_lock: HidLock,
    ) -> Result<Self, CoreError> {
        let file = OpenOptions::new()
            .read(true)
            .write(true)
            .custom_flags(libc::O_NOFOLLOW | libc::O_CLOEXEC)
            .open(&device.hidraw_path)
            .map_err(|source| CoreError::Io {
                context: device.hidraw_path.display().to_string(),
                source,
            })?;
        Ok(Self {
            file,
            device,
            timeout,
            _hid_lock: hid_lock,
        })
    }

    #[must_use]
    pub fn device(&self) -> &DiscoveredDevice {
        &self.device
    }

    fn drain_stale(&mut self) {
        // Bound drain so an active 125 Hz notification stream can never starve a request.
        for _ in 0..64 {
            match self.read_raw_report(Duration::ZERO) {
                Ok(Some(_)) => {}
                _ => break,
            }
        }
    }
}

impl Link for HidrawTransport {
    fn connection_kind(&self) -> ConnectionKind {
        self.device.kind
    }

    fn read_raw_report(
        &mut self,
        timeout: Duration,
    ) -> Result<Option<[u8; IN_REPORT_LEN]>, CoreError> {
        let timeout_ms = i32::try_from(timeout.as_millis()).unwrap_or(i32::MAX);
        let mut pfd = libc::pollfd {
            fd: self.file.as_raw_fd(),
            events: libc::POLLIN,
            revents: 0,
        };
        // SAFETY: `pfd` points to a valid single `pollfd` holding an open fd owned by `self.file`.
        let ready = unsafe { libc::poll(&mut pfd, 1, timeout_ms) };
        if ready < 0 {
            let err = std::io::Error::last_os_error();
            if err.kind() == std::io::ErrorKind::Interrupted {
                return Ok(None);
            }
            return Err(CoreError::Io {
                context: format!("poll {}", self.device.hidraw_path.display()),
                source: err,
            });
        }
        if ready == 0 {
            return Ok(None);
        }
        let mut buf = [0u8; IN_REPORT_LEN];
        let n = self.file.read(&mut buf).map_err(|source| CoreError::Io {
            context: format!("read {}", self.device.hidraw_path.display()),
            source,
        })?;
        if n == 0 {
            return Ok(None);
        }
        Ok(Some(buf))
    }

    fn request(&mut self, opcode: AllowedOpcode, payload: &[u8]) -> Result<Vec<u8>, CoreError> {
        let (exp_group, exp_op) = opcode.pair();
        let frame = encode_request(opcode, payload)?;
        // Retry transient 2.4 GHz dongle timeouts ONLY on strictly single-reply read-only opcodes.
        // Cap at 2 attempts with a 25 ms settle delay so any late ACK from attempt 1 lands before drain_stale().
        let max_attempts =
            if opcode.is_read_only() && self.device.kind == ConnectionKind::Dongle24Ghz {
                2
            } else {
                1
            };
        let mut last_timeout = None;
        for attempt in 0..max_attempts {
            if attempt > 0 {
                std::thread::sleep(Duration::from_millis(25));
            }
            self.drain_stale();
            self.file
                .write_all(&frame)
                .map_err(|source| CoreError::Io {
                    context: format!("write {}", self.device.hidraw_path.display()),
                    source,
                })?;
            let deadline = Instant::now() + self.timeout;
            loop {
                let remaining = deadline.saturating_duration_since(Instant::now());
                if remaining.is_zero() {
                    last_timeout = Some(CoreError::Timeout {
                        group: exp_group,
                        op: exp_op,
                        timeout_ms: u64::try_from(self.timeout.as_millis()).unwrap_or(u64::MAX),
                    });
                    break;
                }
                let Some(report) = self.read_raw_report(remaining)? else {
                    continue;
                };
                let Some(decoded) = decode_reply(&report) else {
                    continue;
                };
                // Skip unsolicited live state / sync / reconnect notifications while awaiting ACK.
                if decoded.group == exp_group && decoded.op == exp_op {
                    return Ok(decoded.body.to_vec());
                }
            }
        }
        Err(last_timeout.unwrap_or(CoreError::Timeout {
            group: exp_group,
            op: exp_op,
            timeout_ms: u64::try_from(self.timeout.as_millis()).unwrap_or(u64::MAX),
        }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::os::fd::OwnedFd;
    use std::os::unix::fs::PermissionsExt;
    use std::os::unix::net::UnixStream;
    use std::sync::atomic::{AtomicU64, Ordering};

    static TEST_SEQ: AtomicU64 = AtomicU64::new(0);

    #[test]
    fn parse_hid_id_from_uevent() {
        let u = "DRIVER=hid-generic\nHID_ID=0003:00003537:0000100E\nHID_NAME=GameSir\n";
        assert_eq!(parse_hid_id(u), Some((0x3537, 0x100E)));
        assert_eq!(parse_hid_id("DRIVER=hid-generic\n"), None);
    }

    #[test]
    fn hidraw_transport_drops_fd_before_releasing_hid_lock() {
        let seq = TEST_SEQ.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "supernova-transport-drop-{}-{seq}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).expect("mkdir");
        fs::set_permissions(&dir, fs::Permissions::from_mode(0o700)).expect("chmod 0700");
        let lock_path = dir.join("hidraw.lock");

        let (tx, mut rx) = UnixStream::pair().expect("pair");
        rx.set_nonblocking(true).expect("nonblocking");
        let tx_file = File::from(OwnedFd::from(tx));
        let hid_lock = HidLock::try_acquire_at(&lock_path).expect("lock");
        let transport = HidrawTransport {
            file: tx_file,
            device: DiscoveredDevice {
                hidraw_path: PathBuf::from("/dev/null"),
                pid: PID_DONGLE,
                kind: ConnectionKind::Dongle24Ghz,
                usb_serial: None,
                usb_phys: None,
            },
            timeout: DEFAULT_TIMEOUT,
            _hid_lock: hid_lock,
        };

        let watcher_lock = lock_path.clone();
        let watcher = std::thread::spawn(move || {
            loop {
                match HidLock::try_acquire_at(&watcher_lock) {
                    Ok(guard) => {
                        let mut b = [0u8; 1];
                        let read_res = rx.read(&mut b);
                        assert!(
                            matches!(read_res, Ok(0)),
                            "fd MUST be closed (EOF) before HidLock releases, got {read_res:?}"
                        );
                        drop(guard);
                        break;
                    }
                    Err(CoreError::DeviceBusy { .. }) => std::thread::yield_now(),
                    Err(err) => panic!("unexpected lock error: {err}"),
                }
            }
        });

        drop(transport);
        watcher.join().expect("watcher");
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn open_with_lock_timeout_reports_device_busy_when_locked() {
        let seq = TEST_SEQ.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "supernova-transport-busy-{}-{seq}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).expect("mkdir");
        fs::set_permissions(&dir, fs::Permissions::from_mode(0o700)).expect("chmod 0700");
        let lock_path = dir.join("hidraw.lock");

        let _held = HidLock::try_acquire_at(&lock_path).expect("hold");
        let err = HidLock::acquire_timeout_at(&lock_path, Duration::from_millis(40))
            .err()
            .expect("busy");
        assert!(matches!(err, CoreError::DeviceBusy { .. }));
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn normalize_device_id_hint_ignores_placeholder_and_zero_mac() {
        assert_eq!(normalize_device_id_hint(""), None);
        assert_eq!(normalize_device_id_hint("   "), None);
        assert_eq!(normalize_device_id_hint("000000000001"), None);
        assert_eq!(normalize_device_id_hint("00:00:00:00:00:00"), None);
        assert_eq!(
            normalize_device_id_hint("02:44:33:22:11:02"),
            Some("02:44:33:22:11:02".to_owned())
        );
        assert_eq!(
            normalize_device_id_hint("55667788"),
            Some("55667788".to_owned())
        );
    }

    #[test]
    fn discover_alt_mode_devices_filters_placeholder_uniq() {
        let seq = TEST_SEQ.fetch_add(1, Ordering::Relaxed);
        let root =
            std::env::temp_dir().join(format!("supernova-alt-scan-{}-{seq}", std::process::id()));
        let _ = fs::remove_dir_all(&root);
        let sys_hidraw = root.join("sys_hidraw");
        let dev_ds4 = root.join("dev_ds4");
        let dev_sw = root.join("dev_sw");
        fs::create_dir_all(&sys_hidraw).expect("mkdir");
        fs::create_dir_all(&dev_ds4).expect("mkdir");
        fs::create_dir_all(&dev_sw).expect("mkdir");

        fs::write(
            dev_ds4.join("uevent"),
            "HID_ID=0003:0000054C:000009CC\nHID_UNIQ=02:44:33:22:11:02\n",
        )
        .expect("write");
        fs::write(
            dev_sw.join("uevent"),
            "HID_ID=0003:0000057E:00002009\nHID_UNIQ=000000000001\n",
        )
        .expect("write");
        fs::write(dev_sw.join("serial"), "000000000001\n").expect("write");
        fs::write(dev_sw.join("bcdDevice"), "0020\n").expect("write");

        let dev_real_sw = root.join("dev_real_sw");
        fs::create_dir_all(&dev_real_sw).expect("mkdir");
        fs::write(
            dev_real_sw.join("uevent"),
            "HID_ID=0003:0000057E:00002009\n",
        )
        .expect("write");
        fs::write(dev_real_sw.join("bcdDevice"), "0200\n").expect("write");

        let h1 = sys_hidraw.join("hidraw8");
        let h2 = sys_hidraw.join("hidraw9");
        let h3 = sys_hidraw.join("hidraw10");
        fs::create_dir_all(&h1).expect("mkdir");
        fs::create_dir_all(&h2).expect("mkdir");
        fs::create_dir_all(&h3).expect("mkdir");
        std::os::unix::fs::symlink(&dev_ds4, h1.join("device")).expect("symlink");
        std::os::unix::fs::symlink(&dev_sw, h2.join("device")).expect("symlink");
        std::os::unix::fs::symlink(&dev_real_sw, h3.join("device")).expect("symlink");

        let found = discover_alt_mode_devices_at(&sys_hidraw);
        assert_eq!(found.len(), 2);
        assert_eq!(found[0].kind, AltModeKind::Ds4);
        assert_eq!(found[0].hid_uniq.as_deref(), Some("02:44:33:22:11:02"));
        assert_eq!(found[1].kind, AltModeKind::SwitchPro);
        assert_eq!(found[1].hid_uniq, None);
        assert_eq!(found[1].usb_serial, None);

        let _ = fs::remove_dir_all(&root);
    }

    #[test]
    fn read_usb_serial_stops_at_usb_device_boundary_without_root_hub_fallback() {
        let seq = TEST_SEQ.fetch_add(1, Ordering::Relaxed);
        let root = std::env::temp_dir().join(format!(
            "supernova-usb-serial-bound-{}-{seq}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&root);
        let root_hub = root.join("usb2");
        let usb_dev = root_hub.join("2-6");
        let iface = usb_dev.join("2-6:1.0");
        let hid_dev = iface.join("0003:054C:09CC.0001");
        fs::create_dir_all(&hid_dev).expect("mkdir");

        // Root hub exposes PCI address in `serial` and its own `bcdDevice`.
        fs::write(root_hub.join("idVendor"), "1d6b\n").expect("write");
        fs::write(root_hub.join("idProduct"), "0002\n").expect("write");
        fs::write(root_hub.join("serial"), "0000:00:14.0\n").expect("write");
        fs::write(root_hub.join("bcdDevice"), "0703\n").expect("write");

        // USB device without `serial`/`bcdDevice` (e.g. DS4 with iSerial=0) must return None
        // and never walk up into the parent root hub.
        fs::write(usb_dev.join("idVendor"), "054c\n").expect("write");
        fs::write(usb_dev.join("idProduct"), "09cc\n").expect("write");
        assert_eq!(read_usb_serial(&hid_dev), None);
        assert_eq!(read_usb_bcd_device(&hid_dev), None);

        // Whitespace-only `serial` on the USB device must also stop and return None.
        fs::write(usb_dev.join("serial"), "   \n").expect("write");
        assert_eq!(read_usb_serial(&hid_dev), None);

        // Non-empty `serial` on the USB device is returned cleanly.
        fs::write(usb_dev.join("serial"), "11223344\n").expect("write");
        assert_eq!(read_usb_serial(&hid_dev).as_deref(), Some("11223344"));

        // Partial marker (only `idVendor`) on a child directory must not stop the walk.
        fs::write(iface.join("idVendor"), "054c\n").expect("write");
        assert_eq!(read_usb_serial(&hid_dev).as_deref(), Some("11223344"));

        fs::write(usb_dev.join("bcdDevice"), "0020\n").expect("write");
        assert_eq!(read_usb_bcd_device(&hid_dev).as_deref(), Some("0020"));

        let _ = fs::remove_dir_all(&root);
    }

    #[test]
    fn discover_devices_at_filters_interface_descriptor_and_sorts_dongle_first() {
        let valid_desc: [u8; 40] = [
            0x06, 0xA0, 0xFF, 0x09, 0x01, 0xA1, 0x01, 0x85, 0x06, 0x09, 0x03, 0x15, 0x80, 0x25,
            0x7F, 0x35, 0x00, 0x45, 0xFF, 0x75, 0x08, 0x95, 0x3F, 0x81, 0x02, 0x85, 0x07, 0x09,
            0x05, 0x15, 0x80, 0x25, 0x7F, 0x75, 0x08, 0x95, 0x1F, 0x91, 0x02, 0xC0,
        ];
        let wrong_desc = [0x06, 0xA0, 0xFF, 0x85, 0x04, 0x85, 0x05];

        let seq = TEST_SEQ.fetch_add(1, Ordering::Relaxed);
        let root =
            std::env::temp_dir().join(format!("supernova-dev-scan-{}-{seq}", std::process::id()));
        let _ = fs::remove_dir_all(&root);
        let sys_hidraw = root.join("sys_hidraw");
        fs::create_dir_all(&sys_hidraw).expect("mkdir sys_hidraw");

        let mk_dev = |node: &str,
                      hidraw_name: &str,
                      pid_hex: &str,
                      iface_num: &str,
                      serial: Option<&str>,
                      hid_phys: Option<&str>,
                      desc: Option<&[u8]>| {
            let usb_dev = root.join(node);
            let iface = usb_dev.join(format!("{node}:1.{iface_num}"));
            let hid_dev = iface.join(format!("0003:3537:{pid_hex}.0001"));
            fs::create_dir_all(&hid_dev).expect("mkdir hid_dev");
            fs::write(usb_dev.join("idVendor"), "3537\n").expect("write vid");
            fs::write(usb_dev.join("idProduct"), format!("{pid_hex}\n")).expect("write pid");
            if let Some(ser) = serial {
                fs::write(usb_dev.join("serial"), format!("{ser}\n")).expect("write serial");
            }
            fs::write(iface.join("bInterfaceNumber"), format!("{iface_num}\n"))
                .expect("write iface");
            let mut uevent = format!("HID_ID=0003:00003537:0000{pid_hex}\n");
            if let Some(phys) = hid_phys {
                uevent.push_str(&format!("HID_PHYS={phys}\n"));
            }
            fs::write(hid_dev.join("uevent"), uevent).expect("write uevent");
            if let Some(bytes) = desc {
                fs::write(hid_dev.join("report_descriptor"), bytes).expect("write desc");
            }
            let hdir = sys_hidraw.join(hidraw_name);
            fs::create_dir_all(&hdir).expect("mkdir hidraw");
            std::os::unix::fs::symlink(&hid_dev, hdir.join("device")).expect("symlink device");
        };

        // 1. Valid wired node with placeholder serial (filtered to None) and lower hidraw index.
        mk_dev(
            "2-1",
            "hidraw1",
            "100E",
            "01",
            Some("000000000001"),
            Some("usb-0000:00:14.0-2/input1"),
            Some(&valid_desc),
        );
        // 2. Valid dongle with higher hidraw index -> must still sort before wired.
        mk_dev(
            "2-2",
            "hidraw9",
            "103E",
            "01",
            Some("SN1234"),
            Some("usb-0000:00:14.0-1/input1"),
            Some(&valid_desc),
        );
        // 3. Valid dongle with empty HID_PHYS (filtered to None) and lower hidraw index -> first.
        mk_dev(
            "2-3",
            "hidraw5",
            "103E",
            "01",
            None,
            Some(""),
            Some(&valid_desc),
        );
        // 4. Rejected MI_02 interface even with valid descriptor.
        mk_dev(
            "2-4",
            "hidraw2",
            "100E",
            "02",
            None,
            Some("usb-0000:00:14.0-4/input2"),
            Some(&valid_desc),
        );
        // 5. Rejected wrong report_descriptor (report IDs 0x04/0x05).
        mk_dev(
            "2-5",
            "hidraw3",
            "103E",
            "01",
            None,
            None,
            Some(&wrong_desc),
        );
        // 6. Rejected missing report_descriptor (fail-closed).
        mk_dev("2-6", "hidraw4", "103E", "01", None, None, None);
        // 7. Entry without `device` symlink -> silently ignored.
        fs::create_dir_all(sys_hidraw.join("hidraw6")).expect("mkdir orphan");

        let found = discover_devices_at(&sys_hidraw).expect("discover_devices_at");
        assert_eq!(found.len(), 3, "got: {found:?}");

        assert_eq!(found[0].hidraw_path, PathBuf::from("/dev/hidraw5"));
        assert_eq!(found[0].pid, PID_DONGLE);
        assert_eq!(found[0].kind, ConnectionKind::Dongle24Ghz);
        assert_eq!(found[0].usb_serial, None);
        assert_eq!(found[0].usb_phys, None);

        assert_eq!(found[1].hidraw_path, PathBuf::from("/dev/hidraw9"));
        assert_eq!(found[1].pid, PID_DONGLE);
        assert_eq!(found[1].kind, ConnectionKind::Dongle24Ghz);
        assert_eq!(found[1].usb_serial.as_deref(), Some("sn1234"));
        assert_eq!(
            found[1].usb_phys.as_deref(),
            Some("usb-0000:00:14.0-1/input1")
        );

        assert_eq!(found[2].hidraw_path, PathBuf::from("/dev/hidraw1"));
        assert_eq!(found[2].pid, PID_WIRED);
        assert_eq!(found[2].kind, ConnectionKind::WiredUsbC);
        assert_eq!(found[2].usb_serial, None);
        assert_eq!(
            found[2].usb_phys.as_deref(),
            Some("usb-0000:00:14.0-2/input1")
        );

        let _ = fs::remove_dir_all(&root);
    }
}
