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
use std::fs::{self, File, OpenOptions};
use std::io::{Read, Write};
use std::os::fd::AsRawFd;
use std::os::unix::fs::OpenOptionsExt;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

const SYS_HIDRAW: &str = "/sys/class/hidraw";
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

#[derive(Debug, Clone, serde::Serialize)]
pub struct DiscoveredDevice {
    pub hidraw_path: PathBuf,
    pub pid: u16,
    pub kind: ConnectionKind,
}

/// Scans `/sys/class/hidraw` for the GameSir Super Nova `0xFFA0` config interface (`if=1`).
pub fn discover_devices() -> Result<Vec<DiscoveredDevice>, CoreError> {
    let entries = fs::read_dir(SYS_HIDRAW).map_err(|source| CoreError::Io {
        context: SYS_HIDRAW.to_owned(),
        source,
    })?;
    let mut found = Vec::new();
    for entry in entries.flatten() {
        let sys_path = entry.path();
        if let Some(dev) = probe_hidraw_sysfs(&sys_path) {
            found.push(dev);
        }
    }
    found.sort_by_key(|d| d.pid != PID_DONGLE);
    Ok(found)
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
    let desc = fs::read(device_link.join("report_descriptor")).ok()?;
    if !descriptor_matches_config_channel(&desc) {
        return None;
    }
    let kind = if pid == PID_DONGLE {
        ConnectionKind::Dongle24Ghz
    } else if pid == PID_WIRED {
        ConnectionKind::WiredUsbC
    } else {
        return None;
    };
    Some(DiscoveredDevice {
        hidraw_path: PathBuf::from("/dev").join(name),
        pid,
        kind,
    })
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

    /// Opens the first matching config interface while waiting up to `lock_timeout` for `HidLock`.
    pub fn open_first_wait(lock_timeout: Duration) -> Result<Self, CoreError> {
        let hid_lock = HidLock::acquire_timeout(lock_timeout)?;
        let devs = discover_devices()?;
        let dev = devs.into_iter().next().ok_or(CoreError::DeviceNotFound)?;
        Self::open_with_lock(dev, DEFAULT_TIMEOUT, hid_lock)
    }

    /// Non-blocking open (`LOCK_NB`) of an explicit discovered device.
    pub fn open(device: DiscoveredDevice, timeout: Duration) -> Result<Self, CoreError> {
        Self::open_with_lock_timeout(device, timeout, Duration::ZERO)
    }

    /// Opens an explicit discovered device while waiting up to `lock_timeout` for `HidLock`.
    pub fn open_with_lock_timeout(
        device: DiscoveredDevice,
        timeout: Duration,
        lock_timeout: Duration,
    ) -> Result<Self, CoreError> {
        let hid_lock = HidLock::acquire_timeout(lock_timeout)?;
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
}
