//! Host-side multi-controller fleet registry, target resolution, and FW compatibility gates.
//!
//! Hardware (`T4NPro`) has no EEPROM/flash field for a user-facing name, so controller
//! identity and aliases live strictly on the host (`~/.config/supernova-ctl/fleet.json`,
//! `0o600`, `O_NOFOLLOW`, atomic temp + `fsync` + `rename`).

use crate::error::CoreError;
use crate::imu::validate_gyro_bias_mlsb;
use crate::ipc::HidLock;
use crate::model::{DeviceInfo, HsvLed, WireHue, format_mac, mac_hex, reverse_mac};
use crate::protocol::parse_device_info;
use crate::safety::AllowedOpcode;
use crate::transport::{AltModeDevice, DiscoveredDevice, Link, normalize_device_id_hint};
use serde::{Deserialize, Serialize};
use std::fs::{self, OpenOptions};
use std::io::{self, ErrorKind, Read, Write};
use std::os::unix::fs::{DirBuilderExt, OpenOptionsExt};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::Duration;

pub const FLEET_FORMAT: &str = "supernova-fleet/1";
pub const PLACEHOLDER_SERIAL: &str = "000000000001";
pub const FW_FULL_VERIFIED: (u8, u8, u8) = (1, 2, 4);
pub const FW_READ_VERIFIED: (u8, u8, u8) = (1, 1, 9);
pub const MIN_FLEET_SLOT: u8 = 1;
pub const MAX_FLEET_SLOT: u8 = 3;

const MAX_FLEET_BYTES: usize = 65_536;
const FLEET_LOCK_TIMEOUT: Duration = Duration::from_secs(2);
static TMP_SEQ: AtomicU64 = AtomicU64::new(0);

/// Returns the parent directory of `path`, creating it recursively with mode `0o700` if absent.
fn ensure_private_parent(path: &Path) -> Result<&Path, CoreError> {
    let parent = path
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or_else(|| Path::new("."));
    if !parent.exists() {
        fs::DirBuilder::new()
            .recursive(true)
            .mode(0o700)
            .create(parent)
            .map_err(|source| CoreError::Io {
                context: parent.display().to_string(),
                source,
            })?;
    }
    Ok(parent)
}

/// Returns `<parent>/.<file_name>.lock` (never unlinked while in use).
#[must_use]
fn fleet_lock_path(path: &Path) -> PathBuf {
    let parent = path
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or_else(|| Path::new("."));
    let fname = path
        .file_name()
        .and_then(|n| n.to_str())
        .unwrap_or("fleet.json");
    parent.join(format!(".{fname}.lock"))
}

/// Firmware verification tier derived from live testing on `T4NPro` hardware.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FirmwareCompat {
    /// `>= V1.2.4`: reads, RAM writes, and `SaveConfigPage` verified on hardware.
    FullVerified,
    /// `V1.1.9 .. < V1.2.4`: full read-only snapshot verified; warn + auto-backup before writes.
    ReadVerified,
    /// `< V1.1.9`: unverified older firmware; recommend read-only until verified.
    UnverifiedOlder,
}

impl FirmwareCompat {
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::FullVerified => "full_verified",
            Self::ReadVerified => "read_verified",
            Self::UnverifiedOlder => "unverified_older",
        }
    }

    #[must_use]
    pub const fn is_unverified(self) -> bool {
        matches!(self, Self::UnverifiedOlder)
    }

    #[must_use]
    pub const fn allows_writes_by_default(self) -> bool {
        !matches!(self, Self::UnverifiedOlder)
    }

    #[must_use]
    pub fn warning_message(self, fw: &str) -> Option<String> {
        match self {
            Self::FullVerified => None,
            Self::ReadVerified => Some(format!(
                "FW {fw} is read-verified (V1.1.9+); auto-backup recommended before writes"
            )),
            Self::UnverifiedOlder => Some(format!(
                "FW {fw} is older than verified V1.1.9; default to read-only until verified"
            )),
        }
    }
}

/// Evaluates `FirmwareCompat` for a parsed `DeviceInfo`.
#[must_use]
pub fn evaluate_fw_compat(info: &DeviceInfo) -> FirmwareCompat {
    let ver = (info.fw_major, info.fw_minor, info.fw_patch);
    if ver >= FW_FULL_VERIFIED {
        FirmwareCompat::FullVerified
    } else if ver >= FW_READ_VERIFIED {
        FirmwareCompat::ReadVerified
    } else {
        FirmwareCompat::UnverifiedOlder
    }
}

/// Parses a `"V<major>.<minor>.<patch>"` (or `"<major>.<minor>.<patch>"`, case-insensitive `v`)
/// firmware string and returns `true` when it meets `FW_FULL_VERIFIED` (`>= V1.2.4`).
#[must_use]
pub fn is_fw_string_full_verified(fw: &str) -> bool {
    let trimmed = fw.trim();
    let ver_str = trimmed
        .strip_prefix('V')
        .or_else(|| trimmed.strip_prefix('v'))
        .unwrap_or(trimmed);
    let mut parts = ver_str.split('.');
    let (Some(maj), Some(min), Some(pat), None) =
        (parts.next(), parts.next(), parts.next(), parts.next())
    else {
        return false;
    };
    let (Ok(maj), Ok(min), Ok(pat)) = (maj.parse::<u8>(), min.parse::<u8>(), pat.parse::<u8>())
    else {
        return false;
    };
    (maj, min, pat) >= FW_FULL_VERIFIED
}

/// Enforces the default write gate for firmware compatibility.
/// Allows `FullVerified` (`>= V1.2.4`) and `ReadVerified` (`>= V1.1.9`), or any firmware when
/// `force_unverified` is explicitly set; otherwise fails closed with `CoreError::UnverifiedFirmware`.
pub fn ensure_fw_write_allowed(
    info: &DeviceInfo,
    force_unverified: bool,
) -> Result<FirmwareCompat, CoreError> {
    let compat = evaluate_fw_compat(info);
    if compat.allows_writes_by_default() || force_unverified {
        Ok(compat)
    } else {
        Err(CoreError::UnverifiedFirmware {
            fw: info.firmware_string(),
        })
    }
}

/// Queries `GetDeviceInfo` (`0x0A/0x01`) once, verifies `device_type == 0x03`, and enforces
/// the firmware write gate (`ensure_fw_write_allowed`).
pub fn ensure_device_fw_writable<L: Link>(
    link: &mut L,
    force_unverified: bool,
) -> Result<FirmwareCompat, CoreError> {
    let raw = link.request(AllowedOpcode::GetDeviceInfo, &[])?;
    let info = parse_device_info(&raw)?;
    ensure_fw_write_allowed(&info, force_unverified)
}

/// Parses a 6-byte MAC address from `aa:bb:cc:dd:ee:ff`, `aa-bb-cc-dd-ee-ff`, or `aabbccddeeff`.
pub fn parse_mac_str(input: &str) -> Result<[u8; 6], CoreError> {
    let hex: String = input
        .trim()
        .chars()
        .filter(|c| *c != ':' && *c != '-')
        .collect();
    if hex.len() != 12 || !hex.bytes().all(|b| b.is_ascii_hexdigit()) {
        return Err(CoreError::InvalidValue {
            field: "mac",
            detail: format!("expected 6-byte hex MAC, got '{input}'"),
        });
    }
    let mut out = [0u8; 6];
    for (i, slot) in out.iter_mut().enumerate() {
        let start = i * 2;
        *slot = u8::from_str_radix(&hex[start..start + 2], 16).map_err(|_| {
            CoreError::InvalidValue {
                field: "mac",
                detail: format!("invalid hex byte in '{input}'"),
            }
        })?;
    }
    Ok(out)
}

/// Parses an `#RRGGBB` or `RRGGBB` color string.
pub fn parse_rgb_hex(input: &str) -> Result<[u8; 3], CoreError> {
    let raw = input.trim();
    let hex = raw.strip_prefix('#').unwrap_or(raw);
    if hex.len() != 6 || !hex.bytes().all(|b| b.is_ascii_hexdigit()) {
        return Err(CoreError::InvalidValue {
            field: "color",
            detail: format!("expected #RRGGBB hex color, got '{input}'"),
        });
    }
    let r = u8::from_str_radix(&hex[0..2], 16).map_err(|_| CoreError::InvalidValue {
        field: "color",
        detail: format!("invalid red channel in '{input}'"),
    })?;
    let g = u8::from_str_radix(&hex[2..4], 16).map_err(|_| CoreError::InvalidValue {
        field: "color",
        detail: format!("invalid green channel in '{input}'"),
    })?;
    let b = u8::from_str_radix(&hex[4..6], 16).map_err(|_| CoreError::InvalidValue {
        field: "color",
        detail: format!("invalid blue channel in '{input}'"),
    })?;
    Ok([r, g, b])
}

/// Formats `[r, g, b]` as lowercase `#rrggbb`.
#[must_use]
pub fn format_rgb_hex(rgb: [u8; 3]) -> String {
    format!("#{:02x}{:02x}{:02x}", rgb[0], rgb[1], rgb[2])
}

/// Converts sRGB `[r, g, b]` (`0..=255`) into hardware `HsvLed` (`WireHue 0..=255`, `S/V 0..=100`).
#[must_use]
pub fn rgb_to_hsv_led(rgb: [u8; 3]) -> HsvLed {
    let r = f32::from(rgb[0]) / 255.0;
    let g = f32::from(rgb[1]) / 255.0;
    let b = f32::from(rgb[2]) / 255.0;
    let max = r.max(g).max(b);
    let min = r.min(g).min(b);
    let delta = max - min;

    let h_deg = if delta <= f32::EPSILON {
        0.0
    } else if (max - r).abs() <= f32::EPSILON {
        60.0 * (((g - b) / delta).rem_euclid(6.0))
    } else if (max - g).abs() <= f32::EPSILON {
        60.0 * (((b - r) / delta) + 2.0)
    } else {
        60.0 * (((r - g) / delta) + 4.0)
    };
    let s_pct = if max <= f32::EPSILON {
        0.0
    } else {
        (delta / max) * 100.0
    };
    let v_pct = max * 100.0;

    let deg_u16 = (h_deg.round().clamp(0.0, 359.0)) as u16;
    let s = (s_pct.round().clamp(0.0, 100.0)) as u8;
    let v = (v_pct.round().clamp(0.0, 100.0)) as u8;
    HsvLed {
        h: WireHue::from_degrees_rounded(deg_u16),
        s,
        v,
    }
}

/// Returns `true` when the last 4 bytes of a big-endian `dongle_mac` match a dongle USB serial
/// (case-insensitive, e.g., `02:5a:55:66:77:88` ↔ `55667788`). Always rejects placeholder `000000000001`.
#[must_use]
pub fn dongle_mac_matches_serial(dongle_mac: [u8; 6], serial: &str) -> bool {
    let Some(clean) = normalize_device_id_hint(serial) else {
        return false;
    };
    let suffix = format!(
        "{:02x}{:02x}{:02x}{:02x}",
        dongle_mac[2], dongle_mac[3], dongle_mac[4], dongle_mac[5]
    );
    clean == suffix
}

/// One host-side controller identity entry stored in `fleet.json`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct FleetEntry {
    pub alias: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub slot: Option<u8>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub controller_mac: Option<[u8; 6]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub dongle_mac: Option<[u8; 6]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub usb_serial: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ds4_uniq: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub panel_color: Option<[u8; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub last_fw: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub last_dongle_fw: Option<String>,
    /// Per-controller resting gyroscope bias in milli-LSB (`1000 = 1.000 LSB`).
    /// Host-side only; never written to pad hardware.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gyro_bias_mlsb: Option<[i32; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub notes: Option<String>,
}

impl FleetEntry {
    /// Checks whether `hint` matches this entry's `ds4_uniq`, `controller_mac` (LE or reversed BE),
    /// or `dongle_mac`. Ignores placeholder `000000000001`.
    #[must_use]
    pub fn matches_mac_hint(&self, hint: &str) -> bool {
        let Some(clean) = normalize_device_id_hint(hint) else {
            return false;
        };
        if self
            .ds4_uniq
            .as_deref()
            .and_then(normalize_device_id_hint)
            .is_some_and(|u| u == clean)
        {
            return true;
        }
        let Ok(mac) = parse_mac_str(&clean) else {
            return false;
        };
        if let Some(cmac) = self.controller_mac
            && (cmac == mac || reverse_mac(cmac) == mac)
        {
            return true;
        }
        if let Some(dmac) = self.dongle_mac
            && dmac == mac
        {
            return true;
        }
        false
    }

    /// Checks whether a discovered XInput device matches this entry via `usb_serial`
    /// or the last 4 bytes of `dongle_mac`.
    #[must_use]
    pub fn matches_discovered(&self, dev: &DiscoveredDevice) -> bool {
        let Some(serial) = dev.usb_serial.as_deref().and_then(normalize_device_id_hint) else {
            return false;
        };
        if self
            .usb_serial
            .as_deref()
            .and_then(normalize_device_id_hint)
            .is_some_and(|s| s == serial)
        {
            return true;
        }
        self.dongle_mac
            .is_some_and(|dmac| dongle_mac_matches_serial(dmac, &serial))
    }

    /// Checks whether an alt-mode device matches this entry via `hid_uniq` or `usb_serial`.
    #[must_use]
    pub fn matches_alt_mode(&self, dev: &AltModeDevice) -> bool {
        if let Some(uniq) = dev.hid_uniq.as_deref()
            && self.matches_mac_hint(uniq)
        {
            return true;
        }
        if let Some(serial) = dev.usb_serial.as_deref().and_then(normalize_device_id_hint) {
            if self
                .usb_serial
                .as_deref()
                .and_then(normalize_device_id_hint)
                .is_some_and(|s| s == serial)
            {
                return true;
            }
            if self
                .dongle_mac
                .is_some_and(|dmac| dongle_mac_matches_serial(dmac, &serial))
            {
                return true;
            }
        }
        false
    }
}

/// Validates an optional Multi-SNI tray slot number (`1..=3`).
pub fn validate_slot(slot: u8) -> Result<u8, CoreError> {
    if !(MIN_FLEET_SLOT..=MAX_FLEET_SLOT).contains(&slot) {
        return Err(CoreError::InvalidValue {
            field: "slot",
            detail: format!("slot must be in {MIN_FLEET_SLOT}..={MAX_FLEET_SLOT}, got {slot}"),
        });
    }
    Ok(slot)
}

/// Validates that all assigned `slot` values in a registry are in `1..=3` and unique.
pub fn validate_slot_assignments(entries: &[FleetEntry]) -> Result<(), CoreError> {
    let mut seen: [Option<&str>; 3] = [None, None, None];
    for entry in entries {
        let Some(slot) = entry.slot else {
            continue;
        };
        let valid = validate_slot(slot)?;
        let idx = usize::from(valid - MIN_FLEET_SLOT);
        if let Some(prev_alias) = seen[idx] {
            return Err(CoreError::InvalidValue {
                field: "slot",
                detail: format!(
                    "duplicate slot {valid} assigned to both '{prev_alias}' and '{}'",
                    entry.alias
                ),
            });
        }
        seen[idx] = Some(entry.alias.as_str());
    }
    Ok(())
}

/// Validates a human-facing controller alias (non-empty, `<= 32` chars, printable non-control).
pub fn validate_alias(alias: &str) -> Result<String, CoreError> {
    let trimmed = alias.trim();
    if trimmed.is_empty()
        || trimmed.len() > 32
        || trimmed
            .chars()
            .any(|c| c.is_control() || c == '/' || c == '\\')
    {
        return Err(CoreError::InvalidValue {
            field: "alias",
            detail: format!("invalid fleet alias '{alias}' (1..=32 safe chars, no slashes)"),
        });
    }
    Ok(trimmed.to_owned())
}

/// Host-side registry of known GameSir Super Nova controllers.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct FleetRegistry {
    pub format: String,
    #[serde(default)]
    pub entries: Vec<FleetEntry>,
}

impl Default for FleetRegistry {
    fn default() -> Self {
        Self {
            format: FLEET_FORMAT.to_owned(),
            entries: Vec::new(),
        }
    }
}

impl FleetRegistry {
    /// Returns `$XDG_CONFIG_HOME/supernova-ctl/fleet.json` (or `~/.config/supernova-ctl/fleet.json`).
    #[must_use]
    pub fn default_path() -> PathBuf {
        if let Some(xdg) =
            std::env::var_os("XDG_CONFIG_HOME").filter(|v| Path::new(v).is_absolute())
        {
            return PathBuf::from(xdg).join("supernova-ctl").join("fleet.json");
        }
        if let Some(home) = std::env::var_os("HOME").filter(|v| !v.is_empty()) {
            return PathBuf::from(home)
                .join(".config")
                .join("supernova-ctl")
                .join("fleet.json");
        }
        PathBuf::from(".").join("fleet.json")
    }

    pub fn load_default() -> Result<Self, CoreError> {
        Self::load_at(&Self::default_path())
    }

    /// Loads `fleet.json` with `O_NOFOLLOW | O_CLOEXEC` and bounded size.
    /// Returns an empty default registry when the file does not exist.
    pub fn load_at(path: &Path) -> Result<Self, CoreError> {
        let file = match OpenOptions::new()
            .read(true)
            .custom_flags(libc::O_NOFOLLOW | libc::O_CLOEXEC)
            .open(path)
        {
            Ok(f) => f,
            Err(err) if err.kind() == ErrorKind::NotFound => return Ok(Self::default()),
            Err(source) => {
                return Err(CoreError::Io {
                    context: path.display().to_string(),
                    source,
                });
            }
        };
        let mut buf = Vec::new();
        file.take(u64::try_from(MAX_FLEET_BYTES + 1).unwrap_or(u64::MAX))
            .read_to_end(&mut buf)
            .map_err(|source| CoreError::Io {
                context: path.display().to_string(),
                source,
            })?;
        if buf.len() > MAX_FLEET_BYTES {
            return Err(CoreError::InvalidValue {
                field: "fleet.json",
                detail: format!("file exceeds {MAX_FLEET_BYTES} bytes limit"),
            });
        }
        let parsed: Self = serde_json::from_slice(&buf)?;
        if parsed.format != FLEET_FORMAT {
            return Err(CoreError::InvalidValue {
                field: "fleet.json",
                detail: format!(
                    "unsupported format '{}' (expected '{FLEET_FORMAT}')",
                    parsed.format
                ),
            });
        }
        validate_slot_assignments(&parsed.entries)?;
        for entry in &parsed.entries {
            if let Some(bias) = entry.gyro_bias_mlsb {
                validate_gyro_bias_mlsb(bias)?;
            }
        }
        Ok(parsed)
    }

    /// Atomically performs `load_at` -> `f(&mut reg)` -> `save_at` under an exclusive
    /// cross-process `flock(LOCK_EX)` on sibling `.<filename>.lock` (`O_NOFOLLOW | O_CLOEXEC`, `0o600`).
    /// Creates the `0o700` parent directory BEFORE opening the lockfile.
    /// NEVER unlinks the lockfile (preserves inode identity across concurrent processes).
    /// Skips `save_at` if `f` returns `Err(_)`.
    pub fn modify_at<R>(
        path: &Path,
        f: impl FnOnce(&mut Self) -> Result<R, CoreError>,
    ) -> Result<R, CoreError> {
        let _ = ensure_private_parent(path)?;
        let lock_path = fleet_lock_path(path);
        // INVARIANT: lock ordering — callers must release any hardware `HidLock` before
        // entering `modify_at`/`modify_default`. Never unlink `lock_path`.
        let _lock = HidLock::acquire_timeout_at(&lock_path, FLEET_LOCK_TIMEOUT)?;
        let mut reg = Self::load_at(path)?;
        let out = f(&mut reg)?;
        reg.save_at(path)?;
        Ok(out)
    }

    /// Convenience wrapper around [`Self::modify_at`] targeting [`Self::default_path`].
    pub fn modify_default<R>(
        f: impl FnOnce(&mut Self) -> Result<R, CoreError>,
    ) -> Result<R, CoreError> {
        Self::modify_at(&Self::default_path(), f)
    }

    pub fn save_default(&self) -> Result<(), CoreError> {
        self.save_at(&Self::default_path())
    }

    /// Atomically persists `fleet.json` (`0o600`, `O_NOFOLLOW | O_CLOEXEC`, temp + `fsync` + `rename`).
    pub fn save_at(&self, path: &Path) -> Result<(), CoreError> {
        let parent = ensure_private_parent(path)?;
        let json = serde_json::to_string_pretty(self)?;
        let fname = path
            .file_name()
            .and_then(|n| n.to_str())
            .unwrap_or("fleet.json");
        let seq = TMP_SEQ.fetch_add(1, Ordering::Relaxed);
        let tmp_path = parent.join(format!(".{fname}.tmp.{}.{seq}", std::process::id()));
        let mut file = OpenOptions::new()
            .write(true)
            .create_new(true)
            .custom_flags(libc::O_NOFOLLOW | libc::O_CLOEXEC)
            .mode(0o600)
            .open(&tmp_path)
            .map_err(|source| CoreError::Io {
                context: tmp_path.display().to_string(),
                source,
            })?;
        let write_res = file
            .write_all(json.as_bytes())
            .and_then(|()| file.sync_all());
        drop(file);
        if let Err(source) = write_res {
            let _ = fs::remove_file(&tmp_path);
            return Err(CoreError::Io {
                context: tmp_path.display().to_string(),
                source,
            });
        }
        if let Err(source) = fs::rename(&tmp_path, path) {
            let _ = fs::remove_file(&tmp_path);
            return Err(CoreError::Io {
                context: path.display().to_string(),
                source: io::Error::new(source.kind(), source.to_string()),
            });
        }
        Ok(())
    }

    /// Inserts or replaces an entry matched case-insensitively by `alias`.
    /// Rejects out-of-range `slot` (must be `1..=3`) and duplicate `slot`,
    /// `controller_mac` (LE or reversed BE), `dongle_mac`, or `usb_serial`
    /// already bound to a different alias so ordering cannot shadow devices.
    pub fn upsert(&mut self, mut entry: FleetEntry) -> Result<(), CoreError> {
        entry.alias = validate_alias(&entry.alias)?;
        if let Some(s) = entry.slot {
            entry.slot = Some(validate_slot(s)?);
        }
        if let Some(bias) = entry.gyro_bias_mlsb {
            validate_gyro_bias_mlsb(bias)?;
        }
        entry.usb_serial = entry
            .usb_serial
            .as_deref()
            .and_then(normalize_device_id_hint);
        entry.ds4_uniq = entry.ds4_uniq.as_deref().and_then(normalize_device_id_hint);
        for existing in &self.entries {
            if existing.alias.eq_ignore_ascii_case(&entry.alias) {
                continue;
            }
            if let (Some(new_slot), Some(old_slot)) = (entry.slot, existing.slot)
                && new_slot == old_slot
            {
                return Err(CoreError::InvalidValue {
                    field: "slot",
                    detail: format!(
                        "slot {new_slot} is already bound to alias '{}'",
                        existing.alias
                    ),
                });
            }
            if let (Some(new_cm), Some(old_cm)) = (entry.controller_mac, existing.controller_mac)
                && (new_cm == old_cm || reverse_mac(new_cm) == old_cm)
            {
                return Err(CoreError::InvalidValue {
                    field: "controller_mac",
                    detail: format!(
                        "controller MAC {} is already bound to alias '{}'",
                        format_mac(&new_cm),
                        existing.alias
                    ),
                });
            }
            if let (Some(new_dm), Some(old_dm)) = (entry.dongle_mac, existing.dongle_mac)
                && new_dm == old_dm
            {
                return Err(CoreError::InvalidValue {
                    field: "dongle_mac",
                    detail: format!(
                        "dongle MAC {} is already bound to alias '{}'",
                        format_mac(&new_dm),
                        existing.alias
                    ),
                });
            }
            if let (Some(new_ser), Some(old_ser)) = (
                entry.usb_serial.as_deref(),
                existing
                    .usb_serial
                    .as_deref()
                    .and_then(normalize_device_id_hint),
            ) && new_ser.eq_ignore_ascii_case(&old_ser)
            {
                return Err(CoreError::InvalidValue {
                    field: "usb_serial",
                    detail: format!(
                        "USB serial '{new_ser}' is already bound to alias '{}'",
                        existing.alias
                    ),
                });
            }
        }
        if let Some(slot) = self
            .entries
            .iter_mut()
            .find(|e| e.alias.eq_ignore_ascii_case(&entry.alias))
        {
            *slot = entry;
        } else {
            self.entries.push(entry);
        }
        self.entries.sort_by(|a, b| {
            a.alias
                .to_ascii_lowercase()
                .cmp(&b.alias.to_ascii_lowercase())
        });
        Ok(())
    }

    /// Updates or clears `gyro_bias_mlsb` for `mac` while preserving all other entry fields.
    /// Creates a minimal `pad-<last6hex>` entry only when `bias` is `Some` and `mac` is unknown.
    pub fn set_gyro_bias_for_mac(
        &mut self,
        mac: [u8; 6],
        bias: Option<[i32; 3]>,
    ) -> Result<(), CoreError> {
        if let Some(b) = bias {
            validate_gyro_bias_mlsb(b)?;
        }
        if let Some(existing) = self.entries.iter_mut().find(|e| {
            e.controller_mac
                .is_some_and(|m| m == mac || reverse_mac(m) == mac)
        }) {
            existing.gyro_bias_mlsb = bias;
            return Ok(());
        }
        let Some(b) = bias else {
            return Ok(());
        };
        if mac == [0; 6] {
            return Err(CoreError::InvalidValue {
                field: "controller_mac",
                detail: "cannot persist gyro bias for all-zero MAC".to_owned(),
            });
        }
        let short_alias = format!("pad-{:02x}{:02x}{:02x}", mac[3], mac[4], mac[5]);
        let alias = if self.find_by_alias(&short_alias).is_none() {
            short_alias
        } else {
            let full_alias = format!("pad-{}", mac_hex(&mac));
            if self.find_by_alias(&full_alias).is_none() {
                full_alias
            } else {
                return Err(CoreError::InvalidValue {
                    field: "alias",
                    detail: format!("auto-generated alias '{full_alias}' already in use"),
                });
            }
        };
        self.upsert(FleetEntry {
            alias,
            slot: None,
            controller_mac: Some(mac),
            dongle_mac: None,
            usb_serial: None,
            ds4_uniq: None,
            panel_color: None,
            last_fw: None,
            last_dongle_fw: None,
            gyro_bias_mlsb: Some(b),
            notes: None,
        })
    }

    /// Removes an entry matched case-insensitively by `alias`. Returns `true` if removed.
    pub fn remove(&mut self, alias: &str) -> bool {
        let before = self.entries.len();
        self.entries
            .retain(|e| !e.alias.eq_ignore_ascii_case(alias));
        self.entries.len() != before
    }

    #[must_use]
    pub fn find_by_alias(&self, alias: &str) -> Option<&FleetEntry> {
        let target = alias.trim();
        self.entries
            .iter()
            .find(|e| e.alias.eq_ignore_ascii_case(target))
    }

    #[must_use]
    pub fn find_by_controller_mac(&self, mac: [u8; 6]) -> Option<&FleetEntry> {
        self.entries.iter().find(|e| {
            e.controller_mac
                .is_some_and(|cm| cm == mac || reverse_mac(cm) == mac)
        })
    }

    #[must_use]
    pub fn find_by_dongle_mac(&self, mac: [u8; 6]) -> Option<&FleetEntry> {
        self.entries.iter().find(|e| e.dongle_mac == Some(mac))
    }

    #[must_use]
    pub fn find_by_usb_serial(&self, serial: &str) -> Option<&FleetEntry> {
        let clean = normalize_device_id_hint(serial)?;
        self.entries.iter().find(|e| {
            e.usb_serial
                .as_deref()
                .and_then(normalize_device_id_hint)
                .is_some_and(|s| s == clean)
                || e.dongle_mac
                    .is_some_and(|dmac| dongle_mac_matches_serial(dmac, &clean))
        })
    }

    #[must_use]
    pub fn find_by_ds4_uniq(&self, uniq: &str) -> Option<&FleetEntry> {
        let clean = normalize_device_id_hint(uniq)?;
        self.entries.iter().find(|e| e.matches_mac_hint(&clean))
    }

    #[must_use]
    pub fn match_discovered(&self, dev: &DiscoveredDevice) -> Option<&FleetEntry> {
        self.entries.iter().find(|e| e.matches_discovered(dev))
    }

    #[must_use]
    pub fn match_alt_mode(&self, dev: &AltModeDevice) -> Option<&FleetEntry> {
        self.entries.iter().find(|e| e.matches_alt_mode(dev))
    }

    #[must_use]
    pub fn format_discovered_label(&self, dev: &DiscoveredDevice) -> String {
        let path = dev.hidraw_path.display();
        if let Some(entry) = self.match_discovered(dev) {
            let mac = entry
                .controller_mac
                .as_ref()
                .map(format_mac)
                .or_else(|| entry.dongle_mac.as_ref().map(format_mac))
                .unwrap_or_else(|| "-".to_owned());
            format!("{path} (alias={} mac={mac})", entry.alias)
        } else if let Some(ref ser) = dev.usb_serial {
            format!("{path} (serial={ser})")
        } else {
            format!("{path}")
        }
    }
}

/// Resolves a target XInput device from `devs` using an optional `--device` selector.
///
/// Safety invariant (fail-closed):
/// - Without a selector, `0` devices -> `DeviceNotFound`, `1` device -> unique match,
///   `>= 2` devices -> `AmbiguousDevice` (never guesses which pad to write!).
/// - With a selector, matches by `/dev/hidrawN` or `hidrawN`, `usb_serial`, fleet `alias`,
///   or fleet MAC (`controller_mac` / `dongle_mac` mapped via `usb_serial`).
pub fn resolve_target<'a>(
    devs: &'a [DiscoveredDevice],
    selector: Option<&str>,
    fleet: &FleetRegistry,
) -> Result<&'a DiscoveredDevice, CoreError> {
    if devs.is_empty() {
        return Err(CoreError::DeviceNotFound);
    }

    let Some(raw_sel) = selector else {
        if devs.len() == 1 {
            return Ok(&devs[0]);
        }
        let detail = devs
            .iter()
            .map(|d| fleet.format_discovered_label(d))
            .collect::<Vec<_>>()
            .join(", ");
        return Err(CoreError::AmbiguousDevice {
            detail: format!("{detail} (pass --device <alias|mac|hidraw>)"),
        });
    };

    let sel = raw_sel.trim();
    if sel.is_empty() {
        return Err(CoreError::InvalidValue {
            field: "device",
            detail: "empty --device selector".to_owned(),
        });
    }

    // 1. Direct hidraw path or basename match (`/dev/hidraw5` or `hidraw5`).
    if let Some(dev) = devs.iter().find(|d| {
        d.hidraw_path.to_str() == Some(sel)
            || d.hidraw_path.file_name().and_then(|n| n.to_str()) == Some(sel)
    }) {
        return Ok(dev);
    }

    // 2. Direct USB serial match (ignoring placeholder `000000000001`).
    if let Some(clean_sel) = normalize_device_id_hint(sel) {
        let serial_hits: Vec<&DiscoveredDevice> = devs
            .iter()
            .filter(|d| {
                d.usb_serial
                    .as_deref()
                    .and_then(normalize_device_id_hint)
                    .is_some_and(|s| s == clean_sel)
            })
            .collect();
        match serial_hits.as_slice() {
            [only] => return Ok(only),
            [_, _, ..] => {
                let detail = serial_hits
                    .iter()
                    .map(|d| fleet.format_discovered_label(d))
                    .collect::<Vec<_>>()
                    .join(", ");
                return Err(CoreError::AmbiguousDevice { detail });
            }
            [] => {}
        }
    }

    // 3. Alias match in `fleet.json`.
    if let Some(entry) = fleet.find_by_alias(sel) {
        let hits: Vec<&DiscoveredDevice> = devs
            .iter()
            .filter(|d| entry.matches_discovered(d))
            .collect();
        return match hits.as_slice() {
            [only] => Ok(only),
            [] => Err(CoreError::DeviceNotFound),
            _ => Err(CoreError::AmbiguousDevice {
                detail: hits
                    .iter()
                    .map(|d| fleet.format_discovered_label(d))
                    .collect::<Vec<_>>()
                    .join(", "),
            }),
        };
    }

    // 4. MAC selector match (controller_mac LE/BE, dongle_mac, or ds4_uniq).
    if let Ok(mac) = parse_mac_str(sel) {
        let entry = fleet
            .find_by_controller_mac(mac)
            .or_else(|| fleet.find_by_dongle_mac(mac))
            .or_else(|| fleet.find_by_ds4_uniq(sel));
        if let Some(e) = entry {
            let hits: Vec<&DiscoveredDevice> =
                devs.iter().filter(|d| e.matches_discovered(d)).collect();
            return match hits.as_slice() {
                [only] => Ok(only),
                [] => Err(CoreError::DeviceNotFound),
                _ => Err(CoreError::AmbiguousDevice {
                    detail: hits
                        .iter()
                        .map(|d| fleet.format_discovered_label(d))
                        .collect::<Vec<_>>()
                        .join(", "),
                }),
            };
        }
        // Fallback: match dongle_mac suffix directly against discovered usb_serial.
        let hits: Vec<&DiscoveredDevice> = devs
            .iter()
            .filter(|d| {
                d.usb_serial
                    .as_deref()
                    .is_some_and(|ser| dongle_mac_matches_serial(mac, ser))
            })
            .collect();
        return match hits.as_slice() {
            [only] => Ok(only),
            [] => Err(CoreError::DeviceNotFound),
            _ => Err(CoreError::AmbiguousDevice {
                detail: hits
                    .iter()
                    .map(|d| fleet.format_discovered_label(d))
                    .collect::<Vec<_>>()
                    .join(", "),
            }),
        };
    }

    Err(CoreError::DeviceNotFound)
}

/// Convenience helper returning `mac_hex` string for a device entry when known.
#[must_use]
pub fn entry_mac_hex(entry: &FleetEntry) -> Option<String> {
    entry
        .controller_mac
        .as_ref()
        .or(entry.dongle_mac.as_ref())
        .map(mac_hex)
}

#[cfg(test)]
#[expect(clippy::unwrap_used, reason = "unit test module")]
mod tests {
    use super::*;
    use crate::model::ConnectionKind;
    use crate::safety::PID_DONGLE;
    use crate::transport::AltModeKind;
    use std::os::unix::fs::PermissionsExt;

    fn mk_dev(path: &str, serial: Option<&str>) -> DiscoveredDevice {
        DiscoveredDevice {
            hidraw_path: PathBuf::from(path),
            pid: PID_DONGLE,
            kind: ConnectionKind::Dongle24Ghz,
            usb_serial: serial.map(str::to_owned),
            usb_phys: None,
        }
    }

    fn mk_info(major: u8, minor: u8, patch: u8) -> DeviceInfo {
        DeviceInfo {
            device_type: 3,
            fw_major: major,
            fw_minor: minor,
            fw_patch: patch,
            mac: [0x02, 0x11, 0x22, 0x33, 0x44, 0x02],
            battery_percent: Some(75),
            charging: false,
            theme_id: 0,
        }
    }

    fn mk_registry() -> FleetRegistry {
        let mut reg = FleetRegistry::default();
        reg.upsert(FleetEntry {
            alias: "PadAlpha".to_owned(),
            slot: None,
            controller_mac: Some([0x02, 0x11, 0x22, 0x33, 0x44, 0x01]),
            dongle_mac: Some([0x02, 0x5a, 0x11, 0x22, 0x33, 0x44]),
            usb_serial: Some("11223344".to_owned()),
            ds4_uniq: Some("02:aa:bb:cc:dd:01".to_owned()),
            panel_color: Some([0x00, 0xaa, 0xff]),
            last_fw: Some("V1.2.4".to_owned()),
            last_dongle_fw: None,
            gyro_bias_mlsb: None,
            notes: None,
        })
        .unwrap();
        reg.upsert(FleetEntry {
            alias: "PadBeta".to_owned(),
            slot: None,
            controller_mac: Some([0x02, 0x11, 0x22, 0x33, 0x44, 0x02]),
            dongle_mac: Some([0x02, 0x5a, 0x55, 0x66, 0x77, 0x88]),
            usb_serial: Some("55667788".to_owned()),
            ds4_uniq: Some("02:44:33:22:11:02".to_owned()),
            panel_color: Some([0x00, 0xff, 0x88]),
            last_fw: Some("V1.1.9".to_owned()),
            last_dongle_fw: Some("0250917A".to_owned()),
            gyro_bias_mlsb: None,
            notes: None,
        })
        .unwrap();
        reg
    }

    #[test]
    fn evaluate_fw_compat_thresholds() {
        assert_eq!(
            evaluate_fw_compat(&mk_info(1, 2, 4)),
            FirmwareCompat::FullVerified
        );
        assert_eq!(
            evaluate_fw_compat(&mk_info(1, 3, 0)),
            FirmwareCompat::FullVerified
        );
        assert_eq!(
            evaluate_fw_compat(&mk_info(2, 0, 0)),
            FirmwareCompat::FullVerified
        );
        assert_eq!(
            evaluate_fw_compat(&mk_info(1, 1, 9)),
            FirmwareCompat::ReadVerified
        );
        assert_eq!(
            evaluate_fw_compat(&mk_info(1, 2, 3)),
            FirmwareCompat::ReadVerified
        );
        assert_eq!(
            evaluate_fw_compat(&mk_info(1, 1, 8)),
            FirmwareCompat::UnverifiedOlder
        );
        assert_eq!(
            evaluate_fw_compat(&mk_info(1, 0, 5)),
            FirmwareCompat::UnverifiedOlder
        );
        assert!(FirmwareCompat::FullVerified.allows_writes_by_default());
        assert!(FirmwareCompat::ReadVerified.allows_writes_by_default());
        assert!(!FirmwareCompat::UnverifiedOlder.allows_writes_by_default());
        assert!(
            FirmwareCompat::FullVerified
                .warning_message("V1.2.4")
                .is_none()
        );
        assert!(
            FirmwareCompat::ReadVerified
                .warning_message("V1.1.9")
                .is_some()
        );
        assert!(
            FirmwareCompat::UnverifiedOlder
                .warning_message("V1.0.5")
                .is_some()
        );
    }

    #[test]
    fn is_fw_string_full_verified_matches_thresholds() {
        assert!(is_fw_string_full_verified("V1.2.4"));
        assert!(is_fw_string_full_verified("v1.2.4"));
        assert!(is_fw_string_full_verified("1.2.4"));
        assert!(is_fw_string_full_verified(" V1.2.5 "));
        assert!(is_fw_string_full_verified("V1.3.0"));
        assert!(is_fw_string_full_verified("V2.0.0"));
        assert!(!is_fw_string_full_verified("V1.2.3"));
        assert!(!is_fw_string_full_verified("V1.1.9"));
        assert!(!is_fw_string_full_verified("V1.0.5"));
        assert!(!is_fw_string_full_verified("V0.9.9"));
        assert!(!is_fw_string_full_verified("V1.2"));
        assert!(!is_fw_string_full_verified("V1.2.4.1"));
        assert!(!is_fw_string_full_verified("invalid"));
        assert!(!is_fw_string_full_verified(""));
    }

    #[test]
    fn resolve_target_handles_single_ambiguous_alias_mac_and_hidraw() {
        let reg = mk_registry();
        let d1 = mk_dev("/dev/hidraw5", Some("11223344"));
        let d2 = mk_dev("/dev/hidraw7", Some("55667788"));

        // Empty list fails with DeviceNotFound.
        assert!(matches!(
            resolve_target(&[], None, &reg),
            Err(CoreError::DeviceNotFound)
        ));
        // Single device works without selector.
        assert_eq!(
            resolve_target(std::slice::from_ref(&d1), None, &reg)
                .unwrap()
                .hidraw_path,
            PathBuf::from("/dev/hidraw5")
        );
        // Two devices without selector MUST fail closed with AmbiguousDevice.
        let both = [d1.clone(), d2.clone()];
        let err = resolve_target(&both, None, &reg).unwrap_err();
        assert!(matches!(err, CoreError::AmbiguousDevice { .. }));
        assert!(err.to_string().contains("PadAlpha"));
        assert!(err.to_string().contains("PadBeta"));

        // Alias match is case-insensitive.
        assert_eq!(
            resolve_target(&both, Some("padbeta"), &reg)
                .unwrap()
                .hidraw_path,
            PathBuf::from("/dev/hidraw7")
        );
        // MAC match works for LE controller_mac, BE reversed controller_mac, dongle_mac, and ds4_uniq.
        assert_eq!(
            resolve_target(&both, Some("02:11:22:33:44:02"), &reg)
                .unwrap()
                .hidraw_path,
            PathBuf::from("/dev/hidraw7")
        );
        assert_eq!(
            resolve_target(&both, Some("02:44:33:22:11:02"), &reg)
                .unwrap()
                .hidraw_path,
            PathBuf::from("/dev/hidraw7")
        );
        assert_eq!(
            resolve_target(&both, Some("02:5a:11:22:33:44"), &reg)
                .unwrap()
                .hidraw_path,
            PathBuf::from("/dev/hidraw5")
        );
        assert_eq!(
            resolve_target(&both, Some("02:aa:bb:cc:dd:01"), &reg)
                .unwrap()
                .hidraw_path,
            PathBuf::from("/dev/hidraw5")
        );
        // Direct hidraw path and basename match.
        assert_eq!(
            resolve_target(&both, Some("/dev/hidraw5"), &reg)
                .unwrap()
                .hidraw_path,
            PathBuf::from("/dev/hidraw5")
        );
        assert_eq!(
            resolve_target(&both, Some("hidraw7"), &reg)
                .unwrap()
                .hidraw_path,
            PathBuf::from("/dev/hidraw7")
        );
        // Placeholder serial never matches.
        assert!(matches!(
            resolve_target(&both, Some(PLACEHOLDER_SERIAL), &reg),
            Err(CoreError::DeviceNotFound)
        ));
        // Duplicate serial triggers AmbiguousDevice.
        let dup_serial = [
            mk_dev("/dev/hidraw5", Some("55667788")),
            mk_dev("/dev/hidraw7", Some("55667788")),
        ];
        assert!(matches!(
            resolve_target(&dup_serial, Some("55667788"), &reg),
            Err(CoreError::AmbiguousDevice { .. })
        ));
        assert!(matches!(
            resolve_target(&dup_serial, Some("padbeta"), &reg),
            Err(CoreError::AmbiguousDevice { .. })
        ));
        // Unknown MAC fallback matches dongle_mac suffix directly against usb_serial.
        assert_eq!(
            resolve_target(
                std::slice::from_ref(&d2),
                Some("00:00:55:66:77:88"),
                &FleetRegistry::default()
            )
            .unwrap()
            .hidraw_path,
            PathBuf::from("/dev/hidraw7")
        );
        // Alias / MAC known in fleet but not currently attached -> DeviceNotFound.
        assert!(matches!(
            resolve_target(std::slice::from_ref(&d1), Some("padbeta"), &reg),
            Err(CoreError::DeviceNotFound)
        ));
        assert!(matches!(
            resolve_target(std::slice::from_ref(&d1), Some("02:11:22:33:44:02"), &reg),
            Err(CoreError::DeviceNotFound)
        ));
        // Invalid MAC (12 non-hex chars) fails cleanly.
        assert!(parse_mac_str("zz:bb:cc:dd:ee:ff").is_err());
        assert!(parse_mac_str("11:22:33").is_err());
        // Empty selector rejected.
        assert!(matches!(
            resolve_target(&both, Some("   "), &reg),
            Err(CoreError::InvalidValue { .. })
        ));
    }

    #[test]
    fn alt_mode_matching_reverses_le_mac_and_ignores_placeholder() {
        let reg = mk_registry();
        let ds4_beta = AltModeDevice {
            hidraw_path: PathBuf::from("/dev/hidraw8"),
            vid: 0x054c,
            pid: 0x09cc,
            kind: AltModeKind::Ds4,
            hid_uniq: Some("02:44:33:22:11:02".to_owned()),
            usb_serial: None,
        };
        assert_eq!(reg.match_alt_mode(&ds4_beta).unwrap().alias, "PadBeta");

        let sw_placeholder = AltModeDevice {
            hidraw_path: PathBuf::from("/dev/hidraw9"),
            vid: 0x057e,
            pid: 0x2009,
            kind: AltModeKind::SwitchPro,
            hid_uniq: None,
            usb_serial: Some(PLACEHOLDER_SERIAL.to_owned()),
        };
        assert!(reg.match_alt_mode(&sw_placeholder).is_none());
    }

    #[test]
    fn fleet_registry_atomic_save_load_0600_and_rejects_symlink() {
        let seq = TMP_SEQ.fetch_add(1, Ordering::Relaxed);
        let dir =
            std::env::temp_dir().join(format!("supernova-fleet-io-{}-{seq}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        let path = dir.join("fleet.json");

        // Missing file loads cleanly as empty default.
        let empty = FleetRegistry::load_at(&path).unwrap();
        assert!(empty.entries.is_empty());

        let mut reg = mk_registry();
        reg.save_at(&path).unwrap();
        let mode = fs::metadata(&path).unwrap().permissions().mode() & 0o777;
        assert_eq!(mode, 0o600);

        let loaded = FleetRegistry::load_at(&path).unwrap();
        assert_eq!(loaded, reg);

        assert!(reg.remove("padalpha"));
        assert!(!reg.remove("nonexistent"));
        assert_eq!(reg.entries.len(), 1);

        // Symlink MUST be rejected (`O_NOFOLLOW`).
        let sym = dir.join("fleet-link.json");
        std::os::unix::fs::symlink(&path, &sym).unwrap();
        assert!(FleetRegistry::load_at(&sym).is_err());

        // Out-of-range and duplicate slots in hand-edited fleet.json MUST be rejected on load.
        let bad_range = dir.join("fleet-bad-slot.json");
        fs::write(
            &bad_range,
            r#"{"format":"supernova-fleet/1","entries":[{"alias":"PadAlpha","slot":4}]}"#,
        )
        .unwrap();
        assert!(FleetRegistry::load_at(&bad_range).is_err());

        let zero_slot = dir.join("fleet-zero-slot.json");
        fs::write(
            &zero_slot,
            r#"{"format":"supernova-fleet/1","entries":[{"alias":"PadAlpha","slot":0}]}"#,
        )
        .unwrap();
        assert!(FleetRegistry::load_at(&zero_slot).is_err());

        let dup_slot = dir.join("fleet-dup-slot.json");
        fs::write(
            &dup_slot,
            r#"{"format":"supernova-fleet/1","entries":[{"alias":"PadAlpha","slot":2},{"alias":"PadBeta","slot":2}]}"#,
        )
        .unwrap();
        assert!(FleetRegistry::load_at(&dup_slot).is_err());

        let ok_slots = dir.join("fleet-ok-slots.json");
        fs::write(
            &ok_slots,
            r#"{"format":"supernova-fleet/1","entries":[{"alias":"PadAlpha","slot":1},{"alias":"PadBeta","slot":3},{"alias":"PadGamma"}]}"#,
        )
        .unwrap();
        assert_eq!(FleetRegistry::load_at(&ok_slots).unwrap().entries.len(), 3);

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn rgb_hex_and_hsv_conversion_bounds() {
        assert_eq!(parse_rgb_hex("#ff0000").unwrap(), [255, 0, 0]);
        assert_eq!(parse_rgb_hex("00aaff").unwrap(), [0, 0xaa, 0xff]);
        assert!(parse_rgb_hex("#12345").is_err());
        assert_eq!(format_rgb_hex([0, 0xaa, 0xff]), "#00aaff");

        let red = rgb_to_hsv_led([255, 0, 0]);
        assert_eq!(red.h.0, 0);
        assert_eq!(red.s, 100);
        assert_eq!(red.v, 100);

        let black = rgb_to_hsv_led([0, 0, 0]);
        assert_eq!(black.s, 0);
        assert_eq!(black.v, 0);

        let blue = rgb_to_hsv_led([0, 0, 255]);
        assert_eq!(blue.h.to_degrees_rounded(), 240);
        assert_eq!(blue.s, 100);
        assert_eq!(blue.v, 100);

        // Non-primary RGB values exercising red/green/blue-dominant HSV branches + saturation/value.
        let orange = rgb_to_hsv_led([200, 100, 50]); // R max: h=20°, s=75%, v=78%
        assert_eq!(orange.h.to_degrees_rounded(), 20);
        assert_eq!(orange.s, 75);
        assert_eq!(orange.v, 78);

        let mint = rgb_to_hsv_led([50, 200, 100]); // G max: h=140°, s=75%, v=78%
        assert_eq!(mint.h.to_degrees_rounded(), 140);
        assert_eq!(mint.s, 75);
        assert_eq!(mint.v, 78);

        let steel = rgb_to_hsv_led([50, 100, 200]); // B max: h=220°, s=75%, v=78%
        assert_eq!(steel.h.to_degrees_rounded(), 220);
        assert_eq!(steel.s, 75);
        assert_eq!(steel.v, 78);

        let red_wrap = rgb_to_hsv_led([200, 50, 100]); // R max, g < b -> wrap: h=340°
        assert_eq!(red_wrap.h.to_degrees_rounded(), 340);
        assert_eq!(red_wrap.s, 75);
        assert_eq!(red_wrap.v, 78);
    }

    #[test]
    fn dongle_mac_matches_last_four_bytes_only() {
        let mac = [0x02, 0x5a, 0x55, 0x66, 0x77, 0x8b];
        assert!(dongle_mac_matches_serial(mac, "5566778B"));
        assert!(dongle_mac_matches_serial(mac, "5566778b"));
        assert!(!dongle_mac_matches_serial(mac, "11223344"));
        assert!(!dongle_mac_matches_serial(mac, PLACEHOLDER_SERIAL));
    }

    #[test]
    fn validate_alias_rejects_empty_and_slashes() {
        assert!(validate_alias("PadAlpha").is_ok());
        assert!(validate_alias(&"a".repeat(32)).is_ok());
        assert!(validate_alias("  ").is_err());
        assert!(validate_alias("a/b").is_err());
        assert!(validate_alias("a\\b").is_err());
        assert!(validate_alias("a\nb").is_err());
        assert!(validate_alias(&"a".repeat(33)).is_err());
    }

    #[test]
    fn upsert_rejects_duplicate_hardware_bindings_across_aliases() {
        let mut reg = FleetRegistry::default();
        let pad_mac = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66];
        let dongle_mac = [0x02, 0x5a, 0xaa, 0xbb, 0xcc, 0xdd];
        reg.upsert(FleetEntry {
            alias: "PadAlpha".to_owned(),
            slot: None,
            controller_mac: Some(pad_mac),
            dongle_mac: Some(dongle_mac),
            usb_serial: Some("aabbccdd".to_owned()),
            ds4_uniq: None,
            panel_color: None,
            last_fw: None,
            last_dongle_fw: None,
            gyro_bias_mlsb: None,
            notes: None,
        })
        .expect("initial insert ok");

        // Same controller_mac (direct and reversed BE/LE) under a different alias fails.
        let err_cm = reg
            .upsert(FleetEntry {
                alias: "PadBeta".to_owned(),
                slot: None,
                controller_mac: Some(pad_mac),
                dongle_mac: None,
                usb_serial: None,
                ds4_uniq: None,
                panel_color: None,
                last_fw: None,
                last_dongle_fw: None,
                gyro_bias_mlsb: None,
                notes: None,
            })
            .expect_err("duplicate controller_mac rejected");
        assert!(err_cm.to_string().contains("PadAlpha"));

        let err_rev = reg
            .upsert(FleetEntry {
                alias: "PadBeta".to_owned(),
                slot: None,
                controller_mac: Some(reverse_mac(pad_mac)),
                dongle_mac: None,
                usb_serial: None,
                ds4_uniq: None,
                panel_color: None,
                last_fw: None,
                last_dongle_fw: None,
                gyro_bias_mlsb: None,
                notes: None,
            })
            .expect_err("reversed controller_mac rejected");
        assert!(err_rev.to_string().contains("PadAlpha"));

        // Same dongle_mac under a different alias fails.
        let err_dm = reg
            .upsert(FleetEntry {
                alias: "PadBeta".to_owned(),
                slot: None,
                controller_mac: None,
                dongle_mac: Some(dongle_mac),
                usb_serial: None,
                ds4_uniq: None,
                panel_color: None,
                last_fw: None,
                last_dongle_fw: None,
                gyro_bias_mlsb: None,
                notes: None,
            })
            .expect_err("duplicate dongle_mac rejected");
        assert!(err_dm.to_string().contains("PadAlpha"));

        // Same usb_serial (case-insensitive) under a different alias fails.
        let err_ser = reg
            .upsert(FleetEntry {
                alias: "PadBeta".to_owned(),
                slot: None,
                controller_mac: None,
                dongle_mac: None,
                usb_serial: Some("AABBCCDD".to_owned()),
                ds4_uniq: None,
                panel_color: None,
                last_fw: None,
                last_dongle_fw: None,
                gyro_bias_mlsb: None,
                notes: None,
            })
            .expect_err("duplicate usb_serial rejected");
        assert!(err_ser.to_string().contains("PadAlpha"));

        // Updating the same alias (case-insensitive) in place is allowed.
        reg.upsert(FleetEntry {
            alias: "padalpha".to_owned(),
            slot: None,
            controller_mac: Some(pad_mac),
            dongle_mac: Some(dongle_mac),
            usb_serial: Some("AABBCCDD".to_owned()),
            ds4_uniq: None,
            panel_color: Some([10, 20, 30]),
            last_fw: Some("V1.2.4".to_owned()),
            last_dongle_fw: None,
            gyro_bias_mlsb: None,
            notes: None,
        })
        .expect("in-place update allowed");
        assert_eq!(reg.entries.len(), 1);
        assert_eq!(reg.entries[0].panel_color, Some([10, 20, 30]));
    }

    #[test]
    fn upsert_validates_slot_range_and_rejects_duplicate_slots() {
        let mut reg = FleetRegistry::default();
        let mk = |alias: &str, slot: Option<u8>| FleetEntry {
            alias: alias.to_owned(),
            slot,
            controller_mac: None,
            dongle_mac: None,
            usb_serial: None,
            ds4_uniq: None,
            panel_color: None,
            last_fw: None,
            last_dongle_fw: None,
            gyro_bias_mlsb: None,
            notes: None,
        };

        assert!(validate_slot(1).is_ok());
        assert!(validate_slot(2).is_ok());
        assert!(validate_slot(3).is_ok());
        for bad in [0, 4, 255] {
            assert!(validate_slot(bad).is_err(), "slot {bad} must fail");
            assert!(
                reg.upsert(mk("PadAlpha", Some(bad))).is_err(),
                "upsert slot {bad} must fail"
            );
        }
        assert!(reg.entries.is_empty());

        reg.upsert(mk("PadAlpha", Some(1))).expect("slot 1 ok");
        reg.upsert(mk("PadBeta", Some(2))).expect("slot 2 ok");
        reg.upsert(mk("PadGamma", Some(3))).expect("slot 3 ok");
        reg.upsert(mk("PadDelta", None)).expect("slot None ok");
        reg.upsert(mk("PadEpsilon", None))
            .expect("multiple None slots allowed");

        let dup = reg
            .upsert(mk("PadZeta", Some(2)))
            .expect_err("duplicate slot 2 rejected");
        assert!(dup.to_string().contains("PadBeta"));
        assert!(dup.to_string().contains("slot 2"));

        // Case-insensitive in-place update preserving own slot is allowed.
        reg.upsert(mk("padbeta", Some(2)))
            .expect("same alias keeping own slot ok");

        // Backward-compatible serde: missing `slot` deserializes to None and omits on write.
        let raw_legacy = r#"{"format":"supernova-fleet/1","entries":[{"alias":"PadAlpha"}]}"#;
        let parsed: FleetRegistry = serde_json::from_str(raw_legacy).expect("legacy parse");
        assert_eq!(parsed.entries[0].slot, None);
        let serialized = serde_json::to_string(&parsed).expect("serialize");
        assert!(!serialized.contains("\"slot\""));
        let with_slot = serde_json::to_string(&reg).expect("serialize with slots");
        assert!(with_slot.contains("\"slot\":1"));
        assert!(with_slot.contains("\"slot\":2"));
        assert!(with_slot.contains("\"slot\":3"));
    }

    #[test]
    fn ensure_fw_write_allowed_gates_unverified_older_unless_forced() {
        assert_eq!(
            ensure_fw_write_allowed(&mk_info(1, 2, 4), false).expect("full verified"),
            FirmwareCompat::FullVerified
        );
        assert_eq!(
            ensure_fw_write_allowed(&mk_info(1, 1, 9), false).expect("read verified"),
            FirmwareCompat::ReadVerified
        );
        let err = ensure_fw_write_allowed(&mk_info(1, 1, 8), false)
            .expect_err("unverified older blocked by default");
        assert!(matches!(err, CoreError::UnverifiedFirmware { ref fw } if fw == "V1.1.8"));
        assert!(err.to_string().contains("--force-unverified-fw"));
        assert_eq!(
            ensure_fw_write_allowed(&mk_info(1, 1, 8), true).expect("forced ok"),
            FirmwareCompat::UnverifiedOlder
        );
    }

    #[test]
    fn ensure_device_fw_writable_checks_device_info_round_trip() {
        struct MockInfoLink(Vec<u8>);
        impl Link for MockInfoLink {
            fn connection_kind(&self) -> crate::model::ConnectionKind {
                crate::model::ConnectionKind::Dongle24Ghz
            }
            fn request(
                &mut self,
                opcode: AllowedOpcode,
                _payload: &[u8],
            ) -> Result<Vec<u8>, CoreError> {
                assert_eq!(opcode, AllowedOpcode::GetDeviceInfo);
                Ok(self.0.clone())
            }
            fn read_raw_report(
                &mut self,
                _timeout: std::time::Duration,
            ) -> Result<Option<[u8; crate::protocol::IN_REPORT_LEN]>, CoreError> {
                Ok(None)
            }
        }

        // Valid T4NPro V1.1.8 (minor=1, packed patch=18 -> 0x12).
        let mut raw = vec![0x03, 0x01, 0x12, 0x50, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06];
        raw.resize(12, 0);
        let mut link = MockInfoLink(raw.clone());
        assert!(matches!(
            ensure_device_fw_writable(&mut link, false),
            Err(CoreError::UnverifiedFirmware { .. })
        ));
        assert_eq!(
            ensure_device_fw_writable(&mut link, true).expect("forced"),
            FirmwareCompat::UnverifiedOlder
        );
        // Reject wrong device_type even if force_unverified is true.
        raw[0] = 0x02;
        let mut wrong_link = MockInfoLink(raw);
        assert!(matches!(
            ensure_device_fw_writable(&mut wrong_link, true),
            Err(CoreError::UnexpectedDeviceType { found: 0x02 })
        ));
    }

    #[test]
    fn gyro_bias_mlsb_persists_per_mac_and_validates_bounds() {
        let mut reg = mk_registry();
        let pad_alpha_mac = [0x02, 0x11, 0x22, 0x33, 0x44, 0x01];
        reg.set_gyro_bias_for_mac(reverse_mac(pad_alpha_mac), Some([-9_520, 22_800, 4_850]))
            .expect("update existing entry via reversed MAC");
        let entry = reg.find_by_alias("PadAlpha").expect("alpha still exists");
        assert_eq!(entry.gyro_bias_mlsb, Some([-9_520, 22_800, 4_850]));
        assert_eq!(entry.panel_color, Some([0x00, 0xaa, 0xff]));

        // Clearing unknown MAC is a no-op (no stray entry created).
        let unknown_mac = [0x02, 0xaa, 0xbb, 0x12, 0x34, 0x56];
        reg.set_gyro_bias_for_mac(unknown_mac, None)
            .expect("clear unknown no-op");
        assert!(reg.find_by_controller_mac(unknown_mac).is_none());

        // Setting bias for unknown MAC creates a minimal pad-<last6hex> entry.
        reg.set_gyro_bias_for_mac(unknown_mac, Some([-22_130, 5_510, -5_270]))
            .expect("create minimal entry");
        let created = reg.find_by_alias("pad-123456").expect("created alias");
        assert_eq!(created.gyro_bias_mlsb, Some([-22_130, 5_510, -5_270]));

        // All-zero MAC is rejected; colliding last-3-byte MAC falls back to full 12-hex alias.
        assert!(reg.set_gyro_bias_for_mac([0; 6], Some([10, 0, 0])).is_err());
        let colliding_mac = [0x02, 0xcc, 0xdd, 0x12, 0x34, 0x56];
        reg.set_gyro_bias_for_mac(colliding_mac, Some([1_000, 2_000, 3_000]))
            .expect("collision falls back to full hex alias");
        assert_eq!(
            reg.find_by_alias("pad-123456")
                .and_then(|e| e.gyro_bias_mlsb),
            Some([-22_130, 5_510, -5_270])
        );
        assert_eq!(
            reg.find_by_alias("pad-02ccdd123456")
                .and_then(|e| e.gyro_bias_mlsb),
            Some([1_000, 2_000, 3_000])
        );

        // Out-of-range bias is rejected by both setter and loader.
        assert!(
            reg.set_gyro_bias_for_mac(pad_alpha_mac, Some([500_001, 0, 0]))
                .is_err()
        );
        let dir = std::env::temp_dir().join(format!("supernova-fleet-bias-{}", std::process::id()));
        let path = dir.join("fleet.json");
        reg.save_at(&path).expect("save fleet");
        let loaded = FleetRegistry::load_at(&path).expect("load fleet");
        assert_eq!(
            loaded
                .find_by_alias("PadAlpha")
                .and_then(|e| e.gyro_bias_mlsb),
            Some([-9_520, 22_800, 4_850])
        );
        let bad_json = serde_json::json!({
            "format": FLEET_FORMAT,
            "entries": [{ "alias": "Bad", "gyro_bias_mlsb": [600000, 0, 0] }]
        });
        fs::write(&path, bad_json.to_string()).expect("write bad json");
        assert!(FleetRegistry::load_at(&path).is_err());
        let _ = fs::remove_dir_all(&dir);
    }

    fn temp_fleet_test_dir(label: &str) -> PathBuf {
        let seq = TMP_SEQ.fetch_add(1, Ordering::Relaxed);
        std::env::temp_dir().join(format!(
            "supernova-fleet-{label}-{}-{seq}",
            std::process::id()
        ))
    }

    #[test]
    fn fleet_lock_path_uses_hidden_sibling_dotfile() {
        assert_eq!(
            fleet_lock_path(Path::new("/tmp/cfg/custom.json")),
            PathBuf::from("/tmp/cfg/.custom.json.lock")
        );
        assert_eq!(
            fleet_lock_path(Path::new("fleet.json")),
            PathBuf::from("./.fleet.json.lock")
        );
        assert_eq!(
            fleet_lock_path(Path::new("/tmp/cfg/fleet.json")),
            PathBuf::from("/tmp/cfg/.fleet.json.lock")
        );
    }

    #[test]
    fn modify_at_creates_private_parent_dir_and_0600_files() {
        use std::os::unix::fs::PermissionsExt;

        let root = temp_fleet_test_dir("mkdir");
        let _ = fs::remove_dir_all(&root);
        let nested = root.join("sub").join("cfg");
        let path = nested.join("fleet.json");
        let lock_path = fleet_lock_path(&path);

        let returned = FleetRegistry::modify_at(&path, |reg| {
            reg.upsert(FleetEntry {
                alias: "FreshPad".to_owned(),
                slot: Some(1),
                controller_mac: Some([0x02, 0xaa, 0xbb, 0xcc, 0xdd, 0x01]),
                dongle_mac: None,
                usb_serial: None,
                ds4_uniq: None,
                panel_color: None,
                last_fw: None,
                last_dongle_fw: None,
                gyro_bias_mlsb: None,
                notes: None,
            })?;
            Ok("FreshPad".to_owned())
        })
        .expect("modify_at on fresh missing dir");
        assert_eq!(returned, "FreshPad");
        assert_eq!(
            fs::metadata(&nested)
                .expect("nested meta")
                .permissions()
                .mode()
                & 0o777,
            0o700
        );
        assert_eq!(
            fs::metadata(&path).expect("json meta").permissions().mode() & 0o777,
            0o600
        );
        assert_eq!(
            fs::metadata(&lock_path)
                .expect("lock meta")
                .permissions()
                .mode()
                & 0o777,
            0o600
        );
        assert!(
            FleetRegistry::load_at(&path)
                .expect("load")
                .find_by_alias("FreshPad")
                .is_some()
        );
        let _ = fs::remove_dir_all(&root);
    }

    #[test]
    fn modify_at_skips_save_on_closure_error() {
        let dir = temp_fleet_test_dir("skip-save");
        let _ = fs::remove_dir_all(&dir);
        let path = dir.join("fleet.json");

        FleetRegistry::modify_at(&path, |reg| {
            reg.upsert(FleetEntry {
                alias: "Original".to_owned(),
                slot: Some(1),
                controller_mac: Some([0x02, 0x10, 0x20, 0x30, 0x40, 0x01]),
                dongle_mac: None,
                usb_serial: None,
                ds4_uniq: None,
                panel_color: None,
                last_fw: None,
                last_dongle_fw: None,
                gyro_bias_mlsb: None,
                notes: Some("keep".to_owned()),
            })
        })
        .expect("seed fleet");

        let orig_bytes = fs::read(&path).expect("read original bytes");
        let orig_mtime = fs::metadata(&path)
            .expect("meta")
            .modified()
            .expect("mtime");
        std::thread::sleep(Duration::from_millis(25));

        let err = FleetRegistry::modify_at(&path, |reg| {
            reg.remove("Original");
            Err::<(), _>(CoreError::InvalidValue {
                field: "test",
                detail: "abort".to_owned(),
            })
        })
        .expect_err("closure error must propagate");
        assert!(matches!(err, CoreError::InvalidValue { field: "test", .. }));
        assert_eq!(fs::read(&path).expect("read after err"), orig_bytes);
        assert_eq!(
            fs::metadata(&path)
                .expect("meta after err")
                .modified()
                .expect("mtime after err"),
            orig_mtime
        );
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn modify_at_serializes_concurrent_threads_and_keeps_lock_inode() {
        use std::os::unix::fs::MetadataExt;
        use std::sync::{Arc, Barrier};

        let dir = temp_fleet_test_dir("contention");
        let _ = fs::remove_dir_all(&dir);
        let path = Arc::new(dir.join("fleet.json"));
        let lock_path = fleet_lock_path(&path);

        // Seed so lockfile exists before threads start and its inode can be tracked.
        FleetRegistry::modify_at(&path, |_| Ok(())).expect("seed");
        let initial_ino = fs::metadata(&lock_path).expect("lock meta").ino();

        let barrier = Arc::new(Barrier::new(8));
        let handles: Vec<_> = (0u8..8)
            .map(|i| {
                let path = Arc::clone(&path);
                let barrier = Arc::clone(&barrier);
                std::thread::spawn(move || {
                    barrier.wait();
                    if i < 4 {
                        let alias = format!("Pad-{i}");
                        let mac = [0x02, 0xaa, 0x00, 0x00, 0x01, i];
                        FleetRegistry::modify_at(&path, |reg| {
                            reg.upsert(FleetEntry {
                                alias,
                                slot: None,
                                controller_mac: Some(mac),
                                dongle_mac: None,
                                usb_serial: None,
                                ds4_uniq: None,
                                panel_color: None,
                                last_fw: None,
                                last_dongle_fw: None,
                                gyro_bias_mlsb: None,
                                notes: Some(format!("note-{i}")),
                            })
                        })
                        .expect("concurrent upsert");
                    } else {
                        let mac = [0x02, 0xbb, 0x00, 0x00, 0x02, i];
                        let bias = [i32::from(i) * 100, -i32::from(i) * 50, i32::from(i) * 10];
                        FleetRegistry::modify_at(&path, |reg| {
                            reg.set_gyro_bias_for_mac(mac, Some(bias))
                        })
                        .expect("concurrent bias");
                    }
                })
            })
            .collect();
        for h in handles {
            h.join().expect("thread join");
        }

        let final_ino = fs::metadata(&lock_path).expect("lock meta after").ino();
        assert_eq!(initial_ino, final_ino, "lockfile must never be unlinked");

        let loaded = FleetRegistry::load_at(&path).expect("load final fleet");
        assert_eq!(loaded.entries.len(), 8);
        for i in 0u8..4 {
            let entry = loaded
                .find_by_alias(&format!("Pad-{i}"))
                .expect("upsert preserved");
            assert_eq!(entry.notes.as_deref(), Some(format!("note-{i}").as_str()));
        }
        for i in 4u8..8 {
            let mac = [0x02, 0xbb, 0x00, 0x00, 0x02, i];
            let bias = [i32::from(i) * 100, -i32::from(i) * 50, i32::from(i) * 10];
            let entry = loaded.find_by_controller_mac(mac).expect("bias preserved");
            assert_eq!(entry.gyro_bias_mlsb, Some(bias));
        }
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn modify_at_times_out_with_device_busy() {
        let dir = temp_fleet_test_dir("timeout");
        let _ = fs::remove_dir_all(&dir);
        let path = dir.join("fleet.json");
        let _ = ensure_private_parent(&path).expect("create parent");
        let lock_path = fleet_lock_path(&path);
        let held = HidLock::try_acquire_at(&lock_path).expect("hold fleet lock");

        let err = FleetRegistry::modify_at(&path, |_| Ok(())).expect_err("must time out");
        assert!(
            matches!(err, CoreError::DeviceBusy { waited_ms } if waited_ms >= 1_500),
            "expected DeviceBusy after timeout, got {err:?}"
        );
        drop(held);
        let _ = fs::remove_dir_all(&dir);
    }
}
