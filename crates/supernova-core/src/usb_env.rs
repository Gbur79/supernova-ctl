//! Read-only USB-C enumeration environment probe, foreign-personality classifier,
//! and conditional remediation hints for GameSir Super Nova (`T4NPro`).
//!
//! Strict hands-off invariant: this module inspects `sysfs` and `/lib/modules` only.
//! It NEVER opens `/dev/hidraw*` for foreign VID/PIDs (`057e:2009`, `054c:09cc`, `045e:028e`)
//! so the controller's ~1.05 s USB-C auto-detection window is never disturbed.

use crate::fleet::FleetRegistry;
use crate::model::ConnectionKind;
use crate::safety::{PID_DONGLE, PID_WIRED, VENDOR_ID};
use crate::transport::{AltModeDevice, normalize_device_id_hint, parse_uevent_field};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::ffi::CStr;
use std::fs;
use std::path::Path;

pub const DS4_VID: u16 = 0x054c;
pub const DS4_PID: u16 = 0x09cc;
pub const SWITCH_PRO_VID: u16 = 0x057e;
pub const SWITCH_PRO_PID: u16 = 0x2009;
pub const SWITCH_PRO_SUPERNOVA_BCD: &str = "0020";
pub const X360_GENERIC_VID: u16 = 0x045e;
pub const X360_GENERIC_PID: u16 = 0x028e;

const SYS_USB_DEVICES: &str = "/sys/bus/usb/devices";
const SYS_HIDRAW: &str = "/sys/class/hidraw";
const HID_NINTENDO_MODULE: &str = "hid_nintendo";

/// Alternate USB personalities a GameSir Super Nova can expose outside native `3537:*`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ForeignPersonality {
    /// `057e:2009` with `bcdDevice == 0020` (USB-C boot-probe window).
    SwitchProBootProbe,
    /// `054c:09cc` (DualShock 4 V2 compatibility mode / fallback).
    Ds4Compat,
    /// `045e:028e` (generic Xbox 360 wired compatibility mode).
    GenericX360Compat,
}

impl ForeignPersonality {
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::SwitchProBootProbe => "switch_pro_boot_probe",
            Self::Ds4Compat => "ds4_compat",
            Self::GenericX360Compat => "generic_x360_compat",
        }
    }

    /// Canonical short mode key shared by CLI, tray, and `DeviceSummary.mode`.
    #[must_use]
    pub const fn canonical_mode_key(self) -> &'static str {
        match self {
            Self::SwitchProBootProbe => "switch_pro",
            Self::Ds4Compat => "ds4",
            Self::GenericX360Compat => "x360_generic",
        }
    }

    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::SwitchProBootProbe => "Switch Pro boot-probe",
            Self::Ds4Compat => "DS4",
            Self::GenericX360Compat => "Generic Xbox 360",
        }
    }

    #[must_use]
    pub const fn vid_pid(self) -> &'static str {
        match self {
            Self::SwitchProBootProbe => "057e:2009",
            Self::Ds4Compat => "054c:09cc",
            Self::GenericX360Compat => "045e:028e",
        }
    }
}

/// Confidence level assigned to a detected USB device identity.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum IdentityConfidence {
    /// Native GameSir Super Nova VID/PID (`3537:100e` or `3537:103e`).
    ConfirmedNative,
    /// Foreign VID/PID whose read-only sysfs `HID_UNIQ` or `serial` matches `fleet.json`.
    MatchedFleet,
    /// Foreign VID/PID only; could belong to a genuine third-party controller.
    CompatDeclaredPersonality,
}

impl IdentityConfidence {
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::ConfirmedNative => "confirmed_native",
            Self::MatchedFleet => "matched_fleet",
            Self::CompatDeclaredPersonality => "compat_declared_personality",
        }
    }
}

/// Native `3537:*` USB device discovered purely via `sysfs`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct NativeUsbDevice {
    pub sysfs_name: String,
    pub vid: u16,
    pub pid: u16,
    pub kind: ConnectionKind,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bcd_device: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub usb_serial: Option<String>,
    pub confidence: IdentityConfidence,
}

/// Foreign-mode USB device discovered purely via `sysfs` (never opens `/dev/hidraw*`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ForeignUsbDevice {
    pub sysfs_name: String,
    pub vid: u16,
    pub pid: u16,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bcd_device: Option<String>,
    pub personality: ForeignPersonality,
    pub confidence: IdentityConfidence,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub matched_alias: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub hid_uniq: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub usb_serial: Option<String>,
}

/// Runtime state of the `hid_nintendo` kernel module.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ModuleState {
    Loaded,
    Builtin,
    NotLoaded,
    Unknown,
}

impl ModuleState {
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Loaded => "loaded",
            Self::Builtin => "builtin",
            Self::NotLoaded => "not_loaded",
            Self::Unknown => "unknown",
        }
    }
}

/// Read-only snapshot of Linux USB-C enumeration parameters relevant to `T4NPro`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct UsbcEnv {
    /// `Some(true)` if `usbcore.quirks` includes `057e:2009` with flag `i`,
    /// `Some(false)` if readable without that quirk, or `None` if unreadable/missing.
    pub quirk_057e_2009_i: Option<bool>,
    pub hid_nintendo: ModuleState,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub kernel_release: Option<String>,
}

impl UsbcEnv {
    #[must_use]
    pub const fn unknown() -> Self {
        Self {
            quirk_057e_2009_i: None,
            hid_nintendo: ModuleState::Unknown,
            kernel_release: None,
        }
    }
}

/// Output payload for `supernova-ctl doctor usb [--json]`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct UsbDoctorReport {
    pub native_usb: Vec<NativeUsbDevice>,
    pub foreign_usb: Vec<ForeignUsbDevice>,
    pub env: UsbcEnv,
    pub remediation_hints: Vec<String>,
}

/// Returns `true` only when `bcdDevice` matches the Super Nova boot-probe revision (`0020`).
/// Genuine Nintendo Switch Pro controllers (`0200`, `0210`) must return `false`.
#[must_use]
pub fn is_supernova_switch_pro_bcd(bcd_device: &str) -> bool {
    bcd_device
        .trim()
        .eq_ignore_ascii_case(SWITCH_PRO_SUPERNOVA_BCD)
}

/// Classifies a foreign USB VID/PID (and optional `bcdDevice`) into a `ForeignPersonality`.
///
/// `057e:2009` matches strictly when `bcdDevice == "0020"` so genuine Nintendo Switch Pro
/// controllers are never misclassified.
#[must_use]
pub fn classify_foreign_usb(
    vid: u16,
    pid: u16,
    bcd_device: Option<&str>,
) -> Option<ForeignPersonality> {
    if vid == SWITCH_PRO_VID && pid == SWITCH_PRO_PID {
        bcd_device
            .filter(|bcd| is_supernova_switch_pro_bcd(bcd))
            .map(|_| ForeignPersonality::SwitchProBootProbe)
    } else if vid == DS4_VID && pid == DS4_PID {
        Some(ForeignPersonality::Ds4Compat)
    } else if vid == X360_GENERIC_VID && pid == X360_GENERIC_PID {
        Some(ForeignPersonality::GenericX360Compat)
    } else {
        None
    }
}

/// Parses `/sys/module/usbcore/parameters/quirks` for an entry matching `057e:2009` with flag `i`.
///
/// Handles comma-separated multi-entry strings, optional `0x` hex prefixes, and multi-flag
/// entries such as `1234:5678:b,0x057E:0x2009:ij` (case-insensitive VID/PID, exact lowercase `'i'`).
#[must_use]
pub fn parse_usbcore_quirk_057e_2009_i(raw: &str) -> bool {
    raw.split(',').any(|entry| {
        let mut parts = entry.trim().split(':');
        let (Some(vid), Some(pid), Some(flags), None) =
            (parts.next(), parts.next(), parts.next(), parts.next())
        else {
            return false;
        };
        let vid = strip_hex_prefix(vid);
        let pid = strip_hex_prefix(pid);
        vid.eq_ignore_ascii_case("057e") && pid.eq_ignore_ascii_case("2009") && flags.contains('i')
    })
}

fn strip_hex_prefix(s: &str) -> &str {
    s.strip_prefix("0x")
        .or_else(|| s.strip_prefix("0X"))
        .unwrap_or(s)
}

/// Checks whether a kernel `modules.builtin` file lists `module_name` (normalizing `-` and `_`).
#[must_use]
pub fn modules_builtin_contains(raw: &str, module_name: &str) -> bool {
    let target = module_name.trim().replace('-', "_");
    if target.is_empty() {
        return false;
    }
    raw.lines().any(|line| {
        let trimmed = line.trim();
        let file = trimmed.rsplit('/').next().unwrap_or(trimmed);
        let stem = file
            .strip_suffix(".ko.zst")
            .or_else(|| file.strip_suffix(".ko.xz"))
            .or_else(|| file.strip_suffix(".ko.gz"))
            .or_else(|| file.strip_suffix(".ko"))
            .unwrap_or(file);
        stem.replace('-', "_") == target
    })
}

fn is_safe_kernel_release(rel: &str) -> bool {
    !rel.is_empty() && rel != "." && rel != ".." && !rel.contains('/') && !rel.contains('\\')
}

/// Returns the running kernel release via `uname(2)` without spawning a subprocess.
#[must_use]
pub fn current_kernel_release() -> Option<String> {
    // SAFETY: `libc::utsname` is a plain C struct safe to zero-initialize.
    let mut uts: libc::utsname = unsafe { std::mem::zeroed() };
    // SAFETY: `uts` is a valid mutable pointer to a `libc::utsname` buffer.
    let rc = unsafe { libc::uname(&mut uts) };
    if rc != 0 {
        return None;
    }
    // SAFETY: On success `uname(2)` NUL-terminates every field of `utsname`.
    let cstr = unsafe { CStr::from_ptr(uts.release.as_ptr()) };
    let rel = cstr.to_str().ok()?.trim();
    is_safe_kernel_release(rel).then(|| rel.to_owned())
}

/// Probes the live host's `usbcore.quirks` and `hid_nintendo` module state (read-only).
#[must_use]
pub fn probe_usbc_env() -> UsbcEnv {
    let rel = current_kernel_release();
    probe_usbc_env_at(Path::new("/"), rel.as_deref())
}

/// Probes `usbcore.quirks` and `hid_nintendo` state against an explicit filesystem root.
#[must_use]
pub fn probe_usbc_env_at(root: &Path, kernel_release: Option<&str>) -> UsbcEnv {
    let quirk_057e_2009_i = fs::read_to_string(root.join("sys/module/usbcore/parameters/quirks"))
        .ok()
        .map(|raw| parse_usbcore_quirk_057e_2009_i(&raw));

    let clean_rel = kernel_release
        .map(str::trim)
        .filter(|r| is_safe_kernel_release(r));

    let builtin_raw = clean_rel.and_then(|rel| {
        let builtin_path = root.join("lib/modules").join(rel).join("modules.builtin");
        fs::read_to_string(builtin_path).ok()
    });
    let hid_nintendo = if builtin_raw
        .as_deref()
        .is_some_and(|raw| modules_builtin_contains(raw, HID_NINTENDO_MODULE))
    {
        ModuleState::Builtin
    } else if root.join("sys/module").join(HID_NINTENDO_MODULE).exists() {
        ModuleState::Loaded
    } else if builtin_raw.is_some() {
        ModuleState::NotLoaded
    } else {
        ModuleState::Unknown
    };

    UsbcEnv {
        quirk_057e_2009_i,
        hid_nintendo,
        kernel_release: clean_rel.map(str::to_owned),
    }
}

pub(crate) fn read_trimmed_file(path: &Path) -> Option<String> {
    let raw = fs::read_to_string(path).ok()?;
    let trimmed = raw.trim();
    (!trimmed.is_empty()).then(|| trimmed.to_owned())
}

/// Reads `HID_UNIQ` from `/sys/class/hidraw/*/device/uevent` mapped by parent USB device name.
/// Strictly read-only `sysfs` access — never opens `/dev/hidraw*`.
pub(crate) fn collect_hid_uniq_by_usb_name(hidraw_sysfs: &Path) -> BTreeMap<String, String> {
    let mut map = BTreeMap::new();
    let Ok(entries) = fs::read_dir(hidraw_sysfs) else {
        return map;
    };
    for entry in entries.flatten() {
        let Ok(device_link) = fs::canonicalize(entry.path().join("device")) else {
            continue;
        };
        let Ok(uevent) = fs::read_to_string(device_link.join("uevent")) else {
            continue;
        };
        let Some(uniq) =
            parse_uevent_field(&uevent, "HID_UNIQ").and_then(|s| normalize_device_id_hint(&s))
        else {
            continue;
        };
        let mut cur = Some(device_link.as_path());
        for _ in 0..4 {
            let Some(dir) = cur else {
                break;
            };
            if dir.join("idVendor").is_file() && dir.join("idProduct").is_file() {
                if let Some(name) = dir.file_name().and_then(|n| n.to_str()) {
                    map.entry(name.to_owned()).or_insert(uniq);
                }
                break;
            }
            cur = dir.parent();
        }
    }
    map
}

pub(crate) fn match_foreign_fleet_alias(
    fleet: Option<&FleetRegistry>,
    hid_uniq: Option<&str>,
    usb_serial: Option<&str>,
) -> Option<String> {
    let reg = fleet?;
    if let Some(uniq) = hid_uniq
        && let Some(entry) = reg.find_by_ds4_uniq(uniq)
    {
        return Some(entry.alias.clone());
    }
    if let Some(serial) = usb_serial
        && let Some(entry) = reg.find_by_usb_serial(serial)
    {
        return Some(entry.alias.clone());
    }
    None
}

/// Scans `usb_sysfs` (and optional `hidraw_sysfs` strictly for read-only `HID_UNIQ` enrichment)
/// for native `3537:*` and foreign alternate-mode devices. Never opens `/dev/hidraw*`.
#[must_use]
pub fn scan_usb_devices_at(
    usb_sysfs: &Path,
    hidraw_sysfs: Option<&Path>,
    fleet: Option<&FleetRegistry>,
) -> (Vec<NativeUsbDevice>, Vec<ForeignUsbDevice>) {
    let uniq_map = hidraw_sysfs
        .map(collect_hid_uniq_by_usb_name)
        .unwrap_or_default();
    let mut native = Vec::new();
    let mut foreign = Vec::new();

    let Ok(entries) = fs::read_dir(usb_sysfs) else {
        return (native, foreign);
    };
    for entry in entries.flatten() {
        let p = entry.path();
        let Some(sysfs_name) = p.file_name().and_then(|n| n.to_str()).map(str::to_owned) else {
            continue;
        };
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
        let bcd_device = read_trimmed_file(&p.join("bcdDevice"));
        let usb_serial =
            read_trimmed_file(&p.join("serial")).and_then(|s| normalize_device_id_hint(&s));

        if vid == VENDOR_ID && (pid == PID_WIRED || pid == PID_DONGLE) {
            let kind = if pid == PID_DONGLE {
                ConnectionKind::Dongle24Ghz
            } else {
                ConnectionKind::WiredUsbC
            };
            native.push(NativeUsbDevice {
                sysfs_name,
                vid,
                pid,
                kind,
                bcd_device,
                usb_serial,
                confidence: IdentityConfidence::ConfirmedNative,
            });
            continue;
        }

        if let Some(personality) = classify_foreign_usb(vid, pid, bcd_device.as_deref()) {
            let hid_uniq = uniq_map.get(&sysfs_name).cloned();
            let matched_alias =
                match_foreign_fleet_alias(fleet, hid_uniq.as_deref(), usb_serial.as_deref());
            let confidence = if matched_alias.is_some() {
                IdentityConfidence::MatchedFleet
            } else {
                IdentityConfidence::CompatDeclaredPersonality
            };
            foreign.push(ForeignUsbDevice {
                sysfs_name,
                vid,
                pid,
                bcd_device,
                personality,
                confidence,
                matched_alias,
                hid_uniq,
                usb_serial,
            });
        }
    }

    native.sort_by(|a, b| a.sysfs_name.cmp(&b.sysfs_name));
    foreign.sort_by(|a, b| a.sysfs_name.cmp(&b.sysfs_name));
    (native, foreign)
}

/// Returns `true` ONLY for foreign USB devices safe to allocate a dedicated
/// `supernova-pad-N` SNI tray icon:
/// - `SwitchProBootProbe` (`057e:2009` with `bcdDevice == 0020`, genuine Switch Pro excluded), OR
/// - Any foreign VID/PID whose read-only `HID_UNIQ` / `serial` matched `fleet.json`.
///
/// Unmatched `045e:028e` (8BitDo/Xbox) and `054c:09cc` (Sony DS4) MUST return `false`.
#[must_use]
pub const fn is_tray_slot_eligible(dev: &ForeignUsbDevice) -> bool {
    matches!(dev.personality, ForeignPersonality::SwitchProBootProbe)
        || matches!(dev.confidence, IdentityConfidence::MatchedFleet)
}

/// Returns foreign USB devices from sysfs that are not already represented in `alt`.
/// Preserves hidraw-less devices (e.g. `hid-playstation` `-71` or `057e:2009` boot-probe).
#[must_use]
pub fn filter_unmatched_foreign_usb<'a>(
    alt: &[AltModeDevice],
    foreign: &'a [ForeignUsbDevice],
) -> Vec<&'a ForeignUsbDevice> {
    let mut consumed = vec![false; alt.len()];
    let mut out = Vec::new();
    for dev in foreign {
        let hit = alt.iter().enumerate().position(|(idx, a)| {
            !consumed[idx]
                && a.vid == dev.vid
                && a.pid == dev.pid
                && a.hid_uniq == dev.hid_uniq
                && a.usb_serial == dev.usb_serial
        });
        if let Some(idx) = hit {
            consumed[idx] = true;
        } else {
            out.push(dev);
        }
    }
    out
}

pub(crate) const USB_QUIRK_CMDLINE: &str = "usbcore.quirks=057e:2009:i";
const X360_SWITCH_COMBO: &str = "M + Home (3 s)";
const DS4_SWITCH_COMBO: &str = "View (-) + Menu (+) (2–3 s)";
const STEAM_UACCESS_NOTE: &str = "60-steam-input.rules grants uaccess on 057e:2009";

pub(crate) fn switch_pro_lock_summary(state: ModuleState) -> &'static str {
    match state {
        ModuleState::Loaded => {
            "hid_nintendo is loaded and may lock boot-probe mode via Switch Pro handshake"
        }
        ModuleState::Builtin => {
            "hid_nintendo is built into the kernel and may lock boot-probe mode via Switch Pro handshake"
        }
        ModuleState::NotLoaded => {
            "hid_nintendo is not loaded — check userspace apps such as Steam Input (60-steam-input.rules grants uaccess on 057e:2009)"
        }
        ModuleState::Unknown => {
            "hid_nintendo or userspace Steam Input may be sending a Switch Pro handshake"
        }
    }
}

pub(crate) fn format_x360_recovery_hint(prefix: &str) -> String {
    format!(
        "{prefix} Hold {X360_SWITCH_COMBO} to switch back to the GameSir composite mode ({VENDOR_ID:04x}:{PID_DONGLE:04x} / {PID_WIRED:04x})."
    )
}

pub(crate) fn format_ds4_recovery_hint(prefix: &str, quirk_ok: bool, remedy_note: &str) -> String {
    if quirk_ok {
        format!(
            "{prefix} Hold {DS4_SWITCH_COMBO} to switch back to XInput ({VENDOR_ID:04x}:{PID_WIRED:04x} / {PID_DONGLE:04x})."
        )
    } else {
        format!(
            "{prefix} On wired USB-C without `{USB_QUIRK_CMDLINE}`, the controller falls back to DS4 during enumeration. {remedy_note} or use the 2.4 GHz dongle ({VENDOR_ID:04x}:{PID_DONGLE:04x})."
        )
    }
}

/// Builds copyable, non-destructive remediation hints for `supernova-ctl doctor usb`.
///
/// Always recommends kernel cmdline persistence (NEVER `tmpfiles.d` writing to
/// `/sys/module/usbcore/parameters/quirks`).
#[must_use]
pub fn build_usb_remediation_hints(
    native: &[NativeUsbDevice],
    foreign: &[ForeignUsbDevice],
    env: &UsbcEnv,
) -> Vec<String> {
    let mut hints = Vec::new();
    let has_switch_probe = foreign
        .iter()
        .any(|d| d.personality == ForeignPersonality::SwitchProBootProbe);
    let has_ds4 = foreign
        .iter()
        .any(|d| d.personality == ForeignPersonality::Ds4Compat);
    let has_x360 = foreign
        .iter()
        .any(|d| d.personality == ForeignPersonality::GenericX360Compat);

    if env.quirk_057e_2009_i != Some(true) {
        hints.push(format!(
            "Wired USB-C quirk missing (`{USB_QUIRK_CMDLINE}`): add `{USB_QUIRK_CMDLINE}` to your kernel cmdline (e.g. `/etc/kernel/cmdline` + `sudo reinstall-kernels`, or `GRUB_CMDLINE_LINUX_DEFAULT` + `sudo grub-mkconfig -o /boot/grub/grub.cfg`). The 2.4 GHz dongle (`{VENDOR_ID:04x}:{PID_DONGLE:04x}`) works out-of-the-box with zero kernel changes."
        ));
    }

    if has_switch_probe || matches!(env.hid_nintendo, ModuleState::Loaded | ModuleState::Builtin) {
        match env.hid_nintendo {
            ModuleState::Loaded => hints.push(format!(
                "`hid_nintendo` is currently loaded and can lock the Super Nova USB-C boot-probe (`057e:2009`, `bcdDevice=0020`) in Switch Pro mode. Optional workaround: add `blacklist hid_nintendo` (or `install hid_nintendo /bin/true` if udev still auto-loads it) in `/etc/modprobe.d/99-gamesir-no-nintendo.conf` and run `sudo modprobe -r hid_nintendo`. Trade-off: disables auto-loading for genuine Nintendo Switch Pro controllers. If Steam is running, `{STEAM_UACCESS_NOTE}` and may trigger a userspace handshake."
            )),
            ModuleState::Builtin => hints.push(format!(
                "`hid_nintendo` is built into this kernel and cannot be blocked with `/etc/modprobe.d/`. Use the 2.4 GHz dongle (`{VENDOR_ID:04x}:{PID_DONGLE:04x}`) for zero-config XInput + `0xFFA0`, or unbind the driver / guard userspace access (`{STEAM_UACCESS_NOTE}`)."
            )),
            ModuleState::NotLoaded => hints.push(format!(
                "`hid_nintendo` is not loaded, yet `057e:2009` (`bcdDevice=0020`) is present. Userspace apps (for example Steam Input / SDL HIDAPI via `{STEAM_UACCESS_NOTE}`) may be completing the Switch Pro handshake and locking boot-probe mode; see `README.md` for details."
            )),
            ModuleState::Unknown => hints.push(
                "`hid_nintendo` state could not be determined (`modules.builtin` unavailable). Check `/sys/module/hid_nintendo` and `README.md` (Linux Wired USB-C Mode Fallback) if wired USB-C stays on `057e:2009`."
                    .to_owned(),
            ),
        }
    }

    if has_x360 && native.is_empty() {
        let x360_matched = foreign.iter().any(|d| {
            d.personality == ForeignPersonality::GenericX360Compat && d.matched_alias.is_some()
        });
        let prefix = if x360_matched {
            "Registered GameSir Super Nova detected in generic Xbox 360 mode (`045e:028e`)."
        } else {
            "If this `045e:028e` device is your GameSir Super Nova in generic Xbox 360 mode:"
        };
        hints.push(format_x360_recovery_hint(prefix));
    }

    if has_ds4 && native.is_empty() {
        let ds4_matched = foreign
            .iter()
            .any(|d| d.personality == ForeignPersonality::Ds4Compat && d.matched_alias.is_some());
        let prefix = if ds4_matched {
            "Registered GameSir Super Nova detected in DS4 mode (`054c:09cc`)."
        } else {
            "If this `054c:09cc` device is your GameSir Super Nova in DS4 mode:"
        };
        hints.push(format_ds4_recovery_hint(
            prefix,
            env.quirk_057e_2009_i == Some(true),
            "Apply the kernel cmdline workaround from `README.md`",
        ));
    }

    hints
}

/// Collects a read-only `UsbDoctorReport` from live `/sys` and `/lib/modules`.
#[must_use]
pub fn collect_usb_doctor_report(fleet: &FleetRegistry) -> UsbDoctorReport {
    let rel = current_kernel_release();
    collect_usb_doctor_report_at(Path::new("/"), rel.as_deref(), fleet)
}

/// Collects a read-only `UsbDoctorReport` against an explicit filesystem root.
#[must_use]
pub fn collect_usb_doctor_report_at(
    root: &Path,
    kernel_release: Option<&str>,
    fleet: &FleetRegistry,
) -> UsbDoctorReport {
    let usb_sysfs = root.join(SYS_USB_DEVICES.trim_start_matches('/'));
    let hidraw_sysfs = root.join(SYS_HIDRAW.trim_start_matches('/'));
    let (native_usb, foreign_usb) =
        scan_usb_devices_at(&usb_sysfs, Some(&hidraw_sysfs), Some(fleet));
    let env = probe_usbc_env_at(root, kernel_release);
    let remediation_hints = build_usb_remediation_hints(&native_usb, &foreign_usb, &env);
    UsbDoctorReport {
        native_usb,
        foreign_usb,
        env,
        remediation_hints,
    }
}

#[cfg(test)]
#[expect(clippy::unwrap_used, reason = "unit test module")]
mod tests {
    use super::*;
    use crate::fleet::FleetEntry;
    use std::sync::atomic::{AtomicU64, Ordering};

    static TEST_SEQ: AtomicU64 = AtomicU64::new(0);

    fn temp_root(tag: &str) -> std::path::PathBuf {
        let seq = TEST_SEQ.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "supernova-usb-env-{tag}-{}-{seq}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        dir
    }

    #[test]
    fn bcd_filter_and_foreign_classifier_ignore_genuine_switch_pro() {
        assert!(is_supernova_switch_pro_bcd("0020"));
        assert!(is_supernova_switch_pro_bcd(" 0020\n"));
        assert!(!is_supernova_switch_pro_bcd("0200"));
        assert!(!is_supernova_switch_pro_bcd("0210"));
        assert!(!is_supernova_switch_pro_bcd("002"));
        assert!(!is_supernova_switch_pro_bcd(""));

        assert_eq!(
            classify_foreign_usb(SWITCH_PRO_VID, SWITCH_PRO_PID, Some("0020")),
            Some(ForeignPersonality::SwitchProBootProbe)
        );
        assert_eq!(
            classify_foreign_usb(SWITCH_PRO_VID, SWITCH_PRO_PID, Some("0200")),
            None
        );
        assert_eq!(
            classify_foreign_usb(SWITCH_PRO_VID, SWITCH_PRO_PID, Some("0210")),
            None
        );
        assert_eq!(
            classify_foreign_usb(SWITCH_PRO_VID, SWITCH_PRO_PID, None),
            None
        );
        assert_eq!(
            classify_foreign_usb(DS4_VID, DS4_PID, None),
            Some(ForeignPersonality::Ds4Compat)
        );
        assert_eq!(
            classify_foreign_usb(X360_GENERIC_VID, X360_GENERIC_PID, Some("0114")),
            Some(ForeignPersonality::GenericX360Compat)
        );
        assert_eq!(classify_foreign_usb(VENDOR_ID, PID_WIRED, None), None);
        assert_eq!(classify_foreign_usb(0x057e, 0x2007, Some("0020")), None);
        assert_eq!(classify_foreign_usb(0x1234, 0x2009, Some("0020")), None);
        assert_eq!(classify_foreign_usb(0x054c, 0x9999, None), None);
        assert_eq!(classify_foreign_usb(0x045e, 0x028f, None), None);
        assert_eq!(classify_foreign_usb(0x1234, 0x028e, None), None);

        assert_eq!(
            ForeignPersonality::SwitchProBootProbe.as_str(),
            "switch_pro_boot_probe"
        );
        assert_eq!(
            ForeignPersonality::SwitchProBootProbe.label(),
            "Switch Pro boot-probe"
        );
        assert_eq!(ForeignPersonality::Ds4Compat.label(), "DS4");
        assert_eq!(
            ForeignPersonality::GenericX360Compat.label(),
            "Generic Xbox 360"
        );
        assert_eq!(
            ForeignPersonality::SwitchProBootProbe.vid_pid(),
            "057e:2009"
        );
        assert_eq!(ForeignPersonality::Ds4Compat.vid_pid(), "054c:09cc");
        assert_eq!(ForeignPersonality::GenericX360Compat.vid_pid(), "045e:028e");
        assert_eq!(
            IdentityConfidence::ConfirmedNative.as_str(),
            "confirmed_native"
        );
        assert_eq!(IdentityConfidence::MatchedFleet.as_str(), "matched_fleet");
        assert_eq!(
            IdentityConfidence::CompatDeclaredPersonality.as_str(),
            "compat_declared_personality"
        );
        assert_eq!(ModuleState::Loaded.as_str(), "loaded");
        assert_eq!(ModuleState::Builtin.as_str(), "builtin");
        assert_eq!(ModuleState::NotLoaded.as_str(), "not_loaded");
        assert_eq!(ModuleState::Unknown.as_str(), "unknown");
    }

    #[test]
    fn usbcore_quirks_parser_handles_multi_entry_multi_flag_and_rejects_malformed() {
        assert!(parse_usbcore_quirk_057e_2009_i("057e:2009:i"));
        assert!(parse_usbcore_quirk_057e_2009_i("057E:2009:i\n"));
        assert!(parse_usbcore_quirk_057e_2009_i("0x057e:0x2009:i"));
        assert!(parse_usbcore_quirk_057e_2009_i("0X057E:0X2009:ij"));
        assert!(parse_usbcore_quirk_057e_2009_i("1234:5678:b,057E:2009:ij"));
        assert!(parse_usbcore_quirk_057e_2009_i(
            " 1234:5678:b , 057e:2009:ji , abcd:ef01:k "
        ));

        assert!(!parse_usbcore_quirk_057e_2009_i(""));
        assert!(!parse_usbcore_quirk_057e_2009_i("0x157e:0x2009:i"));
        assert!(!parse_usbcore_quirk_057e_2009_i("0x057e:0x2008:i"));
        assert!(!parse_usbcore_quirk_057e_2009_i("057e:2009:b"));
        assert!(!parse_usbcore_quirk_057e_2009_i("057e:2009:I"));
        assert!(!parse_usbcore_quirk_057e_2009_i("057e:2009"));
        assert!(!parse_usbcore_quirk_057e_2009_i("057e:2009:i:extra"));
        assert!(!parse_usbcore_quirk_057e_2009_i("157e:2009:i"));
        assert!(!parse_usbcore_quirk_057e_2009_i("057e:2008:i"));
        assert!(!parse_usbcore_quirk_057e_2009_i("054c:09cc:i"));
    }

    #[test]
    fn modules_builtin_and_probe_usbc_env_cover_all_states() {
        assert!(modules_builtin_contains(
            "kernel/drivers/hid/hid-nintendo.ko\n",
            "hid_nintendo"
        ));
        assert!(modules_builtin_contains(
            "kernel/drivers/hid/hid_nintendo.ko.zst\n",
            "hid-nintendo"
        ));
        assert!(modules_builtin_contains(
            "kernel/drivers/hid/hid-nintendo.ko.xz\n",
            "hid_nintendo"
        ));
        assert!(modules_builtin_contains(
            "kernel/drivers/hid/hid-nintendo.ko.gz\n",
            "hid_nintendo"
        ));
        assert!(!modules_builtin_contains(
            "kernel/drivers/hid/hid-nintendo-extra.ko\n",
            "hid_nintendo"
        ));
        assert!(!modules_builtin_contains(
            "kernel/drivers/hid/hid-nintendo.ko\n",
            ""
        ));

        let root = temp_root("env");
        // Missing files -> None / Unknown.
        let empty = probe_usbc_env_at(&root, Some("7.0.0-test"));
        assert_eq!(empty.quirk_057e_2009_i, None);
        assert_eq!(empty.hid_nintendo, ModuleState::Unknown);
        assert_eq!(empty.kernel_release.as_deref(), Some("7.0.0-test"));

        // Unsafe kernel release rejected.
        let bad_rel = probe_usbc_env_at(&root, Some("../etc"));
        assert_eq!(bad_rel.hid_nintendo, ModuleState::Unknown);
        assert_eq!(bad_rel.kernel_release, None);

        // No kernel release -> Unknown.
        assert_eq!(
            probe_usbc_env_at(&root, None).hid_nintendo,
            ModuleState::Unknown
        );

        // Readable quirks without 057e:2009:i -> Some(false); modules.builtin absent of module -> NotLoaded.
        let q_path = root.join("sys/module/usbcore/parameters/quirks");
        fs::create_dir_all(q_path.parent().unwrap()).unwrap();
        fs::write(&q_path, "1234:5678:b\n").unwrap();
        let bi_path = root.join("lib/modules/7.0.0-test/modules.builtin");
        fs::create_dir_all(bi_path.parent().unwrap()).unwrap();
        fs::write(&bi_path, "kernel/drivers/hid/hid-generic.ko\n").unwrap();
        let not_loaded = probe_usbc_env_at(&root, Some("7.0.0-test"));
        assert_eq!(not_loaded.quirk_057e_2009_i, Some(false));
        assert_eq!(not_loaded.hid_nintendo, ModuleState::NotLoaded);

        // Builtin module + quirk enabled (remains Builtin even when /sys/module/<mod> exists,
        // as Linux creates /sys/module/<KBUILD_MODNAME>/drivers for built-in HID drivers).
        fs::write(&q_path, "1234:5678:b,057E:2009:ij\n").unwrap();
        fs::write(&bi_path, "kernel/drivers/hid/hid-nintendo.ko\n").unwrap();
        let builtin = probe_usbc_env_at(&root, Some("7.0.0-test"));
        assert_eq!(builtin.quirk_057e_2009_i, Some(true));
        assert_eq!(builtin.hid_nintendo, ModuleState::Builtin);

        fs::create_dir_all(root.join("sys/module/hid_nintendo")).unwrap();
        let builtin_with_sysfs = probe_usbc_env_at(&root, Some("7.0.0-test"));
        assert_eq!(builtin_with_sysfs.hid_nintendo, ModuleState::Builtin);

        // Loadable module (=m): absent from modules.builtin, present in /sys/module -> Loaded.
        fs::write(&bi_path, "kernel/drivers/hid/hid-generic.ko\n").unwrap();
        let loaded = probe_usbc_env_at(&root, Some("7.0.0-test"));
        assert_eq!(loaded.hid_nintendo, ModuleState::Loaded);

        // Also detects Loaded when modules.builtin is unavailable (e.g. minimal container).
        let loaded_no_bi = probe_usbc_env_at(&root, None);
        assert_eq!(loaded_no_bi.hid_nintendo, ModuleState::Loaded);

        let krel = current_kernel_release().expect("uname release");
        assert!(!krel.is_empty());
        assert!(krel.bytes().any(|b| b.is_ascii_digit()));
        assert_ne!(krel, "xyzzy");
        let _ = fs::remove_dir_all(&root);
    }

    #[test]
    fn scan_usb_devices_matches_fleet_and_ignores_genuine_switch_pro() {
        let root = temp_root("scan");
        let usb = root.join("sys/bus/usb/devices");
        let hid = root.join("sys/class/hidraw");
        fs::create_dir_all(&usb).unwrap();
        fs::create_dir_all(&hid).unwrap();

        // Native dongle + wired + decoys (must not match foreign or native)
        let d_dongle = usb.join("2-1");
        fs::create_dir_all(&d_dongle).unwrap();
        fs::write(d_dongle.join("idVendor"), "3537\n").unwrap();
        fs::write(d_dongle.join("idProduct"), "103e\n").unwrap();
        fs::write(d_dongle.join("serial"), "55667788\n").unwrap();

        let d_wired = usb.join("2-1b");
        fs::create_dir_all(&d_wired).unwrap();
        fs::write(d_wired.join("idVendor"), "3537\n").unwrap();
        fs::write(d_wired.join("idProduct"), "100e\n").unwrap();

        for (name, vid, pid) in [
            ("decoy_sn_pid", "3537", "9999"),
            ("decoy_sn_vid", "1234", "103e"),
        ] {
            let p = usb.join(name);
            fs::create_dir_all(&p).unwrap();
            fs::write(p.join("idVendor"), format!("{vid}\n")).unwrap();
            fs::write(p.join("idProduct"), format!("{pid}\n")).unwrap();
        }

        // Genuine Nintendo Switch Pro (0200) -> MUST be ignored!
        let d_real_sw = usb.join("2-2");
        fs::create_dir_all(&d_real_sw).unwrap();
        fs::write(d_real_sw.join("idVendor"), "057e\n").unwrap();
        fs::write(d_real_sw.join("idProduct"), "2009\n").unwrap();
        fs::write(d_real_sw.join("bcdDevice"), "0200\n").unwrap();

        // Super Nova boot-probe (0020) without hidraw
        let d_sn_sw = usb.join("2-3");
        fs::create_dir_all(&d_sn_sw).unwrap();
        fs::write(d_sn_sw.join("idVendor"), "057e\n").unwrap();
        fs::write(d_sn_sw.join("idProduct"), "2009\n").unwrap();
        fs::write(d_sn_sw.join("bcdDevice"), "0020\n").unwrap();

        // DS4 matched via read-only sysfs HID_UNIQ (with partial idVendor-only iface dir
        // verifying ancestor walk stops only when both idVendor and idProduct exist).
        let d_ds4 = usb.join("2-4");
        let ds4_iface = d_ds4.join("2-4:1.0");
        let ds4_hid = ds4_iface.join("0003:054C:09CC.0001");
        fs::create_dir_all(&ds4_hid).unwrap();
        fs::write(ds4_iface.join("idVendor"), "054c\n").unwrap();
        fs::write(d_ds4.join("idVendor"), "054c\n").unwrap();
        fs::write(d_ds4.join("idProduct"), "09cc\n").unwrap();
        fs::write(
            ds4_hid.join("uevent"),
            "HID_ID=0003:0000054C:000009CC\nHID_UNIQ=02:aa:bb:cc:dd:01\n",
        )
        .unwrap();
        let h_ds4 = hid.join("hidraw5");
        fs::create_dir_all(&h_ds4).unwrap();
        std::os::unix::fs::symlink(&ds4_hid, h_ds4.join("device")).unwrap();

        // Unmatched generic Xbox 360
        let d_x360 = usb.join("2-5");
        fs::create_dir_all(&d_x360).unwrap();
        fs::write(d_x360.join("idVendor"), "045e\n").unwrap();
        fs::write(d_x360.join("idProduct"), "028e\n").unwrap();
        fs::write(d_x360.join("serial"), "000000000001\n").unwrap();

        let mut fleet = FleetRegistry::default();
        fleet
            .upsert(FleetEntry {
                alias: "PadOne".to_owned(),
                slot: Some(1),
                controller_mac: None,
                dongle_mac: None,
                usb_serial: None,
                ds4_uniq: Some("02:aa:bb:cc:dd:01".to_owned()),
                panel_color: None,
                last_fw: None,
                last_dongle_fw: None,
                gyro_bias_mlsb: None,
                notes: None,
            })
            .unwrap();

        let (native, foreign) = scan_usb_devices_at(&usb, Some(&hid), Some(&fleet));
        assert_eq!(native.len(), 2);
        assert_eq!(native[0].sysfs_name, "2-1");
        assert_eq!(native[0].pid, PID_DONGLE);
        assert_eq!(native[0].kind, ConnectionKind::Dongle24Ghz);
        assert_eq!(native[0].confidence, IdentityConfidence::ConfirmedNative);
        assert_eq!(native[0].usb_serial.as_deref(), Some("55667788"));
        assert_eq!(native[1].sysfs_name, "2-1b");
        assert_eq!(native[1].pid, PID_WIRED);
        assert_eq!(native[1].kind, ConnectionKind::WiredUsbC);
        assert_eq!(native[1].confidence, IdentityConfidence::ConfirmedNative);

        assert_eq!(foreign.len(), 3);
        assert_eq!(foreign[0].sysfs_name, "2-3");
        assert_eq!(
            foreign[0].personality,
            ForeignPersonality::SwitchProBootProbe
        );
        assert_eq!(
            foreign[0].confidence,
            IdentityConfidence::CompatDeclaredPersonality
        );
        assert_eq!(foreign[0].bcd_device.as_deref(), Some("0020"));

        assert_eq!(foreign[1].sysfs_name, "2-4");
        assert_eq!(foreign[1].personality, ForeignPersonality::Ds4Compat);
        assert_eq!(foreign[1].confidence, IdentityConfidence::MatchedFleet);
        assert_eq!(foreign[1].matched_alias.as_deref(), Some("PadOne"));

        assert_eq!(foreign[2].sysfs_name, "2-5");
        assert_eq!(
            foreign[2].personality,
            ForeignPersonality::GenericX360Compat
        );
        assert_eq!(
            foreign[2].confidence,
            IdentityConfidence::CompatDeclaredPersonality
        );
        assert_eq!(foreign[2].usb_serial, None);

        // Remediation hints never recommend tmpfiles.d.
        let report = collect_usb_doctor_report_at(&root, Some("7.0.0-test"), &fleet);
        assert_eq!(report.native_usb.len(), 2);
        assert_eq!(report.foreign_usb.len(), 3);
        let joined = report.remediation_hints.join("\n");
        assert!(!joined.contains("tmpfiles.d"));
        assert!(joined.contains("usbcore.quirks=057e:2009:i"));
        assert!(joined.contains("3537:103e"));

        let _ = fs::remove_dir_all(&root);
    }

    #[test]
    fn build_usb_remediation_hints_covers_all_module_states_and_never_tmpfiles() {
        let mk_foreign = |p: ForeignPersonality, alias: Option<&str>| ForeignUsbDevice {
            sysfs_name: "2-3".to_owned(),
            vid: 0x054c,
            pid: 0x09cc,
            bcd_device: None,
            personality: p,
            confidence: if alias.is_some() {
                IdentityConfidence::MatchedFleet
            } else {
                IdentityConfidence::CompatDeclaredPersonality
            },
            matched_alias: alias.map(str::to_owned),
            hid_uniq: None,
            usb_serial: None,
        };

        // DS4 without quirk -> points to usbcore.quirks, not View+Menu alone.
        let env_missing = UsbcEnv {
            quirk_057e_2009_i: Some(false),
            hid_nintendo: ModuleState::NotLoaded,
            kernel_release: Some("7.0.0".to_owned()),
        };
        let ds4_no_q = build_usb_remediation_hints(
            &[],
            &[mk_foreign(ForeignPersonality::Ds4Compat, None)],
            &env_missing,
        )
        .join("\n");
        assert!(ds4_no_q.contains("If this `054c:09cc` device is your GameSir Super Nova"));
        assert!(ds4_no_q.contains("usbcore.quirks=057e:2009:i"));
        assert!(!ds4_no_q.contains("tmpfiles.d"));

        // DS4 with quirk -> View (-) + Menu (+).
        let env_ok = UsbcEnv {
            quirk_057e_2009_i: Some(true),
            hid_nintendo: ModuleState::NotLoaded,
            kernel_release: Some("7.0.0".to_owned()),
        };
        let ds4_q = build_usb_remediation_hints(
            &[],
            &[mk_foreign(ForeignPersonality::Ds4Compat, Some("Alpha"))],
            &env_ok,
        )
        .join("\n");
        assert!(ds4_q.contains("Registered GameSir Super Nova"));
        assert!(ds4_q.contains("View (-) + Menu (+)"));

        // Generic Xbox 360 -> M + Home (3 s), conditional vs matched alias (even alongside matched DS4).
        let x360 = build_usb_remediation_hints(
            &[],
            &[
                mk_foreign(ForeignPersonality::GenericX360Compat, None),
                mk_foreign(ForeignPersonality::Ds4Compat, Some("OtherPad")),
            ],
            &env_ok,
        )
        .join("\n");
        assert!(x360.contains("If this `045e:028e` device is your GameSir Super Nova"));
        assert!(x360.contains("M + Home"));
        assert!(!x360.contains("Registered GameSir Super Nova detected in generic Xbox 360"));

        let x360_matched = build_usb_remediation_hints(
            &[],
            &[mk_foreign(
                ForeignPersonality::GenericX360Compat,
                Some("Beta"),
            )],
            &env_ok,
        )
        .join("\n");
        assert!(
            x360_matched.contains("Registered GameSir Super Nova detected in generic Xbox 360")
        );
        assert!(x360_matched.contains("M + Home"));

        // SwitchProBootProbe across all 4 ModuleStates.
        for (state, needle) in [
            (ModuleState::Loaded, "blacklist hid_nintendo"),
            (ModuleState::Builtin, "built into this kernel"),
            (ModuleState::NotLoaded, "60-steam-input.rules"),
            (ModuleState::Unknown, "could not be determined"),
        ] {
            let env = UsbcEnv {
                quirk_057e_2009_i: Some(true),
                hid_nintendo: state,
                kernel_release: Some("7.0.0".to_owned()),
            };
            let hints = build_usb_remediation_hints(
                &[],
                &[mk_foreign(ForeignPersonality::SwitchProBootProbe, None)],
                &env,
            )
            .join("\n");
            assert!(
                hints.contains(needle),
                "state {state:?} missing {needle:?} in {hints}"
            );
            assert!(!hints.contains("tmpfiles.d"));
        }

        // Clean state: quirk enabled + NotLoaded + no foreign devices -> zero hints.
        assert!(build_usb_remediation_hints(&[], &[], &env_ok).is_empty());
    }

    #[test]
    fn foreign_mode_canonical_keys_and_tray_eligibility() {
        assert_eq!(
            ForeignPersonality::SwitchProBootProbe.as_str(),
            "switch_pro_boot_probe"
        );
        assert_eq!(ForeignPersonality::Ds4Compat.as_str(), "ds4_compat");
        assert_eq!(
            ForeignPersonality::GenericX360Compat.as_str(),
            "generic_x360_compat"
        );
        assert_eq!(
            ForeignPersonality::SwitchProBootProbe.canonical_mode_key(),
            "switch_pro"
        );
        assert_eq!(ForeignPersonality::Ds4Compat.canonical_mode_key(), "ds4");
        assert_eq!(
            ForeignPersonality::GenericX360Compat.canonical_mode_key(),
            "x360_generic"
        );

        let mk = |personality, confidence| ForeignUsbDevice {
            sysfs_name: "2-3".to_owned(),
            vid: 0,
            pid: 0,
            bcd_device: None,
            personality,
            confidence,
            matched_alias: None,
            hid_uniq: None,
            usb_serial: None,
        };
        assert!(is_tray_slot_eligible(&mk(
            ForeignPersonality::SwitchProBootProbe,
            IdentityConfidence::CompatDeclaredPersonality
        )));
        assert!(is_tray_slot_eligible(&mk(
            ForeignPersonality::Ds4Compat,
            IdentityConfidence::MatchedFleet
        )));
        assert!(is_tray_slot_eligible(&mk(
            ForeignPersonality::GenericX360Compat,
            IdentityConfidence::MatchedFleet
        )));
        assert!(!is_tray_slot_eligible(&mk(
            ForeignPersonality::Ds4Compat,
            IdentityConfidence::CompatDeclaredPersonality
        )));
        assert!(!is_tray_slot_eligible(&mk(
            ForeignPersonality::GenericX360Compat,
            IdentityConfidence::CompatDeclaredPersonality
        )));
    }

    #[test]
    fn filter_unmatched_foreign_usb_dedups_and_keeps_hidrawless_devices() {
        use crate::transport::AltModeKind;
        use std::path::PathBuf;

        let alt = vec![AltModeDevice {
            hidraw_path: PathBuf::from("/dev/hidraw7"),
            vid: 0x054c,
            pid: 0x09cc,
            kind: AltModeKind::Ds4,
            hid_uniq: Some("02:aa:bb:cc:dd:01".to_owned()),
            usb_serial: Some("11223344".to_owned()),
        }];
        let foreign = vec![
            // Exact match -> deduped (consumed)
            ForeignUsbDevice {
                sysfs_name: "2-3".to_owned(),
                vid: 0x054c,
                pid: 0x09cc,
                bcd_device: None,
                personality: ForeignPersonality::Ds4Compat,
                confidence: IdentityConfidence::MatchedFleet,
                matched_alias: Some("Alpha".to_owned()),
                hid_uniq: Some("02:aa:bb:cc:dd:01".to_owned()),
                usb_serial: Some("11223344".to_owned()),
            },
            // Second identical match after alt[0] is already consumed -> MUST be kept!
            ForeignUsbDevice {
                sysfs_name: "2-3b".to_owned(),
                vid: 0x054c,
                pid: 0x09cc,
                bcd_device: None,
                personality: ForeignPersonality::Ds4Compat,
                confidence: IdentityConfidence::MatchedFleet,
                matched_alias: Some("Alpha".to_owned()),
                hid_uniq: Some("02:aa:bb:cc:dd:01".to_owned()),
                usb_serial: Some("11223344".to_owned()),
            },
            // Different vid -> kept
            ForeignUsbDevice {
                sysfs_name: "2-4a".to_owned(),
                vid: 0x057e,
                pid: 0x09cc,
                bcd_device: None,
                personality: ForeignPersonality::Ds4Compat,
                confidence: IdentityConfidence::CompatDeclaredPersonality,
                matched_alias: None,
                hid_uniq: Some("02:aa:bb:cc:dd:01".to_owned()),
                usb_serial: Some("11223344".to_owned()),
            },
            // Different pid -> kept
            ForeignUsbDevice {
                sysfs_name: "2-4b".to_owned(),
                vid: 0x054c,
                pid: 0x2009,
                bcd_device: None,
                personality: ForeignPersonality::Ds4Compat,
                confidence: IdentityConfidence::CompatDeclaredPersonality,
                matched_alias: None,
                hid_uniq: Some("02:aa:bb:cc:dd:01".to_owned()),
                usb_serial: Some("11223344".to_owned()),
            },
            // Different usb_serial -> kept
            ForeignUsbDevice {
                sysfs_name: "2-4c".to_owned(),
                vid: 0x054c,
                pid: 0x09cc,
                bcd_device: None,
                personality: ForeignPersonality::Ds4Compat,
                confidence: IdentityConfidence::CompatDeclaredPersonality,
                matched_alias: None,
                hid_uniq: Some("02:aa:bb:cc:dd:01".to_owned()),
                usb_serial: Some("99999999".to_owned()),
            },
            // Different hid_uniq -> kept
            ForeignUsbDevice {
                sysfs_name: "2-4d".to_owned(),
                vid: 0x054c,
                pid: 0x09cc,
                bcd_device: None,
                personality: ForeignPersonality::Ds4Compat,
                confidence: IdentityConfidence::CompatDeclaredPersonality,
                matched_alias: None,
                hid_uniq: Some("02:ff:ee:dd:cc:99".to_owned()),
                usb_serial: Some("11223344".to_owned()),
            },
            // Hidraw-less Switch Pro boot-probe -> kept
            ForeignUsbDevice {
                sysfs_name: "2-5".to_owned(),
                vid: 0x057e,
                pid: 0x2009,
                bcd_device: Some("0020".to_owned()),
                personality: ForeignPersonality::SwitchProBootProbe,
                confidence: IdentityConfidence::CompatDeclaredPersonality,
                matched_alias: None,
                hid_uniq: None,
                usb_serial: None,
            },
        ];
        let kept = filter_unmatched_foreign_usb(&alt, &foreign);
        assert_eq!(kept.len(), 6);
        assert_eq!(kept[0].sysfs_name, "2-3b");
        assert_eq!(kept[1].sysfs_name, "2-4a");
        assert_eq!(kept[2].sysfs_name, "2-4b");
        assert_eq!(kept[3].sysfs_name, "2-4c");
        assert_eq!(kept[4].sysfs_name, "2-4d");
        assert_eq!(kept[5].sysfs_name, "2-5");
    }
}
