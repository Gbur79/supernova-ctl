//! Read-only firmware intelligence: version change detection vs `fleet.json`,
//! empirically verified block annotations (`V1.1.9` vs `V1.2.4`), and a
//! pre-update safety checklist combining backup presence and P1 USB diagnostics.
//!
//! Strictly read-only: firmware flashing opcodes (`0x53/*`, `0x84/0x03`) remain
//! hard-blocked in [`crate::safety`]. Official firmware updates must be run
//! through *GameSir Connect* over a direct, stable USB-C cable.

use crate::fleet::{FW_FULL_VERIFIED, FW_READ_VERIFIED, FirmwareCompat, FleetEntry};
use crate::model::format_mac;
use crate::safety::{PID_DONGLE, PID_WIRED, VENDOR_ID, is_blacklisted};
use crate::usb_topology::{KernelLogStatus, UsbDoctorFullReport};
use serde::{Deserialize, Serialize};
use std::fs;
use std::path::Path;

pub const FW_INTEL_FORMAT: &str = "supernova-fw-intel/1";

/// Kernel log phrases and errno tokens indicating unstable USB-C cabling or enumeration faults.
const USB_ERROR_PHRASES: &[&str] = &["device descriptor read", "not accepting address"];
const USB_ERRNO_CODES: &[&str] = &["-71", "-110", "-32"];

fn has_usb_error_line(line: &str) -> bool {
    let lower = line.to_ascii_lowercase();
    if USB_ERROR_PHRASES.iter().any(|p| lower.contains(p)) {
        return true;
    }
    lower
        .split(|c: char| c.is_ascii_whitespace() || matches!(c, '(' | ')' | ',' | ':' | '=' | ';'))
        .any(|tok| USB_ERRNO_CODES.contains(&tok))
}

/// Hard-blocked firmware/bootloader opcode labels exposed in reports.
pub const BLOCKED_FW_OPCODES: &[&str] = &["0x53/* (DFU/FW update)", "0x84/0x03 (SetISPMode)"];

/// Classification of the firmware delta relative to `fleet.json` (`last_fw`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FwChangeKind {
    Unchanged,
    Upgraded,
    Downgraded,
    FirstSeen,
    Unknown,
}

impl FwChangeKind {
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Unchanged => "unchanged",
            Self::Upgraded => "upgraded",
            Self::Downgraded => "downgraded",
            Self::FirstSeen => "first_seen",
            Self::Unknown => "unknown",
        }
    }
}

/// Summary of controller and dongle firmware versions compared to `fleet.json`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct FwChangeSummary {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub previous_fw: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub current_fw: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub dongle_previous_fw: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub dongle_current_fw: Option<String>,
    pub dongle_changed: bool,
    pub change_kind: FwChangeKind,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub compat: Option<FirmwareCompat>,
}

/// Verified configuration block note across known `T4NPro` firmware revisions.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct FwBlockAnnotation {
    pub range: &'static str,
    pub status: &'static str,
    pub summary: String,
}

/// Outcome of a single pre-update safety check.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ChecklistStatus {
    Pass,
    Warn,
    Fail,
    Skipped,
}

impl ChecklistStatus {
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Pass => "pass",
            Self::Warn => "warn",
            Self::Fail => "fail",
            Self::Skipped => "skipped",
        }
    }
}

/// One actionable pre-update checklist entry.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct ChecklistItem {
    pub id: &'static str,
    pub status: ChecklistStatus,
    pub title: &'static str,
    pub detail: String,
}

/// Snapshot of an existing per-controller or global backup directory.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct BackupDirStatus {
    pub path: String,
    pub count: usize,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub latest_file: Option<String>,
}

/// Input bundle assembled by CLI/GUI callers before pure report synthesis.
#[derive(Debug, Clone, Default)]
pub struct FwIntelInputs<'a> {
    pub entry: Option<&'a FleetEntry>,
    pub live_mac: Option<[u8; 6]>,
    pub current_fw: Option<&'a str>,
    pub current_dongle_fw: Option<&'a str>,
    pub backup_status: Option<BackupDirStatus>,
    pub usb_report: Option<&'a UsbDoctorFullReport>,
    pub notes: Vec<String>,
}

/// Full read-only report emitted by `supernova-ctl doctor firmware [--json]`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct FwIntelReport {
    pub format: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub device_alias: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mac: Option<String>,
    pub fw_change: FwChangeSummary,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub backup: Option<BackupDirStatus>,
    pub flashing_blocked: bool,
    pub blocked_opcodes: Vec<&'static str>,
    pub block_annotations: Vec<FwBlockAnnotation>,
    pub checklist: Vec<ChecklistItem>,
    pub notes: Vec<String>,
}

/// Parses `"V<major>.<minor>.<patch>"` or `"<major>.<minor>.<patch>"` (case-insensitive `v`).
#[must_use]
pub fn parse_fw_semver(fw: &str) -> Option<(u8, u8, u8)> {
    let trimmed = fw.trim();
    let ver = trimmed
        .strip_prefix('V')
        .or_else(|| trimmed.strip_prefix('v'))
        .unwrap_or(trimmed);
    let mut parts = ver.split('.');
    let (Some(maj), Some(min), Some(pat), None) =
        (parts.next(), parts.next(), parts.next(), parts.next())
    else {
        return None;
    };
    let maj = maj.parse::<u8>().ok()?;
    let min = min.parse::<u8>().ok()?;
    let pat = pat.parse::<u8>().ok()?;
    Some((maj, min, pat))
}

/// Evaluates [`FirmwareCompat`] for a firmware string using canonical thresholds from `fleet`.
#[must_use]
pub fn evaluate_fw_compat_str(fw: &str) -> Option<FirmwareCompat> {
    let ver = parse_fw_semver(fw)?;
    if ver >= FW_FULL_VERIFIED {
        Some(FirmwareCompat::FullVerified)
    } else if ver >= FW_READ_VERIFIED {
        Some(FirmwareCompat::ReadVerified)
    } else {
        Some(FirmwareCompat::UnverifiedOlder)
    }
}

/// Classifies the change between `previous` (`fleet.json` `last_fw`) and `current`.
#[must_use]
pub fn classify_fw_change(previous: Option<&str>, current: Option<&str>) -> FwChangeKind {
    let prev = previous.map(str::trim).filter(|s| !s.is_empty());
    let curr = current.map(str::trim).filter(|s| !s.is_empty());
    match (prev, curr) {
        (None, Some(c)) if parse_fw_semver(c).is_some() => FwChangeKind::FirstSeen,
        (Some(p), Some(c)) => match (parse_fw_semver(p), parse_fw_semver(c)) {
            (Some(pv), Some(cv)) if cv > pv => FwChangeKind::Upgraded,
            (Some(pv), Some(cv)) if cv < pv => FwChangeKind::Downgraded,
            (Some(_), Some(_)) => FwChangeKind::Unchanged,
            _ if p.eq_ignore_ascii_case(c) => FwChangeKind::Unchanged,
            _ => FwChangeKind::Unknown,
        },
        _ => FwChangeKind::Unknown,
    }
}

/// `(group, op)` pairs checked against [`crate::safety::is_blacklisted`].
pub const BLOCKED_FW_OPCODE_PAIRS: [(u8, u8); 2] = [(0x53, 0x00), (0x84, 0x03)];

/// Returns `true` when every `(group, op)` in `opcodes` is hard-blocked by [`crate::safety`].
#[must_use]
pub fn are_fw_opcodes_blocked(opcodes: &[(u8, u8)]) -> bool {
    !opcodes.is_empty() && opcodes.iter().all(|&(g, o)| is_blacklisted(g, o))
}

/// Compares dongle firmware strings case-insensitively when both are present.
#[must_use]
pub fn did_dongle_fw_change(previous: Option<&str>, current: Option<&str>) -> bool {
    let prev = previous.map(str::trim).filter(|s| !s.is_empty());
    let curr = current.map(str::trim).filter(|s| !s.is_empty());
    match (prev, curr) {
        (Some(p), Some(c)) => !p.eq_ignore_ascii_case(c),
        _ => false,
    }
}

/// Produces honest block-level annotations derived from empirical `V1.1.9` vs `V1.2.4` testing.
#[must_use]
pub fn known_block_annotations(
    previous_fw: Option<&str>,
    current_fw: Option<&str>,
) -> Vec<FwBlockAnnotation> {
    let mut notes = vec![
        FwBlockAnnotation {
            range: "0x01..0x0A",
            status: "identical_layout",
            summary: "All 61 config block lengths and wire layouts are identical between verified V1.1.9 and V1.2.4 snapshots.".to_owned(),
        },
        FwBlockAnnotation {
            range: "0x07/0x03..0x04",
            status: "quirk",
            summary: "Zones 0..=4 (Home, Pedestal, Left, Right, Panel) retain only led0 on V1.2.4; zones 5..=6 (ABXY, BAYX) retain led0..3.".to_owned(),
        },
        FwBlockAnnotation {
            range: "0x04/0x01..0x04 & 0x07/0x01",
            status: "quirk",
            summary: "V1.2.4 accepts out-of-range RAM values without clamping; supernova-core enforces host-side bounds.".to_owned(),
        },
        FwBlockAnnotation {
            range: "0x0A/0x06 & 0x0A/0x08",
            status: "verified",
            summary: "Calibration status reads return 0x01 on V1.2.4 (stick/trigger and gyro).".to_owned(),
        },
        FwBlockAnnotation {
            range: "0x53/* & 0x84/0x03",
            status: "blocked",
            summary: "Firmware flashing and ISP/DFU entry opcodes are hard-blocked; use official GameSir Connect over direct USB-C.".to_owned(),
        },
    ];

    let parsed_prev = previous_fw.and_then(parse_fw_semver);
    let parsed_curr = current_fw.and_then(parse_fw_semver);
    if let (Some(prev), Some(curr)) = (parsed_prev, parsed_curr)
        && prev < FW_FULL_VERIFIED
        && curr >= FW_FULL_VERIFIED
    {
        notes.insert(
            0,
            FwBlockAnnotation {
                range: "transition",
                status: "tier_change",
                summary: format!(
                    "Transition crossed V1.2.4 (V{}.{}.{} -> V{}.{}.{}): full RAM writes and SaveConfigPage are verified on V1.2.4+.",
                    prev.0, prev.1, prev.2, curr.0, curr.1, curr.2
                ),
            },
        );
    }
    if let Some(curr) = parsed_curr
        && curr > FW_FULL_VERIFIED
    {
        notes.push(FwBlockAnnotation {
            range: "0x01..0x0A",
            status: "unverified_newer",
            summary: format!(
                "V{}.{}.{} is newer than verified V{}.{}.{}; run read-only 'supernova-ctl diff <backup.json>' before any write.",
                curr.0, curr.1, curr.2, FW_FULL_VERIFIED.0, FW_FULL_VERIFIED.1, FW_FULL_VERIFIED.2
            ),
        });
    }
    notes
}

/// Counts `*.json` regular files in `dir` without creating or modifying anything.
#[must_use]
pub fn inspect_backup_dir_at(dir: &Path) -> BackupDirStatus {
    let mut files: Vec<String> = Vec::new();
    if let Ok(entries) = fs::read_dir(dir) {
        for entry in entries.flatten() {
            let Ok(ft) = entry.file_type() else {
                continue;
            };
            if !ft.is_file() {
                continue;
            }
            let name_os = entry.file_name();
            let Some(name) = name_os.to_str() else {
                continue;
            };
            if name.ends_with(".json") {
                files.push(name.to_owned());
            }
        }
    }
    let count = files.len();
    let latest_file = files.into_iter().max();
    BackupDirStatus {
        path: dir.display().to_string(),
        count,
        latest_file,
    }
}

/// Evaluates USB cable readiness from a P1 [`UsbDoctorFullReport`].
#[must_use]
pub fn evaluate_usb_cable_readiness(report: &UsbDoctorFullReport) -> (ChecklistStatus, String) {
    let err_lines = report
        .kernel_logs
        .entries
        .iter()
        .filter(|e| has_usb_error_line(&e.line))
        .count();

    if err_lines > 0 {
        return (
            ChecklistStatus::Fail,
            format!(
                "Detected {err_lines} USB error line(s) in kernel logs (-71/-110/-32/descriptor); swap cable or use a rear motherboard USB-C port before updating."
            ),
        );
    }

    if let Some(wired) = report
        .topology
        .iter()
        .find(|d| d.vid == VENDOR_ID && d.pid == PID_WIRED)
    {
        if !wired.has_ffa0_config {
            return (
                ChecklistStatus::Warn,
                "Wired 3537:100e detected without 0xFFA0 config descriptor; reconnect and re-run doctor usb.".to_owned(),
            );
        }
        let speed = wired.speed.as_deref().unwrap_or("unknown");
        let quirk_note = if report.doctor.env.quirk_057e_2009_i == Some(false) {
            " (note: usbcore.quirks=057e:2009:i not active)"
        } else {
            ""
        };
        let log_note = if report.kernel_logs.status == KernelLogStatus::Disabled {
            " (kernel logs skipped; pass --logs to inspect -71/-110/-32 errors)"
        } else {
            ""
        };
        return (
            ChecklistStatus::Pass,
            format!(
                "Direct wired 3537:100e with 0xFFA0 ready (speed={speed}){quirk_note}{log_note}; keep cable undisturbed during updates."
            ),
        );
    }

    if !report.doctor.foreign_usb.is_empty() {
        return (
            ChecklistStatus::Warn,
            "Controller is in fallback mode (not native 3537:100e); run 'supernova-ctl doctor usb' before updating.".to_owned(),
        );
    }

    if report
        .topology
        .iter()
        .any(|d| d.vid == VENDOR_ID && d.pid == PID_DONGLE)
    {
        return (
            ChecklistStatus::Warn,
            "Only wireless dongle 3537:103e detected; connect directly via USB-C cable for firmware updates.".to_owned(),
        );
    }

    (
        ChecklistStatus::Warn,
        "No Super Nova USB device detected in sysfs; connect via direct USB-C cable to check link quality.".to_owned(),
    )
}

/// Synthesizes the pre-update safety checklist from backup status, optional P1 USB report, and FW delta.
#[must_use]
pub fn build_update_checklist(
    backup: Option<&BackupDirStatus>,
    usb_report: Option<&UsbDoctorFullReport>,
    fw_change: &FwChangeSummary,
) -> Vec<ChecklistItem> {
    let backup_item = match backup {
        Some(b) if b.count > 0 => {
            let latest = b.latest_file.as_deref().unwrap_or("-");
            ChecklistItem {
                id: "backup_present",
                status: ChecklistStatus::Pass,
                title: "Configuration backup present",
                detail: format!("Found {} JSON backup(s) (latest: {latest}).", b.count),
            }
        }
        _ => ChecklistItem {
            id: "backup_present",
            status: ChecklistStatus::Fail,
            title: "Configuration backup missing",
            detail:
                "Run 'supernova-ctl backup <file.json> --with-macros' before updating firmware."
                    .to_owned(),
        },
    };

    let (usb_status, usb_detail) = match usb_report {
        Some(rep) => evaluate_usb_cable_readiness(rep),
        None => (
            ChecklistStatus::Skipped,
            "Pass --with-usb (and optional --logs) to run the P1 cable/enumeration check."
                .to_owned(),
        ),
    };
    let usb_item = ChecklistItem {
        id: "usb_cable_readiness",
        status: usb_status,
        title: "Direct USB-C cable readiness",
        detail: usb_detail,
    };

    let flash_item = ChecklistItem {
        id: "firmware_update_channel",
        status: ChecklistStatus::Warn,
        title: "Official updater required",
        detail: "supernova-ctl blocks 0x53/* and 0x84/0x03; run updates via GameSir Connect on a rear motherboard port.".to_owned(),
    };

    let post_item = match (
        fw_change.change_kind,
        fw_change.compat,
        fw_change.dongle_changed,
    ) {
        (FwChangeKind::Unchanged, Some(FirmwareCompat::FullVerified), false) => ChecklistItem {
            id: "post_update_verify",
            status: ChecklistStatus::Pass,
            title: "Firmware baseline matches fleet.json",
            detail: "No post-update diff required unless firmware changes.".to_owned(),
        },
        _ => ChecklistItem {
            id: "post_update_verify",
            status: ChecklistStatus::Warn,
            title: "Verify config after firmware change",
            detail: "Run 'supernova-ctl diff <backup.json>' and 'supernova-ctl fleet alias set <alias> --bind-current' to refresh last_fw/last_dongle_fw.".to_owned(),
        },
    };

    vec![backup_item, usb_item, flash_item, post_item]
}

/// Pure assembly of a [`FwIntelReport`] from already-collected read-only inputs.
#[must_use]
pub fn build_fw_intel_report(inputs: FwIntelInputs<'_>) -> FwIntelReport {
    let previous_fw = inputs
        .entry
        .and_then(|e| e.last_fw.as_deref())
        .map(str::trim)
        .filter(|s| !s.is_empty());
    let current_fw = inputs.current_fw.map(str::trim).filter(|s| !s.is_empty());
    let dongle_previous_fw = inputs
        .entry
        .and_then(|e| e.last_dongle_fw.as_deref())
        .map(str::trim)
        .filter(|s| !s.is_empty());
    let current_dongle_fw = inputs
        .current_dongle_fw
        .map(str::trim)
        .filter(|s| !s.is_empty());
    let effective_current_fw = current_fw.or(previous_fw);
    let mac = inputs
        .live_mac
        .or_else(|| inputs.entry.and_then(|e| e.controller_mac))
        .map(|m| format_mac(&m));

    let change_kind = classify_fw_change(previous_fw, current_fw);
    let compat = effective_current_fw.and_then(evaluate_fw_compat_str);
    let fw_change = FwChangeSummary {
        previous_fw: previous_fw.map(str::to_owned),
        current_fw: current_fw.map(str::to_owned),
        dongle_previous_fw: dongle_previous_fw.map(str::to_owned),
        dongle_current_fw: current_dongle_fw.map(str::to_owned),
        dongle_changed: did_dongle_fw_change(dongle_previous_fw, current_dongle_fw),
        change_kind,
        compat,
    };

    let block_annotations = known_block_annotations(previous_fw, effective_current_fw);
    let checklist =
        build_update_checklist(inputs.backup_status.as_ref(), inputs.usb_report, &fw_change);

    FwIntelReport {
        format: FW_INTEL_FORMAT.to_owned(),
        device_alias: inputs.entry.map(|e| e.alias.clone()),
        mac,
        fw_change,
        backup: inputs.backup_status,
        flashing_blocked: are_fw_opcodes_blocked(&BLOCKED_FW_OPCODE_PAIRS),
        blocked_opcodes: BLOCKED_FW_OPCODES.to_vec(),
        block_annotations,
        checklist,
        notes: inputs.notes,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::usb_env::{
        ForeignPersonality, ForeignUsbDevice, IdentityConfidence, ModuleState, UsbDoctorReport,
        UsbcEnv,
    };
    use crate::usb_topology::{
        KernelLogStatus, UsbKernelLogEntry, UsbKernelLogReport, UsbTopologyDevice,
    };
    use std::time::{SystemTime, UNIX_EPOCH};

    fn make_entry(last_fw: Option<&str>, last_dongle_fw: Option<&str>) -> FleetEntry {
        FleetEntry {
            alias: "main-pad".to_owned(),
            slot: Some(1),
            controller_mac: Some([0x12, 0x34, 0x56, 0x78, 0x9a, 0xbc]),
            dongle_mac: None,
            usb_serial: None,
            ds4_uniq: None,
            panel_color: None,
            last_fw: last_fw.map(str::to_owned),
            last_dongle_fw: last_dongle_fw.map(str::to_owned),
            gyro_bias_mlsb: None,
            notes: None,
        }
    }

    fn make_usb_report(
        topology: Vec<UsbTopologyDevice>,
        foreign_usb: Vec<ForeignUsbDevice>,
        quirk: Option<bool>,
        log_lines: &[&str],
    ) -> UsbDoctorFullReport {
        UsbDoctorFullReport {
            doctor: UsbDoctorReport {
                native_usb: Vec::new(),
                foreign_usb,
                env: UsbcEnv {
                    quirk_057e_2009_i: quirk,
                    hid_nintendo: ModuleState::NotLoaded,
                    kernel_release: None,
                },
                remediation_hints: Vec::new(),
            },
            topology,
            redacted: true,
            kernel_logs: UsbKernelLogReport {
                status: if log_lines.is_empty() {
                    KernelLogStatus::Disabled
                } else {
                    KernelLogStatus::Ok
                },
                truncated: false,
                note: None,
                entries: log_lines
                    .iter()
                    .map(|l| UsbKernelLogEntry {
                        port_prefix: Some("2-3".to_owned()),
                        line: (*l).to_owned(),
                    })
                    .collect(),
            },
        }
    }

    fn make_topo_dev(
        vid: u16,
        pid: u16,
        has_ffa0_config: bool,
        speed: Option<&str>,
    ) -> UsbTopologyDevice {
        UsbTopologyDevice {
            port_path: "2-3".to_owned(),
            vid,
            pid,
            busnum: Some(2),
            devnum: Some(3),
            devpath: None,
            speed: speed.map(str::to_owned),
            bcd_device: None,
            b_num_interfaces: Some(3),
            power_control: Some("on".to_owned()),
            has_ffa0_config,
            hidraw_nodes: Vec::new(),
            input_events: Vec::new(),
            confidence: IdentityConfidence::ConfirmedNative,
            personality: None,
            matched_alias: None,
            hid_uniq: None,
            usb_serial: None,
        }
    }

    fn temp_dir(label: &str) -> std::path::PathBuf {
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .expect("clock")
            .as_nanos();
        let dir = std::env::temp_dir().join(format!(
            "supernova-fw-intel-{label}-{}-{nanos}",
            std::process::id()
        ));
        fs::create_dir_all(&dir).expect("mkdir temp");
        dir
    }

    #[test]
    fn parse_fw_semver_accepts_prefixes_and_rejects_malformed() {
        assert_eq!(parse_fw_semver("V1.2.4"), Some((1, 2, 4)));
        assert_eq!(parse_fw_semver(" v1.1.9 "), Some((1, 1, 9)));
        assert_eq!(parse_fw_semver("1.2.4"), Some((1, 2, 4)));
        assert_eq!(parse_fw_semver("0.0.0"), Some((0, 0, 0)));
        assert_eq!(parse_fw_semver("1.2"), None);
        assert_eq!(parse_fw_semver("1.2.4.5"), None);
        assert_eq!(parse_fw_semver("V1.x.4"), None);
        assert_eq!(parse_fw_semver(""), None);
        assert_eq!(parse_fw_semver("V300.0.0"), None);
    }

    #[test]
    fn evaluate_fw_compat_str_matches_exact_boundaries() {
        assert_eq!(
            evaluate_fw_compat_str("V1.2.4"),
            Some(FirmwareCompat::FullVerified)
        );
        assert_eq!(
            evaluate_fw_compat_str("V1.2.5"),
            Some(FirmwareCompat::FullVerified)
        );
        assert_eq!(
            evaluate_fw_compat_str("V1.2.3"),
            Some(FirmwareCompat::ReadVerified)
        );
        assert_eq!(
            evaluate_fw_compat_str("V1.1.9"),
            Some(FirmwareCompat::ReadVerified)
        );
        assert_eq!(
            evaluate_fw_compat_str("V1.1.8"),
            Some(FirmwareCompat::UnverifiedOlder)
        );
        assert_eq!(evaluate_fw_compat_str("bad"), None);
    }

    #[test]
    fn classify_fw_change_covers_all_transitions() {
        assert_eq!(
            classify_fw_change(Some("V1.1.9"), Some("V1.2.4")),
            FwChangeKind::Upgraded
        );
        assert_eq!(
            classify_fw_change(Some("V1.2.4"), Some("V1.1.9")),
            FwChangeKind::Downgraded
        );
        assert_eq!(
            classify_fw_change(Some("V1.2.4"), Some("v1.2.4")),
            FwChangeKind::Unchanged
        );
        assert_eq!(
            classify_fw_change(Some("V1.2.4"), Some("1.2.4")),
            FwChangeKind::Unchanged
        );
        assert_eq!(
            classify_fw_change(None, Some("V1.2.4")),
            FwChangeKind::FirstSeen
        );
        assert_eq!(
            classify_fw_change(None, Some("not-a-ver")),
            FwChangeKind::Unknown
        );
        assert_eq!(classify_fw_change(None, None), FwChangeKind::Unknown);
        assert_eq!(
            classify_fw_change(Some("V1.2.4"), None),
            FwChangeKind::Unknown
        );
        assert_eq!(
            classify_fw_change(Some("custom-a"), Some("CUSTOM-A")),
            FwChangeKind::Unchanged
        );
        assert_eq!(
            classify_fw_change(Some("custom-a"), Some("custom-b")),
            FwChangeKind::Unknown
        );
        assert_eq!(
            classify_fw_change(Some("  "), Some("V1.2.4")),
            FwChangeKind::FirstSeen
        );
    }

    #[test]
    fn dongle_change_and_safety_flag() {
        assert!(!did_dongle_fw_change(None, None));
        assert!(!did_dongle_fw_change(Some("0250917A"), None));
        assert!(!did_dongle_fw_change(None, Some("0250917A")));
        assert!(!did_dongle_fw_change(Some("0250917A"), Some("0250917a")));
        assert!(did_dongle_fw_change(Some("0250917A"), Some("0250918B")));
        assert!(are_fw_opcodes_blocked(&BLOCKED_FW_OPCODE_PAIRS));
        assert!(!are_fw_opcodes_blocked(&[]));
        assert!(!are_fw_opcodes_blocked(&[(0x53, 0x00), (0x0A, 0x01)]));
        assert!(!are_fw_opcodes_blocked(&[(0x0A, 0x01)]));
    }

    #[test]
    fn block_annotations_reflect_transition_and_newer_fw() {
        let base = known_block_annotations(Some("V1.2.4"), Some("V1.2.4"));
        assert!(!base.iter().any(|n| n.status == "tier_change"));
        assert!(!base.iter().any(|n| n.status == "unverified_newer"));
        assert!(
            base.iter()
                .any(|n| n.range == "0x01..0x0A" && n.status == "identical_layout")
        );
        assert!(
            base.iter()
                .any(|n| n.range == "0x53/* & 0x84/0x03" && n.status == "blocked")
        );

        let upgraded = known_block_annotations(Some("V1.1.9"), Some("V1.2.4"));
        assert_eq!(upgraded[0].status, "tier_change");
        assert!(upgraded[0].summary.contains("V1.1.9 -> V1.2.4"));

        let stayed_below = known_block_annotations(Some("V1.1.9"), Some("V1.2.3"));
        assert!(!stayed_below.iter().any(|n| n.status == "tier_change"));
        let stayed_above = known_block_annotations(Some("V1.2.4"), Some("V1.2.5"));
        assert!(!stayed_above.iter().any(|n| n.status == "tier_change"));

        let newer = known_block_annotations(Some("V1.2.4"), Some("V1.3.0"));
        assert!(
            newer
                .iter()
                .any(|n| n.status == "unverified_newer" && n.summary.contains("V1.3.0"))
        );
    }

    #[test]
    fn inspect_backup_dir_counts_only_json_files_and_picks_latest() {
        let missing = std::env::temp_dir().join("supernova-fw-intel-does-not-exist-xyz");
        let miss = inspect_backup_dir_at(&missing);
        assert_eq!(miss.count, 0);
        assert_eq!(miss.latest_file, None);

        let dir = temp_dir("backups");
        fs::write(dir.join("2026-01-01.json"), "{}").expect("w1");
        fs::write(dir.join("2026-12-29.json"), "{}").expect("w2");
        fs::write(dir.join("notes.txt"), "ignore").expect("w3");
        fs::create_dir_all(dir.join("subdir.json")).expect("wdir");

        let status = inspect_backup_dir_at(&dir);
        assert_eq!(status.count, 2);
        assert_eq!(status.latest_file.as_deref(), Some("2026-12-29.json"));
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn usb_cable_readiness_handles_errors_wired_foreign_dongle_and_empty() {
        let err_rep = make_usb_report(
            vec![make_topo_dev(VENDOR_ID, PID_WIRED, true, Some("12M"))],
            Vec::new(),
            Some(true),
            &["usb 2-3: device descriptor read/64, error -71"],
        );
        let (st, msg) = evaluate_usb_cable_readiness(&err_rep);
        assert_eq!(st, ChecklistStatus::Fail);
        assert!(msg.contains("1 USB error"));

        let ok_rep = make_usb_report(
            vec![make_topo_dev(VENDOR_ID, PID_WIRED, true, Some("12M"))],
            Vec::new(),
            Some(false),
            &[],
        );
        let (st, msg) = evaluate_usb_cable_readiness(&ok_rep);
        assert_eq!(st, ChecklistStatus::Pass);
        assert!(msg.contains("speed=12M"));
        assert!(msg.contains("usbcore.quirks=057e:2009:i not active"));

        let ok_quirk_on = make_usb_report(
            vec![make_topo_dev(VENDOR_ID, PID_WIRED, true, Some("12M"))],
            Vec::new(),
            Some(true),
            &[],
        );
        let (st, msg) = evaluate_usb_cable_readiness(&ok_quirk_on);
        assert_eq!(st, ChecklistStatus::Pass);
        assert!(!msg.contains("not active"));
        assert!(msg.contains("kernel logs skipped"));

        let benign_logs = make_usb_report(
            vec![make_topo_dev(VENDOR_ID, PID_WIRED, true, Some("12M"))],
            Vec::new(),
            Some(true),
            &[
                "usb 1-32: New USB device found",
                "usb 2-3: SerialNumber: SN-7100",
            ],
        );
        let (st, msg) = evaluate_usb_cable_readiness(&benign_logs);
        assert_eq!(st, ChecklistStatus::Pass);
        assert!(!msg.contains("kernel logs skipped"));

        let paren_errno = make_usb_report(
            vec![make_topo_dev(VENDOR_ID, PID_WIRED, true, Some("12M"))],
            Vec::new(),
            Some(true),
            &["usb 2-3: urb submit failed (-110)", "usb 2-3: err -32"],
        );
        let (st, msg) = evaluate_usb_cable_readiness(&paren_errno);
        assert_eq!(st, ChecklistStatus::Fail);
        assert!(msg.contains("2 USB error"));

        let no_ffa0 = make_usb_report(
            vec![make_topo_dev(VENDOR_ID, PID_WIRED, false, Some("12M"))],
            Vec::new(),
            Some(true),
            &[],
        );
        let (st, msg) = evaluate_usb_cable_readiness(&no_ffa0);
        assert_eq!(st, ChecklistStatus::Warn);
        assert!(msg.contains("without 0xFFA0"));

        let foreign = make_usb_report(
            Vec::new(),
            vec![ForeignUsbDevice {
                sysfs_name: "2-3".to_owned(),
                vid: 0x054C,
                pid: 0x09CC,
                bcd_device: None,
                personality: ForeignPersonality::Ds4Compat,
                confidence: IdentityConfidence::CompatDeclaredPersonality,
                matched_alias: None,
                hid_uniq: None,
                usb_serial: None,
            }],
            Some(true),
            &[],
        );
        let (st, msg) = evaluate_usb_cable_readiness(&foreign);
        assert_eq!(st, ChecklistStatus::Warn);
        assert!(msg.contains("fallback mode"));

        let dongle = make_usb_report(
            vec![make_topo_dev(VENDOR_ID, PID_DONGLE, true, Some("12M"))],
            Vec::new(),
            Some(true),
            &[],
        );
        let (st, msg) = evaluate_usb_cable_readiness(&dongle);
        assert_eq!(st, ChecklistStatus::Warn);
        assert!(msg.contains("3537:103e"));

        let wrong_vid_dongle = make_usb_report(
            vec![make_topo_dev(0x1234, PID_DONGLE, true, Some("12M"))],
            Vec::new(),
            Some(true),
            &[],
        );
        let (st, msg) = evaluate_usb_cable_readiness(&wrong_vid_dongle);
        assert_eq!(st, ChecklistStatus::Warn);
        assert!(msg.contains("No Super Nova"));

        let empty = make_usb_report(Vec::new(), Vec::new(), None, &[]);
        let (st, msg) = evaluate_usb_cable_readiness(&empty);
        assert_eq!(st, ChecklistStatus::Warn);
        assert!(msg.contains("No Super Nova"));
    }

    #[test]
    fn build_fw_intel_report_assembles_expected_checklist_and_delta() {
        let entry = make_entry(Some("V1.2.4"), Some("0250917A"));
        let backup = BackupDirStatus {
            path: "/backups/123456789abc".to_owned(),
            count: 3,
            latest_file: Some("snap-3.json".to_owned()),
        };
        let usb = make_usb_report(
            vec![make_topo_dev(VENDOR_ID, PID_WIRED, true, Some("12M"))],
            Vec::new(),
            Some(true),
            &[],
        );
        let rep = build_fw_intel_report(FwIntelInputs {
            entry: Some(&entry),
            live_mac: None,
            current_fw: Some("V1.2.4"),
            current_dongle_fw: Some("0250917A"),
            backup_status: Some(backup),
            usb_report: Some(&usb),
            notes: vec!["offline test".to_owned()],
        });
        assert_eq!(rep.format, FW_INTEL_FORMAT);
        assert_eq!(rep.device_alias.as_deref(), Some("main-pad"));
        assert_eq!(rep.mac.as_deref(), Some("12:34:56:78:9a:bc"));
        assert_eq!(rep.fw_change.change_kind, FwChangeKind::Unchanged);
        assert!(!rep.fw_change.dongle_changed);
        assert_eq!(rep.fw_change.compat, Some(FirmwareCompat::FullVerified));
        assert!(rep.flashing_blocked);
        assert_eq!(rep.checklist.len(), 4);
        assert_eq!(rep.checklist[0].status, ChecklistStatus::Pass);
        assert_eq!(rep.checklist[1].status, ChecklistStatus::Pass);
        assert_eq!(rep.checklist[2].status, ChecklistStatus::Warn);
        assert_eq!(rep.checklist[3].status, ChecklistStatus::Pass);

        // Missing backup + no USB + upgraded FW flips checklist statuses accordingly.
        let entry_old = make_entry(Some("V1.1.9"), Some("0250917A"));
        let rep2 = build_fw_intel_report(FwIntelInputs {
            entry: Some(&entry_old),
            live_mac: Some([0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff]),
            current_fw: Some("V1.2.4"),
            current_dongle_fw: Some("0250918B"),
            backup_status: Some(BackupDirStatus {
                path: "/empty".to_owned(),
                count: 0,
                latest_file: None,
            }),
            usb_report: None,
            notes: Vec::new(),
        });
        assert_eq!(rep2.mac.as_deref(), Some("aa:bb:cc:dd:ee:ff"));
        assert_eq!(rep2.fw_change.change_kind, FwChangeKind::Upgraded);
        assert!(rep2.fw_change.dongle_changed);
        assert_eq!(rep2.checklist[0].status, ChecklistStatus::Fail);
        assert_eq!(rep2.checklist[1].status, ChecklistStatus::Skipped);
        assert_eq!(rep2.checklist[3].status, ChecklistStatus::Warn);
        assert_eq!(rep2.block_annotations[0].status, "tier_change");

        // Dongle-only FW change flips post_update_verify to Warn even when pad FW is Unchanged.
        let rep_dongle = build_fw_intel_report(FwIntelInputs {
            entry: Some(&entry),
            current_fw: Some("V1.2.4"),
            current_dongle_fw: Some("0250918B"),
            ..FwIntelInputs::default()
        });
        assert_eq!(rep_dongle.fw_change.change_kind, FwChangeKind::Unchanged);
        assert!(rep_dongle.fw_change.dongle_changed);
        assert_eq!(rep_dongle.checklist[3].status, ChecklistStatus::Warn);

        // Blank/missing current_fw keeps change_kind Unknown and falls back to last_fw for compat.
        let rep3 = build_fw_intel_report(FwIntelInputs {
            entry: Some(&entry),
            current_fw: Some("   "),
            ..FwIntelInputs::default()
        });
        assert_eq!(rep3.fw_change.change_kind, FwChangeKind::Unknown);
        assert_eq!(rep3.fw_change.current_fw, None);
        assert_eq!(rep3.fw_change.compat, Some(FirmwareCompat::FullVerified));

        // Exhaustive as_str assertions for serialization/text stability.
        assert_eq!(FwChangeKind::Unchanged.as_str(), "unchanged");
        assert_eq!(FwChangeKind::Upgraded.as_str(), "upgraded");
        assert_eq!(FwChangeKind::Downgraded.as_str(), "downgraded");
        assert_eq!(FwChangeKind::FirstSeen.as_str(), "first_seen");
        assert_eq!(FwChangeKind::Unknown.as_str(), "unknown");
        assert_eq!(ChecklistStatus::Pass.as_str(), "pass");
        assert_eq!(ChecklistStatus::Warn.as_str(), "warn");
        assert_eq!(ChecklistStatus::Fail.as_str(), "fail");
        assert_eq!(ChecklistStatus::Skipped.as_str(), "skipped");
    }
}
