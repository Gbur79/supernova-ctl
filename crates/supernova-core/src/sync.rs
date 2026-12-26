//! Selective fleet batch sync: copies approved configuration sections between controllers
//! or from a `deadband-supernova-backup/1` JSON snapshot without ever overwriting identity
//! colors (`light_color/*`).
//!
//! Guarantees:
//! - Strict allowlist of sections: `vibrate`, `curves`, `deadzone`, `light_param`.
//! - `light_color/*` is explicitly rejected in section parsing AND stripped/blocked before write.
//! - `curves` and `deadzone` merge orthogonally at the field level inside shared curve blocks,
//!   preserving target `page`, `key`, `trigger`, and per-curve `color`.
//! - Reuses `ops::restore_backup` with mandatory `auto_backup: true` (per-MAC backup dir),
//!   read-back verification, and reverse rollback on error.
//! - Enforces `ensure_device_fw_writable()` before any device write (`--force-unverified-fw`
//!   required for `< V1.1.9`).

use crate::error::CoreError;
use crate::fleet::{FirmwareCompat, ensure_device_fw_writable, evaluate_fw_compat};
use crate::model::CurvePoints;
use crate::ops::{RestoreReport, WriteOptions, restore_backup};
use crate::protocol::{
    encode_motion_curve, encode_stick_curve, encode_trigger_param, parse_device_info,
    parse_light_param, parse_motion_curve, parse_stick_curve, parse_trigger_param,
    parse_vibrate_param,
};
use crate::safety::{AllowedOpcode, SUPER_NOVA_DEVICE_TYPE};
use crate::snapshot::{BACKUP_FORMAT, BackupFile, from_hex, read_snapshot, to_hex};
use crate::transport::Link;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// Allowed configuration sections for selective batch synchronization.
/// Identity colors (`light_color/*`), macros, key mappings, and d-pad layout are intentionally absent.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SyncSection {
    Vibrate,
    Curves,
    Deadzone,
    LightParam,
}

impl SyncSection {
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Vibrate => "vibrate",
            Self::Curves => "curves",
            Self::Deadzone => "deadzone",
            Self::LightParam => "light_param",
        }
    }
}

const STICK_CURVE_KEYS: &[(&str, u8)] = &[("stick_curve/00/00", 0), ("stick_curve/01/00", 1)];
const TRIGGER_PARAM_KEYS: &[(&str, u8)] = &[("trigger_param/00", 0), ("trigger_param/01", 1)];
const MOTION_CURVE_KEY: &str = "motion_curve/00";

/// Parses a comma-separated list of sync sections (`vibrate,curves,deadzone,light_param`).
/// Fails closed on empty input, unknown names, or forbidden identity sections (`light_color`).
pub fn parse_sync_sections(spec: &str) -> Result<Vec<SyncSection>, CoreError> {
    let trimmed = spec.trim();
    if trimmed.is_empty() {
        return Err(CoreError::InvalidValue {
            field: "sections",
            detail: "expected comma-separated list (vibrate,curves,deadzone,light_param)"
                .to_owned(),
        });
    }
    let mut out = Vec::new();
    for raw in trimmed.split(',') {
        let name = raw.trim().to_ascii_lowercase();
        let section = match name.as_str() {
            "vibrate" => SyncSection::Vibrate,
            "curves" => SyncSection::Curves,
            "deadzone" => SyncSection::Deadzone,
            "light_param" => SyncSection::LightParam,
            "light_color" | "light-color" | "color" | "rgb" | "all" => {
                return Err(CoreError::InvalidValue {
                    field: "sections",
                    detail: format!(
                        "section '{name}' is not allowed; identity colors (light_color) are never synced (allowed: vibrate,curves,deadzone,light_param)"
                    ),
                });
            }
            "" => {
                return Err(CoreError::InvalidValue {
                    field: "sections",
                    detail: "empty entry in --sections list".to_owned(),
                });
            }
            other => {
                return Err(CoreError::InvalidValue {
                    field: "sections",
                    detail: format!(
                        "unknown section '{other}' (allowed: vibrate,curves,deadzone,light_param)"
                    ),
                });
            }
        };
        if !out.contains(&section) {
            out.push(section);
        }
    }
    Ok(out)
}

/// Returns `true` when a snapshot block key belongs to identity lighting (`light_color/*`).
#[must_use]
pub fn is_identity_color_block(key: &str) -> bool {
    key.starts_with("light_color/")
}

/// Returns the sorted, deduplicated list of block keys required for `sections`.
#[must_use]
pub fn required_sync_block_keys(sections: &[SyncSection]) -> Vec<&'static str> {
    let mut keys = Vec::new();
    for s in sections {
        match s {
            SyncSection::Vibrate => keys.push("vibrate_param"),
            SyncSection::LightParam => keys.push("light_param"),
            SyncSection::Curves | SyncSection::Deadzone => {
                keys.push("stick_curve/00/00");
                keys.push("stick_curve/01/00");
                keys.push("trigger_param/00");
                keys.push("trigger_param/01");
                keys.push(MOTION_CURVE_KEY);
            }
        }
    }
    keys.sort_unstable();
    keys.dedup();
    keys
}

fn validate_backup_header(backup: &BackupFile, role: &str) -> Result<(), CoreError> {
    if backup.format != BACKUP_FORMAT {
        return Err(CoreError::InvalidBackup(format!(
            "{role} unsupported format '{}' (expected '{BACKUP_FORMAT}')",
            backup.format
        )));
    }
    if backup.device_type != SUPER_NOVA_DEVICE_TYPE {
        return Err(CoreError::UnexpectedDeviceType {
            found: backup.device_type,
        });
    }
    Ok(())
}

fn get_block_bytes(backup: &BackupFile, key: &str, role: &str) -> Result<Vec<u8>, CoreError> {
    let hex = backup.blocks.get(key).ok_or_else(|| {
        CoreError::InvalidBackup(format!("{role} missing required block '{key}'"))
    })?;
    from_hex(hex)
}

fn merge_curve_points(
    src: CurvePoints,
    dst: CurvePoints,
    copy_curves: bool,
    copy_deadzone: bool,
) -> CurvePoints {
    CurvePoints {
        begin_deadzone: if copy_deadzone {
            src.begin_deadzone
        } else {
            dst.begin_deadzone
        },
        begin_anti_deadzone: if copy_deadzone {
            src.begin_anti_deadzone
        } else {
            dst.begin_anti_deadzone
        },
        control_points: if copy_curves {
            src.control_points
        } else {
            dst.control_points
        },
        end_deadzone: if copy_deadzone {
            src.end_deadzone
        } else {
            dst.end_deadzone
        },
        end_anti_deadzone: if copy_deadzone {
            src.end_anti_deadzone
        } else {
            dst.end_anti_deadzone
        },
    }
}

fn decode_validated_stick(
    backup: &BackupFile,
    key: &str,
    expected_stick: u8,
    role: &str,
) -> Result<crate::model::StickCurve, CoreError> {
    let bytes = get_block_bytes(backup, key, role)?;
    if bytes.len() != 21 {
        return Err(CoreError::InvalidBackup(format!(
            "{role} block '{key}' length {} != 21",
            bytes.len()
        )));
    }
    let parsed = parse_stick_curve(&bytes)?;
    parsed.validate()?;
    if parsed.stick != expected_stick {
        return Err(CoreError::InvalidBackup(format!(
            "{role} block '{key}' stick mismatch (got {}, expected {expected_stick})",
            parsed.stick
        )));
    }
    Ok(parsed)
}

fn decode_validated_trigger(
    backup: &BackupFile,
    key: &str,
    expected_trig: u8,
    role: &str,
) -> Result<crate::model::TriggerParam, CoreError> {
    let bytes = get_block_bytes(backup, key, role)?;
    if bytes.len() != 16 {
        return Err(CoreError::InvalidBackup(format!(
            "{role} block '{key}' length {} != 16",
            bytes.len()
        )));
    }
    let parsed = parse_trigger_param(&bytes)?;
    parsed.validate()?;
    if parsed.trigger != expected_trig {
        return Err(CoreError::InvalidBackup(format!(
            "{role} block '{key}' trigger mismatch (got {}, expected {expected_trig})",
            parsed.trigger
        )));
    }
    Ok(parsed)
}

fn decode_validated_motion(
    backup: &BackupFile,
    role: &str,
) -> Result<crate::model::MotionCurve, CoreError> {
    let bytes = get_block_bytes(backup, MOTION_CURVE_KEY, role)?;
    if bytes.len() != 19 {
        return Err(CoreError::InvalidBackup(format!(
            "{role} block '{MOTION_CURVE_KEY}' length {} != 19",
            bytes.len()
        )));
    }
    let parsed = parse_motion_curve(&bytes)?;
    parsed.validate()?;
    Ok(parsed)
}

/// Validates that `source` is a valid Super Nova backup containing every block required
/// for `sections` before opening any target device.
pub fn validate_sync_source(
    source: &BackupFile,
    sections: &[SyncSection],
) -> Result<(), CoreError> {
    if sections.is_empty() {
        return Err(CoreError::InvalidValue {
            field: "sections",
            detail: "at least one sync section is required".to_owned(),
        });
    }
    validate_backup_header(source, "source")?;
    if sections.contains(&SyncSection::Vibrate) {
        let bytes = get_block_bytes(source, "vibrate_param", "source")?;
        if bytes.len() != 6 {
            return Err(CoreError::InvalidBackup(format!(
                "source block 'vibrate_param' length {} != 6",
                bytes.len()
            )));
        }
        parse_vibrate_param(&bytes)?.validate()?;
    }
    if sections.contains(&SyncSection::LightParam) {
        let bytes = get_block_bytes(source, "light_param", "source")?;
        if bytes.len() != 3 {
            return Err(CoreError::InvalidBackup(format!(
                "source block 'light_param' length {} != 3",
                bytes.len()
            )));
        }
        parse_light_param(&bytes)?;
    }
    if sections.contains(&SyncSection::Curves) || sections.contains(&SyncSection::Deadzone) {
        for &(key, stick) in STICK_CURVE_KEYS {
            let _ = decode_validated_stick(source, key, stick, "source")?;
        }
        for &(key, trig) in TRIGGER_PARAM_KEYS {
            let _ = decode_validated_trigger(source, key, trig, "source")?;
        }
        let _ = decode_validated_motion(source, "source")?;
    }
    Ok(())
}

/// Builds a filtered/merged `BackupFile` containing **only** the blocks belonging to `sections`.
///
/// - Never includes `light_color/*` or any non-selected block.
/// - When only `curves` or only `deadzone` is selected, merges at field level into `target`
///   so orthogonal settings and per-curve identity fields (`page`, `key`, `trigger`, `color`)
///   remain untouched on the target pad.
pub fn merge_sync_backup(
    source: &BackupFile,
    target: &BackupFile,
    sections: &[SyncSection],
) -> Result<BackupFile, CoreError> {
    validate_sync_source(source, sections)?;
    validate_backup_header(target, "target")?;

    let copy_curves = sections.contains(&SyncSection::Curves);
    let copy_deadzone = sections.contains(&SyncSection::Deadzone);
    let mut blocks = BTreeMap::new();

    if sections.contains(&SyncSection::Vibrate) {
        let bytes = get_block_bytes(source, "vibrate_param", "source")?;
        blocks.insert("vibrate_param".to_owned(), to_hex(&bytes));
    }

    if sections.contains(&SyncSection::LightParam) {
        let bytes = get_block_bytes(source, "light_param", "source")?;
        blocks.insert("light_param".to_owned(), to_hex(&bytes));
    }

    if copy_curves || copy_deadzone {
        for &(key, stick) in STICK_CURVE_KEYS {
            let src = decode_validated_stick(source, key, stick, "source")?;
            let mut merged = decode_validated_stick(target, key, stick, "target")?;
            merged.points =
                merge_curve_points(src.points, merged.points, copy_curves, copy_deadzone);
            if copy_curves {
                merged.shape = src.shape;
                merged.axis_ratio = src.axis_ratio;
                merged.curve_type = src.curve_type;
                merged.curvature = src.curvature;
            }
            merged.validate()?;
            blocks.insert(key.to_owned(), to_hex(&encode_stick_curve(&merged)));
        }

        for &(key, trig) in TRIGGER_PARAM_KEYS {
            let src = decode_validated_trigger(source, key, trig, "source")?;
            let mut merged = decode_validated_trigger(target, key, trig, "target")?;
            merged.points =
                merge_curve_points(src.points, merged.points, copy_curves, copy_deadzone);
            if copy_curves {
                merged.hair_mode = src.hair_mode;
                merged.hair_begin = src.hair_begin;
                merged.hair_end = src.hair_end;
                merged.curve_type = src.curve_type;
                merged.curvature = src.curvature;
            }
            merged.validate()?;
            blocks.insert(key.to_owned(), to_hex(&encode_trigger_param(&merged)));
        }

        let src = decode_validated_motion(source, "source")?;
        let mut merged = decode_validated_motion(target, "target")?;
        merged.points = merge_curve_points(src.points, merged.points, copy_curves, copy_deadzone);
        if copy_curves {
            merged.axis_ratio = src.axis_ratio;
            merged.curve_type = src.curve_type;
            merged.curvature = src.curvature;
        }
        merged.validate()?;
        blocks.insert(
            MOTION_CURVE_KEY.to_owned(),
            to_hex(&encode_motion_curve(&merged)),
        );
    }

    // Defense-in-depth invariant: identity colors can never leave merge_sync_backup.
    if blocks.keys().any(|k| is_identity_color_block(k)) {
        return Err(CoreError::InvalidBackup(
            "internal invariant violated: light_color block leaked into sync payload".to_owned(),
        ));
    }

    Ok(BackupFile {
        format: BACKUP_FORMAT.to_owned(),
        device_type: SUPER_NOVA_DEVICE_TYPE,
        pad_mac: target.pad_mac.clone(),
        pad_fw: target.pad_fw.clone(),
        dongle_mac: target.dongle_mac.clone(),
        dongle_fw: target.dongle_fw.clone(),
        alias: target.alias.clone(),
        blocks,
    })
}

/// Outcome of syncing (or dry-running) one target device.
#[derive(Debug, Clone, Serialize)]
pub struct SyncTargetResult {
    pub pad_mac: String,
    pub pad_fw: String,
    pub fw_compat: FirmwareCompat,
    pub fw_would_block: bool,
    pub report: RestoreReport,
}

/// Synchronizes `sections` from `source` onto `link`.
///
/// - On real writes (`!dry_run`), enforces `ensure_device_fw_writable(link, force_unverified)`
///   and forces `auto_backup: true` (per-MAC directory via `ops::restore_backup`).
/// - On `dry_run`, reads device info and computes exact changed blocks without issuing any `SET`.
pub fn sync_device<L: Link>(
    link: &mut L,
    source: &BackupFile,
    sections: &[SyncSection],
    save: bool,
    dry_run: bool,
    force_unverified: bool,
) -> Result<SyncTargetResult, CoreError> {
    validate_sync_source(source, sections)?;
    let info_raw = link.request(AllowedOpcode::GetDeviceInfo, &[])?;
    let info = parse_device_info(&info_raw)?;
    let fw_compat = evaluate_fw_compat(&info);
    let fw_would_block = !fw_compat.allows_writes_by_default() && !force_unverified;

    if !dry_run {
        let _ = ensure_device_fw_writable(link, force_unverified)?;
    }

    let target = read_snapshot(link, false)?;
    let patch = merge_sync_backup(source, &target, sections)?;
    let opts = WriteOptions {
        save,
        auto_backup: true,
    };
    let report = restore_backup(link, &patch, opts, dry_run)?;

    Ok(SyncTargetResult {
        pad_mac: info.mac_string(),
        pad_fw: info.firmware_string(),
        fw_compat,
        fw_would_block: dry_run && fw_would_block,
        report,
    })
}

#[cfg(test)]
#[expect(clippy::unwrap_used, reason = "unit test module")]
mod tests {
    use super::*;
    use crate::model::{ConnectionKind, KEY_ID_RANGE, KEY_L4, KEY_R4, LightZone};

    struct SyncMockLink {
        fw_major: u8,
        fw_minor: u8,
        fw_patch: u8,
        mac: [u8; 6],
        blocks: BTreeMap<Vec<u8>, Vec<u8>>,
        writes: Vec<(AllowedOpcode, Vec<u8>)>,
        saves: usize,
    }

    impl SyncMockLink {
        fn key_for(op: AllowedOpcode, payload: &[u8]) -> Vec<u8> {
            let (g, o) = op.pair();
            let mut k = vec![g, o];
            k.extend_from_slice(payload);
            k
        }

        fn new(fw: (u8, u8, u8), mac: [u8; 6], vib: u8, dz: u8, cp: u8, panel_hue: u8) -> Self {
            let mut blocks = BTreeMap::new();
            blocks.insert(
                Self::key_for(AllowedOpcode::GetVibrateParam, &[]),
                vec![vib, vib, 0x00, 0x00, vib, vib],
            );
            blocks.insert(
                Self::key_for(AllowedOpcode::GetLightParam, &[]),
                vec![0x32, 0x32, 0x05],
            );
            for z in LightZone::UI_ZONES {
                let zone = z as u8;
                let hue = if zone == LightZone::Panel as u8 {
                    panel_hue
                } else {
                    0x55
                };
                blocks.insert(
                    Self::key_for(AllowedOpcode::GetLightColor, &[zone]),
                    vec![
                        zone, hue, 0x64, 0x06, 0x00, 0x64, 0x06, 0xaa, 0x64, 0x06, 0x2a, 0x64, 0x06,
                    ],
                );
            }
            blocks.insert(
                Self::key_for(AllowedOpcode::GetDpadParam, &[]),
                vec![0x00, 0x00, 0x01, 0x00, 0x00, 0x00],
            );
            for s in [0u8, 1u8] {
                blocks.insert(
                    Self::key_for(AllowedOpcode::GetStickCurve, &[s, 0x00]),
                    vec![
                        s, 0, 0, 0, 0x11, 0x22, 0x33, 1, 0x32, dz, 2, cp, cp, 0x32, 0x32, 0x46,
                        0x46, 0x64, 3, 0, 0x32,
                    ],
                );
                blocks.insert(
                    Self::key_for(AllowedOpcode::GetStickMapping, &[s]),
                    vec![s, 0x64, 0x28, 0x50, 0, 0, 0, 0, 0x32, 0x32, 0, 0],
                );
            }
            for t in [0u8, 1u8] {
                blocks.insert(
                    Self::key_for(AllowedOpcode::GetTriggerParam, &[t]),
                    vec![
                        t, 0, 0x0a, 0x14, dz, 2, cp, cp, 0x32, 0x32, 0x46, 0x46, 0x5f, 3, 0, 0x32,
                    ],
                );
            }
            blocks.insert(
                Self::key_for(AllowedOpcode::GetMotionCurve, &[0x00]),
                vec![
                    0, 0, 0, 0x44, 0x55, 0x66, 0x32, dz, 2, cp, cp, 0x32, 0x32, 0x46, 0x46, 0x64,
                    3, 0, 0x32,
                ],
            );
            blocks.insert(
                Self::key_for(AllowedOpcode::GetMotionMapping, &[]),
                vec![0x28, 0x28, 0, 0, 0, 0, 0, 0x32, 0x32, 0, 0],
            );
            for k_id in KEY_ID_RANGE {
                blocks.insert(
                    Self::key_for(AllowedOpcode::GetKeyMapping, &[0x00, k_id]),
                    vec![0, 0, 0, 0, 0, 0, k_id, 0, 0, 0, 1, 1, k_id, 0, 0, 0],
                );
            }
            for mk in [KEY_L4, KEY_R4] {
                blocks.insert(
                    Self::key_for(AllowedOpcode::GetMacroStep, &[mk, 0x00]),
                    vec![mk, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
                );
            }
            Self {
                fw_major: fw.0,
                fw_minor: fw.1,
                fw_patch: fw.2,
                mac,
                blocks,
                writes: Vec::new(),
                saves: 0,
            }
        }
    }

    impl Link for SyncMockLink {
        fn connection_kind(&self) -> ConnectionKind {
            ConnectionKind::WiredUsbC
        }

        fn request(&mut self, opcode: AllowedOpcode, payload: &[u8]) -> Result<Vec<u8>, CoreError> {
            match opcode {
                AllowedOpcode::GetDeviceInfo => Ok(vec![
                    SUPER_NOVA_DEVICE_TYPE,
                    self.fw_major,
                    self.fw_minor * 10 + self.fw_patch,
                    self.mac[0],
                    self.mac[1],
                    self.mac[2],
                    self.mac[3],
                    self.mac[4],
                    self.mac[5],
                    80,
                    0,
                ]),
                AllowedOpcode::SaveConfigPage => {
                    self.saves += 1;
                    Ok(vec![0x00])
                }
                AllowedOpcode::SetVibrateParam => {
                    self.writes.push((opcode, payload.to_vec()));
                    self.blocks.insert(
                        Self::key_for(AllowedOpcode::GetVibrateParam, &[]),
                        payload.to_vec(),
                    );
                    Ok(vec![0x00])
                }
                AllowedOpcode::SetLightParam => {
                    self.writes.push((opcode, payload.to_vec()));
                    self.blocks.insert(
                        Self::key_for(AllowedOpcode::GetLightParam, &[]),
                        payload.to_vec(),
                    );
                    Ok(vec![0x00])
                }
                AllowedOpcode::SetLightColor => {
                    self.writes.push((opcode, payload.to_vec()));
                    self.blocks.insert(
                        Self::key_for(AllowedOpcode::GetLightColor, &[payload[0]]),
                        payload.to_vec(),
                    );
                    Ok(vec![0x00])
                }
                AllowedOpcode::SetStickCurve => {
                    self.writes.push((opcode, payload.to_vec()));
                    self.blocks.insert(
                        Self::key_for(AllowedOpcode::GetStickCurve, &[payload[0], 0x00]),
                        payload.to_vec(),
                    );
                    Ok(vec![0x00])
                }
                AllowedOpcode::SetTriggerParam => {
                    self.writes.push((opcode, payload.to_vec()));
                    self.blocks.insert(
                        Self::key_for(AllowedOpcode::GetTriggerParam, &[payload[0]]),
                        payload.to_vec(),
                    );
                    Ok(vec![0x00])
                }
                AllowedOpcode::SetMotionCurve => {
                    self.writes.push((opcode, payload.to_vec()));
                    self.blocks.insert(
                        Self::key_for(AllowedOpcode::GetMotionCurve, &[0x00]),
                        payload.to_vec(),
                    );
                    Ok(vec![0x00])
                }
                _ => self
                    .blocks
                    .get(&Self::key_for(opcode, payload))
                    .cloned()
                    .ok_or(CoreError::InvalidFrame {
                        reason: "unexpected mock opcode",
                    }),
            }
        }

        fn read_raw_report(
            &mut self,
            _timeout: std::time::Duration,
        ) -> Result<Option<[u8; crate::protocol::IN_REPORT_LEN]>, CoreError> {
            Ok(None)
        }
    }

    fn make_pair() -> (BackupFile, BackupFile) {
        let mut src_link = SyncMockLink::new((1, 2, 4), [2, 0, 0, 0, 0, 1], 80, 9, 0x25, 0x99);
        let mut tgt_link = SyncMockLink::new((1, 2, 4), [2, 0, 0, 0, 0, 2], 40, 4, 0x1e, 0x11);
        let src = read_snapshot(&mut src_link, false).unwrap();
        let tgt = read_snapshot(&mut tgt_link, false).unwrap();
        (src, tgt)
    }

    fn make_divergent_pair() -> (BackupFile, BackupFile) {
        let mut src_link = SyncMockLink::new((1, 2, 4), [2, 0, 0, 0, 0, 1], 80, 9, 0x25, 0x99);
        src_link.blocks.insert(
            SyncMockLink::key_for(AllowedOpcode::GetLightParam, &[]),
            vec![0x40, 0x40, 0x05],
        );
        for s in [0u8, 1u8] {
            src_link.blocks.insert(
                SyncMockLink::key_for(AllowedOpcode::GetStickCurve, &[s, 0x00]),
                vec![
                    s, 0, 0, 0, 0xaa, 0xbb, 0xcc, 1, 0x3c, 9, 5, 0x25, 0x25, 0x32, 0x32, 0x46,
                    0x46, 0x5a, 6, 0, 0x40,
                ],
            );
        }
        for t in [0u8, 1u8] {
            src_link.blocks.insert(
                SyncMockLink::key_for(AllowedOpcode::GetTriggerParam, &[t]),
                vec![
                    t, 0, 0x0f, 0x28, 9, 5, 0x25, 0x25, 0x32, 0x32, 0x46, 0x46, 0x5a, 6, 0, 0x40,
                ],
            );
        }
        src_link.blocks.insert(
            SyncMockLink::key_for(AllowedOpcode::GetMotionCurve, &[0x00]),
            vec![
                0, 0, 0, 0xdd, 0xee, 0xff, 0x3c, 9, 5, 0x25, 0x25, 0x32, 0x32, 0x46, 0x46, 0x5a, 6,
                0, 0x40,
            ],
        );
        let mut tgt_link = SyncMockLink::new((1, 2, 4), [2, 0, 0, 0, 0, 2], 40, 4, 0x1e, 0x11);
        let src = read_snapshot(&mut src_link, false).unwrap();
        let tgt = read_snapshot(&mut tgt_link, false).unwrap();
        (src, tgt)
    }

    #[test]
    fn parse_sync_sections_accepts_valid_dedups_and_rejects_identity_color() {
        let parsed =
            parse_sync_sections("vibrate, curves, vibrate, deadzone, light_param").unwrap();
        assert_eq!(
            parsed,
            vec![
                SyncSection::Vibrate,
                SyncSection::Curves,
                SyncSection::Deadzone,
                SyncSection::LightParam,
            ]
        );
        for bad in [
            "",
            "vibrate,",
            "unknown",
            "light_color",
            "vibrate,light_color",
            "rgb",
            "all",
        ] {
            assert!(
                parse_sync_sections(bad).is_err(),
                "expected error for '{bad}'"
            );
        }
    }

    #[test]
    fn required_block_keys_excludes_identity_colors() {
        let keys = required_sync_block_keys(&[
            SyncSection::Vibrate,
            SyncSection::LightParam,
            SyncSection::Curves,
            SyncSection::Deadzone,
        ]);
        assert_eq!(
            keys,
            vec![
                "light_param",
                "motion_curve/00",
                "stick_curve/00/00",
                "stick_curve/01/00",
                "trigger_param/00",
                "trigger_param/01",
                "vibrate_param",
            ]
        );
        assert!(keys.iter().all(|k| !is_identity_color_block(k)));
        assert!(is_identity_color_block("light_color/04"));
    }

    #[test]
    fn merge_deadzone_only_preserves_target_curve_points_and_color() {
        let (src, tgt) = make_divergent_pair();
        let patch = merge_sync_backup(&src, &tgt, &[SyncSection::Deadzone]).unwrap();
        assert_eq!(patch.blocks.len(), 5);
        assert!(!patch.blocks.contains_key("vibrate_param"));
        assert!(!patch.blocks.contains_key("light_param"));
        assert!(patch.blocks.keys().all(|k| !is_identity_color_block(k)));

        let stick =
            parse_stick_curve(&from_hex(&patch.blocks["stick_curve/00/00"]).unwrap()).unwrap();
        assert_eq!(stick.points.begin_deadzone, 9);
        assert_eq!(stick.points.begin_anti_deadzone, 5);
        assert_eq!(stick.points.end_deadzone, 0x5a);
        assert_eq!(stick.points.end_anti_deadzone, 6);
        assert_eq!(stick.points.control_points[0], (0x1e, 0x1e));
        assert_eq!(stick.axis_ratio, 0x32);
        assert_eq!(stick.curvature, 0x32);
        assert_eq!(stick.color, [0x11, 0x22, 0x33]);

        let trig =
            parse_trigger_param(&from_hex(&patch.blocks["trigger_param/00"]).unwrap()).unwrap();
        assert_eq!(trig.points.begin_deadzone, 9);
        assert_eq!(trig.points.begin_anti_deadzone, 5);
        assert_eq!(trig.points.end_deadzone, 0x5a);
        assert_eq!(trig.points.end_anti_deadzone, 6);
        assert_eq!(trig.points.control_points[0], (0x1e, 0x1e));
        assert_eq!(trig.hair_begin, 0x0a);
        assert_eq!(trig.hair_end, 0x14);
        assert_eq!(trig.curvature, 0x32);

        let motion =
            parse_motion_curve(&from_hex(&patch.blocks["motion_curve/00"]).unwrap()).unwrap();
        assert_eq!(motion.points.begin_deadzone, 9);
        assert_eq!(motion.points.begin_anti_deadzone, 5);
        assert_eq!(motion.points.end_deadzone, 0x5a);
        assert_eq!(motion.points.end_anti_deadzone, 6);
        assert_eq!(motion.points.control_points[0], (0x1e, 0x1e));
        assert_eq!(motion.axis_ratio, 0x32);
        assert_eq!(motion.curvature, 0x32);
        assert_eq!(motion.color, [0x44, 0x55, 0x66]);
    }

    #[test]
    fn merge_curves_only_preserves_target_deadzone_and_color() {
        let (src, tgt) = make_divergent_pair();
        let patch = merge_sync_backup(&src, &tgt, &[SyncSection::Curves]).unwrap();
        let stick =
            parse_stick_curve(&from_hex(&patch.blocks["stick_curve/00/00"]).unwrap()).unwrap();
        assert_eq!(stick.points.begin_deadzone, 4);
        assert_eq!(stick.points.begin_anti_deadzone, 2);
        assert_eq!(stick.points.end_deadzone, 0x64);
        assert_eq!(stick.points.end_anti_deadzone, 3);
        assert_eq!(stick.points.control_points[0], (0x25, 0x25));
        assert_eq!(stick.axis_ratio, 0x3c);
        assert_eq!(stick.curvature, 0x40);
        assert_eq!(stick.color, [0x11, 0x22, 0x33]);

        let trig =
            parse_trigger_param(&from_hex(&patch.blocks["trigger_param/00"]).unwrap()).unwrap();
        assert_eq!(trig.points.begin_deadzone, 4);
        assert_eq!(trig.points.end_deadzone, 0x5f);
        assert_eq!(trig.points.control_points[0], (0x25, 0x25));
        assert_eq!(trig.hair_begin, 0x0f);
        assert_eq!(trig.hair_end, 0x28);
        assert_eq!(trig.curvature, 0x40);

        let motion =
            parse_motion_curve(&from_hex(&patch.blocks["motion_curve/00"]).unwrap()).unwrap();
        assert_eq!(motion.points.begin_deadzone, 4);
        assert_eq!(motion.points.end_deadzone, 0x64);
        assert_eq!(motion.points.control_points[0], (0x25, 0x25));
        assert_eq!(motion.axis_ratio, 0x3c);
        assert_eq!(motion.curvature, 0x40);
        assert_eq!(motion.color, [0x44, 0x55, 0x66]);
    }

    #[test]
    fn merge_vibrate_and_light_param_never_copies_light_color() {
        let (src, tgt) = make_divergent_pair();
        assert_ne!(src.blocks["light_param"], tgt.blocks["light_param"]);
        let patch = merge_sync_backup(&src, &tgt, &[SyncSection::Vibrate, SyncSection::LightParam])
            .unwrap();
        assert_eq!(patch.blocks.len(), 2);
        assert_eq!(patch.blocks["vibrate_param"], src.blocks["vibrate_param"]);
        assert_eq!(patch.blocks["light_param"], src.blocks["light_param"]);
        assert!(patch.blocks.keys().all(|k| !is_identity_color_block(k)));
        assert_eq!(patch.pad_mac, tgt.pad_mac);
    }

    #[test]
    fn validate_sync_source_rejects_missing_block_and_bad_format() {
        let (mut src, _) = make_pair();
        assert!(validate_sync_source(&src, &[]).is_err());
        src.blocks.remove("vibrate_param");
        assert!(validate_sync_source(&src, &[SyncSection::Vibrate]).is_err());
        src.blocks.remove("motion_curve/00");
        assert!(validate_sync_source(&src, &[SyncSection::Deadzone]).is_err());
        assert!(validate_sync_source(&src, &[SyncSection::Curves]).is_err());
        src.format = "wrong/1".to_owned();
        assert!(validate_sync_source(&src, &[SyncSection::LightParam]).is_err());
    }

    #[test]
    fn sync_device_blocks_unverified_fw_without_force_and_allows_dry_run() {
        let (src, _) = make_pair();
        let mut old_pad = SyncMockLink::new((1, 1, 8), [2, 0, 0, 0, 0, 9], 40, 4, 0x1e, 0x11);
        let dry = sync_device(
            &mut old_pad,
            &src,
            &[SyncSection::Vibrate],
            true,
            true,
            false,
        )
        .unwrap();
        assert!(dry.fw_would_block);
        assert_eq!(dry.report.changed_blocks, vec!["vibrate_param"]);
        assert!(old_pad.writes.is_empty());
        assert_eq!(old_pad.saves, 0);

        let dry_forced = sync_device(
            &mut old_pad,
            &src,
            &[SyncSection::Vibrate],
            true,
            true,
            true,
        )
        .unwrap();
        assert!(!dry_forced.fw_would_block);
        assert!(old_pad.writes.is_empty());

        let err = sync_device(
            &mut old_pad,
            &src,
            &[SyncSection::Vibrate],
            true,
            false,
            false,
        )
        .unwrap_err();
        assert!(matches!(err, CoreError::UnverifiedFirmware { .. }));
        assert!(old_pad.writes.is_empty());
    }

    #[test]
    fn sync_device_dry_run_and_unchanged_never_write() {
        let (src, _) = make_pair();
        let mut same_pad = SyncMockLink::new((1, 2, 4), [2, 0, 0, 0, 0, 3], 80, 9, 0x25, 0x11);
        let dry_ok = sync_device(
            &mut same_pad,
            &src,
            &[SyncSection::Vibrate],
            true,
            true,
            false,
        )
        .unwrap();
        assert!(!dry_ok.fw_would_block);

        let res = sync_device(
            &mut same_pad,
            &src,
            &[
                SyncSection::Vibrate,
                SyncSection::Curves,
                SyncSection::Deadzone,
                SyncSection::LightParam,
            ],
            true,
            false,
            false,
        )
        .unwrap();
        assert!(!res.fw_would_block);
        assert!(res.report.changed_blocks.is_empty());
        assert!(same_pad.writes.is_empty());
        assert_eq!(same_pad.saves, 0);
    }
}
