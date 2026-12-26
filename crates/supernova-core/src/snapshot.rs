//! Read-only full configuration snapshots, JSON backup/load, and diffing.
//! Format stays compatible with `deadband-supernova-backup/1` so existing
//! backups can be diffed directly.

use crate::error::CoreError;
use crate::model::{
    ConnectionKind, DeviceInfo, KEY_ID_RANGE, LightZone, MACRO_KEYS, MAX_MACRO_STEPS, VersionInfo,
};
use crate::protocol::{parse_device_info, parse_mac_address, parse_macro_step, parse_version};
use crate::safety::{AllowedOpcode, assert_is_super_nova};
use crate::transport::Link;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::fs::{self, OpenOptions};
use std::io::Write;
use std::os::unix::fs::OpenOptionsExt;
use std::path::Path;
use std::sync::atomic::{AtomicU64, Ordering};

static TMP_SEQ: AtomicU64 = AtomicU64::new(0);

pub const BACKUP_FORMAT: &str = "deadband-supernova-backup/1";

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct BackupFile {
    pub format: String,
    pub device_type: u8,
    /// Optional fleet/device metadata (backward compatible with legacy backup files).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pad_mac: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pad_fw: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub dongle_mac: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub dongle_fw: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub alias: Option<String>,
    /// Hex-encoded block payloads keyed identically to `deadband-supernova-backup/1`.
    pub blocks: BTreeMap<String, String>,
}

#[derive(Debug, Clone, Serialize)]
pub struct FullStatus {
    pub connection: ConnectionKind,
    pub device_info: DeviceInfo,
    pub dongle_version: Option<VersionInfo>,
    pub dongle_mac: Option<[u8; 6]>,
    pub stick_trigger_cal_status: u8,
    pub gyro_cal_status: u8,
}

/// Reads device identity/info (plus dongle-only `0x84/0x01, 0x02` when wireless).
pub fn read_status<L: Link>(link: &mut L) -> Result<FullStatus, CoreError> {
    let info_raw = link.request(AllowedOpcode::GetDeviceInfo, &[])?;
    let device_info = parse_device_info(&info_raw)?;
    let (dongle_version, dongle_mac) = if link.connection_kind() == ConnectionKind::Dongle24Ghz {
        let ver = link
            .request(AllowedOpcode::GetVersion, &[0x02])
            .ok()
            .and_then(|b| parse_version(&b).ok());
        let mac = link
            .request(AllowedOpcode::GetMacAddress, &[0x02])
            .ok()
            .and_then(|b| parse_mac_address(&b).ok());
        (ver, mac)
    } else {
        (None, None)
    };
    let stick_trigger_cal_status = link
        .request(AllowedOpcode::GetStickTriggerCalibration, &[])
        .ok()
        .and_then(|b| b.first().copied())
        .unwrap_or(0);
    let gyro_cal_status = link
        .request(AllowedOpcode::GetGyroCalibration, &[])
        .ok()
        .and_then(|b| b.first().copied())
        .unwrap_or(0);
    Ok(FullStatus {
        connection: link.connection_kind(),
        device_info,
        dongle_version,
        dongle_mac,
        stick_trigger_cal_status,
        gyro_cal_status,
    })
}

/// Reads all 61 configuration blocks (plus optional macro slot 0 for L4/R4).
/// Strictly read-only: never emits any `SET` or `SaveConfigPage` command.
pub fn read_snapshot<L: Link>(link: &mut L, include_macros: bool) -> Result<BackupFile, CoreError> {
    let info = link.request(AllowedOpcode::GetDeviceInfo, &[])?;
    assert_is_super_nova(&info)?;
    let mut blocks = BTreeMap::new();

    for key_id in KEY_ID_RANGE {
        let data = link.request(AllowedOpcode::GetKeyMapping, &[0x00, key_id])?;
        blocks.insert(format!("key_mapping/00/{key_id:02x}"), to_hex(&data));
    }
    for stick in [0u8, 1u8] {
        let m = link.request(AllowedOpcode::GetStickMapping, &[stick])?;
        blocks.insert(format!("stick_mapping/{stick:02x}"), to_hex(&m));
        let c = link.request(AllowedOpcode::GetStickCurve, &[stick, 0x00])?;
        blocks.insert(format!("stick_curve/{stick:02x}/00"), to_hex(&c));
    }
    for trig in [0u8, 1u8] {
        let t = link.request(AllowedOpcode::GetTriggerParam, &[trig])?;
        blocks.insert(format!("trigger_param/{trig:02x}"), to_hex(&t));
    }
    let vib = link.request(AllowedOpcode::GetVibrateParam, &[])?;
    blocks.insert("vibrate_param".to_owned(), to_hex(&vib));
    let lp = link.request(AllowedOpcode::GetLightParam, &[])?;
    blocks.insert("light_param".to_owned(), to_hex(&lp));
    for z in LightZone::UI_ZONES {
        let zone = z as u8;
        let lc = link.request(AllowedOpcode::GetLightColor, &[zone])?;
        blocks.insert(format!("light_color/{zone:02x}"), to_hex(&lc));
    }
    let dpad = link.request(AllowedOpcode::GetDpadParam, &[])?;
    blocks.insert("dpad_param".to_owned(), to_hex(&dpad));
    let mc = link.request(AllowedOpcode::GetMotionCurve, &[0x00])?;
    blocks.insert("motion_curve/00".to_owned(), to_hex(&mc));
    let mm = link.request(AllowedOpcode::GetMotionMapping, &[])?;
    blocks.insert("motion_mapping".to_owned(), to_hex(&mm));

    if include_macros {
        for key in MACRO_KEYS {
            for idx in 0..MAX_MACRO_STEPS {
                let step = link.request(AllowedOpcode::GetMacroStep, &[key, idx])?;
                let parsed = parse_macro_step(&step)?;
                // Always retain the empty terminator slot (slot 00 for empty macros,
                // preserving deadband-supernova-backup/1 compatibility; slot N for N-step
                // macros so restore cleanly terminates over longer existing macros).
                let is_empty = parsed.is_empty();
                blocks.insert(format!("macro_step/{key:02x}/{idx:02x}"), to_hex(&step));
                if is_empty {
                    break;
                }
            }
        }
    }

    let parsed_info = parse_device_info(&info).ok();
    Ok(BackupFile {
        format: BACKUP_FORMAT.to_owned(),
        device_type: info[0],
        pad_mac: parsed_info.map(|d| d.mac_string()),
        pad_fw: parsed_info.map(|d| d.firmware_string()),
        dongle_mac: None,
        dongle_fw: None,
        alias: None,
        blocks,
    })
}

pub fn save_backup_json(path: &Path, backup: &BackupFile) -> Result<(), CoreError> {
    if let Some(parent) = path.parent()
        && !parent.as_os_str().is_empty()
    {
        fs::create_dir_all(parent).map_err(|source| CoreError::Io {
            context: parent.display().to_string(),
            source,
        })?;
    }
    let json = serde_json::to_string_pretty(backup)?;
    let parent = path
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or_else(|| Path::new("."));
    let fname = path
        .file_name()
        .and_then(|n| n.to_str())
        .unwrap_or("backup.json");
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
            source,
        });
    }
    Ok(())
}

pub fn load_backup_json(path: &Path) -> Result<BackupFile, CoreError> {
    let raw = fs::read_to_string(path).map_err(|source| CoreError::Io {
        context: path.display().to_string(),
        source,
    })?;
    let parsed: BackupFile = serde_json::from_str(&raw)?;
    if parsed.format != BACKUP_FORMAT {
        return Err(CoreError::InvalidBackup(format!(
            "unsupported format '{}' (expected '{BACKUP_FORMAT}')",
            parsed.format
        )));
    }
    Ok(parsed)
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct BlockDiff {
    pub key: String,
    pub before: Option<String>,
    pub after: Option<String>,
}

/// Computes sorted per-block differences between two snapshots.
#[must_use]
pub fn diff_snapshots(before: &BackupFile, after: &BackupFile) -> Vec<BlockDiff> {
    let mut keys: Vec<&String> = before.blocks.keys().chain(after.blocks.keys()).collect();
    keys.sort();
    keys.dedup();
    let mut diffs = Vec::new();
    for key in keys {
        let a = before.blocks.get(key);
        let b = after.blocks.get(key);
        if a != b {
            diffs.push(BlockDiff {
                key: key.clone(),
                before: a.cloned(),
                after: b.cloned(),
            });
        }
    }
    diffs
}

#[must_use]
pub fn to_hex(bytes: &[u8]) -> String {
    let mut out = String::with_capacity(bytes.len() * 2);
    for b in bytes {
        use std::fmt::Write;
        let _ = write!(&mut out, "{b:02x}");
    }
    out
}

pub fn from_hex(s: &str) -> Result<Vec<u8>, CoreError> {
    let clean: String = s.chars().filter(|c| !c.is_whitespace()).collect();
    if clean.len() % 2 != 0 {
        return Err(CoreError::InvalidBackup(format!(
            "odd hex length in block: '{}'",
            clean.len()
        )));
    }
    let mut out = Vec::with_capacity(clean.len() / 2);
    for i in (0..clean.len()).step_by(2) {
        let byte = u8::from_str_radix(&clean[i..i + 2], 16)
            .map_err(|e| CoreError::InvalidBackup(format!("invalid hex byte: {e}")))?;
        out.push(byte);
    }
    Ok(out)
}

#[cfg(test)]
#[expect(clippy::unwrap_used, reason = "unit test module")]
mod tests {
    use super::*;

    #[test]
    fn diff_detects_changed_and_missing_blocks() {
        let mut a = BTreeMap::new();
        a.insert("vibrate_param".to_owned(), "4b4b00004b4b".to_owned());
        a.insert("light_param".to_owned(), "323205".to_owned());
        let mut b = a.clone();
        b.insert("light_param".to_owned(), "643201".to_owned());
        b.insert("macro_step/24/00".to_owned(), "00".to_owned());

        let f1 = BackupFile {
            format: BACKUP_FORMAT.to_owned(),
            device_type: 3,
            pad_mac: None,
            pad_fw: None,
            dongle_mac: None,
            dongle_fw: None,
            alias: None,
            blocks: a,
        };
        let f2 = BackupFile {
            format: BACKUP_FORMAT.to_owned(),
            device_type: 3,
            pad_mac: None,
            pad_fw: None,
            dongle_mac: None,
            dongle_fw: None,
            alias: None,
            blocks: b,
        };
        let d = diff_snapshots(&f1, &f2);
        assert_eq!(d.len(), 2);
        assert_eq!(d[0].key, "light_param");
        assert_eq!(d[1].key, "macro_step/24/00");
    }

    #[test]
    fn hex_roundtrip() {
        let raw = [0x03u8, 0x01, 0x18, 0xFF];
        let enc = to_hex(&raw);
        assert_eq!(enc, "030118ff");
        assert_eq!(from_hex(&enc).unwrap(), raw);
    }

    struct MacroMockLink {
        l4_steps: Vec<Vec<u8>>,
        r4_empty: Vec<u8>,
    }

    impl Link for MacroMockLink {
        fn connection_kind(&self) -> ConnectionKind {
            ConnectionKind::WiredUsbC
        }

        fn request(&mut self, opcode: AllowedOpcode, payload: &[u8]) -> Result<Vec<u8>, CoreError> {
            let resp = match opcode {
                AllowedOpcode::GetDeviceInfo => {
                    vec![0x03, 1, 0x18, 0, 0, 0, 0, 0, 0, 0xff, 0]
                }
                AllowedOpcode::GetKeyMapping => {
                    vec![
                        0, 0, 0, 0, 0, 0, payload[1], 0, 0, 0, 1, 1, payload[1], 0, 0, 0,
                    ]
                }
                AllowedOpcode::GetStickMapping => vec![payload[0]; 12],
                AllowedOpcode::GetStickCurve => vec![payload[0]; 21],
                AllowedOpcode::GetTriggerParam => vec![payload[0]; 16],
                AllowedOpcode::GetVibrateParam => vec![0; 6],
                AllowedOpcode::GetLightParam => vec![0; 3],
                AllowedOpcode::GetLightColor => vec![payload[0]; 13],
                AllowedOpcode::GetDpadParam => vec![0, 0, 1, 0, 0, 0],
                AllowedOpcode::GetMotionCurve => vec![0; 19],
                AllowedOpcode::GetMotionMapping => vec![0; 11],
                AllowedOpcode::GetMacroStep => {
                    let (key, idx) = (payload[0], usize::from(payload[1]));
                    if key == MACRO_KEYS[0]
                        && let Some(step) = self.l4_steps.get(idx)
                    {
                        step.clone()
                    } else {
                        self.r4_empty.clone()
                    }
                }
                _ => vec![0],
            };
            Ok(resp)
        }

        fn read_raw_report(
            &mut self,
            _timeout: std::time::Duration,
        ) -> Result<Option<[u8; crate::protocol::IN_REPORT_LEN]>, CoreError> {
            Ok(None)
        }
    }

    #[test]
    fn read_snapshot_scans_active_macro_slots_and_stops_at_empty() {
        let step0 = vec![0x24, 0, 1, 0, 0, 0, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0x0c];
        let step1 = vec![0x24, 1, 1, 0, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0x19, 0, 0x2d];
        let empty = vec![0x24, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
        let mut link = MacroMockLink {
            l4_steps: vec![step0, step1, empty.clone()],
            r4_empty: empty,
        };
        let snap = read_snapshot(&mut link, true).unwrap();
        assert!(snap.blocks.contains_key("macro_step/24/00"));
        assert!(snap.blocks.contains_key("macro_step/24/01"));
        // Retain empty terminator slot 02 so restore truncates longer macros cleanly.
        assert!(snap.blocks.contains_key("macro_step/24/02"));
        assert!(!snap.blocks.contains_key("macro_step/24/03"));
        // R4 always retains slot 00 for backup schema compatibility.
        assert!(snap.blocks.contains_key("macro_step/25/00"));
        assert!(!snap.blocks.contains_key("macro_step/25/01"));
    }
}
