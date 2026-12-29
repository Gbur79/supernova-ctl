//! Safe write operations for GameSir Super Nova (`T4NPro`):
//! - Device-type guard (`0x03`) before every mutation
//! - Optional full JSON auto-backup prior to writing (atomic temp+rename)
//! - Read-modify-write (RMW) preserving untouched firmware bytes
//! - Read-back verification after every `SET`
//! - Automatic rollback on `SET` failure or read-back mismatch
//! - Single `SaveConfigPage` (`0x08/0x03`) flush unless `--no-save`
//! - Transactional multi-block `restore_backup` with reverse rollback
//! - Async-signal-safe `SIGINT`/`SIGTERM` handler for graceful `monitor` exit

use crate::error::CoreError;
use crate::model::{
    DpadParam, HsvLed, KEY_ID_RANGE, KeyMapping, LightColor, LightParam, LightZone,
    MACRO_CLEAR_INDEX, MACRO_KEYS, MAX_MACRO_STEPS, MacroStep, MotionCurve, MotionMapping,
    StateReportMode, StickCurve, StickMapping, TriggerParam, VibrateParam, WireHue, mac_hex,
};
use crate::protocol::{
    check_set_status, encode_dpad_param, encode_key_mapping, encode_light_color,
    encode_light_param, encode_macro_step, encode_motion_curve, encode_motion_mapping,
    encode_stick_curve, encode_stick_mapping, encode_trigger_param, encode_vibrate_param,
    parse_dpad_param, parse_key_mapping, parse_light_color, parse_light_param, parse_macro_step,
    parse_motion_curve, parse_motion_mapping, parse_stick_curve, parse_stick_mapping,
    parse_trigger_param, parse_vibrate_param,
};
use crate::safety::{AllowedOpcode, SUPER_NOVA_DEVICE_TYPE, assert_is_super_nova};
use crate::snapshot::{
    BACKUP_FORMAT, BackupFile, from_hex, read_snapshot, save_backup_json, to_hex,
};
use crate::transport::Link;
use serde::Serialize;
use std::fs::{File, OpenOptions};
use std::os::unix::fs::{MetadataExt, OpenOptionsExt};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{SystemTime, UNIX_EPOCH};

/// Canonical operation names shared as Single Source of Truth across CLI and GUI parity tests.
pub const ALL_OP_NAMES: &[&str] = &[
    "status",
    "snapshot",
    "diff",
    "restore_backup",
    "save_config_page",
    "state_report_mode",
    "vibrate",
    "test_vibrate",
    "light_param",
    "light_color",
    "dpad_param",
    "stick_curve",
    "stick_mapping",
    "trigger_param",
    "key_mapping",
    "motion_curve",
    "motion_mapping",
    "macro_step",
];

static INTERRUPTED: AtomicBool = AtomicBool::new(false);

extern "C" fn handle_interrupt(_sig: libc::c_int) {
    INTERRUPTED.store(true, Ordering::Relaxed);
}

fn check_posix_rc(rc: libc::c_int, context: &'static str) -> Result<(), CoreError> {
    if rc < 0 {
        return Err(CoreError::Io {
            context: context.to_owned(),
            source: std::io::Error::last_os_error(),
        });
    }
    Ok(())
}

/// Installs `SIGINT` and `SIGTERM` handlers without `SA_RESTART`, so blocking
/// `poll()` exits with `EINTR` and loops check the returned flag immediately.
pub fn install_interrupt_handler() -> Result<&'static AtomicBool, CoreError> {
    INTERRUPTED.store(false, Ordering::SeqCst);
    let mut sa: libc::sigaction = unsafe {
        // SAFETY: `libc::sigaction` is a plain C struct where zero-initialization is valid
        // before assigning `sa_sigaction`, `sa_mask`, and `sa_flags`.
        std::mem::zeroed()
    };
    sa.sa_sigaction = handle_interrupt as *const () as usize;
    sa.sa_flags = 0;
    // SAFETY: `sa.sa_mask` is a valid initialized `sigset_t`.
    let mask_rc = unsafe { libc::sigemptyset(&mut sa.sa_mask) };
    check_posix_rc(mask_rc, "sigemptyset")?;
    for (sig, name) in [
        (libc::SIGINT, "sigaction(SIGINT)"),
        (libc::SIGTERM, "sigaction(SIGTERM)"),
    ] {
        // SAFETY: `sa` is fully initialized and `handle_interrupt` is async-signal-safe
        // (only performs an `AtomicBool::store`).
        let rc = unsafe { libc::sigaction(sig, &sa, std::ptr::null_mut()) };
        check_posix_rc(rc, name)?;
    }
    Ok(&INTERRUPTED)
}

#[derive(Debug, Clone, Copy)]
pub struct WriteOptions {
    /// Emit `SaveConfigPage` (`0x08/0x03`) after verified write.
    pub save: bool,
    /// Save a full JSON snapshot before modifying the pad.
    pub auto_backup: bool,
}

impl Default for WriteOptions {
    fn default() -> Self {
        Self {
            save: true,
            auto_backup: true,
        }
    }
}

#[derive(Debug, Clone, Serialize)]
pub struct WriteResult<T> {
    pub before: T,
    pub after: T,
    pub changed: bool,
    pub saved: bool,
    pub backup_path: Option<PathBuf>,
}

#[derive(Debug, Clone, Serialize)]
pub struct RestoreReport {
    pub backup_path: Option<PathBuf>,
    pub changed_blocks: Vec<String>,
    pub unchanged_blocks: usize,
    pub saved: bool,
}

#[derive(Debug, Clone, Serialize)]
pub struct ClearMacroReport {
    pub key: u8,
    pub keymap_restored_to_self: bool,
    pub saved: bool,
    pub backup_path: Option<PathBuf>,
}

/// Opens an owner-only lock file (`O_NOFOLLOW | O_CLOEXEC`, mode `0600`) and verifies
/// it is a regular file owned by the current effective UID with no group/other bits.
pub fn open_owner_lock_file(path: &Path) -> Result<File, CoreError> {
    let file = OpenOptions::new()
        .read(true)
        .write(true)
        .create(true)
        .truncate(false)
        .custom_flags(libc::O_NOFOLLOW | libc::O_CLOEXEC)
        .mode(0o600)
        .open(path)
        .map_err(|source| CoreError::Io {
            context: path.display().to_string(),
            source,
        })?;
    let meta = file.metadata().map_err(|source| CoreError::Io {
        context: path.display().to_string(),
        source,
    })?;
    // SAFETY: `geteuid()` has no preconditions and cannot fail.
    let euid = unsafe { libc::geteuid() };
    if !meta.is_file() || meta.uid() != euid || (meta.mode() & 0o077) != 0 {
        return Err(CoreError::Io {
            context: format!("lock file ownership/mode check failed: {}", path.display()),
            source: std::io::Error::new(
                std::io::ErrorKind::PermissionDenied,
                "lock file must be a regular 0600 file owned by the current user",
            ),
        });
    }
    Ok(file)
}

/// Returns `$XDG_STATE_HOME/supernova-ctl/backups` (or `~/.local/state/supernova-ctl/backups`).
#[must_use]
pub fn default_backup_dir() -> PathBuf {
    if let Some(xdg) = std::env::var_os("XDG_STATE_HOME").filter(|v| Path::new(v).is_absolute()) {
        return PathBuf::from(xdg).join("supernova-ctl").join("backups");
    }
    if let Some(home) = std::env::var_os("HOME").filter(|v| !v.is_empty()) {
        return PathBuf::from(home)
            .join(".local")
            .join("state")
            .join("supernova-ctl")
            .join("backups");
    }
    PathBuf::from(".").join("supernova-backups")
}

/// Returns the per-device backup directory `<base>/<mac_hex>/` for isolating backups per pad.
#[must_use]
pub fn backup_dir_for_mac_at(base: &Path, mac: [u8; 6]) -> PathBuf {
    base.join(mac_hex(&mac))
}

/// Returns `$XDG_STATE_HOME/supernova-ctl/backups/<mac_hex>` for isolating backups per pad.
#[must_use]
pub fn default_backup_dir_for_mac(mac: [u8; 6]) -> PathBuf {
    backup_dir_for_mac_at(&default_backup_dir(), mac)
}

fn auto_backup_in_dir<L: Link>(
    link: &mut L,
    dir: &Path,
    tag: &str,
    include_macros: bool,
) -> Result<PathBuf, CoreError> {
    let snap = read_snapshot(link, include_macros)?;
    let target_dir = snap
        .pad_mac
        .as_deref()
        .and_then(|s| crate::fleet::parse_mac_str(s).ok())
        .map_or_else(|| dir.to_path_buf(), |mac| backup_dir_for_mac_at(dir, mac));
    let ts = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_secs();
    let safe_tag: String = tag
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '-' || c == '_' {
                c
            } else {
                '_'
            }
        })
        .collect();
    let path = target_dir.join(format!("auto-{ts}-{}-{safe_tag}.json", std::process::id()));
    save_backup_json(&path, &snap)?;
    Ok(path)
}

fn maybe_auto_backup<L: Link>(
    link: &mut L,
    opts: WriteOptions,
    tag: &str,
    include_macros: bool,
) -> Result<Option<PathBuf>, CoreError> {
    if !opts.auto_backup {
        return Ok(None);
    }
    let dir = default_backup_dir();
    auto_backup_in_dir(link, &dir, tag, include_macros).map(Some)
}

/// Verifies the connected device is a GameSir Super Nova (`0x03`).
pub fn ensure_super_nova<L: Link>(link: &mut L) -> Result<(), CoreError> {
    let info = link.request(AllowedOpcode::GetDeviceInfo, &[])?;
    assert_is_super_nova(&info)
}

/// Emits `SaveConfigPage` (`0x08/0x03`) to commit RAM changes to non-volatile storage.
pub fn save_config_page<L: Link>(link: &mut L) -> Result<(), CoreError> {
    let ack = link.request(AllowedOpcode::SaveConfigPage, &[])?;
    check_set_status(AllowedOpcode::SaveConfigPage, &ack)
}

/// Switches live unsolicited input stream (`0x0A/0x02`) between `Off`, `Raw`, and `Mapped`.
pub fn set_state_report_mode<L: Link>(
    link: &mut L,
    mode: StateReportMode,
) -> Result<(), CoreError> {
    let ack = link.request(AllowedOpcode::SetGamepadStateReport, &[mode as u8])?;
    check_set_status(AllowedOpcode::SetGamepadStateReport, &ack)
}

pub fn read_vibrate<L: Link>(link: &mut L) -> Result<VibrateParam, CoreError> {
    parse_vibrate_param(&link.request(AllowedOpcode::GetVibrateParam, &[])?)
}

pub fn read_light_param<L: Link>(link: &mut L) -> Result<LightParam, CoreError> {
    parse_light_param(&link.request(AllowedOpcode::GetLightParam, &[])?)
}

pub fn read_light_color<L: Link>(link: &mut L, zone: u8) -> Result<LightColor, CoreError> {
    if zone > 6 {
        return Err(CoreError::InvalidValue {
            field: "light_zone",
            detail: format!("{zone} not in 0..=6"),
        });
    }
    parse_light_color(&link.request(AllowedOpcode::GetLightColor, &[zone])?)
}

pub fn read_dpad_param<L: Link>(link: &mut L) -> Result<DpadParam, CoreError> {
    parse_dpad_param(&link.request(AllowedOpcode::GetDpadParam, &[])?)
}

pub fn read_stick_curve<L: Link>(link: &mut L, stick: u8) -> Result<StickCurve, CoreError> {
    if stick > 1 {
        return Err(CoreError::InvalidValue {
            field: "stick",
            detail: format!("{stick} not in 0..=1"),
        });
    }
    parse_stick_curve(&link.request(AllowedOpcode::GetStickCurve, &[stick, 0x00])?)
}

pub fn read_stick_mapping<L: Link>(link: &mut L, stick: u8) -> Result<StickMapping, CoreError> {
    if stick > 1 {
        return Err(CoreError::InvalidValue {
            field: "stick",
            detail: format!("{stick} not in 0..=1"),
        });
    }
    parse_stick_mapping(&link.request(AllowedOpcode::GetStickMapping, &[stick])?)
}

pub fn read_trigger_param<L: Link>(link: &mut L, trigger: u8) -> Result<TriggerParam, CoreError> {
    if trigger > 1 {
        return Err(CoreError::InvalidValue {
            field: "trigger",
            detail: format!("{trigger} not in 0..=1"),
        });
    }
    parse_trigger_param(&link.request(AllowedOpcode::GetTriggerParam, &[trigger])?)
}

pub fn read_key_mapping<L: Link>(link: &mut L, key_id: u8) -> Result<KeyMapping, CoreError> {
    if !KEY_ID_RANGE.contains(&key_id) {
        return Err(CoreError::InvalidValue {
            field: "key_id",
            detail: format!("{key_id:#04x} out of range 0x00..=0x2d"),
        });
    }
    parse_key_mapping(&link.request(AllowedOpcode::GetKeyMapping, &[0x00, key_id])?)
}

pub fn read_motion_curve<L: Link>(link: &mut L) -> Result<MotionCurve, CoreError> {
    parse_motion_curve(&link.request(AllowedOpcode::GetMotionCurve, &[0x00])?)
}

pub fn read_motion_mapping<L: Link>(link: &mut L) -> Result<MotionMapping, CoreError> {
    parse_motion_mapping(&link.request(AllowedOpcode::GetMotionMapping, &[])?)
}

pub fn read_macro_step<L: Link>(link: &mut L, key: u8, index: u8) -> Result<MacroStep, CoreError> {
    if !MACRO_KEYS.contains(&key) {
        return Err(CoreError::InvalidValue {
            field: "macro_key",
            detail: format!("{key:#04x} is not L4 (0x24) or R4 (0x25)"),
        });
    }
    if index >= MAX_MACRO_STEPS {
        return Err(CoreError::InvalidValue {
            field: "macro_index",
            detail: format!("{index} out of range 0..=31"),
        });
    }
    parse_macro_step(&link.request(AllowedOpcode::GetMacroStep, &[key, index])?)
}

/// Reads active macro steps for `L4`/`R4`, stopping at the first empty terminator slot.
pub fn read_macro_steps<L: Link>(link: &mut L, key: u8) -> Result<Vec<MacroStep>, CoreError> {
    if !MACRO_KEYS.contains(&key) {
        return Err(CoreError::InvalidValue {
            field: "macro_key",
            detail: format!("{key:#04x} is not L4 (0x24) or R4 (0x25)"),
        });
    }
    let mut out = Vec::new();
    for idx in 0..MAX_MACRO_STEPS {
        let step = read_macro_step(link, key, idx)?;
        if step.is_empty() {
            break;
        }
        out.push(step);
    }
    Ok(out)
}

/// Replaces all macro steps on `L4` (`0x24`) or `R4` (`0x25`) by clearing first then writing `0..N`.
pub fn replace_macro<L: Link>(
    link: &mut L,
    key: u8,
    steps: &[MacroStep],
    opts: WriteOptions,
) -> Result<(), CoreError> {
    if !MACRO_KEYS.contains(&key) {
        return Err(CoreError::InvalidValue {
            field: "macro_key",
            detail: format!("{key:#04x} is not L4 (0x24) or R4 (0x25)"),
        });
    }
    if steps.len() > usize::from(MAX_MACRO_STEPS) {
        return Err(CoreError::InvalidValue {
            field: "macro_steps",
            detail: format!("{} exceeds maximum {MAX_MACRO_STEPS} steps", steps.len()),
        });
    }
    let inner_opts = WriteOptions {
        save: false,
        auto_backup: false,
    };
    if opts.auto_backup {
        let _ = maybe_auto_backup(link, opts, &format!("macro_replace-{key:02x}"), true)?;
    }
    clear_macro(link, key, false, inner_opts)?;
    for (idx, step) in steps.iter().enumerate() {
        let slot = u8::try_from(idx).map_err(|_| CoreError::InvalidValue {
            field: "macro_index",
            detail: "macro exceeds 32 slots".to_owned(),
        })?;
        let s = *step;
        set_macro_step(link, key, slot, inner_opts, |dst| {
            dst.trigger = s.trigger;
            dst.loop_enabled = s.loop_enabled;
            dst.loop_time = s.loop_time;
            dst.mapping_type = s.mapping_type;
            dst.count = s.count;
            dst.codes = s.codes;
            dst.start_time = s.start_time;
            dst.end_time = s.end_time;
            Ok(())
        })?;
    }
    if opts.save {
        save_config_page(link)?;
    }
    Ok(())
}

/// Matches `WireHue` read-back accounting for `T4NPro` `V1.2.4` FW degree rounding.
fn wire_hue_readback_matches(expected: u8, actual: u8) -> bool {
    actual == expected
        || (expected > 0 && actual == expected - 1)
        || (expected == u8::MAX && actual == 0)
}

/// Compares a SET target block against GET read-back bytes.
///
/// All opcodes except `SetLightColor` require strict byte-for-byte equality.
// QUIRK: Live T4NPro FW (`3537:100e`, `V1.2.4`) converts `WireHue` (`0..=255`) via truncated
// integer degrees (`h -> deg -> h`) with `360 -> 0` wrap, so RAM read-back returns `h - 1`
// on probed values `{1, 42, 58, 59, 128, 254}` (exact on `0` and `170`), wraps `255 -> 0`,
// and zeroes inactive LEDs beyond `LightZone::active_led_count()`. `zone`, `s`, and `v` are exact.
fn block_readback_matches(set_op: AllowedOpcode, expected: &[u8], actual: &[u8]) -> bool {
    if set_op != AllowedOpcode::SetLightColor {
        return actual == expected;
    }
    if expected.len() != 13 || actual.len() != 13 {
        return false;
    }
    let Ok(zone) = LightZone::try_from_u8(expected[0]) else {
        return false;
    };
    if actual[0] != expected[0] {
        return false;
    }
    let active_end = 1 + zone.active_led_count().saturating_mul(3);
    for (exp, act) in expected[1..active_end]
        .chunks_exact(3)
        .zip(actual[1..active_end].chunks_exact(3))
    {
        if !wire_hue_readback_matches(exp[0], act[0]) || act[1] != exp[1] || act[2] != exp[2] {
            return false;
        }
    }
    expected[active_end..].iter().all(|&b| b == 0) && actual[active_end..].iter().all(|&b| b == 0)
}

/// Writes raw bytes, verifies read-back equality, and attempts rollback to `before` on error.
fn write_verify_or_rollback<L: Link>(
    link: &mut L,
    label: &str,
    get_op: AllowedOpcode,
    get_payload: &[u8],
    set_op: AllowedOpcode,
    before: &[u8],
    target: &[u8],
) -> Result<Vec<u8>, CoreError> {
    let set_result = link
        .request(set_op, target)
        .and_then(|ack| check_set_status(set_op, &ack));

    if let Err(write_err) = set_result {
        return match rollback_block(link, get_op, get_payload, set_op, before) {
            Ok(()) => Err(write_err),
            Err(rb_err) => Err(CoreError::RollbackFailed {
                label: label.to_owned(),
                write_err: write_err.to_string(),
                rollback_err: rb_err.to_string(),
            }),
        };
    }

    let after = match link.request(get_op, get_payload) {
        Ok(bytes) => bytes,
        Err(read_err) => {
            return match rollback_block(link, get_op, get_payload, set_op, before) {
                Ok(()) => Err(read_err),
                Err(rb_err) => Err(CoreError::RollbackFailed {
                    label: label.to_owned(),
                    write_err: read_err.to_string(),
                    rollback_err: rb_err.to_string(),
                }),
            };
        }
    };

    if !block_readback_matches(set_op, target, &after) {
        return match rollback_block(link, get_op, get_payload, set_op, before) {
            Ok(()) => Err(CoreError::VerifyMismatch {
                label: label.to_owned(),
                expected: to_hex(target),
                actual: to_hex(&after),
            }),
            Err(rb_err) => Err(CoreError::RollbackFailed {
                label: label.to_owned(),
                write_err: format!(
                    "read-back mismatch: expected {}, got {}",
                    to_hex(target),
                    to_hex(&after)
                ),
                rollback_err: rb_err.to_string(),
            }),
        };
    }

    Ok(after)
}

fn rollback_block<L: Link>(
    link: &mut L,
    get_op: AllowedOpcode,
    get_payload: &[u8],
    set_op: AllowedOpcode,
    before: &[u8],
) -> Result<(), CoreError> {
    let ack = link.request(set_op, before)?;
    check_set_status(set_op, &ack)?;
    let check = link.request(get_op, get_payload)?;
    if !block_readback_matches(set_op, before, &check) {
        return Err(CoreError::BlockMismatch {
            key: format!("{set_op:?}"),
            detail: format!(
                "rollback read-back mismatch: expected {}, got {}",
                to_hex(before),
                to_hex(&check)
            ),
        });
    }
    Ok(())
}

/// Core read-modify-write primitive with read-back verification, rollback, auto-backup, and save.
pub fn write_block_rmw<L, F>(
    link: &mut L,
    label: &str,
    get_op: AllowedOpcode,
    get_payload: &[u8],
    set_op: AllowedOpcode,
    opts: WriteOptions,
    modify: F,
) -> Result<WriteResult<Vec<u8>>, CoreError>
where
    L: Link,
    F: FnOnce(&[u8]) -> Result<Vec<u8>, CoreError>,
{
    ensure_super_nova(link)?;
    let before = link.request(get_op, get_payload)?;
    let target = modify(&before)?;
    if target == before {
        return Ok(WriteResult {
            after: before.clone(),
            before,
            changed: false,
            saved: false,
            backup_path: None,
        });
    }
    let backup_path = maybe_auto_backup(link, opts, label, true)?;
    let after =
        write_verify_or_rollback(link, label, get_op, get_payload, set_op, &before, &target)?;
    if opts.save {
        save_config_page(link)?;
    }
    Ok(WriteResult {
        before,
        after,
        changed: true,
        saved: opts.save,
        backup_path,
    })
}

struct BlockTarget<'a> {
    label: &'a str,
    get_op: AllowedOpcode,
    get_payload: &'a [u8],
    set_op: AllowedOpcode,
}

fn typed_rmw<L, T, P, E, V, M>(
    link: &mut L,
    target: BlockTarget<'_>,
    opts: WriteOptions,
    parse: P,
    encode: E,
    validate: V,
    modify: M,
) -> Result<WriteResult<T>, CoreError>
where
    L: Link,
    P: Fn(&[u8]) -> Result<T, CoreError>,
    E: Fn(&T) -> Vec<u8>,
    V: Fn(&T) -> Result<(), CoreError>,
    M: FnOnce(&mut T) -> Result<(), CoreError>,
{
    let raw_res = write_block_rmw(
        link,
        target.label,
        target.get_op,
        target.get_payload,
        target.set_op,
        opts,
        |bytes| {
            let mut val = parse(bytes)?;
            modify(&mut val)?;
            validate(&val)?;
            Ok(encode(&val))
        },
    )?;
    Ok(WriteResult {
        before: parse(&raw_res.before)?,
        after: parse(&raw_res.after)?,
        changed: raw_res.changed,
        saved: raw_res.saved,
        backup_path: raw_res.backup_path,
    })
}

pub fn update_vibrate<L: Link>(
    link: &mut L,
    opts: WriteOptions,
    modify: impl FnOnce(&mut VibrateParam) -> Result<(), CoreError>,
) -> Result<WriteResult<VibrateParam>, CoreError> {
    typed_rmw(
        link,
        BlockTarget {
            label: "vibrate_param",
            get_op: AllowedOpcode::GetVibrateParam,
            get_payload: &[],
            set_op: AllowedOpcode::SetVibrateParam,
        },
        opts,
        parse_vibrate_param,
        |v| encode_vibrate_param(v).to_vec(),
        VibrateParam::validate,
        modify,
    )
}

/// Triggers a RAM-only vibration pulse (`0x0A/0x04`). Never writes config or calls `SaveConfigPage`.
pub fn test_vibrate<L: Link>(
    link: &mut L,
    left_grip: u8,
    right_grip: u8,
    left_trigger: u8,
    right_trigger: u8,
) -> Result<(), CoreError> {
    for (field, val) in [
        ("left_grip", left_grip),
        ("right_grip", right_grip),
        ("left_trigger", left_trigger),
        ("right_trigger", right_trigger),
    ] {
        if val > 100 {
            return Err(CoreError::InvalidValue {
                field,
                detail: format!("{val} out of range 0..=100"),
            });
        }
    }
    ensure_super_nova(link)?;
    let ack = link.request(
        AllowedOpcode::SetVibrateTest,
        &[left_grip, right_grip, left_trigger, right_trigger],
    )?;
    check_set_status(AllowedOpcode::SetVibrateTest, &ack)
}

pub fn update_light_param<L: Link>(
    link: &mut L,
    opts: WriteOptions,
    modify: impl FnOnce(&mut LightParam) -> Result<(), CoreError>,
) -> Result<WriteResult<LightParam>, CoreError> {
    typed_rmw(
        link,
        BlockTarget {
            label: "light_param",
            get_op: AllowedOpcode::GetLightParam,
            get_payload: &[],
            set_op: AllowedOpcode::SetLightParam,
        },
        opts,
        parse_light_param,
        |v| encode_light_param(v).to_vec(),
        |_| Ok(()), // Percent + LightMode already enforce bounds
        modify,
    )
}

pub fn update_light_color<L: Link>(
    link: &mut L,
    zone: u8,
    opts: WriteOptions,
    modify: impl FnOnce(&mut LightColor) -> Result<(), CoreError>,
) -> Result<WriteResult<LightColor>, CoreError> {
    if zone > 6 {
        return Err(CoreError::InvalidValue {
            field: "light_zone",
            detail: format!("{zone} not in 0..=6"),
        });
    }
    let active_leds = LightZone::try_from_u8(zone)?.active_led_count();
    let label = format!("light_color-{zone:02x}");
    typed_rmw(
        link,
        BlockTarget {
            label: &label,
            get_op: AllowedOpcode::GetLightColor,
            get_payload: &[zone],
            set_op: AllowedOpcode::SetLightColor,
        },
        opts,
        parse_light_color,
        |v| encode_light_color(v).to_vec(),
        LightColor::validate,
        |lc| {
            modify(lc)?;
            // Live T4NPro FW quirk: zones 0..=4 zero LEDs beyond `active_led_count` on read-back.
            let limit = active_leds.min(lc.leds.len());
            for led in &mut lc.leds[limit..] {
                *led = HsvLed {
                    h: WireHue(0),
                    s: 0,
                    v: 0,
                };
            }
            Ok(())
        },
    )
}

/// Applies an identity color strictly to the `Panel` zone (zone `4`) in **RAM only**.
/// Deliberately skips `SaveConfigPage` (`0x08/03`) and auto-backup to avoid flash wear.
pub fn apply_identity_panel_color<L: Link>(
    link: &mut L,
    rgb: [u8; 3],
) -> Result<WriteResult<LightColor>, CoreError> {
    let led = crate::fleet::rgb_to_hsv_led(rgb);
    let ram_only = WriteOptions {
        save: false,
        auto_backup: false,
    };
    update_light_color(link, LightZone::Panel as u8, ram_only, |lc| {
        lc.leds[0] = led;
        Ok(())
    })
}

pub fn update_dpad_param<L: Link>(
    link: &mut L,
    opts: WriteOptions,
    modify: impl FnOnce(&mut DpadParam) -> Result<(), CoreError>,
) -> Result<WriteResult<DpadParam>, CoreError> {
    typed_rmw(
        link,
        BlockTarget {
            label: "dpad_param",
            get_op: AllowedOpcode::GetDpadParam,
            get_payload: &[],
            set_op: AllowedOpcode::SetDpadParam,
        },
        opts,
        parse_dpad_param,
        |v| encode_dpad_param(v).to_vec(),
        DpadParam::validate,
        modify,
    )
}

pub fn update_stick_curve<L: Link>(
    link: &mut L,
    stick: u8,
    opts: WriteOptions,
    modify: impl FnOnce(&mut StickCurve) -> Result<(), CoreError>,
) -> Result<WriteResult<StickCurve>, CoreError> {
    if stick > 1 {
        return Err(CoreError::InvalidValue {
            field: "stick",
            detail: format!("{stick} not in 0..=1"),
        });
    }
    let label = format!("stick_curve-{stick:02x}");
    typed_rmw(
        link,
        BlockTarget {
            label: &label,
            get_op: AllowedOpcode::GetStickCurve,
            get_payload: &[stick, 0x00],
            set_op: AllowedOpcode::SetStickCurve,
        },
        opts,
        parse_stick_curve,
        |v| encode_stick_curve(v).to_vec(),
        StickCurve::validate,
        modify,
    )
}

pub fn update_stick_mapping<L: Link>(
    link: &mut L,
    stick: u8,
    opts: WriteOptions,
    modify: impl FnOnce(&mut StickMapping) -> Result<(), CoreError>,
) -> Result<WriteResult<StickMapping>, CoreError> {
    if stick > 1 {
        return Err(CoreError::InvalidValue {
            field: "stick",
            detail: format!("{stick} not in 0..=1"),
        });
    }
    let label = format!("stick_mapping-{stick:02x}");
    typed_rmw(
        link,
        BlockTarget {
            label: &label,
            get_op: AllowedOpcode::GetStickMapping,
            get_payload: &[stick],
            set_op: AllowedOpcode::SetStickMapping,
        },
        opts,
        parse_stick_mapping,
        |v| encode_stick_mapping(v).to_vec(),
        StickMapping::validate,
        modify,
    )
}

pub fn update_trigger_param<L: Link>(
    link: &mut L,
    trigger: u8,
    opts: WriteOptions,
    modify: impl FnOnce(&mut TriggerParam) -> Result<(), CoreError>,
) -> Result<WriteResult<TriggerParam>, CoreError> {
    if trigger > 1 {
        return Err(CoreError::InvalidValue {
            field: "trigger",
            detail: format!("{trigger} not in 0..=1"),
        });
    }
    let label = format!("trigger_param-{trigger:02x}");
    typed_rmw(
        link,
        BlockTarget {
            label: &label,
            get_op: AllowedOpcode::GetTriggerParam,
            get_payload: &[trigger],
            set_op: AllowedOpcode::SetTriggerParam,
        },
        opts,
        parse_trigger_param,
        |v| encode_trigger_param(v).to_vec(),
        TriggerParam::validate,
        modify,
    )
}

pub fn update_key_mapping<L: Link>(
    link: &mut L,
    key_id: u8,
    opts: WriteOptions,
    modify: impl FnOnce(&mut KeyMapping) -> Result<(), CoreError>,
) -> Result<WriteResult<KeyMapping>, CoreError> {
    if !KEY_ID_RANGE.contains(&key_id) {
        return Err(CoreError::InvalidValue {
            field: "key_id",
            detail: format!("{key_id:#04x} out of range 0x00..=0x2d"),
        });
    }
    let label = format!("key_mapping-{key_id:02x}");
    typed_rmw(
        link,
        BlockTarget {
            label: &label,
            get_op: AllowedOpcode::GetKeyMapping,
            get_payload: &[0x00, key_id],
            set_op: AllowedOpcode::SetKeyMapping,
        },
        opts,
        parse_key_mapping,
        |v| encode_key_mapping(v).to_vec(),
        KeyMapping::validate,
        modify,
    )
}

pub fn update_motion_curve<L: Link>(
    link: &mut L,
    opts: WriteOptions,
    modify: impl FnOnce(&mut MotionCurve) -> Result<(), CoreError>,
) -> Result<WriteResult<MotionCurve>, CoreError> {
    typed_rmw(
        link,
        BlockTarget {
            label: "motion_curve",
            get_op: AllowedOpcode::GetMotionCurve,
            get_payload: &[0x00],
            set_op: AllowedOpcode::SetMotionCurve,
        },
        opts,
        parse_motion_curve,
        |v| encode_motion_curve(v).to_vec(),
        MotionCurve::validate,
        modify,
    )
}

pub fn update_motion_mapping<L: Link>(
    link: &mut L,
    opts: WriteOptions,
    modify: impl FnOnce(&mut MotionMapping) -> Result<(), CoreError>,
) -> Result<WriteResult<MotionMapping>, CoreError> {
    typed_rmw(
        link,
        BlockTarget {
            label: "motion_mapping",
            get_op: AllowedOpcode::GetMotionMapping,
            get_payload: &[],
            set_op: AllowedOpcode::SetMotionMapping,
        },
        opts,
        parse_motion_mapping,
        |v| encode_motion_mapping(v).to_vec(),
        MotionMapping::validate,
        modify,
    )
}

pub fn set_macro_step<L: Link>(
    link: &mut L,
    key: u8,
    index: u8,
    opts: WriteOptions,
    modify: impl FnOnce(&mut MacroStep) -> Result<(), CoreError>,
) -> Result<WriteResult<MacroStep>, CoreError> {
    if !MACRO_KEYS.contains(&key) {
        return Err(CoreError::InvalidValue {
            field: "macro_key",
            detail: format!("{key:#04x} is not L4 (0x24) or R4 (0x25)"),
        });
    }
    if index >= MAX_MACRO_STEPS {
        return Err(CoreError::InvalidValue {
            field: "macro_index",
            detail: format!("{index} out of range 0..=31"),
        });
    }
    let label = format!("macro_step-{key:02x}-{index:02x}");
    typed_rmw(
        link,
        BlockTarget {
            label: &label,
            get_op: AllowedOpcode::GetMacroStep,
            get_payload: &[key, index],
            set_op: AllowedOpcode::SetMacroStep,
        },
        opts,
        parse_macro_step,
        |v| encode_macro_step(v).to_vec(),
        MacroStep::validate,
        |step| {
            step.key = key;
            step.index = index;
            modify(step)
        },
    )
}

/// Clears all macro steps on `L4` (`0x24`) or `R4` (`0x25`) via `index = 0xFF`.
///
/// QUIRK (firmware behavior): clearing a macro also zeroes
/// `KeyMapping` (`mappingType = 0, count = 0`). Unless `leave_vacant` is set,
/// this restores `KeyMapping` to Self (`mappingType = 1, count = 1, codes = [key, 0, 0, 0]`).
pub fn clear_macro<L: Link>(
    link: &mut L,
    key: u8,
    leave_vacant: bool,
    opts: WriteOptions,
) -> Result<ClearMacroReport, CoreError> {
    if !MACRO_KEYS.contains(&key) {
        return Err(CoreError::InvalidValue {
            field: "macro_key",
            detail: format!("{key:#04x} is not L4 (0x24) or R4 (0x25)"),
        });
    }
    ensure_super_nova(link)?;
    let backup_path = maybe_auto_backup(link, opts, &format!("macro_clear-{key:02x}"), true)?;

    let mut payload = [0u8; 16];
    payload[0] = key;
    payload[1] = MACRO_CLEAR_INDEX;
    let ack = link.request(AllowedOpcode::SetMacroStep, &payload)?;
    check_set_status(AllowedOpcode::SetMacroStep, &ack)?;

    let check = link.request(AllowedOpcode::GetMacroStep, &[key, 0x00])?;
    let step0 = parse_macro_step(&check)?;
    if step0.mapping_type != 0 || step0.count != 0 || step0.end_time.0 != 0 {
        return Err(CoreError::BlockMismatch {
            key: format!("macro_step/{key:02x}/00"),
            detail: format!(
                "post-clear read-back not empty: mapping_type={}, count={}, end_time={}",
                step0.mapping_type, step0.count, step0.end_time.0
            ),
        });
    }

    let mut keymap_restored_to_self = false;
    if !leave_vacant {
        let km_opts = WriteOptions {
            save: false,
            auto_backup: false,
        };
        update_key_mapping(link, key, km_opts, |km| {
            km.toggle = false;
            km.turbo_mode = 0;
            km.turbo_times = 1;
            km.mapping_type = 1;
            km.count = 1;
            km.codes = [key, 0, 0, 0];
            Ok(())
        })?;
        keymap_restored_to_self = true;
    }

    if opts.save {
        save_config_page(link)?;
    }

    Ok(ClearMacroReport {
        key,
        keymap_restored_to_self,
        saved: opts.save,
        backup_path,
    })
}

struct BlockSpec {
    key: String,
    get_op: AllowedOpcode,
    get_payload: Vec<u8>,
    set_op: AllowedOpcode,
    bytes: Vec<u8>,
}

fn parse_hex_u8_exact(seg: &str, key: &str) -> Result<u8, CoreError> {
    if seg.len() != 2 || !seg.bytes().all(|b| matches!(b, b'0'..=b'9' | b'a'..=b'f')) {
        return Err(CoreError::InvalidBackup(format!(
            "non-canonical hex segment '{seg}' in block key '{key}'"
        )));
    }
    u8::from_str_radix(seg, 16)
        .map_err(|_| CoreError::InvalidBackup(format!("invalid block key '{key}'")))
}

fn parse_restore_block(key: &str, hex: &str) -> Result<BlockSpec, CoreError> {
    let bytes = from_hex(hex)?;
    let (get_op, get_payload, set_op) = if let Some(rest) = key.strip_prefix("key_mapping/00/") {
        let id = parse_hex_u8_exact(rest, key)?;
        if id > 0x2D {
            return Err(CoreError::InvalidBackup(format!(
                "key_mapping id {id:#04x} out of range 0x00..=0x2d"
            )));
        }
        let parsed = parse_key_mapping(&bytes)?;
        parsed.validate()?;
        if parsed.source_key != id || bytes.len() != 16 {
            return Err(CoreError::InvalidBackup(format!(
                "block '{key}' source_key/length mismatch"
            )));
        }
        (
            AllowedOpcode::GetKeyMapping,
            vec![0x00, id],
            AllowedOpcode::SetKeyMapping,
        )
    } else if let Some(rest) = key.strip_prefix("stick_mapping/") {
        let stick = parse_hex_u8_exact(rest, key)?;
        let parsed = parse_stick_mapping(&bytes)?;
        parsed.validate()?;
        if parsed.stick != stick || bytes.len() != 12 {
            return Err(CoreError::InvalidBackup(format!(
                "block '{key}' stick/length mismatch"
            )));
        }
        (
            AllowedOpcode::GetStickMapping,
            vec![stick],
            AllowedOpcode::SetStickMapping,
        )
    } else if let Some(rest) = key.strip_prefix("stick_curve/") {
        let stick_hex = rest
            .strip_suffix("/00")
            .ok_or_else(|| CoreError::InvalidBackup(format!("invalid stick_curve key '{key}'")))?;
        let stick = parse_hex_u8_exact(stick_hex, key)?;
        let parsed = parse_stick_curve(&bytes)?;
        parsed.validate()?;
        if parsed.stick != stick || bytes.len() != 21 {
            return Err(CoreError::InvalidBackup(format!(
                "block '{key}' stick/length mismatch"
            )));
        }
        (
            AllowedOpcode::GetStickCurve,
            vec![stick, 0x00],
            AllowedOpcode::SetStickCurve,
        )
    } else if let Some(rest) = key.strip_prefix("trigger_param/") {
        let trig = parse_hex_u8_exact(rest, key)?;
        let parsed = parse_trigger_param(&bytes)?;
        parsed.validate()?;
        if parsed.trigger != trig || bytes.len() != 16 {
            return Err(CoreError::InvalidBackup(format!(
                "block '{key}' trigger/length mismatch"
            )));
        }
        (
            AllowedOpcode::GetTriggerParam,
            vec![trig],
            AllowedOpcode::SetTriggerParam,
        )
    } else if key == "vibrate_param" {
        parse_vibrate_param(&bytes)?.validate()?;
        if bytes.len() != 6 {
            return Err(CoreError::InvalidBackup(format!(
                "block '{key}' length {} != 6",
                bytes.len()
            )));
        }
        (
            AllowedOpcode::GetVibrateParam,
            vec![],
            AllowedOpcode::SetVibrateParam,
        )
    } else if key == "light_param" {
        parse_light_param(&bytes)?;
        if bytes.len() != 3 {
            return Err(CoreError::InvalidBackup(format!(
                "block '{key}' length {} != 3",
                bytes.len()
            )));
        }
        (
            AllowedOpcode::GetLightParam,
            vec![],
            AllowedOpcode::SetLightParam,
        )
    } else if let Some(rest) = key.strip_prefix("light_color/") {
        let zone = parse_hex_u8_exact(rest, key)?;
        let parsed = parse_light_color(&bytes)?;
        parsed.validate()?;
        if parsed.zone != zone || bytes.len() != 13 {
            return Err(CoreError::InvalidBackup(format!(
                "block '{key}' zone/length mismatch"
            )));
        }
        (
            AllowedOpcode::GetLightColor,
            vec![zone],
            AllowedOpcode::SetLightColor,
        )
    } else if key == "dpad_param" {
        parse_dpad_param(&bytes)?.validate()?;
        if bytes.len() != 6 {
            return Err(CoreError::InvalidBackup(format!(
                "block '{key}' length {} != 6",
                bytes.len()
            )));
        }
        (
            AllowedOpcode::GetDpadParam,
            vec![],
            AllowedOpcode::SetDpadParam,
        )
    } else if key == "motion_curve/00" {
        parse_motion_curve(&bytes)?.validate()?;
        if bytes.len() != 19 {
            return Err(CoreError::InvalidBackup(format!(
                "block '{key}' length {} != 19",
                bytes.len()
            )));
        }
        (
            AllowedOpcode::GetMotionCurve,
            vec![0x00],
            AllowedOpcode::SetMotionCurve,
        )
    } else if key == "motion_mapping" {
        parse_motion_mapping(&bytes)?.validate()?;
        if bytes.len() != 11 {
            return Err(CoreError::InvalidBackup(format!(
                "block '{key}' length {} != 11",
                bytes.len()
            )));
        }
        (
            AllowedOpcode::GetMotionMapping,
            vec![],
            AllowedOpcode::SetMotionMapping,
        )
    } else if let Some(rest) = key.strip_prefix("macro_step/") {
        let (k_hex, i_hex) = rest
            .split_once('/')
            .ok_or_else(|| CoreError::InvalidBackup(format!("invalid macro_step key '{key}'")))?;
        let mkey = parse_hex_u8_exact(k_hex, key)?;
        let idx = parse_hex_u8_exact(i_hex, key)?;
        if idx >= MAX_MACRO_STEPS {
            return Err(CoreError::InvalidBackup(format!(
                "macro_step index {idx} out of range 0..=31"
            )));
        }
        let parsed = parse_macro_step(&bytes)?;
        parsed.validate()?;
        if parsed.key != mkey || parsed.index != idx || bytes.len() != 16 {
            return Err(CoreError::InvalidBackup(format!(
                "block '{key}' key/index/length mismatch"
            )));
        }
        (
            AllowedOpcode::GetMacroStep,
            vec![mkey, idx],
            AllowedOpcode::SetMacroStep,
        )
    } else {
        return Err(CoreError::InvalidBackup(format!(
            "unsupported block key '{key}'"
        )));
    };
    Ok(BlockSpec {
        key: key.to_owned(),
        get_op,
        get_payload,
        set_op,
        bytes,
    })
}

/// Restores a validated `deadband-supernova-backup/1` JSON backup to the pad.
///
/// Guarantees:
/// - All block keys, lengths, and field bounds are validated BEFORE any write.
/// - Only differing blocks are written (minimizes flash wear & USB traffic).
/// - Every write is read-back verified.
/// - If any block fails mid-restore, ALL previously written blocks are rolled back in reverse order.
pub fn restore_backup<L: Link>(
    link: &mut L,
    backup: &BackupFile,
    opts: WriteOptions,
    dry_run: bool,
) -> Result<RestoreReport, CoreError> {
    if backup.format != BACKUP_FORMAT {
        return Err(CoreError::InvalidBackup(format!(
            "unsupported format '{}' (expected '{BACKUP_FORMAT}')",
            backup.format
        )));
    }
    if backup.device_type != SUPER_NOVA_DEVICE_TYPE {
        return Err(CoreError::UnexpectedDeviceType {
            found: backup.device_type,
        });
    }

    // Fail-closed: validate every single block before issuing any SET.
    let mut specs = Vec::with_capacity(backup.blocks.len());
    for (key, hex) in &backup.blocks {
        specs.push(parse_restore_block(key, hex)?);
    }
    // Live T4NPro FW quirk: writing an empty `macro_step/<k>/00` zeroes `key_mapping/00/<k>`.
    // Process `macro_step/*` before `key_mapping/*` so restored keymaps always win last.
    specs.sort_by_key(|s| !s.key.starts_with("macro_step/"));

    ensure_super_nova(link)?;
    let mut to_apply: Vec<(BlockSpec, Vec<u8>)> = Vec::new();
    let mut unchanged = 0usize;
    let mut cleared_macro_keys: Vec<u8> = Vec::new();
    for spec in specs {
        let current = link.request(spec.get_op, &spec.get_payload)?;
        let force_keymap = spec.get_op == AllowedOpcode::GetKeyMapping
            && spec
                .get_payload
                .get(1)
                .is_some_and(|k| cleared_macro_keys.contains(k));
        if current == spec.bytes && !force_keymap {
            unchanged += 1;
        } else {
            if spec.get_op == AllowedOpcode::GetMacroStep
                && spec.get_payload.get(1) == Some(&0)
                && let Ok(parsed) = parse_macro_step(&spec.bytes)
                && parsed.is_empty()
            {
                cleared_macro_keys.push(parsed.key);
            }
            to_apply.push((spec, current));
        }
    }

    if dry_run || to_apply.is_empty() {
        return Ok(RestoreReport {
            backup_path: None,
            changed_blocks: to_apply.into_iter().map(|(s, _)| s.key).collect(),
            unchanged_blocks: unchanged,
            saved: false,
        });
    }

    let backup_path = maybe_auto_backup(link, opts, "pre-restore", true)?;

    let mut applied: Vec<(&BlockSpec, &[u8])> = Vec::with_capacity(to_apply.len());
    for (spec, before) in &to_apply {
        if let Err(err) = write_verify_or_rollback(
            link,
            &spec.key,
            spec.get_op,
            &spec.get_payload,
            spec.set_op,
            before,
            &spec.bytes,
        ) {
            // Roll back all earlier blocks in reverse order.
            let mut rb_errors = Vec::new();
            for (prev_spec, prev_before) in applied.iter().rev() {
                if let Err(e) = rollback_block(
                    link,
                    prev_spec.get_op,
                    &prev_spec.get_payload,
                    prev_spec.set_op,
                    prev_before,
                ) {
                    rb_errors.push(format!("{}: {e}", prev_spec.key));
                }
            }
            if !rb_errors.is_empty() {
                return Err(CoreError::RollbackFailed {
                    label: spec.key.clone(),
                    write_err: err.to_string(),
                    rollback_err: rb_errors.join("; "),
                });
            }
            return Err(err);
        }
        applied.push((spec, before.as_slice()));
    }

    if opts.save {
        save_config_page(link)?;
    }

    Ok(RestoreReport {
        backup_path,
        changed_blocks: to_apply.into_iter().map(|(s, _)| s.key).collect(),
        unchanged_blocks: unchanged,
        saved: opts.save,
    })
}

#[cfg(test)]
#[expect(clippy::unwrap_used, reason = "unit test module")]
mod tests {
    use super::*;
    use crate::model::{
        ConnectionKind, DpadLayout, KEY_ID_RANGE, KEY_L4, KEY_R4, LightMode, Percent,
    };
    use crate::protocol::IN_REPORT_LEN;
    use std::collections::BTreeMap;
    use std::time::Duration;

    struct MockLink {
        device_type: u8,
        blocks: BTreeMap<Vec<u8>, Vec<u8>>,
        writes: Vec<(AllowedOpcode, Vec<u8>)>,
        saves: usize,
        corrupt_next_write: Option<Vec<u8>>,
        reject_set_on: Option<AllowedOpcode>,
        fail_rollback_on: Option<AllowedOpcode>,
    }

    impl MockLink {
        fn new_default() -> Self {
            let mut blocks = BTreeMap::new();
            let key = |op: AllowedOpcode, payload: &[u8]| {
                let (g, o) = op.pair();
                let mut k = vec![g, o];
                k.extend_from_slice(payload);
                k
            };
            blocks.insert(
                key(AllowedOpcode::GetVibrateParam, &[]),
                vec![0x4b, 0x4b, 0x00, 0x00, 0x4b, 0x4b],
            );
            blocks.insert(
                key(AllowedOpcode::GetLightParam, &[]),
                vec![0x32, 0x32, 0x05],
            );
            for z in 0u8..=6 {
                blocks.insert(
                    key(AllowedOpcode::GetLightColor, &[z]),
                    vec![
                        z, 0x55, 0x64, 0x06, 0x00, 0x64, 0x06, 0xaa, 0x64, 0x06, 0x2a, 0x64, 0x06,
                    ],
                );
            }
            blocks.insert(
                key(AllowedOpcode::GetDpadParam, &[]),
                vec![0x00, 0x00, 0x01, 0x00, 0x00, 0x00],
            );
            for s in [0u8, 1u8] {
                blocks.insert(
                    key(AllowedOpcode::GetStickCurve, &[s, 0x00]),
                    vec![
                        s, 0, 0, 0, 0, 0, 0, 1, 0x32, 5, 0, 0x1e, 0x1e, 0x32, 0x32, 0x46, 0x46,
                        0x64, 0x64, 0, 0x32,
                    ],
                );
                blocks.insert(
                    key(AllowedOpcode::GetStickMapping, &[s]),
                    vec![s, 0x64, 0x28, 0x50, 0, 0, 0, 0, 0x32, 0x32, 0, 0],
                );
            }
            for t in [0u8, 1u8] {
                blocks.insert(
                    key(AllowedOpcode::GetTriggerParam, &[t]),
                    vec![
                        t, 0, 0x0a, 0x14, 5, 0, 0x1e, 0x1e, 0x32, 0x32, 0x46, 0x46, 0x5f, 0x64, 0,
                        0x32,
                    ],
                );
            }
            blocks.insert(
                key(AllowedOpcode::GetMotionCurve, &[0x00]),
                vec![
                    0, 0, 0, 0, 0, 0, 0x32, 0, 0, 0x1e, 0x1e, 0x32, 0x32, 0x46, 0x46, 0x64, 0x64,
                    0, 0x32,
                ],
            );
            blocks.insert(
                key(AllowedOpcode::GetMotionMapping, &[]),
                vec![0x28, 0x28, 0, 0, 0, 0, 0, 0x32, 0x32, 0, 0],
            );
            for k_id in KEY_ID_RANGE {
                blocks.insert(
                    key(AllowedOpcode::GetKeyMapping, &[0x00, k_id]),
                    vec![0, 0, 0, 0, 0, 0, k_id, 0, 0, 0, 1, 1, k_id, 0, 0, 0],
                );
            }
            for mk in [KEY_L4, KEY_R4] {
                blocks.insert(
                    key(AllowedOpcode::GetMacroStep, &[mk, 0x00]),
                    vec![mk, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
                );
            }
            Self {
                device_type: SUPER_NOVA_DEVICE_TYPE,
                blocks,
                writes: Vec::new(),
                saves: 0,
                corrupt_next_write: None,
                reject_set_on: None,
                fail_rollback_on: None,
            }
        }

        fn key_for(op: AllowedOpcode, payload: &[u8]) -> Vec<u8> {
            let (g, o) = op.pair();
            let mut k = vec![g, o];
            k.extend_from_slice(payload);
            k
        }
    }

    impl Link for MockLink {
        fn connection_kind(&self) -> ConnectionKind {
            ConnectionKind::WiredUsbC
        }

        fn request(&mut self, opcode: AllowedOpcode, payload: &[u8]) -> Result<Vec<u8>, CoreError> {
            if opcode == AllowedOpcode::GetDeviceInfo {
                return Ok(vec![
                    self.device_type,
                    1,
                    0x18,
                    0x92,
                    0x9f,
                    0xe5,
                    0x5f,
                    0x5a,
                    0xa0,
                    0xff,
                    0,
                ]);
            }
            if opcode == AllowedOpcode::SaveConfigPage {
                self.saves += 1;
                return Ok(vec![0x00]);
            }
            if opcode == AllowedOpcode::SetVibrateTest {
                self.writes.push((opcode, payload.to_vec()));
                return Ok(vec![0x00]);
            }
            if opcode.is_read_only() {
                let k = Self::key_for(opcode, payload);
                return self.blocks.get(&k).cloned().ok_or(CoreError::InvalidFrame {
                    reason: "mock missing block",
                });
            }

            self.writes.push((opcode, payload.to_vec()));
            if self.reject_set_on == Some(opcode) {
                self.reject_set_on = None;
                return Ok(vec![0x02]);
            }
            if self.fail_rollback_on == Some(opcode) && self.writes.len() > 1 {
                return Ok(vec![0x03]);
            }
            let data = self
                .corrupt_next_write
                .take()
                .unwrap_or_else(|| payload.to_vec());
            let (get_op, get_payload): (AllowedOpcode, Vec<u8>) = match opcode {
                AllowedOpcode::SetVibrateParam => (AllowedOpcode::GetVibrateParam, vec![]),
                AllowedOpcode::SetLightParam => (AllowedOpcode::GetLightParam, vec![]),
                AllowedOpcode::SetLightColor => (AllowedOpcode::GetLightColor, vec![payload[0]]),
                AllowedOpcode::SetDpadParam => (AllowedOpcode::GetDpadParam, vec![]),
                AllowedOpcode::SetStickCurve => {
                    (AllowedOpcode::GetStickCurve, vec![payload[0], payload[1]])
                }
                AllowedOpcode::SetStickMapping => {
                    (AllowedOpcode::GetStickMapping, vec![payload[0]])
                }
                AllowedOpcode::SetTriggerParam => {
                    (AllowedOpcode::GetTriggerParam, vec![payload[0]])
                }
                AllowedOpcode::SetMotionCurve => (AllowedOpcode::GetMotionCurve, vec![payload[0]]),
                AllowedOpcode::SetMotionMapping => (AllowedOpcode::GetMotionMapping, vec![]),
                AllowedOpcode::SetKeyMapping => {
                    (AllowedOpcode::GetKeyMapping, vec![payload[0], payload[6]])
                }
                AllowedOpcode::SetMacroStep => {
                    if payload[1] == MACRO_CLEAR_INDEX {
                        let mk = payload[0];
                        self.blocks.insert(
                            Self::key_for(AllowedOpcode::GetMacroStep, &[mk, 0]),
                            vec![mk, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
                        );
                        // Firmware quirk: clearing macro zeroes KeyMapping.
                        self.blocks.insert(
                            Self::key_for(AllowedOpcode::GetKeyMapping, &[0, mk]),
                            vec![0, 0, 0, 0, 0, 0, mk, 0, 0, 0, 0, 0, 0, 0, 0, 0],
                        );
                        return Ok(vec![0x00]);
                    }
                    // Live FW quirk: writing empty slot 0 also zeroes KeyMapping!
                    if payload[1] == 0
                        && payload[6] == 0
                        && payload[7] == 0
                        && payload[12..16].iter().all(|&b| b == 0)
                    {
                        let mk = payload[0];
                        self.blocks.insert(
                            Self::key_for(AllowedOpcode::GetKeyMapping, &[0, mk]),
                            vec![0, 0, 0, 0, 0, 0, mk, 0, 0, 0, 0, 0, 0, 0, 0, 0],
                        );
                    }
                    (AllowedOpcode::GetMacroStep, vec![payload[0], payload[1]])
                }
                _ => return Ok(vec![0x00]),
            };
            self.blocks
                .insert(Self::key_for(get_op, &get_payload), data);
            Ok(vec![0x00])
        }

        fn read_raw_report(
            &mut self,
            _timeout: Duration,
        ) -> Result<Option<[u8; IN_REPORT_LEN]>, CoreError> {
            Ok(None)
        }
    }

    const NO_BACKUP: WriteOptions = WriteOptions {
        save: true,
        auto_backup: false,
    };

    #[test]
    fn rmw_updates_and_saves_and_skips_noop() {
        let mut link = MockLink::new_default();
        let res = update_light_param(&mut link, NO_BACKUP, |lp| {
            lp.mode = LightMode::Static;
            lp.brightness = Percent::new(80)?;
            Ok(())
        })
        .unwrap();
        assert!(res.changed);
        assert!(res.saved);
        assert_eq!(res.before.mode, LightMode::Radar);
        assert_eq!(res.after.mode, LightMode::Static);
        assert_eq!(res.after.speed.get(), 50); // untouched field preserved
        assert_eq!(link.saves, 1);

        // Second identical write must be a no-op (no SET, no SaveConfigPage).
        let writes_before = link.writes.len();
        let res2 = update_light_param(&mut link, NO_BACKUP, |lp| {
            lp.mode = LightMode::Static;
            lp.brightness = Percent::new(80)?;
            Ok(())
        })
        .unwrap();
        assert!(!res2.changed);
        assert!(!res2.saved);
        assert_eq!(link.writes.len(), writes_before);
        assert_eq!(link.saves, 1);
    }

    #[test]
    fn no_save_flag_skips_save_config_page() {
        let mut link = MockLink::new_default();
        let opts = WriteOptions {
            save: false,
            auto_backup: false,
        };
        let res = update_dpad_param(&mut link, opts, |d| {
            d.layout = DpadLayout::BayxSwitch;
            Ok(())
        })
        .unwrap();
        assert!(res.changed);
        assert!(!res.saved);
        assert_eq!(link.saves, 0);
    }

    #[test]
    fn mismatch_triggers_verified_rollback() {
        let mut link = MockLink::new_default();
        link.corrupt_next_write = Some(vec![0x32, 0x32, 0x01]);
        let err = update_light_param(&mut link, NO_BACKUP, |lp| {
            lp.mode = LightMode::Breathing;
            Ok(())
        })
        .unwrap_err();
        assert!(matches!(err, CoreError::VerifyMismatch { .. }));
        assert_eq!(link.saves, 0);
        // Device state must be rolled back to original Radar (0x05).
        let live = link.request(AllowedOpcode::GetLightParam, &[]).unwrap();
        assert_eq!(live, vec![0x32, 0x32, 0x05]);
    }

    #[test]
    fn rollback_failure_is_reported_loudly() {
        let mut link = MockLink::new_default();
        link.corrupt_next_write = Some(vec![0x32, 0x32, 0x01]);
        link.fail_rollback_on = Some(AllowedOpcode::SetLightParam);
        let err = update_light_param(&mut link, NO_BACKUP, |lp| {
            lp.mode = LightMode::Breathing;
            Ok(())
        })
        .unwrap_err();
        assert!(matches!(err, CoreError::RollbackFailed { .. }));
    }

    #[test]
    fn wrong_device_type_refuses_write() {
        let mut link = MockLink::new_default();
        link.device_type = 0x02; // T3 Pro sharing 3537:103e dongle
        let err = update_vibrate(&mut link, NO_BACKUP, |v| {
            v.left_grip = Percent::new(50)?;
            Ok(())
        })
        .unwrap_err();
        assert!(matches!(
            err,
            CoreError::UnexpectedDeviceType { found: 0x02 }
        ));
        assert!(link.writes.is_empty());
    }

    #[test]
    fn clear_macro_restores_key_mapping_to_self_by_default() {
        let mut link = MockLink::new_default();
        let report = clear_macro(&mut link, KEY_L4, false, NO_BACKUP).unwrap();
        assert!(report.keymap_restored_to_self);
        assert!(report.saved);
        let km = parse_key_mapping(
            &link
                .request(AllowedOpcode::GetKeyMapping, &[0, KEY_L4])
                .unwrap(),
        )
        .unwrap();
        assert_eq!(km.mapping_type, 1);
        assert_eq!(km.count, 1);
        assert_eq!(km.codes[0], KEY_L4);

        let report2 = clear_macro(&mut link, KEY_R4, true, NO_BACKUP).unwrap();
        assert!(!report2.keymap_restored_to_self);
        let km2 = parse_key_mapping(
            &link
                .request(AllowedOpcode::GetKeyMapping, &[0, KEY_R4])
                .unwrap(),
        )
        .unwrap();
        assert_eq!(km2.mapping_type, 0);
    }

    #[test]
    fn restore_backup_rejects_bad_block_before_writing() {
        let mut link = MockLink::new_default();
        let mut snap = read_snapshot(&mut link, false).unwrap();
        // Inject invalid brightness=0xFF (T4NPro firmware does not clamp it!).
        snap.blocks
            .insert("light_param".to_owned(), "ff3201".to_owned());
        snap.blocks
            .insert("dpad_param".to_owned(), "010002000000".to_owned());
        let err = restore_backup(&mut link, &snap, NO_BACKUP, false).unwrap_err();
        assert!(matches!(err, CoreError::InvalidValue { .. }));
        assert!(link.writes.is_empty());
    }

    #[test]
    fn restore_backup_rolls_back_earlier_blocks_on_mid_failure() {
        let mut link = MockLink::new_default();
        let mut target = read_snapshot(&mut link, false).unwrap();
        target
            .blocks
            .insert("dpad_param".to_owned(), "010002000000".to_owned());
        target
            .blocks
            .insert("vibrate_param".to_owned(), "191900004b4b".to_owned());
        // Fail the second block write (vibrate_param sorts after dpad_param).
        link.reject_set_on = Some(AllowedOpcode::SetVibrateParam);
        let err = restore_backup(&mut link, &target, NO_BACKUP, false).unwrap_err();
        assert!(matches!(
            err,
            CoreError::DeviceRejected {
                group: 0x06,
                op: 0x01,
                status: 0x02
            }
        ));
        assert_eq!(link.saves, 0);
        // Earlier block dpad_param must be restored to original bytes.
        assert_eq!(
            link.request(AllowedOpcode::GetDpadParam, &[]).unwrap(),
            vec![0x00, 0x00, 0x01, 0x00, 0x00, 0x00]
        );
    }

    #[test]
    fn test_vibrate_is_ram_only() {
        let mut link = MockLink::new_default();
        test_vibrate(&mut link, 50, 50, 0, 0).unwrap();
        assert_eq!(link.saves, 0);
        assert_eq!(link.writes.len(), 1);
        assert_eq!(link.writes[0].0, AllowedOpcode::SetVibrateTest);
    }

    #[test]
    fn check_posix_rc_handles_neg_zero_pos() {
        assert!(check_posix_rc(-1, "test").is_err());
        assert!(check_posix_rc(0, "test").is_ok());
        assert!(check_posix_rc(1, "test").is_ok());
    }

    #[test]
    fn restore_backup_dry_run_and_happy_path_and_idempotency() {
        let mut link = MockLink::new_default();
        let mut target = read_snapshot(&mut link, false).unwrap();
        target
            .blocks
            .insert("dpad_param".to_owned(), "010002000000".to_owned());

        let dry = restore_backup(&mut link, &target, NO_BACKUP, true).unwrap();
        assert_eq!(dry.changed_blocks, vec!["dpad_param"]);
        assert!(!dry.saved);
        assert!(link.writes.is_empty());

        let applied = restore_backup(&mut link, &target, NO_BACKUP, false).unwrap();
        assert_eq!(applied.changed_blocks, vec!["dpad_param"]);
        assert!(applied.saved);
        assert_eq!(link.saves, 1);

        let noop = restore_backup(&mut link, &target, NO_BACKUP, false).unwrap();
        assert!(noop.changed_blocks.is_empty());
        assert!(!noop.saved);
        assert_eq!(link.saves, 1);
    }

    #[test]
    fn restore_backup_rejects_key_payload_zone_mismatch() {
        let mut link = MockLink::new_default();
        let mut target = read_snapshot(&mut link, false).unwrap();
        // light_color/04 payload declares zone 05 (mismatch!).
        target.blocks.insert(
            "light_color/04".to_owned(),
            "05556406006406aa64062a6406".to_owned(),
        );
        let err = restore_backup(&mut link, &target, NO_BACKUP, false).unwrap_err();
        assert!(matches!(err, CoreError::InvalidBackup(_)));
        assert!(link.writes.is_empty());
    }

    #[test]
    fn set_macro_step_roundtrips_real_tc09_vector() {
        let mut link = MockLink::new_default();
        let res = set_macro_step(&mut link, KEY_L4, 0, NO_BACKUP, |st| {
            st.trigger = 1;
            st.loop_enabled = false;
            st.loop_time = crate::model::MacroTick(0);
            st.mapping_type = 1;
            st.count = 1;
            st.codes = [1, 0, 0, 0]; // A
            st.start_time = crate::model::MacroTick::from_ms_rounded(0);
            st.end_time = crate::model::MacroTick::from_ms_rounded(96); // 12 ticks
            Ok(())
        })
        .unwrap();
        assert!(res.changed);
        assert!(res.saved);
        assert_eq!(res.after.end_time.0, 12);
    }

    #[test]
    fn update_key_mapping_rejects_out_of_range_key_id() {
        let mut link = MockLink::new_default();
        let err = update_key_mapping(&mut link, 0xFF, NO_BACKUP, |km| {
            km.toggle = true;
            Ok(())
        })
        .unwrap_err();
        assert!(matches!(
            err,
            CoreError::InvalidValue {
                field: "key_id",
                ..
            }
        ));
        assert!(link.writes.is_empty());
    }

    #[test]
    fn restore_backup_rejects_non_canonical_hex_keys() {
        let mut link = MockLink::new_default();
        for bad_key in ["light_color/0", "light_color/0A", "light_color/+0"] {
            let mut target = read_snapshot(&mut link, false).unwrap();
            target
                .blocks
                .insert(bad_key.to_owned(), "00000064000000000000000000".to_owned());
            let err = restore_backup(&mut link, &target, NO_BACKUP, false).unwrap_err();
            assert!(
                matches!(err, CoreError::InvalidBackup(_)),
                "expected InvalidBackup for {bad_key}, got {err:?}"
            );
        }
        assert!(link.writes.is_empty());
    }

    #[test]
    fn restore_backup_writes_empty_macro_before_restoring_key_mapping() {
        let mut link = MockLink::new_default();
        let base = read_snapshot(&mut link, true).unwrap();
        // Set an active step 0 on L4 so base's empty macro_step/24/00 differs.
        set_macro_step(&mut link, KEY_L4, 0, NO_BACKUP, |st| {
            st.trigger = 1;
            st.mapping_type = 1;
            st.count = 1;
            st.codes = [1, 0, 0, 0];
            st.end_time = crate::model::MacroTick(12);
            Ok(())
        })
        .unwrap();
        restore_backup(&mut link, &base, NO_BACKUP, false).unwrap();
        let km = parse_key_mapping(
            &link
                .request(AllowedOpcode::GetKeyMapping, &[0, KEY_L4])
                .unwrap(),
        )
        .unwrap();
        assert_eq!(km.mapping_type, 1);
        assert_eq!(km.count, 1);
        assert_eq!(km.codes[0], KEY_L4);
    }

    #[test]
    fn update_light_color_normalizes_inactive_leds_on_single_led_zones() {
        let mut link = MockLink::new_default();
        let res = update_light_color(&mut link, LightZone::Panel as u8, NO_BACKUP, |lc| {
            lc.leds = [HsvLed {
                h: WireHue(85),
                s: 100,
                v: 50,
            }; 4];
            Ok(())
        })
        .unwrap();
        assert!(res.changed);
        assert_eq!(res.after.leds[0].h, WireHue(85));
        for led in &res.after.leds[1..] {
            assert_eq!((led.h.0, led.s, led.v), (0, 0, 0));
        }
    }

    #[test]
    fn restore_backup_truncates_longer_macro_via_empty_terminator() {
        let mut link = MockLink::new_default();
        // Ensure slots 1 and 2 exist in mock storage.
        link.blocks.insert(
            MockLink::key_for(AllowedOpcode::GetMacroStep, &[KEY_L4, 1]),
            vec![KEY_L4, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
        );
        link.blocks.insert(
            MockLink::key_for(AllowedOpcode::GetMacroStep, &[KEY_L4, 2]),
            vec![KEY_L4, 2, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
        );
        // Save a 1-step macro backup (should include empty terminator slot 01).
        set_macro_step(&mut link, KEY_L4, 0, NO_BACKUP, |st| {
            st.trigger = 1;
            st.mapping_type = 1;
            st.count = 1;
            st.codes = [1, 0, 0, 0];
            st.end_time = crate::model::MacroTick(12);
            Ok(())
        })
        .unwrap();
        let one_step = read_snapshot(&mut link, true).unwrap();
        assert!(one_step.blocks.contains_key("macro_step/24/00"));
        assert!(one_step.blocks.contains_key("macro_step/24/01"));
        assert!(!one_step.blocks.contains_key("macro_step/24/02"));

        // Extend live macro to 2 steps (slot 01 active).
        set_macro_step(&mut link, KEY_L4, 1, NO_BACKUP, |st| {
            st.trigger = 1;
            st.mapping_type = 1;
            st.count = 1;
            st.codes = [0, 0, 0, 0];
            st.start_time = crate::model::MacroTick(25);
            st.end_time = crate::model::MacroTick(45);
            Ok(())
        })
        .unwrap();

        // Restore 1-step backup: empty terminator slot 01 must clear live slot 01.
        restore_backup(&mut link, &one_step, NO_BACKUP, false).unwrap();
        let s1 = parse_macro_step(
            &link
                .request(AllowedOpcode::GetMacroStep, &[KEY_L4, 1])
                .unwrap(),
        )
        .unwrap();
        assert_eq!(s1.mapping_type, 0);
        assert_eq!(s1.count, 0);
        assert_eq!(s1.end_time.0, 0);
    }

    #[test]
    fn typed_read_helpers_and_replace_macro_roundtrip() {
        let mut link = MockLink::new_default();
        link.blocks.insert(
            MockLink::key_for(AllowedOpcode::GetMacroStep, &[KEY_L4, 1]),
            vec![KEY_L4, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
        );
        assert_eq!(read_vibrate(&mut link).unwrap().left_grip.get(), 0x4b);
        assert_eq!(read_light_param(&mut link).unwrap().mode, LightMode::Radar);
        assert_eq!(
            read_light_color(&mut link, LightZone::Panel as u8)
                .unwrap()
                .zone,
            LightZone::Panel as u8
        );
        assert!(read_light_color(&mut link, 7).is_err());
        assert_eq!(
            read_dpad_param(&mut link).unwrap().layout,
            DpadLayout::AbxyXbox
        );
        assert_eq!(read_stick_curve(&mut link, 0).unwrap().stick, 0);
        assert!(read_stick_curve(&mut link, 2).is_err());
        assert_eq!(read_stick_mapping(&mut link, 1).unwrap().stick, 1);
        assert!(read_stick_mapping(&mut link, 2).is_err());
        assert_eq!(read_trigger_param(&mut link, 0).unwrap().trigger, 0);
        assert!(read_trigger_param(&mut link, 2).is_err());
        assert_eq!(read_key_mapping(&mut link, 1).unwrap().source_key, 1);
        assert!(read_key_mapping(&mut link, 0x2e).is_err());
        assert_eq!(read_motion_curve(&mut link).unwrap().axis_ratio, 0x32);
        assert_eq!(read_motion_mapping(&mut link).unwrap().stick_sens_x, 0x32);
        set_state_report_mode(&mut link, StateReportMode::Raw).unwrap();
        assert_eq!(read_macro_steps(&mut link, KEY_L4).unwrap().len(), 0);

        let step = MacroStep {
            key: KEY_L4,
            index: 0,
            trigger: 1,
            loop_enabled: false,
            loop_time: crate::model::MacroTick(0),
            mapping_type: 1,
            count: 1,
            codes: [1, 0, 0, 0],
            start_time: crate::model::MacroTick(0),
            end_time: crate::model::MacroTick(12),
        };
        replace_macro(&mut link, KEY_L4, &[step], NO_BACKUP).unwrap();
        let active = read_macro_steps(&mut link, KEY_L4).unwrap();
        assert_eq!(active.len(), 1);
        assert_eq!(active[0].codes[0], 1);
        assert!(read_macro_steps(&mut link, 0x01).is_err());
        assert!(replace_macro(&mut link, 0x01, &[], NO_BACKUP).is_err());
        assert!(read_macro_step(&mut link, KEY_L4, MAX_MACRO_STEPS).is_err());

        // Partial non-zero macro fields must NOT be treated as an empty terminator.
        for non_empty in [
            vec![KEY_L4, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0], // mapping_type != 0
            vec![KEY_L4, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0], // count != 0
            vec![KEY_L4, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0], // start_time != 0
            vec![KEY_L4, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1], // end_time != 0
        ] {
            link.blocks.insert(
                MockLink::key_for(AllowedOpcode::GetMacroStep, &[KEY_L4, 0]),
                non_empty,
            );
            assert_eq!(read_macro_steps(&mut link, KEY_L4).unwrap().len(), 1);
        }

        // Reject > MAX_MACRO_STEPS while accepting == MAX_MACRO_STEPS (32).
        let steps_33 = vec![step; usize::from(MAX_MACRO_STEPS) + 1];
        assert!(replace_macro(&mut link, KEY_L4, &steps_33, NO_BACKUP).is_err());
        for idx in 0..MAX_MACRO_STEPS {
            link.blocks.insert(
                MockLink::key_for(AllowedOpcode::GetMacroStep, &[KEY_L4, idx]),
                vec![KEY_L4, idx, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
            );
        }
        let steps_32: Vec<MacroStep> = (0..MAX_MACRO_STEPS)
            .map(|i| MacroStep { index: i, ..step })
            .collect();
        replace_macro(&mut link, KEY_L4, &steps_32, NO_BACKUP).unwrap();
        assert_eq!(
            read_macro_steps(&mut link, KEY_L4).unwrap().len(),
            usize::from(MAX_MACRO_STEPS)
        );
    }

    #[test]
    fn open_owner_lock_file_creates_0600_and_rejects_symlink() {
        use std::os::unix::fs::PermissionsExt;
        let dir = std::env::temp_dir().join(format!("supernova-lock-test-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let lock_path = dir.join("test.lock");
        let f = open_owner_lock_file(&lock_path).unwrap();
        assert_eq!(f.metadata().unwrap().mode() & 0o777, 0o600);
        // Verify O_CLOEXEC is actually set (catches `O_NOFOLLOW | O_CLOEXEC` bitwise mutants).
        let fd_flags = unsafe { libc::fcntl(std::os::fd::AsRawFd::as_raw_fd(&f), libc::F_GETFD) };
        assert_ne!(fd_flags & libc::FD_CLOEXEC, 0);
        drop(f);

        // Insecure mode (0644) must be rejected.
        let loose = dir.join("loose.lock");
        std::fs::write(&loose, b"").unwrap();
        std::fs::set_permissions(&loose, std::fs::Permissions::from_mode(0o644)).unwrap();
        assert!(open_owner_lock_file(&loose).is_err());

        // Symlink to a 0600 target must still be rejected by O_NOFOLLOW.
        let target = dir.join("target");
        std::fs::write(&target, b"").unwrap();
        std::fs::set_permissions(&target, std::fs::Permissions::from_mode(0o600)).unwrap();
        let sym = dir.join("sym.lock");
        std::os::unix::fs::symlink(&target, &sym).unwrap();
        assert!(open_owner_lock_file(&sym).is_err());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn backup_dir_for_mac_isolates_per_controller_hex() {
        let base = Path::new("/tmp/backups");
        let mac = [0x02, 0x11, 0x22, 0x33, 0x44, 0x02];
        assert_eq!(
            backup_dir_for_mac_at(base, mac),
            PathBuf::from("/tmp/backups/021122334402")
        );
    }

    #[test]
    fn apply_identity_panel_color_is_ram_only_and_skips_save() {
        let mut link = MockLink::new_default();
        let res = apply_identity_panel_color(&mut link, [0xff, 0x00, 0x00]).unwrap();
        assert!(res.changed);
        assert_eq!(res.after.zone, LightZone::Panel as u8);
        assert_eq!(res.after.leds[0].s, 100);
        assert_eq!(res.after.leds[0].v, 100);
        assert!(
            !link
                .writes
                .iter()
                .any(|(op, _)| *op == AllowedOpcode::SaveConfigPage),
            "apply_identity_panel_color MUST NOT emit SaveConfigPage"
        );
        assert!(
            link.writes
                .iter()
                .any(|(op, _)| *op == AllowedOpcode::SetLightColor)
        );
    }

    #[test]
    fn block_readback_matches_light_color_quirk_and_strict_bounds() {
        // Non-SetLightColor opcodes stay strict byte-for-byte.
        assert!(block_readback_matches(
            AllowedOpcode::SetVibrateParam,
            &[0x4b, 0x4b],
            &[0x4b, 0x4b]
        ));
        assert!(!block_readback_matches(
            AllowedOpcode::SetVibrateParam,
            &[0x4b, 0x4b],
            &[0x4a, 0x4b]
        ));

        // Length and zone validation (zeroed payloads catch `||` -> `&&` mutant).
        let panel_zero = [0x04, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
        assert!(!block_readback_matches(
            AllowedOpcode::SetLightColor,
            &panel_zero[..12],
            &panel_zero[..12]
        ));
        assert!(!block_readback_matches(
            AllowedOpcode::SetLightColor,
            &panel_zero,
            &panel_zero[..12]
        ));
        assert!(!block_readback_matches(
            AllowedOpcode::SetLightColor,
            &panel_zero[..12],
            &panel_zero
        ));
        let mut invalid_zone = [0u8; 13];
        invalid_zone[0] = 7;
        assert!(!block_readback_matches(
            AllowedOpcode::SetLightColor,
            &invalid_zone,
            &invalid_zone
        ));

        // Single-LED Panel zone (0x04): 0x3b -> 0x3a PASS, exact PASS, wrap 255 -> 0 PASS.
        let panel =
            |h: u8, s: u8, v: u8| -> [u8; 13] { [0x04, h, s, v, 0, 0, 0, 0, 0, 0, 0, 0, 0] };
        assert!(block_readback_matches(
            AllowedOpcode::SetLightColor,
            &panel(0x3b, 0x4d, 0x5a),
            &panel(0x3a, 0x4d, 0x5a)
        ));
        assert!(block_readback_matches(
            AllowedOpcode::SetLightColor,
            &panel(0x00, 0x4d, 0x5a),
            &panel(0x00, 0x4d, 0x5a)
        ));
        assert!(block_readback_matches(
            AllowedOpcode::SetLightColor,
            &panel(0xaa, 0x64, 0x32),
            &panel(0xaa, 0x64, 0x32)
        ));
        assert!(block_readback_matches(
            AllowedOpcode::SetLightColor,
            &panel(0x01, 0x4d, 0x5a),
            &panel(0x00, 0x4d, 0x5a)
        ));
        assert!(block_readback_matches(
            AllowedOpcode::SetLightColor,
            &panel(0xff, 0x4d, 0x5a),
            &panel(0x00, 0x4d, 0x5a)
        ));
        assert!(block_readback_matches(
            AllowedOpcode::SetLightColor,
            &panel(0xff, 0x4d, 0x5a),
            &panel(0xfe, 0x4d, 0x5a)
        ));
        assert!(block_readback_matches(
            AllowedOpcode::SetLightColor,
            &panel(0xff, 0x4d, 0x5a),
            &panel(0xff, 0x4d, 0x5a)
        ));

        // Reject out-of-tolerance hue drift, wrap from non-255, zone/S/V mismatch, and inactive LED noise.
        for (exp, act) in [
            (panel(0x3b, 0x4d, 0x5a), panel(0x39, 0x4d, 0x5a)), // -2
            (panel(0x3b, 0x4d, 0x5a), panel(0x3c, 0x4d, 0x5a)), // +1
            (panel(0x00, 0x4d, 0x5a), panel(0xff, 0x4d, 0x5a)), // 0 -> 255 forbidden
            (panel(0x00, 0x4d, 0x5a), panel(0x01, 0x4d, 0x5a)), // 0 -> 1 forbidden
            (panel(0xfe, 0x4d, 0x5a), panel(0x00, 0x4d, 0x5a)), // 254 -> 0 forbidden
            (panel(0xff, 0x4d, 0x5a), panel(0x01, 0x4d, 0x5a)), // 255 -> 1 forbidden
            (panel(0xff, 0x4d, 0x5a), panel(0xfd, 0x4d, 0x5a)), // 255 -> 253 forbidden
            (panel(0x3b, 0x4d, 0x5a), panel(0x3b, 0x4e, 0x5a)), // S mismatch
            (panel(0x3b, 0x4d, 0x5a), panel(0x3b, 0x4d, 0x59)), // V mismatch
        ] {
            assert!(
                !block_readback_matches(AllowedOpcode::SetLightColor, &exp, &act),
                "expected mismatch for {exp:?} vs {act:?}"
            );
        }
        let mut wrong_zone = panel(0x3b, 0x4d, 0x5a);
        wrong_zone[0] = 0x00;
        assert!(!block_readback_matches(
            AllowedOpcode::SetLightColor,
            &panel(0x3b, 0x4d, 0x5a),
            &wrong_zone
        ));
        let mut dirty_inactive = panel(0x3b, 0x4d, 0x5a);
        dirty_inactive[4] = 0x01;
        assert!(!block_readback_matches(
            AllowedOpcode::SetLightColor,
            &panel(0x3b, 0x4d, 0x5a),
            &dirty_inactive
        ));
        assert!(!block_readback_matches(
            AllowedOpcode::SetLightColor,
            &dirty_inactive,
            &panel(0x3b, 0x4d, 0x5a)
        ));

        // 4-LED Abxy zone (0x05): validate all 4 active LEDs strictly.
        let abxy_exp = [0x05, 42, 100, 50, 59, 77, 90, 255, 80, 60, 128, 90, 40];
        let abxy_ok = [0x05, 41, 100, 50, 58, 77, 90, 0, 80, 60, 127, 90, 40];
        let mut abxy_bad_last = abxy_ok;
        abxy_bad_last[10] = 126; // LED3 off by -2
        assert!(block_readback_matches(
            AllowedOpcode::SetLightColor,
            &abxy_exp,
            &abxy_ok
        ));
        assert!(!block_readback_matches(
            AllowedOpcode::SetLightColor,
            &abxy_exp,
            &abxy_bad_last
        ));
    }

    #[test]
    fn write_rollback_and_restore_backup_handle_light_color_hue_truncation() {
        struct HueQuirkLink {
            inner: MockLink,
            /// Optional fixed offset applied to Panel LED0 hue on `SetLightColor`.
            override_hue: Option<u8>,
            /// Optional override used on rollback read-back when `after` differed.
            hue_fn: fn(u8) -> u8,
        }
        impl Link for HueQuirkLink {
            fn connection_kind(&self) -> ConnectionKind {
                self.inner.connection_kind()
            }

            fn request(&mut self, op: AllowedOpcode, payload: &[u8]) -> Result<Vec<u8>, CoreError> {
                if op == AllowedOpcode::SetLightColor {
                    let mut stored = payload.to_vec();
                    if stored[0] == LightZone::Panel as u8 {
                        stored[1] = self.override_hue.unwrap_or((self.hue_fn)(stored[1]));
                    }
                    self.inner.writes.push((op, payload.to_vec()));
                    self.inner.blocks.insert(
                        MockLink::key_for(AllowedOpcode::GetLightColor, &[stored[0]]),
                        stored,
                    );
                    return Ok(vec![0x00]);
                }
                self.inner.request(op, payload)
            }

            fn read_raw_report(
                &mut self,
                timeout: std::time::Duration,
            ) -> Result<Option<[u8; crate::protocol::IN_REPORT_LEN]>, CoreError> {
                self.inner.read_raw_report(timeout)
            }
        }

        // Exact live T4NPro FW quirk: 0x3b -> 0x3a, 0x3a -> 0x39, 0xff -> 0x00.
        let fw_trunc = |h: u8| -> u8 { if h == 0 || h == u8::MAX { 0 } else { h - 1 } };

        // 1) write_verify_or_rollback accepts 0x3b -> 0x3a.
        let mut link = HueQuirkLink {
            inner: MockLink::new_default(),
            override_hue: None,
            hue_fn: fw_trunc,
        };
        let panel_before = vec![0x04, 0x3a, 0x4d, 0x5a, 0, 0, 0, 0, 0, 0, 0, 0, 0];
        let panel_target = vec![0x04, 0x3b, 0x4d, 0x5a, 0, 0, 0, 0, 0, 0, 0, 0, 0];
        let after = write_verify_or_rollback(
            &mut link,
            "light_color-04",
            AllowedOpcode::GetLightColor,
            &[0x04],
            AllowedOpcode::SetLightColor,
            &panel_before,
            &panel_target,
        )
        .unwrap();
        assert_eq!(after[1], 0x3a);

        // 2) rollback_block accepts non-idempotent 0x3a -> 0x39 read-back without RollbackFailed.
        rollback_block(
            &mut link,
            AllowedOpcode::GetLightColor,
            &[0x04],
            AllowedOpcode::SetLightColor,
            &panel_before,
        )
        .unwrap();

        // 3) Out-of-tolerance hue drift (0x39 for 0x3b) triggers VerifyMismatch + clean rollback.
        let mut drift_link = HueQuirkLink {
            inner: MockLink::new_default(),
            override_hue: Some(0x39),
            hue_fn: fw_trunc,
        };
        let err = write_verify_or_rollback(
            &mut drift_link,
            "light_color-04",
            AllowedOpcode::GetLightColor,
            &[0x04],
            AllowedOpcode::SetLightColor,
            &panel_before,
            &panel_target,
        )
        .unwrap_err();
        assert!(matches!(err, CoreError::VerifyMismatch { .. }));

        // 4) restore_backup of light_color/04 with 0x3b succeeds under FW hue truncation.
        let mut restore_link = HueQuirkLink {
            inner: MockLink::new_default(),
            override_hue: None,
            hue_fn: fw_trunc,
        };
        let mut backup = read_snapshot(&mut restore_link.inner, false).unwrap();
        backup
            .blocks
            .insert("light_color/04".to_owned(), to_hex(&panel_target));
        let report = restore_backup(&mut restore_link, &backup, NO_BACKUP, false).unwrap();
        assert_eq!(report.changed_blocks, vec!["light_color/04".to_owned()]);
    }
}
