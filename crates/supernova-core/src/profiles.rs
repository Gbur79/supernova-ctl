//! Opt-in RAM-only Gaming Profiles driven by `/proc/<pid>/cmdline` matching.
//!
//! Safety invariants:
//! - Process scanning is restricted strictly to `uid == geteuid()` (both `/proc/<pid>`
//!   directory ownership and `/proc/<pid>/status` real+effective UID fields).
//! - Raw `/proc/<pid>/cmdline` contents are NEVER stored, returned, formatted, or logged.
//! - Auto-switching is strictly RAM-only (`WriteOptions { save: false, auto_backup: false }`);
//!   `SaveConfigPage` (`0x08/0x03`) is never emitted by this module.
//! - Polling interval is opt-in and constrained to `2..=3` seconds (no implicit daemon).
//! - `CoreError::DeviceBusy` yields the tick cleanly without mutating watcher state.

use crate::error::CoreError;
use crate::ipc::current_euid;
use crate::ops::{RestoreReport, WriteOptions, restore_backup};
use crate::safety::SUPER_NOVA_DEVICE_TYPE;
use crate::snapshot::{BACKUP_FORMAT, BackupFile, read_snapshot};
use crate::transport::Link;
use serde::{Deserialize, Serialize};
use std::collections::BTreeSet;
use std::fs::{self, OpenOptions};
use std::io::{ErrorKind, Read};
use std::os::unix::fs::{MetadataExt, OpenOptionsExt};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

pub const PROFILES_FORMAT: &str = "supernova-profiles/1";
pub const MIN_POLL_INTERVAL_SECS: u64 = 2;
pub const DEFAULT_POLL_INTERVAL_SECS: u64 = 2;
pub const MAX_POLL_INTERVAL_SECS: u64 = 3;
pub const MIN_MATCH_PATTERN_LEN: usize = 2;

const MAX_PROFILE_ID_LEN: usize = 64;
const MAX_PROFILE_NAME_LEN: usize = 128;
const MAX_PROFILES_BYTES: usize = 65_536;
const MAX_PROC_STATUS_BYTES: usize = 4_096;
const MAX_PROC_CMDLINE_BYTES: usize = 16_384;

const RAM_ONLY_WRITE_OPTS: WriteOptions = WriteOptions {
    save: false,
    auto_backup: false,
};

const fn default_enabled() -> bool {
    true
}

/// On-disk gaming profiles configuration (`$XDG_CONFIG_HOME/supernova-ctl/profiles.json`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ProfileConfig {
    pub format: String,
    #[serde(default)]
    pub profiles: Vec<GameProfile>,
}

impl Default for ProfileConfig {
    fn default() -> Self {
        Self {
            format: PROFILES_FORMAT.to_owned(),
            profiles: Vec::new(),
        }
    }
}

/// A single opt-in game profile mapped to a `deadband-supernova-backup/1` JSON file.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct GameProfile {
    pub id: String,
    pub name: String,
    #[serde(default = "default_enabled")]
    pub enabled: bool,
    #[serde(default)]
    pub priority: i32,
    pub match_args: Vec<String>,
    pub backup: PathBuf,
}

/// Safe metadata describing a matched profile (intentionally omits raw `cmdline`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct MatchedProfile {
    pub id: String,
    pub name: String,
    pub priority: i32,
    pub matched_pid: u32,
}

/// Outcome of a single profile watcher tick.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
#[serde(tag = "action", rename_all = "snake_case")]
pub enum SwitchAction {
    Unchanged,
    Applied {
        profile_id: String,
        profile_name: String,
        changed_blocks: usize,
    },
    RestoredBaseline {
        changed_blocks: usize,
    },
    SkippedBusy {
        #[serde(default, skip_serializing_if = "Option::is_none")]
        target_profile_id: Option<String>,
        waited_ms: u64,
    },
}

/// Tracks the currently applied profile and the RAM baseline captured before switching.
#[derive(Debug, Clone, Default)]
pub struct ProfileSwitchState {
    active_id: Option<String>,
    baseline: Option<BackupFile>,
}

impl ProfileSwitchState {
    #[must_use]
    pub fn active_id(&self) -> Option<&str> {
        self.active_id.as_deref()
    }

    #[must_use]
    pub const fn has_baseline(&self) -> bool {
        self.baseline.is_some()
    }

    pub fn clear(&mut self) {
        self.active_id = None;
        self.baseline = None;
    }
}

/// Validates that an opt-in polling interval falls within the P5 `2..=3` second invariant.
pub fn validate_poll_interval_secs(secs: u64) -> Result<u64, CoreError> {
    if !(MIN_POLL_INTERVAL_SECS..=MAX_POLL_INTERVAL_SECS).contains(&secs) {
        return Err(CoreError::InvalidValue {
            field: "interval",
            detail: format!(
                "poll interval {secs}s out of bounds (expected {MIN_POLL_INTERVAL_SECS}..={MAX_POLL_INTERVAL_SECS})"
            ),
        });
    }
    Ok(secs)
}

/// Returns `true` for non-empty ASCII `[A-Za-z0-9_-]` profile IDs up to 64 bytes.
#[must_use]
pub fn is_valid_profile_id(id: &str) -> bool {
    !id.is_empty()
        && id.len() <= MAX_PROFILE_ID_LEN
        && id
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || b == b'-' || b == b'_')
}

impl ProfileConfig {
    /// Returns `$XDG_CONFIG_HOME/supernova-ctl/profiles.json` (or `~/.config/supernova-ctl/profiles.json`).
    #[must_use]
    pub fn default_path() -> PathBuf {
        if let Some(xdg) =
            std::env::var_os("XDG_CONFIG_HOME").filter(|v| Path::new(v).is_absolute())
        {
            return PathBuf::from(xdg)
                .join("supernova-ctl")
                .join("profiles.json");
        }
        if let Some(home) = std::env::var_os("HOME").filter(|v| !v.is_empty()) {
            return PathBuf::from(home)
                .join(".config")
                .join("supernova-ctl")
                .join("profiles.json");
        }
        PathBuf::from(".").join("profiles.json")
    }

    pub fn load_default() -> Result<Self, CoreError> {
        Self::load_at(&Self::default_path())
    }

    /// Loads and validates `profiles.json` with `O_NOFOLLOW | O_CLOEXEC` and bounded size.
    /// Returns an empty default config when the file does not exist.
    pub fn load_at(path: &Path) -> Result<Self, CoreError> {
        let raw = match read_bounded_nofollow(path, MAX_PROFILES_BYTES + 1) {
            Ok(bytes) => bytes,
            Err(err) if err.kind() == ErrorKind::NotFound => return Ok(Self::default()),
            Err(source) => {
                return Err(CoreError::Io {
                    context: path.display().to_string(),
                    source,
                });
            }
        };
        if raw.len() > MAX_PROFILES_BYTES {
            return Err(CoreError::InvalidValue {
                field: "profiles",
                detail: format!("file exceeds {MAX_PROFILES_BYTES} bytes limit"),
            });
        }
        let parsed: Self = serde_json::from_slice(&raw)?;
        parsed.validate()?;
        Ok(parsed)
    }

    /// Validates config format, profile IDs, names, match patterns, and backup paths.
    pub fn validate(&self) -> Result<(), CoreError> {
        if self.format != PROFILES_FORMAT {
            return Err(CoreError::InvalidValue {
                field: "profiles.format",
                detail: format!(
                    "unsupported format '{}' (expected '{PROFILES_FORMAT}')",
                    self.format
                ),
            });
        }
        let mut seen_ids = BTreeSet::new();
        for profile in &self.profiles {
            if !is_valid_profile_id(&profile.id) {
                return Err(CoreError::InvalidValue {
                    field: "profiles.id",
                    detail: format!(
                        "invalid profile id '{}' (expected 1..={MAX_PROFILE_ID_LEN} ASCII [A-Za-z0-9_-])",
                        profile.id
                    ),
                });
            }
            if !seen_ids.insert(profile.id.as_str()) {
                return Err(CoreError::InvalidValue {
                    field: "profiles.id",
                    detail: format!("duplicate profile id '{}'", profile.id),
                });
            }
            let name = profile.name.trim();
            if name.is_empty()
                || profile.name.len() > MAX_PROFILE_NAME_LEN
                || profile.name.chars().any(char::is_control)
            {
                return Err(CoreError::InvalidValue {
                    field: "profiles.name",
                    detail: format!("invalid name for profile '{}'", profile.id),
                });
            }
            if profile.match_args.is_empty() {
                return Err(CoreError::InvalidValue {
                    field: "profiles.match_args",
                    detail: format!("profile '{}' must define at least one matcher", profile.id),
                });
            }
            for pattern in &profile.match_args {
                let trimmed = pattern.trim();
                if trimmed.len() < MIN_MATCH_PATTERN_LEN || pattern.chars().any(char::is_control) {
                    return Err(CoreError::InvalidValue {
                        field: "profiles.match_args",
                        detail: format!(
                            "profile '{}' has invalid matcher (min {MIN_MATCH_PATTERN_LEN} chars, no control characters)",
                            profile.id
                        ),
                    });
                }
            }
            let backup_str = profile.backup.to_string_lossy();
            if backup_str.is_empty() || backup_str.contains('\0') {
                return Err(CoreError::InvalidValue {
                    field: "profiles.backup",
                    detail: format!("profile '{}' has empty or invalid backup path", profile.id),
                });
            }
        }
        Ok(())
    }

    #[must_use]
    pub fn find_by_id(&self, id: &str) -> Option<&GameProfile> {
        self.profiles.iter().find(|p| p.id == id)
    }
}

fn read_bounded_nofollow(path: &Path, max_bytes: usize) -> std::io::Result<Vec<u8>> {
    let file = OpenOptions::new()
        .read(true)
        .custom_flags(libc::O_NOFOLLOW | libc::O_CLOEXEC)
        .open(path)?;
    let mut buf = Vec::with_capacity(max_bytes.min(4096));
    file.take(max_bytes as u64).read_to_end(&mut buf)?;
    Ok(buf)
}

/// Parses real and effective UIDs from `/proc/<pid>/status` (`Uid:\t<real>\t<eff>\t<saved>\t<fs>`).
#[must_use]
pub fn parse_status_uids(status: &str) -> Option<(u32, u32)> {
    for line in status.lines() {
        if let Some(rest) = line.strip_prefix("Uid:") {
            let mut fields = rest.split_ascii_whitespace();
            let real = fields.next()?.parse::<u32>().ok()?;
            let effective = fields.next()?.parse::<u32>().ok()?;
            return Some((real, effective));
        }
    }
    None
}

fn normalize_match_patterns(patterns: &[String]) -> Vec<String> {
    patterns
        .iter()
        .map(|p| p.trim().to_ascii_lowercase())
        .filter(|p| p.len() >= MIN_MATCH_PATTERN_LEN)
        .collect()
}

fn match_cmdline_with_normalized(cmdline: &[u8], norm_patterns: &[String]) -> bool {
    if norm_patterns.is_empty() {
        return false;
    }
    for segment in cmdline.split(|&b| b == 0) {
        if segment.is_empty() {
            continue;
        }
        let arg = String::from_utf8_lossy(segment).to_ascii_lowercase();
        if norm_patterns.iter().any(|pat| arg.contains(pat.as_str())) {
            return true;
        }
    }
    false
}

/// Matches trimmed, case-insensitive patterns against individual NUL-separated `/proc/<pid>/cmdline` args.
/// Never stores or logs the raw `cmdline` buffer.
#[must_use]
pub fn match_args_against_cmdline(cmdline: &[u8], patterns: &[String]) -> bool {
    let norm_patterns = normalize_match_patterns(patterns);
    match_cmdline_with_normalized(cmdline, &norm_patterns)
}

/// Selects the highest-priority matched profile (tie-break: lexicographically smallest `id`, then `matched_pid`).
#[must_use]
pub fn select_best_match(matches: Vec<MatchedProfile>) -> Option<MatchedProfile> {
    matches.into_iter().min_by(|a, b| {
        b.priority
            .cmp(&a.priority)
            .then_with(|| a.id.cmp(&b.id))
            .then_with(|| a.matched_pid.cmp(&b.matched_pid))
    })
}

/// Scans `/proc` for the current effective UID, skipping `std::process::id()`.
pub fn match_profiles_in_proc(config: &ProfileConfig) -> Result<Option<MatchedProfile>, CoreError> {
    match_profiles_in_proc_at(
        Path::new("/proc"),
        config,
        current_euid(),
        std::process::id(),
    )
}

/// Scans an explicit procfs root for processes matching `expected_uid` (real, effective, and dir owner).
/// Raw `/proc/<pid>/cmdline` bytes are dropped immediately after matching and never surfaced.
pub fn match_profiles_in_proc_at(
    proc_root: &Path,
    config: &ProfileConfig,
    expected_uid: u32,
    self_pid: u32,
) -> Result<Option<MatchedProfile>, CoreError> {
    let enabled: Vec<(&GameProfile, Vec<String>)> = config
        .profiles
        .iter()
        .filter(|p| p.enabled)
        .map(|p| (p, normalize_match_patterns(&p.match_args)))
        .filter(|(_, pats)| !pats.is_empty())
        .collect();
    if enabled.is_empty() {
        return Ok(None);
    }
    let entries = fs::read_dir(proc_root).map_err(|source| CoreError::Io {
        context: proc_root.display().to_string(),
        source,
    })?;
    let mut best: Option<MatchedProfile> = None;
    for entry in entries.flatten() {
        let fname = entry.file_name();
        let Some(pid_str) = fname.to_str() else {
            continue;
        };
        if !pid_str.bytes().all(|b| b.is_ascii_digit()) {
            continue;
        }
        let Ok(pid) = pid_str.parse::<u32>() else {
            continue;
        };
        if pid == self_pid {
            continue;
        }
        let Ok(meta) = entry.metadata() else {
            continue;
        };
        if !meta.is_dir() || meta.uid() != expected_uid {
            continue;
        }
        let pid_dir = entry.path();
        let status_bytes =
            match read_bounded_nofollow(&pid_dir.join("status"), MAX_PROC_STATUS_BYTES) {
                Ok(b) => b,
                Err(_) => continue,
            };
        let status_text = String::from_utf8_lossy(&status_bytes);
        if parse_status_uids(&status_text) != Some((expected_uid, expected_uid)) {
            continue;
        }
        let cmdline_bytes =
            match read_bounded_nofollow(&pid_dir.join("cmdline"), MAX_PROC_CMDLINE_BYTES) {
                Ok(b) => b,
                Err(_) => continue,
            };
        for (profile, norm_patterns) in &enabled {
            if match_cmdline_with_normalized(&cmdline_bytes, norm_patterns) {
                let candidate = MatchedProfile {
                    id: profile.id.clone(),
                    name: profile.name.clone(),
                    priority: profile.priority,
                    matched_pid: pid,
                };
                best = match best {
                    None => Some(candidate),
                    Some(prev) => select_best_match(vec![prev, candidate]),
                };
            }
        }
        // `cmdline_bytes` drops here immediately without being stored, returned, or logged.
    }
    Ok(best)
}

/// Overlays a profile's blocks onto a captured baseline snapshot so switching A -> B
/// never leaks overridden blocks from A into B.
#[must_use]
pub fn overlay_backup_blocks(baseline: &BackupFile, overlay: &BackupFile) -> BackupFile {
    let mut merged = baseline.clone();
    for (key, value) in &overlay.blocks {
        merged.blocks.insert(key.clone(), value.clone());
    }
    merged
}

/// Applies `target` strictly in RAM (`save: false`, `auto_backup: false`).
/// Guarantees `SaveConfigPage` (`0x08/0x03`) is never emitted on auto-switch.
pub fn apply_profile_ram_only<L: Link>(
    link: &mut L,
    target: &BackupFile,
) -> Result<RestoreReport, CoreError> {
    restore_backup(link, target, RAM_ONLY_WRITE_OPTS, false)
}

/// Sleeps for up to `duration`, waking promptly when `interrupted` is set (via POSIX `poll()`
/// without `SA_RESTART`, paired with `ops::install_interrupt_handler`).
pub fn sleep_interruptible(duration: Duration, interrupted: &AtomicBool) {
    let deadline = Instant::now() + duration;
    while !interrupted.load(Ordering::Relaxed) {
        let now = Instant::now();
        if now >= deadline {
            break;
        }
        let rem = deadline.saturating_duration_since(now);
        let chunk_ms = i32::try_from(rem.as_millis().clamp(1, 250)).unwrap_or(250);
        // SAFETY: `nfds == 0` with a null `pollfd` pointer is valid POSIX `poll()` sleep
        // and exits promptly with `EINTR` when `SIGINT`/`SIGTERM` fires (no `SA_RESTART`).
        let _ = unsafe { libc::poll(std::ptr::null_mut(), 0, chunk_ms) };
    }
}

/// Executes one state-machine transition for the opt-in profile watcher.
///
/// - On steady state (`matched == active_id`), `open_link` is never called (zero `HidLock` traffic).
/// - Profile JSON is loaded & format-checked before acquiring `HidLock`.
/// - `CoreError::DeviceBusy` yields the tick without mutating `state`.
/// - All device writes are strictly RAM-only (`apply_profile_ram_only`).
pub fn apply_switch_step<L, FL, FO>(
    config: &ProfileConfig,
    state: &mut ProfileSwitchState,
    matched: Option<&MatchedProfile>,
    load_backup: FL,
    open_link: FO,
) -> Result<SwitchAction, CoreError>
where
    L: Link,
    FL: FnOnce(&Path) -> Result<BackupFile, CoreError>,
    FO: FnOnce() -> Result<L, CoreError>,
{
    let desired_id = matched.map(|m| m.id.as_str());
    if desired_id == state.active_id.as_deref() {
        return Ok(SwitchAction::Unchanged);
    }

    match matched {
        Some(target_match) => {
            let profile =
                config
                    .find_by_id(&target_match.id)
                    .ok_or_else(|| CoreError::InvalidValue {
                        field: "profiles.id",
                        detail: format!(
                            "matched profile '{}' not found in config",
                            target_match.id
                        ),
                    })?;
            let overlay = load_backup(&profile.backup)?;
            if overlay.format != BACKUP_FORMAT {
                return Err(CoreError::InvalidBackup(format!(
                    "unsupported format '{}' (expected '{BACKUP_FORMAT}')",
                    overlay.format
                )));
            }
            if overlay.device_type != SUPER_NOVA_DEVICE_TYPE {
                return Err(CoreError::InvalidBackup(format!(
                    "unsupported device_type 0x{:02x} (expected 0x{SUPER_NOVA_DEVICE_TYPE:02x})",
                    overlay.device_type
                )));
            }
            let mut link = match open_link() {
                Ok(l) => l,
                Err(CoreError::DeviceBusy { waited_ms }) => {
                    return Ok(SwitchAction::SkippedBusy {
                        target_profile_id: Some(target_match.id.clone()),
                        waited_ms,
                    });
                }
                Err(err) => return Err(err),
            };
            let captured_baseline = if state.baseline.is_none() {
                Some(read_snapshot(&mut link, true)?)
            } else {
                None
            };
            let base_ref = captured_baseline
                .as_ref()
                .or(state.baseline.as_ref())
                .ok_or_else(|| CoreError::InvalidValue {
                    field: "profiles.baseline",
                    detail: "missing baseline snapshot".to_owned(),
                })?;
            let merged = overlay_backup_blocks(base_ref, &overlay);
            let report = apply_profile_ram_only(&mut link, &merged)?;
            if let Some(base) = captured_baseline {
                state.baseline = Some(base);
            }
            state.active_id = Some(target_match.id.clone());
            Ok(SwitchAction::Applied {
                profile_id: target_match.id.clone(),
                profile_name: target_match.name.clone(),
                changed_blocks: report.changed_blocks.len(),
            })
        }
        None => {
            let Some(baseline) = state.baseline.as_ref() else {
                state.clear();
                return Ok(SwitchAction::Unchanged);
            };
            let mut link = match open_link() {
                Ok(l) => l,
                Err(CoreError::DeviceBusy { waited_ms }) => {
                    return Ok(SwitchAction::SkippedBusy {
                        target_profile_id: None,
                        waited_ms,
                    });
                }
                Err(err) => return Err(err),
            };
            let report = apply_profile_ram_only(&mut link, baseline)?;
            state.clear();
            Ok(SwitchAction::RestoredBaseline {
                changed_blocks: report.changed_blocks.len(),
            })
        }
    }
}

#[cfg(test)]
#[expect(clippy::unwrap_used, reason = "unit test module")]
mod tests {
    use super::*;
    use crate::model::{ConnectionKind, KEY_ID_RANGE, LightZone, MACRO_KEYS};
    use crate::protocol::IN_REPORT_LEN;
    use crate::safety::AllowedOpcode;
    use crate::snapshot::to_hex;
    use std::collections::BTreeMap;
    use std::io::Write;
    use std::sync::atomic::{AtomicU64, Ordering};
    use std::time::Duration;

    static TEST_SEQ: AtomicU64 = AtomicU64::new(0);

    fn temp_dir(tag: &str) -> PathBuf {
        let seq = TEST_SEQ.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "supernova-profiles-test-{tag}-{}-{seq}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        dir
    }

    fn write_proc_fixture(proc_root: &Path, pid: u32, status: &str, cmdline: &[u8]) {
        let pid_dir = proc_root.join(pid.to_string());
        fs::create_dir_all(&pid_dir).unwrap();
        fs::File::create(pid_dir.join("status"))
            .unwrap()
            .write_all(status.as_bytes())
            .unwrap();
        fs::File::create(pid_dir.join("cmdline"))
            .unwrap()
            .write_all(cmdline)
            .unwrap();
    }

    struct MockLink {
        blocks: BTreeMap<Vec<u8>, Vec<u8>>,
        writes: Vec<(AllowedOpcode, Vec<u8>)>,
        saves: usize,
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
            for z in LightZone::UI_ZONES {
                let zone = z as u8;
                blocks.insert(
                    key(AllowedOpcode::GetLightColor, &[zone]),
                    vec![
                        zone, 0x55, 0x64, 0x06, 0x00, 0x64, 0x06, 0xaa, 0x64, 0x06, 0x2a, 0x64,
                        0x06,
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
                blocks.insert(
                    key(AllowedOpcode::GetTriggerParam, &[s]),
                    vec![
                        s, 0, 0x0a, 0x14, 5, 0, 0x1e, 0x1e, 0x32, 0x32, 0x46, 0x46, 0x5f, 0x64, 0,
                        0x32,
                    ],
                );
            }
            for k in KEY_ID_RANGE {
                blocks.insert(
                    key(AllowedOpcode::GetKeyMapping, &[0x00, k]),
                    vec![0, 0, 0, 0, 0, 0, k, 0, 0, 0, 1, 1, k, 0, 0, 0],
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
            for mk in MACRO_KEYS {
                blocks.insert(
                    key(AllowedOpcode::GetMacroStep, &[mk, 0x00]),
                    vec![mk, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
                );
            }
            Self {
                blocks,
                writes: Vec::new(),
                saves: 0,
            }
        }

        fn vib_bytes(&self) -> Vec<u8> {
            let (g, o) = AllowedOpcode::GetVibrateParam.pair();
            self.blocks.get(&vec![g, o]).unwrap().clone()
        }

        fn light_bytes(&self) -> Vec<u8> {
            let (g, o) = AllowedOpcode::GetLightParam.pair();
            self.blocks.get(&vec![g, o]).unwrap().clone()
        }
    }

    impl Link for MockLink {
        fn connection_kind(&self) -> ConnectionKind {
            ConnectionKind::WiredUsbC
        }

        fn request(&mut self, opcode: AllowedOpcode, payload: &[u8]) -> Result<Vec<u8>, CoreError> {
            match opcode {
                AllowedOpcode::GetDeviceInfo => Ok(vec![
                    SUPER_NOVA_DEVICE_TYPE,
                    0x01,
                    0x02,
                    0x04,
                    0xaa,
                    0xbb,
                    0xcc,
                    0xdd,
                    0xee,
                    0xff,
                    0x50,
                    0x00,
                ]),
                AllowedOpcode::SaveConfigPage => {
                    self.saves += 1;
                    self.writes.push((opcode, payload.to_vec()));
                    Ok(vec![0x00])
                }
                AllowedOpcode::SetVibrateParam => {
                    self.writes.push((opcode, payload.to_vec()));
                    let (g, o) = AllowedOpcode::GetVibrateParam.pair();
                    self.blocks.insert(vec![g, o], payload.to_vec());
                    Ok(vec![0x00])
                }
                AllowedOpcode::SetLightParam => {
                    self.writes.push((opcode, payload.to_vec()));
                    let (g, o) = AllowedOpcode::GetLightParam.pair();
                    self.blocks.insert(vec![g, o], payload.to_vec());
                    Ok(vec![0x00])
                }
                other => {
                    let (g, o) = other.pair();
                    let mut k = vec![g, o];
                    k.extend_from_slice(payload);
                    Ok(self.blocks.get(&k).cloned().unwrap_or_default())
                }
            }
        }

        fn read_raw_report(
            &mut self,
            _timeout: Duration,
        ) -> Result<Option<[u8; IN_REPORT_LEN]>, CoreError> {
            Ok(None)
        }
    }

    fn single_block_backup(key: &str, bytes: &[u8]) -> BackupFile {
        let mut blocks = BTreeMap::new();
        blocks.insert(key.to_owned(), to_hex(bytes));
        BackupFile {
            format: BACKUP_FORMAT.to_owned(),
            device_type: SUPER_NOVA_DEVICE_TYPE,
            pad_mac: None,
            pad_fw: None,
            dongle_mac: None,
            dongle_fw: None,
            alias: None,
            blocks,
        }
    }

    fn sample_config() -> ProfileConfig {
        ProfileConfig {
            format: PROFILES_FORMAT.to_owned(),
            profiles: vec![
                GameProfile {
                    id: "fps".to_owned(),
                    name: "FPS".to_owned(),
                    enabled: true,
                    priority: 10,
                    match_args: vec!["cs2".to_owned()],
                    backup: PathBuf::from("/tmp/fps.json"),
                },
                GameProfile {
                    id: "rpg".to_owned(),
                    name: "RPG".to_owned(),
                    enabled: true,
                    priority: 20,
                    match_args: vec!["AppId=1091500".to_owned(), "Cyberpunk2077.exe".to_owned()],
                    backup: PathBuf::from("/tmp/rpg.json"),
                },
            ],
        }
    }

    #[test]
    fn poll_interval_strictly_bounded_to_2_or_3_secs() {
        assert!(validate_poll_interval_secs(0).is_err());
        assert!(validate_poll_interval_secs(1).is_err());
        assert_eq!(validate_poll_interval_secs(2).unwrap(), 2);
        assert_eq!(validate_poll_interval_secs(3).unwrap(), 3);
        assert!(validate_poll_interval_secs(4).is_err());
    }

    #[test]
    fn config_validation_rejects_bad_ids_duplicates_and_short_matchers() {
        let valid = sample_config();
        valid.validate().unwrap();
        assert!(is_valid_profile_id("a-b_c1"));
        assert!(is_valid_profile_id("fps-1"));
        assert!(is_valid_profile_id("fps_1"));
        assert!(!is_valid_profile_id(""));
        assert_eq!(valid.find_by_id("fps").unwrap().name, "FPS");
        assert_eq!(valid.find_by_id("rpg").unwrap().name, "RPG");
        assert!(valid.find_by_id("missing").is_none());

        let omitted_enabled: GameProfile = serde_json::from_str(
            r#"{"id":"p1","name":"One","match_args":["cs"],"backup":"/tmp/p1.json"}"#,
        )
        .unwrap();
        assert!(omitted_enabled.enabled);

        let mut bad_fmt = valid.clone();
        bad_fmt.format = "wrong/1".to_owned();
        assert!(bad_fmt.validate().is_err());

        let mut dup = valid.clone();
        dup.profiles[1].id = "fps".to_owned();
        assert!(dup.validate().is_err());

        let mut bad_id = valid.clone();
        bad_id.profiles[0].id = "bad id!".to_owned();
        assert!(bad_id.validate().is_err());

        let mut exact_2char = valid.clone();
        exact_2char.profiles[0].match_args = vec!["cs".to_owned()];
        exact_2char.validate().unwrap();

        let mut short_pat = valid.clone();
        short_pat.profiles[0].match_args = vec!["a".to_owned()];
        assert!(short_pat.validate().is_err());

        let mut empty_match = valid.clone();
        empty_match.profiles[0].match_args.clear();
        assert!(empty_match.validate().is_err());

        let mut empty_name = valid.clone();
        empty_name.profiles[0].name = "   ".to_owned();
        assert!(empty_name.validate().is_err());

        let mut max_name = valid.clone();
        max_name.profiles[0].name = "x".repeat(MAX_PROFILE_NAME_LEN);
        max_name.validate().unwrap();

        let mut over_name = valid.clone();
        over_name.profiles[0].name = "x".repeat(MAX_PROFILE_NAME_LEN + 1);
        assert!(over_name.validate().is_err());

        let mut ctrl_name = valid.clone();
        ctrl_name.profiles[0].name = "ab\nc".to_owned();
        assert!(ctrl_name.validate().is_err());

        let mut trailing_ctrl_name = valid.clone();
        trailing_ctrl_name.profiles[0].name = "FPS\n".to_owned();
        assert!(trailing_ctrl_name.validate().is_err());

        let mut ctrl_match = valid.clone();
        ctrl_match.profiles[0].match_args = vec!["cs2\n".to_owned()];
        assert!(ctrl_match.validate().is_err());

        let mut empty_backup = valid.clone();
        empty_backup.profiles[0].backup = PathBuf::new();
        assert!(empty_backup.validate().is_err());
    }

    #[test]
    fn config_load_at_handles_missing_valid_symlink_dir_and_exact_size_limit() {
        let dir = temp_dir("cfg");
        let missing = dir.join("missing.json");
        assert!(
            ProfileConfig::load_at(&missing)
                .unwrap()
                .profiles
                .is_empty()
        );

        let valid_path = dir.join("profiles.json");
        let json = serde_json::to_string(&sample_config()).unwrap();
        fs::write(&valid_path, &json).unwrap();
        let loaded = ProfileConfig::load_at(&valid_path).unwrap();
        assert_eq!(loaded.profiles.len(), 2);

        // Exact boundary succeeds; +1 byte fails.
        let exact_path = dir.join("exact.json");
        let mut exact_bytes = json.into_bytes();
        exact_bytes.resize(MAX_PROFILES_BYTES, b' ');
        fs::write(&exact_path, &exact_bytes).unwrap();
        assert_eq!(
            ProfileConfig::load_at(&exact_path).unwrap().profiles.len(),
            2
        );

        let big_path = dir.join("big.json");
        exact_bytes.push(b' ');
        fs::write(&big_path, &exact_bytes).unwrap();
        assert!(ProfileConfig::load_at(&big_path).is_err());

        // Non-NotFound IO error (directory) must fail instead of returning default.
        let subdir = dir.join("adir");
        fs::create_dir_all(&subdir).unwrap();
        assert!(ProfileConfig::load_at(&subdir).is_err());

        // O_NOFOLLOW must reject symlinks.
        let link_path = dir.join("profiles.symlink.json");
        std::os::unix::fs::symlink(&valid_path, &link_path).unwrap();
        assert!(ProfileConfig::load_at(&link_path).is_err());

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn parse_status_uids_extracts_real_and_effective_uid() {
        let sample = "Name:\tgame\nUid:\t1000\t1000\t1000\t1000\nGid:\t1000\t1000\t1000\t1000\n";
        assert_eq!(parse_status_uids(sample), Some((1000, 1000)));
        assert_eq!(
            parse_status_uids("Name:\troot\nUid:\t0\t1000\t0\t0\n"),
            Some((0, 1000))
        );
        assert_eq!(parse_status_uids("Name:\tno-uid\n"), None);
    }

    #[test]
    fn cmdline_matcher_handles_proton_wrappers_without_comm_truncation() {
        let cmdline = b"/home/u/.steam/ubuntu12_32/reaper\0SteamLaunch\0AppId=1091500\0--\0/proton\0waitforexitandrun\0/games/Cyberpunk2077.exe\0";
        assert!(match_args_against_cmdline(
            cmdline,
            &["cyberpunk2077.exe".to_owned()]
        ));
        assert!(match_args_against_cmdline(
            cmdline,
            &["appid=1091500".to_owned()]
        ));
        assert!(!match_args_against_cmdline(cmdline, &["cs2".to_owned()]));
        assert!(!match_args_against_cmdline(b"", &["cs2".to_owned()]));
        assert!(!match_args_against_cmdline(cmdline, &[]));
        assert!(!match_args_against_cmdline(cmdline, &["a".to_owned()]));
    }

    #[test]
    fn proc_scan_filters_uid_self_pid_disabled_and_priority_without_leaking_cmdline() {
        let root = temp_dir("proc");
        let euid = current_euid();
        let own_status = format!("Name:\treaper\nUid:\t{euid}\t{euid}\t{euid}\t{euid}\n");
        let foreign_status = format!("Name:\tcs2\nUid:\t{}\t{}\t0\t0\n", euid + 1, euid + 1);

        // Foreign UID must be ignored even if cmdline matches.
        write_proc_fixture(&root, 101, &foreign_status, b"/opt/cs2\0");
        // Self PID must be ignored.
        write_proc_fixture(&root, 202, &own_status, b"/opt/cs2\0");
        // Matching FPS (priority 10).
        write_proc_fixture(&root, 303, &own_status, b"/games/cs2\0-steam\0");
        // Matching RPG (priority 20) via Proton wrapper arg.
        write_proc_fixture(
            &root,
            404,
            &own_status,
            b"/u/reaper\0AppId=1091500\0--secret-token=XYZ\0",
        );
        // Non-numeric entry ignored.
        fs::create_dir_all(root.join("sys")).unwrap();

        let cfg = sample_config();
        let matched = match_profiles_in_proc_at(&root, &cfg, euid, 202)
            .unwrap()
            .unwrap();
        assert_eq!(matched.id, "rpg");
        assert_eq!(matched.matched_pid, 404);
        let serialized = serde_json::to_string(&matched).unwrap();
        assert!(!serialized.contains("secret-token"));
        assert!(!serialized.contains("reaper"));
        assert!(!serialized.contains("AppId="));

        // Directory owner mismatch must skip even if status matches.
        assert!(
            match_profiles_in_proc_at(&root, &cfg, euid + 1, 202)
                .unwrap()
                .is_none()
        );

        // Disabled profile ignored, falls back to FPS.
        let mut disabled = cfg.clone();
        disabled.profiles[1].enabled = false;
        let matched2 = match_profiles_in_proc_at(&root, &disabled, euid, 202)
            .unwrap()
            .unwrap();
        assert_eq!(matched2.id, "fps");
        assert_eq!(matched2.matched_pid, 303);

        let _ = fs::remove_dir_all(&root);
    }

    #[test]
    fn select_best_match_breaks_ties_by_id_then_pid() {
        let a = MatchedProfile {
            id: "alpha".to_owned(),
            name: "A".to_owned(),
            priority: 10,
            matched_pid: 50,
        };
        let b = MatchedProfile {
            id: "beta".to_owned(),
            name: "B".to_owned(),
            priority: 10,
            matched_pid: 10,
        };
        let c = MatchedProfile {
            id: "alpha".to_owned(),
            name: "A".to_owned(),
            priority: 10,
            matched_pid: 20,
        };
        let hi = MatchedProfile {
            id: "zeta".to_owned(),
            name: "Z".to_owned(),
            priority: 99,
            matched_pid: 999,
        };
        assert_eq!(
            select_best_match(vec![b.clone(), a.clone(), c.clone()])
                .unwrap()
                .matched_pid,
            20
        );
        assert_eq!(select_best_match(vec![b, hi, a]).unwrap().id, "zeta");
    }

    #[test]
    fn auto_switch_is_ram_only_no_save_restores_baseline_and_prevents_bleed() {
        let cfg = sample_config();
        let fps_backup =
            single_block_backup("vibrate_param", &[0x00, 0x00, 0x00, 0x00, 0x00, 0x00]);
        let rpg_backup = single_block_backup("light_param", &[0x10, 0x20, 0x02]);
        let mut mock = MockLink::new_default();
        let baseline_vib = mock.vib_bytes();
        let baseline_light = mock.light_bytes();

        let mut state = ProfileSwitchState::default();
        let fps_match = MatchedProfile {
            id: "fps".to_owned(),
            name: "FPS".to_owned(),
            priority: 10,
            matched_pid: 111,
        };
        let rpg_match = MatchedProfile {
            id: "rpg".to_owned(),
            name: "RPG".to_owned(),
            priority: 20,
            matched_pid: 222,
        };

        // 1. None -> FPS: captures baseline and applies FPS RAM-only.
        let act1 = apply_switch_step(
            &cfg,
            &mut state,
            Some(&fps_match),
            |_| Ok(fps_backup.clone()),
            || Ok(&mut mock),
        )
        .unwrap();
        assert_eq!(
            act1,
            SwitchAction::Applied {
                profile_id: "fps".to_owned(),
                profile_name: "FPS".to_owned(),
                changed_blocks: 1,
            }
        );
        assert_eq!(state.active_id(), Some("fps"));
        assert!(state.has_baseline());
        assert_eq!(mock.vib_bytes(), vec![0, 0, 0, 0, 0, 0]);
        assert_eq!(mock.light_bytes(), baseline_light);

        // 2. Steady state FPS -> FPS: never opens link.
        let mut opened = false;
        let act2 = apply_switch_step(
            &cfg,
            &mut state,
            Some(&fps_match),
            |_| unreachable!("backup must not load on steady state"),
            || {
                opened = true;
                Ok(&mut mock)
            },
        )
        .unwrap();
        assert_eq!(act2, SwitchAction::Unchanged);
        assert!(!opened);

        // 3. FPS -> RPG: reverts FPS vibrate block to baseline while applying RPG light block.
        let act3 = apply_switch_step(
            &cfg,
            &mut state,
            Some(&rpg_match),
            |_| Ok(rpg_backup.clone()),
            || Ok(&mut mock),
        )
        .unwrap();
        assert_eq!(
            act3,
            SwitchAction::Applied {
                profile_id: "rpg".to_owned(),
                profile_name: "RPG".to_owned(),
                changed_blocks: 2,
            }
        );
        assert_eq!(mock.vib_bytes(), baseline_vib);
        assert_eq!(mock.light_bytes(), vec![0x10, 0x20, 0x02]);

        // 4. RPG -> None: restores full baseline RAM-only and clears state.
        let act4 = apply_switch_step(
            &cfg,
            &mut state,
            None,
            |_| unreachable!("backup must not load on restore"),
            || Ok(&mut mock),
        )
        .unwrap();
        assert_eq!(act4, SwitchAction::RestoredBaseline { changed_blocks: 1 });
        assert_eq!(state.active_id(), None);
        assert!(!state.has_baseline());
        assert_eq!(mock.vib_bytes(), baseline_vib);
        assert_eq!(mock.light_bytes(), baseline_light);

        // HARD P5 INVARIANT: ZERO SaveConfigPage (0x08/0x03) emitted across all switches.
        assert_eq!(mock.saves, 0);
        assert!(
            mock.writes
                .iter()
                .all(|(op, _)| *op != AllowedOpcode::SaveConfigPage)
        );
    }

    #[test]
    fn device_busy_yields_tick_without_mutating_state() {
        let cfg = sample_config();
        let fps_backup =
            single_block_backup("vibrate_param", &[0x00, 0x00, 0x00, 0x00, 0x00, 0x00]);
        let fps_match = MatchedProfile {
            id: "fps".to_owned(),
            name: "FPS".to_owned(),
            priority: 10,
            matched_pid: 111,
        };
        let mut state = ProfileSwitchState::default();
        let act = apply_switch_step::<MockLink, _, _>(
            &cfg,
            &mut state,
            Some(&fps_match),
            |_| Ok(fps_backup),
            || Err(CoreError::DeviceBusy { waited_ms: 0 }),
        )
        .unwrap();
        assert_eq!(
            act,
            SwitchAction::SkippedBusy {
                target_profile_id: Some("fps".to_owned()),
                waited_ms: 0,
            }
        );
        assert_eq!(state.active_id(), None);
        assert!(!state.has_baseline());
    }

    #[test]
    fn apply_switch_step_rejects_bad_backup_format_or_device_type_before_open() {
        let cfg = sample_config();
        let fps_match = MatchedProfile {
            id: "fps".to_owned(),
            name: "FPS".to_owned(),
            priority: 10,
            matched_pid: 111,
        };
        let mut state = ProfileSwitchState::default();

        let mut bad_fmt = single_block_backup("vibrate_param", &[0; 6]);
        bad_fmt.format = "wrong/1".to_owned();
        assert!(
            apply_switch_step::<MockLink, _, _>(
                &cfg,
                &mut state,
                Some(&fps_match),
                |_| Ok(bad_fmt),
                || unreachable!("open_link must not run on bad format"),
            )
            .is_err()
        );

        let mut bad_dev = single_block_backup("vibrate_param", &[0; 6]);
        bad_dev.device_type = SUPER_NOVA_DEVICE_TYPE.wrapping_add(1);
        assert!(
            apply_switch_step::<MockLink, _, _>(
                &cfg,
                &mut state,
                Some(&fps_match),
                |_| Ok(bad_dev),
                || unreachable!("open_link must not run on bad device_type"),
            )
            .is_err()
        );
    }

    #[test]
    fn device_busy_on_restore_preserves_baseline_for_retry() {
        let cfg = sample_config();
        let fps_backup =
            single_block_backup("vibrate_param", &[0x00, 0x00, 0x00, 0x00, 0x00, 0x00]);
        let fps_match = MatchedProfile {
            id: "fps".to_owned(),
            name: "FPS".to_owned(),
            priority: 10,
            matched_pid: 111,
        };
        let mut mock = MockLink::new_default();
        let mut state = ProfileSwitchState::default();
        let _ = apply_switch_step(
            &cfg,
            &mut state,
            Some(&fps_match),
            |_| Ok(fps_backup),
            || Ok(&mut mock),
        )
        .unwrap();

        let act = apply_switch_step::<MockLink, _, _>(
            &cfg,
            &mut state,
            None,
            |_| unreachable!(),
            || Err(CoreError::DeviceBusy { waited_ms: 0 }),
        )
        .unwrap();
        assert_eq!(
            act,
            SwitchAction::SkippedBusy {
                target_profile_id: None,
                waited_ms: 0,
            }
        );
        assert_eq!(state.active_id(), Some("fps"));
        assert!(state.has_baseline());
    }

    #[test]
    fn sleep_interruptible_exits_immediately_when_flagged_and_waits_otherwise() {
        let flagged = AtomicBool::new(true);
        let t0 = Instant::now();
        sleep_interruptible(Duration::from_secs(5), &flagged);
        assert!(t0.elapsed() < Duration::from_millis(50));

        let running = AtomicBool::new(false);
        let t1 = Instant::now();
        sleep_interruptible(Duration::from_millis(30), &running);
        assert!(t1.elapsed() >= Duration::from_millis(20));
    }

    // Allow `&mut MockLink` to satisfy `L: Link` in unit tests without duplicating the mock.
    impl Link for &mut MockLink {
        fn connection_kind(&self) -> ConnectionKind {
            (**self).connection_kind()
        }

        fn request(&mut self, opcode: AllowedOpcode, payload: &[u8]) -> Result<Vec<u8>, CoreError> {
            (**self).request(opcode, payload)
        }

        fn read_raw_report(
            &mut self,
            timeout: Duration,
        ) -> Result<Option<[u8; IN_REPORT_LEN]>, CoreError> {
            (**self).read_raw_report(timeout)
        }
    }
}
