//! Self-update checking and verified atomic binary installation for `supernova-ctl`.
//!
//! Safety guarantees:
//! - User profiles (`$XDG_CONFIG_HOME/supernova-ctl/fleet.json`) and controller backups
//!   (`$XDG_STATE_HOME/supernova-ctl/backups/`) are NEVER modified or deleted.
//! - Zero new crate dependencies: reuses `serde`/`serde_json` and allowlisted `exec.rs` tools.
//! - Strict HTTPS allowlists for GitHub API, release pages, download redirects, and git origins.
//! - Standalone upgrades verify `SHA256SUMS`, tar entry types/paths, ZERO-GL `ldd`, and `--version`
//!   before performing same-filesystem atomic `rename()` with automatic rollback on failure.
//! - System package installs (`/usr/bin`, etc.) are never overwritten (user gets upgrade guidance).

use crate::exec::{ExecOpts, run_allowed, run_allowed_strs, run_verified_binary_smoke};
use serde::{Deserialize, Serialize};
use std::cmp::Ordering;
use std::collections::BTreeSet;
use std::ffi::OsStr;
use std::fmt;
use std::fs::{self, DirBuilder, File, OpenOptions};
use std::io::{self, ErrorKind, Read, Write};
use std::os::unix::fs::{DirBuilderExt, OpenOptionsExt, PermissionsExt};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering as AtomicOrdering};
use std::time::{SystemTime, UNIX_EPOCH};

pub const GITHUB_REPO: &str = "Gbur79/supernova-ctl";
pub const RELEASE_API_URL: &str =
    "https://api.github.com/repos/Gbur79/supernova-ctl/releases/latest";
pub const RELEASE_PAGE_URL: &str = "https://github.com/Gbur79/supernova-ctl/releases/latest";
pub const UPDATE_CHECK_FORMAT: &str = "supernova-update-check/1";
pub const UPDATE_INSTALL_FORMAT: &str = "supernova-update-install/1";
pub const RELEASE_ASSET_ARCH: &str = "x86_64-linux";
pub const CHECKSUMS_ASSET_NAME: &str = "SHA256SUMS";
pub const MANAGED_BINARIES: [&str; 3] = ["supernova-ctl", "supernova-gui", "supernova-tray"];

pub const MAX_RELEASE_JSON_BYTES: usize = 65_536;
pub const MAX_ASSET_BYTES: u64 = 64 * 1024 * 1024; // 64 MiB hard cap
pub const MAX_CHECKSUMS_BYTES: usize = 16_384;
pub const RELEASE_FETCH_TIMEOUT_SECS: u64 = 8;
pub const ASSET_DOWNLOAD_TIMEOUT_SECS: u64 = 90;
pub const RELEASE_CACHE_TTL_SECS: u64 = 21_600; // 6 hours
pub const GIT_LOCAL_TIMEOUT_SECS: u64 = 30;
pub const GIT_UPDATE_TIMEOUT_SECS: u64 = 120;
pub const CARGO_BUILD_TIMEOUT_SECS: u64 = 600;
pub const TOOL_TIMEOUT_SECS: u64 = 30;

const HTTP_MARKER: &str = "\n\x1eHTTP:";
const SHA256_HEX_LEN: usize = 64;
const MAX_ERR_DETAIL_CHARS: usize = 160;
const GL_FORBIDDEN_LIBS: [&str; 7] = [
    "libGL.so",
    "libGLX.so",
    "libEGL.so",
    "libvulkan.so",
    "libgbm.so",
    "libOpenGL.so",
    "libdrm.so",
];

static TMP_SEQ: AtomicU64 = AtomicU64::new(0);

fn sanitize_inline(raw: &str, max_chars: usize) -> String {
    let mut out = String::new();
    let mut count = 0usize;
    let mut truncated = false;
    for ch in raw.chars() {
        let mapped = if ch.is_control() { ' ' } else { ch };
        if count < max_chars {
            out.push(mapped);
            count += 1;
        } else {
            truncated = true;
            break;
        }
    }
    let trimmed = out.trim();
    if truncated {
        format!("{trimmed}...")
    } else {
        trimmed.to_owned()
    }
}

/// Typed error surface for release checking and installation.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum UpdateError {
    Disabled,
    InvalidUrl(String),
    Offline(String),
    Timeout(String),
    RateLimited(u16),
    HttpStatus(u16),
    PayloadTooLarge { max_bytes: usize },
    InvalidPayload(String),
    SkippedPrerelease,
    MissingAsset(String),
    ChecksumFailed(String),
    UnsafeArchive(String),
    ZeroGlViolation(String),
    SmokeCheckFailed(String),
    SystemManaged { install_dir: String },
    DirtyWorkspace(String),
    UnsupportedOrigin(String),
    ToolFailed(String),
    Io(String),
}

impl fmt::Display for UpdateError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Disabled => write!(f, "update checks are disabled"),
            Self::InvalidUrl(m) => write!(f, "invalid URL ({m})"),
            Self::Offline(m) => write!(f, "offline / unreachable ({m})"),
            Self::Timeout(m) => write!(f, "request timed out ({m})"),
            Self::RateLimited(code) => write!(f, "GitHub API rate limit (HTTP {code})"),
            Self::HttpStatus(code) => write!(f, "HTTP error {code}"),
            Self::PayloadTooLarge { max_bytes } => {
                write!(f, "payload exceeded {max_bytes} bytes")
            }
            Self::InvalidPayload(m) => write!(f, "invalid release payload ({m})"),
            Self::SkippedPrerelease => write!(f, "ignoring draft/prerelease entry"),
            Self::MissingAsset(m) => write!(f, "release asset missing ({m})"),
            Self::ChecksumFailed(m) => write!(f, "SHA-256 verification failed ({m})"),
            Self::UnsafeArchive(m) => write!(f, "unsafe release archive ({m})"),
            Self::ZeroGlViolation(m) => write!(f, "ZERO-GL violation ({m})"),
            Self::SmokeCheckFailed(m) => write!(f, "binary smoke check failed ({m})"),
            Self::SystemManaged { install_dir } => write!(
                f,
                "installed under system directory '{install_dir}'; upgrade via your package manager (e.g. pacman/AUR)"
            ),
            Self::DirtyWorkspace(m) => write!(f, "git workspace is not clean ({m})"),
            Self::UnsupportedOrigin(m) => write!(f, "unsupported install origin ({m})"),
            Self::ToolFailed(m) => write!(f, "tool failed ({m})"),
            Self::Io(m) => write!(f, "I/O error ({m})"),
        }
    }
}

impl std::error::Error for UpdateError {}

impl UpdateError {
    #[must_use]
    pub fn short_label(&self) -> String {
        match self {
            Self::Disabled => "update checks disabled".to_owned(),
            Self::InvalidUrl(_) => "invalid release URL".to_owned(),
            Self::Offline(_) => "offline / unreachable".to_owned(),
            Self::Timeout(_) => "request timed out".to_owned(),
            Self::RateLimited(code) => format!("GitHub rate limit (HTTP {code})"),
            Self::HttpStatus(code) => format!("GitHub HTTP {code}"),
            Self::PayloadTooLarge { max_bytes } => format!("payload > {max_bytes} bytes"),
            Self::InvalidPayload(_) => "invalid release payload".to_owned(),
            Self::SkippedPrerelease => "draft/prerelease skipped".to_owned(),
            Self::MissingAsset(_) => "prebuilt binary asset not published".to_owned(),
            Self::ChecksumFailed(_) => "SHA-256 verification failed".to_owned(),
            Self::UnsafeArchive(_) => "unsafe release archive".to_owned(),
            Self::ZeroGlViolation(_) => "ZERO-GL check failed".to_owned(),
            Self::SmokeCheckFailed(_) => "binary version check failed".to_owned(),
            Self::SystemManaged { .. } => "managed by system package manager".to_owned(),
            Self::DirtyWorkspace(_) => "git workspace has local edits".to_owned(),
            Self::UnsupportedOrigin(_) => "unsupported install origin".to_owned(),
            Self::ToolFailed(_) => "update tool failed".to_owned(),
            Self::Io(_) => "filesystem I/O error".to_owned(),
        }
    }
}

/// SemVer 2.0.0 pre-release identifier.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PreReleaseId {
    Numeric(u64),
    Alpha(String),
}

impl Ord for PreReleaseId {
    fn cmp(&self, other: &Self) -> Ordering {
        match (self, other) {
            (Self::Numeric(a), Self::Numeric(b)) => a.cmp(b),
            (Self::Numeric(_), Self::Alpha(_)) => Ordering::Less,
            (Self::Alpha(_), Self::Numeric(_)) => Ordering::Greater,
            (Self::Alpha(a), Self::Alpha(b)) => a.cmp(b),
        }
    }
}

impl PartialOrd for PreReleaseId {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

/// Parsed strict SemVer 2.0.0 version.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SemVer {
    pub major: u64,
    pub minor: u64,
    pub patch: u64,
    pub pre: Vec<PreReleaseId>,
}

impl Ord for SemVer {
    fn cmp(&self, other: &Self) -> Ordering {
        let core =
            (self.major, self.minor, self.patch).cmp(&(other.major, other.minor, other.patch));
        if core != Ordering::Equal {
            return core;
        }
        match (self.pre.is_empty(), other.pre.is_empty()) {
            (true, true) => Ordering::Equal,
            (true, false) => Ordering::Greater,
            (false, true) => Ordering::Less,
            (false, false) => self.pre.cmp(&other.pre),
        }
    }
}

impl PartialOrd for SemVer {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

fn parse_numeric_part(s: &str) -> Option<u64> {
    if s.is_empty() || !s.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    if s.len() > 1 && s.starts_with('0') {
        return None;
    }
    s.parse::<u64>().ok()
}

/// Parses a strict SemVer 2.0.0 string (optional leading `v`/`V`, optional `-pre`, optional `+build`).
#[must_use]
pub fn parse_semver(raw: &str) -> Option<SemVer> {
    let trimmed = raw.trim();
    let stripped = trimmed
        .strip_prefix('v')
        .or_else(|| trimmed.strip_prefix('V'))
        .unwrap_or(trimmed);
    if !stripped.is_ascii() {
        return None;
    }
    let without_build = match stripped.split_once('+') {
        Some((before, build)) => {
            if build.is_empty()
                || !build
                    .bytes()
                    .all(|b| b.is_ascii_alphanumeric() || b == b'-' || b == b'.')
            {
                return None;
            }
            before
        }
        None => stripped,
    };
    let (core, pre_str) = match without_build.split_once('-') {
        Some((c, p)) => (c, Some(p)),
        None => (without_build, None),
    };
    let mut parts = core.split('.');
    let major = parse_numeric_part(parts.next()?)?;
    let minor = parse_numeric_part(parts.next()?)?;
    let patch = parse_numeric_part(parts.next()?)?;
    if parts.next().is_some() {
        return None;
    }
    let pre = match pre_str {
        None => Vec::new(),
        Some("") => return None,
        Some(p) => {
            let mut ids = Vec::new();
            for item in p.split('.') {
                if item.is_empty() || !item.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'-')
                {
                    return None;
                }
                if item.bytes().all(|b| b.is_ascii_digit()) {
                    ids.push(PreReleaseId::Numeric(parse_numeric_part(item)?));
                } else {
                    ids.push(PreReleaseId::Alpha(item.to_owned()));
                }
            }
            ids
        }
    };
    Some(SemVer {
        major,
        minor,
        patch,
        pre,
    })
}

/// Strips any leading `v`/`V` from a trimmed version string.
#[must_use]
pub fn normalize_version_str(raw: &str) -> String {
    let trimmed = raw.trim();
    trimmed
        .strip_prefix('v')
        .or_else(|| trimmed.strip_prefix('V'))
        .unwrap_or(trimmed)
        .to_owned()
}

/// Returns `true` only when both strings parse as valid SemVer and `upstream > current`.
#[must_use]
pub fn is_newer_version(current: &str, upstream: &str) -> bool {
    match (parse_semver(current), parse_semver(upstream)) {
        (Some(cur), Some(ups)) => ups > cur,
        _ => false,
    }
}

/// Canonical tarball name expected on GitHub Releases for `x86_64-linux`.
#[must_use]
pub fn expected_release_asset_name(version: &str) -> String {
    let clean = normalize_version_str(version);
    format!("supernova-ctl-v{clean}-{RELEASE_ASSET_ARCH}.tar.gz")
}

#[must_use]
pub fn is_allowed_api_url(url: &str) -> bool {
    url == RELEASE_API_URL
}

fn has_safe_path_segments(rest: &str) -> bool {
    !rest.is_empty()
        && rest.split('/').all(|seg| {
            !seg.is_empty()
                && seg != "."
                && seg != ".."
                && seg
                    .bytes()
                    .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'.' | b'-' | b'_' | b'+'))
        })
}

/// Validates an HTTPS release page URL strictly under `Gbur79/supernova-ctl/releases/`.
#[must_use]
pub fn is_allowed_release_url(url: &str) -> bool {
    let prefix = format!("https://github.com/{GITHUB_REPO}/releases/");
    url.strip_prefix(&prefix)
        .is_some_and(has_safe_path_segments)
}

/// Validates an HTTPS release asset download URL strictly under `Gbur79/supernova-ctl/releases/download/`.
#[must_use]
pub fn is_allowed_asset_url(url: &str) -> bool {
    let prefix = format!("https://github.com/{GITHUB_REPO}/releases/download/");
    url.strip_prefix(&prefix)
        .is_some_and(has_safe_path_segments)
}

/// Validates an HTTPS redirect target host returned by GitHub Releases.
#[must_use]
pub fn is_allowed_redirect_url(url: &str) -> bool {
    if !url.is_ascii()
        || url
            .bytes()
            .any(|b| b.is_ascii_control() || b.is_ascii_whitespace() || b == b'\\')
    {
        return false;
    }
    let Some(rest) = url.strip_prefix("https://") else {
        return false;
    };
    let host = rest.split(['/', '?', '#']).next().unwrap_or("");
    matches!(
        host,
        "github.com" | "release-assets.githubusercontent.com" | "objects.githubusercontent.com"
    )
}

/// Validates a git `origin` URL strictly targeting `Gbur79/supernova-ctl`.
#[must_use]
pub fn is_allowed_git_origin(origin_url: &str) -> bool {
    let u = origin_url.trim();
    let https_base = format!("https://github.com/{GITHUB_REPO}");
    let ssh_scp = format!("git@github.com:{GITHUB_REPO}");
    let ssh_url = format!("ssh://git@github.com/{GITHUB_REPO}");
    [https_base, ssh_scp, ssh_url]
        .iter()
        .any(|base| u == base.as_str() || u == format!("{base}.git"))
}

/// Detected installation origin driving safe update execution strategy.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum InstallOrigin {
    /// Installed under a user-writable directory (e.g. `~/.local/bin`).
    StandaloneUser,
    /// Running from a git checkout with allowlisted `origin` matching `GITHUB_REPO`.
    GitWorkspace,
    /// Installed under a system directory (`/usr/bin`, `/usr/local/bin`, `/bin`, `/sbin`).
    SystemPackage,
    /// Local git checkout without allowlisted `origin`.
    #[default]
    Local,
}

impl InstallOrigin {
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::StandaloneUser => "standalone_user",
            Self::GitWorkspace => "git_workspace",
            Self::SystemPackage => "system_package",
            Self::Local => "local",
        }
    }

    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::StandaloneUser => "Standalone user install",
            Self::GitWorkspace => "Git source workspace",
            Self::SystemPackage => "System package (pacman/AUR)",
            Self::Local => "Local repo build",
        }
    }
}

fn is_system_bin_dir(dir: &Path) -> bool {
    matches!(
        dir.to_str(),
        Some("/usr/bin" | "/usr/local/bin" | "/bin" | "/sbin" | "/usr/sbin")
    )
}

#[must_use]
pub fn find_workspace_repo_root(start: &Path) -> Option<PathBuf> {
    let mut cur = if start.is_file() {
        start.parent()?.to_path_buf()
    } else {
        start.to_path_buf()
    };
    loop {
        if cur.join(".git").exists() && cur.join("Cargo.toml").is_file() {
            return Some(cur);
        }
        if !cur.pop() {
            return None;
        }
    }
}

#[must_use]
pub fn detect_install_origin_from_parts(
    exe_dir: Option<&Path>,
    has_git_workspace: bool,
    origin_url: Option<&str>,
) -> InstallOrigin {
    if exe_dir.is_some_and(is_system_bin_dir) {
        return InstallOrigin::SystemPackage;
    }
    if has_git_workspace {
        return match origin_url {
            Some(url) if is_allowed_git_origin(url) => InstallOrigin::GitWorkspace,
            _ => InstallOrigin::Local,
        };
    }
    InstallOrigin::StandaloneUser
}

fn read_git_origin_url(repo_root: &Path) -> Option<String> {
    let out = run_allowed(
        "git",
        &[
            OsStr::new("-C"),
            repo_root.as_os_str(),
            OsStr::new("config"),
            OsStr::new("--get"),
            OsStr::new("remote.origin.url"),
        ],
        None,
        ExecOpts::new(GIT_LOCAL_TIMEOUT_SECS, 4096, 4096),
    )
    .ok()?;
    if !out.status.success() {
        return None;
    }
    let url = String::from_utf8_lossy(&out.stdout).trim().to_owned();
    if url.is_empty() { None } else { Some(url) }
}

/// Detects installation origin and optional workspace root from the executable path.
#[must_use]
pub fn detect_install_origin_at(exe_override: Option<&Path>) -> (InstallOrigin, Option<PathBuf>) {
    let exe_dir = exe_override.and_then(Path::parent);
    if exe_dir.is_some_and(is_system_bin_dir) {
        return (InstallOrigin::SystemPackage, None);
    }
    match exe_override.and_then(find_workspace_repo_root) {
        Some(repo_root) => {
            let origin_url = read_git_origin_url(&repo_root);
            let origin = detect_install_origin_from_parts(exe_dir, true, origin_url.as_deref());
            (origin, Some(repo_root))
        }
        None => (InstallOrigin::StandaloneUser, None),
    }
}

/// Detects installation origin for the running process.
#[must_use]
pub fn detect_install_origin() -> (InstallOrigin, Option<PathBuf>) {
    let exe = std::env::current_exe().ok();
    detect_install_origin_at(exe.as_deref())
}

/// Resolves `$XDG_STATE_HOME/supernova-ctl` (fallback `$HOME/.local/state/supernova-ctl`).
#[must_use]
pub fn resolve_state_dir_from(xdg_state_home: Option<&OsStr>, home: Option<&OsStr>) -> PathBuf {
    if let Some(xdg) = xdg_state_home.filter(|v| Path::new(v).is_absolute()) {
        return PathBuf::from(xdg).join("supernova-ctl");
    }
    if let Some(h) = home.filter(|v| !v.is_empty() && Path::new(v).is_absolute()) {
        return PathBuf::from(h)
            .join(".local")
            .join("state")
            .join("supernova-ctl");
    }
    PathBuf::from(".").join("supernova-state")
}

#[must_use]
pub fn default_state_dir() -> PathBuf {
    resolve_state_dir_from(
        std::env::var_os("XDG_STATE_HOME").as_deref(),
        std::env::var_os("HOME").as_deref(),
    )
}

#[must_use]
pub fn default_cache_path() -> PathBuf {
    default_state_dir().join("update-cache.json")
}

#[must_use]
pub fn default_prefs_path() -> PathBuf {
    default_state_dir().join("update-prefs.json")
}

/// Returns `true` when `SUPERNOVA_NO_UPDATE_CHECK` opts out (`1`, `true`, `yes`).
#[must_use]
pub fn is_update_disabled_value(val: Option<&str>) -> bool {
    matches!(
        val.map(|s| s.trim().to_ascii_lowercase()).as_deref(),
        Some("1" | "true" | "yes")
    )
}

#[must_use]
pub fn is_update_disabled_by_env() -> bool {
    is_update_disabled_value(std::env::var("SUPERNOVA_NO_UPDATE_CHECK").ok().as_deref())
}

fn ensure_private_dir(dir: &Path) -> io::Result<()> {
    let mut builder = DirBuilder::new();
    builder.recursive(true).mode(0o700);
    builder.create(dir)
}

fn read_regular_nofollow_bounded(path: &Path, max_bytes: usize) -> io::Result<Vec<u8>> {
    let meta = fs::symlink_metadata(path)?;
    if !meta.file_type().is_file() {
        return Err(io::Error::new(
            ErrorKind::InvalidInput,
            "refusing to read non-regular file or symlink",
        ));
    }
    let file = OpenOptions::new()
        .read(true)
        .custom_flags(libc::O_NOFOLLOW | libc::O_CLOEXEC)
        .open(path)?;
    let fmeta = file.metadata()?;
    if !fmeta.file_type().is_file() {
        return Err(io::Error::new(
            ErrorKind::InvalidInput,
            "opened handle is not a regular file",
        ));
    }
    let cap = u64::try_from(max_bytes).unwrap_or(u64::MAX);
    let mut buf = Vec::new();
    file.take(cap.saturating_add(1)).read_to_end(&mut buf)?;
    if buf.len() > max_bytes {
        return Err(io::Error::new(
            ErrorKind::InvalidData,
            "file exceeded maximum allowed size",
        ));
    }
    Ok(buf)
}

fn write_atomic_nofollow_mode(path: &Path, data: &[u8], mode: u32) -> io::Result<()> {
    let parent = path
        .parent()
        .ok_or_else(|| io::Error::new(ErrorKind::InvalidInput, "path has no parent dir"))?;
    let seq = TMP_SEQ.fetch_add(1, AtomicOrdering::Relaxed);
    let pid = std::process::id();
    let stem = path
        .file_name()
        .and_then(OsStr::to_str)
        .unwrap_or("supernova");
    let tmp_path = parent.join(format!(".{stem}.{pid}.{seq}.tmp"));

    let mut file = OpenOptions::new()
        .write(true)
        .create_new(true)
        .mode(mode)
        .custom_flags(libc::O_NOFOLLOW | libc::O_CLOEXEC)
        .open(&tmp_path)?;
    let write_res = (|| -> io::Result<()> {
        file.write_all(data)?;
        file.set_permissions(fs::Permissions::from_mode(mode))?;
        file.sync_all()?;
        Ok(())
    })();
    drop(file);
    if let Err(err) = write_res {
        let _ = fs::remove_file(&tmp_path);
        return Err(err);
    }
    if let Err(err) = fs::rename(&tmp_path, path) {
        let _ = fs::remove_file(&tmp_path);
        return Err(err);
    }
    Ok(())
}

/// Persisted user preference for background update checks.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct UpdatePrefs {
    pub auto_check: bool,
}

impl Default for UpdatePrefs {
    fn default() -> Self {
        Self { auto_check: true }
    }
}

/// Loads update preferences (defaults to `auto_check: true` if absent).
#[must_use]
pub fn read_update_prefs_at(path: &Path) -> UpdatePrefs {
    let Ok(bytes) = read_regular_nofollow_bounded(path, 4096) else {
        return UpdatePrefs::default();
    };
    serde_json::from_slice(&bytes).unwrap_or_default()
}

pub fn write_update_prefs_at(path: &Path, prefs: &UpdatePrefs) -> Result<(), UpdateError> {
    if let Some(parent) = path.parent() {
        ensure_private_dir(parent).map_err(|e| UpdateError::Io(e.to_string()))?;
    }
    let data = serde_json::to_vec_pretty(prefs).map_err(|e| UpdateError::Io(e.to_string()))?;
    write_atomic_nofollow_mode(path, &data, 0o600).map_err(|e| UpdateError::Io(e.to_string()))
}

/// Parsed release metadata extracted from GitHub Releases API JSON.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct GitHubRelease {
    pub tag_name: String,
    pub version: String,
    pub html_url: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tarball_name: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tarball_url: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub checksums_url: Option<String>,
}

impl GitHubRelease {
    #[must_use]
    pub fn has_verified_assets(&self) -> bool {
        self.tarball_name.is_some() && self.tarball_url.is_some() && self.checksums_url.is_some()
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct CachedReleaseInfo {
    pub checked_at_epoch_secs: u64,
    pub release: GitHubRelease,
}

#[must_use]
pub fn now_epoch_secs() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_secs()
}

#[must_use]
pub fn is_cache_fresh(checked_at: u64, now: u64, ttl_secs: u64) -> bool {
    now >= checked_at && now.saturating_sub(checked_at) < ttl_secs
}

pub fn read_cached_release_at(path: &Path) -> Result<Option<CachedReleaseInfo>, String> {
    match read_regular_nofollow_bounded(path, MAX_RELEASE_JSON_BYTES) {
        Ok(bytes) => {
            let info: CachedReleaseInfo =
                serde_json::from_slice(&bytes).map_err(|e| e.to_string())?;
            let expected_tar = expected_release_asset_name(&info.release.version);
            if parse_semver(&info.release.version).is_none()
                || !is_allowed_release_url(&info.release.html_url)
                || !info
                    .release
                    .tarball_name
                    .as_deref()
                    .is_none_or(|name| name == expected_tar)
                || !info
                    .release
                    .tarball_url
                    .as_deref()
                    .is_none_or(is_allowed_asset_url)
                || !info
                    .release
                    .checksums_url
                    .as_deref()
                    .is_none_or(is_allowed_asset_url)
            {
                return Err("cached release entry failed validation".to_owned());
            }
            Ok(Some(info))
        }
        Err(e) if e.kind() == ErrorKind::NotFound => Ok(None),
        Err(e) => Err(e.to_string()),
    }
}

pub fn write_cached_release_at(path: &Path, info: &CachedReleaseInfo) -> io::Result<()> {
    if let Some(parent) = path.parent() {
        ensure_private_dir(parent)?;
    }
    let data = serde_json::to_vec_pretty(info)
        .map_err(|e| io::Error::new(ErrorKind::InvalidData, e.to_string()))?;
    write_atomic_nofollow_mode(path, &data, 0o600)
}

#[derive(Deserialize)]
struct RawReleaseAsset {
    name: String,
    browser_download_url: String,
}

#[derive(Deserialize)]
struct RawReleaseJson {
    tag_name: String,
    html_url: String,
    #[serde(default)]
    draft: bool,
    #[serde(default)]
    prerelease: bool,
    #[serde(default)]
    assets: Vec<RawReleaseAsset>,
}

/// Parses and validates a GitHub Releases `/latest` JSON payload.
pub fn parse_release_json(body: &[u8]) -> Result<GitHubRelease, UpdateError> {
    if body.len() > MAX_RELEASE_JSON_BYTES {
        return Err(UpdateError::PayloadTooLarge {
            max_bytes: MAX_RELEASE_JSON_BYTES,
        });
    }
    let raw: RawReleaseJson = serde_json::from_slice(body).map_err(|e| {
        UpdateError::InvalidPayload(sanitize_inline(&e.to_string(), MAX_ERR_DETAIL_CHARS))
    })?;
    if raw.draft || raw.prerelease {
        return Err(UpdateError::SkippedPrerelease);
    }
    let version = normalize_version_str(&raw.tag_name);
    if parse_semver(&version).is_none() {
        return Err(UpdateError::InvalidPayload(format!(
            "tag '{}' is not valid SemVer",
            sanitize_inline(&raw.tag_name, 48)
        )));
    }
    if !is_allowed_release_url(&raw.html_url) {
        return Err(UpdateError::InvalidUrl(format!(
            "rejected release URL '{}'",
            sanitize_inline(&raw.html_url, 80)
        )));
    }

    let wanted_tarball = expected_release_asset_name(&version);
    let mut tarball_name = None;
    let mut tarball_url = None;
    let mut checksums_url = None;
    for asset in raw.assets {
        if asset.name == wanted_tarball && is_allowed_asset_url(&asset.browser_download_url) {
            tarball_name = Some(asset.name);
            tarball_url = Some(asset.browser_download_url);
        } else if asset.name == CHECKSUMS_ASSET_NAME
            && is_allowed_asset_url(&asset.browser_download_url)
        {
            checksums_url = Some(asset.browser_download_url);
        }
    }

    Ok(GitHubRelease {
        tag_name: raw.tag_name,
        version,
        html_url: raw.html_url,
        tarball_name,
        tarball_url,
        checksums_url,
    })
}

/// Parses `curl -w "\n\x1eHTTP:%{http_code}\n"` stdout into a validated `GitHubRelease`.
pub fn parse_curl_release_response(raw: &[u8]) -> Result<GitHubRelease, UpdateError> {
    let text = std::str::from_utf8(raw)
        .map_err(|_| UpdateError::InvalidPayload("non-UTF-8 response".to_owned()))?;
    let (body, code_part) = text
        .rsplit_once(HTTP_MARKER)
        .ok_or_else(|| UpdateError::InvalidPayload("missing HTTP status sentinel".to_owned()))?;
    let code: u16 = code_part
        .trim()
        .parse()
        .map_err(|_| UpdateError::InvalidPayload("invalid HTTP status code".to_owned()))?;
    if code == 403 || code == 429 {
        return Err(UpdateError::RateLimited(code));
    }
    if !(200..300).contains(&code) {
        return Err(UpdateError::HttpStatus(code));
    }
    parse_release_json(body.as_bytes())
}

/// Fetches latest release metadata from the allowlisted GitHub API URL via `curl`.
pub fn fetch_release_json(timeout_secs: u64) -> Result<GitHubRelease, UpdateError> {
    if !is_allowed_api_url(RELEASE_API_URL) {
        return Err(UpdateError::InvalidUrl(RELEASE_API_URL.to_owned()));
    }
    let max_time = timeout_secs.to_string();
    let max_size = MAX_RELEASE_JSON_BYTES.to_string();
    let write_fmt = format!("{HTTP_MARKER}%{{http_code}}\n");
    let out = run_allowed_strs(
        "curl",
        &[
            "-sS",
            "--fail-with-body",
            "--proto",
            "=https",
            "--tlsv1.2",
            "--max-time",
            &max_time,
            "--max-filesize",
            &max_size,
            "-H",
            "Accept: application/vnd.github+json",
            "-H",
            "User-Agent: supernova-ctl-updater",
            "-w",
            &write_fmt,
            RELEASE_API_URL,
        ],
        None,
        ExecOpts::new(
            timeout_secs.saturating_add(4),
            MAX_RELEASE_JSON_BYTES + 256,
            8192,
        ),
    )
    .map_err(|e| match e {
        crate::exec::ExecError::Timeout { secs, .. } => {
            UpdateError::Timeout(format!("curl exceeded {secs}s"))
        }
        other => UpdateError::ToolFailed(other.to_string()),
    })?;

    if !out.status.success() {
        if let Err(err @ (UpdateError::RateLimited(_) | UpdateError::HttpStatus(_))) =
            parse_curl_release_response(&out.stdout)
        {
            return Err(err);
        }
        let detail = sanitize_inline(&String::from_utf8_lossy(&out.stderr), MAX_ERR_DETAIL_CHARS);
        return Err(UpdateError::Offline(detail));
    }
    if out.stdout_truncated {
        return Err(UpdateError::PayloadTooLarge {
            max_bytes: MAX_RELEASE_JSON_BYTES,
        });
    }
    parse_curl_release_response(&out.stdout)
}

/// Stable JSON report shared by CLI (`supernova-ctl update check --json`), GUI, and tray.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct UpdateCheckReport {
    pub format: String,
    pub repo: String,
    pub current_version: String,
    pub origin: InstallOrigin,
    pub auto_check_enabled: bool,
    pub disabled_by_env: bool,
    pub update_available: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub latest_version: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub release_url: Option<String>,
    pub asset_ready: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub asset_name: Option<String>,
    pub from_cache: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub checked_at_epoch_secs: Option<u64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub status_note: Option<String>,
    pub preserved_paths: Vec<String>,
}

/// Stable JSON report returned by `supernova-ctl update install`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct UpdateInstallReport {
    pub format: String,
    pub current_version: String,
    pub target_version: String,
    pub origin: InstallOrigin,
    pub dry_run: bool,
    pub installed: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub install_dir: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rollback_dir: Option<String>,
    pub message: String,
    pub preserved_paths: Vec<String>,
}

#[must_use]
pub fn default_preserved_paths_summary() -> Vec<String> {
    vec![
        "$XDG_CONFIG_HOME/supernova-ctl/fleet.json".to_owned(),
        "$XDG_STATE_HOME/supernova-ctl/backups/".to_owned(),
    ]
}

/// Context passed to [`check_for_updates_with`] for deterministic offline testing.
pub struct UpdateCheckCtx<'a> {
    pub running_version: &'a str,
    pub origin: InstallOrigin,
    pub cache_path: &'a Path,
    pub prefs_path: &'a Path,
    pub force_refresh: bool,
    pub disabled_by_env: bool,
    pub now_secs: u64,
}

/// Core check workflow with injected fetcher for deterministic offline unit tests.
pub fn check_for_updates_with<F>(
    ctx: &UpdateCheckCtx<'_>,
    fetch: F,
) -> (UpdateCheckReport, Option<GitHubRelease>)
where
    F: FnOnce() -> Result<GitHubRelease, UpdateError>,
{
    let current = normalize_version_str(ctx.running_version);
    let prefs = read_update_prefs_at(ctx.prefs_path);
    let mut base = UpdateCheckReport {
        format: UPDATE_CHECK_FORMAT.to_owned(),
        repo: GITHUB_REPO.to_owned(),
        current_version: current.clone(),
        origin: ctx.origin,
        auto_check_enabled: prefs.auto_check,
        disabled_by_env: ctx.disabled_by_env,
        update_available: false,
        latest_version: None,
        release_url: Some(RELEASE_PAGE_URL.to_owned()),
        asset_ready: false,
        asset_name: None,
        from_cache: false,
        checked_at_epoch_secs: None,
        status_note: None,
        preserved_paths: default_preserved_paths_summary(),
    };

    if !ctx.force_refresh && (ctx.disabled_by_env || !prefs.auto_check) {
        base.status_note = Some(if ctx.disabled_by_env {
            "disabled by SUPERNOVA_NO_UPDATE_CHECK".to_owned()
        } else {
            "auto-check disabled in preferences".to_owned()
        });
        return (base, None);
    }

    let cached = read_cached_release_at(ctx.cache_path).ok().flatten();
    if !ctx.force_refresh
        && let Some(ref c) = cached
        && is_cache_fresh(
            c.checked_at_epoch_secs,
            ctx.now_secs,
            RELEASE_CACHE_TTL_SECS,
        )
    {
        apply_release_to_report(
            &mut base,
            &current,
            &c.release,
            true,
            c.checked_at_epoch_secs,
        );
        return (base, Some(c.release.clone()));
    }

    match fetch() {
        Ok(rel) => {
            let _ = write_cached_release_at(
                ctx.cache_path,
                &CachedReleaseInfo {
                    checked_at_epoch_secs: ctx.now_secs,
                    release: rel.clone(),
                },
            );
            apply_release_to_report(&mut base, &current, &rel, false, ctx.now_secs);
            (base, Some(rel))
        }
        Err(err) => {
            if let Some(c) = cached {
                apply_release_to_report(
                    &mut base,
                    &current,
                    &c.release,
                    true,
                    c.checked_at_epoch_secs,
                );
                base.status_note = Some(format!("{} (showing cached)", err.short_label()));
                (base, Some(c.release))
            } else {
                base.status_note = Some(err.short_label());
                (base, None)
            }
        }
    }
}

fn apply_release_to_report(
    report: &mut UpdateCheckReport,
    current: &str,
    rel: &GitHubRelease,
    from_cache: bool,
    checked_at: u64,
) {
    report.update_available = is_newer_version(current, &rel.version);
    report.latest_version = Some(rel.version.clone());
    report.release_url = Some(rel.html_url.clone());
    report.asset_ready = rel.has_verified_assets();
    report.asset_name = rel.tarball_name.clone();
    report.from_cache = from_cache;
    report.checked_at_epoch_secs = Some(checked_at);
}

/// Performs a live update check using default XDG paths and 6h cache.
#[must_use]
pub fn check_for_updates(
    running_version: &str,
    force_refresh: bool,
) -> (UpdateCheckReport, Option<GitHubRelease>) {
    let (origin, _) = detect_install_origin();
    let cache = default_cache_path();
    let prefs = default_prefs_path();
    let ctx = UpdateCheckCtx {
        running_version,
        origin,
        cache_path: &cache,
        prefs_path: &prefs,
        force_refresh,
        disabled_by_env: is_update_disabled_by_env(),
        now_secs: now_epoch_secs(),
    };
    check_for_updates_with(&ctx, || fetch_release_json(RELEASE_FETCH_TIMEOUT_SECS))
}

/// Constant-time byte comparison for SHA-256 hex digests.
#[must_use]
pub fn constant_time_eq(a: &[u8], b: &[u8]) -> bool {
    if a.len() != b.len() {
        return false;
    }
    let mut diff = 0u8;
    for (x, y) in a.iter().zip(b.iter()) {
        diff |= x ^ y;
    }
    diff == 0
}

/// Parses standard `sha256sum` output lines (`<64-hex>  <filename>` or `<64-hex> *<filename>`).
pub fn parse_sha256sums(content: &str) -> Result<Vec<(String, String)>, UpdateError> {
    let mut entries = Vec::new();
    for line in content.lines() {
        let trimmed = line.trim();
        if trimmed.is_empty() || trimmed.starts_with('#') {
            continue;
        }
        let mut parts = trimmed.splitn(2, |c: char| c.is_ascii_whitespace());
        let Some(hex) = parts.next() else {
            return Err(UpdateError::ChecksumFailed(
                "malformed SHA256SUMS line".to_owned(),
            ));
        };
        let rest = parts.next().unwrap_or("").trim();
        let name = rest.strip_prefix('*').unwrap_or(rest).trim();
        if hex.len() != SHA256_HEX_LEN || !hex.bytes().all(|b| b.is_ascii_hexdigit()) {
            return Err(UpdateError::ChecksumFailed(
                "invalid SHA-256 hex digest".to_owned(),
            ));
        }
        if name.is_empty() || name.contains('/') || name.contains('\\') || name.contains("..") {
            return Err(UpdateError::ChecksumFailed(
                "invalid filename in SHA256SUMS".to_owned(),
            ));
        }
        entries.push((name.to_owned(), hex.to_ascii_lowercase()));
    }
    if entries.is_empty() {
        return Err(UpdateError::ChecksumFailed(
            "SHA256SUMS is empty".to_owned(),
        ));
    }
    Ok(entries)
}

/// Computes SHA-256 hex digest of a file using allowlisted `sha256sum`.
pub fn compute_file_sha256(path: &Path) -> Result<String, UpdateError> {
    let out = run_allowed(
        "sha256sum",
        &[OsStr::new("--"), path.as_os_str()],
        None,
        ExecOpts::new(TOOL_TIMEOUT_SECS, 4096, 4096),
    )
    .map_err(|e| UpdateError::ToolFailed(e.to_string()))?;
    if !out.status.success() {
        return Err(UpdateError::ChecksumFailed(sanitize_inline(
            &String::from_utf8_lossy(&out.stderr),
            MAX_ERR_DETAIL_CHARS,
        )));
    }
    let text = String::from_utf8_lossy(&out.stdout);
    let hex = text
        .split_whitespace()
        .next()
        .unwrap_or("")
        .to_ascii_lowercase();
    if hex.len() != SHA256_HEX_LEN || !hex.bytes().all(|b| b.is_ascii_hexdigit()) {
        return Err(UpdateError::ChecksumFailed(
            "unexpected sha256sum output".to_owned(),
        ));
    }
    Ok(hex)
}

/// Verifies `file_path` against a named entry in parsed `SHA256SUMS` content.
pub fn verify_file_against_sha256sums(
    file_path: &Path,
    expected_name: &str,
    checksums_content: &str,
) -> Result<(), UpdateError> {
    let entries = parse_sha256sums(checksums_content)?;
    let (_, expected_hex) = entries
        .into_iter()
        .find(|(name, _)| name == expected_name)
        .ok_or_else(|| {
            UpdateError::ChecksumFailed(format!("missing entry for '{expected_name}'"))
        })?;
    let actual_hex = compute_file_sha256(file_path)?;
    if !constant_time_eq(actual_hex.as_bytes(), expected_hex.as_bytes()) {
        return Err(UpdateError::ChecksumFailed(format!(
            "digest mismatch for '{expected_name}'"
        )));
    }
    Ok(())
}

/// Returns `true` when `ldd` output links any forbidden GL/Vulkan/GBM/DRM library.
#[must_use]
pub fn has_gl_linkage(ldd_output: &str) -> bool {
    ldd_output
        .lines()
        .any(|line| GL_FORBIDDEN_LIBS.iter().any(|lib| line.contains(lib)))
}

/// Verifies a compiled binary satisfies the ZERO-GL invariant via `ldd`.
pub fn check_zero_gl_binary(path: &Path) -> Result<(), UpdateError> {
    let out = run_allowed(
        "ldd",
        &[OsStr::new("--"), path.as_os_str()],
        None,
        ExecOpts::new(TOOL_TIMEOUT_SECS, 131_072, 8192),
    )
    .map_err(|e| UpdateError::ToolFailed(e.to_string()))?;
    if !out.status.success() || out.stdout_truncated {
        return Err(UpdateError::ZeroGlViolation(format!(
            "ldd failed or truncated on {}",
            path.display()
        )));
    }
    let text = String::from_utf8_lossy(&out.stdout);
    if has_gl_linkage(&text) {
        return Err(UpdateError::ZeroGlViolation(format!(
            "forbidden GL/Vulkan/GBM/DRM linkage in {}",
            path.display()
        )));
    }
    Ok(())
}

/// Validates a `tar -tvzf` listing to ensure only the 3 regular managed binaries exist.
/// Rejects symlinks, hardlinks, devices, FIFOs, traversal (`..`), absolute paths, and duplicates.
pub fn validate_tar_manifest(tvzf_output: &str) -> Result<Vec<String>, UpdateError> {
    let expected: BTreeSet<&str> = MANAGED_BINARIES.iter().copied().collect();
    let mut found: BTreeSet<String> = BTreeSet::new();

    for line in tvzf_output.lines() {
        let trimmed = line.trim();
        if trimmed.is_empty() {
            continue;
        }
        let Some(entry_type) = trimmed.chars().next() else {
            continue;
        };
        // Reject symlinks/hardlinks and require exact 6-column GNU `tar -tvzf --numeric-owner` layout
        // so filenames containing whitespace (e.g. `../.bashrc supernova-ctl`) cannot smuggle paths.
        if trimmed.contains(" -> ") || trimmed.contains(" link to ") {
            return Err(UpdateError::UnsafeArchive(
                "symlink/hardlink entry rejected".to_owned(),
            ));
        }
        let tokens: Vec<&str> = trimmed.split_whitespace().collect();
        if tokens.len() != 6 {
            return Err(UpdateError::UnsafeArchive(
                "malformed tar listing line".to_owned(),
            ));
        }
        let raw_path = tokens[5];
        if raw_path.starts_with('/') || raw_path.contains('\\') || raw_path.contains("..") {
            return Err(UpdateError::UnsafeArchive(format!(
                "unsafe archive path '{}'",
                sanitize_inline(raw_path, 64)
            )));
        }
        let normalized = raw_path
            .strip_prefix("./")
            .unwrap_or(raw_path)
            .trim_end_matches('/');
        if entry_type == 'd' && (normalized.is_empty() || normalized == ".") {
            continue;
        }
        if entry_type != '-' {
            return Err(UpdateError::UnsafeArchive(format!(
                "unsupported entry type '{entry_type}' for '{}'",
                sanitize_inline(raw_path, 64)
            )));
        }
        if !expected.contains(normalized) {
            return Err(UpdateError::UnsafeArchive(format!(
                "unexpected file '{}' in archive",
                sanitize_inline(normalized, 64)
            )));
        }
        if !found.insert(normalized.to_owned()) {
            return Err(UpdateError::UnsafeArchive(format!(
                "duplicate file '{normalized}' in archive"
            )));
        }
    }

    if found.len() != expected.len() {
        let missing: Vec<&str> = expected
            .iter()
            .copied()
            .filter(|name| !found.contains(*name))
            .collect();
        return Err(UpdateError::UnsafeArchive(format!(
            "missing required binaries: {}",
            missing.join(", ")
        )));
    }
    Ok(found.into_iter().collect())
}

/// Validates that `version_output` contains the expected clean SemVer string.
#[must_use]
pub fn version_output_matches(version_output: &str, expected_version: &str) -> bool {
    let expected = normalize_version_str(expected_version);
    version_output
        .split_whitespace()
        .any(|tok| normalize_version_str(tok) == expected)
}

fn copy_file_with_mode(src: &Path, dest: &Path, mode: u32) -> io::Result<()> {
    let mut reader = File::open(src)?;
    let mut out = OpenOptions::new()
        .write(true)
        .create(true)
        .truncate(true)
        .mode(mode)
        .custom_flags(libc::O_NOFOLLOW | libc::O_CLOEXEC)
        .open(dest)?;
    io::copy(&mut reader, &mut out)?;
    out.set_permissions(fs::Permissions::from_mode(mode))?;
    out.sync_all()?;
    Ok(())
}

fn restore_binary_atomic(src_backup: &Path, dest: &Path) -> io::Result<()> {
    let parent = dest
        .parent()
        .ok_or_else(|| io::Error::new(ErrorKind::InvalidInput, "dest has no parent dir"))?;
    let name = dest.file_name().and_then(OsStr::to_str).unwrap_or("binary");
    let seq = TMP_SEQ.fetch_add(1, AtomicOrdering::Relaxed);
    let rb_tmp = parent.join(format!(".{name}.{}.{seq}.rb.tmp", std::process::id()));
    if let Err(e) = copy_file_with_mode(src_backup, &rb_tmp, 0o755) {
        let _ = fs::remove_file(&rb_tmp);
        return Err(e);
    }
    if let Err(e) = fs::rename(&rb_tmp, dest) {
        let _ = fs::remove_file(&rb_tmp);
        return Err(e);
    }
    Ok(())
}

/// Atomically replaces all 3 managed binaries inside `install_dir` from `staged_dir`.
///
/// Creates a single rollback copy of existing binaries inside `rollback_dir` first, stages
/// same-filesystem `.tmp` files inside `install_dir`, `fsync`s them, and `rename()`s each into
/// place. On any failure mid-swap, automatically restores replaced binaries from `rollback_dir`.
/// Never reads, writes, or deletes user profiles or controller backups.
pub fn install_binaries_atomic_with_rollback(
    staged_dir: &Path,
    install_dir: &Path,
    rollback_dir: &Path,
) -> Result<(), UpdateError> {
    for name in MANAGED_BINARIES {
        let src = staged_dir.join(name);
        if !src.is_file() {
            return Err(UpdateError::MissingAsset(format!(
                "staged binary missing: {name}"
            )));
        }
    }
    ensure_private_dir(rollback_dir).map_err(|e| UpdateError::Io(e.to_string()))?;
    fs::create_dir_all(install_dir).map_err(|e| UpdateError::Io(e.to_string()))?;

    let mut backed_up: Vec<&'static str> = Vec::new();
    for name in MANAGED_BINARIES {
        let existing = install_dir.join(name);
        if existing.exists() {
            let meta =
                fs::symlink_metadata(&existing).map_err(|e| UpdateError::Io(e.to_string()))?;
            if meta.file_type().is_file() {
                copy_file_with_mode(&existing, &rollback_dir.join(name), 0o755)
                    .map_err(|e| UpdateError::Io(format!("rollback backup '{name}': {e}")))?;
                backed_up.push(name);
            }
        }
    }

    // Stage all 3 temp binaries on the target filesystem before doing any rename.
    let pid = std::process::id();
    let seq = TMP_SEQ.fetch_add(1, AtomicOrdering::Relaxed);
    let mut staged_tmps: Vec<(&'static str, PathBuf)> = Vec::with_capacity(MANAGED_BINARIES.len());
    for name in MANAGED_BINARIES {
        let tmp = install_dir.join(format!(".{name}.{pid}.{seq}.tmp"));
        if let Err(e) = copy_file_with_mode(&staged_dir.join(name), &tmp, 0o755) {
            for (_, prev_tmp) in &staged_tmps {
                let _ = fs::remove_file(prev_tmp);
            }
            return Err(UpdateError::Io(format!("stage temp '{name}': {e}")));
        }
        staged_tmps.push((name, tmp));
    }

    let mut replaced: Vec<&'static str> = Vec::new();
    for (name, tmp) in &staged_tmps {
        let dest = install_dir.join(name);
        if let Err(e) = fs::rename(tmp, &dest) {
            // Clean remaining temp files and atomically restore every previously replaced binary.
            for (_, rem_tmp) in &staged_tmps {
                let _ = fs::remove_file(rem_tmp);
            }
            for prev_name in replaced {
                let prev_dest = install_dir.join(prev_name);
                if backed_up.contains(&prev_name) {
                    let _ = restore_binary_atomic(&rollback_dir.join(prev_name), &prev_dest);
                } else {
                    let _ = fs::remove_file(&prev_dest);
                }
            }
            return Err(UpdateError::Io(format!(
                "atomic rename '{name}' failed (rolled back): {e}"
            )));
        }
        replaced.push(name);
    }

    Ok(())
}

fn download_allowlisted_asset(url: &str, dest: &Path, max_bytes: u64) -> Result<(), UpdateError> {
    if !is_allowed_asset_url(url) {
        return Err(UpdateError::InvalidUrl(format!(
            "rejected asset URL '{}'",
            sanitize_inline(url, 80)
        )));
    }
    let max_time = ASSET_DOWNLOAD_TIMEOUT_SECS.to_string();
    let max_size = max_bytes.to_string();
    let write_fmt = format!("{HTTP_MARKER}%{{http_code}}\n%{{url_effective}}\n");
    let out = run_allowed(
        "curl",
        &[
            OsStr::new("-sSL"),
            OsStr::new("--fail"),
            OsStr::new("--proto"),
            OsStr::new("=https"),
            OsStr::new("--proto-redir"),
            OsStr::new("=https"),
            OsStr::new("--tlsv1.2"),
            OsStr::new("--max-redirs"),
            OsStr::new("4"),
            OsStr::new("--max-time"),
            OsStr::new(&max_time),
            OsStr::new("--max-filesize"),
            OsStr::new(&max_size),
            OsStr::new("-o"),
            dest.as_os_str(),
            OsStr::new("-w"),
            OsStr::new(&write_fmt),
            OsStr::new(url),
        ],
        None,
        ExecOpts::new(ASSET_DOWNLOAD_TIMEOUT_SECS + 5, 4096, 8192),
    )
    .map_err(|e| match e {
        crate::exec::ExecError::Timeout { secs, .. } => {
            UpdateError::Timeout(format!("curl download exceeded {secs}s"))
        }
        other => UpdateError::ToolFailed(other.to_string()),
    })?;

    if !out.status.success() {
        let _ = fs::remove_file(dest);
        let detail = sanitize_inline(&String::from_utf8_lossy(&out.stderr), MAX_ERR_DETAIL_CHARS);
        return Err(UpdateError::Offline(detail));
    }
    if out.stdout_truncated {
        let _ = fs::remove_file(dest);
        return Err(UpdateError::InvalidPayload(
            "curl metadata output truncated".to_owned(),
        ));
    }
    let meta_text = String::from_utf8_lossy(&out.stdout);
    let Some((_, tail)) = meta_text.rsplit_once(HTTP_MARKER) else {
        let _ = fs::remove_file(dest);
        return Err(UpdateError::InvalidPayload(
            "missing curl metadata sentinel".to_owned(),
        ));
    };
    let mut lines = tail.lines();
    let code: u16 = lines
        .next()
        .and_then(|s| s.trim().parse().ok())
        .unwrap_or(0);
    let final_url = lines.next().unwrap_or("").trim();
    if !(200..300).contains(&code) {
        let _ = fs::remove_file(dest);
        return Err(UpdateError::HttpStatus(code));
    }
    if !is_allowed_redirect_url(final_url) {
        let _ = fs::remove_file(dest);
        return Err(UpdateError::InvalidUrl(format!(
            "rejected redirect target '{}'",
            sanitize_inline(final_url, 80)
        )));
    }
    let file_meta = fs::symlink_metadata(dest).map_err(|e| UpdateError::Io(e.to_string()))?;
    if !file_meta.file_type().is_file() || file_meta.len() > max_bytes {
        let _ = fs::remove_file(dest);
        return Err(UpdateError::PayloadTooLarge {
            max_bytes: usize::try_from(max_bytes).unwrap_or(usize::MAX),
        });
    }
    Ok(())
}

/// Checks whether a git working tree is clean (no staged/unstaged/untracked changes).
fn ensure_clean_git_tree(repo_root: &Path) -> Result<(), UpdateError> {
    let out = run_allowed(
        "git",
        &[
            OsStr::new("-C"),
            repo_root.as_os_str(),
            OsStr::new("status"),
            OsStr::new("--porcelain"),
        ],
        None,
        ExecOpts::new(GIT_LOCAL_TIMEOUT_SECS, 16_384, 4096),
    )
    .map_err(|e| UpdateError::ToolFailed(e.to_string()))?;
    if !out.status.success() {
        return Err(UpdateError::ToolFailed("git status failed".to_owned()));
    }
    if !out.stdout.is_empty() {
        return Err(UpdateError::DirtyWorkspace(
            "commit or stash changes before updating".to_owned(),
        ));
    }
    Ok(())
}

fn verify_and_extract_tarball(
    tarball_path: &Path,
    extract_dir: &Path,
    expected_version: &str,
) -> Result<(), UpdateError> {
    let list_out = run_allowed(
        "tar",
        &[
            OsStr::new("--numeric-owner"),
            OsStr::new("-tvzf"),
            tarball_path.as_os_str(),
        ],
        None,
        ExecOpts::new(TOOL_TIMEOUT_SECS, 65_536, 8192),
    )
    .map_err(|e| UpdateError::ToolFailed(e.to_string()))?;
    if !list_out.status.success() || list_out.stdout_truncated {
        return Err(UpdateError::UnsafeArchive(
            "failed to list tarball".to_owned(),
        ));
    }
    let _entries = validate_tar_manifest(&String::from_utf8_lossy(&list_out.stdout))?;

    ensure_private_dir(extract_dir).map_err(|e| UpdateError::Io(e.to_string()))?;
    let extract_out = run_allowed(
        "tar",
        &[
            OsStr::new("-xzf"),
            tarball_path.as_os_str(),
            OsStr::new("-C"),
            extract_dir.as_os_str(),
            OsStr::new("--no-same-owner"),
            OsStr::new("--no-same-permissions"),
        ],
        None,
        ExecOpts::new(TOOL_TIMEOUT_SECS, 4096, 8192),
    )
    .map_err(|e| UpdateError::ToolFailed(e.to_string()))?;
    if !extract_out.status.success() {
        return Err(UpdateError::UnsafeArchive(
            "tar extraction failed".to_owned(),
        ));
    }

    for name in MANAGED_BINARIES {
        let bin = extract_dir.join(name);
        let meta = fs::symlink_metadata(&bin)
            .map_err(|e| UpdateError::UnsafeArchive(format!("missing extracted '{name}': {e}")))?;
        if !meta.file_type().is_file() {
            return Err(UpdateError::UnsafeArchive(format!(
                "extracted '{name}' is not a regular file"
            )));
        }
        fs::set_permissions(&bin, fs::Permissions::from_mode(0o755))
            .map_err(|e| UpdateError::Io(format!("chmod '{name}': {e}")))?;
        check_zero_gl_binary(&bin)?;
    }

    // Smoke-check `--version` on all managed binaries.
    for name in MANAGED_BINARIES {
        let bin = extract_dir.join(name);
        let smoke = run_verified_binary_smoke(&bin, "--version", ExecOpts::new(5, 1024, 1024))
            .map_err(|e| UpdateError::SmokeCheckFailed(format!("{name}: {e}")))?;
        if !smoke.status.success() {
            return Err(UpdateError::SmokeCheckFailed(format!(
                "{name} --version exited non-zero"
            )));
        }
        let ver_text = String::from_utf8_lossy(&smoke.stdout);
        if !version_output_matches(&ver_text, expected_version) {
            return Err(UpdateError::SmokeCheckFailed(format!(
                "{name} reported '{}' instead of {expected_version}",
                sanitize_inline(&ver_text, 64)
            )));
        }
    }
    Ok(())
}

/// Runs the end-to-end verified update for the detected installation origin.
pub fn execute_update(
    running_version: &str,
    dry_run: bool,
) -> Result<UpdateInstallReport, UpdateError> {
    let current = normalize_version_str(running_version);
    let (origin, repo_root) = detect_install_origin();
    let exe_path = std::env::current_exe().map_err(|e| UpdateError::Io(e.to_string()))?;
    let install_dir = exe_path
        .parent()
        .ok_or_else(|| UpdateError::Io("cannot resolve executable directory".to_owned()))?
        .to_path_buf();

    if origin == InstallOrigin::SystemPackage {
        return Err(UpdateError::SystemManaged {
            install_dir: install_dir.display().to_string(),
        });
    }
    if origin == InstallOrigin::Local {
        return Err(UpdateError::UnsupportedOrigin(
            "local git repo without allowlisted origin".to_owned(),
        ));
    }

    let (check, release_opt) = check_for_updates(&current, true);
    if check.from_cache {
        return Err(UpdateError::Offline(
            check
                .status_note
                .unwrap_or_else(|| "could not refresh latest release".to_owned()),
        ));
    }
    let rel = release_opt.ok_or_else(|| {
        UpdateError::Offline(
            check
                .status_note
                .unwrap_or_else(|| "could not fetch latest release".to_owned()),
        )
    })?;

    if !is_newer_version(&current, &rel.version) {
        return Ok(UpdateInstallReport {
            format: UPDATE_INSTALL_FORMAT.to_owned(),
            current_version: current,
            target_version: rel.version,
            origin,
            dry_run,
            installed: false,
            install_dir: Some(install_dir.display().to_string()),
            rollback_dir: None,
            message: "Already up to date.".to_owned(),
            preserved_paths: default_preserved_paths_summary(),
        });
    }

    let state_dir = default_state_dir();
    let rollback_dir = state_dir.join("rollback").join(format!("v{current}"));

    if origin == InstallOrigin::GitWorkspace {
        let root = repo_root.ok_or_else(|| {
            UpdateError::UnsupportedOrigin("missing git workspace root".to_owned())
        })?;
        ensure_clean_git_tree(&root)?;
        if dry_run {
            return Ok(UpdateInstallReport {
                format: UPDATE_INSTALL_FORMAT.to_owned(),
                current_version: current,
                target_version: rel.version,
                origin,
                dry_run: true,
                installed: false,
                install_dir: Some(install_dir.display().to_string()),
                rollback_dir: Some(rollback_dir.display().to_string()),
                message: "Dry-run: would fast-forward git repo, rebuild release, verify ZERO-GL, and swap binaries (profiles preserved).".to_owned(),
                preserved_paths: default_preserved_paths_summary(),
            });
        }
        return execute_git_workspace_update(
            &root,
            &rel.version,
            &install_dir,
            &rollback_dir,
            &current,
        );
    }

    // StandaloneUser: require prebuilt verified tarball + SHA256SUMS.
    let (Some(tarball_name), Some(tarball_url), Some(checksums_url)) = (
        rel.tarball_name.as_deref(),
        rel.tarball_url.as_deref(),
        rel.checksums_url.as_deref(),
    ) else {
        return Err(UpdateError::MissingAsset(format!(
            "release v{} has no {} + {} assets yet",
            rel.version,
            expected_release_asset_name(&rel.version),
            CHECKSUMS_ASSET_NAME
        )));
    };

    if dry_run {
        return Ok(UpdateInstallReport {
            format: UPDATE_INSTALL_FORMAT.to_owned(),
            current_version: current,
            target_version: rel.version,
            origin,
            dry_run: true,
            installed: false,
            install_dir: Some(install_dir.display().to_string()),
            rollback_dir: Some(rollback_dir.display().to_string()),
            message: format!(
                "Dry-run: would download {tarball_name}, verify SHA-256 & ZERO-GL, and atomically update binaries (profiles preserved)."
            ),
            preserved_paths: default_preserved_paths_summary(),
        });
    }

    let staging_root = state_dir.join("update-staging");
    let staging_dir = staging_root.join(format!("v{}-{}", rel.version, std::process::id()));
    let _ = fs::remove_dir_all(&staging_dir);
    ensure_private_dir(&staging_dir).map_err(|e| UpdateError::Io(e.to_string()))?;

    let result = (|| -> Result<(), UpdateError> {
        let tar_path = staging_dir.join(tarball_name);
        let sums_path = staging_dir.join(CHECKSUMS_ASSET_NAME);
        download_allowlisted_asset(checksums_url, &sums_path, MAX_CHECKSUMS_BYTES as u64)?;
        download_allowlisted_asset(tarball_url, &tar_path, MAX_ASSET_BYTES)?;

        let sums_bytes = read_regular_nofollow_bounded(&sums_path, MAX_CHECKSUMS_BYTES)
            .map_err(|e| UpdateError::ChecksumFailed(e.to_string()))?;
        let sums_text = std::str::from_utf8(&sums_bytes)
            .map_err(|_| UpdateError::ChecksumFailed("non-UTF-8 SHA256SUMS".to_owned()))?;
        verify_file_against_sha256sums(&tar_path, tarball_name, sums_text)?;

        let extract_dir = staging_dir.join("extract");
        verify_and_extract_tarball(&tar_path, &extract_dir, &rel.version)?;
        install_binaries_atomic_with_rollback(&extract_dir, &install_dir, &rollback_dir)
    })();

    let _ = fs::remove_dir_all(&staging_dir);
    result?;

    Ok(UpdateInstallReport {
        format: UPDATE_INSTALL_FORMAT.to_owned(),
        current_version: current.clone(),
        target_version: rel.version.clone(),
        origin,
        dry_run: false,
        installed: true,
        install_dir: Some(install_dir.display().to_string()),
        rollback_dir: Some(rollback_dir.display().to_string()),
        message: format!(
            "Updated v{current} -> v{} (profiles & backups preserved).",
            rel.version
        ),
        preserved_paths: default_preserved_paths_summary(),
    })
}

fn execute_git_workspace_update(
    repo_root: &Path,
    target_version: &str,
    install_dir: &Path,
    rollback_dir: &Path,
    current_version: &str,
) -> Result<UpdateInstallReport, UpdateError> {
    let origin_url = read_git_origin_url(repo_root)
        .ok_or_else(|| UpdateError::UnsupportedOrigin("missing git origin URL".to_owned()))?;
    if !is_allowed_git_origin(&origin_url) {
        return Err(UpdateError::UnsupportedOrigin(format!(
            "disallowed git origin '{}'",
            sanitize_inline(&origin_url, 80)
        )));
    }
    let tag_ref = format!("v{target_version}");
    let fetch = run_allowed(
        "git",
        &[
            OsStr::new("-C"),
            repo_root.as_os_str(),
            OsStr::new("fetch"),
            OsStr::new("--tags"),
            OsStr::new("origin"),
        ],
        None,
        ExecOpts::new(GIT_UPDATE_TIMEOUT_SECS, 16_384, 16_384),
    )
    .map_err(|e| UpdateError::ToolFailed(e.to_string()))?;
    if !fetch.status.success() {
        return Err(UpdateError::Offline("git fetch failed".to_owned()));
    }

    let full_tag_ref = format!("refs/tags/{tag_ref}");
    let merge = run_allowed(
        "git",
        &[
            OsStr::new("-C"),
            repo_root.as_os_str(),
            OsStr::new("merge"),
            OsStr::new("--ff-only"),
            OsStr::new(&full_tag_ref),
        ],
        None,
        ExecOpts::new(GIT_LOCAL_TIMEOUT_SECS, 16_384, 16_384),
    )
    .map_err(|e| UpdateError::ToolFailed(e.to_string()))?;
    if !merge.status.success() {
        return Err(UpdateError::ToolFailed(format!(
            "git merge --ff-only {full_tag_ref} failed"
        )));
    }

    let rel_dir = repo_root.join("target").join("release");
    let same_dir = fs::canonicalize(install_dir)
        .ok()
        .zip(fs::canonicalize(&rel_dir).ok())
        .is_some_and(|(a, b)| a == b);
    let mut pre_backed_up: Vec<&'static str> = Vec::new();
    if same_dir {
        ensure_private_dir(rollback_dir).map_err(|e| UpdateError::Io(e.to_string()))?;
        for name in MANAGED_BINARIES {
            let existing = install_dir.join(name);
            if fs::symlink_metadata(&existing).is_ok_and(|m| m.file_type().is_file()) {
                copy_file_with_mode(&existing, &rollback_dir.join(name), 0o755)
                    .map_err(|e| UpdateError::Io(format!("rollback backup '{name}': {e}")))?;
                pre_backed_up.push(name);
            }
        }
    }

    let build = run_allowed(
        "cargo",
        &[
            OsStr::new("build"),
            OsStr::new("--release"),
            OsStr::new("--locked"),
            OsStr::new("-p"),
            OsStr::new("supernova-cli"),
            OsStr::new("-p"),
            OsStr::new("supernova-gui"),
            OsStr::new("-p"),
            OsStr::new("supernova-tray"),
        ],
        Some(repo_root),
        ExecOpts::new(CARGO_BUILD_TIMEOUT_SECS, 65_536, 65_536),
    )
    .map_err(|e| UpdateError::ToolFailed(e.to_string()))?;
    if !build.status.success() {
        for name in &pre_backed_up {
            let _ = restore_binary_atomic(&rollback_dir.join(name), &install_dir.join(name));
        }
        return Err(UpdateError::ToolFailed(
            "cargo release build failed".to_owned(),
        ));
    }

    for name in MANAGED_BINARIES {
        if let Err(err) = check_zero_gl_binary(&rel_dir.join(name)) {
            for prev in &pre_backed_up {
                let _ = restore_binary_atomic(&rollback_dir.join(prev), &install_dir.join(prev));
            }
            return Err(err);
        }
    }
    if !same_dir {
        install_binaries_atomic_with_rollback(&rel_dir, install_dir, rollback_dir)?;
    }

    Ok(UpdateInstallReport {
        format: UPDATE_INSTALL_FORMAT.to_owned(),
        current_version: current_version.to_owned(),
        target_version: target_version.to_owned(),
        origin: InstallOrigin::GitWorkspace,
        dry_run: false,
        installed: true,
        install_dir: Some(install_dir.display().to_string()),
        rollback_dir: Some(rollback_dir.display().to_string()),
        message: format!(
            "Updated from git tag {tag_ref} (v{current_version} -> v{target_version}; profiles preserved)."
        ),
        preserved_paths: default_preserved_paths_summary(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;

    fn temp_dir(label: &str) -> PathBuf {
        let seq = TMP_SEQ.fetch_add(1, AtomicOrdering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "supernova-update-test-{label}-{}-{seq}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).expect("create test temp dir");
        dir
    }

    #[test]
    fn semver_parsing_and_ordering_rules() {
        assert!(is_newer_version("0.2.0", "v0.3.0"));
        assert!(is_newer_version("v0.2.0", "0.2.1"));
        assert!(is_newer_version("0.2.0-rc.1", "0.2.0"));
        assert!(is_newer_version("0.2.0-alpha.1", "0.2.0-alpha.2"));
        assert!(is_newer_version("0.2.0-1", "0.2.0-alpha"));
        assert!(!is_newer_version("0.2.0", "0.2.0"));
        assert!(!is_newer_version("0.3.0", "0.2.9"));
        assert!(!is_newer_version("0.2.0", "not-semver"));
        assert!(parse_semver("01.2.3").is_none());
        assert!(parse_semver("1.2").is_none());
        assert!(parse_semver("1.2.3-").is_none());
        assert!(parse_semver("1.2.3+").is_none());
        assert!(parse_semver("1.2.3+a-b.1").is_some());
        assert!(parse_semver("1.2.3+bad!").is_none());
        assert!(parse_semver("1.2.3-alpha-1").is_some());
        assert!(parse_semver("1.2.3-bad_id").is_none());
        assert_eq!(parse_semver("1.2.3+build.4"), parse_semver("1.2.3"));
        assert_eq!(
            expected_release_asset_name("v0.3.0"),
            "supernova-ctl-v0.3.0-x86_64-linux.tar.gz"
        );
    }

    #[test]
    fn url_and_origin_allowlists_fail_closed() {
        assert!(is_allowed_api_url(RELEASE_API_URL));
        assert!(!is_allowed_api_url(
            "http://api.github.com/repos/Gbur79/supernova-ctl/releases/latest"
        ));
        assert!(!is_allowed_api_url("https://evil.example/latest"));

        assert!(is_allowed_release_url(
            "https://github.com/Gbur79/supernova-ctl/releases/tag/v0.3.0"
        ));
        assert!(!is_allowed_release_url(
            "https://github.com/Gbur79/supernova-ctl/releases/tag/../v0.3.0"
        ));
        assert!(!is_allowed_release_url(
            "https://github.com/Gbur79/supernova-ctl/releases/tag/v0.3.0?x=1"
        ));

        assert!(is_allowed_asset_url(
            "https://github.com/Gbur79/supernova-ctl/releases/download/v0.3.0/supernova-ctl-v0.3.0-x86_64-linux.tar.gz"
        ));
        assert!(!is_allowed_asset_url(
            "https://github.com/other/repo/releases/download/v0.3.0/x.tar.gz"
        ));

        assert!(is_allowed_redirect_url(
            "https://release-assets.githubusercontent.com/github-production-release-asset/123"
        ));
        assert!(is_allowed_redirect_url(
            "https://objects.githubusercontent.com/github-production-release-asset/123"
        ));
        assert!(!is_allowed_redirect_url(
            "http://objects.githubusercontent.com/a"
        ));
        assert!(!is_allowed_redirect_url("https://evil.example/a"));
        assert!(!is_allowed_redirect_url("https://user@github.com/a"));
        assert!(!is_allowed_redirect_url("https://github.com:443/a"));
        assert!(!is_allowed_redirect_url("https:///path"));
        assert!(!is_allowed_redirect_url("https://github.com/\u{00fc}"));
        assert!(!is_allowed_redirect_url("https://github.com/\n"));
        assert!(!is_allowed_redirect_url("https://github.com/a b"));
        assert!(!is_allowed_redirect_url("https://github.com/a\\b"));

        assert!(is_allowed_git_origin(
            "https://github.com/Gbur79/supernova-ctl.git"
        ));
        assert!(is_allowed_git_origin(
            "git@github.com:Gbur79/supernova-ctl.git"
        ));
        assert!(is_allowed_git_origin(
            "ssh://git@github.com/Gbur79/supernova-ctl"
        ));
        assert!(!is_allowed_git_origin(
            "https://github.com/attacker/supernova-ctl.git"
        ));
    }

    #[test]
    fn install_origin_detection_handles_system_git_and_standalone() {
        assert_eq!(
            detect_install_origin_from_parts(Some(Path::new("/usr/bin")), false, None),
            InstallOrigin::SystemPackage
        );
        assert_eq!(
            detect_install_origin_from_parts(Some(Path::new("/usr/local/bin")), true, None),
            InstallOrigin::SystemPackage
        );
        assert_eq!(
            detect_install_origin_from_parts(
                Some(Path::new("/home/u/repo/target/release")),
                true,
                Some("https://github.com/Gbur79/supernova-ctl.git")
            ),
            InstallOrigin::GitWorkspace
        );
        assert_eq!(
            detect_install_origin_from_parts(
                Some(Path::new("/home/u/repo/target/release")),
                true,
                Some("https://example.com/fork.git")
            ),
            InstallOrigin::Local
        );
        assert_eq!(
            detect_install_origin_from_parts(Some(Path::new("/home/u/.local/bin")), false, None),
            InstallOrigin::StandaloneUser
        );
    }

    #[test]
    fn parse_release_json_extracts_verified_assets_and_rejects_prerelease() {
        let json = r#"{
            "tag_name": "v0.3.0",
            "html_url": "https://github.com/Gbur79/supernova-ctl/releases/tag/v0.3.0",
            "draft": false,
            "prerelease": false,
            "assets": [
                {
                    "name": "supernova-ctl-v0.3.0-x86_64-linux.tar.gz",
                    "browser_download_url": "https://github.com/Gbur79/supernova-ctl/releases/download/v0.3.0/supernova-ctl-v0.3.0-x86_64-linux.tar.gz"
                },
                {
                    "name": "SHA256SUMS",
                    "browser_download_url": "https://github.com/Gbur79/supernova-ctl/releases/download/v0.3.0/SHA256SUMS"
                }
            ]
        }"#;
        let rel = parse_release_json(json.as_bytes()).expect("valid release JSON");
        assert_eq!(rel.version, "0.3.0");
        assert!(rel.has_verified_assets());

        let bad_sums_url = r#"{
            "tag_name": "v0.3.0",
            "html_url": "https://github.com/Gbur79/supernova-ctl/releases/tag/v0.3.0",
            "draft": false,
            "prerelease": false,
            "assets": [
                {
                    "name": "SHA256SUMS",
                    "browser_download_url": "https://evil.example/SHA256SUMS"
                }
            ]
        }"#;
        let rel_bad_sums =
            parse_release_json(bad_sums_url.as_bytes()).expect("parses without evil asset");
        assert!(rel_bad_sums.checksums_url.is_none());
        assert!(!rel_bad_sums.has_verified_assets());

        let exact_pad = format!("{json}{}", " ".repeat(MAX_RELEASE_JSON_BYTES - json.len()));
        assert_eq!(exact_pad.len(), MAX_RELEASE_JSON_BYTES);
        assert!(parse_release_json(exact_pad.as_bytes()).is_ok());
        let too_big = format!("{exact_pad} ");
        assert_eq!(
            parse_release_json(too_big.as_bytes()),
            Err(UpdateError::PayloadTooLarge {
                max_bytes: MAX_RELEASE_JSON_BYTES
            })
        );

        let pre = r#"{"tag_name":"v0.4.0-rc.1","html_url":"https://github.com/Gbur79/supernova-ctl/releases/tag/v0.4.0-rc.1","draft":false,"prerelease":true}"#;
        assert_eq!(
            parse_release_json(pre.as_bytes()),
            Err(UpdateError::SkippedPrerelease)
        );

        let curl_raw = format!("{json}{HTTP_MARKER}200\n");
        assert_eq!(
            parse_curl_release_response(curl_raw.as_bytes())
                .expect("200 ok")
                .version,
            "0.3.0"
        );

        let rl_raw = format!("rate limited{HTTP_MARKER}429\n");
        assert_eq!(
            parse_curl_release_response(rl_raw.as_bytes()),
            Err(UpdateError::RateLimited(429))
        );
    }

    #[test]
    fn checksum_manifest_and_zero_gl_checks() {
        let dir = temp_dir("sha");
        let file = dir.join("supernova-ctl-v0.3.0-x86_64-linux.tar.gz");
        fs::write(&file, b"hello supernova").expect("write asset");
        let digest = compute_file_sha256(&file).expect("sha256sum");
        let sums = format!("{digest}  supernova-ctl-v0.3.0-x86_64-linux.tar.gz\n");
        verify_file_against_sha256sums(&file, "supernova-ctl-v0.3.0-x86_64-linux.tar.gz", &sums)
            .expect("matching digest passes");

        let bad_sums = format!(
            "{}  supernova-ctl-v0.3.0-x86_64-linux.tar.gz\n",
            "0".repeat(64)
        );
        assert!(matches!(
            verify_file_against_sha256sums(
                &file,
                "supernova-ctl-v0.3.0-x86_64-linux.tar.gz",
                &bad_sums
            ),
            Err(UpdateError::ChecksumFailed(_))
        ));
        assert!(parse_sha256sums(&format!("{}  ../evil\n", "a".repeat(64))).is_err());
        assert!(parse_sha256sums(&format!("{}  dir/file\n", "a".repeat(64))).is_err());
        assert!(parse_sha256sums(&format!("{}  dir\\file\n", "a".repeat(64))).is_err());
        assert!(parse_sha256sums(&format!("{}  \n", "a".repeat(64))).is_err());
        assert!(parse_sha256sums(&format!("{}  file\n", "a".repeat(63))).is_err());
        assert!(parse_sha256sums(&format!("{}  file\n", "z".repeat(64))).is_err());
        assert_eq!(
            parse_sha256sums(&format!("\n# comment\n{digest}  file\n"))
                .expect("ignores blank and comment")
                .len(),
            1
        );
        assert!(!constant_time_eq(b"abc", b"abd"));
        assert!(constant_time_eq(b"abc", b"abc"));

        assert!(has_gl_linkage("\tlibGL.so.1 => /usr/lib/libGL.so.1"));
        assert!(has_gl_linkage(
            "\tlibvulkan.so.1 => /usr/lib/libvulkan.so.1"
        ));
        assert!(has_gl_linkage("\tlibdrm.so.2 => /usr/lib/libdrm.so.2"));
        assert!(!has_gl_linkage("\tlibc.so.6 => /usr/lib/libc.so.6"));
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn validate_tar_manifest_accepts_only_three_regular_binaries() {
        let ok = "\
drwxr-xr-x 0/0 0 2026-12-27 09:00 ./
-rwxr-xr-x 0/0 100 2026-12-27 09:00 ./supernova-ctl
-rwxr-xr-x 0/0 200 2026-12-27 09:00 ./supernova-gui
-rwxr-xr-x 0/0 300 2026-12-27 09:00 ./supernova-tray
";
        assert_eq!(validate_tar_manifest(ok).expect("valid tar").len(), 3);

        let symlink = "\
lrwxrwxrwx 0/0 0 2026-12-27 09:00 supernova-ctl -> /etc/passwd
-rwxr-xr-x 0/0 200 2026-12-27 09:00 supernova-gui
-rwxr-xr-x 0/0 300 2026-12-27 09:00 supernova-tray
";
        assert!(matches!(
            validate_tar_manifest(symlink),
            Err(UpdateError::UnsafeArchive(ref m)) if m.contains("symlink/hardlink")
        ));

        let hardlink = "\
hrwxr-xr-x 0/0 0 2026-12-27 09:00 supernova-ctl link to /etc/passwd
-rwxr-xr-x 0/0 200 2026-12-27 09:00 supernova-gui
-rwxr-xr-x 0/0 300 2026-12-27 09:00 supernova-tray
";
        assert!(matches!(
            validate_tar_manifest(hardlink),
            Err(UpdateError::UnsafeArchive(ref m)) if m.contains("symlink/hardlink")
        ));

        let traversal = "\
-rwxr-xr-x 0/0 100 2026-12-27 09:00 ../supernova-ctl
-rwxr-xr-x 0/0 200 2026-12-27 09:00 supernova-gui
-rwxr-xr-x 0/0 300 2026-12-27 09:00 supernova-tray
";
        assert!(matches!(
            validate_tar_manifest(traversal),
            Err(UpdateError::UnsafeArchive(ref m)) if m.contains("unsafe archive path")
        ));

        let extra = format!("{ok}-rw-r--r-- 0/0 1 2026-12-27 09:00 ./extra\n");
        assert!(matches!(
            validate_tar_manifest(&extra),
            Err(UpdateError::UnsafeArchive(_))
        ));

        let abs_path = "\
-rwxr-xr-x 0/0 100 2026-12-27 09:00 /supernova-ctl
-rwxr-xr-x 0/0 200 2026-12-27 09:00 supernova-gui
-rwxr-xr-x 0/0 300 2026-12-27 09:00 supernova-tray
";
        assert!(matches!(
            validate_tar_manifest(abs_path),
            Err(UpdateError::UnsafeArchive(ref m)) if m.contains("unsafe archive path")
        ));

        let backslash = "\
-rwxr-xr-x 0/0 100 2026-12-27 09:00 dir\\supernova-ctl
-rwxr-xr-x 0/0 200 2026-12-27 09:00 supernova-gui
-rwxr-xr-x 0/0 300 2026-12-27 09:00 supernova-tray
";
        assert!(matches!(
            validate_tar_manifest(backslash),
            Err(UpdateError::UnsafeArchive(ref m)) if m.contains("unsafe archive path")
        ));

        let ok_dot = "\
drwxr-xr-x 0/0 0 2026-12-27 09:00 .
-rwxr-xr-x 0/0 100 2026-12-27 09:00 ./supernova-ctl
-rwxr-xr-x 0/0 200 2026-12-27 09:00 ./supernova-gui
-rwxr-xr-x 0/0 300 2026-12-27 09:00 ./supernova-tray
";
        assert_eq!(
            validate_tar_manifest(ok_dot)
                .expect("dot root dir valid")
                .len(),
            3
        );

        let extra_dir = "\
drwxr-xr-x 0/0 0 2026-12-27 09:00 ./other/
-rwxr-xr-x 0/0 100 2026-12-27 09:00 ./supernova-ctl
-rwxr-xr-x 0/0 200 2026-12-27 09:00 ./supernova-gui
-rwxr-xr-x 0/0 300 2026-12-27 09:00 ./supernova-tray
";
        assert!(matches!(
            validate_tar_manifest(extra_dir),
            Err(UpdateError::UnsafeArchive(_))
        ));

        let spaced_traversal = "\
-rwxr-xr-x 0/0 100 2026-12-27 09:00 ../.bashrc supernova-ctl
-rwxr-xr-x 0/0 200 2026-12-27 09:00 supernova-gui
-rwxr-xr-x 0/0 300 2026-12-27 09:00 supernova-tray
";
        assert!(matches!(
            validate_tar_manifest(spaced_traversal),
            Err(UpdateError::UnsafeArchive(_))
        ));

        let missing = "-rwxr-xr-x 0/0 100 2026-12-27 09:00 supernova-ctl\n";
        let err = validate_tar_manifest(missing).expect_err("missing binaries rejected");
        assert!(
            matches!(err, UpdateError::UnsafeArchive(ref m) if m.contains("supernova-gui") && m.contains("supernova-tray") && !m.contains("supernova-ctl")),
            "unexpected missing error: {err}"
        );
    }

    #[test]
    fn atomic_install_preserves_profiles_and_backups_and_creates_rollback() {
        let root = temp_dir("atomic");
        let install_dir = root.join("bin");
        let staged_dir = root.join("staged");
        let rollback_dir = root.join("state/rollback/v0.2.0");
        let config_dir = root.join("config/supernova-ctl");
        let backup_dir = root.join("state/backups/AABBCCDDEEFF");
        fs::create_dir_all(&install_dir).expect("bin dir");
        fs::create_dir_all(&staged_dir).expect("staged dir");
        fs::create_dir_all(&config_dir).expect("config dir");
        fs::create_dir_all(&backup_dir).expect("backup dir");

        let fleet_file = config_dir.join("fleet.json");
        let backup_file = backup_dir.join("snap.json");
        fs::write(&fleet_file, b"{\"alias\":\"Player1\"}").expect("write fleet");
        fs::write(
            &backup_file,
            b"{\"format\":\"deadband-supernova-backup/1\"}",
        )
        .expect("write backup");

        for name in MANAGED_BINARIES {
            fs::write(install_dir.join(name), format!("OLD-{name}")).expect("write old");
            fs::write(staged_dir.join(name), format!("NEW-{name}")).expect("write new");
        }

        install_binaries_atomic_with_rollback(&staged_dir, &install_dir, &rollback_dir)
            .expect("atomic install");

        for name in MANAGED_BINARIES {
            assert_eq!(
                fs::read_to_string(install_dir.join(name)).expect("read new"),
                format!("NEW-{name}")
            );
            assert_eq!(
                fs::read_to_string(rollback_dir.join(name)).expect("read rollback"),
                format!("OLD-{name}")
            );
        }
        assert_eq!(
            fs::read_to_string(&fleet_file).expect("fleet intact"),
            "{\"alias\":\"Player1\"}"
        );
        assert_eq!(
            fs::read_to_string(&backup_file).expect("backup intact"),
            "{\"format\":\"deadband-supernova-backup/1\"}"
        );
        // No leftover .tmp files in install_dir.
        for entry in fs::read_dir(&install_dir).expect("readdir") {
            let name = entry
                .expect("entry")
                .file_name()
                .to_string_lossy()
                .to_string();
            assert!(!name.ends_with(".tmp"), "stray temp file: {name}");
        }
        let _ = fs::remove_dir_all(&root);
    }

    #[test]
    fn check_for_updates_respects_cache_prefs_env_and_offline_fallback() {
        let dir = temp_dir("check");
        let cache = dir.join("update-cache.json");
        let prefs = dir.join("update-prefs.json");
        let sample = GitHubRelease {
            tag_name: "v0.3.0".to_owned(),
            version: "0.3.0".to_owned(),
            html_url: "https://github.com/Gbur79/supernova-ctl/releases/tag/v0.3.0".to_owned(),
            tarball_name: Some("supernova-ctl-v0.3.0-x86_64-linux.tar.gz".to_owned()),
            tarball_url: Some("https://github.com/Gbur79/supernova-ctl/releases/download/v0.3.0/supernova-ctl-v0.3.0-x86_64-linux.tar.gz".to_owned()),
            checksums_url: Some("https://github.com/Gbur79/supernova-ctl/releases/download/v0.3.0/SHA256SUMS".to_owned()),
        };

        // Env opt-out skips fetch completely.
        let (r_env, _) = check_for_updates_with(
            &UpdateCheckCtx {
                running_version: "0.2.0",
                origin: InstallOrigin::StandaloneUser,
                cache_path: &cache,
                prefs_path: &prefs,
                force_refresh: false,
                disabled_by_env: true,
                now_secs: 1000,
            },
            || panic!("must not fetch when disabled by env"),
        );
        assert!(r_env.disabled_by_env);
        assert!(!r_env.update_available);

        // Fresh fetch writes cache.
        let sample_clone = sample.clone();
        let (r1, _) = check_for_updates_with(
            &UpdateCheckCtx {
                running_version: "0.2.0",
                origin: InstallOrigin::StandaloneUser,
                cache_path: &cache,
                prefs_path: &prefs,
                force_refresh: false,
                disabled_by_env: false,
                now_secs: 1000,
            },
            move || Ok(sample_clone),
        );
        assert!(r1.update_available);
        assert!(r1.asset_ready);
        assert!(!r1.from_cache);

        // Subsequent call within TTL hits cache without calling fetch.
        let (r2, _) = check_for_updates_with(
            &UpdateCheckCtx {
                running_version: "0.2.0",
                origin: InstallOrigin::StandaloneUser,
                cache_path: &cache,
                prefs_path: &prefs,
                force_refresh: false,
                disabled_by_env: false,
                now_secs: 1000 + Duration::from_secs(60).as_secs(),
            },
            || panic!("must hit fresh cache"),
        );
        assert!(r2.from_cache);
        assert!(r2.update_available);

        // After TTL, offline error falls back to stale cache with note.
        let (r3, _) = check_for_updates_with(
            &UpdateCheckCtx {
                running_version: "0.2.0",
                origin: InstallOrigin::StandaloneUser,
                cache_path: &cache,
                prefs_path: &prefs,
                force_refresh: false,
                disabled_by_env: false,
                now_secs: 1000 + RELEASE_CACHE_TTL_SECS + 10,
            },
            || Err(UpdateError::Offline("no route".to_owned())),
        );
        assert!(r3.from_cache);
        assert!(r3.update_available);
        assert!(r3.status_note.as_deref().unwrap_or("").contains("cached"));

        // Persisted opt-out disables non-forced checks.
        write_update_prefs_at(&prefs, &UpdatePrefs { auto_check: false }).expect("write prefs");
        let (r4, _) = check_for_updates_with(
            &UpdateCheckCtx {
                running_version: "0.2.0",
                origin: InstallOrigin::StandaloneUser,
                cache_path: &cache,
                prefs_path: &prefs,
                force_refresh: false,
                disabled_by_env: false,
                now_secs: 5000,
            },
            || panic!("must respect auto_check=false"),
        );
        assert!(!r4.auto_check_enabled);
        assert!(!r4.update_available);

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn version_output_and_state_dir_helpers() {
        assert!(version_output_matches("supernova-ctl 0.3.0\n", "v0.3.0"));
        assert!(version_output_matches("supernova-gui 0.3.0\n", "v0.3.0"));
        assert!(version_output_matches("supernova-tray v0.3.0\n", "0.3.0"));
        assert!(!version_output_matches("supernova-ctl 0.2.0\n", "0.3.0"));
        assert_eq!(
            resolve_state_dir_from(
                Some(OsStr::new("/tmp/xdg-state")),
                Some(OsStr::new("/home/u"))
            ),
            PathBuf::from("/tmp/xdg-state/supernova-ctl")
        );
        assert_eq!(
            resolve_state_dir_from(None, Some(OsStr::new("/home/u"))),
            PathBuf::from("/home/u/.local/state/supernova-ctl")
        );
        assert!(is_cache_fresh(100, 159, 60));
        assert!(!is_cache_fresh(100, 160, 60));
        assert!(!is_cache_fresh(200, 100, 60));
        assert!(is_update_disabled_value(Some("1")));
        assert!(is_update_disabled_value(Some("TRUE")));
        assert!(!is_update_disabled_value(Some("0")));
    }
}
