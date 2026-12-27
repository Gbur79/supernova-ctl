//! Pure UI state, CLI parsing, and detached launcher helpers for self-update in `supernova-gui`.

use std::os::unix::fs::PermissionsExt;
use std::os::unix::process::CommandExt;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::thread;

use supernova_core::ipc::validate_device_selector;
use supernova_core::update::{
    InstallOrigin, RELEASE_PAGE_URL, UPDATE_CHECK_FORMAT, UpdateCheckReport,
    default_preserved_paths_summary, expected_release_asset_name, is_allowed_release_url,
    normalize_version_str,
};

pub const APP_VERSION: &str = env!("CARGO_PKG_VERSION");
pub const PREVIEW_UPDATE_VERSION: &str = "0.4.0";

/// Parsed command-line flags for `supernova-gui`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct GuiCliArgs {
    pub demo: bool,
    pub preview_update: bool,
    pub no_tray: bool,
    pub device_selector: Option<String>,
    pub dump_preview: Option<PathBuf>,
    pub show_help: bool,
    pub show_version: bool,
}

/// Parses CLI arguments (excluding argv[0]). Fail-closed on unknown flags or unsafe `--preview-update`.
pub fn parse_cli_args<I>(args: I) -> Result<GuiCliArgs, String>
where
    I: IntoIterator<Item = String>,
{
    let mut out = GuiCliArgs {
        demo: false,
        preview_update: false,
        no_tray: false,
        device_selector: None,
        dump_preview: None,
        show_help: false,
        show_version: false,
    };

    let mut iter = args.into_iter();
    while let Some(arg) = iter.next() {
        match arg.as_str() {
            "--demo" => out.demo = true,
            "--preview-update" => out.preview_update = true,
            "--no-tray" => out.no_tray = true,
            "--device" => {
                let raw = iter
                    .next()
                    .ok_or_else(|| "missing selector after --device".to_owned())?;
                out.device_selector = Some(
                    validate_device_selector(&raw).map_err(|e| format!("invalid --device: {e}"))?,
                );
            }
            "--dump-hud-preview" => {
                let p = iter
                    .next()
                    .ok_or_else(|| "missing path after --dump-hud-preview".to_owned())?;
                out.dump_preview = Some(PathBuf::from(p));
            }
            "-h" | "--help" => out.show_help = true,
            "-V" | "--version" => out.show_version = true,
            other => {
                return Err(format!("unknown argument '{other}' (try --help)"));
            }
        }
    }

    if out.preview_update && !out.demo {
        return Err("--preview-update is only allowed with --demo".to_owned());
    }
    Ok(out)
}

#[must_use]
pub fn format_version_line() -> String {
    format!("supernova-gui {APP_VERSION}")
}

/// High-level phase displayed in the Update Modal and progress indicator.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum UpdatePhase {
    #[default]
    Idle,
    Checking,
    Installing,
    Restarting,
    Succeeded,
    Failed,
}

impl UpdatePhase {
    #[must_use]
    pub const fn is_busy(self) -> bool {
        matches!(self, Self::Checking | Self::Installing | Self::Restarting)
    }
}

/// Derived presentation model bound directly to `AppWindow` update properties.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UpdateUiView {
    pub pill_text: String,
    pub pill_update_available: bool,
    pub banner_visible: bool,
    pub banner_text: String,
    pub current_label: String,
    pub latest_label: String,
    pub origin_label: String,
    pub status_text: String,
    pub status_is_error: bool,
    pub install_allowed: bool,
    pub install_btn_text: String,
    pub release_url_allowed: bool,
    pub preserved_paths: Vec<String>,
}

#[must_use]
pub const fn format_origin_label(origin: InstallOrigin) -> &'static str {
    match origin {
        InstallOrigin::StandaloneUser => "User install (verified tarball)",
        InstallOrigin::GitWorkspace => "Git workspace (fast-forward + rebuild)",
        InstallOrigin::SystemPackage => "System package (managed by distro)",
        InstallOrigin::Local => "Local checkout (no allowlisted origin)",
    }
}

/// Returns `true` only when background startup auto-check should hit the network.
#[must_use]
pub const fn should_auto_check_on_start(
    demo: bool,
    preview_update: bool,
    auto_check_enabled: bool,
    disabled_by_env: bool,
) -> bool {
    !demo && !preview_update && auto_check_enabled && !disabled_by_env
}

/// Builds a deterministic, offline-only synthetic report for `--demo --preview-update`.
#[must_use]
pub fn build_preview_update_report(current_version: &str) -> UpdateCheckReport {
    let current = normalize_version_str(current_version);
    UpdateCheckReport {
        format: UPDATE_CHECK_FORMAT.to_owned(),
        repo: supernova_core::update::GITHUB_REPO.to_owned(),
        current_version: current,
        origin: InstallOrigin::StandaloneUser,
        auto_check_enabled: true,
        disabled_by_env: false,
        update_available: true,
        latest_version: Some(PREVIEW_UPDATE_VERSION.to_owned()),
        release_url: Some(RELEASE_PAGE_URL.to_owned()),
        asset_ready: true,
        asset_name: Some(expected_release_asset_name(PREVIEW_UPDATE_VERSION)),
        from_cache: false,
        checked_at_epoch_secs: None,
        status_note: Some(format!(
            "Preview mode (--demo --preview-update): simulated v{PREVIEW_UPDATE_VERSION}; installation is blocked."
        )),
        preserved_paths: default_preserved_paths_summary(),
    }
}

/// Checks whether a release URL passes the strict GitHub release allowlist before opening.
#[must_use]
pub fn validate_release_url_for_open(url: &str) -> Option<&str> {
    let trimmed = url.trim();
    if is_allowed_release_url(trimmed) {
        Some(trimmed)
    } else {
        None
    }
}

/// Evaluates whether one-click installation is permitted and returns a user-facing reason if not.
#[must_use]
pub fn update_install_block_reason(
    report: Option<&UpdateCheckReport>,
    preview_mode: bool,
    phase: UpdatePhase,
) -> Option<&'static str> {
    if preview_mode {
        return Some("Preview mode active — installation is disabled.");
    }
    if phase.is_busy() {
        return Some("Update operation in progress.");
    }
    let Some(rep) = report else {
        return Some("Check for updates first.");
    };
    if !rep.update_available {
        return Some("Already up to date.");
    }
    match rep.origin {
        InstallOrigin::SystemPackage => Some("Managed by system package manager (pacman/AUR)."),
        InstallOrigin::Local => Some("Local git checkout has no allowlisted GitHub origin."),
        InstallOrigin::StandaloneUser if !rep.asset_ready => {
            Some("Release archive + SHA256SUMS are not published yet.")
        }
        InstallOrigin::StandaloneUser | InstallOrigin::GitWorkspace => None,
    }
}

/// Derives all display strings and interaction guards for the pill, alert banner, and modal.
#[must_use]
pub fn derive_update_ui_view(
    current_version: &str,
    report: Option<&UpdateCheckReport>,
    dismissed_version: Option<&str>,
    preview_mode: bool,
    phase: UpdatePhase,
    phase_message: &str,
) -> UpdateUiView {
    let current = normalize_version_str(current_version);
    let latest_opt = report
        .and_then(|r| r.latest_version.as_deref())
        .map(normalize_version_str);
    let update_available = report.is_some_and(|r| r.update_available) && latest_opt.is_some();

    let pill_text = if let Some(ref latest) = latest_opt
        && update_available
    {
        format!("▲ v{latest}")
    } else {
        format!("App v{current}")
    };

    let dismissed_norm = dismissed_version.map(normalize_version_str);
    let dismissed_this_version = match (latest_opt.as_deref(), dismissed_norm.as_deref()) {
        (Some(latest), Some(dismissed)) => latest == dismissed,
        _ => false,
    };
    let banner_visible = update_available && !dismissed_this_version;
    let banner_text = match latest_opt.as_deref() {
        Some(latest) if update_available => {
            format!("▲ Update available: v{current} → v{latest} • Profiles & backups are preserved")
        }
        _ => String::new(),
    };

    let latest_label = match latest_opt.as_deref() {
        Some(latest) if update_available => format!("v{latest} (available)"),
        Some(latest) => format!("v{latest} (up to date)"),
        None => "Not checked yet".to_owned(),
    };

    let origin_label = report
        .map(|r| format_origin_label(r.origin))
        .unwrap_or("Unknown")
        .to_owned();

    let block_reason = update_install_block_reason(report, preview_mode, phase);
    let install_allowed = block_reason.is_none();

    let install_btn_text = match phase {
        UpdatePhase::Checking => "Checking…".to_owned(),
        UpdatePhase::Installing => "Installing…".to_owned(),
        UpdatePhase::Restarting => "Restarting…".to_owned(),
        _ if preview_mode => "Install (Preview)".to_owned(),
        _ => "Install Update & Restart".to_owned(),
    };

    let (status_text, status_is_error) = if !phase_message.is_empty() {
        (phase_message.to_owned(), phase == UpdatePhase::Failed)
    } else if let Some(reason) = block_reason {
        if let Some(note) = report.and_then(|r| r.status_note.as_deref()) {
            (note.to_owned(), false)
        } else {
            (reason.to_owned(), false)
        }
    } else {
        (
            "Ready: SHA-256 & ZERO-GL will be verified before atomic swap.".to_owned(),
            false,
        )
    };

    let release_url_allowed = report
        .and_then(|r| r.release_url.as_deref())
        .and_then(validate_release_url_for_open)
        .is_some();

    let preserved_paths = report
        .map(|r| r.preserved_paths.clone())
        .filter(|v| !v.is_empty())
        .unwrap_or_else(default_preserved_paths_summary);

    UpdateUiView {
        pill_text,
        pill_update_available: update_available,
        banner_visible,
        banner_text,
        current_label: format!("v{current}"),
        latest_label,
        origin_label,
        status_text,
        status_is_error,
        install_allowed,
        install_btn_text,
        release_url_allowed,
        preserved_paths,
    }
}

/// Resolves the on-disk path to re-exec after an atomic self-update.
/// Prefers `<install_dir>/supernova-gui` and strips Linux's `" (deleted)"` suffix from `current_exe`.
#[must_use]
pub fn resolve_restart_binary_path(
    install_dir: Option<&Path>,
    current_exe: Option<&Path>,
) -> Option<PathBuf> {
    if let Some(dir) = install_dir {
        let candidate = dir.join("supernova-gui");
        if candidate.is_absolute() {
            return Some(candidate);
        }
    }
    let exe = current_exe?;
    let raw = exe.to_string_lossy();
    let cleaned = raw.strip_suffix(" (deleted)").unwrap_or(&raw);
    let path = PathBuf::from(cleaned);
    if path.is_absolute() { Some(path) } else { None }
}

fn is_safe_regular_executable(path: &Path) -> bool {
    if !path.is_absolute() {
        return false;
    }
    let Ok(meta) = std::fs::symlink_metadata(path) else {
        return false;
    };
    meta.file_type().is_file() && (meta.permissions().mode() & 0o111) != 0
}

/// Opens an allowlisted GitHub release notes URL via `xdg-open` without a shell.
/// Preserves desktop session environment variables needed by Wayland/XDG handlers.
pub fn open_release_notes_url(url: &str) -> Result<(), String> {
    let valid = validate_release_url_for_open(url)
        .ok_or_else(|| "release URL is not in the GitHub allowlist".to_owned())?;
    let mut cmd = Command::new("xdg-open");
    cmd.arg(valid)
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .env_remove("LD_PRELOAD")
        .process_group(0);
    let mut child = cmd
        .spawn()
        .map_err(|e| format!("failed to launch xdg-open: {e}"))?;
    let _ = thread::Builder::new()
        .name("xdg-open-reaper".to_owned())
        .spawn(move || {
            let _ = child.wait();
        });
    Ok(())
}

/// Builds CLI arguments preserved when restarting `supernova-gui` after self-update.
#[must_use]
pub fn build_restart_args(device_selector: Option<&str>, no_tray: bool) -> Vec<String> {
    let mut args = Vec::new();
    if let Some(sel) = device_selector
        && !sel.is_empty()
    {
        args.push("--device".to_owned());
        args.push(sel.to_owned());
    }
    if no_tray {
        args.push("--no-tray".to_owned());
    }
    args
}

/// Launches the freshly installed `supernova-gui` binary detached after the old instance
/// has released its single-instance lock and HID handle.
pub fn spawn_restart_gui(
    bin: &Path,
    device_selector: Option<&str>,
    no_tray: bool,
) -> Result<(), String> {
    if !is_safe_regular_executable(bin) {
        return Err(format!(
            "refusing to restart non-executable or symlink path '{}'",
            bin.display()
        ));
    }
    let mut cmd = Command::new(bin);
    cmd.args(build_restart_args(device_selector, no_tray));
    cmd.stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .env_remove("LD_PRELOAD")
        .process_group(0);
    let mut child = cmd
        .spawn()
        .map_err(|e| format!("failed to restart '{}': {e}", bin.display()))?;
    let _ = thread::Builder::new()
        .name("restart-reaper".to_owned())
        .spawn(move || {
            let _ = child.wait();
        });
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn vec_args(items: &[&str]) -> Vec<String> {
        items.iter().map(|s| (*s).to_owned()).collect()
    }

    #[test]
    fn parse_cli_args_handles_version_preview_and_rejections() {
        let ver = parse_cli_args(vec_args(&["--version"])).expect("parse --version");
        assert!(ver.show_version);
        assert_eq!(
            format_version_line(),
            format!("supernova-gui {APP_VERSION}")
        );

        let v_short = parse_cli_args(vec_args(&["-V"])).expect("parse -V");
        assert!(v_short.show_version);

        let help = parse_cli_args(vec_args(&["-h"])).expect("parse -h");
        assert!(help.show_help);

        let preview = parse_cli_args(vec_args(&["--demo", "--preview-update", "--no-tray"]))
            .expect("demo + preview + no-tray");
        assert!(preview.demo);
        assert!(preview.preview_update);
        assert!(preview.no_tray);

        let rejected = parse_cli_args(vec_args(&["--preview-update"]));
        assert!(rejected.is_err(), "--preview-update must require --demo");

        assert!(parse_cli_args(vec_args(&["--device"])).is_err());
        assert!(parse_cli_args(vec_args(&["--unknown"])).is_err());
        assert!(parse_cli_args(vec_args(&["--dump-hud-preview"])).is_err());
    }

    #[test]
    fn should_auto_check_respects_demo_preview_pref_and_env() {
        assert!(should_auto_check_on_start(false, false, true, false));
        assert!(!should_auto_check_on_start(true, false, true, false));
        assert!(!should_auto_check_on_start(false, true, true, false));
        assert!(!should_auto_check_on_start(false, false, false, false));
        assert!(!should_auto_check_on_start(false, false, true, true));
        assert!(UpdatePhase::Checking.is_busy());
        assert!(UpdatePhase::Installing.is_busy());
        assert!(UpdatePhase::Restarting.is_busy());
        assert!(!UpdatePhase::Idle.is_busy());
        assert!(!UpdatePhase::Succeeded.is_busy());
        assert!(!UpdatePhase::Failed.is_busy());
        assert_ne!(
            format_origin_label(InstallOrigin::StandaloneUser),
            format_origin_label(InstallOrigin::SystemPackage)
        );
        assert_ne!(
            format_origin_label(InstallOrigin::GitWorkspace),
            format_origin_label(InstallOrigin::Local)
        );
        assert!(!format_origin_label(InstallOrigin::StandaloneUser).is_empty());
        assert!(!format_origin_label(InstallOrigin::SystemPackage).is_empty());
        assert!(!format_origin_label(InstallOrigin::GitWorkspace).is_empty());
        assert!(!format_origin_label(InstallOrigin::Local).is_empty());
    }

    #[test]
    fn derive_update_ui_view_covers_idle_available_dismissed_and_preview() {
        let idle = derive_update_ui_view("0.2.0", None, None, false, UpdatePhase::Idle, "");
        assert_eq!(idle.pill_text, "App v0.2.0");
        assert!(!idle.pill_update_available);
        assert!(!idle.banner_visible);
        assert!(!idle.install_allowed);
        assert!(!idle.release_url_allowed);
        assert_eq!(idle.current_label, "v0.2.0");
        assert_eq!(idle.latest_label, "Not checked yet");
        assert_eq!(idle.preserved_paths.len(), 2);

        let mut up_to_date = build_preview_update_report("0.2.0");
        up_to_date.update_available = false;
        up_to_date.latest_version = Some("0.2.0".to_owned());
        up_to_date.preserved_paths.clear();
        let utd = derive_update_ui_view(
            "0.2.0",
            Some(&up_to_date),
            None,
            false,
            UpdatePhase::Idle,
            "",
        );
        assert_eq!(utd.pill_text, "App v0.2.0");
        assert!(!utd.pill_update_available);
        assert!(!utd.banner_visible);
        assert!(utd.banner_text.is_empty());
        assert_eq!(utd.latest_label, "v0.2.0 (up to date)");
        assert_eq!(utd.preserved_paths.len(), 2);

        let rep = build_preview_update_report("0.3.0");
        let preview = derive_update_ui_view("0.3.0", Some(&rep), None, true, UpdatePhase::Idle, "");
        assert_eq!(preview.pill_text, "▲ v0.4.0");
        assert_eq!(preview.latest_label, "v0.4.0 (available)");
        assert!(preview.pill_update_available);
        assert!(preview.banner_visible);
        assert!(preview.banner_text.contains("v0.3.0 → v0.4.0"));
        assert!(
            preview
                .banner_text
                .contains("Profiles & backups are preserved")
        );
        assert!(!preview.install_allowed);
        assert_eq!(preview.install_btn_text, "Install (Preview)");
        assert!(preview.release_url_allowed);
        assert!(preview.status_text.contains("Preview mode"));

        // Dismiss hides banner while keeping pill highlighted (tolerating optional leading 'v').
        let dismissed = derive_update_ui_view(
            "0.3.0",
            Some(&rep),
            Some("v0.4.0"),
            false,
            UpdatePhase::Idle,
            "",
        );
        assert!(dismissed.pill_update_available);
        assert!(!dismissed.banner_visible);
        assert!(dismissed.install_allowed);
        assert_eq!(dismissed.install_btn_text, "Install Update & Restart");

        // Different dismissed version keeps banner visible.
        let not_dismissed = derive_update_ui_view(
            "0.2.0",
            Some(&rep),
            Some("0.2.9"),
            false,
            UpdatePhase::Idle,
            "",
        );
        assert!(not_dismissed.banner_visible);

        // Busy phases block concurrent install and update button text.
        let checking = derive_update_ui_view(
            "0.2.0",
            Some(&rep),
            None,
            false,
            UpdatePhase::Checking,
            "Checking…",
        );
        assert!(!checking.install_allowed);
        assert_eq!(checking.install_btn_text, "Checking…");

        let busy = derive_update_ui_view(
            "0.2.0",
            Some(&rep),
            None,
            false,
            UpdatePhase::Installing,
            "Downloading & verifying…",
        );
        assert!(!busy.install_allowed);
        assert_eq!(busy.install_btn_text, "Installing…");
        assert_eq!(busy.status_text, "Downloading & verifying…");
        assert!(!busy.status_is_error);

        let restarting = derive_update_ui_view(
            "0.2.0",
            Some(&rep),
            None,
            false,
            UpdatePhase::Restarting,
            "Restarting…",
        );
        assert!(!restarting.install_allowed);
        assert_eq!(restarting.install_btn_text, "Restarting…");

        // Failed phase flags error color.
        let failed = derive_update_ui_view(
            "0.2.0",
            Some(&rep),
            None,
            false,
            UpdatePhase::Failed,
            "checksum mismatch",
        );
        assert!(failed.status_is_error);
        assert_eq!(failed.status_text, "checksum mismatch");
    }

    #[test]
    fn install_block_reason_enforces_origin_and_asset_guards() {
        let mut rep = build_preview_update_report("0.2.0");
        assert_eq!(
            update_install_block_reason(Some(&rep), false, UpdatePhase::Idle),
            None
        );

        rep.asset_ready = false;
        assert!(update_install_block_reason(Some(&rep), false, UpdatePhase::Idle).is_some());

        rep.origin = InstallOrigin::GitWorkspace;
        assert_eq!(
            update_install_block_reason(Some(&rep), false, UpdatePhase::Idle),
            None
        );

        rep.origin = InstallOrigin::SystemPackage;
        assert!(
            update_install_block_reason(Some(&rep), false, UpdatePhase::Idle)
                .is_some_and(|m| m.contains("package manager"))
        );

        rep.origin = InstallOrigin::Local;
        assert!(update_install_block_reason(Some(&rep), false, UpdatePhase::Idle).is_some());

        rep.origin = InstallOrigin::StandaloneUser;
        rep.asset_ready = true;
        rep.update_available = false;
        assert_eq!(
            update_install_block_reason(Some(&rep), false, UpdatePhase::Idle),
            Some("Already up to date.")
        );
    }

    #[test]
    fn resolve_restart_path_and_url_allowlist_work() {
        assert_eq!(
            resolve_restart_binary_path(
                Some(Path::new("/home/u/.local/bin")),
                Some(Path::new("/old/supernova-gui (deleted)"))
            ),
            Some(PathBuf::from("/home/u/.local/bin/supernova-gui"))
        );
        assert_eq!(
            resolve_restart_binary_path(
                None,
                Some(Path::new("/home/u/.local/bin/supernova-gui (deleted)"))
            ),
            Some(PathBuf::from("/home/u/.local/bin/supernova-gui"))
        );
        assert_eq!(
            resolve_restart_binary_path(Some(Path::new("relative/dir")), None),
            None
        );
        assert_eq!(
            resolve_restart_binary_path(None, Some(Path::new("relative/supernova-gui"))),
            None
        );
        assert_eq!(
            validate_release_url_for_open(RELEASE_PAGE_URL),
            Some(RELEASE_PAGE_URL)
        );
        assert_eq!(
            validate_release_url_for_open("https://evil.example/release"),
            None
        );
        assert_eq!(validate_release_url_for_open("file:///etc/passwd"), None);
    }

    #[test]
    fn build_restart_args_preserves_device_and_no_tray() {
        assert!(build_restart_args(None, false).is_empty());
        assert!(build_restart_args(Some(""), false).is_empty());
        assert_eq!(build_restart_args(Some(""), true), vec_args(&["--no-tray"]));
        assert_eq!(
            build_restart_args(Some("1"), false),
            vec_args(&["--device", "1"])
        );
        assert_eq!(build_restart_args(None, true), vec_args(&["--no-tray"]));
        assert_eq!(
            build_restart_args(Some("hidraw0"), true),
            vec_args(&["--device", "hidraw0", "--no-tray"])
        );
    }
}
