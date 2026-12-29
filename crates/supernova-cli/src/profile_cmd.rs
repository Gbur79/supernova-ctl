//! `supernova-ctl profile <list|match|watch>` — opt-in RAM-only gaming profiles.
//!
//! Never spawns a background daemon implicitly, never logs raw `/proc/<pid>/cmdline`,
//! yields immediately on `DeviceBusy`, and restores the captured baseline RAM profile
//! on game exit or `SIGINT`/`SIGTERM`.

use std::fmt::Write as _;
use std::sync::atomic::Ordering;
use std::time::Duration;
use supernova_core::error::CoreError;
use supernova_core::fleet::{FleetRegistry, ensure_device_fw_writable, resolve_target};
use supernova_core::ops::install_interrupt_handler;
use supernova_core::profiles::{
    DEFAULT_POLL_INTERVAL_SECS, MatchedProfile, ProfileConfig, ProfileSwitchState, SwitchAction,
    apply_switch_step, match_profiles_in_proc, sleep_interruptible, validate_poll_interval_secs,
};
use supernova_core::snapshot::load_backup_json;
use supernova_core::transport::{DEFAULT_TIMEOUT, HidrawTransport, discover_devices};

use crate::{force_unverified_fw, selected_device};

const PROFILE_USAGE: &str = "usage: supernova-ctl profile <list|match|watch> [...]";
const PROFILE_WATCH_USAGE: &str =
    "usage: supernova-ctl profile watch [--interval <2..=3>] [--once] [--json]";

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct ProfileWatchArgs {
    interval_secs: u64,
    once: bool,
    json: bool,
}

fn parse_profile_watch_args(args: &[String]) -> Result<ProfileWatchArgs, CoreError> {
    let mut interval_secs = DEFAULT_POLL_INTERVAL_SECS;
    let mut once = false;
    let mut json = false;
    let mut iter = args.iter();
    while let Some(arg) = iter.next() {
        match arg.as_str() {
            "--json" => json = true,
            "--once" => once = true,
            "--interval" => {
                let raw = iter.next().ok_or_else(|| CoreError::InvalidValue {
                    field: "profile watch",
                    detail: format!("missing value after --interval ({PROFILE_WATCH_USAGE})"),
                })?;
                let parsed = raw.parse::<u64>().map_err(|_| CoreError::InvalidValue {
                    field: "interval",
                    detail: format!("invalid integer '{raw}' ({PROFILE_WATCH_USAGE})"),
                })?;
                interval_secs = validate_poll_interval_secs(parsed)?;
            }
            other => {
                return Err(CoreError::InvalidValue {
                    field: "profile watch",
                    detail: format!("unexpected argument '{other}' ({PROFILE_WATCH_USAGE})"),
                });
            }
        }
    }
    Ok(ProfileWatchArgs {
        interval_secs,
        once,
        json,
    })
}

fn format_profile_list_text(cfg: &ProfileConfig) -> String {
    if cfg.profiles.is_empty() {
        return format!(
            "No gaming profiles configured (create {}).\n",
            ProfileConfig::default_path().display()
        );
    }
    let mut out = String::new();
    for p in &cfg.profiles {
        let status = if p.enabled { "enabled" } else { "disabled" };
        let backup_state = if p.backup.is_file() { "ok" } else { "missing" };
        let _ = writeln!(
            out,
            "{}\t{}\tpriority={}\t{}\tmatchers={}\tbackup={}",
            p.id,
            p.name,
            p.priority,
            status,
            p.match_args.len(),
            backup_state
        );
    }
    out
}

fn format_profile_match_text(matched: Option<&MatchedProfile>) -> String {
    match matched {
        Some(m) => format!(
            "matched: {} ({}) priority={} pid={}\n",
            m.id, m.name, m.priority, m.matched_pid
        ),
        None => "matched: none\n".to_owned(),
    }
}

fn open_device_nonblocking() -> Result<HidrawTransport, CoreError> {
    let fleet = FleetRegistry::load_default()?;
    let devs = discover_devices()?;
    let target = resolve_target(&devs, selected_device(), &fleet)?.clone();
    let mut link =
        HidrawTransport::open_with_lock_timeout(target, DEFAULT_TIMEOUT, Duration::ZERO)?;
    ensure_device_fw_writable(&mut link, force_unverified_fw())?;
    Ok(link)
}

fn emit_action(action: &SwitchAction, json: bool) {
    if json {
        if let Ok(line) = serde_json::to_string(action) {
            println!("{line}");
        }
        return;
    }
    match action {
        SwitchAction::Unchanged => {}
        SwitchAction::Applied {
            profile_id,
            profile_name,
            changed_blocks,
        } => {
            println!(
                "profile applied (RAM-only): {profile_id} ({profile_name}), changed={changed_blocks}"
            );
        }
        SwitchAction::RestoredBaseline { changed_blocks } => {
            println!("profile restored baseline (RAM-only): changed={changed_blocks}");
        }
        SwitchAction::SkippedBusy {
            target_profile_id,
            waited_ms,
        } => {
            let label = target_profile_id.as_deref().unwrap_or("baseline");
            eprintln!("profile switch deferred (device busy, waited {waited_ms} ms): {label}");
        }
    }
}

pub fn cmd_profile(args: &[String]) -> Result<(), CoreError> {
    let Some(sub) = args.first().map(String::as_str) else {
        return Err(CoreError::InvalidValue {
            field: "profile",
            detail: PROFILE_USAGE.to_owned(),
        });
    };
    match sub {
        "list" => cmd_profile_list(&args[1..]),
        "match" => cmd_profile_match(&args[1..]),
        "watch" => cmd_profile_watch(&args[1..]),
        "help" | "-h" | "--help" => {
            println!("{PROFILE_USAGE}\n  {PROFILE_WATCH_USAGE}");
            Ok(())
        }
        other => Err(CoreError::InvalidValue {
            field: "profile",
            detail: format!("unknown subcommand '{other}' ({PROFILE_USAGE})"),
        }),
    }
}

fn cmd_profile_list(args: &[String]) -> Result<(), CoreError> {
    let (json, rest) = crate::strip_json_flag(args);
    if let Some(extra) = rest.first() {
        return Err(CoreError::InvalidValue {
            field: "profile list",
            detail: format!("unexpected argument '{extra}'"),
        });
    }
    let cfg = ProfileConfig::load_default()?;
    if json {
        let rows: Vec<serde_json::Value> = cfg
            .profiles
            .iter()
            .map(|p| {
                serde_json::json!({
                    "id": p.id,
                    "name": p.name,
                    "enabled": p.enabled,
                    "priority": p.priority,
                    "matcher_count": p.match_args.len(),
                    "backup_exists": p.backup.is_file(),
                })
            })
            .collect();
        println!(
            "{}",
            serde_json::json!({
                "format": cfg.format,
                "config_path": ProfileConfig::default_path(),
                "profiles": rows,
            })
        );
    } else {
        print!("{}", format_profile_list_text(&cfg));
    }
    Ok(())
}

fn cmd_profile_match(args: &[String]) -> Result<(), CoreError> {
    let (json, rest) = crate::strip_json_flag(args);
    if let Some(extra) = rest.first() {
        return Err(CoreError::InvalidValue {
            field: "profile match",
            detail: format!("unexpected argument '{extra}'"),
        });
    }
    let cfg = ProfileConfig::load_default()?;
    let matched = match_profiles_in_proc(&cfg)?;
    if json {
        println!(
            "{}",
            serde_json::json!({
                "matched": matched,
            })
        );
    } else {
        print!("{}", format_profile_match_text(matched.as_ref()));
    }
    Ok(())
}

fn cmd_profile_watch(args: &[String]) -> Result<(), CoreError> {
    let opts = parse_profile_watch_args(args)?;
    let cfg = ProfileConfig::load_default()?;
    let interrupted = install_interrupt_handler()?;
    let interval = Duration::from_secs(opts.interval_secs);
    let mut state = ProfileSwitchState::default();
    let mut last_err: Option<String> = None;

    loop {
        let matched = match_profiles_in_proc(&cfg)?;
        match apply_switch_step(
            &cfg,
            &mut state,
            matched.as_ref(),
            load_backup_json,
            open_device_nonblocking,
        ) {
            Ok(action) => {
                last_err = None;
                emit_action(&action, opts.json);
            }
            Err(err) if opts.once => return Err(err),
            Err(err) => {
                let msg = err.to_string();
                if last_err.as_deref() != Some(msg.as_str()) {
                    eprintln!("profile switch error (will retry): {msg}");
                    last_err = Some(msg);
                }
            }
        }
        if opts.once || interrupted.load(Ordering::Relaxed) {
            break;
        }
        sleep_interruptible(interval, interrupted);
    }

    if !opts.once && state.has_baseline() {
        match apply_switch_step(
            &cfg,
            &mut state,
            None,
            load_backup_json,
            open_device_nonblocking,
        ) {
            Ok(action) => emit_action(&action, opts.json),
            Err(err) => eprintln!("profile exit baseline restore skipped: {err}"),
        }
    }
    Ok(())
}

#[cfg(test)]
#[expect(clippy::unwrap_used, reason = "unit test module")]
mod tests {
    use super::*;
    use std::path::PathBuf;
    use supernova_core::profiles::{GameProfile, PROFILES_FORMAT};

    fn s(items: &[&str]) -> Vec<String> {
        items.iter().map(|i| (*i).to_owned()).collect()
    }

    #[test]
    fn parse_profile_watch_args_enforces_interval_bounds_and_flags() {
        let d = parse_profile_watch_args(&[]).unwrap();
        assert_eq!(d.interval_secs, 2);
        assert!(!d.once);
        assert!(!d.json);

        let custom =
            parse_profile_watch_args(&s(&["--interval", "3", "--once", "--json"])).unwrap();
        assert_eq!(custom.interval_secs, 3);
        assert!(custom.once);
        assert!(custom.json);

        assert!(parse_profile_watch_args(&s(&["--interval", "1"])).is_err());
        assert!(parse_profile_watch_args(&s(&["--interval", "4"])).is_err());
        assert!(parse_profile_watch_args(&s(&["--interval", "abc"])).is_err());
        assert!(parse_profile_watch_args(&s(&["--interval"])).is_err());
        assert!(parse_profile_watch_args(&s(&["--unknown"])).is_err());
    }

    #[test]
    fn format_helpers_emit_safe_metadata_without_matchers_or_cmdline() {
        let empty = ProfileConfig::default();
        assert!(format_profile_list_text(&empty).contains("No gaming profiles configured"));

        let cfg = ProfileConfig {
            format: PROFILES_FORMAT.to_owned(),
            profiles: vec![GameProfile {
                id: "fps".to_owned(),
                name: "FPS Mode".to_owned(),
                enabled: true,
                priority: 10,
                match_args: vec!["--secret-launch-arg".to_owned()],
                backup: PathBuf::from("/nonexistent-profile-backup.json"),
            }],
        };
        let list_txt = format_profile_list_text(&cfg);
        assert!(
            list_txt.contains("fps\tFPS Mode\tpriority=10\tenabled\tmatchers=1\tbackup=missing")
        );
        assert!(!list_txt.contains("secret-launch-arg"));

        assert_eq!(format_profile_match_text(None), "matched: none\n");
        let m = MatchedProfile {
            id: "fps".to_owned(),
            name: "FPS Mode".to_owned(),
            priority: 10,
            matched_pid: 4242,
        };
        assert_eq!(
            format_profile_match_text(Some(&m)),
            "matched: fps (FPS Mode) priority=10 pid=4242\n"
        );
    }
}
