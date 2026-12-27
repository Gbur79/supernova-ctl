//! CLI subcommands for checking, installing, and configuring `supernova-ctl` self-updates.

use std::path::Path;

use supernova_core::error::CoreError;
use supernova_core::update::{
    UpdateCheckReport, UpdateInstallReport, UpdatePrefs, check_for_updates, default_prefs_path,
    execute_update, write_update_prefs_at,
};

#[derive(Debug, Clone, PartialEq, Eq)]
enum UpdateSubcmd {
    Check { json: bool, refresh: bool },
    Install { json: bool, dry_run: bool },
    AutoCheck { json: bool, enabled: bool },
}

fn parse_update_args(args: &[String]) -> Result<UpdateSubcmd, CoreError> {
    let sub = args.first().map_or("check", String::as_str);
    let rest = args.get(1..).unwrap_or(&[]);
    match sub {
        "check" => parse_check_args(rest),
        "install" => parse_install_args(rest),
        "auto-check" => parse_auto_check_args(rest),
        other => Err(CoreError::InvalidValue {
            field: "update",
            detail: format!("unknown subcommand '{other}' (expected check|install|auto-check)"),
        }),
    }
}

fn parse_check_args(args: &[String]) -> Result<UpdateSubcmd, CoreError> {
    let mut json = false;
    let mut refresh = false;
    for a in args {
        match a.as_str() {
            "--json" => json = true,
            "--refresh" => refresh = true,
            other => {
                return Err(CoreError::InvalidValue {
                    field: "update check",
                    detail: format!("unexpected argument '{other}'"),
                });
            }
        }
    }
    Ok(UpdateSubcmd::Check { json, refresh })
}

fn parse_install_args(args: &[String]) -> Result<UpdateSubcmd, CoreError> {
    let mut json = false;
    let mut dry_run = false;
    for a in args {
        match a.as_str() {
            "--json" => json = true,
            "--dry-run" => dry_run = true,
            other => {
                return Err(CoreError::InvalidValue {
                    field: "update install",
                    detail: format!("unexpected argument '{other}'"),
                });
            }
        }
    }
    Ok(UpdateSubcmd::Install { json, dry_run })
}

fn parse_auto_check_args(args: &[String]) -> Result<UpdateSubcmd, CoreError> {
    let mut json = false;
    let mut value: Option<bool> = None;
    for a in args {
        match a.as_str() {
            "--json" => json = true,
            "on" | "true" | "enable" => value = Some(true),
            "off" | "false" | "disable" => value = Some(false),
            other => {
                return Err(CoreError::InvalidValue {
                    field: "update auto-check",
                    detail: format!("expected on|off, got '{other}'"),
                });
            }
        }
    }
    let Some(enabled) = value else {
        return Err(CoreError::InvalidValue {
            field: "update auto-check",
            detail: "missing value (expected on|off)".to_owned(),
        });
    };
    Ok(UpdateSubcmd::AutoCheck { json, enabled })
}

fn format_check_output(report: &UpdateCheckReport, json: bool) -> Result<String, CoreError> {
    if json {
        return Ok(serde_json::to_string_pretty(report)?);
    }
    let mut lines = Vec::new();
    lines.push(format!("current:  v{}", report.current_version));
    lines.push(format!("origin:   {}", report.origin.label()));
    if let Some(latest) = &report.latest_version {
        let state = if report.update_available {
            "UPDATE AVAILABLE"
        } else {
            "up to date"
        };
        lines.push(format!(
            "latest:   v{latest} ({state}{})",
            if report.from_cache { ", cached" } else { "" }
        ));
        if report.update_available {
            lines.push(format!(
                "assets:   {}",
                if report.asset_ready {
                    report.asset_name.as_deref().unwrap_or("ready")
                } else {
                    "not published yet for this release"
                }
            ));
            if let Some(url) = &report.release_url {
                lines.push(format!("release:  {url}"));
            }
        }
    } else {
        lines.push("latest:   unknown".to_owned());
    }
    if let Some(note) = &report.status_note {
        lines.push(format!("note:     {note}"));
    }
    lines.push(format!("preserve: {}", report.preserved_paths.join(", ")));
    Ok(lines.join("\n"))
}

fn format_install_output(report: &UpdateInstallReport, json: bool) -> Result<String, CoreError> {
    if json {
        return Ok(serde_json::to_string_pretty(report)?);
    }
    let mut lines = Vec::new();
    lines.push(report.message.clone());
    if let Some(rb) = &report.rollback_dir {
        lines.push(format!("rollback: {rb}"));
    }
    lines.push(format!("preserve: {}", report.preserved_paths.join(", ")));
    Ok(lines.join("\n"))
}

fn format_auto_check_output(enabled: bool, path: &Path, json: bool) -> String {
    if json {
        serde_json::json!({
            "auto_check": enabled,
            "path": path.display().to_string(),
        })
        .to_string()
    } else {
        format!(
            "auto_check: {} ({})",
            if enabled { "on" } else { "off" },
            path.display()
        )
    }
}

pub fn cmd_update(args: &[String]) -> Result<(), CoreError> {
    match parse_update_args(args)? {
        UpdateSubcmd::Check { json, refresh } => {
            let (report, _) = check_for_updates(env!("CARGO_PKG_VERSION"), refresh);
            println!("{}", format_check_output(&report, json)?);
            Ok(())
        }
        UpdateSubcmd::Install { json, dry_run } => {
            let report = execute_update(env!("CARGO_PKG_VERSION"), dry_run)
                .map_err(|e| CoreError::Update(e.to_string()))?;
            println!("{}", format_install_output(&report, json)?);
            Ok(())
        }
        UpdateSubcmd::AutoCheck { json, enabled } => {
            let path = default_prefs_path();
            let prefs = UpdatePrefs {
                auto_check: enabled,
            };
            write_update_prefs_at(&path, &prefs).map_err(|e| CoreError::Update(e.to_string()))?;
            println!("{}", format_auto_check_output(enabled, &path, json));
            Ok(())
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use supernova_core::update::{
        GITHUB_REPO, InstallOrigin, RELEASE_PAGE_URL, UPDATE_CHECK_FORMAT,
        default_preserved_paths_summary,
    };

    fn vec_args(items: &[&str]) -> Vec<String> {
        items.iter().map(|s| (*s).to_owned()).collect()
    }

    fn sample_check_report() -> UpdateCheckReport {
        UpdateCheckReport {
            format: UPDATE_CHECK_FORMAT.to_owned(),
            repo: GITHUB_REPO.to_owned(),
            current_version: "0.2.0".to_owned(),
            origin: InstallOrigin::StandaloneUser,
            auto_check_enabled: true,
            disabled_by_env: false,
            update_available: true,
            latest_version: Some("0.3.0".to_owned()),
            release_url: Some(RELEASE_PAGE_URL.to_owned()),
            asset_ready: true,
            asset_name: Some("supernova-ctl-v0.3.0-x86_64-linux.tar.gz".to_owned()),
            from_cache: true,
            checked_at_epoch_secs: Some(1_700_000_000),
            status_note: Some("cached check".to_owned()),
            preserved_paths: default_preserved_paths_summary(),
        }
    }

    fn sample_install_report() -> UpdateInstallReport {
        UpdateInstallReport {
            format: "supernova-update-install/1".to_owned(),
            current_version: "0.2.0".to_owned(),
            target_version: "0.3.0".to_owned(),
            origin: InstallOrigin::StandaloneUser,
            dry_run: true,
            installed: false,
            install_dir: Some("/home/user/.local/bin".to_owned()),
            rollback_dir: Some("/home/user/.local/state/supernova-ctl/rollback/v0.2.0".to_owned()),
            message: "dry run verified".to_owned(),
            preserved_paths: default_preserved_paths_summary(),
        }
    }

    #[test]
    fn parse_update_args_defaults_and_covers_all_subcommands() {
        assert_eq!(
            parse_update_args(&[]).expect("empty args default to check"),
            UpdateSubcmd::Check {
                json: false,
                refresh: false
            }
        );
        assert_eq!(
            parse_update_args(&vec_args(&["check"])).expect("bare check"),
            UpdateSubcmd::Check {
                json: false,
                refresh: false
            }
        );
        assert_eq!(
            parse_update_args(&vec_args(&["check", "--json", "--refresh"]))
                .expect("check json refresh"),
            UpdateSubcmd::Check {
                json: true,
                refresh: true
            }
        );
        assert_eq!(
            parse_update_args(&vec_args(&["install"])).expect("bare install"),
            UpdateSubcmd::Install {
                json: false,
                dry_run: false
            }
        );
        assert_eq!(
            parse_update_args(&vec_args(&["install", "--json", "--dry-run"]))
                .expect("install json dry-run"),
            UpdateSubcmd::Install {
                json: true,
                dry_run: true
            }
        );
        for on in ["on", "true", "enable"] {
            assert_eq!(
                parse_update_args(&vec_args(&["auto-check", on, "--json"])).expect("auto-check on"),
                UpdateSubcmd::AutoCheck {
                    json: true,
                    enabled: true
                }
            );
        }
        for off in ["off", "false", "disable"] {
            assert_eq!(
                parse_update_args(&vec_args(&["auto-check", off])).expect("auto-check off"),
                UpdateSubcmd::AutoCheck {
                    json: false,
                    enabled: false
                }
            );
        }
    }

    #[test]
    fn parse_update_args_rejects_invalid_inputs() {
        assert!(parse_update_args(&vec_args(&["bogus"])).is_err());
        assert!(parse_update_args(&vec_args(&[""])).is_err());
        assert!(parse_update_args(&vec_args(&["check", "--dry-run"])).is_err());
        assert!(parse_update_args(&vec_args(&["install", "--refresh"])).is_err());
        assert!(parse_update_args(&vec_args(&["auto-check"])).is_err());
        assert!(parse_update_args(&vec_args(&["auto-check", "--json"])).is_err());
        assert!(parse_update_args(&vec_args(&["auto-check", "maybe"])).is_err());
    }

    #[test]
    fn format_check_output_serializes_json_and_all_text_branches() {
        let rep = sample_check_report();
        let json = format_check_output(&rep, true).expect("check json");
        let parsed: serde_json::Value = serde_json::from_str(&json).expect("valid check json");
        assert_eq!(parsed["format"], UPDATE_CHECK_FORMAT);
        assert_eq!(parsed["current_version"], "0.2.0");
        assert_eq!(parsed["latest_version"], "0.3.0");
        assert_eq!(parsed["update_available"], true);
        assert_eq!(parsed["asset_ready"], true);
        assert_eq!(
            parsed["asset_name"],
            "supernova-ctl-v0.3.0-x86_64-linux.tar.gz"
        );
        assert_eq!(parsed["from_cache"], true);
        assert_eq!(parsed["release_url"], RELEASE_PAGE_URL);
        assert_eq!(parsed["status_note"], "cached check");
        assert_eq!(parsed["preserved_paths"].as_array().map(Vec::len), Some(2));

        let text = format_check_output(&rep, false).expect("check text");
        assert!(text.contains("current:  v0.2.0"));
        assert!(text.contains("UPDATE AVAILABLE"));
        assert!(text.contains(", cached"));
        assert!(text.contains("supernova-ctl-v0.3.0-x86_64-linux.tar.gz"));
        assert!(text.contains(&format!("release:  {RELEASE_PAGE_URL}")));
        assert!(text.contains("note:     cached check"));
        assert!(text.contains("preserve: "));

        let mut no_asset_name = rep.clone();
        no_asset_name.asset_name = None;
        no_asset_name.release_url = None;
        no_asset_name.from_cache = false;
        no_asset_name.status_note = None;
        let t_ready = format_check_output(&no_asset_name, false).expect("ready fallback text");
        assert!(t_ready.contains("assets:   ready"));
        assert!(!t_ready.contains(", cached"));
        assert!(!t_ready.contains("release:"));
        assert!(!t_ready.contains("note:"));

        let mut not_ready = rep.clone();
        not_ready.asset_ready = false;
        let t_missing = format_check_output(&not_ready, false).expect("missing asset text");
        assert!(t_missing.contains("not published yet for this release"));

        let mut up_to_date = rep.clone();
        up_to_date.update_available = false;
        up_to_date.latest_version = Some("0.2.0".to_owned());
        let t_utd = format_check_output(&up_to_date, false).expect("up to date text");
        assert!(t_utd.contains("up to date"));
        assert!(!t_utd.contains("assets:"));

        let mut unknown = rep;
        unknown.update_available = false;
        unknown.latest_version = None;
        let t_unk = format_check_output(&unknown, false).expect("unknown latest text");
        assert!(t_unk.contains("latest:   unknown"));
    }

    #[test]
    fn format_install_and_auto_check_outputs_cover_json_and_text() {
        let rep = sample_install_report();
        let json = format_install_output(&rep, true).expect("install json");
        let parsed: serde_json::Value = serde_json::from_str(&json).expect("valid install json");
        assert_eq!(parsed["format"], "supernova-update-install/1");
        assert_eq!(parsed["current_version"], "0.2.0");
        assert_eq!(parsed["target_version"], "0.3.0");
        assert_eq!(parsed["dry_run"], true);
        assert_eq!(parsed["installed"], false);
        assert_eq!(parsed["message"], "dry run verified");
        assert_eq!(
            parsed["rollback_dir"],
            "/home/user/.local/state/supernova-ctl/rollback/v0.2.0"
        );

        let text = format_install_output(&rep, false).expect("install text");
        assert!(text.contains("dry run verified"));
        assert!(text.contains("rollback: /home/user/.local/state/supernova-ctl/rollback/v0.2.0"));
        assert!(text.contains("preserve: "));

        let mut no_rb = rep;
        no_rb.rollback_dir = None;
        let text_no_rb = format_install_output(&no_rb, false).expect("install text no rollback");
        assert!(!text_no_rb.contains("rollback:"));

        let path = Path::new("/tmp/supernova/update-prefs.json");
        let ac_on_json = format_auto_check_output(true, path, true);
        let ac_on_val: serde_json::Value =
            serde_json::from_str(&ac_on_json).expect("valid auto-check json");
        assert_eq!(ac_on_val["auto_check"], true);
        assert_eq!(ac_on_val["path"], "/tmp/supernova/update-prefs.json");

        let ac_off_json = format_auto_check_output(false, path, true);
        let ac_off_val: serde_json::Value =
            serde_json::from_str(&ac_off_json).expect("valid auto-check off json");
        assert_eq!(ac_off_val["auto_check"], false);

        let ac_on_text = format_auto_check_output(true, path, false);
        assert_eq!(
            ac_on_text,
            "auto_check: on (/tmp/supernova/update-prefs.json)"
        );
        let ac_off_text = format_auto_check_output(false, path, false);
        assert_eq!(
            ac_off_text,
            "auto_check: off (/tmp/supernova/update-prefs.json)"
        );
    }
}
