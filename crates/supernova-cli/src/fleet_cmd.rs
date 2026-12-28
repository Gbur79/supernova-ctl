//! `supernova-ctl fleet` subcommand group: list, status (Waybar-ready JSON), and alias CRUD.

use std::collections::BTreeSet;
use std::path::{Path, PathBuf};
use std::time::Duration;
use supernova_core::error::CoreError;
use supernova_core::fleet::{
    FirmwareCompat, FleetEntry, FleetRegistry, entry_mac_hex, evaluate_fw_compat, format_rgb_hex,
    parse_mac_str, parse_rgb_hex, resolve_target, validate_slot,
};
use supernova_core::ipc::{CLI_LOCK_TIMEOUT, DeviceSummary};
use supernova_core::model::format_mac;
use supernova_core::snapshot::{BackupFile, load_backup_json, read_snapshot, read_status};
use supernova_core::sync::{SyncSection, parse_sync_sections, sync_device, validate_sync_source};
use supernova_core::transport::{
    AltModeDevice, DEFAULT_TIMEOUT, DiscoveredDevice, HidrawTransport, discover_alt_mode_devices,
    discover_devices,
};
use supernova_core::usb_env::{ForeignUsbDevice, IdentityConfidence, scan_usb_devices_at};

use crate::{force_unverified_fw, open_device, strip_json_flag};

#[derive(Debug, Clone)]
struct FleetListRow {
    hidraw_path: String,
    mode: String,
    alias: Option<String>,
    usb_serial: Option<String>,
    hid_uniq: Option<String>,
    pad_mac: Option<String>,
    pad_fw: Option<String>,
    dongle_mac: Option<String>,
    dongle_fw: Option<String>,
    battery_percent: Option<u8>,
    charging: bool,
    busy: bool,
    fw_compat: Option<FirmwareCompat>,
    panel_color: Option<String>,
    confidence: Option<IdentityConfidence>,
    bcd_device: Option<String>,
    sysfs_path: Option<String>,
}

impl FleetListRow {
    fn to_json(&self) -> serde_json::Value {
        let mut map = serde_json::Map::new();
        map.insert("hidraw_path".to_owned(), self.hidraw_path.clone().into());
        map.insert("mode".to_owned(), self.mode.clone().into());
        if let Some(ref v) = self.alias {
            map.insert("alias".to_owned(), v.clone().into());
        }
        if let Some(ref v) = self.usb_serial {
            map.insert("usb_serial".to_owned(), v.clone().into());
        }
        if let Some(ref v) = self.hid_uniq {
            map.insert("hid_uniq".to_owned(), v.clone().into());
        }
        if let Some(ref v) = self.pad_mac {
            map.insert("pad_mac".to_owned(), v.clone().into());
        }
        if let Some(ref v) = self.pad_fw {
            map.insert("pad_fw".to_owned(), v.clone().into());
        }
        if let Some(ref v) = self.dongle_mac {
            map.insert("dongle_mac".to_owned(), v.clone().into());
        }
        if let Some(ref v) = self.dongle_fw {
            map.insert("dongle_fw".to_owned(), v.clone().into());
        }
        if let Some(v) = self.battery_percent {
            map.insert("battery_percent".to_owned(), v.into());
        }
        map.insert("charging".to_owned(), self.charging.into());
        map.insert("busy".to_owned(), self.busy.into());
        if let Some(v) = self.fw_compat {
            map.insert("fw_compat".to_owned(), v.as_str().into());
        }
        if let Some(ref v) = self.panel_color {
            map.insert("panel_color".to_owned(), v.clone().into());
        }
        if let Some(v) = self.confidence {
            map.insert("confidence".to_owned(), v.as_str().into());
        }
        if let Some(ref v) = self.bcd_device {
            map.insert("bcd_device".to_owned(), v.clone().into());
        }
        if let Some(ref v) = self.sysfs_path {
            map.insert("sysfs_path".to_owned(), v.clone().into());
        }
        serde_json::Value::Object(map)
    }
}

/// Returns foreign USB devices from sysfs that are not already represented in `alt`.
/// Preserves hidraw-less devices (e.g. `hid-playstation` `-71` or `057e:2009` boot-probe).
fn filter_unmatched_foreign_usb<'a>(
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

pub fn cmd_fleet(args: &[String]) -> Result<(), CoreError> {
    let Some(sub) = args.first().map(String::as_str) else {
        return cmd_fleet_list(&[]);
    };
    match sub {
        "list" => cmd_fleet_list(&args[1..]),
        "status" => cmd_fleet_status(&args[1..]),
        "alias" => cmd_fleet_alias(&args[1..]),
        "sync" => cmd_fleet_sync(&args[1..]),
        other => Err(CoreError::InvalidValue {
            field: "fleet subcommand",
            detail: format!("unknown fleet subcommand '{other}' (expected list|status|alias|sync)"),
        }),
    }
}

fn collect_fleet_rows() -> Result<Vec<FleetListRow>, CoreError> {
    let fleet = FleetRegistry::load_default()?;
    let xinput = discover_devices()?;
    let alt = discover_alt_mode_devices();
    let (_, foreign_usb) = scan_usb_devices_at(
        Path::new("/sys/bus/usb/devices"),
        Some(Path::new("/sys/class/hidraw")),
        Some(&fleet),
    );
    let extra_foreign = filter_unmatched_foreign_usb(&alt, &foreign_usb);
    let mut rows = Vec::with_capacity(xinput.len() + alt.len() + extra_foreign.len());

    for dev in xinput {
        let entry = fleet.match_discovered(&dev);
        let mut row = FleetListRow {
            hidraw_path: dev.hidraw_path.display().to_string(),
            mode: "xinput".to_owned(),
            alias: entry.map(|e| e.alias.clone()),
            usb_serial: dev.usb_serial.clone(),
            hid_uniq: None,
            pad_mac: entry.and_then(|e| e.controller_mac.as_ref().map(format_mac)),
            pad_fw: entry.and_then(|e| e.last_fw.clone()),
            dongle_mac: entry.and_then(|e| e.dongle_mac.as_ref().map(format_mac)),
            dongle_fw: entry.and_then(|e| e.last_dongle_fw.clone()),
            battery_percent: None,
            charging: false,
            busy: false,
            fw_compat: None,
            panel_color: entry.and_then(|e| e.panel_color.map(format_rgb_hex)),
            confidence: Some(IdentityConfidence::ConfirmedNative),
            bcd_device: None,
            sysfs_path: None,
        };

        // Non-blocking read-only probe (`LOCK_NB`) so fleet list never stalls behind GUI/tray.
        match HidrawTransport::open_with_lock_timeout(dev, DEFAULT_TIMEOUT, Duration::ZERO) {
            Ok(mut link) => {
                if let Ok(st) = read_status(&mut link) {
                    if let Some(matched) = fleet.find_by_controller_mac(st.device_info.mac) {
                        row.alias = Some(matched.alias.clone());
                        row.panel_color = matched.panel_color.map(format_rgb_hex);
                    }
                    let fw_compat = evaluate_fw_compat(&st.device_info);
                    row.pad_mac = Some(st.device_info.mac_string());
                    row.pad_fw = Some(st.device_info.firmware_string());
                    row.dongle_mac = st.dongle_mac.as_ref().map(format_mac);
                    row.dongle_fw = st.dongle_version.map(|v| v.firmware_hex());
                    row.battery_percent = st.device_info.battery_percent;
                    row.charging = st.device_info.charging;
                    row.fw_compat = Some(fw_compat);
                }
            }
            Err(CoreError::DeviceBusy { .. }) => {
                row.busy = true;
            }
            Err(_) => {}
        }
        rows.push(row);
    }

    for dev in alt {
        let entry = fleet.match_alt_mode(&dev);
        let confidence = if entry.is_some() {
            IdentityConfidence::MatchedFleet
        } else {
            IdentityConfidence::CompatDeclaredPersonality
        };
        rows.push(FleetListRow {
            hidraw_path: dev.hidraw_path.display().to_string(),
            mode: dev.kind.as_str().to_owned(),
            alias: entry.map(|e| e.alias.clone()),
            usb_serial: dev.usb_serial.clone(),
            hid_uniq: dev.hid_uniq.clone(),
            pad_mac: entry.and_then(|e| e.controller_mac.as_ref().map(format_mac)),
            pad_fw: entry.and_then(|e| e.last_fw.clone()),
            dongle_mac: entry.and_then(|e| e.dongle_mac.as_ref().map(format_mac)),
            dongle_fw: entry.and_then(|e| e.last_dongle_fw.clone()),
            battery_percent: None,
            charging: false,
            busy: false,
            fw_compat: None,
            panel_color: entry.and_then(|e| e.panel_color.map(format_rgb_hex)),
            confidence: Some(confidence),
            bcd_device: None,
            sysfs_path: None,
        });
    }

    for dev in extra_foreign {
        let entry = dev
            .matched_alias
            .as_deref()
            .and_then(|alias| fleet.find_by_alias(alias));
        rows.push(FleetListRow {
            hidraw_path: format!("usb:{}", dev.sysfs_name),
            mode: dev.personality.as_str().to_owned(),
            alias: dev.matched_alias.clone(),
            usb_serial: dev.usb_serial.clone(),
            hid_uniq: dev.hid_uniq.clone(),
            pad_mac: entry.and_then(|e| e.controller_mac.as_ref().map(format_mac)),
            pad_fw: entry.and_then(|e| e.last_fw.clone()),
            dongle_mac: entry.and_then(|e| e.dongle_mac.as_ref().map(format_mac)),
            dongle_fw: entry.and_then(|e| e.last_dongle_fw.clone()),
            battery_percent: None,
            charging: false,
            busy: false,
            fw_compat: None,
            panel_color: entry.and_then(|e| e.panel_color.map(format_rgb_hex)),
            confidence: Some(dev.confidence),
            bcd_device: dev.bcd_device.clone(),
            sysfs_path: Some(format!("/sys/bus/usb/devices/{}", dev.sysfs_name)),
        });
    }

    Ok(rows)
}

fn cmd_fleet_list(args: &[String]) -> Result<(), CoreError> {
    let (json, rest) = strip_json_flag(args);
    if let Some(extra) = rest.first() {
        return Err(CoreError::InvalidValue {
            field: "fleet list",
            detail: format!("unexpected argument '{extra}'"),
        });
    }
    let rows = collect_fleet_rows()?;
    if json {
        let arr: Vec<serde_json::Value> = rows.iter().map(FleetListRow::to_json).collect();
        println!("{}", serde_json::to_string_pretty(&arr)?);
        return Ok(());
    }
    if rows.is_empty() {
        println!("No GameSir Super Nova controllers detected.");
        return Ok(());
    }
    for r in rows {
        let name = r.alias.as_deref().unwrap_or("<unnamed>");
        let batt = if r.charging {
            "charging".to_owned()
        } else if let Some(p) = r.battery_percent {
            format!("{p}%")
        } else if r.busy {
            "busy".to_owned()
        } else {
            "-".to_owned()
        };
        let fw = r.pad_fw.as_deref().unwrap_or("-");
        let mac = r.pad_mac.as_deref().unwrap_or("-");
        let serial = r.usb_serial.as_deref().unwrap_or("-");
        let compat = r.fw_compat.map_or("", |c| match c {
            FirmwareCompat::FullVerified => " [verified]",
            FirmwareCompat::ReadVerified => " [read-verified]",
            FirmwareCompat::UnverifiedOlder => " [UNVERIFIED-OLD]",
        });
        println!(
            "{}  mode={}  alias={name}  mac={mac}  serial={serial}  fw={fw}{compat}  batt={batt}",
            r.hidraw_path, r.mode
        );
    }
    Ok(())
}

fn cmd_fleet_status(args: &[String]) -> Result<(), CoreError> {
    let (json, rest) = strip_json_flag(args);
    if let Some(extra) = rest.first() {
        return Err(CoreError::InvalidValue {
            field: "fleet status",
            detail: format!("unexpected argument '{extra}'"),
        });
    }
    let rows = collect_fleet_rows()?;
    let summaries: Vec<DeviceSummary> = rows
        .iter()
        .map(|r| {
            let id = r
                .pad_mac
                .as_deref()
                .map(|m| m.replace(':', ""))
                .or_else(|| r.usb_serial.clone())
                .unwrap_or_else(|| r.hidraw_path.clone());
            DeviceSummary {
                id,
                alias: r.alias.clone(),
                pad_mac: r.pad_mac.clone(),
                pad_fw: r.pad_fw.clone(),
                dongle_fw: r.dongle_fw.clone(),
                connection: None,
                mode: Some(r.mode.clone()),
                battery_percent: r.battery_percent,
                charging: r.charging,
                fw_unverified: r.fw_compat.is_some_and(FirmwareCompat::is_unverified),
            }
        })
        .collect();

    let text = if summaries.is_empty() {
        "No pads".to_owned()
    } else {
        summaries
            .iter()
            .map(|d| {
                let name = d.alias.as_deref().unwrap_or(&d.id);
                let val = if d.charging {
                    "CHG".to_owned()
                } else if let Some(p) = d.battery_percent {
                    format!("{p}%")
                } else {
                    d.mode.as_deref().unwrap_or("-").to_owned()
                };
                format!("{name}: {val}")
            })
            .collect::<Vec<_>>()
            .join(" | ")
    };
    let tooltip = rows
        .iter()
        .map(|r| {
            let name = r.alias.as_deref().unwrap_or("unnamed");
            format!(
                "{name} ({}) FW={} MAC={}",
                r.mode,
                r.pad_fw.as_deref().unwrap_or("-"),
                r.pad_mac.as_deref().unwrap_or("-")
            )
        })
        .collect::<Vec<_>>()
        .join("\n");
    let class = if summaries.is_empty() {
        "disconnected"
    } else if summaries
        .iter()
        .any(|d| !d.charging && d.battery_percent.is_some_and(|p| p <= 20))
    {
        "low-battery"
    } else {
        "connected"
    };

    if json {
        let out = serde_json::json!({
            "text": text,
            "tooltip": tooltip,
            "class": class,
            "devices": summaries,
        });
        println!("{}", serde_json::to_string(&out)?);
    } else {
        println!("{text}");
    }
    Ok(())
}

fn cmd_fleet_alias(args: &[String]) -> Result<(), CoreError> {
    let Some(sub) = args.first().map(String::as_str) else {
        return Err(CoreError::InvalidValue {
            field: "fleet alias",
            detail: "usage: supernova-ctl fleet alias <list|set|remove> ...".to_owned(),
        });
    };
    match sub {
        "list" => {
            let (json, _) = strip_json_flag(&args[1..]);
            let fleet = FleetRegistry::load_default()?;
            if json {
                println!("{}", serde_json::to_string_pretty(&fleet)?);
                return Ok(());
            }
            if fleet.entries.is_empty() {
                println!(
                    "No aliases configured in {}",
                    FleetRegistry::default_path().display()
                );
                return Ok(());
            }
            for e in &fleet.entries {
                let id = entry_mac_hex(e).unwrap_or_else(|| "-".to_owned());
                let ser = e.usb_serial.as_deref().unwrap_or("-");
                let color = e.panel_color.map_or_else(|| "-".to_owned(), format_rgb_hex);
                let fw = e.last_fw.as_deref().unwrap_or("-");
                let slot = e.slot.map_or_else(|| "-".to_owned(), |s| s.to_string());
                println!(
                    "{}  slot={slot}  mac_hex={id}  serial={ser}  color={color}  fw={fw}",
                    e.alias
                );
            }
            Ok(())
        }
        "remove" => {
            let alias = args.get(1).ok_or_else(|| CoreError::InvalidValue {
                field: "fleet alias remove",
                detail: "usage: supernova-ctl fleet alias remove <alias>".to_owned(),
            })?;
            let mut fleet = FleetRegistry::load_default()?;
            if !fleet.remove(alias) {
                return Err(CoreError::InvalidValue {
                    field: "alias",
                    detail: format!("alias '{alias}' not found in fleet registry"),
                });
            }
            fleet.save_default()?;
            println!("Removed alias '{alias}'.");
            Ok(())
        }
        "set" => cmd_fleet_alias_set(&args[1..]),
        other => Err(CoreError::InvalidValue {
            field: "fleet alias",
            detail: format!("unknown subcommand '{other}' (expected list|set|remove)"),
        }),
    }
}

fn next_flag_val<'a>(
    args: &'a [String],
    i: &mut usize,
    flag: &'static str,
) -> Result<&'a str, CoreError> {
    *i += 1;
    args.get(*i)
        .map(String::as_str)
        .ok_or_else(|| CoreError::InvalidValue {
            field: flag,
            detail: format!("missing value after {flag}"),
        })
}

fn parse_slot_flag(raw: &str) -> Result<Option<u8>, CoreError> {
    let trimmed = raw.trim();
    if trimmed.eq_ignore_ascii_case("none") || trimmed.eq_ignore_ascii_case("clear") {
        return Ok(None);
    }
    let parsed: u8 = trimmed.parse().map_err(|_| CoreError::InvalidValue {
        field: "slot",
        detail: format!("expected 1, 2, 3, or none, got '{raw}'"),
    })?;
    Ok(Some(validate_slot(parsed)?))
}

fn cmd_fleet_alias_set(args: &[String]) -> Result<(), CoreError> {
    let alias = args.first().ok_or_else(|| CoreError::InvalidValue {
        field: "fleet alias set",
        detail: "usage: supernova-ctl fleet alias set <alias> [--slot 1|2|3|none] [--bind-current] [--mac M] [--dongle-mac M] [--serial S] [--ds4-uniq U] [--color #RRGGBB] [--notes T]".to_owned(),
    })?;
    let mut fleet = FleetRegistry::load_default()?;
    let existing = fleet.find_by_alias(alias).cloned();
    let mut entry = existing.unwrap_or(FleetEntry {
        alias: alias.clone(),
        slot: None,
        controller_mac: None,
        dongle_mac: None,
        usb_serial: None,
        ds4_uniq: None,
        panel_color: None,
        last_fw: None,
        last_dongle_fw: None,
        gyro_bias_mlsb: None,
        notes: None,
    });
    let mut bind_current = false;
    let mut i = 1usize;
    while i < args.len() {
        match args[i].as_str() {
            "--bind-current" => bind_current = true,
            "--slot" => entry.slot = parse_slot_flag(next_flag_val(args, &mut i, "--slot")?)?,
            "--mac" => {
                entry.controller_mac = Some(parse_mac_str(next_flag_val(args, &mut i, "--mac")?)?)
            }
            "--dongle-mac" => {
                entry.dongle_mac =
                    Some(parse_mac_str(next_flag_val(args, &mut i, "--dongle-mac")?)?)
            }
            "--serial" => {
                entry.usb_serial = Some(next_flag_val(args, &mut i, "--serial")?.to_owned())
            }
            "--ds4-uniq" => {
                entry.ds4_uniq = Some(next_flag_val(args, &mut i, "--ds4-uniq")?.to_owned())
            }
            "--color" => {
                entry.panel_color = Some(parse_rgb_hex(next_flag_val(args, &mut i, "--color")?)?)
            }
            "--notes" => entry.notes = Some(next_flag_val(args, &mut i, "--notes")?.to_owned()),
            other => {
                return Err(CoreError::InvalidValue {
                    field: "fleet alias set",
                    detail: format!("unexpected argument '{other}'"),
                });
            }
        }
        i += 1;
    }

    if bind_current {
        let mut link = open_device()?;
        let st = read_status(&mut link)?;
        entry.controller_mac = Some(st.device_info.mac);
        entry.last_fw = Some(st.device_info.firmware_string());
        if let Some(dmac) = st.dongle_mac {
            entry.dongle_mac = Some(dmac);
        }
        if let Some(ver) = st.dongle_version {
            entry.last_dongle_fw = Some(ver.firmware_hex());
        }
        if let Some(ser) = link.device().usb_serial.clone() {
            entry.usb_serial = Some(ser);
        }
    }

    let saved_alias = entry.alias.clone();
    fleet.upsert(entry)?;
    fleet.save_default()?;
    println!(
        "Saved alias '{saved_alias}' to {}.",
        FleetRegistry::default_path().display()
    );
    Ok(())
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct SyncCliArgs {
    from: String,
    to: String,
    sections: Vec<SyncSection>,
    dry_run: bool,
    save: bool,
    json: bool,
}

fn parse_sync_cli_args(args: &[String]) -> Result<SyncCliArgs, CoreError> {
    let mut from: Option<String> = None;
    let mut to: Option<String> = None;
    let mut sections_raw: Option<String> = None;
    let mut dry_run = false;
    let mut save = true;
    let mut json = false;

    let mut i = 0usize;
    while i < args.len() {
        match args[i].as_str() {
            "--from" => from = Some(next_flag_val(args, &mut i, "--from")?.to_owned()),
            "--to" => to = Some(next_flag_val(args, &mut i, "--to")?.to_owned()),
            "--sections" => {
                sections_raw = Some(next_flag_val(args, &mut i, "--sections")?.to_owned())
            }
            "--dry-run" => dry_run = true,
            "--no-save" => save = false,
            "--json" => json = true,
            "--no-backup" => {
                return Err(CoreError::InvalidValue {
                    field: "fleet sync",
                    detail: "auto-backup is mandatory for 'fleet sync' and cannot be disabled"
                        .to_owned(),
                });
            }
            other => {
                return Err(CoreError::InvalidValue {
                    field: "fleet sync",
                    detail: format!(
                        "unexpected argument '{other}' (usage: fleet sync --from <src|backup.json> --to <d1,d2|all> --sections <list> [--dry-run] [--no-save] [--force-unverified-fw] [--json])"
                    ),
                });
            }
        }
        i += 1;
    }

    let from = from.ok_or_else(|| CoreError::InvalidValue {
        field: "--from",
        detail: "missing required --from <alias|mac|hidraw|backup.json>".to_owned(),
    })?;
    let to = to.ok_or_else(|| CoreError::InvalidValue {
        field: "--to",
        detail: "missing required --to <d1,d2|all>".to_owned(),
    })?;
    let sections_str = sections_raw.ok_or_else(|| CoreError::InvalidValue {
        field: "--sections",
        detail: "missing required --sections <vibrate,curves,deadzone,light_param>".to_owned(),
    })?;
    let sections = parse_sync_sections(&sections_str)?;

    Ok(SyncCliArgs {
        from,
        to,
        sections,
        dry_run,
        save,
        json,
    })
}

fn is_backup_source_arg(src: &str) -> bool {
    if src.starts_with("/dev/hidraw") {
        return false;
    }
    Path::new(src).is_file() || src.to_ascii_lowercase().ends_with(".json")
}

fn resolve_sync_targets(
    to_spec: &str,
    devs: &[DiscoveredDevice],
    fleet: &FleetRegistry,
) -> Result<Vec<DiscoveredDevice>, CoreError> {
    let trimmed = to_spec.trim();
    if trimmed.is_empty() {
        return Err(CoreError::InvalidValue {
            field: "--to",
            detail: "empty --to selector (expected <d1,d2|all>)".to_owned(),
        });
    }
    if trimmed.eq_ignore_ascii_case("all") {
        return Ok(devs.to_vec());
    }
    let mut out = Vec::new();
    let mut seen: BTreeSet<PathBuf> = BTreeSet::new();
    for raw in trimmed.split(',') {
        let sel = raw.trim();
        if sel.is_empty() {
            return Err(CoreError::InvalidValue {
                field: "--to",
                detail: "empty target entry in --to list".to_owned(),
            });
        }
        if sel.eq_ignore_ascii_case("all") {
            return Err(CoreError::InvalidValue {
                field: "--to",
                detail: "'all' cannot be combined with explicit target selectors".to_owned(),
            });
        }
        let dev = resolve_target(devs, Some(sel), fleet)?.clone();
        if seen.insert(dev.hidraw_path.clone()) {
            out.push(dev);
        }
    }
    Ok(out)
}

fn load_sync_source(
    from: &str,
    devs: &[DiscoveredDevice],
    fleet: &FleetRegistry,
) -> Result<(BackupFile, Option<PathBuf>), CoreError> {
    if is_backup_source_arg(from) {
        let snap = load_backup_json(Path::new(from))?;
        return Ok((snap, None));
    }
    let src_dev = resolve_target(devs, Some(from), fleet)?.clone();
    let src_path = src_dev.hidraw_path.clone();
    let mut link =
        HidrawTransport::open_with_lock_timeout(src_dev, DEFAULT_TIMEOUT, CLI_LOCK_TIMEOUT)?;
    let snap = read_snapshot(&mut link, false)?;
    Ok((snap, Some(src_path)))
}

fn cmd_fleet_sync(args: &[String]) -> Result<(), CoreError> {
    let parsed = parse_sync_cli_args(args)?;
    let force_unverified = force_unverified_fw();
    let fleet = FleetRegistry::load_default()?;
    let devs = discover_devices()?;

    let targets = resolve_sync_targets(&parsed.to, &devs, &fleet)?;
    let (source, source_path) = load_sync_source(&parsed.from, &devs, &fleet)?;
    validate_sync_source(&source, &parsed.sections)?;

    let section_names: Vec<&'static str> = parsed.sections.iter().map(|s| s.as_str()).collect();
    let mut results = Vec::with_capacity(targets.len());
    let mut failed = 0usize;

    for dev in targets {
        let alias = fleet.match_discovered(&dev).map(|e| e.alias.clone());
        let path_str = dev.hidraw_path.display().to_string();

        if source_path.as_ref() == Some(&dev.hidraw_path) {
            results.push(serde_json::json!({
                "hidraw_path": path_str,
                "alias": alias,
                "status": "skipped_source",
                "changed_blocks": [],
                "unchanged_blocks": 0,
                "saved": false,
            }));
            continue;
        }

        let open_res =
            HidrawTransport::open_with_lock_timeout(dev, DEFAULT_TIMEOUT, CLI_LOCK_TIMEOUT);
        let outcome = open_res.and_then(|mut link| {
            sync_device(
                &mut link,
                &source,
                &parsed.sections,
                parsed.save,
                parsed.dry_run,
                force_unverified,
            )
        });

        match outcome {
            Ok(res) => {
                let status = if parsed.dry_run {
                    "dry_run"
                } else if res.report.changed_blocks.is_empty() {
                    "unchanged"
                } else {
                    "synced"
                };
                results.push(serde_json::json!({
                    "hidraw_path": path_str,
                    "alias": alias,
                    "pad_mac": res.pad_mac,
                    "pad_fw": res.pad_fw,
                    "fw_compat": res.fw_compat.as_str(),
                    "fw_would_block": res.fw_would_block,
                    "status": status,
                    "changed_blocks": res.report.changed_blocks,
                    "unchanged_blocks": res.report.unchanged_blocks,
                    "saved": res.report.saved,
                    "backup_path": res.report.backup_path,
                }));
            }
            Err(err) => {
                failed += 1;
                results.push(serde_json::json!({
                    "hidraw_path": path_str,
                    "alias": alias,
                    "status": "error",
                    "error": err.to_string(),
                }));
            }
        }
    }

    if parsed.json {
        let out = serde_json::json!({
            "from": parsed.from,
            "sections": section_names,
            "dry_run": parsed.dry_run,
            "save": parsed.save,
            "targets": results,
        });
        println!("{}", serde_json::to_string_pretty(&out)?);
    } else if results.is_empty() {
        println!("No matching target controllers for --to '{}'.", parsed.to);
    } else {
        for r in &results {
            let path = r["hidraw_path"].as_str().unwrap_or("-");
            let label = r["alias"].as_str().unwrap_or(path);
            let status = r["status"].as_str().unwrap_or("-");
            match status {
                "skipped_source" => {
                    println!("{label} ({path}): skipped (source device)");
                }
                "error" => {
                    let msg = r["error"].as_str().unwrap_or("unknown error");
                    println!("{label} ({path}): ERROR — {msg}");
                }
                _ => {
                    let changed = r["changed_blocks"].as_array().map_or(0, Vec::len);
                    let unchanged = r["unchanged_blocks"].as_u64().unwrap_or(0);
                    let fw = r["pad_fw"].as_str().unwrap_or("-");
                    let saved = r["saved"].as_bool().unwrap_or(false);
                    let fw_note = if r["fw_would_block"].as_bool().unwrap_or(false) {
                        " [UNVERIFIED-OLD — requires --force-unverified-fw]"
                    } else {
                        ""
                    };
                    let backup_note = r["backup_path"]
                        .as_str()
                        .map_or_else(String::new, |p| format!(" backup={p}"));
                    println!(
                        "{label} ({path}, fw={fw}): {status} changed={changed} unchanged={unchanged} saved={saved}{backup_note}{fw_note}"
                    );
                }
            }
        }
    }

    if failed > 0 {
        return Err(CoreError::InvalidValue {
            field: "fleet sync",
            detail: format!("{failed} target(s) failed during batch sync"),
        });
    }
    Ok(())
}

#[cfg(test)]
#[expect(clippy::unwrap_used, reason = "unit test module")]
mod tests {
    use super::*;
    use supernova_core::model::ConnectionKind;
    use supernova_core::safety::PID_DONGLE;

    fn mk_arg_vec(items: &[&str]) -> Vec<String> {
        items.iter().map(|s| (*s).to_owned()).collect()
    }

    fn mk_dev(path: &str, serial: &str) -> DiscoveredDevice {
        DiscoveredDevice {
            hidraw_path: PathBuf::from(path),
            pid: PID_DONGLE,
            kind: ConnectionKind::Dongle24Ghz,
            usb_serial: Some(serial.to_owned()),
            usb_phys: None,
        }
    }

    #[test]
    fn parse_sync_cli_args_handles_flags_and_rejects_no_backup() {
        let ok = parse_sync_cli_args(&mk_arg_vec(&[
            "--from",
            "backup.json",
            "--to",
            "all",
            "--sections",
            "vibrate,deadzone",
            "--dry-run",
            "--no-save",
            "--json",
        ]))
        .unwrap();
        assert_eq!(ok.from, "backup.json");
        assert_eq!(ok.to, "all");
        assert_eq!(
            ok.sections,
            vec![SyncSection::Vibrate, SyncSection::Deadzone]
        );
        assert!(ok.dry_run);
        assert!(!ok.save);
        assert!(ok.json);

        assert!(
            parse_sync_cli_args(&mk_arg_vec(&[
                "--from",
                "backup.json",
                "--to",
                "all",
                "--sections",
                "vibrate",
                "--no-backup",
            ]))
            .is_err()
        );
        assert!(
            parse_sync_cli_args(&mk_arg_vec(&[
                "--from",
                "backup.json",
                "--to",
                "all",
                "--sections",
                "light_color",
            ]))
            .is_err()
        );
    }

    #[test]
    fn is_backup_source_arg_distinguishes_hidraw_from_json() {
        assert!(!is_backup_source_arg("/dev/hidraw0"));
        assert!(!is_backup_source_arg("pad1"));
        assert!(is_backup_source_arg("backup.json"));
    }

    #[test]
    fn resolve_sync_targets_dedups_and_rejects_mixed_all() {
        let devs = vec![
            mk_dev("/dev/hidraw1", "11112222"),
            mk_dev("/dev/hidraw2", "33334444"),
        ];
        let fleet = FleetRegistry::default();
        assert_eq!(resolve_sync_targets("all", &devs, &fleet).unwrap().len(), 2);
        let dedup = resolve_sync_targets("11112222,/dev/hidraw1,33334444", &devs, &fleet).unwrap();
        assert_eq!(dedup.len(), 2);
        assert!(resolve_sync_targets("   ", &devs, &fleet).is_err());
        assert!(resolve_sync_targets("all,11112222", &devs, &fleet).is_err());
        assert!(resolve_sync_targets("11112222,", &devs, &fleet).is_err());
    }

    #[test]
    fn parse_slot_flag_handles_range_and_none() {
        assert_eq!(parse_slot_flag("1").unwrap(), Some(1));
        assert_eq!(parse_slot_flag("2").unwrap(), Some(2));
        assert_eq!(parse_slot_flag("3").unwrap(), Some(3));
        assert_eq!(parse_slot_flag("none").unwrap(), None);
        assert_eq!(parse_slot_flag("NONE").unwrap(), None);
        assert_eq!(parse_slot_flag("clear").unwrap(), None);
        assert!(parse_slot_flag("0").is_err());
        assert!(parse_slot_flag("4").is_err());
        assert!(parse_slot_flag("abc").is_err());
    }

    #[test]
    fn filter_unmatched_foreign_usb_dedups_and_keeps_hidrawless_devices() {
        use supernova_core::transport::AltModeKind;
        use supernova_core::usb_env::ForeignPersonality;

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
