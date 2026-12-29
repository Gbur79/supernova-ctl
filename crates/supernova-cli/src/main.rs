//! Step 2 CLI for GameSir Super Nova (`T4NPro`).
//! All writes use RMW + read-back verification + automatic rollback + auto-backup + SaveConfigPage.

mod commands;
mod doctor_cmd;
mod fleet_cmd;
mod profile_cmd;
mod update_cmd;

use std::env;
use std::path::Path;
use std::process::ExitCode;
use std::sync::OnceLock;
use std::sync::atomic::Ordering;
use std::time::{Duration, Instant};
use supernova_core::error::CoreError;
use supernova_core::fleet::{
    FleetRegistry, ensure_device_fw_writable, evaluate_fw_compat, resolve_target,
};
use supernova_core::ipc::{
    BusyMatchTarget, CLI_LOCK_TIMEOUT, StatusSnapshot, gui_socket_path, normalize_mac_key,
    query_status, status_matches_busy_target,
};
use supernova_core::model::{
    KEY_ID_RANGE, LightZone, MACRO_KEYS, StateReportMode, button_name, format_mac,
};
use supernova_core::ops::{install_interrupt_handler, save_config_page, set_state_report_mode};
use supernova_core::protocol::{
    ByteDiff, IN_REPORT_LEN, diff_raw_reports, format_raw_report_hex, format_raw_report_line,
    is_live_state_report, parse_dpad_param, parse_key_mapping, parse_light_color,
    parse_light_param, parse_live_state, parse_macro_step, parse_motion_curve,
    parse_motion_mapping, parse_stick_curve, parse_stick_mapping, parse_trigger_param,
    parse_vibrate_param,
};
use supernova_core::snapshot::{
    BackupFile, diff_snapshots, from_hex, load_backup_json, read_snapshot, read_status,
    save_backup_json,
};
use supernova_core::transport::{DEFAULT_TIMEOUT, HidrawTransport, Link, discover_devices};

static SELECTED_DEVICE: OnceLock<Option<String>> = OnceLock::new();
static FORCE_UNVERIFIED_FW: OnceLock<bool> = OnceLock::new();

pub(crate) fn selected_device() -> Option<&'static str> {
    SELECTED_DEVICE.get().and_then(Option::as_deref)
}

fn force_unverified_fw() -> bool {
    FORCE_UNVERIFIED_FW.get().copied().unwrap_or(false)
}

/// Resolves and opens the targeted config channel (fail-closed `AmbiguousDevice` when
/// `>= 2` pads are connected without `--device`), waiting up to `CLI_LOCK_TIMEOUT`.
pub(crate) fn open_device() -> Result<HidrawTransport, CoreError> {
    let fleet = FleetRegistry::load_default()?;
    let devs = discover_devices()?;
    let target = resolve_target(&devs, selected_device(), &fleet)?.clone();
    HidrawTransport::open_with_lock_timeout(target, DEFAULT_TIMEOUT, CLI_LOCK_TIMEOUT)
}

/// Opens the targeted config channel for writes, verifying `device_type == 0x03` and
/// enforcing `FirmwareCompat::allows_writes_by_default()` unless `--force-unverified-fw` is set.
pub(crate) fn open_device_for_write() -> Result<HidrawTransport, CoreError> {
    let mut link = open_device()?;
    ensure_device_fw_writable(&mut link, force_unverified_fw())?;
    Ok(link)
}

fn should_hint_allow_cached(parsed_args: &[String]) -> bool {
    let Some(cmd) = parsed_args.first().map(String::as_str) else {
        return false;
    };
    cmd == "info" && !parsed_args[1..].iter().any(|a| a == "--allow-cached")
}

fn format_cli_error(err: &CoreError, json: bool, hint_allow_cached: bool) -> String {
    if json {
        let code = match err {
            CoreError::DeviceBusy { .. } => "device_busy",
            CoreError::DeviceNotFound => "device_not_found",
            CoreError::AmbiguousDevice { .. } => "ambiguous_device",
            CoreError::UnverifiedFirmware { .. } => "unverified_firmware",
            CoreError::Update(_) => "update_error",
            _ => "error",
        };
        let mut obj = serde_json::json!({
            "error": code,
            "message": err.to_string(),
        });
        if matches!(err, CoreError::DeviceBusy { .. })
            && hint_allow_cached
            && let Some(map) = obj.as_object_mut()
        {
            map.insert(
                "hint".to_owned(),
                "Re-run with `supernova-ctl info --allow-cached` to read cached telemetry from supernova-gui IPC.".into(),
            );
        }
        obj.to_string()
    } else if matches!(err, CoreError::DeviceBusy { .. }) && hint_allow_cached {
        format!(
            "error: {err}\nhint: re-run with `supernova-ctl info --allow-cached` to read cached telemetry from supernova-gui IPC"
        )
    } else {
        format!("error: {err}")
    }
}

fn main() -> ExitCode {
    let raw_args: Vec<String> = env::args().skip(1).collect();
    let json = raw_args.iter().any(|a| a == "--json");
    let mut hint_allow_cached = false;
    match run(raw_args, &mut hint_allow_cached) {
        Ok(()) => ExitCode::SUCCESS,
        Err(err) => {
            eprintln!("{}", format_cli_error(&err, json, hint_allow_cached));
            ExitCode::FAILURE
        }
    }
}

fn strip_json_flag(args: &[String]) -> (bool, Vec<&str>) {
    let mut json = false;
    let mut rest = Vec::with_capacity(args.len());
    for a in args {
        if a == "--json" {
            json = true;
        } else {
            rest.push(a.as_str());
        }
    }
    (json, rest)
}

fn strip_global_flags(raw: Vec<String>) -> Result<(Option<String>, bool, Vec<String>), CoreError> {
    let mut selected = None;
    let mut force_unverified = false;
    let mut out = Vec::with_capacity(raw.len());
    let mut iter = raw.into_iter();
    while let Some(arg) = iter.next() {
        if arg == "--device" {
            let val = iter.next().ok_or_else(|| CoreError::InvalidValue {
                field: "--device",
                detail: "missing value after --device (expected alias|mac|hidraw)".to_owned(),
            })?;
            selected = Some(val);
        } else if let Some(val) = arg.strip_prefix("--device=") {
            if val.is_empty() {
                return Err(CoreError::InvalidValue {
                    field: "--device",
                    detail: "empty value for --device=".to_owned(),
                });
            }
            selected = Some(val.to_owned());
        } else if arg == "--force-unverified-fw" {
            force_unverified = true;
        } else {
            out.push(arg);
        }
    }
    Ok((selected, force_unverified, out))
}

fn run(raw_args: Vec<String>, hint_allow_cached: &mut bool) -> Result<(), CoreError> {
    let (device_sel, force_unverified, args) = strip_global_flags(raw_args)?;
    *hint_allow_cached = should_hint_allow_cached(&args);
    let _ = SELECTED_DEVICE.set(device_sel);
    let _ = FORCE_UNVERIFIED_FW.set(force_unverified);
    let Some(cmd) = args.first().map(String::as_str) else {
        print_help();
        return Ok(());
    };
    match cmd {
        "help" | "-h" | "--help" => {
            print_help();
            Ok(())
        }
        "-V" | "--version" => {
            println!("supernova-ctl {}", env!("CARGO_PKG_VERSION"));
            Ok(())
        }
        "update" => update_cmd::cmd_update(&args[1..]),
        "doctor" => doctor_cmd::cmd_doctor(&args[1..]),
        "fleet" => fleet_cmd::cmd_fleet(&args[1..]),
        "profile" => profile_cmd::cmd_profile(&args[1..]),
        "scan" => cmd_scan(&args[1..]),
        "info" => cmd_info(&args[1..]),
        "dump" => cmd_dump(&args[1..]),
        "backup" => cmd_backup(&args[1..]),
        "diff" => cmd_diff(&args[1..]),
        "monitor" => cmd_monitor(&args[1..]),
        "inspect" => cmd_inspect(&args[1..]),
        "save" => cmd_save(&args[1..]),
        "restore" => commands::cmd_restore(&args[1..]),
        "vibrate" => commands::cmd_vibrate(&args[1..]),
        "rgb" => commands::cmd_rgb(&args[1..]),
        "dpad" => commands::cmd_dpad(&args[1..]),
        "stick" => commands::cmd_stick(&args[1..]),
        "trigger" => commands::cmd_trigger(&args[1..]),
        "key" => commands::cmd_key(&args[1..]),
        "macro" => commands::cmd_macro(&args[1..]),
        "motion" => commands::cmd_motion(&args[1..]),
        other => Err(CoreError::InvalidValue {
            field: "command",
            detail: format!("unknown command '{other}' (run 'supernova-ctl help')"),
        }),
    }
}

fn print_help() {
    println!(
        "supernova-ctl (Step 2 — safe RMW + read-back + rollback + auto-backup)\n\
         \n\
         READ-ONLY:\n\
         \t[--device <alias|mac|hidraw>]          Target specific pad when multiple are attached\n\
         \tsupernova-ctl fleet list [--json]      List XInput + alt-mode pads with alias & FW\n\
         \tsupernova-ctl doctor usb [--json] [--logs] [--no-redact]  Read-only USB-C & kernel log diagnostics\n\
         \tsupernova-ctl doctor latency [--duration <1..=60>] [--event <eventN>] [--json]  Read-only evdev latency probe\n\
         \tsupernova-ctl doctor calibration [--stick <left|right|both>] [--duration <1..=60>] [--rest-secs <0..=30>] [--event <eventN>] [--json]  Read-only stick circularity/drift probe\n\
         \tsupernova-ctl doctor firmware [--current-fw <Vx.y.z>] [--current-dongle-fw <HEX>] [--with-usb] [--logs] [--json]  Read-only FW delta & pre-update checklist\n\
         \tsupernova-ctl profile <list|match|watch [--interval <2..=3>] [--once]> [--json]  Opt-in RAM-only gaming profiles\n\
         \tsupernova-ctl fleet status [--json]    Waybar-ready compact multi-pad status\n\
         \tsupernova-ctl fleet alias <list|set|remove> ...\n\
         \tsupernova-ctl fleet sync --from <src|backup.json> --to <d1,d2|all> --sections <list> [--dry-run] [--no-save] [--force-unverified-fw] [--json]\n\
         \tsupernova-ctl scan [--json]            List matching 0xFFA0 if=1 hidraw nodes\n\
         \tsupernova-ctl info [--json] [--allow-cached]  Show identity, FW, MAC, battery, cal status\n\
         \tsupernova-ctl dump [--json]            Decode and print current pad configuration\n\
         \tsupernova-ctl backup <file.json> [--with-macros]\n\
         \tsupernova-ctl diff <backup.json> [--json]  Compare live pad against a JSON backup\n\
         \tsupernova-ctl monitor [seconds] [--mode raw|mapped] [--raw]\n\
         \tsupernova-ctl inspect [seconds] [--mode raw|mapped] [--only-changed] [--json]\n\
         \n\
         SAFE WRITES (append --no-save to skip 0x08/0x03, --no-backup to skip auto-backup, --force-unverified-fw for < V1.1.9, --json for JSON output):\n\
         \tsupernova-ctl save [--json]            Commit RAM config to flash (0x08/0x03)\n\
         \tsupernova-ctl restore <backup.json> [--dry-run] [--no-save] [--no-backup] [--json]\n\
         \tsupernova-ctl vibrate get [--json] | set [--left N] [--right N] [--lt-mode M] [--rt-mode M]\n\
         \t                                         [--lt-level N] [--rt-level N]\n\
         \tsupernova-ctl vibrate test <lg> <rg> [lt] [rt] [ms]\n\
         \tsupernova-ctl rgb get [--json] | set [--mode off|static|breathing|colorful|rainbow|radar]\n\
         \t                                     [--brightness N] [--speed N]\n\
         \tsupernova-ctl rgb color <zone> [--all H,S,V] [--led 0..3 H,S,V] [--hue-deg 0..359]\n\
         \tsupernova-ctl dpad get [--json] | set [--type 8way|4way] [--mode off|dpad-ls|dpad-rs|ls-rs]\n\
         \t                                      [--layout abxy|bayx] [--smart-start-stop on|off]\n\
         \t                                      [--fast-trigger on|off]\n\
         \tsupernova-ctl stick <left|right> get [--json] | curve [--pts x1,y1:x2,y2:x3,y3 ...] | map [--state 0|1 ...]\n\
         \tsupernova-ctl trigger <lt|rt> get [--json] | set [--hair off|adaptive|fixed] [--pts x1,y1:x2,y2:x3,y3 ...]\n\
         \tsupernova-ctl key <btn> get [--json] | reset | disable | map <b1[,b2..]> | kb <key> [--mod M]\n\
         \t                                     | mouse <act> | media <act> | toggle <on|off> | turbo <0..30>\n\
         \tsupernova-ctl macro <l4|r4> get [idx|--all] [--json] | clear [--leave-vacant]\n\
         \t                                     | set <idx> --target <btn> --start-ms MS --end-ms MS\n\
         \tsupernova-ctl --version                Print CLI version\n\
         \tsupernova-ctl update check [--refresh] [--json]\n\
         \tsupernova-ctl update install [--dry-run] [--json]\n\
         \tsupernova-ctl update auto-check <on|off> [--json]\n\
         \tsupernova-ctl motion get [--json] | set [flags] | curve [--pts x1,y1:x2,y2:x3,y3 ...]\n\
         \t                                     | bias [show|measure [--samples N]|clear] [--json]"
    );
}

fn cmd_scan(args: &[String]) -> Result<(), CoreError> {
    let (json, rest) = strip_json_flag(args);
    if let Some(extra) = rest.first() {
        return Err(CoreError::InvalidValue {
            field: "scan",
            detail: format!("unexpected argument '{extra}'"),
        });
    }
    let devs = discover_devices()?;
    if json {
        println!("{}", serde_json::to_string_pretty(&devs)?);
        return Ok(());
    }
    if devs.is_empty() {
        println!("No GameSir Super Nova config channel found.");
        return Ok(());
    }
    for d in devs {
        println!(
            "{}  pid={:#06x}  {}",
            d.hidraw_path.display(),
            d.pid,
            d.kind
        );
    }
    Ok(())
}

fn cached_info_matches_selector(ipc: &StatusSnapshot, selector: Option<&str>) -> bool {
    if !ipc.connected || ipc.demo {
        return false;
    }
    let Some(sel) = selector else {
        return true;
    };
    if ipc
        .alias
        .as_deref()
        .is_some_and(|a| a.eq_ignore_ascii_case(sel))
    {
        return true;
    }
    let sel_mac = normalize_mac_key(sel);
    if sel_mac.len() == 12
        && status_matches_busy_target(
            ipc,
            &BusyMatchTarget {
                pad_mac: Some(sel),
                hidraw_path: None,
                usb_phys: None,
            },
        )
    {
        return true;
    }
    sel.starts_with("/dev/hidraw")
        && status_matches_busy_target(
            ipc,
            &BusyMatchTarget {
                pad_mac: None,
                hidraw_path: Some(sel),
                usb_phys: None,
            },
        )
}

fn format_cached_info_json(ipc: &StatusSnapshot) -> serde_json::Value {
    serde_json::json!({
        "path": ipc.active_hidraw,
        "alias": ipc.alias,
        "connection": ipc.connection,
        "pad_fw": ipc.pad_fw,
        "pad_mac": ipc.pad_mac,
        "dongle_fw": ipc.dongle_fw,
        "dongle_mac": ipc.dongle_mac,
        "battery_percent": ipc.battery_percent,
        "charging": ipc.charging,
        "fw_unverified": ipc.fw_unverified,
        "busy": ipc.busy,
        "cached": true,
        "updated_at_epoch_ms": ipc.updated_at_epoch_ms,
    })
}

fn format_cached_info_text(ipc: &StatusSnapshot) -> String {
    use std::fmt::Write;
    let mut out = String::new();
    let _ = writeln!(out, "source:      cached via supernova-gui IPC");
    if let Some(ref p) = ipc.active_hidraw {
        let _ = writeln!(out, "path:        {p}");
    }
    if let Some(ref a) = ipc.alias {
        let _ = writeln!(out, "alias:       {a}");
    }
    if let Some(conn) = ipc.connection {
        let _ = writeln!(out, "connection:  {conn}");
    }
    if let Some(ref fw) = ipc.pad_fw {
        let tag = if ipc.fw_unverified {
            " (unverified_older)"
        } else {
            ""
        };
        let _ = writeln!(out, "pad_fw:      {fw}{tag}");
    }
    if let Some(ref mac) = ipc.pad_mac {
        let _ = writeln!(out, "pad_mac:     {mac}");
    }
    if ipc.charging {
        let _ = writeln!(out, "battery:     charging (0xFF)");
    } else if let Some(pct) = ipc.battery_percent {
        let _ = writeln!(out, "battery:     {pct}%");
    } else {
        let _ = writeln!(out, "battery:     unknown");
    }
    if let Some(ref dfw) = ipc.dongle_fw {
        let _ = writeln!(out, "dongle_fw:   {dfw}");
    }
    if let Some(ref dmac) = ipc.dongle_mac {
        let _ = writeln!(out, "dongle_mac:  {dmac}");
    }
    out
}

fn cmd_info(args: &[String]) -> Result<(), CoreError> {
    let (json, rest) = strip_json_flag(args);
    let mut allow_cached = false;
    for arg in rest {
        if arg == "--allow-cached" {
            allow_cached = true;
        } else {
            return Err(CoreError::InvalidValue {
                field: "info",
                detail: format!("unexpected argument '{arg}'"),
            });
        }
    }
    let mut link = match open_device() {
        Ok(l) => l,
        Err(CoreError::DeviceBusy { waited_ms }) => {
            if allow_cached
                && let Ok(sock) = gui_socket_path()
                && let Ok(ipc) = query_status(&sock)
                && cached_info_matches_selector(&ipc, selected_device())
            {
                if json {
                    println!(
                        "{}",
                        serde_json::to_string_pretty(&format_cached_info_json(&ipc))?
                    );
                } else {
                    print!("{}", format_cached_info_text(&ipc));
                }
                return Ok(());
            }
            return Err(CoreError::DeviceBusy { waited_ms });
        }
        Err(err) => return Err(err),
    };
    let st = read_status(&mut link)?;
    let fleet = FleetRegistry::load_default().unwrap_or_default();
    let alias = fleet
        .find_by_controller_mac(st.device_info.mac)
        .or_else(|| fleet.match_discovered(link.device()))
        .map(|e| e.alias.clone());
    let fw_str = st.device_info.firmware_string();
    let fw_compat = evaluate_fw_compat(&st.device_info);
    let fw_warning = fw_compat.warning_message(&fw_str);
    if json {
        let out = serde_json::json!({
            "path": link.device().hidraw_path.display().to_string(),
            "alias": alias,
            "usb_serial": link.device().usb_serial,
            "connection": st.connection,
            "device_info": st.device_info,
            "pad_fw": fw_str,
            "fw_compat": fw_compat,
            "fw_warning": fw_warning,
            "pad_mac": st.device_info.mac_string(),
            "dongle_fw": st.dongle_version.map(|v| v.firmware_hex()),
            "dongle_mac": st.dongle_mac.as_ref().map(format_mac),
            "stick_trigger_cal_status": st.stick_trigger_cal_status,
            "gyro_cal_status": st.gyro_cal_status,
        });
        println!("{}", serde_json::to_string_pretty(&out)?);
        return Ok(());
    }
    println!("path:        {}", link.device().hidraw_path.display());
    if let Some(a) = alias {
        println!("alias:       {a}");
    }
    println!("connection:  {}", st.connection);
    println!("device_type: {} (Super Nova)", st.device_info.device_type);
    println!("pad_fw:      {fw_str} ({})", fw_compat.as_str());
    if let Some(warn) = fw_warning {
        println!("fw_warning:  {warn}");
    }
    println!("pad_mac:     {}", st.device_info.mac_string());
    if st.device_info.charging {
        println!("battery:     charging (0xFF)");
    } else if let Some(pct) = st.device_info.battery_percent {
        println!("battery:     {pct}%");
    } else {
        println!("battery:     unknown");
    }
    println!("theme_id:    {}", st.device_info.theme_id);
    if let Some(ver) = st.dongle_version {
        println!("dongle_fw:   {}", ver.firmware_hex());
    }
    if let Some(mac) = st.dongle_mac {
        println!("dongle_mac:  {}", format_mac(&mac));
    }
    println!(
        "cal_status:  stick/trigger={:#04x} gyro={:#04x}",
        st.stick_trigger_cal_status, st.gyro_cal_status
    );
    Ok(())
}

fn cmd_save(args: &[String]) -> Result<(), CoreError> {
    let (json, rest) = strip_json_flag(args);
    if let Some(extra) = rest.first() {
        return Err(CoreError::InvalidValue {
            field: "save",
            detail: format!("unexpected argument '{extra}'"),
        });
    }
    let mut link = open_device_for_write()?;
    save_config_page(&mut link)?;
    if json {
        println!(
            "{}",
            serde_json::to_string_pretty(&serde_json::json!({ "saved": true }))?
        );
    } else {
        println!("Saved configuration to flash (0x08/0x03 OK).");
    }
    Ok(())
}

fn decode_block(snap: &BackupFile, key: &str) -> Result<Vec<u8>, CoreError> {
    let hex = snap
        .blocks
        .get(key)
        .ok_or_else(|| CoreError::InvalidBackup(format!("missing block '{key}'")))?;
    from_hex(hex)
}

fn cmd_dump(args: &[String]) -> Result<(), CoreError> {
    let (json, rest) = strip_json_flag(args);
    if let Some(extra) = rest.first() {
        return Err(CoreError::InvalidValue {
            field: "dump",
            detail: format!("unexpected argument '{extra}'"),
        });
    }
    let mut link = open_device()?;
    let snap = read_snapshot(&mut link, true)?;
    if json {
        println!("{}", serde_json::to_string_pretty(&snap)?);
        return Ok(());
    }

    let vib = parse_vibrate_param(&decode_block(&snap, "vibrate_param")?)?;
    println!(
        "Vibration:   L={} R={} (trig_mode={}/{} trig_lvl={}/{})",
        vib.left_grip,
        vib.right_grip,
        vib.left_trigger_mode,
        vib.right_trigger_mode,
        vib.left_trigger_level,
        vib.right_trigger_level
    );

    let lp = parse_light_param(&decode_block(&snap, "light_param")?)?;
    println!(
        "RGB:         mode={:?} brightness={} speed={}",
        lp.mode, lp.brightness, lp.speed
    );
    for z in LightZone::UI_ZONES {
        let key = format!("light_color/{:02x}", z as u8);
        if let Ok(raw) = decode_block(&snap, &key)
            && let Ok(lc) = parse_light_color(&raw)
        {
            println!(
                "  zone {:?} ({:#04x}): led0=({:#04x}/{}/{}), led1=({:#04x}/{}/{}), led2=({:#04x}/{}/{}), led3=({:#04x}/{}/{})",
                z,
                lc.zone,
                lc.leds[0].h.0,
                lc.leds[0].s,
                lc.leds[0].v,
                lc.leds[1].h.0,
                lc.leds[1].s,
                lc.leds[1].v,
                lc.leds[2].h.0,
                lc.leds[2].s,
                lc.leds[2].v,
                lc.leds[3].h.0,
                lc.leds[3].s,
                lc.leds[3].v,
            );
        }
    }

    let dpad = parse_dpad_param(&decode_block(&snap, "dpad_param")?)?;
    println!(
        "D-pad/Sys:   type={} mode={} layout={:?} smart_start_stop={} fast_trigger={} macro_switch={}",
        dpad.dpad_type,
        dpad.mode,
        dpad.layout,
        dpad.smart_start_stop,
        dpad.fast_trigger,
        dpad.macro_switch
    );

    for (idx, label) in [(0u8, "LS"), (1u8, "RS")] {
        let sc = parse_stick_curve(&decode_block(&snap, &format!("stick_curve/{idx:02x}/00"))?)?;
        let sm = parse_stick_mapping(&decode_block(&snap, &format!("stick_mapping/{idx:02x}"))?)?;
        println!(
            "Stick {label}:    dz={}..{} anti={}..{} shape={} curve={} curv={} ratio={} pts={:?} | mode={} inv=({},{}) angle={} sens=({},{})",
            sc.points.begin_deadzone,
            sc.points.end_deadzone,
            sc.points.begin_anti_deadzone,
            sc.points.end_anti_deadzone,
            sc.shape,
            sc.curve_type,
            sc.curvature,
            sc.axis_ratio,
            sc.points.control_points,
            sm.mode,
            sm.invert_x,
            sm.invert_y,
            sm.angle,
            sm.mouse_sens_x,
            sm.mouse_sens_y
        );
    }

    for (idx, label) in [(0u8, "LT"), (1u8, "RT")] {
        let tp = parse_trigger_param(&decode_block(&snap, &format!("trigger_param/{idx:02x}"))?)?;
        println!(
            "Trigger {label}:  dz={}..{} anti={}..{} hair_mode={} ({}..{}) curve={} curv={} pts={:?}",
            tp.points.begin_deadzone,
            tp.points.end_deadzone,
            tp.points.begin_anti_deadzone,
            tp.points.end_anti_deadzone,
            tp.hair_mode,
            tp.hair_begin,
            tp.hair_end,
            tp.curve_type,
            tp.curvature,
            tp.points.control_points
        );
    }

    let mc = parse_motion_curve(&decode_block(&snap, "motion_curve/00")?)?;
    let mm = parse_motion_mapping(&decode_block(&snap, "motion_mapping")?)?;
    println!(
        "Motion:      mode={} sensor={} axes={} key={:#04x} trig={} sens=({},{}) inv=({},{}) | dz={}..{} curve={} curv={}",
        mm.mode,
        mm.sensor_type,
        mm.shooting_mode,
        mm.key,
        mm.trigger,
        mm.stick_sens_x,
        mm.stick_sens_y,
        mm.invert_x,
        mm.invert_y,
        mc.points.begin_deadzone,
        mc.points.end_deadzone,
        mc.curve_type,
        mc.curvature
    );

    let mut non_default_keys = 0usize;
    for key_id in KEY_ID_RANGE {
        let k = parse_key_mapping(&decode_block(
            &snap,
            &format!("key_mapping/00/{key_id:02x}"),
        )?)?;
        let is_default = k.mapping_type == 1
            && k.count == 1
            && k.codes[0] == k.source_key
            && !k.toggle
            && k.turbo_mode == 0;
        if !is_default {
            non_default_keys += 1;
            println!(
                "  remap {:#04x}: type={} count={} codes={:02x?} toggle={} turbo=({},{})",
                k.source_key,
                k.mapping_type,
                k.count,
                k.codes,
                k.toggle,
                k.turbo_mode,
                k.turbo_times
            );
        }
    }
    if non_default_keys == 0 {
        println!("Keymaps:     all default (0x00..=0x2d)");
    }

    let mut active_macros = 0usize;
    for mk in MACRO_KEYS {
        for idx in 0..supernova_core::model::MAX_MACRO_STEPS {
            let k = format!("macro_step/{mk:02x}/{idx:02x}");
            let Some(hex) = snap.blocks.get(&k) else {
                break;
            };
            let st = parse_macro_step(&from_hex(hex)?)?;
            if st.is_empty() {
                break;
            }
            active_macros += 1;
            println!(
                "  macro {}[{idx}]: trigger={} loop={} ({}ms) type={} count={} codes={:02x?} {}..{}ms",
                button_name(mk).unwrap_or("?"),
                st.trigger,
                st.loop_enabled,
                st.loop_time.to_ms(),
                st.mapping_type,
                st.count,
                st.codes,
                st.start_time.to_ms(),
                st.end_time.to_ms()
            );
        }
    }
    if active_macros == 0 {
        println!("Macros:      none active (L4/R4 empty)");
    }
    Ok(())
}

fn cmd_backup(args: &[String]) -> Result<(), CoreError> {
    let mut with_macros = false;
    let mut out_path: Option<&str> = None;
    for a in args {
        if a == "--with-macros" {
            with_macros = true;
        } else if out_path.is_none() {
            out_path = Some(a.as_str());
        } else {
            return Err(CoreError::InvalidValue {
                field: "backup args",
                detail: format!("unexpected argument '{a}'"),
            });
        }
    }
    let path_str = out_path.ok_or_else(|| CoreError::InvalidValue {
        field: "backup path",
        detail: "usage: supernova-ctl backup <file.json> [--with-macros]".to_owned(),
    })?;
    let mut link = open_device()?;
    let snap = read_snapshot(&mut link, with_macros)?;
    let count = snap.blocks.len();
    save_backup_json(Path::new(path_str), &snap)?;
    println!("Saved {count} blocks to {path_str}");
    Ok(())
}

fn cmd_diff(args: &[String]) -> Result<(), CoreError> {
    let (json, rest) = strip_json_flag(args);
    let path_str = rest
        .first()
        .copied()
        .ok_or_else(|| CoreError::InvalidValue {
            field: "diff path",
            detail: "usage: supernova-ctl diff <backup.json> [--json]".to_owned(),
        })?;
    if let Some(extra) = rest.get(1) {
        return Err(CoreError::InvalidValue {
            field: "diff",
            detail: format!("unexpected argument '{extra}'"),
        });
    }
    let backup = load_backup_json(Path::new(path_str))?;
    let has_macros = backup.blocks.keys().any(|k| k.starts_with("macro_step/"));
    let mut link = open_device()?;
    let current = read_snapshot(&mut link, has_macros)?;
    let diffs = diff_snapshots(&backup, &current);
    if json {
        println!("{}", serde_json::to_string_pretty(&diffs)?);
        return Ok(());
    }
    if diffs.is_empty() {
        println!("No differences — live pad matches {path_str} byte-for-byte.");
        return Ok(());
    }
    println!("{} block(s) differ:", diffs.len());
    for d in diffs {
        println!(
            "  {}\n    backup: {}\n    live:   {}",
            d.key,
            d.before.as_deref().unwrap_or("<missing>"),
            d.after.as_deref().unwrap_or("<missing>")
        );
    }
    Ok(())
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct StreamArgs {
    secs: u64,
    mode: StateReportMode,
    raw: bool,
    only_changed: bool,
    json: bool,
}

fn parse_stream_mode(field: &'static str, val: &str) -> Result<StateReportMode, CoreError> {
    match val.to_ascii_lowercase().as_str() {
        "raw" | "1" => Ok(StateReportMode::Raw),
        "mapped" | "2" => Ok(StateReportMode::Mapped),
        other => Err(CoreError::InvalidValue {
            field,
            detail: format!("expected raw|mapped, got '{other}'"),
        }),
    }
}

fn parse_stream_args(
    cmd: &'static str,
    args: &[String],
    default_raw: bool,
    allow_inspect_flags: bool,
) -> Result<StreamArgs, CoreError> {
    let mut out = StreamArgs {
        secs: 5,
        mode: StateReportMode::Raw,
        raw: default_raw,
        only_changed: false,
        json: false,
    };
    let mut got_secs = false;
    let mut i = 0usize;
    let mode_field = if allow_inspect_flags {
        "inspect --mode"
    } else {
        "monitor --mode"
    };
    while i < args.len() {
        match args[i].as_str() {
            "--mode" => {
                i += 1;
                let val = args.get(i).ok_or_else(|| CoreError::InvalidValue {
                    field: mode_field,
                    detail: "missing value (raw|mapped)".to_owned(),
                })?;
                out.mode = parse_stream_mode(mode_field, val)?;
            }
            "--raw" if !allow_inspect_flags => {
                out.raw = true;
            }
            "--only-changed" if allow_inspect_flags => {
                out.only_changed = true;
            }
            "--json" if allow_inspect_flags => {
                out.json = true;
            }
            s if !got_secs && !s.starts_with('-') => {
                out.secs = s.parse().map_err(|_| CoreError::InvalidValue {
                    field: "seconds",
                    detail: format!("invalid duration '{s}'"),
                })?;
                got_secs = true;
            }
            other => {
                return Err(CoreError::InvalidValue {
                    field: cmd,
                    detail: format!("unexpected argument '{other}'"),
                });
            }
        }
        i += 1;
    }
    Ok(out)
}

fn should_emit_inspect_frame(prev_exists: bool, diffs_empty: bool, only_changed: bool) -> bool {
    !(only_changed && prev_exists && diffs_empty)
}

fn format_inspect_json_line(
    seq: u64,
    raw: &[u8; IN_REPORT_LEN],
    initial: bool,
    diffs: &[ByteDiff],
) -> String {
    serde_json::json!({
        "seq": seq,
        "initial": initial,
        "raw": format_raw_report_hex(raw),
        "diffs": diffs,
    })
    .to_string()
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum StreamAction {
    Skip,
    Counted,
    Stop,
}

fn write_stdout_line(line: &str) -> bool {
    use std::io::Write;
    let mut out = std::io::stdout().lock();
    match writeln!(out, "{line}") {
        Ok(()) => true,
        Err(e) if e.kind() == std::io::ErrorKind::BrokenPipe => false,
        Err(e) => {
            eprintln!("stdout write error: {e}");
            false
        }
    }
}

struct StreamOutcome {
    count: u64,
    interrupted: bool,
    stopped_early: bool,
}

fn run_stream_loop<F>(opts: StreamArgs, mut on_report: F) -> Result<StreamOutcome, CoreError>
where
    F: FnMut(&[u8; IN_REPORT_LEN]) -> StreamAction,
{
    let duration = Duration::from_secs(opts.secs);
    let precheck_deadline =
        Instant::now()
            .checked_add(duration)
            .ok_or_else(|| CoreError::InvalidValue {
                field: "seconds",
                detail: format!("duration '{}s' is too large", opts.secs),
            })?;
    let stop = install_interrupt_handler()?;
    let mut link = open_device()?;
    set_state_report_mode(&mut link, opts.mode)?;

    let deadline = Instant::now()
        .checked_add(duration)
        .unwrap_or(precheck_deadline);
    let mut count = 0u64;
    let mut stopped_early = false;
    let mut loop_err: Option<CoreError> = None;

    while !stop.load(Ordering::Acquire) && Instant::now() < deadline {
        match link.read_raw_report(Duration::from_millis(50)) {
            Ok(Some(raw)) => match on_report(&raw) {
                StreamAction::Skip => {}
                StreamAction::Counted => count += 1,
                StreamAction::Stop => {
                    stopped_early = true;
                    break;
                }
            },
            Ok(None) => {}
            Err(e) => {
                loop_err = Some(e);
                break;
            }
        }
    }

    let interrupted = stop.load(Ordering::Acquire);
    // Always turn off the 125 Hz live stream to save battery and keep 0xFFA0 clean.
    let _ = set_state_report_mode(&mut link, StateReportMode::Off);
    if let Some(e) = loop_err {
        let is_eintr = matches!(
            &e,
            CoreError::Io { source, .. } if source.kind() == std::io::ErrorKind::Interrupted
        );
        if !(interrupted && is_eintr) {
            return Err(e);
        }
    }
    Ok(StreamOutcome {
        count,
        interrupted,
        stopped_early,
    })
}

fn cmd_monitor(args: &[String]) -> Result<(), CoreError> {
    let opts = parse_stream_args("monitor", args, false, false)?;
    let mut last_print = Instant::now() - Duration::from_secs(1);
    let mut prev_raw: Option<[u8; IN_REPORT_LEN]> = None;
    let outcome = run_stream_loop(opts, |raw| {
        if opts.raw {
            if !is_live_state_report(raw) {
                return StreamAction::Skip;
            }
            if !write_stdout_line(&format_raw_report_line(raw, prev_raw.as_ref())) {
                return StreamAction::Stop;
            }
            prev_raw = Some(*raw);
            return StreamAction::Counted;
        }
        if let Some(st) = parse_live_state(raw) {
            if last_print.elapsed() >= Duration::from_millis(100) {
                let btns = st.pressed_buttons();
                let line = format!(
                    "LS=({:3},{:3}) RS=({:3},{:3}) LT={:3} RT={:3} acc=({:6},{:6},{:6}) gyr=({:5},{:5},{:5}) btns={btns:?}",
                    st.ls_x,
                    st.ls_y,
                    st.rs_x,
                    st.rs_y,
                    st.lt,
                    st.rt,
                    st.accel[0],
                    st.accel[1],
                    st.accel[2],
                    st.gyro[0],
                    st.gyro[1],
                    st.gyro[2]
                );
                if !write_stdout_line(&line) {
                    return StreamAction::Stop;
                }
                last_print = Instant::now();
            }
            return StreamAction::Counted;
        }
        StreamAction::Skip
    })?;
    if !outcome.stopped_early {
        let summary = if outcome.interrupted {
            format!(
                "Interrupted — live stream disabled (0x0A/0x02 = Off). Received {} packets.",
                outcome.count
            )
        } else {
            format!(
                "Received {} live state packets in {}s.",
                outcome.count, opts.secs
            )
        };
        let _ = write_stdout_line(&summary);
    }
    Ok(())
}

fn cmd_inspect(args: &[String]) -> Result<(), CoreError> {
    let opts = parse_stream_args("inspect", args, true, true)?;
    let mut prev_raw: Option<[u8; IN_REPORT_LEN]> = None;
    let mut seq = 0u64;
    let mut emitted = 0u64;
    let outcome = run_stream_loop(opts, |raw| {
        if !is_live_state_report(raw) {
            return StreamAction::Skip;
        }
        seq += 1;
        let initial = prev_raw.is_none();
        let diffs = prev_raw
            .as_ref()
            .map(|p| diff_raw_reports(p, raw))
            .unwrap_or_default();
        if should_emit_inspect_frame(!initial, diffs.is_empty(), opts.only_changed) {
            let line = if opts.json {
                format_inspect_json_line(seq, raw, initial, &diffs)
            } else {
                format!(
                    "[{seq:04}] {}",
                    format_raw_report_line(raw, prev_raw.as_ref())
                )
            };
            if !write_stdout_line(&line) {
                return StreamAction::Stop;
            }
            emitted += 1;
        }
        prev_raw = Some(*raw);
        StreamAction::Counted
    })?;
    if !opts.json && !outcome.stopped_early {
        let summary = if outcome.interrupted {
            format!(
                "Interrupted — live stream disabled (0x0A/0x02 = Off). Received {} packets ({emitted} shown).",
                outcome.count
            )
        } else {
            format!(
                "Inspected {} live state packets in {}s ({emitted} shown).",
                outcome.count, opts.secs
            )
        };
        let _ = write_stdout_line(&summary);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn format_cli_error_renders_device_busy_for_stderr_and_json() {
        let err = CoreError::DeviceBusy { waited_ms: 2000 };
        let plain = format_cli_error(&err, false, false);
        assert!(plain.contains("error: device is busy"), "got: {plain}");
        assert!(plain.contains("2000 ms"), "got: {plain}");
        assert!(!plain.contains("--allow-cached"), "got: {plain}");

        let plain_hint = format_cli_error(&err, false, true);
        assert!(
            plain_hint.contains("supernova-ctl info --allow-cached"),
            "got: {plain_hint}"
        );

        let json_str = format_cli_error(&err, true, false);
        let parsed: serde_json::Value = serde_json::from_str(&json_str).expect("valid json");
        assert_eq!(parsed["error"], "device_busy");
        assert!(parsed.get("hint").is_none(), "unexpected hint: {parsed}");
        assert!(
            parsed["message"]
                .as_str()
                .is_some_and(|m| m.contains("device is busy"))
        );

        let json_hint = format_cli_error(&err, true, true);
        let parsed_hint: serde_json::Value = serde_json::from_str(&json_hint).expect("valid json");
        assert!(
            parsed_hint["hint"]
                .as_str()
                .is_some_and(|h| h.contains("--allow-cached")),
            "got: {parsed_hint}"
        );

        let nf = format_cli_error(&CoreError::DeviceNotFound, true, true);
        let nf_v: serde_json::Value = serde_json::from_str(&nf).expect("valid json");
        assert_eq!(nf_v["error"], "device_not_found");
        assert!(nf_v.get("hint").is_none());

        let other = format_cli_error(
            &CoreError::InvalidValue {
                field: "k",
                detail: "bad".to_owned(),
            },
            true,
            true,
        );
        let other_v: serde_json::Value = serde_json::from_str(&other).expect("valid json");
        assert_eq!(other_v["error"], "error");

        let amb = format_cli_error(
            &CoreError::AmbiguousDevice {
                detail: "/dev/hidraw5, /dev/hidraw7".to_owned(),
            },
            true,
            false,
        );
        let amb_v: serde_json::Value = serde_json::from_str(&amb).expect("valid json");
        assert_eq!(amb_v["error"], "ambiguous_device");

        let ufw = format_cli_error(
            &CoreError::UnverifiedFirmware {
                fw: "V1.1.8".to_owned(),
            },
            true,
            false,
        );
        let ufw_v: serde_json::Value = serde_json::from_str(&ufw).expect("valid json");
        assert_eq!(ufw_v["error"], "unverified_firmware");
        assert!(
            ufw_v["message"]
                .as_str()
                .is_some_and(|m| m.contains("--force-unverified-fw"))
        );
    }

    #[test]
    fn should_hint_allow_cached_ignores_device_alias_named_info() {
        let eval = |raw: &[&str]| {
            let owned: Vec<String> = raw.iter().map(|s| (*s).to_owned()).collect();
            let (_, _, stripped) = strip_global_flags(owned).expect("valid flags");
            should_hint_allow_cached(&stripped)
        };
        assert!(!eval(&[]));
        assert!(!eval(&["--device", "info", "dump"]));
        assert!(!eval(&["--device=info", "dump"]));
        assert!(!eval(&["dump"]));
        assert!(!eval(&["info", "--allow-cached"]));
        assert!(!eval(&["info", "--json", "--allow-cached"]));
        assert!(eval(&["info"]));
        assert!(eval(&["info", "--json"]));
        assert!(eval(&["--device", "info", "info"]));
    }

    #[test]
    fn strip_global_flags_parses_device_and_force_unverified_fw() {
        let (sel, force, rest) = strip_global_flags(vec![
            "--device".to_owned(),
            "PadBeta".to_owned(),
            "--force-unverified-fw".to_owned(),
            "save".to_owned(),
            "--json".to_owned(),
        ])
        .expect("ok");
        assert_eq!(sel.as_deref(), Some("PadBeta"));
        assert!(force);
        assert_eq!(rest, vec!["save", "--json"]);

        let (sel2, force2, rest2) =
            strip_global_flags(vec!["info".to_owned(), "--device=hidraw7".to_owned()]).expect("ok");
        assert_eq!(sel2.as_deref(), Some("hidraw7"));
        assert!(!force2);
        assert_eq!(rest2, vec!["info"]);

        assert!(strip_global_flags(vec!["--device".to_owned()]).is_err());
        assert!(strip_global_flags(vec!["--device=".to_owned()]).is_err());
    }

    #[test]
    fn parse_stream_args_handles_monitor_and_inspect_flags() {
        let mon = parse_stream_args(
            "monitor",
            &[
                "2".to_owned(),
                "--mode".to_owned(),
                "mapped".to_owned(),
                "--raw".to_owned(),
            ],
            false,
            false,
        )
        .expect("monitor ok");
        assert_eq!(mon.secs, 2);
        assert_eq!(mon.mode, StateReportMode::Mapped);
        assert!(mon.raw);
        assert!(!mon.only_changed);
        assert!(!mon.json);

        let insp = parse_stream_args(
            "inspect",
            &[
                "3".to_owned(),
                "--only-changed".to_owned(),
                "--json".to_owned(),
            ],
            true,
            true,
        )
        .expect("inspect ok");
        assert_eq!(insp.secs, 3);
        assert_eq!(insp.mode, StateReportMode::Raw);
        assert!(insp.raw);
        assert!(insp.only_changed);
        assert!(insp.json);

        let def_mon = parse_stream_args("monitor", &[], false, false).expect("default monitor");
        assert_eq!(def_mon.secs, 5);
        assert_eq!(def_mon.mode, StateReportMode::Raw);
        assert!(!def_mon.raw);

        assert_eq!(
            parse_stream_mode("monitor --mode", "raw").expect("raw"),
            StateReportMode::Raw
        );
        assert_eq!(
            parse_stream_mode("monitor --mode", "1").expect("1"),
            StateReportMode::Raw
        );
        assert_eq!(
            parse_stream_mode("monitor --mode", "2").expect("2"),
            StateReportMode::Mapped
        );

        let err_field = |res: Result<StreamArgs, CoreError>| match res {
            Err(CoreError::InvalidValue { field, .. }) => field,
            other => panic!("expected InvalidValue, got {other:?}"),
        };
        assert_eq!(
            err_field(parse_stream_args(
                "monitor",
                &["--json".to_owned()],
                false,
                false
            )),
            "monitor"
        );
        assert_eq!(
            err_field(parse_stream_args(
                "monitor",
                &["--only-changed".to_owned()],
                false,
                false
            )),
            "monitor"
        );
        assert_eq!(
            err_field(parse_stream_args(
                "monitor",
                &["--mode".to_owned()],
                false,
                false
            )),
            "monitor --mode"
        );
        assert_eq!(
            err_field(parse_stream_args(
                "monitor",
                &["2".to_owned(), "3".to_owned()],
                false,
                false
            )),
            "monitor"
        );
        assert_eq!(
            err_field(parse_stream_args(
                "inspect",
                &["--raw".to_owned()],
                true,
                true
            )),
            "inspect"
        );
        assert_eq!(
            err_field(parse_stream_args(
                "inspect",
                &["--mode".to_owned()],
                true,
                true
            )),
            "inspect --mode"
        );
        assert_eq!(
            err_field(parse_stream_args(
                "inspect",
                &["--mode".to_owned(), "bad".to_owned()],
                true,
                true
            )),
            "inspect --mode"
        );
        assert_eq!(
            err_field(parse_stream_args(
                "inspect",
                &["abc".to_owned()],
                true,
                true
            )),
            "seconds"
        );
    }

    #[test]
    fn should_emit_inspect_frame_and_json_line() {
        assert!(should_emit_inspect_frame(false, true, true));
        assert!(should_emit_inspect_frame(true, false, true));
        assert!(!should_emit_inspect_frame(true, true, true));
        assert!(should_emit_inspect_frame(true, true, false));

        let mut raw = [0u8; IN_REPORT_LEN];
        raw[0] = 0x06;
        raw[2] = 0x0a;
        raw[3] = 0x03;
        let diffs = [ByteDiff {
            offset: 4,
            prev: 0x80,
            curr: 0x81,
        }];
        let line = format_inspect_json_line(7, &raw, false, &diffs);
        let parsed: serde_json::Value = serde_json::from_str(&line).expect("valid ndjson");
        assert_eq!(parsed["seq"], 7);
        assert_eq!(parsed["initial"], false);
        assert_eq!(parsed["raw"], format_raw_report_hex(&raw));
        assert_eq!(parsed["diffs"][0]["offset"], 4);
        assert_eq!(parsed["diffs"][0]["prev"], 0x80);
        assert_eq!(parsed["diffs"][0]["curr"], 0x81);
    }

    #[test]
    fn cached_info_selector_and_formatters() {
        use supernova_core::model::ConnectionKind;
        let ipc = StatusSnapshot {
            connected: true,
            demo: false,
            busy: true,
            connection: Some(ConnectionKind::Dongle24Ghz),
            battery_percent: Some(61),
            charging: false,
            pad_fw: Some("V1.2.4".to_owned()),
            dongle_fw: Some("0250917A".to_owned()),
            pad_mac: Some("AA:BB:CC:DD:EE:FF".to_owned()),
            alias: Some("PadAlpha".to_owned()),
            active_hidraw: Some("/dev/hidraw7".to_owned()),
            dongle_mac: Some("10:20:30:40:50:60".to_owned()),
            fw_unverified: true,
            updated_at_epoch_ms: 42_000,
            ..StatusSnapshot::default()
        };
        assert!(cached_info_matches_selector(&ipc, None));
        assert!(cached_info_matches_selector(&ipc, Some("padalpha")));
        assert!(cached_info_matches_selector(
            &ipc,
            Some("aa-bb-cc-dd-ee-ff")
        ));
        assert!(cached_info_matches_selector(&ipc, Some("/dev/hidraw7")));
        assert!(!cached_info_matches_selector(&ipc, Some("OtherPad")));
        assert!(!cached_info_matches_selector(
            &ipc,
            Some("11:22:33:44:55:66")
        ));
        assert!(!cached_info_matches_selector(&ipc, Some("/dev/hidraw8")));
        assert!(!cached_info_matches_selector(
            &StatusSnapshot {
                demo: true,
                ..ipc.clone()
            },
            None
        ));

        let j = format_cached_info_json(&ipc);
        assert_eq!(j["cached"], true);
        assert_eq!(j["busy"], true);
        assert_eq!(j["battery_percent"], 61);
        assert_eq!(j["dongle_mac"], "10:20:30:40:50:60");
        assert_eq!(j["fw_unverified"], true);

        let text = format_cached_info_text(&ipc);
        assert!(text.contains("cached via supernova-gui IPC"));
        assert!(text.contains("61%"));
        assert!(text.contains("unverified_older"));
        assert!(text.contains("10:20:30:40:50:60"));
    }
}
