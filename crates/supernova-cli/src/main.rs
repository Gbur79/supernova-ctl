//! Step 2 CLI for GameSir Super Nova (`T4NPro`).
//! All writes use RMW + read-back verification + automatic rollback + auto-backup + SaveConfigPage.

mod commands;

use std::env;
use std::path::Path;
use std::process::ExitCode;
use std::sync::atomic::Ordering;
use std::time::{Duration, Instant};
use supernova_core::error::CoreError;
use supernova_core::ipc::CLI_LOCK_TIMEOUT;
use supernova_core::model::{
    KEY_ID_RANGE, LightZone, MACRO_KEYS, StateReportMode, button_name, format_mac,
};
use supernova_core::ops::{
    ensure_super_nova, install_interrupt_handler, save_config_page, set_state_report_mode,
};
use supernova_core::protocol::{
    parse_dpad_param, parse_key_mapping, parse_light_color, parse_light_param, parse_live_state,
    parse_macro_step, parse_motion_curve, parse_motion_mapping, parse_stick_curve,
    parse_stick_mapping, parse_trigger_param, parse_vibrate_param,
};
use supernova_core::snapshot::{
    BackupFile, diff_snapshots, from_hex, load_backup_json, read_snapshot, read_status,
    save_backup_json,
};
use supernova_core::transport::{HidrawTransport, Link, discover_devices};

/// Opens the first matching config channel, waiting up to `CLI_LOCK_TIMEOUT` (`2 s`)
/// for the shared `HidLock` before returning `CoreError::DeviceBusy`.
pub(crate) fn open_device() -> Result<HidrawTransport, CoreError> {
    HidrawTransport::open_first_wait(CLI_LOCK_TIMEOUT)
}

fn format_cli_error(err: &CoreError, json: bool) -> String {
    if json {
        let code = match err {
            CoreError::DeviceBusy { .. } => "device_busy",
            CoreError::DeviceNotFound => "device_not_found",
            _ => "error",
        };
        serde_json::json!({
            "error": code,
            "message": err.to_string(),
        })
        .to_string()
    } else {
        format!("error: {err}")
    }
}

fn main() -> ExitCode {
    let json = env::args().any(|a| a == "--json");
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(err) => {
            eprintln!("{}", format_cli_error(&err, json));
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

fn run() -> Result<(), CoreError> {
    let args: Vec<String> = env::args().skip(1).collect();
    let Some(cmd) = args.first().map(String::as_str) else {
        print_help();
        return Ok(());
    };
    match cmd {
        "help" | "-h" | "--help" => {
            print_help();
            Ok(())
        }
        "scan" => cmd_scan(&args[1..]),
        "info" => cmd_info(&args[1..]),
        "dump" => cmd_dump(&args[1..]),
        "backup" => cmd_backup(&args[1..]),
        "diff" => cmd_diff(&args[1..]),
        "monitor" => cmd_monitor(&args[1..]),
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
         \tsupernova-ctl scan [--json]            List matching 0xFFA0 if=1 hidraw nodes\n\
         \tsupernova-ctl info [--json]            Show identity, FW, MAC, battery, cal status\n\
         \tsupernova-ctl dump [--json]            Decode and print current pad configuration\n\
         \tsupernova-ctl backup <file.json> [--with-macros]\n\
         \tsupernova-ctl diff <backup.json> [--json]  Compare live pad against a JSON backup\n\
         \tsupernova-ctl monitor [seconds] [--mode raw|mapped]\n\
         \n\
         SAFE WRITES (append --no-save to skip 0x08/0x03, --no-backup to skip auto-backup, --json for JSON output):\n\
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
         \tsupernova-ctl motion get [--json] | set [flags] | curve [--pts x1,y1:x2,y2:x3,y3 ...]"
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

fn cmd_info(args: &[String]) -> Result<(), CoreError> {
    let (json, rest) = strip_json_flag(args);
    if let Some(extra) = rest.first() {
        return Err(CoreError::InvalidValue {
            field: "info",
            detail: format!("unexpected argument '{extra}'"),
        });
    }
    let mut link = open_device()?;
    let st = read_status(&mut link)?;
    if json {
        let out = serde_json::json!({
            "path": link.device().hidraw_path.display().to_string(),
            "connection": st.connection,
            "device_info": st.device_info,
            "pad_fw": st.device_info.firmware_string(),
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
    println!("connection:  {}", st.connection);
    println!("device_type: {} (Super Nova)", st.device_info.device_type);
    println!("pad_fw:      {}", st.device_info.firmware_string());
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
    let mut link = open_device()?;
    ensure_super_nova(&mut link)?;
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

fn cmd_monitor(args: &[String]) -> Result<(), CoreError> {
    let mut secs: u64 = 5;
    let mut mode = StateReportMode::Raw;
    let mut got_secs = false;
    let mut i = 0usize;
    while i < args.len() {
        match args[i].as_str() {
            "--mode" => {
                i += 1;
                let val = args.get(i).ok_or_else(|| CoreError::InvalidValue {
                    field: "monitor --mode",
                    detail: "missing value (raw|mapped)".to_owned(),
                })?;
                mode = match val.to_ascii_lowercase().as_str() {
                    "raw" | "1" => StateReportMode::Raw,
                    "mapped" | "2" => StateReportMode::Mapped,
                    other => {
                        return Err(CoreError::InvalidValue {
                            field: "monitor --mode",
                            detail: format!("expected raw|mapped, got '{other}'"),
                        });
                    }
                };
            }
            s if !got_secs => {
                secs = s.parse().map_err(|_| CoreError::InvalidValue {
                    field: "seconds",
                    detail: format!("invalid duration '{s}'"),
                })?;
                got_secs = true;
            }
            other => {
                return Err(CoreError::InvalidValue {
                    field: "monitor",
                    detail: format!("unexpected argument '{other}'"),
                });
            }
        }
        i += 1;
    }
    let stop = install_interrupt_handler()?;
    let mut link = open_device()?;
    set_state_report_mode(&mut link, mode)?;

    let deadline = Instant::now() + Duration::from_secs(secs);
    let mut count = 0u64;
    let mut last_print = Instant::now() - Duration::from_secs(1);
    let mut loop_err: Option<CoreError> = None;

    while !stop.load(Ordering::Acquire) && Instant::now() < deadline {
        match link.read_raw_report(Duration::from_millis(50)) {
            Ok(Some(raw)) => {
                if let Some(st) = parse_live_state(&raw) {
                    count += 1;
                    if last_print.elapsed() >= Duration::from_millis(100) {
                        let btns = st.pressed_buttons();
                        println!(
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
                        last_print = Instant::now();
                    }
                }
            }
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
    if interrupted {
        println!("Interrupted — live stream disabled (0x0A/0x02 = Off). Received {count} packets.");
    } else {
        println!("Received {count} live state packets in {secs}s.");
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn format_cli_error_renders_device_busy_for_stderr_and_json() {
        let err = CoreError::DeviceBusy { waited_ms: 2000 };
        let plain = format_cli_error(&err, false);
        assert!(plain.contains("error: device is busy"), "got: {plain}");
        assert!(plain.contains("2000 ms"), "got: {plain}");

        let json_str = format_cli_error(&err, true);
        let parsed: serde_json::Value = serde_json::from_str(&json_str).expect("valid json");
        assert_eq!(parsed["error"], "device_busy");
        assert!(
            parsed["message"]
                .as_str()
                .is_some_and(|m| m.contains("device is busy"))
        );

        let nf = format_cli_error(&CoreError::DeviceNotFound, true);
        let nf_v: serde_json::Value = serde_json::from_str(&nf).expect("valid json");
        assert_eq!(nf_v["error"], "device_not_found");

        let other = format_cli_error(
            &CoreError::InvalidValue {
                field: "k",
                detail: "bad".to_owned(),
            },
            true,
        );
        let other_v: serde_json::Value = serde_json::from_str(&other).expect("valid json");
        assert_eq!(other_v["error"], "error");
    }
}
