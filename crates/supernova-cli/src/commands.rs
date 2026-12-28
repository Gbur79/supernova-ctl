//! Step 2 safe write CLI commands for `supernova-ctl`.
//! Every mutation uses `supernova_core::ops` (RMW + read-back + rollback + auto-backup + SaveConfigPage).

use std::path::Path;
use std::sync::atomic::Ordering;
use std::thread;
use std::time::{Duration, Instant};
use supernova_core::error::CoreError;
use supernova_core::fleet::FleetRegistry;
use supernova_core::imu::{
    BiasCalState, DEFAULT_BIAS_SAMPLES, GyroBiasCalibrator, MAX_BIAS_SAMPLES, MIN_BIAS_SAMPLES,
    format_bias_dps, gyro_bias_mlsb_to_dps,
};
use supernova_core::model::{
    DpadLayout, HairTriggerMode, HsvLed, KEY_L4, KEY_R4, LightColor, LightMode, LightZone,
    MAX_MACRO_STEPS, MacroTick, Percent, StateReportMode, StickShape, TURBO_MAX_HZ, WireHue,
    button_name, format_mac, parse_button_id, parse_hid_key_code, turbo_mode_for_times,
};
use supernova_core::ops::{
    WriteOptions, WriteResult, clear_macro, install_interrupt_handler, read_dpad_param,
    read_key_mapping, read_light_color, read_light_param, read_macro_step, read_macro_steps,
    read_motion_curve, read_motion_mapping, read_stick_curve, read_stick_mapping,
    read_trigger_param, read_vibrate, restore_backup, set_macro_step, set_state_report_mode,
    test_vibrate, update_dpad_param, update_key_mapping, update_light_color, update_light_param,
    update_motion_curve, update_motion_mapping, update_stick_curve, update_stick_mapping,
    update_trigger_param, update_vibrate,
};
use supernova_core::protocol::parse_live_state;
use supernova_core::snapshot::{load_backup_json, read_status};
use supernova_core::transport::Link;

/// Maps every canonical `supernova_core::ops::ALL_OP_NAMES` entry to its `supernova-ctl` command.
#[cfg(test)]
pub const CLI_OP_MAP: &[(&str, &str)] = &[
    ("status", "info"),
    ("snapshot", "backup"),
    ("diff", "diff"),
    ("restore_backup", "restore"),
    ("save_config_page", "save"),
    ("state_report_mode", "monitor"),
    ("vibrate", "vibrate"),
    ("test_vibrate", "vibrate test"),
    ("light_param", "rgb"),
    ("light_color", "rgb color"),
    ("dpad_param", "dpad"),
    ("stick_curve", "stick curve"),
    ("stick_mapping", "stick map"),
    ("trigger_param", "trigger"),
    ("key_mapping", "key"),
    ("motion_curve", "motion curve"),
    ("motion_mapping", "motion set"),
    ("macro_step", "macro"),
];

fn invalid(field: &'static str, detail: impl Into<String>) -> CoreError {
    CoreError::InvalidValue {
        field,
        detail: detail.into(),
    }
}

fn parse_u8(field: &'static str, s: &str) -> Result<u8, CoreError> {
    let lower = s.trim().to_ascii_lowercase();
    let res = if let Some(h) = lower.strip_prefix("0x") {
        u8::from_str_radix(h, 16)
    } else {
        lower.parse::<u8>()
    };
    res.map_err(|_| invalid(field, format!("invalid u8 '{s}'")))
}

fn parse_u16(field: &'static str, s: &str) -> Result<u16, CoreError> {
    s.trim()
        .parse::<u16>()
        .map_err(|_| invalid(field, format!("invalid u16 '{s}'")))
}

fn parse_u32(field: &'static str, s: &str) -> Result<u32, CoreError> {
    s.trim()
        .parse::<u32>()
        .map_err(|_| invalid(field, format!("invalid integer '{s}'")))
}

fn parse_u64(field: &'static str, s: &str) -> Result<u64, CoreError> {
    s.trim()
        .parse::<u64>()
        .map_err(|_| invalid(field, format!("invalid integer '{s}'")))
}

fn parse_bool(field: &'static str, s: &str) -> Result<bool, CoreError> {
    match s.trim().to_ascii_lowercase().as_str() {
        "1" | "on" | "true" | "yes" => Ok(true),
        "0" | "off" | "false" | "no" => Ok(false),
        _ => Err(invalid(field, format!("expected on|off, got '{s}'"))),
    }
}

fn parse_pct(field: &'static str, s: &str) -> Result<u8, CoreError> {
    let v = parse_u8(field, s)?;
    Ok(Percent::new(v)?.get())
}

fn strip_write_flags<'a>(
    cmd: &'static str,
    args: &'a [String],
    allow_dry_run: bool,
) -> Result<(WriteOptions, bool, bool, Vec<&'a str>), CoreError> {
    let mut opts = WriteOptions::default();
    let mut dry_run = false;
    let mut json = false;
    let mut rest = Vec::with_capacity(args.len());
    for a in args {
        match a.as_str() {
            "--no-save" => opts.save = false,
            "--no-backup" => opts.auto_backup = false,
            "--json" => json = true,
            "--dry-run" => {
                if !allow_dry_run {
                    return Err(invalid(cmd, "--dry-run is only supported by 'restore'"));
                }
                dry_run = true;
            }
            _ => rest.push(a.as_str()),
        }
    }
    Ok((opts, dry_run, json, rest))
}

fn parse_control_points(s: &str) -> Result<[(u8, u8); 3], CoreError> {
    let mut pts = [(0u8, 0u8); 3];
    let mut count = 0usize;
    for pair in s.split(':') {
        if count >= 3 {
            return Err(invalid(
                "pts",
                "expected exactly 3 points x1,y1:x2,y2:x3,y3",
            ));
        }
        let (xs, ys) = pair
            .split_once(',')
            .ok_or_else(|| invalid("pts", format!("expected x,y pair, got '{pair}'")))?;
        pts[count] = (parse_pct("pts.x", xs)?, parse_pct("pts.y", ys)?);
        count += 1;
    }
    if count != 3 {
        return Err(invalid(
            "pts",
            "expected exactly 3 points x1,y1:x2,y2:x3,y3",
        ));
    }
    Ok(pts)
}

fn reject_extra_args(cmd: &'static str, extra: &[&str]) -> Result<(), CoreError> {
    if let Some(first) = extra.first() {
        return Err(invalid(cmd, format!("unexpected argument '{first}'")));
    }
    Ok(())
}

fn next_val<'a>(
    args: &'a [&'a str],
    i: &mut usize,
    flag: &'static str,
) -> Result<&'a str, CoreError> {
    *i += 1;
    args.get(*i)
        .copied()
        .ok_or_else(|| invalid(flag, format!("missing value for {flag}")))
}

macro_rules! emit_write_status {
    ($label:expr, $res:expr, $json:expr) => {
        if $json {
            println!("{}", serde_json::to_string_pretty($res)?);
        } else {
            print_write_status($label, $res);
        }
    };
}

fn print_write_status<T>(label: &str, res: &WriteResult<T>) {
    if !res.changed {
        println!("{label}: unchanged (no write issued).");
        return;
    }
    if let Some(ref p) = res.backup_path {
        println!("auto-backup: {}", p.display());
    }
    if res.saved {
        println!("{label}: updated, verified, and saved (0x08/0x03).");
    } else {
        println!("{label}: updated and verified in RAM (--no-save; not committed to flash).");
    }
}

fn parse_light_mode(s: &str) -> Result<LightMode, CoreError> {
    match s.trim().to_ascii_lowercase().as_str() {
        "off" | "0" => Ok(LightMode::Off),
        "static" | "always" | "1" => Ok(LightMode::Static),
        "breathing" | "breath" | "2" => Ok(LightMode::Breathing),
        "colorful" | "phantom" | "3" => Ok(LightMode::Colorful),
        "rainbow" | "streamer" | "4" => Ok(LightMode::Rainbow),
        "radar" | "5" => Ok(LightMode::Radar),
        other => Err(invalid(
            "rgb_mode",
            format!("unknown mode '{other}' (off|static|breathing|colorful|rainbow|radar)"),
        )),
    }
}

fn parse_light_zone(s: &str) -> Result<u8, CoreError> {
    match s.trim().to_ascii_lowercase().as_str() {
        "home" | "0" => Ok(LightZone::Home as u8),
        "pedestal" | "1" => Ok(LightZone::Pedestal as u8),
        "left" | "2" => Ok(LightZone::Left as u8),
        "right" | "3" => Ok(LightZone::Right as u8),
        "panel" | "4" => Ok(LightZone::Panel as u8),
        "abxy" | "5" => Ok(LightZone::Abxy as u8),
        "bayx" | "6" => Ok(LightZone::Bayx as u8),
        other => Err(invalid(
            "rgb_zone",
            format!("unknown zone '{other}' (home|pedestal|left|right|panel|abxy|bayx|0..6)"),
        )),
    }
}

fn parse_hsv_tuple(s: &str) -> Result<HsvLed, CoreError> {
    let mut parts = s.split(',');
    let h = parse_u8(
        "hue",
        parts
            .next()
            .ok_or_else(|| invalid("hsv", "expected H,S,V"))?,
    )?;
    let sat = parse_pct(
        "saturation",
        parts
            .next()
            .ok_or_else(|| invalid("hsv", "expected H,S,V"))?,
    )?;
    let val = parse_pct(
        "value",
        parts
            .next()
            .ok_or_else(|| invalid("hsv", "expected H,S,V"))?,
    )?;
    if parts.next().is_some() {
        return Err(invalid("hsv", format!("expected H,S,V, got '{s}'")));
    }
    Ok(HsvLed {
        h: WireHue(h),
        s: sat,
        v: val,
    })
}

fn parse_stick_id(s: &str) -> Result<u8, CoreError> {
    match s.trim().to_ascii_lowercase().as_str() {
        "l" | "ls" | "left" | "0" => Ok(0),
        "r" | "rs" | "right" | "1" => Ok(1),
        other => Err(invalid(
            "stick",
            format!("unknown stick '{other}' (left|right)"),
        )),
    }
}

fn parse_trigger_id(s: &str) -> Result<u8, CoreError> {
    match s.trim().to_ascii_lowercase().as_str() {
        "l" | "lt" | "l2" | "0" => Ok(0),
        "r" | "rt" | "r2" | "1" => Ok(1),
        other => Err(invalid(
            "trigger",
            format!("unknown trigger '{other}' (lt|rt)"),
        )),
    }
}

fn parse_macro_key(s: &str) -> Result<u8, CoreError> {
    match s.trim().to_ascii_lowercase().as_str() {
        "l4" | "fl1" | "m1" | "36" | "0x24" => Ok(KEY_L4),
        "r4" | "fr1" | "m2" | "37" | "0x25" => Ok(KEY_R4),
        other => Err(invalid(
            "macro_key",
            format!("expected l4|r4, got '{other}'"),
        )),
    }
}

fn parse_trigger_behavior(s: &str) -> Result<u8, CoreError> {
    match s.trim().to_ascii_lowercase().as_str() {
        "off" | "0" => Ok(0),
        "oneshot" | "one-shot" | "1" => Ok(1),
        "hold" | "2" => Ok(2),
        "always" | "always-on" | "3" => Ok(3),
        other => Err(invalid(
            "trigger_behavior",
            format!("expected off|oneshot|hold|always, got '{other}'"),
        )),
    }
}

pub fn cmd_restore(args: &[String]) -> Result<(), CoreError> {
    let (opts, dry_run, json, rest) = strip_write_flags("restore", args, true)?;
    let path_str = rest.first().ok_or_else(|| {
        invalid(
            "restore path",
            "usage: supernova-ctl restore <backup.json> [--dry-run] [--no-save] [--no-backup] [--json]",
        )
    })?;
    reject_extra_args("restore", &rest[1..])?;
    let backup = load_backup_json(Path::new(path_str))?;
    let mut link = if dry_run {
        crate::open_device()?
    } else {
        crate::open_device_for_write()?
    };
    let report = restore_backup(&mut link, &backup, opts, dry_run)?;
    if json {
        println!("{}", serde_json::to_string_pretty(&report)?);
        return Ok(());
    }
    if let Some(ref p) = report.backup_path {
        println!("auto-backup: {}", p.display());
    }
    if dry_run {
        println!(
            "Dry-run: {} block(s) would change, {} unchanged.",
            report.changed_blocks.len(),
            report.unchanged_blocks
        );
        for key in &report.changed_blocks {
            println!("  would update: {key}");
        }
        return Ok(());
    }
    if report.changed_blocks.is_empty() {
        println!("No changes needed — live pad already matches {path_str}.");
        return Ok(());
    }
    println!(
        "Restored {} block(s) ({} unchanged), saved={}.",
        report.changed_blocks.len(),
        report.unchanged_blocks,
        report.saved
    );
    Ok(())
}

pub fn cmd_vibrate(args: &[String]) -> Result<(), CoreError> {
    let (opts, _dry, json, rest) = strip_write_flags("vibrate", args, false)?;
    let sub = rest.first().copied().unwrap_or("get");
    match sub {
        "get" => {
            if rest.len() > 1 {
                reject_extra_args("vibrate get", &rest[1..])?;
            }
            let mut link = crate::open_device()?;
            let v = read_vibrate(&mut link)?;
            if json {
                println!("{}", serde_json::to_string_pretty(&v)?);
                return Ok(());
            }
            println!(
                "left_grip={} right_grip={} lt_mode={} rt_mode={} lt_level={} rt_level={}",
                v.left_grip,
                v.right_grip,
                v.left_trigger_mode,
                v.right_trigger_mode,
                v.left_trigger_level,
                v.right_trigger_level
            );
            Ok(())
        }
        "test" => {
            let lg = parse_pct(
                "left_grip",
                rest.get(1).copied().ok_or_else(|| {
                    invalid(
                        "vibrate test",
                        "usage: vibrate test <l_grip> <r_grip> [lt] [rt] [ms]",
                    )
                })?,
            )?;
            let rg = parse_pct(
                "right_grip",
                rest.get(2)
                    .copied()
                    .ok_or_else(|| invalid("vibrate test", "missing <r_grip>"))?,
            )?;
            let lt = match rest.get(3) {
                Some(s) => parse_pct("left_trigger", s)?,
                None => 0,
            };
            let rt = match rest.get(4) {
                Some(s) => parse_pct("right_trigger", s)?,
                None => 0,
            };
            let ms = match rest.get(5) {
                Some(s) => parse_u64("ms", s)?.min(2000),
                None => 300,
            };
            if rest.len() > 6 {
                reject_extra_args("vibrate test", &rest[6..])?;
            }
            let stop = install_interrupt_handler()?;
            let mut link = crate::open_device_for_write()?;
            test_vibrate(&mut link, lg, rg, lt, rt)?;
            let mut interrupted = false;
            if ms > 0 {
                let deadline = Instant::now() + Duration::from_millis(ms);
                while Instant::now() < deadline {
                    if stop.load(Ordering::Acquire) {
                        interrupted = true;
                        break;
                    }
                    let rem = deadline.saturating_duration_since(Instant::now());
                    thread::sleep(rem.min(Duration::from_millis(25)));
                }
                test_vibrate(&mut link, 0, 0, 0, 0)?;
            }
            if json {
                println!(
                    "{}",
                    serde_json::to_string_pretty(&serde_json::json!({
                        "left_grip": lg,
                        "right_grip": rg,
                        "left_trigger": lt,
                        "right_trigger": rt,
                        "ms": ms,
                        "interrupted": interrupted,
                        "ram_only": true,
                    }))?
                );
            } else if interrupted {
                println!("Vibration pulse interrupted — motors stopped (0/0/0/0).");
            } else {
                println!("Vibration pulse done ({lg}/{rg}/{lt}/{rt}, {ms} ms; RAM-only).");
            }
            Ok(())
        }
        "set" => {
            let mut left = None;
            let mut right = None;
            let mut lt_mode = None;
            let mut rt_mode = None;
            let mut lt_lvl = None;
            let mut rt_lvl = None;
            let mut i = 1usize;
            while i < rest.len() {
                match rest[i] {
                    "--left" => {
                        left = Some(Percent::new(parse_u8(
                            "left",
                            next_val(&rest, &mut i, "--left")?,
                        )?)?)
                    }
                    "--right" => {
                        right = Some(Percent::new(parse_u8(
                            "right",
                            next_val(&rest, &mut i, "--right")?,
                        )?)?)
                    }
                    "--lt-mode" => {
                        lt_mode = Some(parse_u8("lt_mode", next_val(&rest, &mut i, "--lt-mode")?)?)
                    }
                    "--rt-mode" => {
                        rt_mode = Some(parse_u8("rt_mode", next_val(&rest, &mut i, "--rt-mode")?)?)
                    }
                    "--lt-level" => {
                        lt_lvl = Some(Percent::new(parse_u8(
                            "lt_level",
                            next_val(&rest, &mut i, "--lt-level")?,
                        )?)?)
                    }
                    "--rt-level" => {
                        rt_lvl = Some(Percent::new(parse_u8(
                            "rt_level",
                            next_val(&rest, &mut i, "--rt-level")?,
                        )?)?)
                    }
                    other => return Err(invalid("vibrate set", format!("unknown flag '{other}'"))),
                }
                i += 1;
            }
            let mut link = crate::open_device_for_write()?;
            let res = update_vibrate(&mut link, opts, |v| {
                if let Some(x) = left {
                    v.left_grip = x;
                }
                if let Some(x) = right {
                    v.right_grip = x;
                }
                if let Some(x) = lt_mode {
                    v.left_trigger_mode = x;
                }
                if let Some(x) = rt_mode {
                    v.right_trigger_mode = x;
                }
                if let Some(x) = lt_lvl {
                    v.left_trigger_level = x;
                }
                if let Some(x) = rt_lvl {
                    v.right_trigger_level = x;
                }
                Ok(())
            })?;
            emit_write_status!("vibrate", &res, json);
            Ok(())
        }
        other => Err(invalid(
            "vibrate",
            format!("unknown subcommand '{other}' (get|set|test)"),
        )),
    }
}

pub fn cmd_rgb(args: &[String]) -> Result<(), CoreError> {
    let (opts, _dry, json, rest) = strip_write_flags("rgb", args, false)?;
    let sub = rest.first().copied().unwrap_or("get");
    match sub {
        "get" => {
            if rest.len() > 1 {
                reject_extra_args("rgb get", &rest[1..])?;
            }
            let mut link = crate::open_device()?;
            let lp = read_light_param(&mut link)?;
            let mut zones = Vec::with_capacity(LightZone::UI_ZONES.len());
            for z in LightZone::UI_ZONES {
                zones.push((z, read_light_color(&mut link, z as u8)?));
            }
            if json {
                let out = serde_json::json!({
                    "param": lp,
                    "zones": zones.iter().map(|(z, lc)| serde_json::json!({
                        "name": format!("{z:?}"),
                        "color": lc,
                    })).collect::<Vec<_>>(),
                });
                println!("{}", serde_json::to_string_pretty(&out)?);
                return Ok(());
            }
            println!(
                "mode={:?} ({}) brightness={} speed={}",
                lp.mode, lp.mode as u8, lp.brightness, lp.speed
            );
            for (z, lc) in zones {
                println!(
                    "  {:?} ({:#04x}): {:?}",
                    z,
                    lc.zone,
                    lc.leds.map(|l| (l.h.0, l.s, l.v))
                );
            }
            Ok(())
        }
        "set" => {
            let mut mode = None;
            let mut brightness = None;
            let mut speed = None;
            let mut i = 1usize;
            while i < rest.len() {
                match rest[i] {
                    "--mode" => mode = Some(parse_light_mode(next_val(&rest, &mut i, "--mode")?)?),
                    "--brightness" => {
                        brightness = Some(Percent::new(parse_u8(
                            "brightness",
                            next_val(&rest, &mut i, "--brightness")?,
                        )?)?)
                    }
                    "--speed" => {
                        speed = Some(Percent::new(parse_u8(
                            "speed",
                            next_val(&rest, &mut i, "--speed")?,
                        )?)?)
                    }
                    other => return Err(invalid("rgb set", format!("unknown flag '{other}'"))),
                }
                i += 1;
            }
            let mut link = crate::open_device_for_write()?;
            let res = update_light_param(&mut link, opts, |lp| {
                if let Some(m) = mode {
                    lp.mode = m;
                }
                if let Some(b) = brightness {
                    lp.brightness = b;
                }
                if let Some(s) = speed {
                    lp.speed = s;
                }
                Ok(())
            })?;
            emit_write_status!("rgb", &res, json);
            Ok(())
        }
        "color" => {
            let zone_str = rest
                .get(1)
                .copied()
                .ok_or_else(|| invalid("rgb color", "usage: rgb color <zone> [--all H,S,V] [--led <0..3> H,S,V] [--hue-deg <0..359>]"))?;
            let zone = parse_light_zone(zone_str)?;
            let active_leds = LightZone::try_from_u8(zone)?.active_led_count();
            let mut all_hsv: Option<HsvLed> = None;
            let mut per_led: Vec<(usize, HsvLed)> = Vec::new();
            let mut hue_deg: Option<u16> = None;
            let mut i = 2usize;
            while i < rest.len() {
                match rest[i] {
                    "--all" => all_hsv = Some(parse_hsv_tuple(next_val(&rest, &mut i, "--all")?)?),
                    "--led" => {
                        let idx =
                            usize::from(parse_u8("led_index", next_val(&rest, &mut i, "--led")?)?);
                        if idx >= active_leds {
                            return Err(invalid(
                                "led_index",
                                format!(
                                    "zone '{zone_str}' only supports {active_leds} active LED(s) (0..{})",
                                    active_leds
                                ),
                            ));
                        }
                        let hsv = parse_hsv_tuple(next_val(&rest, &mut i, "--led")?)?;
                        per_led.push((idx, hsv));
                    }
                    "--hue-deg" => {
                        let deg = parse_u16("hue_deg", next_val(&rest, &mut i, "--hue-deg")?)?;
                        if deg > 359 {
                            return Err(invalid("hue_deg", format!("{deg} out of range 0..=359")));
                        }
                        hue_deg = Some(deg);
                    }
                    other => return Err(invalid("rgb color", format!("unknown flag '{other}'"))),
                }
                i += 1;
            }
            let mut link = crate::open_device_for_write()?;
            let res = update_light_color(&mut link, zone, opts, |lc| {
                apply_light_color_edit(lc, active_leds, all_hsv, &per_led, hue_deg);
                Ok(())
            })?;
            emit_write_status!(&format!("rgb color zone={zone}"), &res, json);
            Ok(())
        }
        other => Err(invalid(
            "rgb",
            format!("unknown subcommand '{other}' (get|set|color)"),
        )),
    }
}

pub fn cmd_dpad(args: &[String]) -> Result<(), CoreError> {
    let (opts, _dry, json, rest) = strip_write_flags("dpad", args, false)?;
    let sub = rest.first().copied().unwrap_or("get");
    match sub {
        "get" => {
            if rest.len() > 1 {
                reject_extra_args("dpad get", &rest[1..])?;
            }
            let mut link = crate::open_device()?;
            let d = read_dpad_param(&mut link)?;
            if json {
                println!("{}", serde_json::to_string_pretty(&d)?);
                return Ok(());
            }
            println!(
                "type={} mode={} layout={:?} smart_start_stop={} fast_trigger={} macro_switch={}",
                d.dpad_type, d.mode, d.layout, d.smart_start_stop, d.fast_trigger, d.macro_switch
            );
            Ok(())
        }
        "set" => {
            let mut dtype = None;
            let mut dmode = None;
            let mut layout = None;
            let mut smart = None;
            let mut fast = None;
            let mut i = 1usize;
            while i < rest.len() {
                match rest[i] {
                    "--type" => {
                        dtype = Some(
                            match next_val(&rest, &mut i, "--type")?
                                .to_ascii_lowercase()
                                .as_str()
                            {
                                "8way" | "8" | "0" => 0,
                                "4way" | "4" | "1" => 1,
                                other => {
                                    return Err(invalid(
                                        "dpad_type",
                                        format!("expected 8way|4way, got '{other}'"),
                                    ));
                                }
                            },
                        );
                    }
                    "--mode" => {
                        dmode = Some(
                            match next_val(&rest, &mut i, "--mode")?
                                .to_ascii_lowercase()
                                .as_str()
                            {
                                "off" | "0" => 0,
                                "dpad-ls" | "1" => 1,
                                "dpad-rs" | "2" => 2,
                                "ls-rs" | "3" => 3,
                                other => {
                                    return Err(invalid(
                                        "dpad_mode",
                                        format!(
                                            "expected off|dpad-ls|dpad-rs|ls-rs, got '{other}'"
                                        ),
                                    ));
                                }
                            },
                        );
                    }
                    "--layout" => {
                        layout = Some(
                            match next_val(&rest, &mut i, "--layout")?
                                .to_ascii_lowercase()
                                .as_str()
                            {
                                "abxy" | "xbox" | "1" => DpadLayout::AbxyXbox,
                                "bayx" | "switch" | "ns" | "2" => DpadLayout::BayxSwitch,
                                other => {
                                    return Err(invalid(
                                        "dpad_layout",
                                        format!("expected abxy|bayx, got '{other}'"),
                                    ));
                                }
                            },
                        );
                    }
                    "--smart-start-stop" => {
                        smart = Some(parse_bool(
                            "smart_start_stop",
                            next_val(&rest, &mut i, "--smart-start-stop")?,
                        )?)
                    }
                    "--fast-trigger" => {
                        fast = Some(parse_bool(
                            "fast_trigger",
                            next_val(&rest, &mut i, "--fast-trigger")?,
                        )?)
                    }
                    other => return Err(invalid("dpad set", format!("unknown flag '{other}'"))),
                }
                i += 1;
            }
            let mut link = crate::open_device_for_write()?;
            let res = update_dpad_param(&mut link, opts, |d| {
                if let Some(x) = dtype {
                    d.dpad_type = x;
                }
                if let Some(x) = dmode {
                    d.mode = x;
                }
                if let Some(x) = layout {
                    d.layout = x;
                }
                if let Some(x) = smart {
                    d.smart_start_stop = x;
                }
                if let Some(x) = fast {
                    d.fast_trigger = x;
                }
                Ok(())
            })?;
            emit_write_status!("dpad", &res, json);
            Ok(())
        }
        other => Err(invalid(
            "dpad",
            format!("unknown subcommand '{other}' (get|set)"),
        )),
    }
}

pub fn cmd_stick(args: &[String]) -> Result<(), CoreError> {
    let (opts, _dry, json, rest) = strip_write_flags("stick", args, false)?;
    let stick_str = rest
        .first()
        .copied()
        .ok_or_else(|| invalid("stick", "usage: stick <left|right> <get|curve|map> [flags]"))?;
    let stick = parse_stick_id(stick_str)?;
    let sub = rest.get(1).copied().unwrap_or("get");
    match sub {
        "get" => {
            if rest.len() > 2 {
                reject_extra_args("stick get", &rest[2..])?;
            }
            let mut link = crate::open_device()?;
            let sc = read_stick_curve(&mut link, stick)?;
            let sm = read_stick_mapping(&mut link, stick)?;
            if json {
                let out = serde_json::json!({ "curve": sc, "map": sm });
                println!("{}", serde_json::to_string_pretty(&out)?);
                return Ok(());
            }
            println!(
                "curve: shape={} dz={}..{} anti={}..{} type={} curv={} ratio={} pts={:?}",
                sc.shape,
                sc.points.begin_deadzone,
                sc.points.end_deadzone,
                sc.points.begin_anti_deadzone,
                sc.points.end_anti_deadzone,
                sc.curve_type,
                sc.curvature,
                sc.axis_ratio,
                sc.points.control_points
            );
            println!(
                "map:   mode={} state={} inv=({},{}) angle={} range={}..{} mouse_sens=({},{}) mouse_inv=({},{})",
                sm.mode,
                sm.state,
                sm.invert_x,
                sm.invert_y,
                sm.angle,
                sm.inner_trigger_range,
                sm.outer_trigger_range,
                sm.mouse_sens_x,
                sm.mouse_sens_y,
                sm.mouse_invert_x,
                sm.mouse_invert_y
            );
            Ok(())
        }
        "curve" => {
            let mut shape = None;
            let mut dz = None;
            let mut anti_dz = None;
            let mut end_dz = None;
            let mut end_anti = None;
            let mut ctype = None;
            let mut curv = None;
            let mut ratio = None;
            let mut pts = None;
            let mut i = 2usize;
            while i < rest.len() {
                match rest[i] {
                    "--shape" => {
                        shape = Some(
                            match next_val(&rest, &mut i, "--shape")?
                                .to_ascii_lowercase()
                                .as_str()
                            {
                                "raw" | "square" | "0" => StickShape::RawSquare as u8,
                                "circle" | "radial" | "1" => StickShape::CircleRadial as u8,
                                other => {
                                    return Err(invalid(
                                        "shape",
                                        format!("expected raw|circle, got '{other}'"),
                                    ));
                                }
                            },
                        );
                    }
                    "--dz" => dz = Some(parse_pct("dz", next_val(&rest, &mut i, "--dz")?)?),
                    "--anti-dz" => {
                        anti_dz = Some(parse_pct("anti_dz", next_val(&rest, &mut i, "--anti-dz")?)?)
                    }
                    "--end-dz" => {
                        end_dz = Some(parse_pct("end_dz", next_val(&rest, &mut i, "--end-dz")?)?)
                    }
                    "--end-anti-dz" => {
                        end_anti = Some(parse_pct(
                            "end_anti_dz",
                            next_val(&rest, &mut i, "--end-anti-dz")?,
                        )?)
                    }
                    "--type" => {
                        ctype = Some(parse_u8("curve_type", next_val(&rest, &mut i, "--type")?)?)
                    }
                    "--curvature" => {
                        curv = Some(parse_pct(
                            "curvature",
                            next_val(&rest, &mut i, "--curvature")?,
                        )?)
                    }
                    "--ratio" => {
                        ratio = Some(parse_pct("ratio", next_val(&rest, &mut i, "--ratio")?)?)
                    }
                    "--pts" => pts = Some(parse_control_points(next_val(&rest, &mut i, "--pts")?)?),
                    other => return Err(invalid("stick curve", format!("unknown flag '{other}'"))),
                }
                i += 1;
            }
            let mut link = crate::open_device_for_write()?;
            let res = update_stick_curve(&mut link, stick, opts, |c| {
                if let Some(x) = shape {
                    c.shape = x;
                }
                if let Some(x) = dz {
                    c.points.begin_deadzone = x;
                }
                if let Some(x) = anti_dz {
                    c.points.begin_anti_deadzone = x;
                }
                if let Some(x) = end_dz {
                    c.points.end_deadzone = x;
                }
                if let Some(x) = end_anti {
                    c.points.end_anti_deadzone = x;
                }
                if let Some(x) = ctype {
                    c.curve_type = x;
                }
                if let Some(x) = curv {
                    c.curvature = x;
                }
                if let Some(x) = ratio {
                    c.axis_ratio = x;
                }
                if let Some(x) = pts {
                    c.points.control_points = x;
                }
                Ok(())
            })?;
            emit_write_status!(&format!("stick {stick_str} curve"), &res, json);
            Ok(())
        }
        "map" => {
            let mut inv_x = None;
            let mut inv_y = None;
            let mut angle = None;
            let mut inner = None;
            let mut outer = None;
            let mut mode = None;
            let mut state = None;
            let mut msx = None;
            let mut msy = None;
            let mut mix = None;
            let mut miy = None;
            let mut i = 2usize;
            while i < rest.len() {
                match rest[i] {
                    "--invert-x" => {
                        inv_x = Some(parse_bool(
                            "invert_x",
                            next_val(&rest, &mut i, "--invert-x")?,
                        )?)
                    }
                    "--invert-y" => {
                        inv_y = Some(parse_bool(
                            "invert_y",
                            next_val(&rest, &mut i, "--invert-y")?,
                        )?)
                    }
                    "--angle" => {
                        angle = Some(parse_pct("angle", next_val(&rest, &mut i, "--angle")?)?)
                    }
                    "--inner" => {
                        inner = Some(parse_pct("inner", next_val(&rest, &mut i, "--inner")?)?)
                    }
                    "--outer" => {
                        outer = Some(parse_pct("outer", next_val(&rest, &mut i, "--outer")?)?)
                    }
                    "--mode" => mode = Some(parse_u8("mode", next_val(&rest, &mut i, "--mode")?)?),
                    "--state" => {
                        state = Some(parse_u8("state", next_val(&rest, &mut i, "--state")?)?)
                    }
                    "--mouse-sens-x" => {
                        msx = Some(parse_pct(
                            "mouse_sens_x",
                            next_val(&rest, &mut i, "--mouse-sens-x")?,
                        )?)
                    }
                    "--mouse-sens-y" => {
                        msy = Some(parse_pct(
                            "mouse_sens_y",
                            next_val(&rest, &mut i, "--mouse-sens-y")?,
                        )?)
                    }
                    "--mouse-invert-x" => {
                        mix = Some(parse_bool(
                            "mouse_invert_x",
                            next_val(&rest, &mut i, "--mouse-invert-x")?,
                        )?)
                    }
                    "--mouse-invert-y" => {
                        miy = Some(parse_bool(
                            "mouse_invert_y",
                            next_val(&rest, &mut i, "--mouse-invert-y")?,
                        )?)
                    }
                    other => return Err(invalid("stick map", format!("unknown flag '{other}'"))),
                }
                i += 1;
            }
            let mut link = crate::open_device_for_write()?;
            let res = update_stick_mapping(&mut link, stick, opts, |m| {
                if let Some(x) = inv_x {
                    m.invert_x = x;
                }
                if let Some(x) = inv_y {
                    m.invert_y = x;
                }
                if let Some(x) = angle {
                    m.angle = x;
                }
                if let Some(x) = inner {
                    m.inner_trigger_range = x;
                }
                if let Some(x) = outer {
                    m.outer_trigger_range = x;
                }
                if let Some(x) = mode {
                    m.mode = x;
                }
                if let Some(x) = state {
                    m.state = x;
                }
                if let Some(x) = msx {
                    m.mouse_sens_x = x;
                }
                if let Some(x) = msy {
                    m.mouse_sens_y = x;
                }
                if let Some(x) = mix {
                    m.mouse_invert_x = x;
                }
                if let Some(x) = miy {
                    m.mouse_invert_y = x;
                }
                Ok(())
            })?;
            emit_write_status!(&format!("stick {stick_str} map"), &res, json);
            Ok(())
        }
        other => Err(invalid(
            "stick",
            format!("unknown subcommand '{other}' (get|curve|map)"),
        )),
    }
}

pub fn cmd_trigger(args: &[String]) -> Result<(), CoreError> {
    let (opts, _dry, json, rest) = strip_write_flags("trigger", args, false)?;
    let trig_str = rest
        .first()
        .copied()
        .ok_or_else(|| invalid("trigger", "usage: trigger <lt|rt> <get|set> [flags]"))?;
    let trig = parse_trigger_id(trig_str)?;
    let sub = rest.get(1).copied().unwrap_or("get");
    match sub {
        "get" => {
            if rest.len() > 2 {
                reject_extra_args("trigger get", &rest[2..])?;
            }
            let mut link = crate::open_device()?;
            let t = read_trigger_param(&mut link, trig)?;
            if json {
                println!("{}", serde_json::to_string_pretty(&t)?);
                return Ok(());
            }
            println!(
                "hair_mode={} ({}..{}) dz={}..{} anti={}..{} curve={} curv={} pts={:?}",
                t.hair_mode,
                t.hair_begin,
                t.hair_end,
                t.points.begin_deadzone,
                t.points.end_deadzone,
                t.points.begin_anti_deadzone,
                t.points.end_anti_deadzone,
                t.curve_type,
                t.curvature,
                t.points.control_points
            );
            Ok(())
        }
        "set" => {
            let mut hair = None;
            let mut hair_begin = None;
            let mut hair_end = None;
            let mut dz = None;
            let mut anti_dz = None;
            let mut end_dz = None;
            let mut end_anti = None;
            let mut ctype = None;
            let mut curv = None;
            let mut pts = None;
            let mut i = 2usize;
            while i < rest.len() {
                match rest[i] {
                    "--hair" => {
                        hair = Some(
                            match next_val(&rest, &mut i, "--hair")?
                                .to_ascii_lowercase()
                                .as_str()
                            {
                                "off" | "linear" | "0" => HairTriggerMode::LinearOff as u8,
                                "adaptive" | "1" => HairTriggerMode::AdaptiveFast as u8,
                                "fixed" | "2" => HairTriggerMode::FixedFast as u8,
                                other => {
                                    return Err(invalid(
                                        "hair",
                                        format!("expected off|adaptive|fixed, got '{other}'"),
                                    ));
                                }
                            },
                        );
                    }
                    "--hair-begin" => {
                        hair_begin = Some(parse_pct(
                            "hair_begin",
                            next_val(&rest, &mut i, "--hair-begin")?,
                        )?)
                    }
                    "--hair-end" => {
                        hair_end = Some(parse_pct(
                            "hair_end",
                            next_val(&rest, &mut i, "--hair-end")?,
                        )?)
                    }
                    "--dz" => dz = Some(parse_pct("dz", next_val(&rest, &mut i, "--dz")?)?),
                    "--anti-dz" => {
                        anti_dz = Some(parse_pct("anti_dz", next_val(&rest, &mut i, "--anti-dz")?)?)
                    }
                    "--end-dz" => {
                        end_dz = Some(parse_pct("end_dz", next_val(&rest, &mut i, "--end-dz")?)?)
                    }
                    "--end-anti-dz" => {
                        end_anti = Some(parse_pct(
                            "end_anti_dz",
                            next_val(&rest, &mut i, "--end-anti-dz")?,
                        )?)
                    }
                    "--type" => {
                        ctype = Some(parse_u8("curve_type", next_val(&rest, &mut i, "--type")?)?)
                    }
                    "--curvature" => {
                        curv = Some(parse_pct(
                            "curvature",
                            next_val(&rest, &mut i, "--curvature")?,
                        )?)
                    }
                    "--pts" => pts = Some(parse_control_points(next_val(&rest, &mut i, "--pts")?)?),
                    other => return Err(invalid("trigger set", format!("unknown flag '{other}'"))),
                }
                i += 1;
            }
            let mut link = crate::open_device_for_write()?;
            let res = update_trigger_param(&mut link, trig, opts, |t| {
                if let Some(x) = hair {
                    t.hair_mode = x;
                }
                if let Some(x) = hair_begin {
                    t.hair_begin = x;
                }
                if let Some(x) = hair_end {
                    t.hair_end = x;
                }
                if let Some(x) = dz {
                    t.points.begin_deadzone = x;
                }
                if let Some(x) = anti_dz {
                    t.points.begin_anti_deadzone = x;
                }
                if let Some(x) = end_dz {
                    t.points.end_deadzone = x;
                }
                if let Some(x) = end_anti {
                    t.points.end_anti_deadzone = x;
                }
                if let Some(x) = ctype {
                    t.curve_type = x;
                }
                if let Some(x) = curv {
                    t.curvature = x;
                }
                if let Some(x) = pts {
                    t.points.control_points = x;
                }
                Ok(())
            })?;
            emit_write_status!(&format!("trigger {trig_str}"), &res, json);
            Ok(())
        }
        other => Err(invalid(
            "trigger",
            format!("unknown subcommand '{other}' (get|set)"),
        )),
    }
}

pub fn cmd_key(args: &[String]) -> Result<(), CoreError> {
    let (opts, _dry, json, rest) = strip_write_flags("key", args, false)?;
    let btn_str = rest.first().copied().ok_or_else(|| {
        invalid(
            "key",
            "usage: key <btn> <get|reset|disable|map|kb|mouse|media|toggle|turbo> ...",
        )
    })?;
    let key_id = parse_button_id(btn_str)?;
    let sub = rest.get(1).copied().unwrap_or("get");
    match sub {
        "get" => {
            if rest.len() > 2 {
                reject_extra_args("key get", &rest[2..])?;
            }
            let mut link = crate::open_device()?;
            let km = read_key_mapping(&mut link, key_id)?;
            if json {
                println!("{}", serde_json::to_string_pretty(&km)?);
                return Ok(());
            }
            println!(
                "key={} ({:#04x}) type={} count={} codes={:02x?} toggle={} turbo_mode={} turbo_times={}",
                button_name(km.source_key).unwrap_or("?"),
                km.source_key,
                km.mapping_type,
                km.count,
                km.codes,
                km.toggle,
                km.turbo_mode,
                km.turbo_times
            );
            Ok(())
        }
        "reset" => {
            if rest.len() > 2 {
                reject_extra_args("key reset", &rest[2..])?;
            }
            let mut link = crate::open_device_for_write()?;
            let res = update_key_mapping(&mut link, key_id, opts, |km| {
                km.toggle = false;
                km.turbo_mode = 0;
                km.turbo_times = 1;
                km.mapping_type = 1;
                km.count = 1;
                km.codes = [key_id, 0, 0, 0];
                Ok(())
            })?;
            emit_write_status!(&format!("key {btn_str} reset"), &res, json);
            Ok(())
        }
        "disable" => {
            if rest.len() > 2 {
                reject_extra_args("key disable", &rest[2..])?;
            }
            let mut link = crate::open_device_for_write()?;
            let res = update_key_mapping(&mut link, key_id, opts, |km| {
                km.turbo_mode = 0;
                km.turbo_times = 1;
                km.mapping_type = 0;
                km.count = 0;
                km.codes = [0; 4];
                Ok(())
            })?;
            emit_write_status!(&format!("key {btn_str} disable"), &res, json);
            Ok(())
        }
        "map" => {
            let target_str = rest
                .get(2)
                .copied()
                .ok_or_else(|| invalid("key map", "usage: key <btn> map <target[,target...]>"))?;
            reject_extra_args("key map", &rest[3..])?;
            let mut codes = [0u8; 4];
            let mut count = 0usize;
            for part in target_str.split(',') {
                if count >= 4 {
                    return Err(invalid("key map", "maximum 4 combo targets"));
                }
                codes[count] = parse_button_id(part)?;
                count += 1;
            }
            let mut link = crate::open_device_for_write()?;
            let res = update_key_mapping(&mut link, key_id, opts, |km| {
                km.mapping_type = 1;
                km.count = u8::try_from(count).unwrap_or(4);
                km.codes = codes;
                Ok(())
            })?;
            emit_write_status!(&format!("key {btn_str} map"), &res, json);
            Ok(())
        }
        "kb" => {
            let k_str = rest
                .get(2)
                .copied()
                .ok_or_else(|| invalid("key kb", "usage: key <btn> kb <hid_key> [--mod <mask>]"))?;
            let hid_code = parse_hid_key_code(k_str)?;
            let mut mods = 0u8;
            let mut i = 3usize;
            while i < rest.len() {
                match rest[i] {
                    "--mod" => mods = parse_u8("mod", next_val(&rest, &mut i, "--mod")?)?,
                    other => return Err(invalid("key kb", format!("unknown flag '{other}'"))),
                }
                i += 1;
            }
            let mut link = crate::open_device_for_write()?;
            let res = update_key_mapping(&mut link, key_id, opts, |km| {
                km.mapping_type = 2;
                km.count = 2;
                km.codes = [mods, hid_code, 0, 0];
                Ok(())
            })?;
            emit_write_status!(&format!("key {btn_str} kb"), &res, json);
            Ok(())
        }
        "mouse" => {
            let m_str = rest.get(2).copied().ok_or_else(|| {
                invalid(
                    "key mouse",
                    "usage: key <btn> mouse <left|right|middle|btn5|btn4|wheel-up|wheel-down>",
                )
            })?;
            reject_extra_args("key mouse", &rest[3..])?;
            let (scroll, btn_mask) = match m_str.to_ascii_lowercase().as_str() {
                "left" => (0, 0x01),
                "right" => (0, 0x02),
                "middle" => (0, 0x04),
                "btn5" => (0, 0x08),
                "btn4" => (0, 0x10),
                "wheel-up" => (1, 0),
                "wheel-down" => (255, 0),
                other => {
                    return Err(invalid(
                        "key mouse",
                        format!("unknown mouse action '{other}'"),
                    ));
                }
            };
            let mut link = crate::open_device_for_write()?;
            let res = update_key_mapping(&mut link, key_id, opts, |km| {
                km.mapping_type = 3;
                km.count = 4;
                km.codes = [0, 0, scroll, btn_mask];
                Ok(())
            })?;
            emit_write_status!(&format!("key {btn_str} mouse"), &res, json);
            Ok(())
        }
        "media" => {
            let m_str = rest.get(2).copied().ok_or_else(|| {
                invalid(
                    "key media",
                    "usage: key <btn> media <mute|vol-down|vol-up|mic-mute|play|prev|stop|next>",
                )
            })?;
            reject_extra_args("key media", &rest[3..])?;
            let mask = match m_str.to_ascii_lowercase().as_str() {
                "mute" => 0x01,
                "vol-down" => 0x02,
                "vol-up" => 0x04,
                "mic-mute" => 0x08,
                "play" => 0x10,
                "prev" => 0x20,
                "stop" => 0x40,
                "next" => 0x80,
                other => {
                    return Err(invalid(
                        "key media",
                        format!("unknown media action '{other}'"),
                    ));
                }
            };
            let mut link = crate::open_device_for_write()?;
            let res = update_key_mapping(&mut link, key_id, opts, |km| {
                km.mapping_type = 4;
                km.count = 4;
                km.codes = [0, 0, 0, mask];
                Ok(())
            })?;
            emit_write_status!(&format!("key {btn_str} media"), &res, json);
            Ok(())
        }
        "toggle" => {
            let on = parse_bool(
                "toggle",
                rest.get(2)
                    .copied()
                    .ok_or_else(|| invalid("key toggle", "usage: key <btn> toggle <on|off>"))?,
            )?;
            reject_extra_args("key toggle", &rest[3..])?;
            let mut link = crate::open_device_for_write()?;
            let res = update_key_mapping(&mut link, key_id, opts, |km| {
                km.toggle = on;
                Ok(())
            })?;
            emit_write_status!(&format!("key {btn_str} toggle"), &res, json);
            Ok(())
        }
        "turbo" => {
            let times = parse_u8(
                "turbo",
                rest.get(2)
                    .copied()
                    .ok_or_else(|| invalid("key turbo", "usage: key <btn> turbo <0..30>"))?,
            )?;
            reject_extra_args("key turbo", &rest[3..])?;
            if times > TURBO_MAX_HZ {
                return Err(invalid(
                    "turbo",
                    format!("{times} out of range 0..={TURBO_MAX_HZ}"),
                ));
            }
            let mut link = crate::open_device_for_write()?;
            let res = update_key_mapping(&mut link, key_id, opts, |km| {
                km.turbo_mode = turbo_mode_for_times(times);
                km.turbo_times = if times == 0 { 1 } else { times };
                Ok(())
            })?;
            emit_write_status!(&format!("key {btn_str} turbo"), &res, json);
            Ok(())
        }
        other => Err(invalid("key", format!("unknown subcommand '{other}'"))),
    }
}

pub fn cmd_macro(args: &[String]) -> Result<(), CoreError> {
    let (opts, _dry, json, rest) = strip_write_flags("macro", args, false)?;
    let key_str = rest
        .first()
        .copied()
        .ok_or_else(|| invalid("macro", "usage: macro <l4|r4> <get|set|clear> ..."))?;
    let key = parse_macro_key(key_str)?;
    let sub = rest.get(1).copied().unwrap_or("get");
    match sub {
        "get" => {
            if rest.get(2).copied() == Some("--all") {
                if rest.len() > 3 {
                    reject_extra_args("macro get --all", &rest[3..])?;
                }
                let mut link = crate::open_device()?;
                let steps = read_macro_steps(&mut link, key)?;
                if json {
                    println!("{}", serde_json::to_string_pretty(&steps)?);
                    return Ok(());
                }
                if steps.is_empty() {
                    println!(
                        "macro {}: empty (0 active steps)",
                        button_name(key).unwrap_or("?")
                    );
                } else {
                    for (idx, step) in steps.iter().enumerate() {
                        println!(
                            "macro {}[{idx}]: trigger={} loop={} ({}ms) type={} count={} codes={:02x?} {}..{}ms",
                            button_name(key).unwrap_or("?"),
                            step.trigger,
                            step.loop_enabled,
                            step.loop_time.to_ms(),
                            step.mapping_type,
                            step.count,
                            step.codes,
                            step.start_time.to_ms(),
                            step.end_time.to_ms()
                        );
                    }
                }
                return Ok(());
            }
            let idx = match rest.get(2) {
                Some(s) => parse_u8("macro_index", s)?,
                None => 0,
            };
            if rest.len() > 3 {
                reject_extra_args("macro get", &rest[3..])?;
            }
            if idx >= MAX_MACRO_STEPS {
                return Err(invalid(
                    "macro_index",
                    format!("{idx} out of range 0..={}", MAX_MACRO_STEPS - 1),
                ));
            }
            let mut link = crate::open_device()?;
            let step = read_macro_step(&mut link, key, idx)?;
            if json {
                println!("{}", serde_json::to_string_pretty(&step)?);
                return Ok(());
            }
            println!(
                "macro {}[{idx}]: trigger={} loop={} ({}ms) type={} count={} codes={:02x?} {}..{}ms",
                button_name(key).unwrap_or("?"),
                step.trigger,
                step.loop_enabled,
                step.loop_time.to_ms(),
                step.mapping_type,
                step.count,
                step.codes,
                step.start_time.to_ms(),
                step.end_time.to_ms()
            );
            Ok(())
        }
        "clear" => {
            let mut leave_vacant = false;
            if rest.len() > 2 {
                for &flag in &rest[2..] {
                    if flag == "--leave-vacant" {
                        leave_vacant = true;
                    } else {
                        return Err(invalid("macro clear", format!("unknown flag '{flag}'")));
                    }
                }
            }
            let mut link = crate::open_device_for_write()?;
            let report = clear_macro(&mut link, key, leave_vacant, opts)?;
            if json {
                println!("{}", serde_json::to_string_pretty(&report)?);
                return Ok(());
            }
            if let Some(ref p) = report.backup_path {
                println!("auto-backup: {}", p.display());
            }
            println!(
                "Cleared macro {} (keymap_restored_to_self={}, saved={}).",
                key_str, report.keymap_restored_to_self, report.saved
            );
            Ok(())
        }
        "set" => {
            let idx = parse_u8("macro_index", rest.get(2).copied().ok_or_else(|| invalid("macro set", "usage: macro <l4|r4> set <idx> --target <btn> --start-ms <ms> --end-ms <ms> [--trigger oneshot|hold|always] [--loop on|off] [--loop-ms <ms>]"))?)?;
            let mut target = None;
            let mut start_ms = None;
            let mut end_ms = None;
            let mut trigger = 1u8; // OneShot default
            let mut loop_enabled = false;
            let mut loop_ms = 0u32;
            let mut i = 3usize;
            while i < rest.len() {
                match rest[i] {
                    "--target" => {
                        target = Some(parse_button_id(next_val(&rest, &mut i, "--target")?)?)
                    }
                    "--start-ms" => {
                        start_ms = Some(parse_u32(
                            "start_ms",
                            next_val(&rest, &mut i, "--start-ms")?,
                        )?)
                    }
                    "--end-ms" => {
                        end_ms = Some(parse_u32("end_ms", next_val(&rest, &mut i, "--end-ms")?)?)
                    }
                    "--trigger" => {
                        trigger = parse_trigger_behavior(next_val(&rest, &mut i, "--trigger")?)?
                    }
                    "--loop" => {
                        loop_enabled = parse_bool("loop", next_val(&rest, &mut i, "--loop")?)?
                    }
                    "--loop-ms" => {
                        loop_ms = parse_u32("loop_ms", next_val(&rest, &mut i, "--loop-ms")?)?
                    }
                    other => return Err(invalid("macro set", format!("unknown flag '{other}'"))),
                }
                i += 1;
            }
            let tgt = target.ok_or_else(|| invalid("macro set", "missing --target <btn>"))?;
            let sm = start_ms.ok_or_else(|| invalid("macro set", "missing --start-ms <ms>"))?;
            let em = end_ms.ok_or_else(|| invalid("macro set", "missing --end-ms <ms>"))?;
            let mut link = crate::open_device_for_write()?;
            let res = set_macro_step(&mut link, key, idx, opts, |st| {
                st.trigger = trigger;
                st.loop_enabled = loop_enabled;
                st.loop_time = MacroTick::from_ms_rounded(loop_ms);
                st.mapping_type = 1;
                st.count = 1;
                st.codes = [tgt, 0, 0, 0];
                st.start_time = MacroTick::from_ms_rounded(sm);
                st.end_time = MacroTick::from_ms_rounded(em);
                Ok(())
            })?;
            emit_write_status!(&format!("macro {key_str}[{idx}]"), &res, json);
            Ok(())
        }
        other => Err(invalid(
            "macro",
            format!("unknown subcommand '{other}' (get|set|clear)"),
        )),
    }
}

pub fn cmd_motion(args: &[String]) -> Result<(), CoreError> {
    let (opts, _dry, json, rest) = strip_write_flags("motion", args, false)?;
    let sub = rest.first().copied().unwrap_or("get");
    match sub {
        "get" => {
            if rest.len() > 1 {
                reject_extra_args("motion get", &rest[1..])?;
            }
            let mut link = crate::open_device()?;
            let mm = read_motion_mapping(&mut link)?;
            let mc = read_motion_curve(&mut link)?;
            if json {
                let out = serde_json::json!({ "map": mm, "curve": mc });
                println!("{}", serde_json::to_string_pretty(&out)?);
                return Ok(());
            }
            println!(
                "map:   mode={} sensor={} axes={} key={:#04x} trig={} sens=({},{}) inv=({},{}) angle={} out_range={}",
                mm.mode,
                mm.sensor_type,
                mm.shooting_mode,
                mm.key,
                mm.trigger,
                mm.stick_sens_x,
                mm.stick_sens_y,
                mm.invert_x,
                mm.invert_y,
                mm.angle,
                mm.output_trigger_range
            );
            println!(
                "curve: dz={}..{} anti={}..{} type={} curv={} ratio={} pts={:?}",
                mc.points.begin_deadzone,
                mc.points.end_deadzone,
                mc.points.begin_anti_deadzone,
                mc.points.end_anti_deadzone,
                mc.curve_type,
                mc.curvature,
                mc.axis_ratio,
                mc.points.control_points
            );
            Ok(())
        }
        "set" => {
            let mut mode = None;
            let mut sensor = None;
            let mut axes = None;
            let mut key = None;
            let mut trig = None;
            let mut sx = None;
            let mut sy = None;
            let mut ix = None;
            let mut iy = None;
            let mut angle = None;
            let mut out_range = None;
            let mut i = 1usize;
            while i < rest.len() {
                match rest[i] {
                    "--mode" => {
                        mode = Some(
                            match next_val(&rest, &mut i, "--mode")?
                                .to_ascii_lowercase()
                                .as_str()
                            {
                                "off" | "0" => 0,
                                "ls" | "left" | "1" => 1,
                                "rs" | "right" | "2" => 2,
                                "key" | "keys" | "3" => 3,
                                "mouse" | "4" => 4,
                                other => {
                                    return Err(invalid(
                                        "motion_mode",
                                        format!("expected off|ls|rs|key|mouse, got '{other}'"),
                                    ));
                                }
                            },
                        );
                    }
                    "--sensor" => {
                        sensor = Some(
                            match next_val(&rest, &mut i, "--sensor")?
                                .to_ascii_lowercase()
                                .as_str()
                            {
                                "gyro" | "shooting" | "0" => 0,
                                "accel" | "racing" | "1" => 1,
                                other => {
                                    return Err(invalid(
                                        "sensor",
                                        format!("expected gyro|accel, got '{other}'"),
                                    ));
                                }
                            },
                        );
                    }
                    "--axes" => {
                        axes = Some(
                            match next_val(&rest, &mut i, "--axes")?
                                .to_ascii_lowercase()
                                .as_str()
                            {
                                "yz" | "0" => 0,
                                "xy" | "1" => 1,
                                "xyz" | "2" => 2,
                                other => {
                                    return Err(invalid(
                                        "axes",
                                        format!("expected yz|xy|xyz, got '{other}'"),
                                    ));
                                }
                            },
                        );
                    }
                    "--key" => key = Some(parse_button_id(next_val(&rest, &mut i, "--key")?)?),
                    "--trigger" => {
                        trig = Some(parse_trigger_behavior(next_val(
                            &rest,
                            &mut i,
                            "--trigger",
                        )?)?)
                    }
                    "--sens" => {
                        let s = parse_pct("sens", next_val(&rest, &mut i, "--sens")?)?;
                        sx = Some(s);
                        sy = Some(s);
                    }
                    "--sens-x" => {
                        sx = Some(parse_pct("sens_x", next_val(&rest, &mut i, "--sens-x")?)?)
                    }
                    "--sens-y" => {
                        sy = Some(parse_pct("sens_y", next_val(&rest, &mut i, "--sens-y")?)?)
                    }
                    "--invert-x" => {
                        ix = Some(parse_bool(
                            "invert_x",
                            next_val(&rest, &mut i, "--invert-x")?,
                        )?)
                    }
                    "--invert-y" => {
                        iy = Some(parse_bool(
                            "invert_y",
                            next_val(&rest, &mut i, "--invert-y")?,
                        )?)
                    }
                    "--angle" => {
                        angle = Some(parse_pct("angle", next_val(&rest, &mut i, "--angle")?)?)
                    }
                    "--output-range" => {
                        out_range = Some(parse_pct(
                            "output_range",
                            next_val(&rest, &mut i, "--output-range")?,
                        )?)
                    }
                    other => return Err(invalid("motion set", format!("unknown flag '{other}'"))),
                }
                i += 1;
            }
            let mut link = crate::open_device_for_write()?;
            let res = update_motion_mapping(&mut link, opts, |m| {
                if let Some(x) = mode {
                    m.mode = x;
                }
                if let Some(x) = sensor {
                    m.sensor_type = x;
                }
                if let Some(x) = axes {
                    m.shooting_mode = x;
                }
                if let Some(x) = key {
                    m.key = x;
                }
                if let Some(x) = trig {
                    m.trigger = x;
                }
                if let Some(x) = sx {
                    m.stick_sens_x = x;
                }
                if let Some(x) = sy {
                    m.stick_sens_y = x;
                }
                if let Some(x) = ix {
                    m.invert_x = x;
                }
                if let Some(x) = iy {
                    m.invert_y = x;
                }
                if let Some(x) = angle {
                    m.angle = x;
                }
                if let Some(x) = out_range {
                    m.output_trigger_range = x;
                }
                Ok(())
            })?;
            emit_write_status!("motion", &res, json);
            Ok(())
        }
        "curve" => {
            let mut dz = None;
            let mut anti_dz = None;
            let mut end_dz = None;
            let mut end_anti = None;
            let mut ctype = None;
            let mut curv = None;
            let mut ratio = None;
            let mut pts = None;
            let mut i = 1usize;
            while i < rest.len() {
                match rest[i] {
                    "--dz" => dz = Some(parse_pct("dz", next_val(&rest, &mut i, "--dz")?)?),
                    "--anti-dz" => {
                        anti_dz = Some(parse_pct("anti_dz", next_val(&rest, &mut i, "--anti-dz")?)?)
                    }
                    "--end-dz" => {
                        end_dz = Some(parse_pct("end_dz", next_val(&rest, &mut i, "--end-dz")?)?)
                    }
                    "--end-anti-dz" => {
                        end_anti = Some(parse_pct(
                            "end_anti_dz",
                            next_val(&rest, &mut i, "--end-anti-dz")?,
                        )?)
                    }
                    "--type" => {
                        ctype = Some(parse_u8("curve_type", next_val(&rest, &mut i, "--type")?)?)
                    }
                    "--curvature" => {
                        curv = Some(parse_pct(
                            "curvature",
                            next_val(&rest, &mut i, "--curvature")?,
                        )?)
                    }
                    "--ratio" => {
                        ratio = Some(parse_pct("ratio", next_val(&rest, &mut i, "--ratio")?)?)
                    }
                    "--pts" => pts = Some(parse_control_points(next_val(&rest, &mut i, "--pts")?)?),
                    other => {
                        return Err(invalid("motion curve", format!("unknown flag '{other}'")));
                    }
                }
                i += 1;
            }
            let mut link = crate::open_device_for_write()?;
            let res = update_motion_curve(&mut link, opts, |c| {
                if let Some(x) = dz {
                    c.points.begin_deadzone = x;
                }
                if let Some(x) = anti_dz {
                    c.points.begin_anti_deadzone = x;
                }
                if let Some(x) = end_dz {
                    c.points.end_deadzone = x;
                }
                if let Some(x) = end_anti {
                    c.points.end_anti_deadzone = x;
                }
                if let Some(x) = ctype {
                    c.curve_type = x;
                }
                if let Some(x) = curv {
                    c.curvature = x;
                }
                if let Some(x) = ratio {
                    c.axis_ratio = x;
                }
                if let Some(x) = pts {
                    c.points.control_points = x;
                }
                Ok(())
            })?;
            emit_write_status!("motion curve", &res, json);
            Ok(())
        }
        "bias" => cmd_motion_bias(&rest[1..], json),
        other => Err(invalid(
            "motion",
            format!("unknown subcommand '{other}' (get|set|curve|bias)"),
        )),
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum MotionBiasAction {
    Show,
    Clear,
    Measure { samples: u32 },
}

fn parse_motion_bias_args(args: &[&str]) -> Result<MotionBiasAction, CoreError> {
    let action = args.first().copied().unwrap_or("show");
    match action {
        "show" => {
            reject_extra_args("motion bias show", args.get(1..).unwrap_or(&[]))?;
            Ok(MotionBiasAction::Show)
        }
        "clear" => {
            reject_extra_args("motion bias clear", &args[1..])?;
            Ok(MotionBiasAction::Clear)
        }
        "measure" => {
            let mut samples = DEFAULT_BIAS_SAMPLES;
            let mut iter = args[1..].iter().copied();
            while let Some(flag) = iter.next() {
                match flag {
                    "--samples" => {
                        let raw = iter
                            .next()
                            .ok_or_else(|| invalid("--samples", "missing value for --samples"))?;
                        let parsed = raw.parse::<u32>().map_err(|_| {
                            invalid(
                                "samples",
                                format!(
                                    "expected integer {MIN_BIAS_SAMPLES}..={MAX_BIAS_SAMPLES}, got '{raw}'"
                                ),
                            )
                        })?;
                        if !(MIN_BIAS_SAMPLES..=MAX_BIAS_SAMPLES).contains(&parsed) {
                            return Err(invalid(
                                "samples",
                                format!(
                                    "expected integer {MIN_BIAS_SAMPLES}..={MAX_BIAS_SAMPLES}, got {parsed}"
                                ),
                            ));
                        }
                        samples = parsed;
                    }
                    other => {
                        return Err(invalid(
                            "motion bias measure",
                            format!("unknown flag '{other}'"),
                        ));
                    }
                }
            }
            Ok(MotionBiasAction::Measure { samples })
        }
        other => Err(invalid(
            "motion bias",
            format!("unknown action '{other}' (show|measure|clear)"),
        )),
    }
}

/// Host-side per-MAC gyroscope bias calibration (`show` / `measure` / `clear`).
/// Never writes to pad hardware or sends `0x0A/0x07`.
fn cmd_motion_bias(args: &[&str], json: bool) -> Result<(), CoreError> {
    match parse_motion_bias_args(args)? {
        MotionBiasAction::Show => {
            let mut link = crate::open_device()?;
            let st = read_status(&mut link)?;
            let mac = st.device_info.mac;
            let fleet = FleetRegistry::load_default()?;
            let bias = fleet
                .find_by_controller_mac(mac)
                .and_then(|e| e.gyro_bias_mlsb);
            if json {
                let dps = bias.map(gyro_bias_mlsb_to_dps);
                println!(
                    "{}",
                    serde_json::to_string_pretty(&serde_json::json!({
                        "mac": format_mac(&mac),
                        "gyro_bias_mlsb": bias,
                        "gyro_bias_dps": dps,
                    }))?
                );
                return Ok(());
            }
            match bias {
                Some(b) => println!(
                    "mac={} bias_mlsb={b:?} ({})",
                    format_mac(&mac),
                    format_bias_dps(b)
                ),
                None => println!("mac={} bias=none (not calibrated)", format_mac(&mac)),
            }
            Ok(())
        }
        MotionBiasAction::Clear => {
            let mut link = crate::open_device()?;
            let st = read_status(&mut link)?;
            let mac = st.device_info.mac;
            // INVARIANT: release hardware `HidLock` before acquiring `.fleet.json.lock`.
            drop(link);
            FleetRegistry::modify_default(|fleet| fleet.set_gyro_bias_for_mac(mac, None))?;
            if json {
                println!(
                    "{}",
                    serde_json::to_string_pretty(&serde_json::json!({
                        "mac": format_mac(&mac),
                        "cleared": true,
                    }))?
                );
            } else {
                println!("Cleared host-side gyro bias for {}", format_mac(&mac));
            }
            Ok(())
        }
        MotionBiasAction::Measure { samples } => {
            let stop = install_interrupt_handler()?;
            let mut link = crate::open_device()?;
            let st = read_status(&mut link)?;
            let mac = st.device_info.mac;
            let mut cal = GyroBiasCalibrator::default();
            cal.start(samples);
            set_state_report_mode(&mut link, StateReportMode::Raw)?;
            let deadline = Instant::now() + Duration::from_secs(15);
            let result = loop {
                if stop.load(Ordering::Acquire) {
                    break Err(invalid("motion bias measure", "interrupted"));
                }
                if Instant::now() >= deadline {
                    break Err(invalid(
                        "motion bias measure",
                        "timed out waiting for IMU samples",
                    ));
                }
                match link.read_raw_report(Duration::from_millis(50)) {
                    Ok(Some(raw)) => {
                        if let Some(live) = parse_live_state(&raw) {
                            match cal.push(live.gyro) {
                                BiasCalState::Done(bias) => break Ok(bias),
                                BiasCalState::MovedTooMuch => {
                                    break Err(invalid(
                                        "motion bias measure",
                                        "controller moved too much; keep it flat on a table",
                                    ));
                                }
                                BiasCalState::Idle | BiasCalState::Sampling { .. } => {}
                            }
                        }
                    }
                    Ok(None) => {}
                    Err(e) => break Err(e),
                }
            };
            let _ = set_state_report_mode(&mut link, StateReportMode::Off);
            // INVARIANT: release hardware `HidLock` before acquiring `.fleet.json.lock`.
            drop(link);
            let bias = result?;
            FleetRegistry::modify_default(|fleet| fleet.set_gyro_bias_for_mac(mac, Some(bias)))?;
            if json {
                let dps = gyro_bias_mlsb_to_dps(bias);
                println!(
                    "{}",
                    serde_json::to_string_pretty(&serde_json::json!({
                        "mac": format_mac(&mac),
                        "gyro_bias_mlsb": bias,
                        "gyro_bias_dps": dps,
                    }))?
                );
            } else {
                println!(
                    "Saved host-side gyro bias for {}: {:?} ({})",
                    format_mac(&mac),
                    bias,
                    format_bias_dps(bias)
                );
            }
            Ok(())
        }
    }
}

/// Applies RGB edits only to firmware-backed LED slots (`0..active_leds`),
/// preventing spurious read-back mismatches on single-LED zones (`0..=4`).
fn apply_light_color_edit(
    lc: &mut LightColor,
    active_leds: usize,
    all_hsv: Option<HsvLed>,
    per_led: &[(usize, HsvLed)],
    hue_deg: Option<u16>,
) {
    let limit = active_leds.min(lc.leds.len());
    if let Some(hsv) = all_hsv {
        for led in &mut lc.leds[..limit] {
            *led = hsv;
        }
        for led in &mut lc.leds[limit..] {
            *led = HsvLed {
                h: WireHue(0),
                s: 0,
                v: 0,
            };
        }
    }
    for &(idx, hsv) in per_led {
        if let Some(slot) = lc.leds[..limit].get_mut(idx) {
            *slot = hsv;
        }
    }
    if let Some(deg) = hue_deg {
        let wh = WireHue::from_degrees_rounded(deg);
        for led in &mut lc.leds[..limit] {
            led.h = wh;
        }
    }
}

#[cfg(test)]
#[expect(clippy::unwrap_used, reason = "unit test module")]
mod tests {
    use super::*;

    fn svec(items: &[&str]) -> Vec<String> {
        items.iter().map(|s| (*s).to_owned()).collect()
    }

    #[test]
    fn strip_write_flags_enforces_dry_run_restriction() {
        let args = svec(&["set", "--no-save", "--no-backup", "--dry-run", "--json"]);
        assert!(strip_write_flags("rgb", &args, false).is_err());

        let (opts, dry, json, rest) = strip_write_flags("restore", &args, true).unwrap();
        assert!(!opts.save);
        assert!(!opts.auto_backup);
        assert!(dry);
        assert!(json);
        assert_eq!(rest, vec!["set"]);
    }

    #[test]
    fn write_reports_serialize_expected_json_fields() {
        let lp = supernova_core::model::LightParam {
            brightness: Percent::new(80).unwrap(),
            speed: Percent::new(50).unwrap(),
            mode: LightMode::Static,
        };
        let wr = WriteResult {
            before: lp,
            after: lp,
            changed: false,
            saved: false,
            backup_path: None,
        };
        let v: serde_json::Value = serde_json::to_value(&wr).unwrap();
        assert_eq!(v["changed"], false);
        assert_eq!(v["saved"], false);
        assert!(v["before"].is_object() && v["after"].is_object());

        let rep = supernova_core::ops::ClearMacroReport {
            key: KEY_L4,
            keymap_restored_to_self: true,
            saved: true,
            backup_path: None,
        };
        let rv: serde_json::Value = serde_json::to_value(&rep).unwrap();
        assert_eq!(rv["key"], KEY_L4);
        assert_eq!(rv["keymap_restored_to_self"], true);
        assert_eq!(rv["saved"], true);
    }

    #[test]
    fn parse_control_points_validates_format_and_bounds() {
        assert_eq!(
            parse_control_points("20,30:50,55:80,90").unwrap(),
            [(20, 30), (50, 55), (80, 90)]
        );
        assert!(parse_control_points("20,30:50,55").is_err());
        assert!(parse_control_points("20,30:50,55:80,101").is_err());
        assert!(parse_control_points("20,30:50,55:80,90:100,100").is_err());
        assert!(parse_control_points("20:30:50").is_err());
    }

    #[test]
    fn cli_covers_all_canonical_core_ops() {
        for &op in supernova_core::ops::ALL_OP_NAMES {
            assert!(
                CLI_OP_MAP.iter().any(|&(k, _)| k == op),
                "supernova-ctl missing CLI mapping for core op '{op}'"
            );
        }
        assert_eq!(CLI_OP_MAP.len(), supernova_core::ops::ALL_OP_NAMES.len());
    }

    #[test]
    fn reject_extra_args_catches_unexpected_trailing_flags() {
        assert!(reject_extra_args("restore", &[]).is_ok());
        assert!(reject_extra_args("restore", &["--dryrun"]).is_err());
    }

    #[test]
    fn apply_light_color_edit_respects_single_led_and_quad_led_zones() {
        let green = HsvLed {
            h: WireHue(85),
            s: 100,
            v: 50,
        };
        let zero = HsvLed {
            h: WireHue(0),
            s: 0,
            v: 0,
        };
        let mut panel = LightColor {
            zone: LightZone::Panel as u8,
            leds: [zero; 4],
        };
        apply_light_color_edit(&mut panel, 1, Some(green), &[], None);
        assert_eq!(panel.leds, [green, zero, zero, zero]);

        let mut abxy = LightColor {
            zone: LightZone::Abxy as u8,
            leds: [zero; 4],
        };
        apply_light_color_edit(&mut abxy, 4, Some(green), &[], Some(120));
        let expected_h = WireHue::from_degrees_rounded(120);
        assert!(abxy.leds.iter().all(|l| l.h == expected_h && l.s == 100));
    }

    #[test]
    fn parse_hsv_tuple_validates_format_and_bounds() {
        assert_eq!(
            parse_hsv_tuple("42,100,6").unwrap(),
            HsvLed {
                h: WireHue(42),
                s: 100,
                v: 6
            }
        );
        assert!(parse_hsv_tuple("42,101,6").is_err());
        assert!(parse_hsv_tuple("42,100").is_err());
        assert!(parse_hsv_tuple("42,100,6,1").is_err());
    }

    #[test]
    fn parse_motion_bias_args_handles_valid_and_edge_cases() {
        assert_eq!(parse_motion_bias_args(&[]).unwrap(), MotionBiasAction::Show);
        assert_eq!(
            parse_motion_bias_args(&["show"]).unwrap(),
            MotionBiasAction::Show
        );
        assert!(parse_motion_bias_args(&["show", "--extra"]).is_err());

        assert_eq!(
            parse_motion_bias_args(&["clear"]).unwrap(),
            MotionBiasAction::Clear
        );
        assert!(parse_motion_bias_args(&["clear", "--extra"]).is_err());

        assert_eq!(
            parse_motion_bias_args(&["measure"]).unwrap(),
            MotionBiasAction::Measure {
                samples: DEFAULT_BIAS_SAMPLES
            }
        );
        assert_eq!(
            parse_motion_bias_args(&["measure", "--samples", "10"]).unwrap(),
            MotionBiasAction::Measure { samples: 10 }
        );
        assert_eq!(
            parse_motion_bias_args(&["measure", "--samples", "1000"]).unwrap(),
            MotionBiasAction::Measure { samples: 1000 }
        );
        assert!(parse_motion_bias_args(&["measure", "--samples"]).is_err());
        assert!(parse_motion_bias_args(&["measure", "--samples", "9"]).is_err());
        assert!(parse_motion_bias_args(&["measure", "--samples", "1001"]).is_err());
        assert!(parse_motion_bias_args(&["measure", "--samples", "abc"]).is_err());
        assert!(parse_motion_bias_args(&["measure", "--unknown"]).is_err());
        assert!(parse_motion_bias_args(&["bogus"]).is_err());
    }
}
