//! `supernova-ctl doctor usb [--json] [--logs] [--no-redact]` — read-only USB-C diagnostics.
//!
//! Strictly read-only (`sysfs` + `/lib/modules` + optional bounded `journalctl -k`);
//! never opens `/dev/hidraw*` for foreign VID/PIDs and never mutates system configuration.

use std::cell::Cell;
use std::io::{self, IsTerminal, Write};
use std::time::Duration;
use supernova_core::calibration::{
    CalibrationOptions, CalibrationProgress, CalibrationReport, DEFAULT_CALIBRATION_DURATION_SECS,
    DEFAULT_REST_SECS, DriftStatus, MAX_CALIBRATION_DURATION_SECS, MAX_REST_SECS,
    MIN_CALIBRATION_DURATION_SECS, MIN_REST_SECS, SECTOR_COUNT, StickSelection,
    collect_evdev_calibration_with_progress, parse_stick_selection,
};
use supernova_core::error::CoreError;
use supernova_core::fleet::{FleetEntry, FleetRegistry, parse_mac_str};
use supernova_core::fw_intel::{
    FwIntelInputs, FwIntelReport, build_fw_intel_report, inspect_backup_dir_at,
};
use supernova_core::latency::{
    DEFAULT_LATENCY_DURATION_SECS, LatencyOptions, LatencyReport, MAX_LATENCY_DURATION_SECS,
    MAX_RETAINED_INTERVALS, MIN_LATENCY_DURATION_SECS, collect_evdev_latency, parse_event_selector,
};
use supernova_core::ops::{default_backup_dir, default_backup_dir_for_mac};
use supernova_core::snapshot::read_status;
use supernova_core::usb_topology::{
    ForensicsOptions, KernelLogStatus, UsbDoctorFullReport, collect_usb_doctor_full_report,
};

const DOCTOR_USB_USAGE: &str = "usage: supernova-ctl doctor usb [--json] [--logs] [--no-redact]";
const DOCTOR_LATENCY_USAGE: &str =
    "usage: supernova-ctl doctor latency [--duration <1..=60>] [--event <eventN>] [--json]";
const DOCTOR_CALIBRATION_USAGE: &str = "usage: supernova-ctl doctor calibration [--stick <left|right|both>] [--duration <1..=60>] [--rest-secs <0..=30>] [--event <eventN>] [--json]";
const DOCTOR_FIRMWARE_USAGE: &str = "usage: supernova-ctl doctor firmware [--current-fw <Vx.y.z>] [--current-dongle-fw <HEX>] [--with-usb] [--logs] [--json]";

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct DoctorUsbArgs {
    json: bool,
    forensics: ForensicsOptions,
}

fn parse_doctor_usb_args(args: &[String]) -> Result<DoctorUsbArgs, CoreError> {
    let mut json = false;
    let mut include_logs = false;
    let mut redact = true;
    for arg in args {
        match arg.as_str() {
            "--json" => json = true,
            "--logs" => include_logs = true,
            "--no-redact" => redact = false,
            other => {
                return Err(CoreError::InvalidValue {
                    field: "doctor usb",
                    detail: format!("unexpected argument '{other}' ({DOCTOR_USB_USAGE})"),
                });
            }
        }
    }
    Ok(DoctorUsbArgs {
        json,
        forensics: ForensicsOptions {
            include_logs,
            redact,
        },
    })
}

pub fn cmd_doctor(args: &[String]) -> Result<(), CoreError> {
    let Some(sub) = args.first().map(String::as_str) else {
        return Err(CoreError::InvalidValue {
            field: "doctor",
            detail: DOCTOR_USB_USAGE.to_owned(),
        });
    };
    match sub {
        "usb" => cmd_doctor_usb(&args[1..]),
        "latency" => cmd_doctor_latency(&args[1..]),
        "calibration" => cmd_doctor_calibration(&args[1..]),
        "firmware" => cmd_doctor_firmware(&args[1..]),
        "help" | "-h" | "--help" => {
            println!(
                "{DOCTOR_USB_USAGE}\n{DOCTOR_LATENCY_USAGE}\n{DOCTOR_CALIBRATION_USAGE}\n{DOCTOR_FIRMWARE_USAGE}"
            );
            Ok(())
        }
        other => Err(CoreError::InvalidValue {
            field: "doctor",
            detail: format!(
                "unknown doctor subcommand '{other}' (expected usb, latency, calibration, or firmware)"
            ),
        }),
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct DoctorLatencyArgs {
    json: bool,
    opts: LatencyOptions,
}

fn parse_duration_secs(raw: &str) -> Result<u64, CoreError> {
    let secs = raw.trim().parse::<u64>().map_err(|_| CoreError::InvalidValue {
        field: "--duration",
        detail: format!("expected integer seconds in {MIN_LATENCY_DURATION_SECS}..={MAX_LATENCY_DURATION_SECS}, got '{raw}'"),
    })?;
    if !(MIN_LATENCY_DURATION_SECS..=MAX_LATENCY_DURATION_SECS).contains(&secs) {
        return Err(CoreError::InvalidValue {
            field: "--duration",
            detail: format!(
                "duration {secs}s out of range ({MIN_LATENCY_DURATION_SECS}..={MAX_LATENCY_DURATION_SECS})"
            ),
        });
    }
    Ok(secs)
}

fn parse_doctor_latency_args(args: &[String]) -> Result<DoctorLatencyArgs, CoreError> {
    let mut json = false;
    let mut duration_secs = DEFAULT_LATENCY_DURATION_SECS;
    let mut event = None;
    let mut iter = args.iter();
    while let Some(arg) = iter.next() {
        if arg == "--json" {
            json = true;
        } else if arg == "--duration" {
            let val = iter.next().ok_or_else(|| CoreError::InvalidValue {
                field: "--duration",
                detail: format!("missing value after --duration ({DOCTOR_LATENCY_USAGE})"),
            })?;
            duration_secs = parse_duration_secs(val)?;
        } else if let Some(val) = arg.strip_prefix("--duration=") {
            duration_secs = parse_duration_secs(val)?;
        } else if arg == "--event" {
            let val = iter.next().ok_or_else(|| CoreError::InvalidValue {
                field: "--event",
                detail: format!("missing value after --event ({DOCTOR_LATENCY_USAGE})"),
            })?;
            event = Some(parse_event_selector(val)?);
        } else if let Some(val) = arg.strip_prefix("--event=") {
            event = Some(parse_event_selector(val)?);
        } else {
            return Err(CoreError::InvalidValue {
                field: "doctor latency",
                detail: format!("unexpected argument '{arg}' ({DOCTOR_LATENCY_USAGE})"),
            });
        }
    }
    Ok(DoctorLatencyArgs {
        json,
        opts: LatencyOptions {
            duration: Duration::from_secs(duration_secs),
            event,
        },
    })
}

fn cmd_doctor_latency(args: &[String]) -> Result<(), CoreError> {
    let parsed = parse_doctor_latency_args(args)?;
    let fleet = FleetRegistry::load_default().unwrap_or_default();
    if !parsed.json {
        eprintln!(
            "Measuring read-only evdev latency for {} s (keep a stick moving continuously; no EVIOCGRAB, no hidraw opened)...",
            parsed.opts.duration.as_secs()
        );
    }
    let report = collect_evdev_latency(&parsed.opts, &fleet);
    if parsed.json {
        println!("{}", serde_json::to_string_pretty(&report)?);
    } else {
        print!("{}", format_latency_report_text(&report));
    }
    Ok(())
}

#[must_use]
pub fn format_latency_report_text(report: &LatencyReport) -> String {
    use std::fmt::Write;
    let mut out = String::new();
    let _ = writeln!(out, "Status:                 {}", report.status.as_str());
    let _ = writeln!(out, "Duration:               {} s", report.duration_secs);
    let _ = writeln!(out, "hidraw opened:          {}", report.hidraw_opened);
    if let Some(ev) = &report.selected_event {
        let _ = writeln!(out, "Event node:             /dev/input/{ev}");
    }
    if let Some(name) = &report.device_name {
        let _ = writeln!(out, "Device name:            {name}");
    }
    if let (Some(vid), Some(pid)) = (report.vid, report.pid) {
        let port = report.port_path.as_deref().unwrap_or("-");
        let _ = writeln!(out, "USB device:             {vid:04x}:{pid:04x} ({port})");
    }
    if let Some(clk) = &report.clock_source {
        let _ = writeln!(out, "Clock source:           {clk}");
    }
    if let Some(hz) = report.metrics.evdev_report_rate_hz {
        let _ = writeln!(out, "evdev_report_rate:      {hz:.2} Hz");
    }
    if let Some(jitter) = report.metrics.evdev_interval_jitter_us {
        let _ = writeln!(out, "evdev_interval_jitter:  {jitter:.1} us");
    }
    if let Some(p50) = report.metrics.evdev_p50_interval_us {
        let _ = writeln!(out, "evdev_p50_interval:     {p50} us");
    }
    if let Some(p99) = report.metrics.evdev_p99_interval_us {
        let _ = writeln!(out, "evdev_p99_interval:     {p99} us");
    }
    if let (Some(min_us), Some(mean_us), Some(max_us)) = (
        report.metrics.evdev_min_interval_us,
        report.metrics.evdev_mean_interval_us,
        report.metrics.evdev_max_interval_us,
    ) {
        let _ = writeln!(
            out,
            "evdev_min/mean/max:     {min_us} / {mean_us:.1} / {max_us} us"
        );
    }
    let capped_note = if report.metrics.intervals_capped {
        format!(" (capped at {MAX_RETAINED_INTERVALS})")
    } else {
        String::new()
    };
    let _ = writeln!(
        out,
        "Samples (active/idle):  {} / {} (dropped_batches={}, non_monotonic={}){capped_note}",
        report.metrics.active_samples,
        report.metrics.idle_gaps,
        report.metrics.dropped_batches,
        report.metrics.discarded_non_monotonic
    );
    match &report.usb_endpoint {
        Some(ep) => {
            let _ = writeln!(
                out,
                "usb_endpoint_max_hz:    {:.2} Hz ({}/{}, speed={}M, bInterval=0x{})",
                ep.max_hz, ep.interface_name, ep.endpoint_name, ep.speed_mbps, ep.b_interval_hex
            );
        }
        None => {
            let _ = writeln!(out, "usb_endpoint_max_hz:    unavailable");
        }
    }
    let _ = writeln!(
        out,
        "usb_polling_rate:       unavailable ({})",
        report.usb_polling_rate_status.as_str()
    );
    if !report.notes.is_empty() {
        let _ = writeln!(out, "\nNotes:");
        for n in &report.notes {
            let _ = writeln!(out, "  - {n}");
        }
    }
    out
}

fn parse_u64_range(field: &'static str, raw: &str, min: u64, max: u64) -> Result<u64, CoreError> {
    let val = raw
        .trim()
        .parse::<u64>()
        .map_err(|_| CoreError::InvalidValue {
            field,
            detail: format!("expected integer seconds in {min}..={max}, got '{raw}'"),
        })?;
    if !(min..=max).contains(&val) {
        return Err(CoreError::InvalidValue {
            field,
            detail: format!("value {val}s out of range ({min}..={max})"),
        });
    }
    Ok(val)
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct DoctorCalibrationArgs {
    json: bool,
    opts: CalibrationOptions,
}

fn parse_doctor_calibration_args(args: &[String]) -> Result<DoctorCalibrationArgs, CoreError> {
    let mut json = false;
    let mut stick = StickSelection::Both;
    let mut duration_secs = DEFAULT_CALIBRATION_DURATION_SECS;
    let mut rest_secs = DEFAULT_REST_SECS;
    let mut event = None;
    let mut iter = args.iter();
    while let Some(arg) = iter.next() {
        if arg == "--json" {
            json = true;
        } else if arg == "--stick" {
            let val = iter.next().ok_or_else(|| CoreError::InvalidValue {
                field: "--stick",
                detail: format!("missing value after --stick ({DOCTOR_CALIBRATION_USAGE})"),
            })?;
            stick = parse_stick_selection(val)?;
        } else if let Some(val) = arg.strip_prefix("--stick=") {
            stick = parse_stick_selection(val)?;
        } else if arg == "--duration" {
            let val = iter.next().ok_or_else(|| CoreError::InvalidValue {
                field: "--duration",
                detail: format!("missing value after --duration ({DOCTOR_CALIBRATION_USAGE})"),
            })?;
            duration_secs = parse_u64_range(
                "--duration",
                val,
                MIN_CALIBRATION_DURATION_SECS,
                MAX_CALIBRATION_DURATION_SECS,
            )?;
        } else if let Some(val) = arg.strip_prefix("--duration=") {
            duration_secs = parse_u64_range(
                "--duration",
                val,
                MIN_CALIBRATION_DURATION_SECS,
                MAX_CALIBRATION_DURATION_SECS,
            )?;
        } else if arg == "--rest-secs" {
            let val = iter.next().ok_or_else(|| CoreError::InvalidValue {
                field: "--rest-secs",
                detail: format!("missing value after --rest-secs ({DOCTOR_CALIBRATION_USAGE})"),
            })?;
            rest_secs = parse_u64_range("--rest-secs", val, MIN_REST_SECS, MAX_REST_SECS)?;
        } else if let Some(val) = arg.strip_prefix("--rest-secs=") {
            rest_secs = parse_u64_range("--rest-secs", val, MIN_REST_SECS, MAX_REST_SECS)?;
        } else if arg == "--event" {
            let val = iter.next().ok_or_else(|| CoreError::InvalidValue {
                field: "--event",
                detail: format!("missing value after --event ({DOCTOR_CALIBRATION_USAGE})"),
            })?;
            event = Some(parse_event_selector(val)?);
        } else if let Some(val) = arg.strip_prefix("--event=") {
            event = Some(parse_event_selector(val)?);
        } else {
            return Err(CoreError::InvalidValue {
                field: "doctor calibration",
                detail: format!("unexpected argument '{arg}' ({DOCTOR_CALIBRATION_USAGE})"),
            });
        }
    }
    Ok(DoctorCalibrationArgs {
        json,
        opts: CalibrationOptions {
            stick,
            duration: Duration::from_secs(duration_secs),
            rest_duration: Duration::from_secs(rest_secs),
            event,
        },
    })
}

fn format_calibration_phase_prompt(
    phase: &str,
    stick_label: &str,
    secs: u64,
    rest_secs: u64,
) -> Option<String> {
    match (phase, rest_secs) {
        ("rest", _) => Some(format!(
            "Phase 1/2 (rest drift): leave {stick_label} stick(s) untouched at center for {secs} s..."
        )),
        ("sweep", 0) => Some(format!(
            "Phase 1/1 (circularity sweep): rotate {stick_label} stick(s) slowly around the full outer rim for {secs} s..."
        )),
        ("sweep", _) => Some(format!(
            "Phase 2/2 (circularity sweep): rotate {stick_label} stick(s) slowly around the full outer rim for {secs} s..."
        )),
        _ => None,
    }
}

/// Formats a single-line TTY progress counter for `stderr` during calibration.
#[must_use]
pub fn format_calibration_progress_line(p: &CalibrationProgress) -> String {
    let elapsed = p.elapsed_secs.min(p.total_secs);
    let mut parts = Vec::with_capacity(2);
    if let Some(l) = p.left_covered {
        parts.push(format!("L: {l}/{SECTOR_COUNT}"));
    }
    if let Some(r) = p.right_covered {
        parts.push(format!("R: {r}/{SECTOR_COUNT}"));
    }
    if parts.is_empty() {
        format!("\r  [{} {elapsed}/{} s]", p.phase, p.total_secs)
    } else {
        format!(
            "\r  [{} {elapsed}/{} s | {}]",
            p.phase,
            p.total_secs,
            parts.join(" ")
        )
    }
}

fn cmd_doctor_calibration(args: &[String]) -> Result<(), CoreError> {
    let parsed = parse_doctor_calibration_args(args)?;
    let fleet = FleetRegistry::load_default().unwrap_or_default();
    let json = parsed.json;
    let is_tty = !json && io::stderr().is_terminal();
    let stick_label = parsed.opts.stick.as_str();
    let rest_secs = parsed.opts.rest_duration.as_secs();
    let printed_progress = Cell::new(false);
    let mut progress_cb = |p: CalibrationProgress| {
        printed_progress.set(true);
        let line = format_calibration_progress_line(&p);
        let mut stderr = io::stderr().lock();
        let _ = stderr.write_all(line.as_bytes());
        let _ = stderr.flush();
    };
    let report = collect_evdev_calibration_with_progress(
        &parsed.opts,
        &fleet,
        |phase, secs| {
            if printed_progress.replace(false) {
                eprintln!();
            }
            if !json
                && let Some(msg) =
                    format_calibration_phase_prompt(phase, stick_label, secs, rest_secs)
            {
                eprintln!("{msg}");
            }
        },
        is_tty.then_some(&mut progress_cb),
    );
    if printed_progress.get() {
        eprintln!();
    }
    if parsed.json {
        println!("{}", serde_json::to_string_pretty(&report)?);
    } else {
        print!("{}", format_calibration_report_text(&report));
    }
    Ok(())
}

#[must_use]
pub fn format_calibration_report_text(report: &CalibrationReport) -> String {
    use std::fmt::Write;
    let mut out = String::new();
    let _ = writeln!(out, "Status:                 {}", report.status.as_str());
    let _ = writeln!(
        out,
        "Stick selection:        {}",
        report.stick_selection.as_str()
    );
    let _ = writeln!(out, "Axis source:            {}", report.axis_source);
    let _ = writeln!(out, "raw_mode_available:     {}", report.raw_mode_available);
    let _ = writeln!(out, "hidraw opened:          {}", report.hidraw_opened);
    let _ = writeln!(
        out,
        "Rest / sweep window:    {} s / {} s",
        report.rest_secs, report.duration_secs
    );
    if let Some(ev) = &report.selected_event {
        let _ = writeln!(out, "Event node:             /dev/input/{ev}");
    }
    if let Some(name) = &report.device_name {
        let _ = writeln!(out, "Device name:            {name}");
    }
    if let (Some(vid), Some(pid)) = (report.vid, report.pid) {
        let port = report.port_path.as_deref().unwrap_or("-");
        let _ = writeln!(out, "USB device:             {vid:04x}:{pid:04x} ({port})");
    }
    if let Some(clk) = &report.clock_source {
        let _ = writeln!(out, "Clock source:           {clk}");
    }
    let _ = writeln!(
        out,
        "Events / dropped:       {} / {}",
        report.total_events, report.dropped_batches
    );
    for stick in &report.sticks {
        let _ = writeln!(out, "\nStick [{}]: {}", stick.stick, stick.status.as_str());
        let _ = writeln!(
            out,
            "  Coverage:             {}/{} sectors ({:.1}%)",
            stick.covered_sectors, stick.sector_count, stick.coverage_pct
        );
        match stick.rmse {
            Some(rmse) => {
                let _ = writeln!(
                    out,
                    "  Circularity RMSE:     {rmse:.4} ({:.2}%)",
                    rmse * 100.0
                );
            }
            None => {
                let _ = writeln!(out, "  Circularity RMSE:     unavailable");
            }
        }
        match stick.max_overshoot {
            Some(ov) => {
                let _ = writeln!(out, "  Max overshoot:        {ov:.4} ({:.2}%)", ov * 100.0);
            }
            None => {
                let _ = writeln!(out, "  Max overshoot:        unavailable");
            }
        }
        let _ = writeln!(
            out,
            "  Samples (edge/total): {} / {}",
            stick.edge_samples, stick.total_samples
        );
        let a = &stick.asymmetry;
        let _ = writeln!(
            out,
            "  Deflection L/R/U/D:   {:.3} / {:.3} / {:.3} / {:.3} (dH={:+.3}, dV={:+.3})",
            a.left, a.right, a.up, a.down, a.horizontal_imbalance, a.vertical_imbalance
        );
        let d = &stick.rest_drift;
        match d.status {
            DriftStatus::Ok => {
                let mean_r = d.mean_radius.unwrap_or(0.0);
                let max_r = d.max_radius.unwrap_or(0.0);
                let mode = if d.syn_updates == 0 {
                    "static_absinfo"
                } else {
                    "syn_updates"
                };
                let _ = writeln!(
                    out,
                    "  Rest drift ({}s):      mean_r={mean_r:.4}, max_r={max_r:.4} (samples={}, {mode})",
                    d.duration_secs, d.samples
                );
            }
            DriftStatus::Skipped => {
                let _ = writeln!(out, "  Rest drift:           skipped");
            }
            DriftStatus::NoSamples => {
                let _ = writeln!(out, "  Rest drift:           no_samples");
            }
        }
    }
    if !report.notes.is_empty() {
        let _ = writeln!(out, "\nNotes:");
        for n in &report.notes {
            let _ = writeln!(out, "  - {n}");
        }
    }
    out
}

fn cmd_doctor_usb(args: &[String]) -> Result<(), CoreError> {
    let parsed = parse_doctor_usb_args(args)?;
    let fleet = FleetRegistry::load_default().unwrap_or_default();
    let report = collect_usb_doctor_full_report(&parsed.forensics, &fleet);
    if parsed.json {
        println!("{}", serde_json::to_string_pretty(&report)?);
    } else {
        print!("{}", format_usb_doctor_text(&report));
    }
    Ok(())
}

#[must_use]
pub fn format_usb_doctor_text(report: &UsbDoctorFullReport) -> String {
    use std::fmt::Write;
    let mut out = String::new();
    let env = &report.doctor.env;
    let quirk = match env.quirk_057e_2009_i {
        Some(true) => "present",
        Some(false) => "missing",
        None => "unknown",
    };
    let krel = env.kernel_release.as_deref().unwrap_or("unknown");
    let _ = writeln!(out, "Kernel:                 {krel}");
    let _ = writeln!(out, "usbcore 057e:2009:i:    {quirk}");
    let _ = writeln!(out, "hid_nintendo module:    {}", env.hid_nintendo.as_str());
    let _ = writeln!(out, "Redacted output:        {}", report.redacted);

    let _ = writeln!(
        out,
        "\nNative Super Nova USB devices ({}):",
        report.doctor.native_usb.len()
    );
    if report.doctor.native_usb.is_empty() {
        let _ = writeln!(out, "  (none)");
    } else {
        for d in &report.doctor.native_usb {
            let bcd = d.bcd_device.as_deref().unwrap_or("-");
            let ser = d.usb_serial.as_deref().unwrap_or("-");
            let _ = writeln!(
                out,
                "  {}  {:04x}:{:04x}  kind={}  bcd={}  serial={}  confidence={}",
                d.sysfs_name,
                d.vid,
                d.pid,
                d.kind,
                bcd,
                ser,
                d.confidence.as_str()
            );
        }
    }

    let _ = writeln!(
        out,
        "\nForeign-mode USB candidates ({}):",
        report.doctor.foreign_usb.len()
    );
    if report.doctor.foreign_usb.is_empty() {
        let _ = writeln!(out, "  (none)");
    } else {
        for d in &report.doctor.foreign_usb {
            let bcd = d.bcd_device.as_deref().unwrap_or("-");
            let alias = d.matched_alias.as_deref().unwrap_or("-");
            let uniq = d.hid_uniq.as_deref().unwrap_or("-");
            let _ = writeln!(
                out,
                "  {}  {:04x}:{:04x}  personality={}  bcd={}  confidence={}  alias={}  hid_uniq={}",
                d.sysfs_name,
                d.vid,
                d.pid,
                d.personality.as_str(),
                bcd,
                d.confidence.as_str(),
                alias,
                uniq
            );
        }
    }

    if !report.topology.is_empty() {
        let _ = writeln!(out, "\nUSB topology ({}):", report.topology.len());
        for t in &report.topology {
            let speed = t.speed.as_deref().unwrap_or("-");
            let pwr = t.power_control.as_deref().unwrap_or("-");
            let ifaces = t
                .b_num_interfaces
                .map_or_else(|| "-".to_owned(), |n| n.to_string());
            let hidraw = if t.hidraw_nodes.is_empty() {
                "-".to_owned()
            } else {
                t.hidraw_nodes.join(",")
            };
            let events = if t.input_events.is_empty() {
                "-".to_owned()
            } else {
                t.input_events.join(",")
            };
            let _ = writeln!(
                out,
                "  {}  {:04x}:{:04x}  speed={}M  ifaces={}  power={}  ffa0={}  hidraw={}  events={}",
                t.port_path, t.vid, t.pid, speed, ifaces, pwr, t.has_ffa0_config, hidraw, events
            );
        }
    }

    if report.kernel_logs.status != KernelLogStatus::Disabled {
        let _ = writeln!(
            out,
            "\nKernel USB logs (status={}, truncated={}, entries={}):",
            report.kernel_logs.status.as_str(),
            report.kernel_logs.truncated,
            report.kernel_logs.entries.len()
        );
        if let Some(note) = &report.kernel_logs.note {
            let _ = writeln!(out, "  note: {note}");
        }
        for entry in &report.kernel_logs.entries {
            let _ = writeln!(out, "  {}", entry.line);
        }
    }

    if !report.doctor.remediation_hints.is_empty() {
        let _ = writeln!(out, "\nHints:");
        for h in &report.doctor.remediation_hints {
            let _ = writeln!(out, "  - {h}");
        }
    }
    out
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct DoctorFirmwareArgs {
    json: bool,
    current_fw: Option<String>,
    current_dongle_fw: Option<String>,
    with_usb: bool,
    include_logs: bool,
}

fn parse_doctor_firmware_args(args: &[String]) -> Result<DoctorFirmwareArgs, CoreError> {
    let mut json = false;
    let mut current_fw = None;
    let mut current_dongle_fw = None;
    let mut with_usb = false;
    let mut include_logs = false;
    let mut iter = args.iter();
    while let Some(arg) = iter.next() {
        if arg == "--json" {
            json = true;
        } else if arg == "--with-usb" {
            with_usb = true;
        } else if arg == "--logs" {
            include_logs = true;
        } else if arg == "--current-fw" {
            let val = iter.next().ok_or_else(|| CoreError::InvalidValue {
                field: "--current-fw",
                detail: format!("missing value after --current-fw ({DOCTOR_FIRMWARE_USAGE})"),
            })?;
            current_fw = Some(val.clone());
        } else if let Some(val) = arg.strip_prefix("--current-fw=") {
            current_fw = Some(val.to_owned());
        } else if arg == "--current-dongle-fw" {
            let val = iter.next().ok_or_else(|| CoreError::InvalidValue {
                field: "--current-dongle-fw",
                detail: format!(
                    "missing value after --current-dongle-fw ({DOCTOR_FIRMWARE_USAGE})"
                ),
            })?;
            current_dongle_fw = Some(val.clone());
        } else if let Some(val) = arg.strip_prefix("--current-dongle-fw=") {
            current_dongle_fw = Some(val.to_owned());
        } else {
            return Err(CoreError::InvalidValue {
                field: "doctor firmware",
                detail: format!("unexpected argument '{arg}' ({DOCTOR_FIRMWARE_USAGE})"),
            });
        }
    }
    if current_fw.as_deref().is_some_and(|v| v.trim().is_empty()) {
        return Err(CoreError::InvalidValue {
            field: "--current-fw",
            detail: format!("--current-fw must not be empty ({DOCTOR_FIRMWARE_USAGE})"),
        });
    }
    if current_dongle_fw
        .as_deref()
        .is_some_and(|v| v.trim().is_empty())
    {
        return Err(CoreError::InvalidValue {
            field: "--current-dongle-fw",
            detail: format!("--current-dongle-fw must not be empty ({DOCTOR_FIRMWARE_USAGE})"),
        });
    }
    if include_logs && !with_usb {
        return Err(CoreError::InvalidValue {
            field: "doctor firmware",
            detail: format!("--logs requires --with-usb ({DOCTOR_FIRMWARE_USAGE})"),
        });
    }
    Ok(DoctorFirmwareArgs {
        json,
        current_fw,
        current_dongle_fw,
        with_usb,
        include_logs,
    })
}

fn select_fleet_entry<'a>(
    fleet: &'a FleetRegistry,
    selector: Option<&str>,
    live_mac: Option<[u8; 6]>,
) -> Option<&'a FleetEntry> {
    if let Some(mac) = live_mac
        && let Some(entry) = fleet
            .find_by_controller_mac(mac)
            .or_else(|| fleet.find_by_dongle_mac(mac))
    {
        return Some(entry);
    }
    if let Some(sel) = selector {
        if let Some(entry) = fleet.find_by_alias(sel) {
            return Some(entry);
        }
        if let Ok(mac) = parse_mac_str(sel) {
            return fleet
                .find_by_controller_mac(mac)
                .or_else(|| fleet.find_by_dongle_mac(mac));
        }
        return None;
    }
    if fleet.entries.len() == 1 {
        fleet.entries.first()
    } else {
        None
    }
}

fn cmd_doctor_firmware(args: &[String]) -> Result<(), CoreError> {
    let parsed = parse_doctor_firmware_args(args)?;
    let mut notes = Vec::new();
    let fleet = match FleetRegistry::load_default() {
        Ok(reg) => reg,
        Err(err) => {
            notes.push(format!("fleet.json unavailable: {err}"));
            FleetRegistry::default()
        }
    };
    let mut live_mac = None;
    let mut current_fw = parsed.current_fw;
    let mut current_dongle_fw = parsed.current_dongle_fw;

    if current_fw.is_none() {
        match crate::open_device() {
            Ok(mut link) => match read_status(&mut link) {
                Ok(st) => {
                    live_mac = Some(st.device_info.mac);
                    current_fw = Some(st.device_info.firmware_string());
                    if current_dongle_fw.is_none() {
                        current_dongle_fw = st.dongle_version.map(|v| v.firmware_hex());
                    }
                }
                Err(err) => {
                    notes.push(format!("Live read_status skipped: {err}"));
                }
            },
            Err(err) => {
                notes.push(format!("Live pad read skipped: {err}"));
            }
        }
    }

    let entry = select_fleet_entry(&fleet, crate::selected_device(), live_mac);
    if entry.is_none() && fleet.entries.len() > 1 {
        notes.push(
            "Multiple entries in fleet.json; pass --device <alias|mac> to select baseline."
                .to_owned(),
        );
    }

    let backup_dir = live_mac
        .or_else(|| entry.and_then(|e| e.controller_mac))
        .map_or_else(default_backup_dir, default_backup_dir_for_mac);
    let backup_status = inspect_backup_dir_at(&backup_dir);

    let usb_report = if parsed.with_usb {
        Some(collect_usb_doctor_full_report(
            &ForensicsOptions {
                include_logs: parsed.include_logs,
                redact: true,
            },
            &fleet,
        ))
    } else {
        None
    };

    let report = build_fw_intel_report(FwIntelInputs {
        entry,
        live_mac,
        current_fw: current_fw.as_deref(),
        current_dongle_fw: current_dongle_fw.as_deref(),
        backup_status: Some(backup_status),
        usb_report: usb_report.as_ref(),
        notes,
    });

    if parsed.json {
        println!("{}", serde_json::to_string_pretty(&report)?);
    } else {
        print!("{}", format_fw_intel_text(&report));
    }
    Ok(())
}

#[must_use]
pub fn format_fw_intel_text(report: &FwIntelReport) -> String {
    use std::fmt::Write;
    let mut out = String::new();
    let _ = writeln!(out, "Format:                 {}", report.format);
    if let Some(alias) = &report.device_alias {
        let _ = writeln!(out, "Fleet alias:            {alias}");
    }
    if let Some(mac) = &report.mac {
        let _ = writeln!(out, "MAC:                    {mac}");
    }
    let _ = writeln!(
        out,
        "Pad FW change:          {} ({} -> {})",
        report.fw_change.change_kind.as_str(),
        report.fw_change.previous_fw.as_deref().unwrap_or("-"),
        report.fw_change.current_fw.as_deref().unwrap_or("-")
    );
    if let Some(compat) = report.fw_change.compat {
        let _ = writeln!(out, "Compat tier:            {}", compat.as_str());
    }
    if report.fw_change.dongle_previous_fw.is_some() || report.fw_change.dongle_current_fw.is_some()
    {
        let _ = writeln!(
            out,
            "Dongle FW:              {} -> {} (changed={})",
            report
                .fw_change
                .dongle_previous_fw
                .as_deref()
                .unwrap_or("-"),
            report.fw_change.dongle_current_fw.as_deref().unwrap_or("-"),
            report.fw_change.dongle_changed
        );
    }
    let _ = writeln!(
        out,
        "Flashing blocked:       {} ({})",
        report.flashing_blocked,
        report.blocked_opcodes.join(", ")
    );
    if let Some(b) = &report.backup {
        let latest = b.latest_file.as_deref().unwrap_or("-");
        let _ = writeln!(
            out,
            "Backups:                {} JSON file(s) in {} (latest: {})",
            b.count, b.path, latest
        );
    }
    let _ = writeln!(out, "\nPre-update checklist:");
    for item in &report.checklist {
        let _ = writeln!(
            out,
            "  [{}] {}: {}",
            item.status.as_str().to_uppercase(),
            item.title,
            item.detail
        );
    }
    let _ = writeln!(out, "\nBlock annotations:");
    for ann in &report.block_annotations {
        let _ = writeln!(out, "  [{}] {}: {}", ann.status, ann.range, ann.summary);
    }
    if !report.notes.is_empty() {
        let _ = writeln!(out, "\nNotes:");
        for note in &report.notes {
            let _ = writeln!(out, "  - {note}");
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use supernova_core::model::ConnectionKind;
    use supernova_core::usb_env::{
        ForeignPersonality, ForeignUsbDevice, IdentityConfidence, ModuleState, NativeUsbDevice,
        UsbDoctorReport, UsbcEnv,
    };
    use supernova_core::usb_topology::{UsbKernelLogEntry, UsbKernelLogReport, UsbTopologyDevice};

    #[test]
    fn parse_doctor_usb_args_accepts_flags_and_rejects_unknown() {
        let empty = parse_doctor_usb_args(&[]).expect("empty args");
        assert!(!empty.json);
        assert!(!empty.forensics.include_logs);
        assert!(empty.forensics.redact);

        let all = parse_doctor_usb_args(&[
            "--json".to_owned(),
            "--logs".to_owned(),
            "--no-redact".to_owned(),
        ])
        .expect("valid flags");
        assert!(all.json);
        assert!(all.forensics.include_logs);
        assert!(!all.forensics.redact);

        let err = parse_doctor_usb_args(&["--bogus".to_owned()]).expect_err("must reject");
        assert!(err.to_string().contains("--bogus"));
    }

    #[test]
    fn format_usb_doctor_text_renders_all_sections_topology_logs_and_hints() {
        let report = UsbDoctorFullReport {
            doctor: UsbDoctorReport {
                native_usb: vec![NativeUsbDevice {
                    sysfs_name: "2-3".to_owned(),
                    vid: 0x3537,
                    pid: 0x100e,
                    kind: ConnectionKind::WiredUsbC,
                    bcd_device: Some("0110".to_owned()),
                    usb_serial: None,
                    confidence: IdentityConfidence::ConfirmedNative,
                }],
                foreign_usb: vec![ForeignUsbDevice {
                    sysfs_name: "2-4".to_owned(),
                    vid: 0x057e,
                    pid: 0x2009,
                    bcd_device: Some("0020".to_owned()),
                    personality: ForeignPersonality::SwitchProBootProbe,
                    confidence: IdentityConfidence::CompatDeclaredPersonality,
                    matched_alias: None,
                    hid_uniq: None,
                    usb_serial: None,
                }],
                env: UsbcEnv {
                    quirk_057e_2009_i: Some(false),
                    hid_nintendo: ModuleState::Loaded,
                    kernel_release: Some("7.3.11-test".to_owned()),
                },
                remediation_hints: vec![
                    "Add usbcore.quirks=057e:2009:i to kernel cmdline.".to_owned(),
                ],
            },
            topology: vec![UsbTopologyDevice {
                port_path: "2-3".to_owned(),
                vid: 0x3537,
                pid: 0x100e,
                busnum: Some(2),
                devnum: Some(12),
                devpath: Some("3".to_owned()),
                speed: Some("12".to_owned()),
                bcd_device: Some("0110".to_owned()),
                b_num_interfaces: Some(3),
                power_control: Some("on".to_owned()),
                has_ffa0_config: true,
                hidraw_nodes: vec!["hidraw4".to_owned()],
                input_events: vec!["event12".to_owned()],
                confidence: IdentityConfidence::ConfirmedNative,
                personality: None,
                matched_alias: None,
                hid_uniq: None,
                usb_serial: Some("<REDACTED>".to_owned()),
            }],
            redacted: true,
            kernel_logs: UsbKernelLogReport {
                status: KernelLogStatus::Ok,
                truncated: false,
                note: Some("sample note".to_owned()),
                entries: vec![UsbKernelLogEntry {
                    port_prefix: Some("2-3".to_owned()),
                    line: "[  1.0] kernel: usb 2-3: error -71".to_owned(),
                }],
            },
        };
        let text = format_usb_doctor_text(&report);
        assert!(text.contains("7.3.11-test"));
        assert!(text.contains("usbcore 057e:2009:i:    missing"));
        assert!(text.contains("hid_nintendo module:    loaded"));
        assert!(text.contains("Redacted output:        true"));
        assert!(text.contains("3537:100e"));
        assert!(text.contains("switch_pro_boot_probe"));
        assert!(text.contains("bcd=0020"));
        assert!(text.contains("ffa0=true"));
        assert!(text.contains("hidraw=hidraw4"));
        assert!(text.contains("events=event12"));
        assert!(text.contains("Kernel USB logs (status=ok, truncated=false, entries=1)"));
        assert!(text.contains("note: sample note"));
        assert!(text.contains("error -71"));
        assert!(text.contains("Add usbcore.quirks=057e:2009:i"));

        let empty_report = UsbDoctorFullReport {
            doctor: UsbDoctorReport {
                native_usb: vec![],
                foreign_usb: vec![],
                env: UsbcEnv {
                    quirk_057e_2009_i: Some(true),
                    hid_nintendo: ModuleState::NotLoaded,
                    kernel_release: None,
                },
                remediation_hints: vec![],
            },
            topology: vec![],
            redacted: false,
            kernel_logs: UsbKernelLogReport::disabled(),
        };
        let empty_text = format_usb_doctor_text(&empty_report);
        assert!(empty_text.contains("usbcore 057e:2009:i:    present"));
        assert!(empty_text.contains("Redacted output:        false"));
        assert!(empty_text.contains("(none)"));
        assert!(!empty_text.contains("USB topology"));
        assert!(!empty_text.contains("Kernel USB logs"));
        assert!(!empty_text.contains("Hints:"));
    }

    #[test]
    fn parse_doctor_latency_args_validates_duration_event_and_unknown() {
        let def = parse_doctor_latency_args(&[]).expect("defaults");
        assert!(!def.json);
        assert_eq!(def.opts.duration, Duration::from_secs(3));
        assert!(def.opts.event.is_none());

        let parsed = parse_doctor_latency_args(&[
            "--duration".to_owned(),
            "10".to_owned(),
            "--event=/dev/input/event12".to_owned(),
            "--json".to_owned(),
        ])
        .expect("explicit flags");
        assert!(parsed.json);
        assert_eq!(parsed.opts.duration, Duration::from_secs(10));
        assert_eq!(parsed.opts.event.as_deref(), Some("event12"));

        let eq_dur = parse_doctor_latency_args(&["--duration=60".to_owned()]).expect("max");
        assert_eq!(eq_dur.opts.duration, Duration::from_secs(60));

        assert!(parse_doctor_latency_args(&["--duration=0".to_owned()]).is_err());
        assert!(parse_doctor_latency_args(&["--duration=61".to_owned()]).is_err());
        assert!(parse_doctor_latency_args(&["--duration=abc".to_owned()]).is_err());
        assert!(parse_doctor_latency_args(&["--duration".to_owned()]).is_err());
        assert!(parse_doctor_latency_args(&["--event".to_owned()]).is_err());
        assert!(parse_doctor_latency_args(&["--event=hidraw0".to_owned()]).is_err());
        assert!(parse_doctor_latency_args(&["--unknown".to_owned()]).is_err());
    }

    #[test]
    fn format_latency_report_text_keeps_evdev_and_usb_metrics_distinct() {
        use supernova_core::latency::{
            LatencyMetrics, LatencyStatus, UsbEndpointInfo, UsbPollingRateStatus,
        };
        let mut report = LatencyReport {
            status: LatencyStatus::Ok,
            duration_secs: 3,
            selected_event: Some("event12".to_owned()),
            device_name: Some("GameSir Super Nova".to_owned()),
            vid: Some(0x3537),
            pid: Some(0x100e),
            port_path: Some("2-3".to_owned()),
            confidence: Some(IdentityConfidence::ConfirmedNative),
            clock_source: Some("CLOCK_MONOTONIC".to_owned()),
            hidraw_opened: false,
            metrics: LatencyMetrics {
                evdev_report_rate_hz: Some(980.5),
                evdev_interval_jitter_us: Some(42.3),
                evdev_p50_interval_us: Some(1000),
                evdev_p99_interval_us: Some(1250),
                evdev_min_interval_us: Some(950),
                evdev_mean_interval_us: Some(1020.0),
                evdev_max_interval_us: Some(1800),
                active_samples: 2900,
                idle_gaps: 2,
                dropped_batches: 1,
                discarded_non_monotonic: 0,
                intervals_capped: false,
                syn_reports: 2904,
                total_events: 9000,
            },
            usb_endpoint_max_hz: Some(1000.0),
            usb_endpoint: Some(UsbEndpointInfo {
                interface_name: "2-3:1.0".to_owned(),
                endpoint_name: "ep_81".to_owned(),
                speed_mbps: "12".to_owned(),
                b_interval_hex: "01".to_owned(),
                b_interval: 1,
                max_hz: 1000.0,
            }),
            usb_polling_rate_hz: None,
            usb_polling_rate_status: UsbPollingRateStatus::UnavailableWithoutUsbmon,
            notes: vec!["note one".to_owned()],
        };
        let text = format_latency_report_text(&report);
        assert!(text.contains("Status:                 ok"));
        assert!(text.contains("hidraw opened:          false"));
        assert!(text.contains("/dev/input/event12"));
        assert!(text.contains("3537:100e (2-3)"));
        assert!(text.contains("CLOCK_MONOTONIC"));
        assert!(text.contains("evdev_report_rate:      980.50 Hz"));
        assert!(text.contains("evdev_interval_jitter:  42.3 us"));
        assert!(text.contains("evdev_p50_interval:     1000 us"));
        assert!(text.contains("evdev_p99_interval:     1250 us"));
        assert!(text.contains("dropped_batches=1"));
        assert!(!text.contains("capped at"));
        assert!(text.contains("usb_endpoint_max_hz:    1000.00 Hz"));
        assert!(text.contains("unavailable_without_usbmon"));
        assert!(text.contains("note one"));

        report.metrics.intervals_capped = true;
        let capped_text = format_latency_report_text(&report);
        assert!(capped_text.contains("(capped at 200000)"));
    }

    #[test]
    fn parse_doctor_calibration_args_validates_all_flags() {
        let def = parse_doctor_calibration_args(&[]).expect("defaults");
        assert!(!def.json);
        assert_eq!(def.opts.stick, StickSelection::Both);
        assert_eq!(def.opts.duration, Duration::from_secs(10));
        assert_eq!(def.opts.rest_duration, Duration::from_secs(3));
        assert!(def.opts.event.is_none());

        let parsed = parse_doctor_calibration_args(&[
            "--stick".to_owned(),
            "left".to_owned(),
            "--duration".to_owned(),
            "15".to_owned(),
            "--rest-secs".to_owned(),
            "0".to_owned(),
            "--event=/dev/input/event19".to_owned(),
            "--json".to_owned(),
        ])
        .expect("explicit flags");
        assert!(parsed.json);
        assert_eq!(parsed.opts.stick, StickSelection::Left);
        assert_eq!(parsed.opts.duration, Duration::from_secs(15));
        assert_eq!(parsed.opts.rest_duration, Duration::from_secs(0));
        assert_eq!(parsed.opts.event.as_deref(), Some("event19"));

        let eq = parse_doctor_calibration_args(&[
            "--stick=right".to_owned(),
            "--duration=60".to_owned(),
            "--rest-secs=30".to_owned(),
        ])
        .expect("equals form");
        assert_eq!(eq.opts.stick, StickSelection::Right);
        assert_eq!(eq.opts.duration, Duration::from_secs(60));
        assert_eq!(eq.opts.rest_duration, Duration::from_secs(30));

        for bad in [
            vec!["--stick"],
            vec!["--stick=center"],
            vec!["--duration"],
            vec!["--duration=0"],
            vec!["--duration=61"],
            vec!["--rest-secs"],
            vec!["--rest-secs=31"],
            vec!["--rest-secs=abc"],
            vec!["--event"],
            vec!["--event=hidraw0"],
            vec!["--unknown"],
        ] {
            let args: Vec<String> = bad.into_iter().map(str::to_owned).collect();
            assert!(
                parse_doctor_calibration_args(&args).is_err(),
                "must reject {args:?}"
            );
        }
    }

    #[test]
    fn format_calibration_report_text_renders_ok_and_insufficient_coverage() {
        use supernova_core::calibration::{
            AxisAsymmetry, CalibrationStatus, RestDriftReport, StickCalibrationReport,
            StickCalibrationStatus,
        };
        let report = CalibrationReport {
            status: CalibrationStatus::InsufficientCoverage,
            stick_selection: StickSelection::Both,
            duration_secs: 10,
            rest_secs: 3,
            axis_source: "evdev_abs".to_owned(),
            raw_mode_available: false,
            hidraw_opened: false,
            selected_event: Some("event19".to_owned()),
            device_name: Some("Generic X-Box pad".to_owned()),
            vid: Some(0x3537),
            pid: Some(0x100e),
            port_path: Some("2-3".to_owned()),
            confidence: Some(IdentityConfidence::ConfirmedNative),
            clock_source: Some("CLOCK_MONOTONIC".to_owned()),
            dropped_batches: 0,
            total_events: 420,
            sticks: vec![
                StickCalibrationReport {
                    stick: "left".to_owned(),
                    status: StickCalibrationStatus::Ok,
                    sector_count: 72,
                    covered_sectors: 72,
                    coverage_pct: 100.0,
                    rmse: Some(0.0123),
                    max_overshoot: Some(0.0456),
                    edge_samples: 300,
                    total_samples: 350,
                    asymmetry: AxisAsymmetry {
                        left: 1.0,
                        right: 0.99,
                        up: 0.98,
                        down: 1.01,
                        horizontal_imbalance: -0.01,
                        vertical_imbalance: 0.03,
                    },
                    rest_drift: RestDriftReport {
                        status: DriftStatus::Ok,
                        duration_secs: 3,
                        samples: 1,
                        syn_updates: 0,
                        mean_x: Some(0.001),
                        mean_y: Some(-0.002),
                        mean_radius: Some(0.0022),
                        max_radius: Some(0.0022),
                    },
                },
                StickCalibrationReport {
                    stick: "right".to_owned(),
                    status: StickCalibrationStatus::InsufficientCoverage,
                    sector_count: 72,
                    covered_sectors: 40,
                    coverage_pct: 55.6,
                    rmse: None,
                    max_overshoot: None,
                    edge_samples: 50,
                    total_samples: 70,
                    asymmetry: AxisAsymmetry::default(),
                    rest_drift: RestDriftReport::skipped(),
                },
            ],
            notes: vec!["honest note".to_owned()],
        };
        let text = format_calibration_report_text(&report);
        assert!(text.contains("Status:                 insufficient_coverage"));
        assert!(text.contains("raw_mode_available:     false"));
        assert!(text.contains("hidraw opened:          false"));
        assert!(text.contains("Stick [left]: ok"));
        assert!(text.contains("Circularity RMSE:     0.0123 (1.23%)"));
        assert!(text.contains("Max overshoot:        0.0456 (4.56%)"));
        assert!(text.contains("static_absinfo"));
        assert!(text.contains("Stick [right]: insufficient_coverage"));
        assert!(text.contains("Circularity RMSE:     unavailable"));
        assert!(text.contains("Rest drift:           skipped"));
        assert!(text.contains("honest note"));
    }

    #[test]
    fn format_calibration_phase_prompt_adjusts_step_count_for_rest_secs() {
        let rest = format_calibration_phase_prompt("rest", "both", 3, 3).expect("rest prompt");
        assert!(rest.starts_with("Phase 1/2 (rest drift):"));
        assert!(rest.contains("both stick(s)"));
        assert!(rest.contains("3 s"));

        let sweep_two =
            format_calibration_phase_prompt("sweep", "left", 10, 3).expect("sweep 2/2 prompt");
        assert!(sweep_two.starts_with("Phase 2/2 (circularity sweep):"));
        assert!(sweep_two.contains("left stick(s)"));
        assert!(sweep_two.contains("10 s"));

        let sweep_one =
            format_calibration_phase_prompt("sweep", "right", 5, 0).expect("sweep 1/1 prompt");
        assert!(sweep_one.starts_with("Phase 1/1 (circularity sweep):"));
        assert!(sweep_one.contains("right stick(s)"));
        assert!(sweep_one.contains("5 s"));

        assert!(format_calibration_phase_prompt("unknown", "both", 1, 0).is_none());
    }

    #[test]
    fn format_calibration_progress_line_covers_rest_and_sweep_sticks() {
        let rest = CalibrationProgress {
            phase: "rest",
            elapsed_secs: 5,
            total_secs: 3,
            left_covered: None,
            right_covered: None,
        };
        assert_eq!(format_calibration_progress_line(&rest), "\r  [rest 3/3 s]");

        let sweep_both = CalibrationProgress {
            phase: "sweep",
            elapsed_secs: 4,
            total_secs: 10,
            left_covered: Some(42),
            right_covered: Some(38),
        };
        assert_eq!(
            format_calibration_progress_line(&sweep_both),
            "\r  [sweep 4/10 s | L: 42/72 R: 38/72]"
        );

        let sweep_left = CalibrationProgress {
            phase: "sweep",
            elapsed_secs: 10,
            total_secs: 10,
            left_covered: Some(72),
            right_covered: None,
        };
        assert_eq!(
            format_calibration_progress_line(&sweep_left),
            "\r  [sweep 10/10 s | L: 72/72]"
        );
    }

    #[test]
    fn parse_doctor_firmware_args_validates_flags_and_with_usb_requirement() {
        let s = |v: &str| v.to_owned();
        let parsed = parse_doctor_firmware_args(&[
            s("--json"),
            s("--current-fw"),
            s("V1.2.4"),
            s("--current-dongle-fw=0250917A"),
            s("--with-usb"),
            s("--logs"),
        ])
        .expect("valid args");
        assert!(parsed.json);
        assert_eq!(parsed.current_fw.as_deref(), Some("V1.2.4"));
        assert_eq!(parsed.current_dongle_fw.as_deref(), Some("0250917A"));
        assert!(parsed.with_usb);
        assert!(parsed.include_logs);

        assert!(parse_doctor_firmware_args(&[s("--logs")]).is_err());
        assert!(parse_doctor_firmware_args(&[s("--with-usb"), s("--no-redact")]).is_err());
        assert!(parse_doctor_firmware_args(&[s("--current-fw")]).is_err());
        assert!(parse_doctor_firmware_args(&[s("--current-fw=")]).is_err());
        assert!(parse_doctor_firmware_args(&[s("--current-fw"), s("   ")]).is_err());
        assert!(parse_doctor_firmware_args(&[s("--current-dongle-fw")]).is_err());
        assert!(parse_doctor_firmware_args(&[s("--current-dongle-fw=")]).is_err());
        assert!(parse_doctor_firmware_args(&[s("--bogus")]).is_err());
    }

    #[test]
    fn format_fw_intel_text_renders_all_sections() {
        use supernova_core::fleet::FirmwareCompat;
        use supernova_core::fw_intel::{
            BackupDirStatus, ChecklistItem, ChecklistStatus, FW_INTEL_FORMAT, FwBlockAnnotation,
            FwChangeKind, FwChangeSummary,
        };
        let rep = FwIntelReport {
            format: FW_INTEL_FORMAT.to_owned(),
            device_alias: Some("desk".to_owned()),
            mac: Some("12:34:56:78:9a:bc".to_owned()),
            fw_change: FwChangeSummary {
                previous_fw: Some("V1.1.9".to_owned()),
                current_fw: Some("V1.2.4".to_owned()),
                dongle_previous_fw: Some("0250917A".to_owned()),
                dongle_current_fw: Some("0250917A".to_owned()),
                dongle_changed: false,
                change_kind: FwChangeKind::Upgraded,
                compat: Some(FirmwareCompat::FullVerified),
            },
            backup: Some(BackupDirStatus {
                path: "/tmp/backups".to_owned(),
                count: 1,
                latest_file: Some("b.json".to_owned()),
            }),
            flashing_blocked: true,
            blocked_opcodes: vec!["0x53/* (DFU/FW update)", "0x84/0x03 (SetISPMode)"],
            block_annotations: vec![FwBlockAnnotation {
                range: "0x01..0x0A",
                status: "identical_layout",
                summary: "61 identical blocks".to_owned(),
            }],
            checklist: vec![ChecklistItem {
                id: "backup_present",
                status: ChecklistStatus::Pass,
                title: "Configuration backup present",
                detail: "Found 1 JSON backup(s) (latest: b.json).".to_owned(),
            }],
            notes: vec!["sample note".to_owned()],
        };
        let text = format_fw_intel_text(&rep);
        assert!(text.contains("Fleet alias:            desk"));
        assert!(text.contains("upgraded (V1.1.9 -> V1.2.4)"));
        assert!(text.contains("Compat tier:            full_verified"));
        assert!(text.contains("changed=false"));
        assert!(text.contains("Flashing blocked:       true"));
        assert!(text.contains("[PASS] Configuration backup present"));
        assert!(text.contains("[identical_layout] 0x01..0x0A"));
        assert!(text.contains("sample note"));

        // Ensure dongle FW row renders when only one side is present (guards `||` vs `&&`).
        let mut partial_dongle = rep;
        partial_dongle.fw_change.dongle_current_fw = None;
        let partial_text = format_fw_intel_text(&partial_dongle);
        assert!(partial_text.contains("Dongle FW:              0250917A -> - (changed=false)"));
    }

    #[test]
    fn select_fleet_entry_prefers_live_mac_then_selector_then_singleton() {
        use supernova_core::fleet::FleetEntry;
        let e1 = FleetEntry {
            alias: "pad-a".to_owned(),
            slot: Some(1),
            controller_mac: Some([0x11, 0x22, 0x33, 0x44, 0x55, 0x66]),
            dongle_mac: Some([0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0x01]),
            usb_serial: None,
            ds4_uniq: None,
            panel_color: None,
            last_fw: Some("V1.2.4".to_owned()),
            last_dongle_fw: None,
            gyro_bias_mlsb: None,
            notes: None,
        };
        let e2 = FleetEntry {
            alias: "pad-b".to_owned(),
            slot: Some(2),
            controller_mac: Some([0x77, 0x88, 0x99, 0xaa, 0xbb, 0xcc]),
            dongle_mac: None,
            usb_serial: None,
            ds4_uniq: None,
            panel_color: None,
            last_fw: Some("V1.1.9".to_owned()),
            last_dongle_fw: None,
            gyro_bias_mlsb: None,
            notes: None,
        };
        let single = FleetRegistry {
            entries: vec![e1.clone()],
            ..FleetRegistry::default()
        };
        let multi = FleetRegistry {
            entries: vec![e1, e2],
            ..FleetRegistry::default()
        };
        assert_eq!(
            select_fleet_entry(
                &multi,
                Some("pad-b"),
                Some([0x11, 0x22, 0x33, 0x44, 0x55, 0x66])
            )
            .map(|e| e.alias.as_str()),
            Some("pad-a")
        );
        assert_eq!(
            select_fleet_entry(&multi, Some("pad-b"), None).map(|e| e.alias.as_str()),
            Some("pad-b")
        );
        assert_eq!(
            select_fleet_entry(&multi, Some("77:88:99:aa:bb:cc"), None).map(|e| e.alias.as_str()),
            Some("pad-b")
        );
        assert_eq!(
            select_fleet_entry(&multi, Some("aa:bb:cc:dd:ee:01"), None).map(|e| e.alias.as_str()),
            Some("pad-a")
        );
        assert_eq!(select_fleet_entry(&multi, Some("missing"), None), None);
        assert_eq!(select_fleet_entry(&multi, None, None), None);
        assert_eq!(
            select_fleet_entry(&single, None, None).map(|e| e.alias.as_str()),
            Some("pad-a")
        );
    }
}
