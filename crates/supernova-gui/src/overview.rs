//! Pure state, ring-buffer timing metrics, USB descriptor snapshot, and formatting helpers
//! for P4 `Diagnostic Overview` (`supernova-gui`).
//!
//! Design invariants:
//! - Zero Slint/GL imports and zero extra threads: reads snapshots produced by the existing
//!   125 Hz worker thread via `SharedLiveState` at `<= 60 Hz`.
//! - Reuses `supernova_core::{usb_topology, latency, calibration, protocol, safety}`.
//! - Strictly read-only: never opens `/dev/hidraw*`, never calls `EVIOCGRAB`, never emits
//!   `SaveConfigPage`.

use std::collections::VecDeque;
use std::path::Path;
use std::time::Instant;

use supernova_core::calibration::{StickCalibrationReport, StickCalibrationStatus};
use supernova_core::fleet::FleetRegistry;
use supernova_core::latency::{
    IDLE_GAP_THRESHOLD_US, IntervalStats, UsbEndpointInfo, probe_event_usb_endpoint,
    summarize_intervals,
};
use supernova_core::model::{
    ConnectionKind, DpadLayout, DpadMode, DpadParam, DpadType, HairTriggerMode, LiveState,
};
use supernova_core::protocol::{IN_REPORT_LEN, OUT_REPORT_LEN};
use supernova_core::safety::{CONFIG_USAGE_PAGE, PID_DONGLE, PID_WIRED, VENDOR_ID};
use supernova_core::usb_topology::{UsbTopologyDevice, scan_sysfs_at};

use crate::state::EditableConfig;

const SYS_USB_DEVICES: &str = "/sys/bus/usb/devices";
const SYS_HIDRAW: &str = "/sys/class/hidraw";

/// 1:1 physical pixel size for each dual radar canvas inside `Diagnostic Overview`.
/// Clamped well under `RADAR_MAX_SIZE` (768 px) for low software-render CPU overhead.
pub const OVERVIEW_RADAR_SIZE: u32 = 220;

/// Fixed ring-buffer capacity for recent active inter-sample `dt` intervals (in µs).
pub const INTERVAL_RING_CAP: usize = 256;

/// Bounded ring-buffer of active inter-sample arrival intervals (`CLOCK_MONOTONIC` via `Instant`).
///
/// Separates idle gaps (`dt > IDLE_GAP_THRESHOLD_US`) from active jitter without unbounded allocation.
#[derive(Debug, Clone)]
pub struct DiagIntervalRing {
    last_ts: Option<Instant>,
    samples_us: VecDeque<u64>,
    idle_gaps: u64,
    active_total: u64,
}

impl Default for DiagIntervalRing {
    fn default() -> Self {
        Self::new()
    }
}

impl DiagIntervalRing {
    #[must_use]
    pub fn new() -> Self {
        Self {
            last_ts: None,
            samples_us: VecDeque::with_capacity(INTERVAL_RING_CAP),
            idle_gaps: 0,
            active_total: 0,
        }
    }

    pub fn reset(&mut self) {
        self.last_ts = None;
        self.samples_us.clear();
        self.idle_gaps = 0;
        self.active_total = 0;
    }

    /// Records a monotonic arrival timestamp from the acquisition thread.
    pub fn push_timestamp(&mut self, now: Instant) {
        if let Some(prev) = self.last_ts.replace(now) {
            let dt_us =
                u64::try_from(now.saturating_duration_since(prev).as_micros()).unwrap_or(u64::MAX);
            if dt_us == 0 {
                return;
            }
            if dt_us > IDLE_GAP_THRESHOLD_US {
                self.idle_gaps = self.idle_gaps.saturating_add(1);
                return;
            }
            if self.samples_us.len() == INTERVAL_RING_CAP {
                self.samples_us.pop_front();
            }
            self.samples_us.push_back(dt_us);
            self.active_total = self.active_total.saturating_add(1);
        }
    }

    #[must_use]
    pub fn idle_gaps(&self) -> u64 {
        self.idle_gaps
    }

    #[must_use]
    pub fn active_len(&self) -> usize {
        self.samples_us.len()
    }

    #[cfg(test)]
    #[must_use]
    pub fn active_total(&self) -> u64 {
        self.active_total
    }

    #[must_use]
    pub fn summarize(&self) -> Option<IntervalStats> {
        let (a, b) = self.samples_us.as_slices();
        let mut buf = Vec::with_capacity(a.len() + b.len());
        buf.extend_from_slice(a);
        buf.extend_from_slice(b);
        summarize_intervals(&buf)
    }
}

/// Cached read-only USB/HID descriptor metadata displayed in the Overview bento grid.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UsbOverviewMeta {
    pub vid_pid_text: String,
    pub usage_page_text: String,
    pub report_lens_text: String,
    pub link_text: String,
    pub power_text: String,
    pub nodes_text: String,
    pub endpoint_max_hz_text: String,
    pub endpoint_max_hz_short: String,
    pub source_note: String,
}

impl UsbOverviewMeta {
    #[must_use]
    pub fn from_topology_device(dev: &UsbTopologyDevice, ep: Option<&UsbEndpointInfo>) -> Self {
        let mode = match dev.pid {
            PID_DONGLE => "Dongle 2.4G",
            PID_WIRED => "USB-C Wired",
            _ => "Super Nova",
        };
        let speed = dev.speed.as_deref().unwrap_or("—");
        let ifaces = dev
            .b_num_interfaces
            .map_or_else(|| "—".to_owned(), |n| format!("{n} if"));
        let power = dev.power_control.as_deref().unwrap_or("—");
        let mut nodes = Vec::with_capacity(dev.hidraw_nodes.len() + dev.input_events.len());
        nodes.extend(dev.hidraw_nodes.iter().cloned());
        nodes.extend(dev.input_events.iter().cloned());
        let nodes_text = if nodes.is_empty() {
            "—".to_owned()
        } else {
            nodes.join(", ")
        };
        let (ep_full, ep_short) = match ep {
            Some(info) => (
                format!(
                    "{:.0} Hz ({}, bInterval={})",
                    info.max_hz, info.endpoint_name, info.b_interval_hex
                ),
                format!("EP max: {:.0} Hz", info.max_hz),
            ),
            None => ("—".to_owned(), "EP max: —".to_owned()),
        };

        Self {
            vid_pid_text: format!("{:04x}:{:04x}", dev.vid, dev.pid),
            usage_page_text: format!("0x{CONFIG_USAGE_PAGE:04X}"),
            report_lens_text: format!("OUT {OUT_REPORT_LEN} B / IN {IN_REPORT_LEN} B"),
            link_text: format!("{mode} • {speed} • {} • {ifaces}", dev.port_path),
            power_text: format!("power={power} • 0xFFA0={}", dev.has_ffa0_config),
            nodes_text,
            endpoint_max_hz_text: ep_full,
            endpoint_max_hz_short: ep_short,
            source_note: "sysfs read-only (zero hidraw/evdev hijack)".to_owned(),
        }
    }

    #[must_use]
    pub fn fallback_for_connection(conn: ConnectionKind, demo: bool) -> Self {
        let (pid, mode) = match conn {
            ConnectionKind::Dongle24Ghz => (PID_DONGLE, "Dongle 2.4G"),
            ConnectionKind::WiredUsbC => (PID_WIRED, "USB-C Wired"),
        };
        Self {
            vid_pid_text: format!("{VENDOR_ID:04x}:{pid:04x}"),
            usage_page_text: format!("0x{CONFIG_USAGE_PAGE:04X}"),
            report_lens_text: format!("OUT {OUT_REPORT_LEN} B / IN {IN_REPORT_LEN} B"),
            link_text: if demo {
                format!("{mode} • 12M • sim")
            } else {
                format!("{mode} • sysfs unavailable")
            },
            power_text: if demo {
                "power=on • 0xFFA0=true".to_owned()
            } else {
                "power=— • 0xFFA0=true".to_owned()
            },
            nodes_text: if demo {
                "simulated".to_owned()
            } else {
                "—".to_owned()
            },
            endpoint_max_hz_text: if demo {
                "1000 Hz (simulated ep_81)".to_owned()
            } else {
                "—".to_owned()
            },
            endpoint_max_hz_short: if demo {
                "EP max: 1000 Hz (sim)".to_owned()
            } else {
                "EP max: —".to_owned()
            },
            source_note: if demo {
                "Simulated demo descriptor".to_owned()
            } else {
                "Fallback descriptor (sysfs match not found)".to_owned()
            },
        }
    }

    /// Performs a single read-only `sysfs` scan to populate descriptor metadata.
    /// Must only be called on connect, device switch, or explicit refresh — never in the 16 ms tick.
    #[must_use]
    pub fn collect_live(conn: ConnectionKind, active_hidraw: Option<&str>) -> Self {
        let fleet = FleetRegistry::load_default().unwrap_or_default();
        let devices = scan_sysfs_at(
            Path::new(SYS_USB_DEVICES),
            Some(Path::new(SYS_HIDRAW)),
            Some(&fleet),
            true,
        );
        let Some(dev) = pick_matching_topology_device(&devices, conn, active_hidraw) else {
            return Self::fallback_for_connection(conn, false);
        };
        let ep = dev
            .input_events
            .iter()
            .find_map(|ev| probe_event_usb_endpoint(ev));
        Self::from_topology_device(dev, ep.as_ref())
    }
}

/// Selects the matching `UsbTopologyDevice` by active `hidraw` basename first, then by connection PID.
#[must_use]
pub fn pick_matching_topology_device<'a>(
    devices: &'a [UsbTopologyDevice],
    conn: ConnectionKind,
    active_hidraw: Option<&str>,
) -> Option<&'a UsbTopologyDevice> {
    if let Some(raw_path) = active_hidraw {
        let basename = Path::new(raw_path)
            .file_name()
            .and_then(|s| s.to_str())
            .unwrap_or(raw_path);
        if let Some(found) = devices
            .iter()
            .find(|d| d.hidraw_nodes.iter().any(|n| n == basename))
        {
            return Some(found);
        }
    }
    let want_pid = match conn {
        ConnectionKind::Dongle24Ghz => PID_DONGLE,
        ConnectionKind::WiredUsbC => PID_WIRED,
    };
    devices
        .iter()
        .find(|d| d.vid == VENDOR_ID && d.pid == want_pid)
}

/// Formatted KPI block for the top row of `Diagnostic Overview`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct OverviewKpiView {
    pub delay_value: String,
    pub delay_sub: String,
    pub jitter_value: String,
    pub jitter_sub: String,
    pub samples_value: String,
    pub samples_sub: String,
}

#[must_use]
pub fn format_overview_kpis(
    stats: Option<IntervalStats>,
    active_len: usize,
    idle_gaps: u64,
    total_samples: u64,
    stream_active: bool,
) -> OverviewKpiView {
    let (delay_value, delay_sub, jitter_value, jitter_sub) = match stats {
        Some(s) => (
            format!(
                "{:.1} / {:.1} ms",
                s.p50_us as f64 / 1000.0,
                s.mean_us / 1000.0
            ),
            format!(
                "p99 {:.1} ms • min {:.1} ms",
                s.p99_us as f64 / 1000.0,
                s.min_us as f64 / 1000.0
            ),
            format!("{:.0} µs", s.jitter_us),
            format!("ring {active_len}/{INTERVAL_RING_CAP} • idle {idle_gaps}"),
        ),
        None => (
            "—".to_owned(),
            "Waiting for samples".to_owned(),
            "—".to_owned(),
            format!("ring 0/{INTERVAL_RING_CAP} • idle {idle_gaps}"),
        ),
    };
    let samples_sub = if stream_active {
        "0x0A/0x03 • live".to_owned()
    } else {
        "0x0A/0x03 • idle".to_owned()
    };
    OverviewKpiView {
        delay_value,
        delay_sub,
        jitter_value,
        jitter_sub,
        samples_value: total_samples.to_string(),
        samples_sub,
    }
}

/// Compact `72 × 5°` circularity badge reusing `supernova_core::calibration::StickCalibrationReport`.
#[must_use]
pub fn format_circularity_badge(report: &StickCalibrationReport) -> String {
    match report.status {
        StickCalibrationStatus::NoSamples => "No samples".to_owned(),
        StickCalibrationStatus::AxisUnavailable => "Axis unavailable".to_owned(),
        StickCalibrationStatus::InsufficientCoverage => format!(
            "{}/{} ({:.0}%) • sweep rim",
            report.covered_sectors, report.sector_count, report.coverage_pct
        ),
        StickCalibrationStatus::Ok => match report.rmse {
            Some(rmse) => format!(
                "{}/{} • {:.2}% RMSE",
                report.covered_sectors,
                report.sector_count,
                rmse * 100.0
            ),
            None => format!("{}/{}", report.covered_sectors, report.sector_count),
        },
    }
}

/// Formats physical face-button & D-pad layout summary for the Overview bento card.
#[must_use]
pub fn format_layout_summary(dpad: &DpadParam) -> String {
    let face = match dpad.layout {
        DpadLayout::AbxyXbox => "ABXY (Xbox)",
        DpadLayout::BayxSwitch => "BAYX (Switch)",
    };
    let dirs = if dpad.dpad_type == DpadType::FourWay as u8 {
        "4-way"
    } else {
        "8-way"
    };
    let mode = if dpad.mode == DpadMode::SwapDpadToLeftStick as u8 {
        "Dpad->LS"
    } else if dpad.mode == DpadMode::SwapDpadToRightStick as u8 {
        "Dpad->RS"
    } else if dpad.mode == DpadMode::SwapLeftToRightStick as u8 {
        "LS<->RS"
    } else {
        "Standard"
    };
    let smart = if dpad.smart_start_stop { "ON" } else { "OFF" };
    format!("{face} • {dirs} • {mode} • SmartDock {smart}")
}

fn hair_mode_label(mode: u8) -> &'static str {
    if mode == HairTriggerMode::AdaptiveFast as u8 {
        "Adaptive"
    } else if mode == HairTriggerMode::FixedFast as u8 {
        "Fixed"
    } else {
        "Linear"
    }
}

/// Formats `(triggers_summary, rumble_summary)` from `EditableConfig`.
#[must_use]
pub fn format_triggers_and_rumble(cfg: &EditableConfig) -> (String, String) {
    let lt = &cfg.triggers[0];
    let rt = &cfg.triggers[1];
    let trig = format!(
        "LT: {} (DZ {}–{}%)  •  RT: {} (DZ {}–{}%)",
        hair_mode_label(lt.hair_mode),
        lt.points.begin_deadzone,
        lt.points.end_deadzone,
        hair_mode_label(rt.hair_mode),
        rt.points.begin_deadzone,
        rt.points.end_deadzone,
    );
    let v = &cfg.vibrate;
    let rumble = format!(
        "Grip L/R: {}% / {}%  •  Trig L/R: {}% / {}% (mode {}/{})",
        v.left_grip.get(),
        v.right_grip.get(),
        v.left_trigger_level.get(),
        v.right_trigger_level.get(),
        v.left_trigger_mode,
        v.right_trigger_mode,
    );
    (trig, rumble)
}

/// Formats normalized `[-1.0, +1.0]` axis string alongside raw `u8` (`0..=255`).
#[must_use]
pub fn format_raw_axes(s: LiveState) -> (String, String, String) {
    let norm = |v: u8| -> f32 { (f32::from(v) - 128.0) / 127.0 };
    let ls = format!(
        "LS raw ({:3}, {:3})  norm ({:+.2}, {:+.2})",
        s.ls_x,
        s.ls_y,
        norm(s.ls_x).clamp(-1.0, 1.0),
        norm(s.ls_y).clamp(-1.0, 1.0)
    );
    let rs = format!(
        "RS raw ({:3}, {:3})  norm ({:+.2}, {:+.2})",
        s.rs_x,
        s.rs_y,
        norm(s.rs_x).clamp(-1.0, 1.0),
        norm(s.rs_y).clamp(-1.0, 1.0)
    );
    let tr = format!(
        "LT {:3}/255 ({:3}%)   RT {:3}/255 ({:3}%)",
        s.lt,
        (u16::from(s.lt) * 100) / 255,
        s.rt,
        (u16::from(s.rt) * 100) / 255,
    );
    (ls, rs, tr)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;
    use supernova_core::calibration::{AxisAsymmetry, CircularityTracker, RestDriftReport};
    use supernova_core::usb_env::IdentityConfidence;

    fn sample_topo(pid: u16, hidraw: &str, event: &str) -> UsbTopologyDevice {
        UsbTopologyDevice {
            port_path: "2-3".to_owned(),
            vid: VENDOR_ID,
            pid,
            busnum: Some(2),
            devnum: Some(5),
            devpath: Some("3".to_owned()),
            speed: Some("12M".to_owned()),
            bcd_device: Some("0124".to_owned()),
            b_num_interfaces: Some(3),
            power_control: Some("on".to_owned()),
            has_ffa0_config: true,
            hidraw_nodes: vec![hidraw.to_owned()],
            input_events: vec![event.to_owned()],
            confidence: IdentityConfidence::ConfirmedNative,
            personality: None,
            matched_alias: None,
            hid_uniq: None,
            usb_serial: None,
        }
    }

    #[test]
    fn interval_ring_filters_idle_gaps_and_caps_capacity() {
        let mut ring = DiagIntervalRing::new();
        let t0 = Instant::now();
        ring.push_timestamp(t0);
        assert!(ring.summarize().is_none());
        assert_eq!(ring.active_len(), 0);
        assert_eq!(ring.idle_gaps(), 0);

        // Zero-delta duplicate is ignored.
        ring.push_timestamp(t0);
        assert_eq!(ring.active_total(), 0);

        // Active 8 ms interval recorded.
        let t1 = t0 + Duration::from_micros(8_000);
        ring.push_timestamp(t1);
        assert_eq!(ring.active_len(), 1);
        assert_eq!(ring.active_total(), 1);

        // Idle gap > 50 ms is counted separately, not included in jitter stats.
        let t2 = t1 + Duration::from_micros(IDLE_GAP_THRESHOLD_US + 1);
        ring.push_timestamp(t2);
        assert_eq!(ring.idle_gaps(), 1);
        assert_eq!(ring.active_len(), 1);

        // Exact boundary == IDLE_GAP_THRESHOLD_US counts as active.
        let t3 = t2 + Duration::from_micros(IDLE_GAP_THRESHOLD_US);
        ring.push_timestamp(t3);
        assert_eq!(ring.idle_gaps(), 1);
        assert_eq!(ring.active_len(), 2);

        // Overflow stays strictly capped at INTERVAL_RING_CAP.
        let mut cur = t3;
        for _ in 0..(INTERVAL_RING_CAP + 20) {
            cur += Duration::from_micros(8_000);
            ring.push_timestamp(cur);
        }
        assert_eq!(ring.active_len(), INTERVAL_RING_CAP);
        let stats = ring.summarize().expect("stats");
        assert!((stats.p50_us as i64 - 8_000).abs() == 0);
        assert!((stats.jitter_us).abs() < 1e-6);

        ring.reset();
        assert_eq!(ring.active_len(), 0);
        assert_eq!(ring.idle_gaps(), 0);
        assert_eq!(ring.active_total(), 0);
        assert!(ring.summarize().is_none());
    }

    #[test]
    fn usb_meta_and_device_picker_handle_hidraw_pid_and_fallback() {
        let d_dongle = sample_topo(PID_DONGLE, "hidraw5", "event22");
        let d_wired = sample_topo(PID_WIRED, "hidraw6", "event19");
        let list = [d_dongle.clone(), d_wired.clone()];

        let picked_by_hidraw =
            pick_matching_topology_device(&list, ConnectionKind::Dongle24Ghz, Some("/dev/hidraw6"))
                .expect("match hidraw6");
        assert_eq!(picked_by_hidraw.pid, PID_WIRED);

        let picked_by_pid =
            pick_matching_topology_device(&list, ConnectionKind::WiredUsbC, Some("/dev/hidraw9"))
                .expect("fallback to PID");
        assert_eq!(picked_by_pid.pid, PID_WIRED);

        let ep = UsbEndpointInfo {
            interface_name: "2-3:1.0".to_owned(),
            endpoint_name: "ep_81".to_owned(),
            speed_mbps: "12M".to_owned(),
            b_interval_hex: "0x01".to_owned(),
            b_interval: 1,
            max_hz: 1000.0,
        };
        let meta = UsbOverviewMeta::from_topology_device(&d_wired, Some(&ep));
        assert_eq!(meta.vid_pid_text, "3537:100e");
        assert_eq!(meta.usage_page_text, "0xFFA0");
        assert_eq!(meta.report_lens_text, "OUT 32 B / IN 64 B");
        assert!(meta.link_text.contains("USB-C Wired"));
        assert!(meta.link_text.contains("12M"));
        assert!(meta.link_text.contains("3 if"));
        assert!(meta.power_text.contains("power=on"));
        assert_eq!(meta.nodes_text, "hidraw6, event19");
        assert!(meta.endpoint_max_hz_text.contains("1000 Hz"));
        assert_eq!(meta.endpoint_max_hz_short, "EP max: 1000 Hz");

        let meta_no_ep = UsbOverviewMeta::from_topology_device(&d_dongle, None);
        assert!(meta_no_ep.link_text.contains("Dongle 2.4G"));
        assert_eq!(meta_no_ep.endpoint_max_hz_text, "—");

        let mut bare = sample_topo(0x9999, "hidraw1", "event1");
        bare.speed = None;
        bare.b_num_interfaces = None;
        bare.power_control = None;
        bare.hidraw_nodes.clear();
        bare.input_events.clear();
        let meta_bare = UsbOverviewMeta::from_topology_device(&bare, None);
        assert!(meta_bare.link_text.contains("Super Nova"));
        assert!(meta_bare.link_text.contains("—"));
        assert_eq!(meta_bare.nodes_text, "—");
        assert_eq!(meta_bare.power_text, "power=— • 0xFFA0=true");
        assert!(
            pick_matching_topology_device(&[bare], ConnectionKind::Dongle24Ghz, None).is_none()
        );

        let demo = UsbOverviewMeta::fallback_for_connection(ConnectionKind::Dongle24Ghz, true);
        assert_eq!(demo.vid_pid_text, "3537:103e");
        assert!(demo.source_note.contains("demo"));
        assert_eq!(demo.endpoint_max_hz_short, "EP max: 1000 Hz (sim)");

        let live_fb = UsbOverviewMeta::fallback_for_connection(ConnectionKind::WiredUsbC, false);
        assert_eq!(live_fb.vid_pid_text, "3537:100e");
        assert!(live_fb.link_text.contains("unavailable"));
    }

    #[test]
    fn kpi_and_circularity_badges_format_all_states() {
        let idle = format_overview_kpis(None, 0, 2, 10, false);
        assert_eq!(idle.delay_value, "—");
        assert_eq!(idle.jitter_value, "—");
        assert_eq!(idle.jitter_sub, "ring 0/256 • idle 2");
        assert_eq!(idle.samples_value, "10");
        assert_eq!(idle.samples_sub, "0x0A/0x03 • idle");

        let stats = IntervalStats {
            report_rate_hz: 125.0,
            jitter_us: 412.4,
            p50_us: 8_000,
            p99_us: 10_200,
            min_us: 7_500,
            mean_us: 8_100.0,
            max_us: 11_000,
        };
        let active = format_overview_kpis(Some(stats), 128, 3, 500, true);
        assert_eq!(active.delay_value, "8.0 / 8.1 ms");
        assert_eq!(active.delay_sub, "p99 10.2 ms • min 7.5 ms");
        assert_eq!(active.jitter_value, "412 µs");
        assert_eq!(active.jitter_sub, "ring 128/256 • idle 3");
        assert_eq!(active.samples_sub, "0x0A/0x03 • live");

        let drift = RestDriftReport::skipped();
        let empty = CircularityTracker::new("left").finalize(drift.clone());
        assert_eq!(format_circularity_badge(&empty), "No samples");

        let mut partial = CircularityTracker::new("left");
        partial.record_sample(1.0, 0.0);
        assert!(format_circularity_badge(&partial.finalize(drift.clone())).contains("sweep rim"));

        let mut full = CircularityTracker::new("left");
        for i in 0..72 {
            let angle = ((i as f64) + 0.5) * std::f64::consts::TAU / 72.0;
            full.record_sample(angle.cos(), angle.sin());
        }
        let ok_rep = full.finalize(drift.clone());
        assert!(format_circularity_badge(&ok_rep).contains("72/72 • 0.00% RMSE"));

        let no_rmse = StickCalibrationReport {
            stick: "left".to_owned(),
            status: StickCalibrationStatus::Ok,
            sector_count: 72,
            covered_sectors: 72,
            coverage_pct: 100.0,
            rmse: None,
            max_overshoot: None,
            edge_samples: 72,
            total_samples: 72,
            asymmetry: AxisAsymmetry {
                left: 1.0,
                right: 1.0,
                up: 1.0,
                down: 1.0,
                horizontal_imbalance: 0.0,
                vertical_imbalance: 0.0,
            },
            rest_drift: drift,
        };
        assert_eq!(format_circularity_badge(&no_rmse), "72/72");

        let mut unavail = no_rmse;
        unavail.status = StickCalibrationStatus::AxisUnavailable;
        assert_eq!(format_circularity_badge(&unavail), "Axis unavailable");
    }

    #[test]
    fn layout_triggers_rumble_and_raw_axes_format_cleanly() {
        let mut cfg = EditableConfig::demo_default();
        cfg.dpad.layout = DpadLayout::BayxSwitch;
        cfg.dpad.dpad_type = DpadType::FourWay as u8;
        cfg.dpad.mode = DpadMode::SwapDpadToLeftStick as u8;
        cfg.dpad.smart_start_stop = false;
        let layout_txt = format_layout_summary(&cfg.dpad);
        assert!(layout_txt.contains("BAYX (Switch)"));
        assert!(layout_txt.contains("4-way"));
        assert!(layout_txt.contains("Dpad->LS"));
        assert!(layout_txt.contains("SmartDock OFF"));

        cfg.dpad.layout = DpadLayout::AbxyXbox;
        cfg.dpad.dpad_type = DpadType::EightWay as u8;
        cfg.dpad.mode = DpadMode::Off as u8;
        cfg.dpad.smart_start_stop = true;
        let std_txt = format_layout_summary(&cfg.dpad);
        assert!(std_txt.contains("ABXY (Xbox)"));
        assert!(std_txt.contains("8-way"));
        assert!(std_txt.contains("Standard"));
        assert!(std_txt.contains("SmartDock ON"));

        cfg.dpad.mode = DpadMode::SwapDpadToRightStick as u8;
        assert!(format_layout_summary(&cfg.dpad).contains("Dpad->RS"));
        cfg.dpad.mode = DpadMode::SwapLeftToRightStick as u8;
        assert!(format_layout_summary(&cfg.dpad).contains("LS<->RS"));

        cfg.triggers[0].hair_mode = HairTriggerMode::AdaptiveFast as u8;
        cfg.triggers[1].hair_mode = HairTriggerMode::FixedFast as u8;
        let (trig, rumble) = format_triggers_and_rumble(&cfg);
        assert!(trig.contains("LT: Adaptive"));
        assert!(trig.contains("RT: Fixed"));
        assert!(rumble.contains("Grip L/R:"));
        assert!(rumble.contains("Trig L/R:"));
        cfg.triggers[0].hair_mode = HairTriggerMode::LinearOff as u8;
        assert!(format_triggers_and_rumble(&cfg).0.contains("LT: Linear"));

        let sample = LiveState {
            ls_x: 191,
            ls_y: 65,
            rs_x: 1,
            rs_y: 255,
            lt: 255,
            rt: 0,
            btn_b10: 0,
            btn_b11: 0,
            btn_b12: 0,
            btn_b13: 0,
            btn_b14: 0,
            accel: [0; 3],
            gyro: [0; 3],
        };
        let (ls, rs, tr) = format_raw_axes(sample);
        assert!(ls.contains("(191,  65)"));
        assert!(ls.contains("+0.50"));
        assert!(ls.contains("-0.50"));
        assert!(rs.contains("(  1, 255)"));
        assert!(rs.contains("-1.00"));
        assert!(tr.contains("100%"));
        assert!(tr.contains("0%"));
    }
}
