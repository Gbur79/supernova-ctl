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
use supernova_core::latency::{
    IDLE_GAP_THRESHOLD_US, IntervalStats, UsbEndpointInfo, probe_event_usb_endpoint,
    summarize_intervals_in_place,
};
use supernova_core::model::{
    ConnectionKind, DpadLayout, DpadMode, DpadParam, DpadType, HairTriggerMode,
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

/// Minimum refresh cadence for Overview link/latency KPI recalculation (~8 Hz max).
pub const OVERVIEW_LINK_STATS_INTERVAL: std::time::Duration = std::time::Duration::from_millis(125);

/// Active intervals shorter than 4.0 ms indicate coalesced/burst USB or radio packet arrivals.
pub const BURST_PAIR_THRESHOLD_US: u64 = 4_000;

/// Link-quality classification derived deterministically from active `0x0A/0x03` intervals.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LinkQualityGrade {
    Waiting,
    Excellent,
    Fair,
    Spikes,
}

impl LinkQualityGrade {
    #[must_use]
    pub const fn pill_text(self) -> &'static str {
        match self {
            Self::Waiting => "LINK: WAITING",
            Self::Excellent => "LINK: EXCELLENT",
            Self::Fair => "LINK: FAIR",
            Self::Spikes => "LINK: SPIKES",
        }
    }

    #[must_use]
    pub const fn as_i32(self) -> i32 {
        match self {
            Self::Waiting => 0,
            Self::Excellent => 1,
            Self::Fair => 2,
            Self::Spikes => 3,
        }
    }
}

/// Deterministic link-quality anomaly report computed over the active `DiagIntervalRing`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LinkQualityReport {
    pub grade: LinkQualityGrade,
    pub missed_slots: usize,
    pub burst_pairs: usize,
    pub tail_spread_us: u64,
    pub max_active_us: u64,
}

/// Bounded ring-buffer of active inter-sample arrival intervals (`CLOCK_MONOTONIC` via `Instant`).
///
/// Separates idle gaps (`dt > IDLE_GAP_THRESHOLD_US`) from active jitter without unbounded allocation.
#[derive(Debug, Clone)]
pub struct DiagIntervalRing {
    last_ts: Option<Instant>,
    samples_us: VecDeque<u64>,
    sum_us: u128,
    last_active_at: Option<Instant>,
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
            sum_us: 0,
            last_active_at: None,
            idle_gaps: 0,
            active_total: 0,
        }
    }

    pub fn reset(&mut self) {
        self.last_ts = None;
        self.samples_us.clear();
        self.sum_us = 0;
        self.last_active_at = None;
        self.idle_gaps = 0;
        self.active_total = 0;
    }

    pub fn clear_last_timestamp(&mut self) {
        self.last_ts = None;
    }

    #[must_use]
    pub fn last_active_at(&self) -> Option<Instant> {
        self.last_active_at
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
            if self.samples_us.len() == INTERVAL_RING_CAP
                && let Some(evicted) = self.samples_us.pop_front()
            {
                self.sum_us = self.sum_us.saturating_sub(u128::from(evicted));
            }
            self.samples_us.push_back(dt_us);
            self.sum_us = self.sum_us.saturating_add(u128::from(dt_us));
            self.last_active_at = Some(now);
            self.active_total = self.active_total.saturating_add(1);
        }
    }

    /// O(1) active polling rate estimate (`1_000_000 / mean_active_dt_us`), allocation-free.
    #[must_use]
    pub fn active_hz(&self) -> Option<f32> {
        if self.samples_us.is_empty() {
            return None;
        }
        let mean_us = self.sum_us as f64 / self.samples_us.len() as f64;
        Some((1_000_000.0 / mean_us) as f32)
    }

    #[must_use]
    pub fn idle_gaps(&self) -> u64 {
        self.idle_gaps
    }

    #[must_use]
    pub fn active_len(&self) -> usize {
        self.samples_us.len()
    }

    #[must_use]
    pub fn active_total(&self) -> u64 {
        self.active_total
    }

    /// Copies active intervals into a caller-provided stack buffer and returns the sample count.
    #[must_use]
    pub fn copy_active_intervals(&self, dst: &mut [u64; INTERVAL_RING_CAP]) -> usize {
        let (a, b) = self.samples_us.as_slices();
        let n = a.len().saturating_add(b.len());
        if n > INTERVAL_RING_CAP {
            return 0;
        }
        dst[..a.len()].copy_from_slice(a);
        dst[a.len()..n].copy_from_slice(b);
        n
    }

    #[must_use]
    pub fn summarize(&self) -> Option<IntervalStats> {
        let mut stack_buf = [0_u64; INTERVAL_RING_CAP];
        let n = self.copy_active_intervals(&mut stack_buf);
        summarize_intervals_in_place(&mut stack_buf[..n])
    }

    /// Computes missed slots, burst pairs, tail spread, and overall link grade from active samples.
    #[must_use]
    pub fn link_quality(&self, stats: Option<IntervalStats>) -> LinkQualityReport {
        let (a, b) = self.samples_us.as_slices();
        link_quality_from_parts(a, b, stats)
    }
}

/// Computes missed slots, burst pairs, tail spread, and overall link grade from a contiguous interval slice.
#[must_use]
pub fn link_quality_for_slice(samples: &[u64], stats: Option<IntervalStats>) -> LinkQualityReport {
    link_quality_from_parts(samples, &[], stats)
}

fn link_quality_from_parts(
    a: &[u64],
    b: &[u64],
    stats: Option<IntervalStats>,
) -> LinkQualityReport {
    let active_len = a.len().saturating_add(b.len());
    let Some(s) = stats else {
        return LinkQualityReport {
            grade: LinkQualityGrade::Waiting,
            missed_slots: 0,
            burst_pairs: 0,
            tail_spread_us: 0,
            max_active_us: 0,
        };
    };
    let tail_spread_us = s.p99_us.saturating_sub(s.p50_us);
    let max_active_us = s.max_us;
    if active_len < 8 {
        return LinkQualityReport {
            grade: LinkQualityGrade::Waiting,
            missed_slots: 0,
            burst_pairs: 0,
            tail_spread_us,
            max_active_us,
        };
    }
    let miss_threshold = s.p50_us.saturating_mul(3) / 2;
    let missed_slots = a
        .iter()
        .chain(b.iter())
        .filter(|&&dt| dt > miss_threshold)
        .count();
    let burst_pairs = a
        .iter()
        .chain(b.iter())
        .filter(|&&dt| dt < BURST_PAIR_THRESHOLD_US)
        .count();
    let grade = if s.jitter_us > 3_500.0
        || tail_spread_us > 8_000
        || max_active_us > 25_000
        || missed_slots.saturating_mul(20) > active_len
        || burst_pairs > 4
    {
        LinkQualityGrade::Spikes
    } else if s.jitter_us <= 500.0
        && tail_spread_us <= 1_500
        && missed_slots == 0
        && burst_pairs == 0
    {
        LinkQualityGrade::Excellent
    } else {
        LinkQualityGrade::Fair
    };
    LinkQualityReport {
        grade,
        missed_slots,
        burst_pairs,
        tail_spread_us,
        max_active_us,
    }
}

/// Counts intermediate USB hub hops in a sysfs `port_path` (e.g. `"1-3"` -> 0, `"1-4.2"` -> 1).
#[must_use]
pub fn hub_hops(port_path: &str) -> usize {
    match port_path.split_once('-') {
        Some((_, rest)) => rest.bytes().filter(|&b| b == b'.').count(),
        None => 0,
    }
}

/// OPSEC-clean RAM-only baseline snapshot for live A/B comparison across transports.
#[derive(Debug, Clone, PartialEq)]
pub struct PinnedOverviewBaseline {
    pub label: String,
    pub active_hz: f32,
    pub p50_us: u64,
    pub mean_us: f64,
    pub p99_us: u64,
    pub jitter_us: f64,
    pub grade: LinkQualityGrade,
}

impl PinnedOverviewBaseline {
    #[must_use]
    pub fn from_snapshot(
        conn: ConnectionKind,
        active_hz: f32,
        stats: &IntervalStats,
        grade: LinkQualityGrade,
    ) -> Self {
        Self {
            label: baseline_label_for_connection(conn),
            active_hz,
            p50_us: stats.p50_us,
            mean_us: stats.mean_us,
            p99_us: stats.p99_us,
            jitter_us: stats.jitter_us,
            grade,
        }
    }
}

/// Builds a sanitized transport + VID:PID label (never MAC, serial, or `hid_uniq`).
#[must_use]
pub fn baseline_label_for_connection(conn: ConnectionKind) -> String {
    match conn {
        ConnectionKind::WiredUsbC => format!("USB-C {VENDOR_ID:04x}:{PID_WIRED:04x}"),
        ConnectionKind::Dongle24Ghz => format!("Dongle {VENDOR_ID:04x}:{PID_DONGLE:04x}"),
    }
}

/// Formats a compact 1-line A/B comparison against a pinned RAM-only baseline.
#[must_use]
pub fn format_baseline_delta(pin: &PinnedOverviewBaseline, current: &IntervalStats) -> String {
    let pin_hz = f64::from(pin.active_hz);
    let pin_mean_ms = pin.mean_us / 1000.0;
    let cur_mean_ms = current.mean_us / 1000.0;
    let dhz = current.report_rate_hz - pin_hz;
    let dmean_ms = cur_mean_ms - pin_mean_ms;
    let dj_us = current.jitter_us - pin.jitter_us;
    let ratio = current.jitter_us.max(1.0) / pin.jitter_us.max(1.0);
    let j_ratio = if ratio >= 10.0 {
        format!("{ratio:.0}×")
    } else {
        format!("{ratio:.1}×")
    };
    format!(
        "vs Pin ({}: {:.0} Hz, {:.1} ms, {:.0} µs) → Δ {:+.0} Hz • {:+.1} ms delay • {} jitter ({:+.0} µs)",
        pin.label, pin_hz, pin_mean_ms, pin.jitter_us, dhz, dmean_ms, j_ratio, dj_us,
    )
}

/// Cached read-only USB/HID descriptor metadata displayed in the Overview bento grid.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UsbOverviewMeta {
    pub vid_pid_text: String,
    pub vendor_hid_text: String,
    pub link_text: String,
    pub power_text: String,
    pub nodes_text: String,
    pub endpoint_max_hz_text: String,
    pub endpoint_max_hz_short: String,
    pub source_note: String,
    pub hub_warn: bool,
    pub power_warn: bool,
    pub has_warning: bool,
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
        let hops = hub_hops(&dev.port_path);
        let hub_warn = hops > 0;
        let power_warn = dev.power_control.as_deref() == Some("auto");
        let has_warning = hub_warn || power_warn;
        let hub_suffix = match hops {
            0 => String::new(),
            1 => " (⚠ via 1 hub)".to_owned(),
            n => format!(" (⚠ via {n} hubs)"),
        };
        let mut nodes = Vec::with_capacity(dev.hidraw_nodes.len() + dev.input_events.len());
        nodes.extend(dev.hidraw_nodes.iter().cloned());
        nodes.extend(dev.input_events.iter().cloned());
        let nodes_text = if nodes.is_empty() {
            "—".to_owned()
        } else if !dev.input_events.is_empty() {
            format!("{} (evdev rate: doctor latency)", nodes.join(", "))
        } else {
            nodes.join(", ")
        };
        let (ep_full, ep_short) = match ep {
            Some(info) => (
                format!(
                    "{:.0} Hz ({}, bInterval={} • USB cap)",
                    info.max_hz, info.endpoint_name, info.b_interval_hex
                ),
                format!("EP cap: {:.0} Hz", info.max_hz),
            ),
            None => ("—".to_owned(), "EP cap: —".to_owned()),
        };

        Self {
            vid_pid_text: format!("{:04x}:{:04x}", dev.vid, dev.pid),
            vendor_hid_text: format!(
                "0x{CONFIG_USAGE_PAGE:04X} • OUT {OUT_REPORT_LEN} B / IN {IN_REPORT_LEN} B"
            ),
            link_text: format!(
                "{mode} • {speed} • {}{hub_suffix} • {ifaces}",
                dev.port_path
            ),
            power_text: if power_warn {
                format!(
                    "power=auto (⚠ USB autosuspend) • 0xFFA0={}",
                    dev.has_ffa0_config
                )
            } else {
                format!("power={power} • 0xFFA0={}", dev.has_ffa0_config)
            },
            nodes_text,
            endpoint_max_hz_text: ep_full,
            endpoint_max_hz_short: ep_short,
            source_note: if has_warning {
                "sysfs read-only (⚠ review amber USB/power warnings above)".to_owned()
            } else {
                "sysfs read-only (zero hidraw/evdev hijack)".to_owned()
            },
            hub_warn,
            power_warn,
            has_warning,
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
            vendor_hid_text: format!(
                "0x{CONFIG_USAGE_PAGE:04X} • OUT {OUT_REPORT_LEN} B / IN {IN_REPORT_LEN} B"
            ),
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
                "1000 Hz (simulated ep_81 • USB cap)".to_owned()
            } else {
                "—".to_owned()
            },
            endpoint_max_hz_short: if demo {
                "EP cap: 1000 Hz (sim)".to_owned()
            } else {
                "EP cap: —".to_owned()
            },
            source_note: if demo {
                "Simulated demo descriptor".to_owned()
            } else {
                "Fallback descriptor (sysfs match not found)".to_owned()
            },
            hub_warn: false,
            power_warn: false,
            has_warning: false,
        }
    }

    /// Performs a single read-only `sysfs` scan to populate descriptor metadata.
    /// Must only be called on connect, device switch, or explicit refresh — never in the 16 ms tick.
    #[must_use]
    pub fn collect_live(conn: ConnectionKind, active_hidraw: Option<&str>) -> Self {
        let devices = scan_sysfs_at(
            Path::new(SYS_USB_DEVICES),
            Some(Path::new(SYS_HIDRAW)),
            None,
            false,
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

/// Independent sub-key state gating Overview widgets to avoid redundant formatting & dirty rects.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct OverviewLinkGateKey {
    pub pinned_active: bool,
    pub ring_empty: bool,
    pub ring_warming: bool,
}

#[derive(Debug, Default, Clone)]
pub struct OverviewRenderCache {
    last_total_samples: Option<u64>,
    last_samples_sub: Option<(bool, bool, u64)>,
    last_link_key: Option<OverviewLinkGateKey>,
    last_link_active_total: Option<u64>,
    last_link_at: Option<Instant>,
    last_ls_circ: Option<(usize, u64, bool)>,
    last_rs_circ: Option<(usize, u64, bool)>,
    last_ls: Option<(u8, u8)>,
    last_rs: Option<(u8, u8)>,
    last_triggers: Option<(u8, u8)>,
    last_imu: Option<([i16; 3], [i16; 3])>,
    last_buttons: Option<(u8, u8, u8, u8, u8)>,
}

fn cache_update<T: PartialEq>(slot: &mut Option<T>, val: T) -> bool {
    if slot.as_ref() == Some(&val) {
        false
    } else {
        *slot = Some(val);
        true
    }
}

impl OverviewRenderCache {
    pub fn clear(&mut self) {
        *self = Self::default();
    }

    pub fn clear_circularity(&mut self) {
        self.last_ls_circ = None;
        self.last_rs_circ = None;
    }

    pub fn invalidate_link(&mut self) {
        self.last_link_key = None;
        self.last_link_active_total = None;
        self.last_link_at = None;
    }

    pub fn should_update_total_samples(&mut self, total_samples: u64) -> bool {
        cache_update(&mut self.last_total_samples, total_samples)
    }

    pub fn should_update_samples_sub(&mut self, key: (bool, bool, u64)) -> bool {
        cache_update(&mut self.last_samples_sub, key)
    }

    pub fn should_update_link(
        &mut self,
        key: OverviewLinkGateKey,
        active_total: u64,
        now: Instant,
    ) -> bool {
        let key_changed = self.last_link_key != Some(key);
        let data_changed = self.last_link_active_total != Some(active_total);
        let throttle_elapsed = self
            .last_link_at
            .is_none_or(|t| now.saturating_duration_since(t) >= OVERVIEW_LINK_STATS_INTERVAL);
        let due = key_changed || (data_changed && throttle_elapsed);
        if due {
            self.last_link_key = Some(key);
            self.last_link_active_total = Some(active_total);
            self.last_link_at = Some(now);
        }
        due
    }

    pub fn should_update_ls_circ(&mut self, key: (usize, u64, bool)) -> bool {
        cache_update(&mut self.last_ls_circ, key)
    }

    pub fn should_update_rs_circ(&mut self, key: (usize, u64, bool)) -> bool {
        cache_update(&mut self.last_rs_circ, key)
    }

    pub fn should_update_ls(&mut self, key: (u8, u8)) -> bool {
        cache_update(&mut self.last_ls, key)
    }

    pub fn should_update_rs(&mut self, key: (u8, u8)) -> bool {
        cache_update(&mut self.last_rs, key)
    }

    pub fn should_update_triggers(&mut self, key: (u8, u8)) -> bool {
        cache_update(&mut self.last_triggers, key)
    }

    pub fn should_update_imu(&mut self, key: ([i16; 3], [i16; 3])) -> bool {
        cache_update(&mut self.last_imu, key)
    }

    pub fn should_update_buttons(&mut self, key: (u8, u8, u8, u8, u8)) -> bool {
        cache_update(&mut self.last_buttons, key)
    }
}

/// Formatted link delay & jitter KPI fields for `Diagnostic Overview`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct OverviewLinkKpiView {
    pub delay_value: String,
    pub delay_sub: String,
    pub jitter_value: String,
    pub jitter_sub: String,
}

#[must_use]
pub fn format_overview_link_kpis(
    stats: Option<IntervalStats>,
    report: &LinkQualityReport,
    active_len: usize,
) -> OverviewLinkKpiView {
    match stats {
        Some(s) => OverviewLinkKpiView {
            delay_value: format!(
                "{:.1} / {:.1} ms",
                s.p50_us as f64 / 1000.0,
                s.mean_us / 1000.0
            ),
            delay_sub: format!(
                "p99 {:.1} • tail +{:.1} • max {:.1} ms",
                s.p99_us as f64 / 1000.0,
                report.tail_spread_us as f64 / 1000.0,
                s.max_us as f64 / 1000.0
            ),
            jitter_value: format!("{:.0} µs", s.jitter_us),
            jitter_sub: format!(
                "ring {active_len}/{INTERVAL_RING_CAP} • miss {} • burst {}",
                report.missed_slots, report.burst_pairs
            ),
        },
        None => OverviewLinkKpiView {
            delay_value: "—".to_owned(),
            delay_sub: "Waiting for samples".to_owned(),
            jitter_value: "—".to_owned(),
            jitter_sub: format!("ring 0/{INTERVAL_RING_CAP} • miss 0 • burst 0"),
        },
    }
}

#[must_use]
pub fn format_overview_samples_sub(
    stream_active: bool,
    idle_throttled: bool,
    idle_gaps: u64,
) -> String {
    if !stream_active {
        format!("0x0A/0x03 • off • gaps {idle_gaps}")
    } else if idle_throttled {
        format!("0x0A/0x03 • idle (~10 Hz) • gaps {idle_gaps}")
    } else {
        format!("0x0A/0x03 • live • idle {idle_gaps}")
    }
}

/// Formatted KPI block for the top row of `Diagnostic Overview` (used in tests).
#[cfg(test)]
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct OverviewKpiView {
    pub delay_value: String,
    pub delay_sub: String,
    pub jitter_value: String,
    pub jitter_sub: String,
    pub samples_value: String,
    pub samples_sub: String,
}

#[cfg(test)]
#[must_use]
pub fn format_overview_kpis(
    stats: Option<IntervalStats>,
    report: &LinkQualityReport,
    active_len: usize,
    idle_gaps: u64,
    total_samples: u64,
    stream_active: bool,
    idle_throttled: bool,
) -> OverviewKpiView {
    let link = format_overview_link_kpis(stats, report, active_len);
    OverviewKpiView {
        delay_value: link.delay_value,
        delay_sub: link.delay_sub,
        jitter_value: link.jitter_value,
        jitter_sub: link.jitter_sub,
        samples_value: total_samples.to_string(),
        samples_sub: format_overview_samples_sub(stream_active, idle_throttled, idle_gaps),
    }
}

/// Elevated RMSE threshold (15%) above which a completed rim sweep renders amber instead of green.
/// Raw `0x0A/0x03` Hall outer corners normally measure ~12–14% RMSE.
pub const ELEVATED_CIRCULARITY_RMSE: f64 = 0.15;

/// Semantic badge color grade for `Diagnostic Overview` stick circularity status.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CircularityBadgeGrade {
    Muted = 0,
    Ok = 1,
    Warn = 2,
}

impl CircularityBadgeGrade {
    #[must_use]
    pub const fn as_i32(self) -> i32 {
        self as i32
    }
}

/// Maps a `StickCalibrationReport` to its semantic status color grade.
#[must_use]
pub fn circularity_badge_grade(report: &StickCalibrationReport) -> CircularityBadgeGrade {
    match report.status {
        StickCalibrationStatus::NoSamples | StickCalibrationStatus::AxisUnavailable => {
            CircularityBadgeGrade::Muted
        }
        StickCalibrationStatus::InsufficientCoverage => CircularityBadgeGrade::Warn,
        StickCalibrationStatus::Ok => match report.rmse {
            Some(rmse) if !rmse.is_finite() || rmse > ELEVATED_CIRCULARITY_RMSE => {
                CircularityBadgeGrade::Warn
            }
            _ => CircularityBadgeGrade::Ok,
        },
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

/// Formats normalized `[-1.0, +1.0]` axis string alongside raw `u8` (`0..=255`) for a single stick.
#[must_use]
pub fn format_raw_stick(label: &str, x: u8, y: u8) -> String {
    let norm = crate::state::SharedLiveState::norm_axis;
    format!(
        "{label} raw ({x:3}, {y:3})  norm ({:+.2}, {:+.2})",
        norm(x),
        norm(y)
    )
}

/// Formats `LT`/`RT` raw `u8` (`0..=255`) and percentage readout.
#[must_use]
pub fn format_raw_triggers(lt: u8, rt: u8) -> String {
    format!(
        "LT {:3}/255 ({:3}%)   RT {:3}/255 ({:3}%)",
        lt,
        (u16::from(lt) * 100) / 255,
        rt,
        (u16::from(rt) * 100) / 255,
    )
}

#[cfg(test)]
#[must_use]
pub fn format_raw_axes(s: supernova_core::model::LiveState) -> (String, String, String) {
    (
        format_raw_stick("LS", s.ls_x, s.ls_y),
        format_raw_stick("RS", s.rs_x, s.rs_y),
        format_raw_triggers(s.lt, s.rt),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;
    use supernova_core::calibration::{AxisAsymmetry, CircularityTracker, RestDriftReport};
    use supernova_core::model::LiveState;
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
        assert!(ring.active_hz().is_none());
        assert!(ring.last_active_at().is_none());
        let t0 = Instant::now();
        ring.push_timestamp(t0);
        assert!(ring.summarize().is_none());
        assert!(ring.active_hz().is_none());
        assert_eq!(ring.active_len(), 0);
        assert_eq!(ring.idle_gaps(), 0);

        // Zero-delta duplicate is ignored.
        ring.push_timestamp(t0);
        assert_eq!(ring.active_total(), 0);

        // Active 8 ms interval recorded -> O(1) active_hz = 125 Hz.
        let t1 = t0 + Duration::from_micros(8_000);
        ring.push_timestamp(t1);
        assert_eq!(ring.active_len(), 1);
        assert_eq!(ring.active_total(), 1);
        assert_eq!(ring.last_active_at(), Some(t1));
        assert!((ring.active_hz().expect("active_hz") - 125.0).abs() < 0.01);

        // Idle gap > 50 ms is counted separately, not included in jitter stats or last_active_at.
        let t2 = t1 + Duration::from_micros(IDLE_GAP_THRESHOLD_US + 1);
        ring.push_timestamp(t2);
        assert_eq!(ring.idle_gaps(), 1);
        assert_eq!(ring.active_len(), 1);
        assert_eq!(ring.last_active_at(), Some(t1));

        // Exact boundary == IDLE_GAP_THRESHOLD_US counts as active.
        let t3 = t2 + Duration::from_micros(IDLE_GAP_THRESHOLD_US);
        ring.push_timestamp(t3);
        assert_eq!(ring.idle_gaps(), 1);
        assert_eq!(ring.active_len(), 2);
        assert_eq!(ring.last_active_at(), Some(t3));

        // Clear last timestamp prevents a pause gap from incrementing idle_gaps.
        ring.clear_last_timestamp();
        let t_after_pause = t3 + Duration::from_millis(200);
        ring.push_timestamp(t_after_pause);
        assert_eq!(ring.idle_gaps(), 1);
        assert_eq!(ring.active_len(), 2);

        // Overflow stays strictly capped at INTERVAL_RING_CAP and pop_front subtracts evicted sum_us.
        let mut cur = t_after_pause;
        for _ in 0..(INTERVAL_RING_CAP + 20) {
            cur += Duration::from_micros(8_000);
            ring.push_timestamp(cur);
        }
        assert_eq!(ring.active_len(), INTERVAL_RING_CAP);
        let stats = ring.summarize().expect("stats");
        assert!((stats.p50_us as i64 - 8_000).abs() == 0);
        assert!((stats.jitter_us).abs() < 1e-6);
        assert!((ring.active_hz().expect("full ring active_hz") - 125.0).abs() < 0.01);

        // Verify wrap-around sum_us eviction accuracy when interval length changes.
        for _ in 0..INTERVAL_RING_CAP {
            cur += Duration::from_micros(10_000);
            ring.push_timestamp(cur);
        }
        assert!((ring.active_hz().expect("100 Hz after wrap") - 100.0).abs() < 0.01);

        ring.reset();
        assert_eq!(ring.active_len(), 0);
        assert_eq!(ring.idle_gaps(), 0);
        assert_eq!(ring.active_total(), 0);
        assert!(ring.last_active_at().is_none());
        assert!(ring.active_hz().is_none());
        assert!(ring.summarize().is_none());
    }

    #[test]
    fn link_quality_grade_covers_all_states_and_exact_boundaries() {
        let mut ring = DiagIntervalRing::new();
        assert_eq!(ring.link_quality(None).grade, LinkQualityGrade::Waiting);
        assert_eq!(LinkQualityGrade::Waiting.pill_text(), "LINK: WAITING");
        assert_eq!(LinkQualityGrade::Waiting.as_i32(), 0);

        let t0 = Instant::now();
        ring.push_timestamp(t0);
        let mut cur = t0;
        for _ in 0..7 {
            cur += Duration::from_micros(8_000);
            ring.push_timestamp(cur);
        }
        assert_eq!(ring.active_len(), 7);
        assert_eq!(
            ring.link_quality(ring.summarize()).grade,
            LinkQualityGrade::Waiting
        );

        // 8 samples at steady 8 ms -> Excellent.
        cur += Duration::from_micros(8_000);
        ring.push_timestamp(cur);
        let q_exc = ring.link_quality(ring.summarize());
        assert_eq!(q_exc.grade, LinkQualityGrade::Excellent);
        assert_eq!(LinkQualityGrade::Excellent.pill_text(), "LINK: EXCELLENT");
        assert_eq!(LinkQualityGrade::Excellent.as_i32(), 1);
        assert_eq!(q_exc.missed_slots, 0);
        assert_eq!(q_exc.burst_pairs, 0);

        // Direct boundary checks on LinkQualityReport thresholds.
        let mk_ring_with = |dts: &[u64]| -> DiagIntervalRing {
            let mut r = DiagIntervalRing::new();
            let mut t = Instant::now();
            r.push_timestamp(t);
            for &dt in dts {
                t += Duration::from_micros(dt);
                r.push_timestamp(t);
            }
            r
        };
        let mk_stats = |jitter_us: f64, p50_us: u64, p99_us: u64, max_us: u64| IntervalStats {
            report_rate_hz: 1_000_000.0 / (p50_us as f64),
            jitter_us,
            p50_us,
            p99_us,
            min_us: p50_us,
            mean_us: p50_us as f64,
            max_us,
        };

        // Exact Excellent boundary: jitter == 500.0, tail_spread == 1_500, missed == 0, burst == 0.
        let steady_20 = mk_ring_with(&[10_000; 20]);
        assert_eq!(
            steady_20
                .link_quality(Some(mk_stats(500.0, 10_000, 11_500, 11_500)))
                .grade,
            LinkQualityGrade::Excellent
        );
        // Just over Excellent -> Fair (jitter == 500.1, tail_spread == 1_501).
        assert_eq!(
            steady_20
                .link_quality(Some(mk_stats(500.1, 10_000, 11_500, 11_500)))
                .grade,
            LinkQualityGrade::Fair
        );
        assert_eq!(
            steady_20
                .link_quality(Some(mk_stats(500.0, 10_000, 11_501, 11_501)))
                .grade,
            LinkQualityGrade::Fair
        );
        assert_eq!(LinkQualityGrade::Fair.pill_text(), "LINK: FAIR");
        assert_eq!(LinkQualityGrade::Fair.as_i32(), 2);

        // Exact Fair -> Spikes boundaries (3500.0 vs 3500.1, 8000 vs 8001, 25000 vs 25001).
        assert_eq!(
            steady_20
                .link_quality(Some(mk_stats(3_500.0, 10_000, 18_000, 25_000)))
                .grade,
            LinkQualityGrade::Fair
        );
        assert_eq!(
            steady_20
                .link_quality(Some(mk_stats(3_500.1, 10_000, 18_000, 25_000)))
                .grade,
            LinkQualityGrade::Spikes
        );
        assert_eq!(
            steady_20
                .link_quality(Some(mk_stats(1_000.0, 10_000, 18_001, 25_000)))
                .grade,
            LinkQualityGrade::Spikes
        );
        assert_eq!(
            steady_20
                .link_quality(Some(mk_stats(1_000.0, 10_000, 12_000, 25_001)))
                .grade,
            LinkQualityGrade::Spikes
        );
        assert_eq!(LinkQualityGrade::Spikes.pill_text(), "LINK: SPIKES");
        assert_eq!(LinkQualityGrade::Spikes.as_i32(), 3);

        // Missed slots boundary: > 1.5 * p50 (15_000 exact is NOT missed; 15_001 IS missed).
        // 1 missed out of 20 (5% -> 1*20 == 20 -> Fair); 2 missed out of 20 (>5% -> Spikes).
        let mut dts_exact = vec![10_000; 19];
        dts_exact.push(15_000);
        let r_exact = mk_ring_with(&dts_exact);
        let q_exact = r_exact.link_quality(Some(mk_stats(600.0, 10_000, 11_000, 15_000)));
        assert_eq!(q_exact.missed_slots, 0);

        let mut dts_1_miss = vec![10_000; 19];
        dts_1_miss.push(15_001);
        let r_1_miss = mk_ring_with(&dts_1_miss);
        let q_1_miss = r_1_miss.link_quality(Some(mk_stats(600.0, 10_000, 11_000, 15_001)));
        assert_eq!(q_1_miss.missed_slots, 1);
        assert_eq!(q_1_miss.grade, LinkQualityGrade::Fair);

        let mut dts_2_miss = vec![10_000; 18];
        dts_2_miss.extend([15_001, 15_001]);
        let r_2_miss = mk_ring_with(&dts_2_miss);
        let q_2_miss = r_2_miss.link_quality(Some(mk_stats(600.0, 10_000, 11_000, 15_001)));
        assert_eq!(q_2_miss.missed_slots, 2);
        assert_eq!(q_2_miss.grade, LinkQualityGrade::Spikes);

        // Burst pairs boundary: < 4_000 (4_000 is NOT burst; 3_999 IS burst). 4 -> Fair, 5 -> Spikes.
        let mut dts_4_burst = vec![10_000; 15];
        dts_4_burst.push(4_000);
        dts_4_burst.extend([3_999; 4]);
        let r_4_burst = mk_ring_with(&dts_4_burst);
        let q_4_burst = r_4_burst.link_quality(Some(mk_stats(600.0, 10_000, 11_000, 10_000)));
        assert_eq!(q_4_burst.burst_pairs, 4);
        assert_eq!(q_4_burst.grade, LinkQualityGrade::Fair);

        let mut dts_5_burst = vec![10_000; 15];
        dts_5_burst.extend([3_999; 5]);
        let r_5_burst = mk_ring_with(&dts_5_burst);
        let q_5_burst = r_5_burst.link_quality(Some(mk_stats(600.0, 10_000, 11_000, 10_000)));
        assert_eq!(q_5_burst.burst_pairs, 5);
        assert_eq!(q_5_burst.grade, LinkQualityGrade::Spikes);
    }

    #[test]
    fn hub_hops_and_baseline_delta_format_cleanly() {
        assert_eq!(hub_hops("1-2"), 0);
        assert_eq!(hub_hops("1-4.2"), 1);
        assert_eq!(hub_hops("3-1.2.4"), 2);
        assert_eq!(hub_hops("usb1"), 0);
        assert_eq!(hub_hops(""), 0);

        let usbc_stats = IntervalStats {
            report_rate_hz: 125.0,
            jitter_us: 13.0,
            p50_us: 8_000,
            p99_us: 8_050,
            min_us: 7_950,
            mean_us: 8_000.0,
            max_us: 8_100,
        };
        let pin = PinnedOverviewBaseline::from_snapshot(
            ConnectionKind::WiredUsbC,
            125.0,
            &usbc_stats,
            LinkQualityGrade::Excellent,
        );
        assert_eq!(pin.label, "USB-C 3537:100e");
        assert_eq!(
            baseline_label_for_connection(ConnectionKind::Dongle24Ghz),
            "Dongle 3537:103e"
        );

        let dongle_stats = IntervalStats {
            report_rate_hz: 93.0,
            jitter_us: 1978.0,
            p50_us: 10_000,
            p99_us: 14_100,
            min_us: 3_500,
            mean_us: 10_752.6,
            max_us: 16_000,
        };
        let delta = format_baseline_delta(&pin, &dongle_stats);
        assert!(delta.contains("vs Pin (USB-C 3537:100e: 125 Hz, 8.0 ms, 13 µs)"));
        assert!(delta.contains("-32 Hz"));
        assert!(delta.contains("+2.8 ms delay"));
        assert!(delta.contains("152× jitter (+1965 µs)"));

        // Sub-1µs guard prevents division-by-zero blowup.
        let mut tiny_pin = pin.clone();
        tiny_pin.jitter_us = 0.0;
        let small_curr = IntervalStats {
            jitter_us: 5.0,
            ..usbc_stats
        };
        let tiny_delta = format_baseline_delta(&tiny_pin, &small_curr);
        assert!(tiny_delta.contains("5.0× jitter"));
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
        assert_eq!(meta.vendor_hid_text, "0xFFA0 • OUT 32 B / IN 64 B");
        assert!(meta.link_text.contains("USB-C Wired"));
        assert!(meta.link_text.contains("12M"));
        assert!(meta.link_text.contains("3 if"));
        assert!(!meta.hub_warn);
        assert!(!meta.power_warn);
        assert!(!meta.has_warning);
        assert!(meta.power_text.contains("power=on"));
        assert_eq!(
            meta.nodes_text,
            "hidraw6, event19 (evdev rate: doctor latency)"
        );
        assert!(meta.endpoint_max_hz_text.contains("1000 Hz"));
        assert!(meta.endpoint_max_hz_text.contains("USB cap"));
        assert_eq!(meta.endpoint_max_hz_short, "EP cap: 1000 Hz");

        // Sysfs warning cases: indirect hub only, power=auto only, and combined.
        let mut hub_only = d_wired.clone();
        hub_only.port_path = "1-4.2".to_owned();
        let meta_hub_only = UsbOverviewMeta::from_topology_device(&hub_only, Some(&ep));
        assert!(meta_hub_only.hub_warn);
        assert!(!meta_hub_only.power_warn);
        assert!(meta_hub_only.has_warning);

        let mut pwr_only = d_wired.clone();
        pwr_only.power_control = Some("auto".to_owned());
        let meta_pwr_only = UsbOverviewMeta::from_topology_device(&pwr_only, Some(&ep));
        assert!(!meta_pwr_only.hub_warn);
        assert!(meta_pwr_only.power_warn);
        assert!(meta_pwr_only.has_warning);

        let mut warned = d_wired.clone();
        warned.port_path = "1-4.2".to_owned();
        warned.power_control = Some("auto".to_owned());
        let meta_warn = UsbOverviewMeta::from_topology_device(&warned, Some(&ep));
        assert!(meta_warn.hub_warn);
        assert!(meta_warn.power_warn);
        assert!(meta_warn.has_warning);
        assert!(meta_warn.link_text.contains("(⚠ via 1 hub)"));
        assert!(
            meta_warn
                .power_text
                .contains("power=auto (⚠ USB autosuspend)")
        );

        warned.port_path = "1-4.2.1".to_owned();
        let meta_2hubs = UsbOverviewMeta::from_topology_device(&warned, None);
        assert!(meta_2hubs.link_text.contains("(⚠ via 2 hubs)"));

        let meta_no_ep = UsbOverviewMeta::from_topology_device(&d_dongle, None);
        assert!(meta_no_ep.link_text.contains("Dongle 2.4G"));
        assert_eq!(meta_no_ep.endpoint_max_hz_text, "—");
        assert_eq!(meta_no_ep.endpoint_max_hz_short, "EP cap: —");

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
        assert_eq!(demo.endpoint_max_hz_short, "EP cap: 1000 Hz (sim)");

        let live_fb = UsbOverviewMeta::fallback_for_connection(ConnectionKind::WiredUsbC, false);
        assert_eq!(live_fb.vid_pid_text, "3537:100e");
        assert!(live_fb.link_text.contains("unavailable"));
    }

    #[test]
    fn kpi_and_circularity_badges_format_all_states() {
        let empty_report = LinkQualityReport {
            grade: LinkQualityGrade::Waiting,
            missed_slots: 0,
            burst_pairs: 0,
            tail_spread_us: 0,
            max_active_us: 0,
        };
        let idle = format_overview_kpis(None, &empty_report, 0, 2, 10, false, false);
        assert_eq!(idle.delay_value, "—");
        assert_eq!(idle.jitter_value, "—");
        assert_eq!(idle.jitter_sub, "ring 0/256 • miss 0 • burst 0");
        assert_eq!(idle.samples_value, "10");
        assert_eq!(idle.samples_sub, "0x0A/0x03 • off • gaps 2");

        let stats = IntervalStats {
            report_rate_hz: 125.0,
            jitter_us: 412.4,
            p50_us: 8_000,
            p99_us: 10_200,
            min_us: 7_500,
            mean_us: 8_100.0,
            max_us: 11_000,
        };
        let report = LinkQualityReport {
            grade: LinkQualityGrade::Fair,
            missed_slots: 1,
            burst_pairs: 2,
            tail_spread_us: 2_200,
            max_active_us: 11_000,
        };
        let active = format_overview_kpis(Some(stats), &report, 128, 3, 500, true, false);
        assert_eq!(active.delay_value, "8.0 / 8.1 ms");
        assert_eq!(active.delay_sub, "p99 10.2 • tail +2.2 • max 11.0 ms");
        assert_eq!(active.jitter_value, "412 µs");
        assert_eq!(active.jitter_sub, "ring 128/256 • miss 1 • burst 2");
        assert_eq!(active.samples_sub, "0x0A/0x03 • live • idle 3");

        let throttled = format_overview_kpis(Some(stats), &report, 128, 4, 510, true, true);
        assert_eq!(throttled.samples_sub, "0x0A/0x03 • idle (~10 Hz) • gaps 4");

        let drift = RestDriftReport::skipped();
        let empty = CircularityTracker::new("left").finalize(drift.clone());
        assert_eq!(format_circularity_badge(&empty), "No samples");
        assert_eq!(
            circularity_badge_grade(&empty),
            CircularityBadgeGrade::Muted
        );
        assert_eq!(CircularityBadgeGrade::Muted.as_i32(), 0);

        let mut partial = CircularityTracker::new("left");
        partial.record_sample(1.0, 0.0);
        let partial_rep = partial.finalize(drift.clone());
        assert!(format_circularity_badge(&partial_rep).contains("sweep rim"));
        assert_eq!(
            circularity_badge_grade(&partial_rep),
            CircularityBadgeGrade::Warn
        );
        assert_eq!(CircularityBadgeGrade::Warn.as_i32(), 2);

        let mut full = CircularityTracker::new("left");
        for i in 0..72 {
            let angle = ((i as f64) + 0.5) * std::f64::consts::TAU / 72.0;
            full.record_sample(angle.cos(), angle.sin());
        }
        let ok_rep = full.finalize(drift.clone());
        assert!(format_circularity_badge(&ok_rep).contains("72/72 • 0.00% RMSE"));
        assert_eq!(circularity_badge_grade(&ok_rep), CircularityBadgeGrade::Ok);
        assert_eq!(CircularityBadgeGrade::Ok.as_i32(), 1);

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
        assert_eq!(circularity_badge_grade(&no_rmse), CircularityBadgeGrade::Ok);

        let mut boundary_ok = no_rmse.clone();
        boundary_ok.rmse = Some(ELEVATED_CIRCULARITY_RMSE);
        assert_eq!(
            circularity_badge_grade(&boundary_ok),
            CircularityBadgeGrade::Ok
        );

        let mut elevated = no_rmse.clone();
        elevated.rmse = Some(ELEVATED_CIRCULARITY_RMSE + 0.001);
        assert_eq!(
            circularity_badge_grade(&elevated),
            CircularityBadgeGrade::Warn
        );

        let mut nan_rmse = no_rmse.clone();
        nan_rmse.rmse = Some(f64::NAN);
        assert_eq!(
            circularity_badge_grade(&nan_rmse),
            CircularityBadgeGrade::Warn
        );

        let mut unavail = no_rmse;
        unavail.status = StickCalibrationStatus::AxisUnavailable;
        assert_eq!(format_circularity_badge(&unavail), "Axis unavailable");
        assert_eq!(
            circularity_badge_grade(&unavail),
            CircularityBadgeGrade::Muted
        );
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
            ls_y: 64,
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
        assert!(ls.contains("(191,  64)"));
        assert!(ls.contains("+0.50"));
        assert!(ls.contains("-0.50"));
        assert!(rs.contains("(  1, 255)"));
        assert!(rs.contains("-0.99"));
        assert!(rs.contains("+1.00"));
        assert!(tr.contains("100%"));
        assert!(tr.contains("0%"));

        // Verify boundary raw axis values 0, 1, 128, 255 against SharedLiveState::norm_axis.
        let bounds = LiveState {
            ls_x: 0,
            ls_y: 128,
            rs_x: 1,
            rs_y: 255,
            ..sample
        };
        let (ls_b, rs_b, _) = format_raw_axes(bounds);
        assert!(ls_b.contains("(  0, 128)"));
        assert!(ls_b.contains("norm (-1.00, +0.00)"));
        assert!(rs_b.contains("(  1, 255)"));
        assert!(rs_b.contains("norm (-0.99, +1.00)"));
    }

    #[test]
    fn overview_render_cache_gates_subkeys_and_link_throttle() {
        let mut cache = OverviewRenderCache::default();
        let t0 = Instant::now();

        assert!(cache.should_update_total_samples(0));
        assert!(!cache.should_update_total_samples(0));
        assert!(cache.should_update_total_samples(1));
        assert!(!cache.should_update_total_samples(1));

        assert!(cache.should_update_samples_sub((true, false, 0)));
        assert!(!cache.should_update_samples_sub((true, false, 0)));
        assert!(cache.should_update_samples_sub((true, true, 0)));

        let lk = OverviewLinkGateKey {
            pinned_active: false,
            ring_empty: false,
            ring_warming: true,
        };
        assert!(cache.should_update_link(lk, 4, t0));
        // Within 125 ms with new active sample -> throttled.
        assert!(!cache.should_update_link(lk, 5, t0 + Duration::from_millis(124)));
        // At 125 ms with unchanged active_total (idle) -> 0 Hz (skipped).
        assert!(!cache.should_update_link(lk, 4, t0 + Duration::from_millis(125)));
        // At 125 ms with new active sample -> allowed (flushes trailing sample).
        assert!(cache.should_update_link(lk, 5, t0 + Duration::from_millis(125)));
        // Immediate recalculation when ring crosses < 8 warming boundary or pin toggles.
        let lk_warmed = OverviewLinkGateKey {
            ring_warming: false,
            ..lk
        };
        assert!(cache.should_update_link(lk_warmed, 5, t0 + Duration::from_millis(130)));
        cache.invalidate_link();
        assert!(cache.should_update_link(lk_warmed, 5, t0 + Duration::from_millis(131)));

        // Circularity sub-keys stay gated at rest and clear cleanly.
        assert!(cache.should_update_ls_circ((0, 0, false)));
        assert!(!cache.should_update_ls_circ((0, 0, false)));
        assert!(cache.should_update_rs_circ((0, 0, false)));
        assert!(!cache.should_update_rs_circ((0, 0, false)));
        cache.clear_circularity();
        assert!(cache.should_update_ls_circ((0, 0, false)));
        assert!(cache.should_update_rs_circ((0, 0, false)));

        // Raw live readouts gate independently.
        assert!(cache.should_update_ls((128, 128)));
        assert!(!cache.should_update_ls((128, 128)));
        assert!(cache.should_update_rs((128, 128)));
        assert!(!cache.should_update_rs((128, 128)));
        assert!(cache.should_update_triggers((0, 0)));
        assert!(!cache.should_update_triggers((0, 0)));
        assert!(cache.should_update_imu(([0; 3], [0; 3])));
        assert!(!cache.should_update_imu(([0; 3], [0; 3])));
        assert!(cache.should_update_buttons((0, 0, 0, 0, 0)));
        assert!(!cache.should_update_buttons((0, 0, 0, 0, 0)));

        cache.clear();
        assert!(cache.should_update_total_samples(1));
        assert!(cache.should_update_ls((128, 128)));
        assert!(cache.should_update_rs((128, 128)));
        assert!(cache.should_update_triggers((0, 0)));
        assert!(cache.should_update_imu(([0; 3], [0; 3])));
        assert!(cache.should_update_buttons((0, 0, 0, 0, 0)));

        // Contiguous slice link quality matches DiagIntervalRing::link_quality.
        let mut buf = [8_000_u64; 16];
        let stats = summarize_intervals_in_place(&mut buf);
        let report = link_quality_for_slice(&buf, stats);
        assert_eq!(report.grade, LinkQualityGrade::Excellent);
    }

    #[test]
    fn overview_render_cache_isolates_ls_rs_and_triggers() {
        let mut cache = OverviewRenderCache::default();
        assert!(cache.should_update_ls((128, 128)));
        assert!(cache.should_update_rs((128, 128)));
        assert!(cache.should_update_triggers((0, 0)));

        // Pressing LT/RT triggers only triggers `should_update_triggers`.
        assert!(cache.should_update_triggers((200, 0)));
        assert!(!cache.should_update_ls((128, 128)));
        assert!(!cache.should_update_rs((128, 128)));

        // Moving LS only triggers `should_update_ls`.
        assert!(cache.should_update_ls((129, 128)));
        assert!(!cache.should_update_rs((128, 128)));
        assert!(!cache.should_update_triggers((200, 0)));

        // Moving RS only triggers `should_update_rs`.
        assert!(cache.should_update_rs((128, 255)));
        assert!(!cache.should_update_ls((129, 128)));
        assert!(!cache.should_update_triggers((200, 0)));

        assert_eq!(
            format_raw_stick("LS", 128, 128),
            "LS raw (128, 128)  norm (+0.00, +0.00)"
        );
        assert_eq!(
            format_raw_triggers(255, 0),
            "LT 255/255 (100%)   RT   0/255 (  0%)"
        );
    }
}
