//! Read-only `evdev` analog stick calibration diagnostics (P3 vertical slice: Advanced Calibration Lab).
//!
//! Design invariants:
//! - Zero external crates beyond existing `libc`, `serde`, and `thiserror`.
//! - Reuses `latency.rs` read-only `evdev` helpers: `O_RDONLY | O_NONBLOCK | O_CLOEXEC | O_NOFOLLOW`,
//!   zero `EVIOCGRAB`, zero `/dev/hidraw*` opens, zero `SaveConfigPage`, zero `0x0A/0x02` writes.
//! - Does NOT fabricate a `raw vs mapped` toggle: protocol notes do not verify whether `0x0A/0x02 = 1`
//!   bypasses firmware deadzone before `0x0A/0x03`, and no temporary `deadzone=0` write is performed.
//! - Computes circularity RMSE strictly from per-sector edge maxima `r_max[sector]` across
//!   `72 × 5°` fixed angular bins (`r >= 0.75`, reliability gate `coverage >= 90%`).
//! - Emits explicit `insufficient_coverage` / `no_samples` status with `rmse: None` instead of
//!   reporting a misleading RMSE when the user has not completed the outer rim sweep.
//! - Uses Linux `evdev` axis sign convention: `+X` = right, `-X` = left, `-Y` = up, `+Y` = down.

use crate::error::CoreError;
use crate::fleet::FleetRegistry;
use crate::hotplug::poll_timeout_ms;
use crate::ipc::check_posix_rc;
use crate::latency::{
    ABS_X, ABS_Y, EV_ABS, EV_SYN, INPUT_EVENT_SIZE, IOC_READ, READ_BATCH_EVENTS, SYN_DROPPED,
    SYN_REPORT, SYS_HIDRAW, SYS_USB_DEVICES, drain_pending_evdev, evdev_bit_is_set,
    find_matching_device_meta, format_permission_denied_hint, linux_ioc, open_evdev_readonly,
    parse_event_selector, parse_input_event_bytes, probe_evdev_abs_bits, read_evdev_name,
    select_candidate_devices, set_evdev_monotonic_clock,
};
use crate::usb_env::IdentityConfidence;
use crate::usb_topology::{UsbTopologyDevice, scan_sysfs_at};
use serde::{Deserialize, Serialize};
use std::f64::consts::TAU;
use std::fs::File;
use std::io::{self, Read};
use std::mem::{MaybeUninit, size_of};
use std::os::fd::AsRawFd;
use std::path::Path;
use std::time::{Duration, Instant};

/// Fixed angular sector count (`72 × 5° = 360°`).
pub const SECTOR_COUNT: usize = 72;
/// Minimum normalized radius included in per-sector edge maxima `r_max[sector]`.
pub const EDGE_MIN_RADIUS: f64 = 0.75;
/// Minimum percentage of covered angular sectors required to emit a reliable circularity RMSE.
pub const MIN_COVERAGE_PCT: f64 = 90.0;
/// Exact minimum covered sector count satisfying `>= MIN_COVERAGE_PCT` (`65 / 72 = 90.28%`).
pub const MIN_COVERED_SECTORS: usize = 65;

const _: () = {
    assert!((MIN_COVERED_SECTORS * 100) >= 90 * SECTOR_COUNT);
    assert!(((MIN_COVERED_SECTORS - 1) * 100) < 90 * SECTOR_COUNT);
};

/// Default circularity sweep window in seconds.
pub const DEFAULT_CALIBRATION_DURATION_SECS: u64 = 10;
/// Minimum allowed circularity sweep window in seconds.
pub const MIN_CALIBRATION_DURATION_SECS: u64 = 1;
/// Maximum allowed circularity sweep window in seconds.
pub const MAX_CALIBRATION_DURATION_SECS: u64 = 60;

/// Default quiet rest-drift window in seconds.
pub const DEFAULT_REST_SECS: u64 = 3;
/// Minimum allowed rest-drift window in seconds (`0` skips rest sampling).
pub const MIN_REST_SECS: u64 = 0;
/// Maximum allowed rest-drift window in seconds.
pub const MAX_REST_SECS: u64 = 30;

const ABS_RX: u16 = 0x03;
const ABS_RY: u16 = 0x04;

const fn eviocgabs(abs: u8) -> libc::Ioctl {
    linux_ioc(IOC_READ, b'E', 0x40 + abs, size_of::<libc::input_absinfo>())
}

// Verify generic Linux `EVIOCGABS(abs)` request numbers match `<linux/input.h>`.
#[cfg(not(any(
    target_arch = "mips",
    target_arch = "mips64",
    target_arch = "powerpc",
    target_arch = "powerpc64",
    target_arch = "sparc",
    target_arch = "sparc64"
)))]
const _: () = {
    assert!(size_of::<libc::input_absinfo>() == 24);
    assert!(eviocgabs(ABS_X as u8) as u32 == 0x8018_4540);
    assert!(eviocgabs(ABS_Y as u8) as u32 == 0x8018_4541);
    assert!(eviocgabs(ABS_RX as u8) as u32 == 0x8018_4543);
    assert!(eviocgabs(ABS_RY as u8) as u32 == 0x8018_4544);
};

/// Which analog stick(s) to measure during calibration diagnostics.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum StickSelection {
    Left,
    Right,
    #[default]
    Both,
}

impl StickSelection {
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Left => "left",
            Self::Right => "right",
            Self::Both => "both",
        }
    }

    #[must_use]
    pub const fn includes_left(self) -> bool {
        matches!(self, Self::Left | Self::Both)
    }

    #[must_use]
    pub const fn includes_right(self) -> bool {
        matches!(self, Self::Right | Self::Both)
    }
}

/// Parses `--stick` (`left`, `right`, `both`).
pub fn parse_stick_selection(raw: &str) -> Result<StickSelection, CoreError> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "left" | "ls" => Ok(StickSelection::Left),
        "right" | "rs" => Ok(StickSelection::Right),
        "both" => Ok(StickSelection::Both),
        other => Err(CoreError::InvalidValue {
            field: "--stick",
            detail: format!("expected left|right|both, got '{other}'"),
        }),
    }
}

/// Options controlling a read-only `evdev` stick calibration check.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CalibrationOptions {
    pub stick: StickSelection,
    pub duration: Duration,
    pub rest_duration: Duration,
    pub event: Option<String>,
}

impl Default for CalibrationOptions {
    fn default() -> Self {
        Self {
            stick: StickSelection::Both,
            duration: Duration::from_secs(DEFAULT_CALIBRATION_DURATION_SECS),
            rest_duration: Duration::from_secs(DEFAULT_REST_SECS),
            event: None,
        }
    }
}

/// Overall outcome of a read-only `evdev` calibration check.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CalibrationStatus {
    Ok,
    InsufficientCoverage,
    NoSamples,
    NoDevice,
    NoGamepadEventNode,
    NoStickAxes,
    PermissionDenied,
    ClockError,
    IoError,
}

impl CalibrationStatus {
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Ok => "ok",
            Self::InsufficientCoverage => "insufficient_coverage",
            Self::NoSamples => "no_samples",
            Self::NoDevice => "no_device",
            Self::NoGamepadEventNode => "no_gamepad_event_node",
            Self::NoStickAxes => "no_stick_axes",
            Self::PermissionDenied => "permission_denied",
            Self::ClockError => "clock_error",
            Self::IoError => "io_error",
        }
    }
}

/// Per-stick circularity outcome.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum StickCalibrationStatus {
    Ok,
    InsufficientCoverage,
    NoSamples,
    AxisUnavailable,
}

impl StickCalibrationStatus {
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Ok => "ok",
            Self::InsufficientCoverage => "insufficient_coverage",
            Self::NoSamples => "no_samples",
            Self::AxisUnavailable => "axis_unavailable",
        }
    }
}

/// Outcome of the quiet rest-drift sampling window.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DriftStatus {
    Ok,
    Skipped,
    NoSamples,
}

impl DriftStatus {
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Ok => "ok",
            Self::Skipped => "skipped",
            Self::NoSamples => "no_samples",
        }
    }
}

/// Range metadata returned by `EVIOCGABS` for a single `EV_ABS` axis.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct AxisRange {
    pub min: i32,
    pub max: i32,
    pub flat: i32,
    pub fuzz: i32,
}

/// Directional deflection extrema (`evdev` convention: `+X` right, `-Y` up, `+Y` down).
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct AxisAsymmetry {
    pub left: f64,
    pub right: f64,
    pub up: f64,
    pub down: f64,
    /// `right - left` (positive means stronger rightward deflection).
    pub horizontal_imbalance: f64,
    /// `down - up` (positive means stronger downward deflection).
    pub vertical_imbalance: f64,
}

/// Summary of resting stick center drift over `duration_secs`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RestDriftReport {
    pub status: DriftStatus,
    pub duration_secs: u64,
    pub samples: u64,
    /// Number of dynamic `SYN_REPORT` updates observed during rest (`0` = static `EVIOCGABS` snapshot).
    pub syn_updates: u64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mean_x: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mean_y: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mean_radius: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_radius: Option<f64>,
}

impl RestDriftReport {
    #[must_use]
    pub fn skipped() -> Self {
        Self {
            status: DriftStatus::Skipped,
            duration_secs: 0,
            samples: 0,
            syn_updates: 0,
            mean_x: None,
            mean_y: None,
            mean_radius: None,
            max_radius: None,
        }
    }
}

/// Circularity and rest-drift diagnostics for a single analog stick.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StickCalibrationReport {
    pub stick: String,
    pub status: StickCalibrationStatus,
    pub sector_count: usize,
    pub covered_sectors: usize,
    pub coverage_pct: f64,
    /// `None` whenever `status != Ok` (never emits a fake RMSE on incomplete sweeps).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rmse: Option<f64>,
    /// Maximum positive radial overshoot `max(r_max[s] - 1.0, 0.0)`; `None` when `status != Ok`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_overshoot: Option<f64>,
    pub edge_samples: u64,
    pub total_samples: u64,
    pub asymmetry: AxisAsymmetry,
    pub rest_drift: RestDriftReport,
}

impl StickCalibrationReport {
    fn unavailable(stick: &str) -> Self {
        Self {
            stick: stick.to_owned(),
            status: StickCalibrationStatus::AxisUnavailable,
            sector_count: SECTOR_COUNT,
            covered_sectors: 0,
            coverage_pct: 0.0,
            rmse: None,
            max_overshoot: None,
            edge_samples: 0,
            total_samples: 0,
            asymmetry: AxisAsymmetry::default(),
            rest_drift: RestDriftReport::skipped(),
        }
    }
}

/// Full report emitted by `supernova-ctl doctor calibration`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CalibrationReport {
    pub status: CalibrationStatus,
    pub stick_selection: StickSelection,
    pub duration_secs: u64,
    pub rest_secs: u64,
    pub axis_source: String,
    pub raw_mode_available: bool,
    pub hidraw_opened: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub selected_event: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub device_name: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub vid: Option<u16>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pid: Option<u16>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub port_path: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub confidence: Option<IdentityConfidence>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub clock_source: Option<String>,
    pub dropped_batches: u64,
    pub total_events: u64,
    #[serde(default)]
    pub sticks: Vec<StickCalibrationReport>,
    #[serde(default)]
    pub notes: Vec<String>,
}

impl CalibrationReport {
    fn base(
        status: CalibrationStatus,
        stick: StickSelection,
        duration_secs: u64,
        rest_secs: u64,
    ) -> Self {
        Self {
            status,
            stick_selection: stick,
            duration_secs,
            rest_secs,
            axis_source: "evdev_abs".to_owned(),
            raw_mode_available: false,
            hidraw_opened: false,
            selected_event: None,
            device_name: None,
            vid: None,
            pid: None,
            port_path: None,
            confidence: None,
            clock_source: None,
            dropped_batches: 0,
            total_events: 0,
            sticks: Vec::new(),
            notes: Vec::new(),
        }
    }
}

/// Normalizes a raw `EV_ABS` integer reading linearly from `[range.min, range.max]` to `[-1.0, 1.0]`.
///
/// Out-of-range values are intentionally left unclamped so overshoot remains observable.
#[must_use]
pub fn normalize_axis(value: i32, range: AxisRange) -> Option<f64> {
    if range.max <= range.min {
        return None;
    }
    let min = i64::from(range.min);
    let max = i64::from(range.max);
    let center = (min + max) as f64 / 2.0;
    let half_span = (max - min) as f64 / 2.0;
    let norm = (f64::from(value) - center) / half_span;
    norm.is_finite().then_some(norm)
}

/// Maps a non-zero `(x, y)` point onto a fixed `72 × 5°` angular sector index (`0..72`).
#[must_use]
pub fn sector_index(x: f64, y: f64) -> Option<usize> {
    if !x.is_finite() || !y.is_finite() || (x == 0.0 && y == 0.0) {
        return None;
    }
    let wrapped = y.atan2(x).rem_euclid(TAU);
    let idx = ((wrapped / TAU) * (SECTOR_COUNT as f64)).floor() as usize;
    Some(idx.min(SECTOR_COUNT - 1))
}

/// Pure circularity accumulator using fixed `72 × 5°` edge-maximum sectors (`r >= 0.75`).
#[derive(Debug, Clone)]
pub struct CircularityTracker {
    stick: String,
    r_max: [Option<f64>; SECTOR_COUNT],
    max_left: f64,
    max_right: f64,
    max_up: f64,
    max_down: f64,
    edge_samples: u64,
    total_samples: u64,
}

impl CircularityTracker {
    #[must_use]
    pub fn new(stick: &str) -> Self {
        Self {
            stick: stick.to_owned(),
            r_max: [None; SECTOR_COUNT],
            max_left: 0.0,
            max_right: 0.0,
            max_up: 0.0,
            max_down: 0.0,
            edge_samples: 0,
            total_samples: 0,
        }
    }

    /// Feeds one normalized `(x, y)` sweep sample (`+X` right, `-Y` up, `+Y` down).
    pub fn record_sample(&mut self, x: f64, y: f64) {
        if !x.is_finite() || !y.is_finite() {
            return;
        }
        self.total_samples = self.total_samples.saturating_add(1);
        self.max_left = self.max_left.max((-x).max(0.0));
        self.max_right = self.max_right.max(x.max(0.0));
        self.max_up = self.max_up.max((-y).max(0.0));
        self.max_down = self.max_down.max(y.max(0.0));

        let r = x.hypot(y);
        if r >= EDGE_MIN_RADIUS
            && let Some(idx) = sector_index(x, y)
            && let Some(slot) = self.r_max.get_mut(idx)
        {
            self.edge_samples = self.edge_samples.saturating_add(1);
            *slot = Some(slot.map_or(r, |cur| cur.max(r)));
        }
    }

    /// Number of angular sectors currently covered at `r >= EDGE_MIN_RADIUS`.
    #[must_use]
    pub fn covered_sectors(&self) -> usize {
        self.r_max.iter().flatten().count()
    }

    /// Number of edge samples (`r >= EDGE_MIN_RADIUS`) accumulated so far.
    #[must_use]
    pub const fn edge_samples(&self) -> u64 {
        self.edge_samples
    }

    /// Returns `true` if at least one sample has been recorded.
    #[must_use]
    pub const fn has_samples(&self) -> bool {
        self.total_samples > 0
    }

    /// Finalizes the circularity report and attaches `rest_drift`.
    ///
    /// Computes `rmse` and `max_overshoot` strictly from per-sector edge maxima `r_max[s]`
    /// and ONLY when `coverage_pct >= MIN_COVERAGE_PCT` (`90%`).
    #[must_use]
    pub fn finalize(&self, rest_drift: RestDriftReport) -> StickCalibrationReport {
        let mut covered_sectors: usize = 0;
        let mut sq_err_sum = 0.0_f64;
        let mut max_overshoot = 0.0_f64;

        for r in self.r_max.iter().flatten() {
            covered_sectors += 1;
            let err = *r - 1.0;
            sq_err_sum += err * err;
            max_overshoot = max_overshoot.max(err.max(0.0));
        }

        let coverage_pct = (covered_sectors as f64) * 100.0 / (SECTOR_COUNT as f64);
        let (status, rmse, overshoot) = if self.total_samples == 0 {
            (StickCalibrationStatus::NoSamples, None, None)
        } else if covered_sectors < MIN_COVERED_SECTORS {
            (StickCalibrationStatus::InsufficientCoverage, None, None)
        } else {
            let rms = (sq_err_sum / (covered_sectors as f64)).sqrt();
            (StickCalibrationStatus::Ok, Some(rms), Some(max_overshoot))
        };

        StickCalibrationReport {
            stick: self.stick.clone(),
            status,
            sector_count: SECTOR_COUNT,
            covered_sectors,
            coverage_pct,
            rmse,
            max_overshoot: overshoot,
            edge_samples: self.edge_samples,
            total_samples: self.total_samples,
            asymmetry: AxisAsymmetry {
                left: self.max_left,
                right: self.max_right,
                up: self.max_up,
                down: self.max_down,
                horizontal_imbalance: self.max_right - self.max_left,
                vertical_imbalance: self.max_down - self.max_up,
            },
            rest_drift,
        }
    }
}

/// Accumulator for stick center drift during a quiet rest window.
#[derive(Debug, Clone, Default)]
pub struct RestDriftTracker {
    initial: Option<(f64, f64)>,
    sum_x: f64,
    sum_y: f64,
    sum_r: f64,
    max_r: f64,
    syn_updates: u64,
}

impl RestDriftTracker {
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Seeds the initial resting coordinate from `EVIOCGABS` (used only when 0 `SYN_REPORT` updates occur).
    pub fn seed_initial(&mut self, x: f64, y: f64) {
        if x.is_finite() && y.is_finite() {
            self.initial = Some((x, y));
        }
    }

    /// Records a dynamic resting coordinate emitted on `SYN_REPORT`.
    pub fn record_syn_sample(&mut self, x: f64, y: f64) {
        if !x.is_finite() || !y.is_finite() {
            return;
        }
        let r = x.hypot(y);
        self.sum_x += x;
        self.sum_y += y;
        self.sum_r += r;
        self.max_r = self.max_r.max(r);
        self.syn_updates = self.syn_updates.saturating_add(1);
    }

    /// Finalizes resting center drift stats over `duration_secs`.
    #[must_use]
    pub fn finalize(&self, duration_secs: u64) -> RestDriftReport {
        if duration_secs == 0 {
            return RestDriftReport::skipped();
        }
        if self.syn_updates == 0 {
            return match self.initial {
                Some((x, y)) => {
                    let r = x.hypot(y);
                    RestDriftReport {
                        status: DriftStatus::Ok,
                        duration_secs,
                        samples: 1,
                        syn_updates: 0,
                        mean_x: Some(x),
                        mean_y: Some(y),
                        mean_radius: Some(r),
                        max_radius: Some(r),
                    }
                }
                None => RestDriftReport {
                    status: DriftStatus::NoSamples,
                    duration_secs,
                    samples: 0,
                    syn_updates: 0,
                    mean_x: None,
                    mean_y: None,
                    mean_radius: None,
                    max_radius: None,
                },
            };
        }
        let n = self.syn_updates as f64;
        RestDriftReport {
            status: DriftStatus::Ok,
            duration_secs,
            samples: self.syn_updates,
            syn_updates: self.syn_updates,
            mean_x: Some(self.sum_x / n),
            mean_y: Some(self.sum_y / n),
            mean_radius: Some(self.sum_r / n),
            max_radius: Some(self.max_r),
        }
    }
}

/// Decoded `EV_ABS` pair emitted by `StickEventDecoder` on a clean `SYN_REPORT`.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct StickBatchUpdate {
    pub left: Option<(f64, f64)>,
    pub right: Option<(f64, f64)>,
}

/// Per-stick raw axis calibration state tracked across `EV_ABS` and `EV_SYN`.
#[derive(Debug, Clone, Copy)]
struct AxisPairState {
    x_range: AxisRange,
    y_range: AxisRange,
    x_val: i32,
    y_val: i32,
    dirty: bool,
}

impl AxisPairState {
    fn normalized(&self) -> Option<(f64, f64)> {
        Some((
            normalize_axis(self.x_val, self.x_range)?,
            normalize_axis(self.y_val, self.y_range)?,
        ))
    }
}

/// Stateful decoder turning raw `evdev` events into synchronized `(left, right)` stick samples.
///
/// Discards batches spanning `SYN_DROPPED` and the following kernel resync `SYN_REPORT`.
#[derive(Debug, Clone)]
pub struct StickEventDecoder {
    left: Option<AxisPairState>,
    right: Option<AxisPairState>,
    discard_next_batch: bool,
    pub dropped_batches: u64,
    pub total_events: u64,
}

impl StickEventDecoder {
    #[must_use]
    pub fn new(
        left: Option<(AxisRange, AxisRange, i32, i32)>,
        right: Option<(AxisRange, AxisRange, i32, i32)>,
    ) -> Self {
        Self {
            left: left.map(|(x_range, y_range, x_val, y_val)| AxisPairState {
                x_range,
                y_range,
                x_val,
                y_val,
                dirty: false,
            }),
            right: right.map(|(x_range, y_range, x_val, y_val)| AxisPairState {
                x_range,
                y_range,
                x_val,
                y_val,
                dirty: false,
            }),
            discard_next_batch: false,
            dropped_batches: 0,
            total_events: 0,
        }
    }

    #[must_use]
    pub fn left_current(&self) -> Option<(f64, f64)> {
        self.left.and_then(|s| s.normalized())
    }

    #[must_use]
    pub fn right_current(&self) -> Option<(f64, f64)> {
        self.right.and_then(|s| s.normalized())
    }

    #[must_use]
    pub fn has_left(&self) -> bool {
        self.left.is_some()
    }

    #[must_use]
    pub fn has_right(&self) -> bool {
        self.right.is_some()
    }

    #[must_use]
    pub fn is_discarding_dropped_batch(&self) -> bool {
        self.discard_next_batch
    }

    /// Replaces cached raw axis values after a `SYN_DROPPED` resync without marking them dirty.
    pub fn resync_axes(&mut self, left: Option<(i32, i32)>, right: Option<(i32, i32)>) {
        if let (Some(s), Some((x, y))) = (self.left.as_mut(), left) {
            s.x_val = x;
            s.y_val = y;
            s.dirty = false;
        }
        if let (Some(s), Some((x, y))) = (self.right.as_mut(), right) {
            s.x_val = x;
            s.y_val = y;
            s.dirty = false;
        }
    }

    /// Feeds one decoded `evdev` event `(type_, code, value)`.
    /// Returns `Some(StickBatchUpdate)` on a clean `SYN_REPORT` when at least one stick changed.
    pub fn record_event(&mut self, type_: u16, code: u16, value: i32) -> Option<StickBatchUpdate> {
        self.total_events = self.total_events.saturating_add(1);
        match type_ {
            EV_ABS => {
                if self.discard_next_batch {
                    return None;
                }
                match code {
                    ABS_X => {
                        if let Some(s) = self.left.as_mut() {
                            s.x_val = value;
                            s.dirty = true;
                        }
                    }
                    ABS_Y => {
                        if let Some(s) = self.left.as_mut() {
                            s.y_val = value;
                            s.dirty = true;
                        }
                    }
                    ABS_RX => {
                        if let Some(s) = self.right.as_mut() {
                            s.x_val = value;
                            s.dirty = true;
                        }
                    }
                    ABS_RY => {
                        if let Some(s) = self.right.as_mut() {
                            s.y_val = value;
                            s.dirty = true;
                        }
                    }
                    _ => {}
                }
                None
            }
            EV_SYN if code == SYN_DROPPED => {
                self.dropped_batches = self.dropped_batches.saturating_add(1);
                self.discard_next_batch = true;
                if let Some(s) = self.left.as_mut() {
                    s.dirty = false;
                }
                if let Some(s) = self.right.as_mut() {
                    s.dirty = false;
                }
                None
            }
            EV_SYN if code == SYN_REPORT => {
                if self.discard_next_batch {
                    self.discard_next_batch = false;
                    return None;
                }
                let mut update = StickBatchUpdate::default();
                if let Some(s) = self.left.as_mut()
                    && s.dirty
                {
                    s.dirty = false;
                    update.left = s.normalized();
                }
                if let Some(s) = self.right.as_mut()
                    && s.dirty
                {
                    s.dirty = false;
                    update.right = s.normalized();
                }
                (update.left.is_some() || update.right.is_some()).then_some(update)
            }
            _ => None,
        }
    }
}

/// Derives the top-level report status strictly from per-stick outcomes.
#[must_use]
pub fn summarize_calibration_status(sticks: &[StickCalibrationReport]) -> CalibrationStatus {
    let measured: Vec<_> = sticks
        .iter()
        .filter(|s| s.status != StickCalibrationStatus::AxisUnavailable)
        .collect();
    if measured.is_empty() {
        return CalibrationStatus::NoStickAxes;
    }
    if measured
        .iter()
        .all(|s| s.status == StickCalibrationStatus::NoSamples)
    {
        return CalibrationStatus::NoSamples;
    }
    if measured
        .iter()
        .any(|s| s.status != StickCalibrationStatus::Ok)
    {
        return CalibrationStatus::InsufficientCoverage;
    }
    CalibrationStatus::Ok
}

/// Returns `true` when `abs_bits` advertises `ABS_X` + `ABS_Y`.
#[must_use]
pub fn has_left_stick_axes(abs_bits: &[u8]) -> bool {
    evdev_bit_is_set(abs_bits, ABS_X) && evdev_bit_is_set(abs_bits, ABS_Y)
}

/// Returns `true` when `abs_bits` advertises `ABS_RX` + `ABS_RY`.
#[must_use]
pub fn has_right_stick_axes(abs_bits: &[u8]) -> bool {
    evdev_bit_is_set(abs_bits, ABS_RX) && evdev_bit_is_set(abs_bits, ABS_RY)
}

fn read_abs_info(fd: &File, axis: u16) -> io::Result<(AxisRange, i32)> {
    let mut info = MaybeUninit::<libc::input_absinfo>::zeroed();
    // SAFETY: `fd` is an open evdev descriptor; `info` points to a valid writable `libc::input_absinfo`
    // matching `EVIOCGABS(axis)`.
    check_posix_rc(unsafe {
        libc::ioctl(fd.as_raw_fd(), eviocgabs(axis as u8), info.as_mut_ptr())
    })?;
    // SAFETY: `ioctl` returned >= 0, initializing all fields of `input_absinfo`.
    let info = unsafe { info.assume_init() };
    Ok((
        AxisRange {
            min: info.minimum,
            max: info.maximum,
            flat: info.flat,
            fuzz: info.fuzz,
        },
        info.value,
    ))
}

struct SelectedCalEvdev {
    event_name: String,
    file: File,
    abs_bits: [u8; crate::latency::ABS_BIT_BYTES],
    device_name: Option<String>,
    vid: Option<u16>,
    pid: Option<u16>,
    port_path: Option<String>,
    confidence: Option<IdentityConfidence>,
}

fn matches_requested_stick(selection: StickSelection, abs_bits: &[u8]) -> bool {
    let has_l = has_left_stick_axes(abs_bits);
    let has_r = has_right_stick_axes(abs_bits);
    match selection {
        StickSelection::Left => has_l,
        StickSelection::Right => has_r,
        StickSelection::Both => has_l || has_r,
    }
}

fn select_evdev_for_calibration(
    opts: &CalibrationOptions,
    topology: &[UsbTopologyDevice],
    duration_secs: u64,
    rest_secs: u64,
) -> Result<SelectedCalEvdev, Box<CalibrationReport>> {
    if let Some(explicit) = &opts.event {
        let safe_event = match parse_event_selector(explicit) {
            Ok(name) => name,
            Err(err) => {
                let mut r = CalibrationReport::base(
                    CalibrationStatus::NoDevice,
                    opts.stick,
                    duration_secs,
                    rest_secs,
                );
                r.notes.push(err.to_string());
                return Err(Box::new(r));
            }
        };
        let file = match open_evdev_readonly(&safe_event) {
            Ok(f) => f,
            Err(err) if err.kind() == io::ErrorKind::PermissionDenied => {
                let mut r = CalibrationReport::base(
                    CalibrationStatus::PermissionDenied,
                    opts.stick,
                    duration_secs,
                    rest_secs,
                );
                r.selected_event = Some(safe_event.clone());
                r.notes.push(format_permission_denied_hint(&safe_event));
                return Err(Box::new(r));
            }
            Err(err) => {
                let status = if err.kind() == io::ErrorKind::NotFound {
                    CalibrationStatus::NoDevice
                } else {
                    CalibrationStatus::IoError
                };
                let mut r = CalibrationReport::base(status, opts.stick, duration_secs, rest_secs);
                r.selected_event = Some(safe_event.clone());
                r.notes
                    .push(format!("failed to open /dev/input/{safe_event}: {err}"));
                return Err(Box::new(r));
            }
        };
        let abs_bits = match probe_evdev_abs_bits(&file) {
            Ok(Some(bits)) => bits,
            Ok(None) => {
                let mut r = CalibrationReport::base(
                    CalibrationStatus::NoGamepadEventNode,
                    opts.stick,
                    duration_secs,
                    rest_secs,
                );
                r.selected_event = Some(safe_event.clone());
                r.notes
                    .push(format!("/dev/input/{safe_event} does not expose EV_ABS."));
                return Err(Box::new(r));
            }
            Err(err) => {
                let mut r = CalibrationReport::base(
                    CalibrationStatus::IoError,
                    opts.stick,
                    duration_secs,
                    rest_secs,
                );
                r.selected_event = Some(safe_event.clone());
                r.notes.push(format!(
                    "EVIOCGBIT failed on /dev/input/{safe_event}: {err}"
                ));
                return Err(Box::new(r));
            }
        };
        if !matches_requested_stick(opts.stick, &abs_bits) {
            let mut r = CalibrationReport::base(
                CalibrationStatus::NoStickAxes,
                opts.stick,
                duration_secs,
                rest_secs,
            );
            r.selected_event = Some(safe_event.clone());
            r.notes.push(format!(
                "/dev/input/{safe_event} does not advertise the requested '{}' stick axes.",
                opts.stick.as_str()
            ));
            return Err(Box::new(r));
        }
        let meta = find_matching_device_meta(topology, &safe_event);
        let device_name = read_evdev_name(&file);
        return Ok(SelectedCalEvdev {
            event_name: safe_event,
            file,
            abs_bits,
            device_name,
            vid: meta.map(|m| m.vid),
            pid: meta.map(|m| m.pid),
            port_path: meta.map(|m| m.port_path.clone()),
            confidence: meta.map(|m| m.confidence),
        });
    }

    let candidates = select_candidate_devices(topology);
    if candidates.is_empty() {
        let mut r = CalibrationReport::base(
            CalibrationStatus::NoDevice,
            opts.stick,
            duration_secs,
            rest_secs,
        );
        r.notes
            .push("No matching GameSir Super Nova USB input event node found in sysfs.".to_owned());
        return Err(Box::new(r));
    }

    let mut denied_event: Option<String> = None;
    let mut saw_ev_abs_node = false;
    for dev in candidates {
        for ev in &dev.input_events {
            let file = match open_evdev_readonly(ev) {
                Ok(f) => f,
                Err(err) if err.kind() == io::ErrorKind::PermissionDenied => {
                    if denied_event.is_none() {
                        denied_event = Some(ev.clone());
                    }
                    continue;
                }
                Err(_) => continue,
            };
            if let Ok(Some(abs_bits)) = probe_evdev_abs_bits(&file) {
                saw_ev_abs_node = true;
                if matches_requested_stick(opts.stick, &abs_bits) {
                    let device_name = read_evdev_name(&file);
                    return Ok(SelectedCalEvdev {
                        event_name: ev.clone(),
                        file,
                        abs_bits,
                        device_name,
                        vid: Some(dev.vid),
                        pid: Some(dev.pid),
                        port_path: Some(dev.port_path.clone()),
                        confidence: Some(dev.confidence),
                    });
                }
            }
        }
    }

    if let Some(ev) = denied_event {
        let mut r = CalibrationReport::base(
            CalibrationStatus::PermissionDenied,
            opts.stick,
            duration_secs,
            rest_secs,
        );
        r.selected_event = Some(ev.clone());
        r.notes.push(format_permission_denied_hint(&ev));
        return Err(Box::new(r));
    }

    let status = if saw_ev_abs_node {
        CalibrationStatus::NoStickAxes
    } else {
        CalibrationStatus::NoGamepadEventNode
    };
    let mut r = CalibrationReport::base(status, opts.stick, duration_secs, rest_secs);
    r.notes.push(format!(
        "No accessible candidate event node exposed the requested '{}' stick axes.",
        opts.stick.as_str()
    ));
    Err(Box::new(r))
}

fn resync_axes_from_absinfo(file: &File, decoder: &mut StickEventDecoder) -> io::Result<()> {
    let left = if decoder.has_left() {
        let (_, x) = read_abs_info(file, ABS_X)?;
        let (_, y) = read_abs_info(file, ABS_Y)?;
        Some((x, y))
    } else {
        None
    };
    let right = if decoder.has_right() {
        let (_, x) = read_abs_info(file, ABS_RX)?;
        let (_, y) = read_abs_info(file, ABS_RY)?;
        Some((x, y))
    } else {
        None
    };
    decoder.resync_axes(left, right);
    Ok(())
}

fn poll_evdev_window(
    file: &mut File,
    duration: Duration,
    decoder: &mut StickEventDecoder,
    tick_interval: Option<Duration>,
    on_event: impl FnMut(Option<StickBatchUpdate>, Option<u64>),
) -> Option<String> {
    poll_evdev_window_with_resync(
        file,
        duration,
        decoder,
        tick_interval,
        on_event,
        resync_axes_from_absinfo,
    )
}

fn poll_evdev_window_with_resync(
    file: &mut File,
    duration: Duration,
    decoder: &mut StickEventDecoder,
    tick_interval: Option<Duration>,
    mut on_event: impl FnMut(Option<StickBatchUpdate>, Option<u64>),
    mut resync: impl FnMut(&File, &mut StickEventDecoder) -> io::Result<()>,
) -> Option<String> {
    let start = Instant::now();
    let Some(deadline) = start.checked_add(duration) else {
        return Some("calibration duration overflowed monotonic clock".to_owned());
    };
    let mut next_tick = tick_interval.and_then(|step| start.checked_add(step));
    let mut raw_buf = [0_u8; READ_BATCH_EVENTS * INPUT_EVENT_SIZE];

    loop {
        let now = Instant::now();
        if now >= deadline {
            if tick_interval.is_some() {
                on_event(None, Some(duration.as_secs()));
            }
            break;
        }
        if let (Some(step), Some(due)) = (tick_interval, next_tick)
            && now >= due
        {
            on_event(None, Some(now.saturating_duration_since(start).as_secs()));
            next_tick = now.checked_add(step);
        }
        let rem = deadline.saturating_duration_since(now);
        let wait = tick_interval.map_or(rem, |step| rem.min(step));
        let mut pfd = libc::pollfd {
            fd: file.as_raw_fd(),
            events: libc::POLLIN,
            revents: 0,
        };
        // SAFETY: `pfd` points to a single initialized `libc::pollfd` valid for this call.
        let rc = unsafe { libc::poll(&mut pfd, 1, poll_timeout_ms(wait)) };
        if rc < 0 {
            let err = io::Error::last_os_error();
            if err.kind() == io::ErrorKind::Interrupted {
                continue;
            }
            return Some(format!("poll failed: {err}"));
        }
        if rc == 0 {
            continue;
        }
        if (pfd.revents & (libc::POLLERR | libc::POLLHUP | libc::POLLNVAL)) != 0 {
            return Some("input device disconnected or returned poll error".to_owned());
        }
        if (pfd.revents & libc::POLLIN) == 0 {
            continue;
        }
        'read_loop: loop {
            match file.read(&mut raw_buf) {
                Ok(0) => return Some("input device reached EOF".to_owned()),
                Ok(n) => {
                    let complete = n - (n % INPUT_EVENT_SIZE);
                    for chunk in raw_buf[..complete].chunks_exact(INPUT_EVENT_SIZE) {
                        if let Some((_ts_us, type_, code, value)) = parse_input_event_bytes(chunk) {
                            let was_discarding = decoder.is_discarding_dropped_batch();
                            if let Some(update) = decoder.record_event(type_, code, value) {
                                on_event(Some(update), None);
                            } else if was_discarding && !decoder.is_discarding_dropped_batch() {
                                // Drain queued stale events and discard the rest of `raw_buf` BEFORE
                                // snapshotting kernel `absinfo`, preventing mixed-timestamp (X_old, Y_new) pairs.
                                if let Err(err) = drain_pending_evdev(file) {
                                    return Some(format!(
                                        "evdev drain after SYN_DROPPED failed: {err}"
                                    ));
                                }
                                if let Err(err) = resync(file, decoder) {
                                    return Some(format!(
                                        "EVIOCGABS resync after SYN_DROPPED failed: {err}"
                                    ));
                                }
                                break 'read_loop;
                            }
                        }
                    }
                    if Instant::now() >= deadline {
                        if tick_interval.is_some() {
                            on_event(None, Some(duration.as_secs()));
                        }
                        return None;
                    }
                }
                Err(err) if err.kind() == io::ErrorKind::WouldBlock => break,
                Err(err) if err.kind() == io::ErrorKind::Interrupted => continue,
                Err(err) => return Some(format!("read failed: {err}")),
            }
        }
    }

    None
}

/// Live progress snapshot emitted during TTY calibration sweeps.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CalibrationProgress {
    pub phase: &'static str,
    pub elapsed_secs: u64,
    pub total_secs: u64,
    pub left_covered: Option<usize>,
    pub right_covered: Option<usize>,
}

const PROGRESS_TICK_INTERVAL: Duration = Duration::from_millis(250);

/// Runs a read-only `evdev` stick calibration check on the live system.
///
/// Never opens `/dev/hidraw*`, never invokes `EVIOCGRAB`, and never sends `SaveConfigPage` or
/// `0x0A/0x02` mode writes. Optional `on_phase` callback fires right before each timed window
/// (`("rest", rest_secs)` and `("sweep", duration_secs)`).
#[must_use]
pub fn collect_evdev_calibration(
    opts: &CalibrationOptions,
    fleet: &FleetRegistry,
    on_phase: impl FnMut(&'static str, u64),
) -> CalibrationReport {
    collect_evdev_calibration_with_progress(opts, fleet, on_phase, None)
}

/// Same as [`collect_evdev_calibration`], with an optional throttled progress callback for TTY UIs.
#[must_use]
pub fn collect_evdev_calibration_with_progress(
    opts: &CalibrationOptions,
    fleet: &FleetRegistry,
    mut on_phase: impl FnMut(&'static str, u64),
    mut on_progress: Option<&mut dyn FnMut(CalibrationProgress)>,
) -> CalibrationReport {
    let duration = opts.duration.clamp(
        Duration::from_secs(MIN_CALIBRATION_DURATION_SECS),
        Duration::from_secs(MAX_CALIBRATION_DURATION_SECS),
    );
    let rest_duration = opts.rest_duration.clamp(
        Duration::from_secs(MIN_REST_SECS),
        Duration::from_secs(MAX_REST_SECS),
    );
    let duration_secs = duration.as_secs();
    let rest_secs = rest_duration.as_secs();

    let topology = scan_sysfs_at(
        Path::new(SYS_USB_DEVICES),
        Some(Path::new(SYS_HIDRAW)),
        Some(fleet),
        true,
    );
    let mut selected = match select_evdev_for_calibration(opts, &topology, duration_secs, rest_secs)
    {
        Ok(s) => s,
        Err(report) => return *report,
    };

    let mut report =
        CalibrationReport::base(CalibrationStatus::Ok, opts.stick, duration_secs, rest_secs);
    report.selected_event = Some(selected.event_name.clone());
    report.device_name = selected.device_name;
    report.vid = selected.vid;
    report.pid = selected.pid;
    report.port_path = selected.port_path;
    report.confidence = selected.confidence;

    if let Err(err) = set_evdev_monotonic_clock(&selected.file) {
        report.status = CalibrationStatus::ClockError;
        report.notes.push(format!(
            "EVIOCSCLOCKID(CLOCK_MONOTONIC) failed on /dev/input/{}: {err}",
            selected.event_name
        ));
        return report;
    }
    report.clock_source = Some("CLOCK_MONOTONIC".to_owned());

    if let Err(err) = drain_pending_evdev(&mut selected.file) {
        report.status = CalibrationStatus::IoError;
        report
            .notes
            .push(format!("pre-measurement drain failed: {err}"));
        return report;
    }

    let left_init = if opts.stick.includes_left() && has_left_stick_axes(&selected.abs_bits) {
        match (
            read_abs_info(&selected.file, ABS_X),
            read_abs_info(&selected.file, ABS_Y),
        ) {
            (Ok((xr, xv)), Ok((yr, yv))) => Some((xr, yr, xv, yv)),
            (Err(err), _) | (_, Err(err)) => {
                report.status = CalibrationStatus::IoError;
                report.notes.push(format!(
                    "EVIOCGABS failed for left stick on /dev/input/{}: {err}",
                    selected.event_name
                ));
                return report;
            }
        }
    } else {
        None
    };

    let right_init = if opts.stick.includes_right() && has_right_stick_axes(&selected.abs_bits) {
        match (
            read_abs_info(&selected.file, ABS_RX),
            read_abs_info(&selected.file, ABS_RY),
        ) {
            (Ok((xr, xv)), Ok((yr, yv))) => Some((xr, yr, xv, yv)),
            (Err(err), _) | (_, Err(err)) => {
                report.status = CalibrationStatus::IoError;
                report.notes.push(format!(
                    "EVIOCGABS failed for right stick on /dev/input/{}: {err}",
                    selected.event_name
                ));
                return report;
            }
        }
    } else {
        None
    };

    let mut decoder = StickEventDecoder::new(left_init, right_init);
    let mut left_drift = RestDriftTracker::new();
    let mut right_drift = RestDriftTracker::new();
    if let Some((x, y)) = decoder.left_current() {
        left_drift.seed_initial(x, y);
    }
    if let Some((x, y)) = decoder.right_current() {
        right_drift.seed_initial(x, y);
    }

    let tick_step = on_progress.as_ref().map(|_| PROGRESS_TICK_INTERVAL);
    let mut io_err: Option<String> = None;
    if rest_secs > 0 {
        on_phase("rest", rest_secs);
        io_err = poll_evdev_window(
            &mut selected.file,
            rest_duration,
            &mut decoder,
            tick_step,
            |upd, tick| {
                if let Some(upd) = upd {
                    if let Some((x, y)) = upd.left {
                        left_drift.record_syn_sample(x, y);
                    }
                    if let Some((x, y)) = upd.right {
                        right_drift.record_syn_sample(x, y);
                    }
                }
                if let (Some(elapsed_secs), Some(cb)) = (tick, on_progress.as_deref_mut()) {
                    cb(CalibrationProgress {
                        phase: "rest",
                        elapsed_secs,
                        total_secs: rest_secs,
                        left_covered: None,
                        right_covered: None,
                    });
                }
            },
        );
    }

    let mut left_circ = CircularityTracker::new("left");
    let mut right_circ = CircularityTracker::new("right");
    let show_left = opts.stick.includes_left() && left_init.is_some();
    let show_right = opts.stick.includes_right() && right_init.is_some();
    if io_err.is_none() {
        on_phase("sweep", duration_secs);
        io_err = poll_evdev_window(
            &mut selected.file,
            duration,
            &mut decoder,
            tick_step,
            |upd, tick| {
                if let Some(upd) = upd {
                    if let Some((x, y)) = upd.left {
                        left_circ.record_sample(x, y);
                    }
                    if let Some((x, y)) = upd.right {
                        right_circ.record_sample(x, y);
                    }
                }
                if let (Some(elapsed_secs), Some(cb)) = (tick, on_progress.as_deref_mut()) {
                    cb(CalibrationProgress {
                        phase: "sweep",
                        elapsed_secs,
                        total_secs: duration_secs,
                        left_covered: show_left.then(|| left_circ.covered_sectors()),
                        right_covered: show_right.then(|| right_circ.covered_sectors()),
                    });
                }
            },
        );
    }

    report.dropped_batches = decoder.dropped_batches;
    report.total_events = decoder.total_events;

    let mut sticks = Vec::new();
    if opts.stick.includes_left() {
        if left_init.is_some() {
            sticks.push(left_circ.finalize(left_drift.finalize(rest_secs)));
        } else {
            sticks.push(StickCalibrationReport::unavailable("left"));
        }
    }
    if opts.stick.includes_right() {
        if right_init.is_some() {
            sticks.push(right_circ.finalize(right_drift.finalize(rest_secs)));
        } else {
            sticks.push(StickCalibrationReport::unavailable("right"));
        }
    }
    report.sticks = sticks;

    if let Some(err) = io_err {
        report.status = CalibrationStatus::IoError;
        report.notes.push(err);
    } else {
        report.status = summarize_calibration_status(&report.sticks);
        if report.status == CalibrationStatus::InsufficientCoverage {
            report.notes.push(format!(
                "One or more sticks reached less than {MIN_COVERAGE_PCT:.0}% sector coverage; rmse is omitted to avoid misleading values."
            ));
        } else if report.status == CalibrationStatus::NoSamples {
            report.notes.push(
                "No stick movement samples captured during the sweep window; rotate the stick slowly along the full outer rim."
                    .to_owned(),
            );
        }
    }

    report.notes.push(
        "Read-only evdev stream only (zero EVIOCGRAB, zero hidraw, zero SaveConfigPage). raw_mode_available is false because 0x0A/0x03 pre-deadzone raw bypass is unverified in captured frames; no deadzone=0 write is performed."
            .to_owned(),
    );
    report.notes.push(
        "Axis convention: +X right, -X left, -Y up, +Y down (standard Linux evdev gamepad coordinates)."
            .to_owned(),
    );
    report
}

#[cfg(test)]
#[expect(clippy::unwrap_used, reason = "unit test module")]
mod tests {
    use super::*;
    use crate::latency::ABS_BIT_BYTES;
    use std::f64::consts::{FRAC_PI_4, PI};

    fn xbox_range() -> AxisRange {
        AxisRange {
            min: -32768,
            max: 32767,
            flat: 128,
            fuzz: 16,
        }
    }

    fn feed_full_circle(tracker: &mut CircularityTracker, radius: f64) {
        for i in 0..SECTOR_COUNT {
            let theta = ((i as f64) + 0.5) * TAU / (SECTOR_COUNT as f64);
            tracker.record_sample(radius * theta.cos(), radius * theta.sin());
        }
    }

    #[test]
    fn parse_stick_selection_accepts_known_and_rejects_unknown() {
        assert_eq!(parse_stick_selection("left").unwrap(), StickSelection::Left);
        assert_eq!(parse_stick_selection(" LS ").unwrap(), StickSelection::Left);
        assert_eq!(
            parse_stick_selection("right").unwrap(),
            StickSelection::Right
        );
        assert_eq!(parse_stick_selection("rs").unwrap(), StickSelection::Right);
        assert_eq!(parse_stick_selection("BOTH").unwrap(), StickSelection::Both);
        assert!(parse_stick_selection("middle").is_err());
        assert!(parse_stick_selection("").is_err());

        assert!(StickSelection::Left.includes_left());
        assert!(!StickSelection::Left.includes_right());
        assert!(!StickSelection::Right.includes_left());
        assert!(StickSelection::Right.includes_right());
        assert!(StickSelection::Both.includes_left());
        assert!(StickSelection::Both.includes_right());
    }

    #[test]
    fn normalize_axis_maps_range_linearly_and_rejects_invalid_range() {
        let r = xbox_range();
        assert!((normalize_axis(-32768, r).unwrap() + 1.0).abs() < 1e-12);
        assert!((normalize_axis(32767, r).unwrap() - 1.0).abs() < 1e-12);
        assert!(normalize_axis(0, r).unwrap().abs() < 1e-4);

        let sym = AxisRange {
            min: -100,
            max: 100,
            flat: 0,
            fuzz: 0,
        };
        assert_eq!(normalize_axis(0, sym), Some(0.0));
        assert_eq!(normalize_axis(50, sym), Some(0.5));
        assert_eq!(normalize_axis(-100, sym), Some(-1.0));
        // Unclamped overshoot remains observable.
        assert_eq!(normalize_axis(120, sym), Some(1.2));

        let bad_eq = AxisRange {
            min: 10,
            max: 10,
            flat: 0,
            fuzz: 0,
        };
        let bad_inv = AxisRange {
            min: 10,
            max: 5,
            flat: 0,
            fuzz: 0,
        };
        assert_eq!(normalize_axis(10, bad_eq), None);
        assert_eq!(normalize_axis(7, bad_inv), None);
    }

    #[test]
    fn sector_index_covers_all_quadrants_and_rejects_origin_or_non_finite() {
        assert_eq!(sector_index(0.0, 0.0), None);
        assert_eq!(sector_index(f64::NAN, 1.0), None);
        assert_eq!(sector_index(1.0, f64::INFINITY), None);
        assert_eq!(sector_index(f64::NEG_INFINITY, 0.0), None);

        assert_eq!(sector_index(1.0, 0.0), Some(0));
        assert_eq!(sector_index(0.0, 1.0), Some(18));
        assert_eq!(sector_index(-1.0, 0.0), Some(36));
        assert_eq!(sector_index(0.0, -1.0), Some(54));
        // Just below 2*PI lands in the last sector (71), including FP wrap edge where rem_euclid == TAU.
        let near_end = -1e-6_f64;
        assert_eq!(sector_index(1.0, near_end), Some(SECTOR_COUNT - 1));
        assert_eq!(sector_index(1.0, -1e-17_f64), Some(SECTOR_COUNT - 1));
        // Negative zero y at -x wraps cleanly to PI (sector 36).
        assert_eq!(sector_index(-1.0, -0.0), Some(36));
        assert_eq!(sector_index(FRAC_PI_4.cos(), FRAC_PI_4.sin()), Some(9));
        assert_eq!(sector_index(PI.cos(), PI.sin()), Some(36));
    }

    #[test]
    fn circularity_tracker_perfect_circle_and_speed_invariance() {
        let mut t = CircularityTracker::new("left");
        assert_eq!(t.covered_sectors(), 0);
        feed_full_circle(&mut t, 1.0);
        assert_eq!(t.covered_sectors(), SECTOR_COUNT);
        // Dwell heavily in sector 0 with an interior sample (0.8) and an edge sample (1.0).
        // Neither may pull RMSE away from 0.0 because RMSE uses r_max[sector] only.
        for _ in 0..500 {
            t.record_sample(0.80, 0.01);
        }
        // Sub-threshold interior noise (< 0.75) must not add edge samples or sectors.
        t.record_sample(0.749, 0.0);
        t.record_sample(f64::NAN, 1.0);
        t.record_sample(1.0, f64::INFINITY);

        let r = t.finalize(RestDriftReport::skipped());
        assert_eq!(r.status, StickCalibrationStatus::Ok);
        assert_eq!(r.covered_sectors, SECTOR_COUNT);
        assert!((r.coverage_pct - 100.0).abs() < 1e-9);
        assert_eq!(r.edge_samples, (SECTOR_COUNT as u64) + 500);
        assert_eq!(r.total_samples, (SECTOR_COUNT as u64) + 501);
        assert!(r.rmse.unwrap() < 1e-12);
        assert!(r.max_overshoot.unwrap() < 1e-12);
    }

    #[test]
    fn circularity_tracker_edge_threshold_and_coverage_gate() {
        let mut sub_threshold = CircularityTracker::new("left");
        sub_threshold.record_sample(0.74, 0.0);
        let r0 = sub_threshold.finalize(RestDriftReport::skipped());
        assert_eq!(r0.status, StickCalibrationStatus::InsufficientCoverage);
        assert_eq!(r0.covered_sectors, 0);
        assert_eq!(r0.edge_samples, 0);
        assert_eq!(r0.total_samples, 1);
        assert!(r0.rmse.is_none());
        assert!(r0.max_overshoot.is_none());

        // Exact boundary r == 0.75 counts toward sector coverage.
        let mut boundary = CircularityTracker::new("left");
        boundary.record_sample(EDGE_MIN_RADIUS, 0.0);
        let rb = boundary.finalize(RestDriftReport::skipped());
        assert_eq!(rb.covered_sectors, 1);
        assert_eq!(rb.edge_samples, 1);
        assert!(rb.rmse.is_none());

        // 64/72 = 88.89% < 90% must be insufficient_coverage with no RMSE.
        let mut low = CircularityTracker::new("left");
        for i in 0..64 {
            let theta = ((i as f64) + 0.5) * TAU / (SECTOR_COUNT as f64);
            low.record_sample(theta.cos(), theta.sin());
        }
        let rl = low.finalize(RestDriftReport::skipped());
        assert_eq!(rl.status, StickCalibrationStatus::InsufficientCoverage);
        assert_eq!(rl.covered_sectors, 64);
        assert!(rl.coverage_pct < MIN_COVERAGE_PCT);
        assert!(rl.rmse.is_none());
        assert!(rl.max_overshoot.is_none());

        // 65/72 = 90.28% >= 90% is accepted and reports RMSE.
        let mut ok = CircularityTracker::new("left");
        for i in 0..65 {
            let theta = ((i as f64) + 0.5) * TAU / (SECTOR_COUNT as f64);
            ok.record_sample(theta.cos(), theta.sin());
        }
        let ro = ok.finalize(RestDriftReport::skipped());
        assert_eq!(ro.status, StickCalibrationStatus::Ok);
        assert_eq!(ro.covered_sectors, 65);
        assert!(ro.coverage_pct >= MIN_COVERAGE_PCT);
        assert!(ro.rmse.unwrap() < 1e-12);

        // Zero samples must report no_samples, never RMSE.
        let empty_t = CircularityTracker::new("right");
        assert!(!empty_t.has_samples());
        assert_eq!(empty_t.edge_samples(), 0);
        let empty = empty_t.finalize(RestDriftReport::skipped());
        assert_eq!(empty.status, StickCalibrationStatus::NoSamples);
        assert!(empty.rmse.is_none());
        assert!(empty.max_overshoot.is_none());

        // Inner-only sample marks has_samples without incrementing edge_samples.
        let mut inner = CircularityTracker::new("left");
        inner.record_sample(0.25, 0.25);
        assert!(inner.has_samples());
        assert_eq!(inner.edge_samples(), 0);
        assert_eq!(inner.covered_sectors(), 0);
        inner.record_sample(0.95, 0.0);
        assert_eq!(inner.edge_samples(), 1);
        assert_eq!(inner.covered_sectors(), 1);
    }

    #[test]
    fn circularity_tracker_detects_overshoot_rmse_and_evdev_asymmetry() {
        let mut t = CircularityTracker::new("right");
        feed_full_circle(&mut t, 1.0);
        // Sector 0 overshoot to 1.2 -> error = 0.2, sq = 0.04.
        t.record_sample(1.2, 0.02);
        // Asymmetry in evdev convention: +X right, -X left, -Y up, +Y down.
        t.record_sample(-0.90, 0.0);
        t.record_sample(0.0, -0.80);
        t.record_sample(0.0, 0.95);

        let r = t.finalize(RestDriftReport::skipped());
        assert_eq!(r.status, StickCalibrationStatus::Ok);
        let expected_rmse = (0.04_f64 / (SECTOR_COUNT as f64)).sqrt();
        assert!((r.rmse.unwrap() - expected_rmse).abs() < 1e-4);
        assert!(r.max_overshoot.unwrap() > 0.199 && r.max_overshoot.unwrap() < 0.202);
        assert!((r.asymmetry.right - 1.2).abs() < 1e-9);
        assert!(r.asymmetry.left >= 0.999);
        assert!(r.asymmetry.up >= 0.999);
        assert!(r.asymmetry.down >= 0.999);
        assert!(r.asymmetry.horizontal_imbalance > 0.19);
        assert!(r.asymmetry.vertical_imbalance.abs() < 1e-3);

        // Explicit directional test with asymmetric interior-only samples.
        let mut asym = CircularityTracker::new("left");
        asym.record_sample(-0.5, 0.0);
        asym.record_sample(0.7, 0.0);
        asym.record_sample(0.0, -0.4); // up
        asym.record_sample(0.0, 0.6); // down
        let ra = asym.finalize(RestDriftReport::skipped());
        assert!((ra.asymmetry.left - 0.5).abs() < 1e-12);
        assert!((ra.asymmetry.right - 0.7).abs() < 1e-12);
        assert!((ra.asymmetry.up - 0.4).abs() < 1e-12);
        assert!((ra.asymmetry.down - 0.6).abs() < 1e-12);
        assert!((ra.asymmetry.horizontal_imbalance - 0.2).abs() < 1e-12);
        assert!((ra.asymmetry.vertical_imbalance - 0.2).abs() < 1e-12);
    }

    #[test]
    fn rest_drift_tracker_handles_skipped_static_absinfo_and_dynamic_samples() {
        let mut skipped = RestDriftTracker::new();
        skipped.seed_initial(0.05, 0.0);
        let rs = skipped.finalize(0);
        assert_eq!(rs.status, DriftStatus::Skipped);
        assert_eq!(rs.samples, 0);
        assert!(rs.mean_radius.is_none());

        let empty = RestDriftTracker::new().finalize(3);
        assert_eq!(empty.status, DriftStatus::NoSamples);
        assert!(empty.mean_radius.is_none());

        // Non-finite seeds on either axis must be ignored.
        let mut nan_x = RestDriftTracker::new();
        nan_x.seed_initial(f64::NAN, 0.0);
        assert_eq!(nan_x.finalize(3).status, DriftStatus::NoSamples);
        let mut nan_y = RestDriftTracker::new();
        nan_y.seed_initial(0.0, f64::INFINITY);
        assert_eq!(nan_y.finalize(3).status, DriftStatus::NoSamples);

        // Static stick with zero SYN_REPORT events reports seeded EVIOCGABS reading.
        let mut static_t = RestDriftTracker::new();
        static_t.seed_initial(0.03, 0.04);
        let rst = static_t.finalize(3);
        assert_eq!(rst.status, DriftStatus::Ok);
        assert_eq!(rst.samples, 1);
        assert_eq!(rst.syn_updates, 0);
        assert!((rst.mean_x.unwrap() - 0.03).abs() < 1e-12);
        assert!((rst.mean_y.unwrap() - 0.04).abs() < 1e-12);
        assert!((rst.mean_radius.unwrap() - 0.05).abs() < 1e-12);
        assert!((rst.max_radius.unwrap() - 0.05).abs() < 1e-12);

        // Dynamic samples supersede initial seed and reject non-finite inputs.
        let mut dyn_t = RestDriftTracker::new();
        dyn_t.seed_initial(0.99, 0.99);
        dyn_t.record_syn_sample(0.0, 0.0);
        dyn_t.record_syn_sample(0.06, 0.08); // r = 0.10
        dyn_t.record_syn_sample(f64::NAN, 0.0);
        let rd = dyn_t.finalize(5);
        assert_eq!(rd.status, DriftStatus::Ok);
        assert_eq!(rd.duration_secs, 5);
        assert_eq!(rd.samples, 2);
        assert_eq!(rd.syn_updates, 2);
        assert!((rd.mean_x.unwrap() - 0.03).abs() < 1e-12);
        assert!((rd.mean_y.unwrap() - 0.04).abs() < 1e-12);
        assert!((rd.mean_radius.unwrap() - 0.05).abs() < 1e-12);
        assert!((rd.max_radius.unwrap() - 0.10).abs() < 1e-12);
    }

    #[test]
    fn stick_event_decoder_tracks_pairs_and_discards_syn_dropped_batches() {
        let r = AxisRange {
            min: -100,
            max: 100,
            flat: 0,
            fuzz: 0,
        };
        let mut dec = StickEventDecoder::new(Some((r, r, 0, 20)), Some((r, r, -10, 0)));
        assert_eq!(dec.left_current(), Some((0.0, 0.2)));
        assert_eq!(dec.right_current(), Some((-0.1, 0.0)));

        // Single-axis change retains paired Y from seed.
        assert!(dec.record_event(EV_ABS, ABS_X, 50).is_none());
        let u1 = dec.record_event(EV_SYN, SYN_REPORT, 0).unwrap();
        assert_eq!(u1.left, Some((0.5, 0.2)));
        assert!(u1.right.is_none());

        // Repeated SYN_REPORT with no dirty axes produces None.
        assert!(dec.record_event(EV_SYN, SYN_REPORT, 0).is_none());

        // Right stick updates + unrelated ABS code ignored.
        assert!(dec.record_event(EV_ABS, 0x10, 99).is_none());
        assert!(dec.record_event(EV_ABS, ABS_RX, 25).is_none());
        assert!(dec.record_event(EV_ABS, ABS_RY, -40).is_none());
        // Non-SYN_REPORT / non-SYN_DROPPED EV_SYN code (e.g. SYN_MT_REPORT = 2) must not flush.
        assert!(dec.record_event(EV_SYN, 2, 0).is_none());
        let u2 = dec.record_event(EV_SYN, SYN_REPORT, 0).unwrap();
        assert!(u2.left.is_none());
        assert_eq!(u2.right, Some((0.25, -0.4)));

        // SYN_DROPPED discards dirty state, ignores EV_ABS until resync, and drops the resync SYN_REPORT.
        assert!(dec.has_left());
        assert!(dec.has_right());
        let left_only = StickEventDecoder::new(Some((r, r, 0, 0)), None);
        assert!(left_only.has_left() && !left_only.has_right());
        let right_only = StickEventDecoder::new(None, Some((r, r, 0, 0)));
        assert!(!right_only.has_left() && right_only.has_right());
        assert!(!dec.is_discarding_dropped_batch());
        assert!(dec.record_event(EV_ABS, ABS_X, 100).is_none());
        assert!(dec.record_event(EV_ABS, ABS_RX, 100).is_none());
        assert!(dec.record_event(EV_SYN, SYN_DROPPED, 0).is_none());
        assert!(dec.is_discarding_dropped_batch());
        assert_eq!(dec.dropped_batches, 1);
        assert!(dec.record_event(EV_ABS, ABS_X, -100).is_none());
        assert!(dec.record_event(EV_ABS, ABS_RX, -100).is_none());
        assert!(dec.record_event(EV_SYN, SYN_REPORT, 0).is_none());
        assert!(!dec.is_discarding_dropped_batch());
        // Resync from EVIOCGABS updates paired state without marking dirty.
        dec.resync_axes(Some((40, 10)), Some((0, -20)));
        assert_eq!(dec.left_current(), Some((0.4, 0.1)));
        assert_eq!(dec.right_current(), Some((0.0, -0.2)));
        // A bare SYN_REPORT right after resync must not leak stale dirty flags.
        assert!(dec.record_event(EV_SYN, SYN_REPORT, 0).is_none());

        // Subsequent clean single-axis update pairs with the resynced X value.
        assert!(dec.record_event(EV_ABS, ABS_Y, -30).is_none());
        let u3 = dec.record_event(EV_SYN, SYN_REPORT, 0).unwrap();
        assert_eq!(u3.left, Some((0.4, -0.3)));
        assert!(u3.right.is_none());
    }

    #[test]
    fn axis_bit_helpers_and_status_summary_cover_all_cases() {
        let empty_bits = [0_u8; ABS_BIT_BYTES];
        assert!(!has_left_stick_axes(&empty_bits));
        assert!(!has_right_stick_axes(&empty_bits));
        let mut only_lx = [0_u8; ABS_BIT_BYTES];
        only_lx[0] = 1 << ABS_X;
        assert!(!has_left_stick_axes(&only_lx));
        let mut only_ly = [0_u8; ABS_BIT_BYTES];
        only_ly[0] = 1 << ABS_Y;
        assert!(!has_left_stick_axes(&only_ly));
        let mut only_rx = [0_u8; ABS_BIT_BYTES];
        only_rx[0] = 1 << ABS_RX;
        assert!(!has_right_stick_axes(&only_rx));
        let mut only_ry = [0_u8; ABS_BIT_BYTES];
        only_ry[0] = 1 << ABS_RY;
        assert!(!has_right_stick_axes(&only_ry));

        let mut bits = [0_u8; ABS_BIT_BYTES];
        bits[0] = (1 << ABS_X) | (1 << ABS_Y);
        assert!(has_left_stick_axes(&bits));
        assert!(!has_right_stick_axes(&bits));
        assert!(matches_requested_stick(StickSelection::Left, &bits));
        assert!(!matches_requested_stick(StickSelection::Right, &bits));
        assert!(matches_requested_stick(StickSelection::Both, &bits));

        bits[0] |= (1 << ABS_RX) | (1 << ABS_RY);
        assert!(has_right_stick_axes(&bits));
        assert!(matches_requested_stick(StickSelection::Right, &bits));

        let unavail = StickCalibrationReport::unavailable("right");
        assert_eq!(
            summarize_calibration_status(std::slice::from_ref(&unavail)),
            CalibrationStatus::NoStickAxes
        );

        let no_samp = CircularityTracker::new("left").finalize(RestDriftReport::skipped());
        assert_eq!(
            summarize_calibration_status(&[no_samp.clone(), unavail.clone()]),
            CalibrationStatus::NoSamples
        );

        let mut inc_t = CircularityTracker::new("left");
        inc_t.record_sample(1.0, 0.0);
        let inc = inc_t.finalize(RestDriftReport::skipped());
        assert_eq!(
            summarize_calibration_status(std::slice::from_ref(&inc)),
            CalibrationStatus::InsufficientCoverage
        );

        let mut ok_t = CircularityTracker::new("left");
        feed_full_circle(&mut ok_t, 1.0);
        let ok = ok_t.finalize(RestDriftReport::skipped());
        assert_eq!(
            summarize_calibration_status(&[ok.clone(), unavail]),
            CalibrationStatus::Ok
        );
        assert_eq!(
            summarize_calibration_status(&[ok.clone(), inc]),
            CalibrationStatus::InsufficientCoverage
        );
        assert_eq!(
            summarize_calibration_status(&[ok, no_samp]),
            CalibrationStatus::InsufficientCoverage
        );
    }

    #[test]
    fn poll_evdev_window_discards_stale_tail_drains_and_resyncs_after_syn_dropped() {
        use std::io::Write;
        use std::os::fd::OwnedFd;
        use std::os::unix::net::UnixStream;

        fn enc(type_: u16, code: u16, value: i32) -> Vec<u8> {
            let mut buf = vec![0_u8; INPUT_EVENT_SIZE];
            let t_off = INPUT_EVENT_SIZE - 8;
            buf[t_off..t_off + 2].copy_from_slice(&type_.to_ne_bytes());
            buf[t_off + 2..t_off + 4].copy_from_slice(&code.to_ne_bytes());
            buf[t_off + 4..t_off + 8].copy_from_slice(&value.to_ne_bytes());
            buf
        }

        let r = AxisRange {
            min: -100,
            max: 100,
            flat: 0,
            fuzz: 0,
        };
        let mut decoder = StickEventDecoder::new(Some((r, r, 0, 0)), None);
        let (rx, mut tx) = UnixStream::pair().unwrap();
        rx.set_nonblocking(true).unwrap();
        let mut file = File::from(OwnedFd::from(rx));

        // First read chunk mixes SYN_DROPPED, closing SYN_REPORT, and a stale trailing EV_ABS/SYN_REPORT.
        let mut burst = Vec::new();
        burst.extend_from_slice(&enc(EV_ABS, ABS_X, 100));
        burst.extend_from_slice(&enc(EV_SYN, SYN_DROPPED, 0));
        burst.extend_from_slice(&enc(EV_ABS, ABS_X, 99));
        burst.extend_from_slice(&enc(EV_SYN, SYN_REPORT, 0));
        burst.extend_from_slice(&enc(EV_ABS, ABS_X, -99));
        burst.extend_from_slice(&enc(EV_SYN, SYN_REPORT, 0));
        // Overflow past one `raw_buf` batch (`READ_BATCH_EVENTS`) so stale events remain queued
        // in the socket and `drain_pending_evdev` is genuinely exercised before `resync`.
        for _ in 0..crate::latency::READ_BATCH_EVENTS {
            burst.extend_from_slice(&enc(EV_ABS, ABS_X, -99));
            burst.extend_from_slice(&enc(EV_SYN, SYN_REPORT, 0));
        }
        tx.write_all(&burst).unwrap();

        let mut updates = Vec::new();
        let mut resync_calls = 0usize;
        let tx_cell = std::cell::RefCell::new(Some(tx));
        let err = poll_evdev_window_with_resync(
            &mut file,
            Duration::from_millis(200),
            &mut decoder,
            None,
            |upd, _tick| {
                if let Some(u) = upd {
                    updates.push(u);
                    // Close peer after receiving the clean post-resync batch for deterministic EOF exit.
                    drop(tx_cell.borrow_mut().take());
                }
            },
            |f, dec| {
                resync_calls += 1;
                // Queue must already be drained to WouldBlock before resync snapshots absinfo.
                let mut probe = [0_u8; 8];
                let drain_check = (&*f).read(&mut probe);
                assert!(matches!(drain_check, Err(e) if e.kind() == io::ErrorKind::WouldBlock));
                dec.resync_axes(Some((20, 0)), None);
                // Emit one clean post-resync single-axis update while keeping the peer open.
                if let Some(w) = tx_cell.borrow_mut().as_mut() {
                    let mut post = Vec::new();
                    post.extend_from_slice(&enc(EV_ABS, ABS_Y, 40));
                    post.extend_from_slice(&enc(EV_SYN, SYN_REPORT, 0));
                    w.write_all(&post).unwrap();
                }
                Ok(())
            },
        );
        assert_eq!(resync_calls, 1);
        assert_eq!(decoder.dropped_batches, 1);
        assert_eq!(updates.len(), 1);
        assert_eq!(updates[0].left, Some((0.2, 0.4)));
        assert!(
            err.as_deref()
                .is_some_and(|s| s.contains("EOF") || s.contains("disconnected"))
        );
    }
}
