//! Shared GUI state, smooth 60/120 Hz telemetry interpolation, circularity stats,
//! backup discovery, and typed worker commands/events.

use std::collections::{BTreeMap, VecDeque};
use std::fs;
use std::path::PathBuf;
use std::time::{Duration, Instant};

use supernova_core::calibration::CircularityTracker;
use supernova_core::fleet::FleetRegistry;
use supernova_core::imu::{AccelXMedian3, GyroBiasCalibrator};
use supernova_core::model::{
    DpadLayout, DpadParam, HsvLed, KEY_ID_RANGE, KEY_L4, KEY_R4, KeyMapping, LightColor, LightMode,
    LightParam, LightZone, LiveState, MACRO_KEYS, MacroStep, MotionCurve, MotionMapping, Percent,
    StateReportMode, StickCurve, StickMapping, TriggerParam, VibrateParam, WireHue,
};
use supernova_core::protocol::{
    IN_REPORT_LEN, parse_dpad_param, parse_key_mapping, parse_light_color, parse_light_param,
    parse_macro_step, parse_motion_curve, parse_motion_mapping, parse_stick_curve,
    parse_stick_mapping, parse_trigger_param, parse_vibrate_param,
};
use supernova_core::snapshot::{BackupFile, BlockDiff, FullStatus, from_hex, to_hex};
use supernova_core::transport::DiscoveredDevice;
use supernova_core::update::{UpdateCheckReport, UpdateInstallReport};

use crate::overview::DiagIntervalRing;

pub const TRAIL_CAP: usize = 128;
pub const TRAIL_MAX_AGE: Duration = Duration::from_millis(850);
pub const IMU_HISTORY_CAP: usize = 250;
pub const RAW_LOG_CAP: usize = 8;

/// Top-level configuration tabs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Tab {
    Buttons,
    Sticks,
    Triggers,
    Motion,
    PowerRgb,
    Tester,
    Overview,
}

impl Tab {
    #[cfg(test)]
    pub const ALL: [Tab; 7] = [
        Tab::Buttons,
        Tab::Sticks,
        Tab::Triggers,
        Tab::Motion,
        Tab::PowerRgb,
        Tab::Tester,
        Tab::Overview,
    ];

    #[cfg(test)]
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Tab::Buttons => "1. Buttons",
            Tab::Sticks => "2. Sticks",
            Tab::Triggers => "3. Triggers",
            Tab::Motion => "4. Motion",
            Tab::PowerRgb => "5. Power & RGB",
            Tab::Tester => "6. Tester",
            Tab::Overview => "7. Overview",
        }
    }

    /// Tabs that actively visualize the `0x0A/0x03` 125 Hz stream.
    /// All other tabs automatically disable streaming (`0x0A/0x02 = Off`) to save battery.
    #[must_use]
    pub const fn needs_live_stream(self) -> bool {
        matches!(
            self,
            Tab::Sticks | Tab::Triggers | Tab::Motion | Tab::Tester | Tab::Overview
        )
    }
}

/// Complete editable copy of controller settings parsed from a `BackupFile`.
#[derive(Debug, Clone)]
pub struct EditableConfig {
    pub snapshot: BackupFile,
    pub key_mappings: BTreeMap<u8, KeyMapping>,
    pub stick_mappings: [StickMapping; 2],
    pub stick_curves: [StickCurve; 2],
    pub triggers: [TriggerParam; 2],
    pub vibrate: VibrateParam,
    pub light_param: LightParam,
    pub light_colors: [LightColor; 4], // Home(0), Panel(4), ABXY(5), BAYX(6)
    pub dpad: DpadParam,
    pub motion_curve: MotionCurve,
    pub motion_mapping: MotionMapping,
    pub macros: BTreeMap<u8, Vec<MacroStep>>,
}

pub const UI_ZONES: [LightZone; 4] = LightZone::UI_ZONES;

impl EditableConfig {
    /// Parses an editable configuration from a `BackupFile`.
    pub fn from_backup(backup: &BackupFile) -> Result<Self, String> {
        let get = |key: &str| -> Result<Vec<u8>, String> {
            let hex = backup
                .blocks
                .get(key)
                .ok_or_else(|| format!("missing block '{key}'"))?;
            from_hex(hex).map_err(|e| format!("bad hex in '{key}': {e}"))
        };

        let mut key_mappings = BTreeMap::new();
        for key_id in KEY_ID_RANGE {
            let key_name = format!("key_mapping/00/{key_id:02x}");
            if let Some(hex) = backup.blocks.get(&key_name) {
                let bytes = from_hex(hex).map_err(|e| format!("bad hex in '{key_name}': {e}"))?;
                let parsed =
                    parse_key_mapping(&bytes).map_err(|e| format!("parse '{key_name}': {e}"))?;
                key_mappings.insert(key_id, parsed);
            }
        }

        let stick_mappings = [
            parse_stick_mapping(&get("stick_mapping/00")?).map_err(|e| e.to_string())?,
            parse_stick_mapping(&get("stick_mapping/01")?).map_err(|e| e.to_string())?,
        ];
        let stick_curves = [
            parse_stick_curve(&get("stick_curve/00/00")?).map_err(|e| e.to_string())?,
            parse_stick_curve(&get("stick_curve/01/00")?).map_err(|e| e.to_string())?,
        ];
        let triggers = [
            parse_trigger_param(&get("trigger_param/00")?).map_err(|e| e.to_string())?,
            parse_trigger_param(&get("trigger_param/01")?).map_err(|e| e.to_string())?,
        ];
        let vibrate = parse_vibrate_param(&get("vibrate_param")?).map_err(|e| e.to_string())?;
        let light_param = parse_light_param(&get("light_param")?).map_err(|e| e.to_string())?;
        let light_colors = [
            parse_light_color(&get("light_color/00")?).map_err(|e| e.to_string())?,
            parse_light_color(&get("light_color/04")?).map_err(|e| e.to_string())?,
            parse_light_color(&get("light_color/05")?).map_err(|e| e.to_string())?,
            parse_light_color(&get("light_color/06")?).map_err(|e| e.to_string())?,
        ];
        let dpad = parse_dpad_param(&get("dpad_param")?).map_err(|e| e.to_string())?;
        let motion_curve =
            parse_motion_curve(&get("motion_curve/00")?).map_err(|e| e.to_string())?;
        let motion_mapping =
            parse_motion_mapping(&get("motion_mapping")?).map_err(|e| e.to_string())?;

        let mut macros = BTreeMap::new();
        for key in MACRO_KEYS {
            let mut steps = Vec::new();
            for idx in 0..32u8 {
                let k = format!("macro_step/{key:02x}/{idx:02x}");
                let Some(hex) = backup.blocks.get(&k) else {
                    break;
                };
                let bytes = from_hex(hex).map_err(|e| format!("bad hex in '{k}': {e}"))?;
                let step = parse_macro_step(&bytes).map_err(|e| format!("parse '{k}': {e}"))?;
                if step.is_empty() {
                    break;
                }
                steps.push(step);
            }
            macros.insert(key, steps);
        }

        Ok(Self {
            snapshot: backup.clone(),
            key_mappings,
            stick_mappings,
            stick_curves,
            triggers,
            vibrate,
            light_param,
            light_colors,
            dpad,
            motion_curve,
            motion_mapping,
            macros,
        })
    }

    /// Generates a synthetic default config for `--demo` mode (no hardware required).
    #[must_use]
    pub fn demo_default() -> Self {
        let default_points = supernova_core::model::CurvePoints {
            begin_deadzone: 5,
            begin_anti_deadzone: 0,
            control_points: [(30, 30), (50, 50), (70, 70)],
            end_deadzone: 100,
            end_anti_deadzone: 100,
        };
        let mut key_mappings = BTreeMap::new();
        for id in KEY_ID_RANGE {
            key_mappings.insert(
                id,
                KeyMapping {
                    page: 0,
                    shift_key: 0,
                    trigger: 0,
                    color: [0; 3],
                    source_key: id,
                    toggle: false,
                    turbo_mode: 0,
                    turbo_times: 0,
                    mapping_type: 1,
                    count: 1,
                    codes: [id, 0, 0, 0],
                },
            );
        }
        let mk_stick_curve = |stick: u8| StickCurve {
            stick,
            page: 0,
            key: 0,
            trigger: 0,
            color: [0; 3],
            shape: 1,
            axis_ratio: 50,
            points: default_points,
            curve_type: 0,
            curvature: 50,
        };
        let mk_stick_map = |stick: u8| StickMapping {
            stick,
            angle: 0,
            inner_trigger_range: 10,
            outer_trigger_range: 90,
            invert_x: false,
            invert_y: false,
            mode: 0,
            state: 0,
            mouse_sens_x: 50,
            mouse_sens_y: 50,
            mouse_invert_x: false,
            mouse_invert_y: false,
        };
        let mk_trig = |trigger: u8| TriggerParam {
            trigger,
            hair_mode: 0,
            hair_begin: 10,
            hair_end: 90,
            points: supernova_core::model::CurvePoints {
                end_deadzone: 95,
                ..default_points
            },
            curve_type: 0,
            curvature: 50,
        };
        let led_a = HsvLed {
            h: WireHue(42),
            s: 100,
            v: 90,
        };
        let led_b = HsvLed {
            h: WireHue(130),
            s: 100,
            v: 90,
        };
        let led_x = HsvLed {
            h: WireHue(185),
            s: 100,
            v: 90,
        };
        let led_y = HsvLed {
            h: WireHue(225),
            s: 100,
            v: 90,
        };
        let zero_led = HsvLed {
            h: WireHue(0),
            s: 0,
            v: 0,
        };
        let mut macros = BTreeMap::new();
        macros.insert(KEY_L4, Vec::new());
        macros.insert(KEY_R4, Vec::new());
        Self {
            snapshot: BackupFile {
                format: supernova_core::snapshot::BACKUP_FORMAT.to_owned(),
                device_type: 3,
                pad_mac: None,
                pad_fw: None,
                dongle_mac: None,
                dongle_fw: None,
                alias: None,
                blocks: BTreeMap::new(),
            },
            key_mappings,
            stick_mappings: [mk_stick_map(0), mk_stick_map(1)],
            stick_curves: [mk_stick_curve(0), mk_stick_curve(1)],
            triggers: [mk_trig(0), mk_trig(1)],
            vibrate: VibrateParam {
                left_grip: Percent::new(75).unwrap_or(Percent::ZERO),
                right_grip: Percent::new(50).unwrap_or(Percent::ZERO),
                left_trigger_mode: 0,
                right_trigger_mode: 0,
                left_trigger_level: Percent::new(50).unwrap_or(Percent::ZERO),
                right_trigger_level: Percent::new(50).unwrap_or(Percent::ZERO),
            },
            light_param: LightParam {
                brightness: Percent::new(80).unwrap_or(Percent::ZERO),
                speed: Percent::new(50).unwrap_or(Percent::ZERO),
                mode: LightMode::Breathing,
            },
            light_colors: [
                LightColor {
                    zone: LightZone::Home as u8,
                    leds: [led_a, zero_led, zero_led, zero_led],
                },
                LightColor {
                    zone: LightZone::Panel as u8,
                    leds: [led_b, zero_led, zero_led, zero_led],
                },
                LightColor {
                    zone: LightZone::Abxy as u8,
                    leds: [led_a, led_b, led_x, led_y],
                },
                LightColor {
                    zone: LightZone::Bayx as u8,
                    leds: [led_b, led_a, led_y, led_x],
                },
            ],
            dpad: DpadParam {
                dpad_type: 0,
                mode: 0,
                layout: DpadLayout::AbxyXbox,
                smart_start_stop: true,
                fast_trigger: false,
                macro_switch: 0,
            },
            motion_curve: MotionCurve {
                page: 0,
                key: 0,
                trigger: 0,
                color: [0; 3],
                axis_ratio: 50,
                points: default_points,
                curve_type: 0,
                curvature: 50,
            },
            motion_mapping: MotionMapping {
                angle: 0,
                output_trigger_range: 100,
                mode: 0,
                sensor_type: 0,
                shooting_mode: 0,
                key: 0,
                trigger: 0,
                stick_sens_x: 50,
                stick_sens_y: 50,
                invert_x: false,
                invert_y: false,
            },
            macros,
        }
    }
}

/// Circularity error tracker for one analog stick (beyond outer ring deflection).
#[derive(Debug, Clone, Default)]
pub struct CircularityStats {
    pub min_x: Option<f32>,
    pub max_x: Option<f32>,
    pub min_y: Option<f32>,
    pub max_y: Option<f32>,
    sq_err_sum: f64,
    sample_count: u64,
}

impl CircularityStats {
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// Feeds normalized coordinates `[-1.0, 1.0]`.
    pub fn push(&mut self, nx: f32, ny: f32) {
        self.min_x = Some(self.min_x.map_or(nx, |m| m.min(nx)));
        self.max_x = Some(self.max_x.map_or(nx, |m| m.max(nx)));
        self.min_y = Some(self.min_y.map_or(ny, |m| m.min(ny)));
        self.max_y = Some(self.max_y.map_or(ny, |m| m.max(ny)));
        let r = (nx * nx + ny * ny).sqrt();
        if r >= 0.70 {
            let err = f64::from(r - 1.0);
            self.sq_err_sum += err * err;
            self.sample_count = self.sample_count.saturating_add(1);
        }
    }

    /// Returns RMS radial error percentage relative to unit circle (if samples exist).
    #[must_use]
    pub fn avg_error_pct(&self) -> Option<f32> {
        if self.sample_count == 0 {
            return None;
        }
        let rms = (self.sq_err_sum / (self.sample_count as f64)).sqrt();
        Some((rms * 100.0) as f32)
    }

    #[must_use]
    pub const fn outer_samples(&self) -> u64 {
        self.sample_count
    }
}

/// Shared live telemetry updated by the worker thread at 125 Hz and pulled by UI timer via `seq`.
#[derive(Debug)]
pub struct SharedLiveState {
    pub seq: u64,
    pub stream_active: bool,
    pub latest: Option<LiveState>,
    pub prev: Option<LiveState>,
    /// Latest accelerometer reading with 3-sample median filter applied to `accel_x`
    /// (`report[15]` MSB glitch guard); raw `latest.accel` and `raw_frames` stay untouched.
    pub latest_filtered_accel: Option<[i16; 3]>,
    accel_x_filter: AccelXMedian3,
    pub bias_cal: GyroBiasCalibrator,
    pub last_sample_at: Option<Instant>,
    pub hz_estimate: f32,
    pub total_samples: u64,
    pub ls_trail: VecDeque<(f32, f32)>,
    pub rs_trail: VecDeque<(f32, f32)>,
    ls_trail_times: VecDeque<Instant>,
    rs_trail_times: VecDeque<Instant>,
    pub ls_trail_gen: u64,
    pub rs_trail_gen: u64,
    pub ls_stats: CircularityStats,
    pub rs_stats: CircularityStats,
    pub ls_sector_cal: CircularityTracker,
    pub rs_sector_cal: CircularityTracker,
    pub diag_intervals: DiagIntervalRing,
    pub accel_history: VecDeque<[i16; 3]>,
    pub gyro_history: VecDeque<[i16; 3]>,
    pub raw_frames: VecDeque<String>,
    window_start: Option<Instant>,
    window_count: u32,
}

impl Default for SharedLiveState {
    fn default() -> Self {
        Self {
            seq: 0,
            stream_active: false,
            latest: None,
            prev: None,
            latest_filtered_accel: None,
            accel_x_filter: AccelXMedian3::default(),
            bias_cal: GyroBiasCalibrator::default(),
            last_sample_at: None,
            hz_estimate: 0.0,
            total_samples: 0,
            ls_trail: VecDeque::with_capacity(TRAIL_CAP),
            rs_trail: VecDeque::with_capacity(TRAIL_CAP),
            ls_trail_times: VecDeque::with_capacity(TRAIL_CAP),
            rs_trail_times: VecDeque::with_capacity(TRAIL_CAP),
            ls_trail_gen: 0,
            rs_trail_gen: 0,
            ls_stats: CircularityStats::default(),
            rs_stats: CircularityStats::default(),
            ls_sector_cal: CircularityTracker::new("left"),
            rs_sector_cal: CircularityTracker::new("right"),
            diag_intervals: DiagIntervalRing::new(),
            accel_history: VecDeque::with_capacity(IMU_HISTORY_CAP),
            gyro_history: VecDeque::with_capacity(IMU_HISTORY_CAP),
            raw_frames: VecDeque::with_capacity(RAW_LOG_CAP),
            window_start: None,
            window_count: 0,
        }
    }
}

impl SharedLiveState {
    /// Normalizes a raw `0..=255` stick axis to `[-1.0, 1.0]`.
    #[must_use]
    pub fn norm_axis(raw: u8) -> f32 {
        ((f32::from(raw) - 127.5) / 127.5).clamp(-1.0, 1.0)
    }

    #[must_use]
    const fn is_stick_centered(x: u8, y: u8) -> bool {
        matches!(x, 127..=129) && matches!(y, 127..=129)
    }

    pub fn push_sample(
        &mut self,
        state: LiveState,
        raw: Option<&[u8; IN_REPORT_LEN]>,
        now: Instant,
    ) {
        self.seq = self.seq.wrapping_add(1);
        self.prev = self.latest;
        self.latest = Some(state);
        self.last_sample_at = Some(now);
        self.total_samples = self.total_samples.saturating_add(1);

        let lx = Self::norm_axis(state.ls_x);
        let ly = Self::norm_axis(state.ls_y);
        let rx = Self::norm_axis(state.rs_x);
        let ry = Self::norm_axis(state.rs_y);

        let ls_evicted = if self.ls_trail.len() == TRAIL_CAP {
            self.ls_trail_times.pop_front();
            self.ls_trail.pop_front()
        } else {
            None
        };
        let ls_prev_back = self.ls_trail.back().copied();
        self.ls_trail.push_back((lx, ly));
        self.ls_trail_times.push_back(now);
        if ls_evicted != Some((lx, ly)) || ls_prev_back != Some((lx, ly)) {
            self.ls_trail_gen = self.ls_trail_gen.wrapping_add(1);
        }

        let rs_evicted = if self.rs_trail.len() == TRAIL_CAP {
            self.rs_trail_times.pop_front();
            self.rs_trail.pop_front()
        } else {
            None
        };
        let rs_prev_back = self.rs_trail.back().copied();
        self.rs_trail.push_back((rx, ry));
        self.rs_trail_times.push_back(now);
        if rs_evicted != Some((rx, ry)) || rs_prev_back != Some((rx, ry)) {
            self.rs_trail_gen = self.rs_trail_gen.wrapping_add(1);
        }

        self.ls_stats.push(lx, ly);
        self.rs_stats.push(rx, ry);
        if !Self::is_stick_centered(state.ls_x, state.ls_y) {
            self.ls_sector_cal
                .record_sample(f64::from(lx), f64::from(ly));
        }
        if !Self::is_stick_centered(state.rs_x, state.rs_y) {
            self.rs_sector_cal
                .record_sample(f64::from(rx), f64::from(ry));
        }
        self.diag_intervals.push_timestamp(now);

        let filtered_accel = [
            self.accel_x_filter.filter(state.accel[0]),
            state.accel[1],
            state.accel[2],
        ];
        self.latest_filtered_accel = Some(filtered_accel);
        if self.accel_history.len() == IMU_HISTORY_CAP {
            self.accel_history.pop_front();
        }
        self.accel_history.push_back(filtered_accel);
        if self.gyro_history.len() == IMU_HISTORY_CAP {
            self.gyro_history.pop_front();
        }
        self.gyro_history.push_back(state.gyro);
        let _ = self.bias_cal.push(state.gyro);

        if let Some(bytes) = raw {
            if self.raw_frames.len() == RAW_LOG_CAP {
                self.raw_frames.pop_front();
            }
            self.raw_frames.push_back(to_hex(&bytes[..28]));
        }

        if let Some(active_hz) = self.diag_intervals.active_hz() {
            self.hz_estimate = active_hz;
            self.window_start = Some(now);
            self.window_count = 0;
        } else {
            self.window_count = self.window_count.saturating_add(1);
            let start = *self.window_start.get_or_insert(now);
            let elapsed = now.saturating_duration_since(start);
            if elapsed >= Duration::from_millis(1000) {
                let sample_hz = (self.window_count as f32) / elapsed.as_secs_f32();
                self.hz_estimate = if self.hz_estimate <= 0.0 {
                    sample_hz
                } else {
                    self.hz_estimate * 0.65 + sample_hz * 0.35
                };
                self.window_start = Some(now);
                self.window_count = 0;
            }
        }
    }

    /// Returns `true` when the live stream is active and previously produced active samples,
    /// but firmware `0x0A/0x03` is currently throttled to idle heartbeats (`> 250 ms` since last active `dt <= 50 ms`).
    #[must_use]
    pub fn is_idle_throttled(&self, now: Instant) -> bool {
        self.stream_active
            && self
                .diag_intervals
                .last_active_at()
                .is_some_and(|t| now.saturating_duration_since(t) > Duration::from_millis(250))
    }

    /// Pauses live acquisition for a transient RMW/heartbeat config transaction without
    /// discarding the 256-sample `diag_intervals` ring or `hz_estimate`.
    pub fn pause_stream_for_tx(&mut self) {
        self.seq = self.seq.wrapping_add(1);
        self.stream_active = false;
        self.window_start = None;
        self.window_count = 0;
        self.diag_intervals.clear_last_timestamp();
    }

    /// Resumes live acquisition cleanly, clearing `last_ts` so pause duration never becomes an idle gap.
    pub fn on_stream_resumed(&mut self, now: Instant) {
        if !self.stream_active {
            self.seq = self.seq.wrapping_add(1);
            self.stream_active = true;
            self.diag_intervals.clear_last_timestamp();
            self.window_start = Some(now);
            self.window_count = 0;
        }
    }

    /// Expires trail samples older than `max_age` regardless of hardware polling rate
    /// (prevents stale trails on wireless dongle when `0x0A/0x03` throttles idle reports to ~10 Hz).
    /// Returns `true` if any point was pruned.
    pub fn expire_trails(&mut self, now: Instant, max_age: Duration) -> bool {
        let mut changed = false;
        while let Some(&ts) = self.ls_trail_times.front() {
            if now.saturating_duration_since(ts) > max_age {
                self.ls_trail_times.pop_front();
                self.ls_trail.pop_front();
                self.ls_trail_gen = self.ls_trail_gen.wrapping_add(1);
                changed = true;
            } else {
                break;
            }
        }
        while let Some(&ts) = self.rs_trail_times.front() {
            if now.saturating_duration_since(ts) > max_age {
                self.rs_trail_times.pop_front();
                self.rs_trail.pop_front();
                self.rs_trail_gen = self.rs_trail_gen.wrapping_add(1);
                changed = true;
            } else {
                break;
            }
        }
        changed
    }

    pub fn reset_trails_and_stats(&mut self) {
        self.seq = self.seq.wrapping_add(1);
        self.total_samples = 0;
        self.hz_estimate = 0.0;
        self.window_start = None;
        self.window_count = 0;
        self.ls_trail.clear();
        self.rs_trail.clear();
        self.ls_trail_times.clear();
        self.rs_trail_times.clear();
        self.ls_trail_gen = self.ls_trail_gen.wrapping_add(1);
        self.rs_trail_gen = self.rs_trail_gen.wrapping_add(1);
        self.ls_stats.reset();
        self.rs_stats.reset();
        self.ls_sector_cal = CircularityTracker::new("left");
        self.rs_sector_cal = CircularityTracker::new("right");
        self.diag_intervals.reset();
    }

    pub fn reset_stick_circularity_stats(&mut self) {
        self.seq = self.seq.wrapping_add(1);
        self.ls_stats.reset();
        self.rs_stats.reset();
        self.ls_sector_cal = CircularityTracker::new("left");
        self.rs_sector_cal = CircularityTracker::new("right");
    }

    pub fn reset_session(&mut self) {
        self.stream_active = false;
        self.latest = None;
        self.prev = None;
        self.last_sample_at = None;
        self.raw_frames.clear();
        self.reset_trails_and_stats();
        self.reset_imu_state();
    }

    pub fn reset_imu_state(&mut self) {
        self.seq = self.seq.wrapping_add(1);
        self.accel_x_filter.reset();
        self.latest_filtered_accel = None;
        self.accel_history.clear();
        self.gyro_history.clear();
        self.bias_cal.cancel();
    }

    pub fn mark_stream_off(&mut self) {
        self.seq = self.seq.wrapping_add(1);
        self.stream_active = false;
        self.hz_estimate = 0.0;
        self.window_start = None;
        self.window_count = 0;
        self.diag_intervals.reset();
        self.accel_x_filter.reset();
        self.bias_cal.cancel();
    }
}

/// UI-thread exponential smoothing state for 60/120 Hz rendering of 125 Hz stick/trigger data.
#[derive(Debug, Clone, Copy)]
pub struct SmoothedInput {
    pub ls_x: f32,
    pub ls_y: f32,
    pub rs_x: f32,
    pub rs_y: f32,
    pub lt: f32,
    pub rt: f32,
}

impl Default for SmoothedInput {
    fn default() -> Self {
        Self {
            ls_x: 0.0,
            ls_y: 0.0,
            rs_x: 0.0,
            rs_y: 0.0,
            lt: 0.0,
            rt: 0.0,
        }
    }
}

impl SmoothedInput {
    /// Exponentially smooths toward `target` using frame delta `dt_secs`.
    pub fn step_toward(&mut self, target: LiveState, dt_secs: f32) {
        let clamped_dt = dt_secs.clamp(0.0, 0.1);
        // Smooth time constant ~18 ms keeps 60/120 Hz visually silky with negligible latency.
        let alpha = 1.0 - (-clamped_dt / 0.018).exp();
        let lerp = |cur: f32, tgt: f32| cur + (tgt - cur) * alpha;
        self.ls_x = lerp(self.ls_x, SharedLiveState::norm_axis(target.ls_x));
        self.ls_y = lerp(self.ls_y, SharedLiveState::norm_axis(target.ls_y));
        self.rs_x = lerp(self.rs_x, SharedLiveState::norm_axis(target.rs_x));
        self.rs_y = lerp(self.rs_y, SharedLiveState::norm_axis(target.rs_y));
        self.lt = lerp(self.lt, f32::from(target.lt) / 255.0);
        self.rt = lerp(self.rt, f32::from(target.rt) / 255.0);
    }
}

/// Entry shown in the built-in Backup / Restore panel.
#[derive(Debug, Clone)]
pub struct BackupEntry {
    pub path: PathBuf,
    pub file_name: String,
    pub size_bytes: u64,
}

/// Passive sysfs USB scanner producing actionable disconnect hints without opening any HID fd.
#[cfg(test)]
#[must_use]
pub fn diagnose_disconnect_hint_at(sysfs_root: &std::path::Path, err_text: &str) -> String {
    diagnose_disconnect_hint_with_env_at(
        sysfs_root,
        &supernova_core::usb_env::UsbcEnv::unknown(),
        err_text,
    )
}

/// Passive sysfs USB scanner producing conditional disconnect hints using `UsbcEnv`.
#[must_use]
pub fn diagnose_disconnect_hint_with_env_at(
    sysfs_root: &std::path::Path,
    env: &supernova_core::usb_env::UsbcEnv,
    err_text: &str,
) -> String {
    let presence = supernova_core::ipc::scan_usb_presence_at(sysfs_root);

    let err_lc = err_text.to_ascii_lowercase();
    let is_timeout = err_lc.contains("timeout")
        || err_lc.contains("timed out")
        || err_lc.contains("no reply")
        || err_lc.contains("resource temporarily unavailable");

    if let Some((_, message)) = supernova_core::ipc::format_wrong_mode_hint_with_env(presence, env)
    {
        return message;
    }

    if presence.has_dongle && is_timeout {
        return format!(
            "2.4 GHz dongle ({:04x}:{:04x}) is plugged in, but the wireless link timed out. Wait 2–3 s after unplugging USB-C for the controller to reconnect, then click Reconnect.",
            supernova_core::safety::VENDOR_ID,
            supernova_core::safety::PID_DONGLE
        );
    }

    if presence.has_wired && is_timeout {
        return format!(
            "USB-C controller ({:04x}:{:04x}) detected, but HID reply timed out. Check udev permissions or replug USB-C and click Reconnect.",
            supernova_core::safety::VENDOR_ID,
            supernova_core::safety::PID_WIRED
        );
    }

    String::new()
}

/// Lists `*.json` backup files from `dir` sorted newest-first by name.
#[must_use]
pub fn list_backup_files(dir: &std::path::Path) -> Vec<BackupEntry> {
    let Ok(rd) = fs::read_dir(dir) else {
        return Vec::new();
    };
    let mut entries = Vec::new();
    for item in rd.flatten() {
        let path = item.path();
        if path.extension().and_then(|e| e.to_str()) != Some("json") {
            continue;
        }
        let Ok(meta) = item.metadata() else {
            continue;
        };
        if !meta.is_file() {
            continue;
        }
        let file_name = item.file_name().to_string_lossy().into_owned();
        entries.push(BackupEntry {
            path,
            file_name,
            size_bytes: meta.len(),
        });
    }
    entries.sort_by(|a, b| b.file_name.cmp(&a.file_name));
    entries
}

/// Commands sent from UI thread to the single-owner device worker thread.
#[derive(Debug)]
pub enum WorkerCmd {
    Connect,
    SelectDevice(String),
    SetStreamMode(StateReportMode),
    Reload,
    ApplyKeyMapping(KeyMapping),
    ApplyDpad(DpadParam),
    ApplyMacro {
        key: u8,
        steps: Vec<MacroStep>,
    },
    ClearMacro {
        key: u8,
    },
    ApplyStick {
        mapping: StickMapping,
        curve: StickCurve,
    },
    ApplyTrigger(TriggerParam),
    ApplyMotion {
        mapping: MotionMapping,
        curve: MotionCurve,
    },
    ApplyVibrate(VibrateParam),
    TestPulse {
        left: u8,
        right: u8,
    },
    ApplyLightParam(LightParam),
    ApplyLightColor(LightColor),
    SaveToPad,
    SaveBackup(PathBuf),
    PreviewRestore(PathBuf),
    RestoreBackup(PathBuf),
    SetAllowUnverifiedFw(bool),
    CheckUpdate {
        force: bool,
    },
    InstallUpdate {
        running_version: String,
    },
    HotplugChanged,
    Shutdown,
}

/// Events sent from the worker thread back to the UI thread.
#[derive(Debug)]
pub enum WorkerEvent {
    Connected {
        status: FullStatus,
        config: Box<EditableConfig>,
        demo: bool,
    },
    Disconnected {
        reason: String,
        hint: String,
    },
    FleetChanged {
        devices: Vec<DiscoveredDevice>,
        fleet: Box<FleetRegistry>,
    },
    BatteryUpdated {
        battery_percent: Option<u8>,
        charging: bool,
    },
    ConfigReloaded(Box<EditableConfig>),
    OpOk {
        message: String,
        dirty: bool,
    },
    SavedToPad,
    BackupSaved(PathBuf),
    RestorePreview {
        path: PathBuf,
        diffs: Vec<BlockDiff>,
    },
    Restored {
        message: String,
        config: Box<EditableConfig>,
    },
    UpdateChecked {
        report: Box<UpdateCheckReport>,
        silent: bool,
    },
    UpdateCheckFailed {
        message: String,
    },
    UpdatePhase {
        message: String,
    },
    UpdateInstallFinished(Result<UpdateInstallReport, String>),
    Error {
        message: String,
    },
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tab_stream_policy_enables_only_live_tabs() {
        assert_eq!(Tab::ALL.len(), 7);
        assert_eq!(Tab::Buttons.label(), "1. Buttons");
        assert_eq!(Tab::Overview.label(), "7. Overview");
        assert!(!Tab::Buttons.needs_live_stream());
        assert!(!Tab::PowerRgb.needs_live_stream());
        assert!(Tab::Sticks.needs_live_stream());
        assert!(Tab::Triggers.needs_live_stream());
        assert!(Tab::Motion.needs_live_stream());
        assert!(Tab::Tester.needs_live_stream());
        assert!(Tab::Overview.needs_live_stream());
    }

    #[test]
    fn gui_covers_all_canonical_core_ops() {
        const GUI_OP_MAP: &[&str] = &[
            "status",
            "snapshot",
            "diff",
            "restore_backup",
            "save_config_page",
            "state_report_mode",
            "vibrate",
            "test_vibrate",
            "light_param",
            "light_color",
            "dpad_param",
            "stick_curve",
            "stick_mapping",
            "trigger_param",
            "key_mapping",
            "motion_curve",
            "motion_mapping",
            "macro_step",
        ];
        for &op in supernova_core::ops::ALL_OP_NAMES {
            assert!(
                GUI_OP_MAP.contains(&op),
                "supernova-gui missing mapping for core op '{op}'"
            );
        }
        assert_eq!(GUI_OP_MAP.len(), supernova_core::ops::ALL_OP_NAMES.len());
    }

    #[test]
    fn circularity_stats_measures_unit_circle_error() {
        let mut s = CircularityStats::default();
        s.push(0.0, 0.0); // ignored (< 0.70)
        assert_eq!(s.avg_error_pct(), None);
        s.push(1.0, 0.0);
        s.push(0.0, -1.0);
        assert!(s.avg_error_pct().unwrap_or(99.0) < 0.01);
        s.push(1.10, 0.0);
        let err = s.avg_error_pct().unwrap_or(0.0);
        assert!(err > 5.0 && err < 6.5, "unexpected rms err: {err}");
    }

    #[test]
    fn smoothed_input_converges_toward_target() {
        let mut sm = SmoothedInput::default();
        let target = LiveState {
            ls_x: 255,
            ls_y: 0,
            rs_x: 128,
            rs_y: 128,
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
        for _ in 0..20 {
            sm.step_toward(target, 1.0 / 60.0);
        }
        assert!(sm.ls_x > 0.99);
        assert!(sm.ls_y < -0.99);
        assert!(sm.lt > 0.99);
    }

    #[test]
    fn expire_trails_prunes_old_samples_without_clearing_stats() {
        let mut live = SharedLiveState::default();
        let t0 = Instant::now();
        let sample = LiveState {
            ls_x: 255,
            ls_y: 128,
            rs_x: 128,
            rs_y: 128,
            lt: 0,
            rt: 0,
            btn_b10: 0,
            btn_b11: 0,
            btn_b12: 0,
            btn_b13: 0,
            btn_b14: 0,
            accel: [0; 3],
            gyro: [0; 3],
        };
        live.push_sample(sample, None, t0);
        live.push_sample(sample, None, t0 + Duration::from_millis(700));
        assert_eq!(live.ls_trail.len(), 2);
        assert_eq!(live.ls_stats.outer_samples(), 2);
        assert!(live.expire_trails(t0 + Duration::from_millis(900), TRAIL_MAX_AGE));
        assert_eq!(live.ls_trail.len(), 1);
        assert_eq!(live.ls_stats.outer_samples(), 2); // circularity stats preserved!
        assert!(!live.expire_trails(t0 + Duration::from_millis(900), TRAIL_MAX_AGE));
    }

    #[test]
    fn demo_default_config_is_self_consistent() {
        let cfg = EditableConfig::demo_default();
        assert_eq!(cfg.dpad.layout, DpadLayout::AbxyXbox);
        assert_eq!(cfg.light_colors.len(), 4);
        assert_eq!(cfg.light_colors[0].zone, LightZone::Home as u8);
        assert_eq!(cfg.light_colors[2].zone, LightZone::Abxy as u8);
    }

    #[test]
    fn hz_estimate_tracks_active_hz_and_survives_tx_pause_and_idle_throttle() {
        let mut live = SharedLiveState::default();
        let t0 = Instant::now();
        let sample = LiveState {
            ls_x: 128,
            ls_y: 128,
            rs_x: 128,
            rs_y: 128,
            lt: 0,
            rt: 0,
            btn_b10: 0,
            btn_b11: 0,
            btn_b12: 0,
            btn_b13: 0,
            btn_b14: 0,
            accel: [0; 3],
            gyro: [0; 3],
        };
        live.on_stream_resumed(t0);
        assert!(live.stream_active);
        assert!(!live.is_idle_throttled(t0));

        // 100 active intervals of 8.0 ms (125 Hz).
        let mut cur = t0;
        for i in 0..=100u64 {
            cur = t0 + Duration::from_millis(i * 8);
            live.push_sample(sample, None, cur);
        }
        assert_eq!(live.diag_intervals.active_len(), 100);
        assert!((live.hz_estimate - 125.0).abs() < 0.05);
        assert!(!live.is_idle_throttled(cur + Duration::from_millis(250)));
        assert!(live.is_idle_throttled(cur + Duration::from_millis(251)));

        // Transient RMW TX pause (e.g. Applied LED zone 6, +120 ms) preserves ring & hz_estimate
        // and does NOT create a spurious idle_gap on resume.
        live.pause_stream_for_tx();
        assert!(!live.stream_active);
        assert_eq!(live.diag_intervals.active_len(), 100);
        assert!((live.hz_estimate - 125.0).abs() < 0.05);

        let t_resume = cur + Duration::from_millis(120);
        live.on_stream_resumed(t_resume);
        assert!(live.stream_active);
        // First sample after resume sets baseline timestamp without inflating idle_gaps.
        live.push_sample(sample, None, t_resume + Duration::from_millis(1));
        assert_eq!(live.diag_intervals.idle_gaps(), 0);

        // Pad goes idle: firmware throttles 0x0A/0x03 to 110 ms (~9 Hz) heartbeats.
        // Only real >50 ms idle intervals increment idle_gaps; hz_estimate stays 125.0 Hz!
        let mut t_idle = t_resume + Duration::from_millis(1);
        for _ in 0..10 {
            t_idle += Duration::from_millis(110);
            live.push_sample(sample, None, t_idle);
        }
        assert_eq!(live.diag_intervals.idle_gaps(), 10);
        assert_eq!(live.diag_intervals.active_len(), 100);
        assert!(
            (live.hz_estimate - 125.0).abs() < 0.05,
            "idle throttling must not drop hz_estimate to 9 Hz, got {}",
            live.hz_estimate
        );
        assert!(live.is_idle_throttled(t_idle));

        // Reset clears stats, total_samples, and hz_estimate; mark_stream_off clears stream_active.
        live.reset_trails_and_stats();
        assert_eq!(live.total_samples, 0);
        assert!((live.hz_estimate - 0.0).abs() < 1e-6);
        assert_eq!(live.diag_intervals.active_len(), 0);
        live.mark_stream_off();
        assert!(!live.stream_active);
    }

    #[test]
    fn push_sample_ignores_centered_deadzone_for_sector_cal_and_reset_session_clears_pad_state() {
        let mut live = SharedLiveState::default();
        let t0 = Instant::now();
        let centered = LiveState {
            ls_x: 128,
            ls_y: 128,
            rs_x: 127,
            rs_y: 129,
            lt: 0,
            rt: 0,
            btn_b10: 0,
            btn_b11: 0,
            btn_b12: 0,
            btn_b13: 0,
            btn_b14: 0,
            accel: [10, 20, 30],
            gyro: [1, 2, 3],
        };
        let mut raw = [0_u8; IN_REPORT_LEN];
        raw[0] = 0x0A;
        live.on_stream_resumed(t0);
        live.push_sample(centered, Some(&raw), t0);
        assert_eq!(live.total_samples, 1);
        assert!(!live.ls_sector_cal.has_samples());
        assert!(!live.rs_sector_cal.has_samples());
        assert_eq!(live.raw_frames.len(), 1);

        // Moving one axis outside 127..=129 feeds that stick's CircularityTracker only.
        let moved_ls = LiveState {
            ls_x: 130,
            ..centered
        };
        live.push_sample(moved_ls, Some(&raw), t0 + Duration::from_millis(8));
        assert!(live.ls_sector_cal.has_samples());
        assert!(!live.rs_sector_cal.has_samples());

        // Switching Raw <-> Mapped clears circularity stats while keeping session sample counter.
        let moved_rs = LiveState {
            rs_x: 255,
            ..moved_ls
        };
        live.push_sample(moved_rs, Some(&raw), t0 + Duration::from_millis(16));
        assert_eq!(live.rs_sector_cal.covered_sectors(), 1);
        live.reset_stick_circularity_stats();
        assert!(!live.ls_sector_cal.has_samples());
        assert!(!live.rs_sector_cal.has_samples());
        assert_eq!(live.rs_stats.outer_samples(), 0);
        assert_eq!(live.total_samples, 3);

        // Disconnecting / connecting a new pad resets full session state.
        live.reset_session();
        assert!(!live.stream_active);
        assert!(live.latest.is_none());
        assert!(live.prev.is_none());
        assert_eq!(live.total_samples, 0);
        assert!(live.raw_frames.is_empty());
        assert!(live.ls_trail.is_empty());
        assert!(live.rs_trail.is_empty());
        assert!(live.accel_history.is_empty());
        assert!(live.gyro_history.is_empty());
        assert_eq!(live.diag_intervals.active_len(), 0);
    }

    #[test]
    fn hz_estimate_fallback_uses_1s_ema_when_no_active_intervals() {
        let mut live = SharedLiveState::default();
        let t0 = Instant::now();
        let sample = LiveState {
            ls_x: 128,
            ls_y: 128,
            rs_x: 128,
            rs_y: 128,
            lt: 0,
            rt: 0,
            btn_b10: 0,
            btn_b11: 0,
            btn_b12: 0,
            btn_b13: 0,
            btn_b14: 0,
            accel: [0; 3],
            gyro: [0; 3],
        };
        // Intervals > 50 ms stay out of active ring, exercising the 1s EMA fallback cleanly.
        // Use non-1.0s elapsed (1.08s) so division vs multiplication (/ -> *) is strictly caught.
        for i in 0..=9u64 {
            live.push_sample(sample, None, t0 + Duration::from_millis(i * 120));
        }
        assert_eq!(live.diag_intervals.active_len(), 0);
        assert!((live.hz_estimate - (10.0 / 1.08)).abs() < 0.05);

        let t1 = t0 + Duration::from_millis(1080);
        for i in 1..=6u64 {
            live.push_sample(sample, None, t1 + Duration::from_millis(i * 180));
        }
        let expected_ema = (10.0 / 1.08) * 0.65 + (6.0 / 1.08) * 0.35;
        assert!((live.hz_estimate - expected_ema).abs() < 0.05);
    }

    #[test]
    fn disconnect_hint_detects_ds4_switch_and_dongle_timeout() {
        let base = std::env::temp_dir().join(format!("supernova-usb-diag-{}", std::process::id()));
        let _ = fs::remove_dir_all(&base);
        let d1 = base.join("1-1");
        fs::create_dir_all(&d1).expect("mkdir");
        fs::write(d1.join("idVendor"), "054c\n").expect("vid");
        fs::write(d1.join("idProduct"), "09cc\n").expect("pid");
        // DS4 without quirk points to usbcore.quirks; with quirk points to View (-) + Menu (+).
        let hint_ds4 = diagnose_disconnect_hint_at(&base, "no device");
        assert!(hint_ds4.contains("usbcore.quirks=057e:2009:i"));
        let env_q = supernova_core::usb_env::UsbcEnv {
            quirk_057e_2009_i: Some(true),
            hid_nintendo: supernova_core::usb_env::ModuleState::NotLoaded,
            kernel_release: None,
        };
        let hint_ds4_q = diagnose_disconnect_hint_with_env_at(&base, &env_q, "no device");
        assert!(hint_ds4_q.contains("View (-) + Menu (+)"));

        // Genuine Nintendo Switch Pro (0200) must be ignored.
        fs::write(d1.join("idVendor"), "057e\n").expect("vid");
        fs::write(d1.join("idProduct"), "2009\n").expect("pid");
        fs::write(d1.join("bcdDevice"), "0200\n").expect("bcd");
        assert!(diagnose_disconnect_hint_at(&base, "no device").is_empty());

        // Super Nova boot-probe (0020) triggers Switch Pro boot-probe hint.
        fs::write(d1.join("bcdDevice"), "0020\n").expect("bcd");
        let hint_sw = diagnose_disconnect_hint_at(&base, "no device");
        assert!(hint_sw.contains("Switch Pro boot-probe"));

        // Generic Xbox 360 (045e:028e) triggers M + Home (3 s) hint.
        fs::write(d1.join("idVendor"), "045e\n").expect("vid");
        fs::write(d1.join("idProduct"), "028e\n").expect("pid");
        let hint_x360 = diagnose_disconnect_hint_at(&base, "no device");
        assert!(hint_x360.contains("M + Home (3 s)"));

        fs::write(d1.join("idVendor"), "3537\n").expect("vid");
        fs::write(d1.join("idProduct"), "103e\n").expect("pid");
        let hint_to = diagnose_disconnect_hint_at(&base, "HID reply timeout");
        assert!(hint_to.contains("unplugging USB-C"));
        assert!(diagnose_disconnect_hint_at(&base, "permission denied").is_empty());

        fs::write(d1.join("idProduct"), "100e\n").expect("pid");
        let hint_wired = diagnose_disconnect_hint_at(&base, "HID reply timeout");
        assert!(hint_wired.contains("USB-C controller"));
        assert!(diagnose_disconnect_hint_at(&base, "permission denied").is_empty());
        let _ = fs::remove_dir_all(&base);
    }

    #[test]
    fn push_sample_filters_accel_x_glitch_preserving_raw_latest_and_feeds_bias_cal() {
        use supernova_core::imu::BiasCalState;
        let mut live = SharedLiveState::default();
        let t0 = Instant::now();
        let mk = |ax: i16, gx: i16| LiveState {
            ls_x: 128,
            ls_y: 128,
            rs_x: 128,
            rs_y: 128,
            lt: 0,
            rt: 0,
            btn_b10: 0,
            btn_b11: 0,
            btn_b12: 0,
            btn_b13: 0,
            btn_b14: 0,
            accel: [ax, 100, 3530],
            gyro: [gx, 22, 5],
        };
        live.bias_cal.start(10);
        live.push_sample(mk(-187, -10), None, t0);
        live.push_sample(mk(-186, -10), None, t0 + Duration::from_millis(8));
        // Single-frame MSB glitch on report[15]: filtered history & KPI stay clean, raw latest keeps wire value.
        live.push_sample(mk(32_581, -10), None, t0 + Duration::from_millis(16));
        assert_eq!(live.latest.expect("latest").accel[0], 32_581);
        assert_eq!(live.latest_filtered_accel.expect("filtered")[0], -186);
        assert_eq!(live.accel_history.back().expect("history")[0], -186);
        assert_eq!(
            live.bias_cal.state(),
            BiasCalState::Sampling {
                collected: 3,
                target: 10
            }
        );

        live.reset_imu_state();
        assert!(live.accel_history.is_empty());
        assert!(live.latest_filtered_accel.is_none());
        assert_eq!(live.bias_cal.state(), BiasCalState::Idle);
    }
}
