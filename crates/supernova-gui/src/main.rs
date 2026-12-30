//! Entrypoint for `supernova-gui` — ZERO-GL `Slint 1.19.1` (`renderer-software`) + `tiny-skia`.
//!
//! Architecture invariants:
//! - Single `slint::Timer` at 16 ms (~60 Hz) active ONLY on live telemetry tabs; stopped on static tabs.
//! - Pulls `Arc<Mutex<SharedLiveState>>` snapshots gated by monotonic `u64 seq` (dirty-pull).
//! - Response curve is redrawn exclusively on interaction / selection changes.
//! - `on_close_requested` and `SIGINT`/`SIGTERM` cleanly shut down the worker (`0x0A/0x02 = Off`).

mod overview;
mod pad_stage;
mod render;
mod single_instance;
mod state;
mod ui_helpers;
mod update_ui;
mod worker;

use std::cell::RefCell;
use std::rc::Rc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

thread_local! {
    static EVENT_WAKE_FN: RefCell<Option<Box<dyn Fn()>>> = const { RefCell::new(None) };
}

use slint::{
    CloseRequestResponse, Color, ComponentHandle, Image, Model, ModelRc, Rgba8Pixel,
    SharedPixelBuffer, SharedString, Timer, TimerMode, VecModel,
};
use supernova_core::calibration::RestDriftReport;
use supernova_core::error::CoreError;
use supernova_core::fleet::{
    FleetEntry, FleetRegistry, MAX_FLEET_SLOT, MIN_FLEET_SLOT, evaluate_fw_compat,
    is_fw_string_full_verified, validate_alias, validate_slot,
};
use supernova_core::imu::{
    BiasCalState, DEFAULT_BIAS_SAMPLES, accel_raw_to_g, format_bias_dps, gyro_raw_to_dps,
};
use supernova_core::ipc::{StatusSnapshot, now_epoch_ms, spawn_sibling_detached};
use supernova_core::latency::summarize_intervals_in_place;
use supernova_core::model::{
    ConnectionKind, DpadLayout, DpadMode, DpadType, KEY_L4, KEY_R4, LightMode, LiveState,
    MacroStep, MacroTick, MappingType, Percent, StateReportMode, StickShape, TURBO_MAX_HZ, WireHue,
    button_name, format_mac, turbo_mode_for_times,
};
use supernova_core::ops::{
    default_backup_dir, default_backup_dir_for_mac, install_interrupt_handler,
};
use supernova_core::snapshot::FullStatus;
use supernova_core::transport::DiscoveredDevice;
use supernova_core::update::{
    UpdateCheckReport, UpdatePrefs, default_prefs_path, is_update_disabled_by_env,
    read_update_prefs_at, write_update_prefs_at,
};
use supernova_core::{PID_DONGLE, PID_WIRED, POLLING_HZ};

use crate::overview::{
    CircularityBadgeGrade, INTERVAL_RING_CAP, OVERVIEW_RADAR_SIZE, OverviewLinkGateKey,
    OverviewRenderCache, PinnedOverviewBaseline, UsbOverviewMeta, circularity_badge_grade,
    format_baseline_delta, format_circularity_badge, format_layout_summary,
    format_overview_link_kpis, format_overview_samples_sub, format_raw_stick, format_raw_triggers,
    format_triggers_and_rumble, link_quality_for_slice,
};
use crate::pad_stage::{PadStageFrame, PadStageRenderer};
use crate::render::{
    BLUEPRINT_BG_RGB, IMU_H, IMU_W, ImuPlotRenderer, PAD_DISPLAY_MAX_W, RADAR_MAX_SIZE,
    ResponseCurveRenderer, StickRadarRenderer, apply_curve_preset, downscale_rgba_area_to_rgb8,
    hsv_to_rgb, load_pad_base_override_at, move_control_point, nearest_control_point,
    pad_base_override_path,
};
use crate::state::{
    BackupEntry, EditableConfig, SmoothedInput, TRAIL_MAX_AGE, Tab, UI_ZONES, WorkerCmd,
    WorkerEvent, list_backup_files,
};
use crate::ui_helpers::{
    BUTTON_ANCHORS, QUICK_DOCK_IDS, face_label, format_macro_step, format_mapping_target,
    is_button_pressed, key_overlay_kind, step_gamepad_id, step_mapping_target,
};
use crate::update_ui::{
    APP_VERSION, UpdatePhase, build_preview_update_report, derive_update_ui_view,
    format_version_line, open_release_notes_url, parse_cli_args, resolve_restart_binary_path,
    should_auto_check_on_start, spawn_restart_gui, update_install_block_reason,
};
use crate::worker::WorkerHandle;

mod ui_gen {
    // QUIRK: slint-build emits `.unwrap()` and `todo!()` inside generated component glue.
    #[allow(clippy::unwrap_used, clippy::todo)]
    mod inner {
        slint::include_modules!();
    }
    pub use inner::*;
}
use ui_gen::*;

const UI_TICK_MS: u64 = 16; // ~60 Hz live pull timer
const PAD_RESIZE_DEBOUNCE: Duration = Duration::from_millis(100);
const AUTOSAVE_DEBOUNCE: Duration = Duration::from_millis(500);

fn truncate_hex(hex: &str, max_len: usize) -> String {
    if hex.len() <= max_len {
        hex.to_owned()
    } else {
        format!("{}…", &hex[..max_len])
    }
}

fn compute_overview_radar_phys_size(logical_px: f32, scale_factor: f32) -> u32 {
    let dpr = if scale_factor.is_finite() {
        scale_factor.max(1.0)
    } else {
        1.0
    };
    let lp = if logical_px.is_finite() {
        logical_px.max(0.0)
    } else {
        OVERVIEW_RADAR_SIZE as f32
    };
    (lp * dpr).round().clamp(120.0, RADAR_MAX_SIZE as f32) as u32
}

const PROFILE_COLOR_PRESETS: [[u8; 3]; 5] = [
    [0x38, 0xBD, 0xF8], // 0: Cyan (Slot 1 default)
    [0xF4, 0x72, 0xB6], // 1: Magenta (Slot 2 default)
    [0xA3, 0xE6, 0x35], // 2: Lime (Slot 3 default)
    [0xF5, 0x9E, 0x0B], // 3: Amber
    [0xA8, 0x55, 0xF7], // 4: Violet
];

fn slot_accent_rgb(slot: u8) -> [u8; 3] {
    match slot {
        2 => PROFILE_COLOR_PRESETS[1],
        3 => PROFILE_COLOR_PRESETS[2],
        _ => PROFILE_COLOR_PRESETS[0],
    }
}

fn profile_color_index(rgb: [u8; 3]) -> i32 {
    PROFILE_COLOR_PRESETS
        .iter()
        .position(|p| *p == rgb)
        .and_then(|i| i32::try_from(i).ok())
        .unwrap_or(0)
}

fn color_from_rgb(rgb: [u8; 3], alpha: u8) -> Color {
    Color::from_argb_u8(alpha, rgb[0], rgb[1], rgb[2])
}

fn apply_theme_accent(ui: &AppWindow, rgb: [u8; 3]) {
    let theme = ui.global::<Theme>();
    theme.set_accent(color_from_rgb(rgb, 0xFF));
    theme.set_accent_soft(color_from_rgb(rgb, 0x26));
    theme.set_accent_mid(color_from_rgb(rgb, 0x60));
}

fn assign_gui_slots(preferred_slots: &[Option<u8>]) -> Vec<u8> {
    let mut used = [false; 3];
    let mut out = vec![0_u8; preferred_slots.len()];
    for (i, pref) in preferred_slots.iter().enumerate() {
        if let Some(s) = *pref
            && (MIN_FLEET_SLOT..=MAX_FLEET_SLOT).contains(&s)
        {
            let idx = usize::from(s - MIN_FLEET_SLOT);
            if !used[idx] {
                used[idx] = true;
                out[i] = s;
            }
        }
    }
    for slot in &mut out {
        if *slot == 0 {
            if let Some((idx, flag)) = used.iter_mut().enumerate().find(|(_, taken)| !**taken) {
                *flag = true;
                *slot = u8::try_from(idx + 1).unwrap_or(1);
            } else {
                *slot = 1;
            }
        }
    }
    out
}

fn format_pad_tab_label(slot: u8, alias: Option<&str>) -> String {
    match alias.map(str::trim).filter(|a| !a.is_empty()) {
        Some(name) => format!("Pad {slot} • {name}"),
        None => format!("Pad {slot}"),
    }
}

fn format_switching_status_text(label: &str) -> String {
    let trimmed = label.trim();
    if trimmed.is_empty() {
        "Switching controller…".to_owned()
    } else {
        format!("Switching to {trimmed}…")
    }
}

fn format_fw_warning_for_pad(slot: u8, alias: Option<&str>, raw_warn: &str) -> String {
    if raw_warn.is_empty() {
        return String::new();
    }
    match alias.map(str::trim).filter(|a| !a.is_empty()) {
        Some(name) => format!("Pad {slot} ({name}): {raw_warn}"),
        None => format!("Pad {slot}: {raw_warn}"),
    }
}

fn format_motion_activation_key(trigger: u8, key: u8) -> String {
    if trigger == 0 && key == 0 {
        "None (0x00)".to_owned()
    } else {
        format!("{} (0x{key:02x})", button_name(key).unwrap_or("Key"))
    }
}

fn format_motion_gyro_dps(gyr_dps: [f32; 3]) -> String {
    let norm = |v: f32| if v.abs() < 0.05 { 0.0 } else { v };
    format!(
        "{:+.1}, {:+.1}, {:+.1} °/s",
        norm(gyr_dps[0]),
        norm(gyr_dps[1]),
        norm(gyr_dps[2])
    )
}

fn format_size(bytes: u64) -> String {
    if bytes >= 1024 {
        format!("{:.1} KiB", bytes as f64 / 1024.0)
    } else {
        format!("{bytes} B")
    }
}

fn tab_from_index(idx: i32) -> Tab {
    match idx {
        0 => Tab::Buttons,
        1 => Tab::Sticks,
        2 => Tab::Triggers,
        3 => Tab::Motion,
        4 => Tab::PowerRgb,
        5 => Tab::Tester,
        6 => Tab::Overview,
        _ => Tab::Sticks,
    }
}

fn stream_mode_from_index(idx: i32) -> StateReportMode {
    match idx {
        0 => StateReportMode::Off,
        2 => StateReportMode::Mapped,
        _ => StateReportMode::Raw,
    }
}

fn stream_mode_index(mode: StateReportMode) -> i32 {
    match mode {
        StateReportMode::Off => 0,
        StateReportMode::Raw => 1,
        StateReportMode::Mapped => 2,
    }
}

fn image_from_premul(data: &[u8], width: u32, height: u32) -> Image {
    let buf = SharedPixelBuffer::<Rgba8Pixel>::clone_from_slice(data, width, height);
    Image::from_rgba8_premultiplied(buf)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct RadarFrameKey {
    stick: usize,
    radar_size: u32,
    raw_x: u8,
    raw_y: u8,
    dz_begin: u8,
    dz_end: u8,
    shape: u8,
    nx_milli: i16,
    ny_milli: i16,
    trail_len: usize,
    trail_gen: u64,
    outer_samples: u64,
}

#[must_use]
fn should_run_live_stream(
    connected: bool,
    stream_mode: StateReportMode,
    active_tab: Tab,
    btn_live_preview: bool,
) -> bool {
    connected
        && stream_mode != StateReportMode::Off
        && (active_tab.needs_live_stream() || (active_tab == Tab::Buttons && btn_live_preview))
}

#[must_use]
fn should_reset_circularity_for_mode(
    prev_active: Option<StateReportMode>,
    next: StateReportMode,
) -> bool {
    next != StateReportMode::Off && prev_active.is_some_and(|prev| prev != next)
}

fn reset_live_ui_fields(ui: &AppWindow) {
    ui.set_total_samples_text(SharedString::from("0"));
    ui.set_raw_frames(ModelRc::new(VecModel::from(Vec::<SharedString>::new())));
    ui.set_pressed_buttons_text(SharedString::from("None"));
    ui.set_sticks_summary_text(SharedString::from("LS(128,128)  RS(128,128)"));
    ui.set_triggers_summary_text(SharedString::from("LT: 0   RT: 0"));
    ui.set_accel_text(SharedString::from("0, 0, 0"));
    ui.set_gyro_text(SharedString::from("0, 0, 0"));
    ui.set_lt_raw(0);
    ui.set_rt_raw(0);
    ui.set_lt_norm(0.0);
    ui.set_rt_norm(0.0);
    ui.set_stick_pos_text(SharedString::from("X: 128  Y: 128"));
    ui.set_stick_dz_kpi_sub(SharedString::from("0 / 128 pts"));
    ui.set_stick_circ_text(SharedString::from("—"));
    ui.set_stick_circ_sub(SharedString::from("Rotate outer rim"));
    ui.set_stick_circ_color(Color::from_rgb_u8(0x8B, 0x94, 0x9E));
    ui.set_motion_accel_g_text(SharedString::from("0.00, 0.00, 0.00 g"));
    ui.set_motion_gyro_dps_text(SharedString::from("0.0, 0.0, 0.0 °/s"));
    ui.set_overview_delay_value(SharedString::from("—"));
    ui.set_overview_delay_sub(SharedString::from("Waiting for samples"));
    ui.set_overview_jitter_value(SharedString::from("—"));
    ui.set_overview_jitter_sub(SharedString::from(format!(
        "ring 0/{INTERVAL_RING_CAP} • miss 0 • burst 0"
    )));
    ui.set_overview_samples_sub(SharedString::from("0x0A/0x03 • off • gaps 0"));
    ui.set_overview_link_quality_text(SharedString::from("LINK: WAITING"));
    ui.set_overview_link_quality_grade(0);
    ui.set_overview_ls_pos_text(SharedString::from("X: 128  Y: 128"));
    ui.set_overview_rs_pos_text(SharedString::from("X: 128  Y: 128"));
    ui.set_overview_ls_circ_text(SharedString::from("No samples"));
    ui.set_overview_rs_circ_text(SharedString::from("No samples"));
    ui.set_overview_ls_circ_grade(CircularityBadgeGrade::Muted.as_i32());
    ui.set_overview_rs_circ_grade(CircularityBadgeGrade::Muted.as_i32());
    ui.set_overview_raw_ls_text(SharedString::from("LS raw (128, 128)  norm (+0.00, +0.00)"));
    ui.set_overview_raw_rs_text(SharedString::from("RS raw (128, 128)  norm (+0.00, +0.00)"));
    ui.set_overview_raw_trig_text(SharedString::from("LT   0/255 (  0%)   RT   0/255 (  0%)"));
}

struct UiController {
    worker: WorkerHandle,
    status_snapshot: Arc<Mutex<StatusSnapshot>>,
    interrupt: &'static AtomicBool,
    demo: bool,
    connected: bool,
    status: Option<FullStatus>,
    config: Option<EditableConfig>,
    active_tab: Tab,
    btn_live_preview: bool,
    btn_selected_id: u8,
    macro_slot_key: u8,
    macro_new_btn_id: u8,
    macro_new_start_ms: u32,
    macro_new_dur_ms: u32,
    rgb_zone_idx: usize,
    rgb_led_idx: usize,
    stream_mode: StateReportMode,
    last_active_stream_mode: Option<StateReportMode>,
    unsaved_changes: bool,
    auto_save: bool,
    pending_autosave_at: Option<Instant>,
    stick_selected: usize,
    trig_selected: usize,
    active_stick_drag_pt: Option<usize>,
    active_trig_drag_pt: Option<usize>,
    active_motion_drag_pt: Option<usize>,
    last_seq: u64,
    last_hz_rounded: i32,
    last_poll_hz_pill: Option<i32>,
    last_idle_throttled: Option<bool>,
    last_radar_key: Option<RadarFrameKey>,
    last_kpi_pos: Option<(u8, u8)>,
    last_kpi_trail: Option<usize>,
    last_kpi_circ: Option<(Option<u16>, u64)>,
    last_tick_at: Instant,
    smoothed: SmoothedInput,
    radar: Option<StickRadarRenderer>,
    overview_left_radar: Option<StickRadarRenderer>,
    overview_right_radar: Option<StickRadarRenderer>,
    overview_radar_logical_px: f32,
    overview_radar_phys_size: u32,
    last_overview_left_key: Option<RadarFrameKey>,
    last_overview_right_key: Option<RadarFrameKey>,
    overview_cache: OverviewRenderCache,
    overview_usb: Option<UsbOverviewMeta>,
    overview_pinned_baseline: Option<PinnedOverviewBaseline>,
    imu_renderer: Option<ImuPlotRenderer>,
    stick_curve_renderer: Option<ResponseCurveRenderer>,
    trig_curve_renderer: Option<ResponseCurveRenderer>,
    motion_curve_renderer: Option<ResponseCurveRenderer>,
    pad_builtin_img: Option<Image>,
    pad_stage: Option<PadStageRenderer>,
    pad_cached_size: Option<(u32, u32)>,
    pad_pending_size: Option<(u32, u32)>,
    pad_override_note: String,
    pad_resize_timer: Timer,
    btn_overlays_model: Rc<VecModel<ButtonOverlayState>>,
    btn_dock_model: Rc<VecModel<QuickDockItem>>,
    backup_entries: Vec<BackupEntry>,
    backup_selected_path: Option<std::path::PathBuf>,
    fleet_device_paths: Vec<String>,
    fleet_devices: Vec<DiscoveredDevice>,
    active_gyro_bias: Option<[i32; 3]>,
    fw_write_unlocked: bool,
    preview_update: bool,
    update_report: Option<UpdateCheckReport>,
    update_dismissed_version: Option<String>,
    update_phase: UpdatePhase,
    update_phase_msg: String,
    update_auto_check: bool,
    update_timer: Timer,
    restart_target: Option<std::path::PathBuf>,
    live_timer: Timer,
}

impl UiController {
    fn wants_live_stream(&self) -> bool {
        should_run_live_stream(
            self.connected,
            self.stream_mode,
            self.active_tab,
            self.btn_live_preview,
        )
    }

    fn clear_overview_caches(&mut self) {
        self.last_overview_left_key = None;
        self.last_overview_right_key = None;
        self.overview_cache.clear();
    }

    fn clear_render_caches(&mut self) {
        self.last_seq = u64::MAX;
        self.last_hz_rounded = -1;
        self.last_poll_hz_pill = None;
        self.last_idle_throttled = None;
        self.last_radar_key = None;
        self.last_kpi_pos = None;
        self.last_kpi_trail = None;
        self.last_kpi_circ = None;
        self.clear_overview_caches();
        self.overview_usb = None;
    }

    fn clear_live_readouts_in_ui(&mut self, ui: &AppWindow) {
        reset_live_ui_fields(ui);
        self.update_buttons_live_state(ui, None);
        // Preserve overview_pinned_baseline across controller switches for A/B USB-C <-> Dongle comparison.
        self.push_overview_pin_state_to_ui(ui, None);
    }

    fn sync_stream_lease(&mut self, ui: Option<&AppWindow>) {
        let effective = if self.wants_live_stream() {
            self.stream_mode
        } else {
            StateReportMode::Off
        };
        self.worker.send(WorkerCmd::SetStreamMode(effective));
        if let Some(app) = ui {
            let active = !matches!(effective, StateReportMode::Off);
            app.set_stream_effective_active(active);
            app.set_stream_effective_text(SharedString::from(match effective {
                StateReportMode::Off => {
                    if self.connected {
                        "Stream: Off (idle)"
                    } else {
                        "Stream: Off"
                    }
                }
                StateReportMode::Raw => "Stream: Raw",
                StateReportMode::Mapped => "Stream: Mapped",
            }));
            if !active {
                self.last_poll_hz_pill = None;
                self.last_idle_throttled = None;
                app.set_live_hz_text(SharedString::from("0 Hz"));
                app.set_poll_hz_pill(SharedString::from(format!("{POLLING_HZ} Hz")));
            }
        }
    }

    fn sync_live_timer(ctrl_rc: &Rc<RefCell<Self>>, weak: &slint::Weak<AppWindow>) {
        let should_run = ctrl_rc.borrow().wants_live_stream();
        if should_run {
            let c = Rc::clone(ctrl_rc);
            let w = weak.clone();
            ctrl_rc.borrow().live_timer.start(
                TimerMode::Repeated,
                Duration::from_millis(UI_TICK_MS),
                move || {
                    let mut ctrl = c.borrow_mut();
                    if let Some(ui) = w.upgrade() {
                        ctrl.on_live_tick(&ui);
                    }
                },
            );
        } else {
            ctrl_rc.borrow().live_timer.stop();
        }
    }

    fn sync_dirty_ram_snapshot(&self) {
        let mut snap = self
            .status_snapshot
            .lock()
            .unwrap_or_else(|e| e.into_inner());
        snap.dirty_ram = self.unsaved_changes;
        snap.updated_at_epoch_ms = now_epoch_ms();
    }

    fn drain_events(&mut self, ui: &AppWindow) -> bool {
        let mut lease_changed = false;
        let events = self.worker.poll_events();
        for evt in events {
            match evt {
                WorkerEvent::Connected {
                    status,
                    config,
                    demo,
                } => {
                    self.connected = true;
                    self.demo = demo;
                    self.status = Some(status);
                    self.config = Some(*config);
                    self.unsaved_changes = false;
                    self.pending_autosave_at = None;
                    self.fw_write_unlocked = false;
                    self.active_gyro_bias = None;
                    self.smoothed = SmoothedInput::default();
                    self.last_active_stream_mode =
                        (self.stream_mode != StateReportMode::Off).then_some(self.stream_mode);
                    if let Ok(mut live) = self.worker.live_arc().lock() {
                        live.reset_session();
                    }
                    ui.set_motion_bias_busy(false);
                    self.push_motion_bias_to_ui(ui);
                    self.clear_render_caches();
                    self.clear_live_readouts_in_ui(ui);
                    ui.set_fw_write_unlocked(false);
                    ui.set_disconnect_reason(SharedString::default());
                    ui.set_disconnect_hint(SharedString::default());
                    ui.set_last_op_error(false);
                    ui.set_last_op_text(SharedString::from(if demo {
                        "Demo mode active (synthetic 125 Hz)"
                    } else {
                        "Connected • Snapshot loaded OK"
                    }));
                    self.push_status_to_ui(ui);
                    self.push_all_configs_to_ui(ui);
                    self.sync_stream_lease(Some(ui));
                    lease_changed = true;
                }
                WorkerEvent::Disconnected { reason, hint } => {
                    self.connected = false;
                    self.status = None;
                    self.pending_autosave_at = None;
                    self.fw_write_unlocked = false;
                    self.active_gyro_bias = None;
                    self.smoothed = SmoothedInput::default();
                    self.last_active_stream_mode =
                        (self.stream_mode != StateReportMode::Off).then_some(self.stream_mode);
                    if let Ok(mut live) = self.worker.live_arc().lock() {
                        live.reset_session();
                    }
                    ui.set_motion_bias_busy(false);
                    self.push_motion_bias_to_ui(ui);
                    self.clear_render_caches();
                    self.clear_live_readouts_in_ui(ui);
                    ui.set_connected(false);
                    ui.set_fw_unverified(false);
                    ui.set_fw_write_unlocked(false);
                    ui.set_rename_modal_open(false);
                    ui.set_pad_tabs(ModelRc::new(VecModel::from(Vec::<PadTabItem>::new())));
                    ui.set_fw_warning_text(SharedString::from(""));
                    apply_theme_accent(ui, slot_accent_rgb(1));
                    ui.set_transport_pill(SharedString::from("Disconnected"));
                    ui.set_disconnect_reason(SharedString::from(reason.clone()));
                    ui.set_disconnect_hint(SharedString::from(hint));
                    ui.set_last_op_error(true);
                    ui.set_last_op_text(SharedString::from(reason));
                    self.sync_stream_lease(Some(ui));
                    lease_changed = true;
                }
                WorkerEvent::FleetChanged { devices, fleet } => {
                    let active_mac = self.status.as_ref().map(|s| s.device_info.mac);
                    self.refresh_fleet_switcher_with_devices(ui, &fleet, active_mac, &devices);
                    self.fleet_devices = devices;
                }
                WorkerEvent::BatteryUpdated {
                    battery_percent,
                    charging,
                } => {
                    if let Some(ref mut st) = self.status {
                        st.device_info.battery_percent = battery_percent;
                        st.device_info.charging = charging;
                    }
                    if charging {
                        ui.set_battery_charging(true);
                        ui.set_battery_pill(SharedString::from("Charging"));
                    } else if let Some(pct) = battery_percent {
                        ui.set_battery_charging(false);
                        ui.set_battery_pill(SharedString::from(format!("{pct}%")));
                    } else {
                        ui.set_battery_charging(false);
                        ui.set_battery_pill(SharedString::from("Batt —"));
                    }
                }
                WorkerEvent::ConfigReloaded(cfg) => {
                    self.config = Some(*cfg);
                    self.unsaved_changes = false;
                    self.pending_autosave_at = None;
                    ui.set_unsaved_changes(false);
                    ui.set_last_op_error(false);
                    ui.set_last_op_text(SharedString::from("Reloaded snapshot from controller"));
                    self.push_all_configs_to_ui(ui);
                }
                WorkerEvent::OpOk { message, dirty } => {
                    if dirty {
                        self.unsaved_changes = true;
                        self.sync_dirty_ram_snapshot();
                        ui.set_unsaved_changes(true);
                        if self.auto_save {
                            self.pending_autosave_at = Some(Instant::now() + AUTOSAVE_DEBOUNCE);
                        }
                    }
                    ui.set_last_op_error(false);
                    ui.set_last_op_text(SharedString::from(message));
                }
                WorkerEvent::SavedToPad => {
                    self.unsaved_changes = false;
                    self.sync_dirty_ram_snapshot();
                    self.pending_autosave_at = None;
                    ui.set_unsaved_changes(false);
                    ui.set_last_op_error(false);
                    ui.set_last_op_text(SharedString::from("Saved to Flash (0x08/03 OK)"));
                }
                WorkerEvent::BackupSaved(path) => {
                    ui.set_last_op_error(false);
                    ui.set_last_op_text(SharedString::from(format!(
                        "Backup saved: {}",
                        path.display()
                    )));
                    self.refresh_backup_list(ui);
                }
                WorkerEvent::RestorePreview { path, diffs } => {
                    self.backup_selected_path = Some(path.clone());
                    let name = path.file_name().map_or_else(
                        || path.display().to_string(),
                        |n| n.to_string_lossy().into_owned(),
                    );
                    let rows: Vec<BackupDiffRow> = diffs
                        .iter()
                        .map(|d| BackupDiffRow {
                            block: SharedString::from(d.key.clone()),
                            before: SharedString::from(truncate_hex(
                                d.before.as_deref().unwrap_or("<missing>"),
                                52,
                            )),
                            after: SharedString::from(truncate_hex(
                                d.after.as_deref().unwrap_or("<removed>"),
                                52,
                            )),
                        })
                        .collect();
                    ui.set_backup_preview_title(SharedString::from(format!(
                        "{name} ({} changed)",
                        rows.len()
                    )));
                    ui.set_backup_diff_rows(ModelRc::new(VecModel::from(rows)));
                    ui.set_backup_preview_ready(true);
                    ui.set_last_op_error(false);
                    ui.set_last_op_text(SharedString::from(format!(
                        "Preview {name}: {} diff block(s)",
                        diffs.len()
                    )));
                }
                WorkerEvent::Restored { message, config } => {
                    self.config = Some(*config);
                    self.unsaved_changes = false;
                    ui.set_unsaved_changes(false);
                    ui.set_backup_preview_ready(false);
                    ui.set_backup_confirm_restore(false);
                    ui.set_backup_modal_open(false);
                    ui.set_last_op_error(false);
                    ui.set_last_op_text(SharedString::from(message));
                    self.push_all_configs_to_ui(ui);
                }
                WorkerEvent::UpdateChecked { report, silent } => {
                    self.update_auto_check = report.auto_check_enabled;
                    self.update_report = Some(*report);
                    self.update_phase = UpdatePhase::Idle;
                    if silent {
                        // Quiet degradation offline/rate-limit: never spam the bottom status bar.
                        self.update_phase_msg.clear();
                    } else {
                        self.update_phase_msg = self
                            .update_report
                            .as_ref()
                            .and_then(|r| r.status_note.clone())
                            .unwrap_or_default();
                    }
                    self.push_update_ui(ui);
                }
                WorkerEvent::UpdateCheckFailed { message } => {
                    self.update_phase = UpdatePhase::Failed;
                    self.update_phase_msg = message;
                    self.push_update_ui(ui);
                }
                WorkerEvent::UpdatePhase { message } => {
                    self.update_phase = UpdatePhase::Installing;
                    self.update_phase_msg = message;
                    self.push_update_ui(ui);
                }
                WorkerEvent::UpdateInstallFinished(res) => match res {
                    Ok(report) if report.installed => {
                        self.update_phase = UpdatePhase::Restarting;
                        self.update_phase_msg =
                            format!("Updated to v{} — restarting GUI…", report.target_version);
                        let cur_exe = std::env::current_exe().ok();
                        let target = resolve_restart_binary_path(
                            report.install_dir.as_deref().map(std::path::Path::new),
                            cur_exe.as_deref(),
                        );
                        self.push_update_ui(ui);
                        if let Some(bin) = target {
                            self.restart_target = Some(bin);
                            self.live_timer.stop();
                            self.update_timer.stop();
                            let _ = slint::quit_event_loop();
                        } else {
                            self.update_phase = UpdatePhase::Succeeded;
                            self.update_phase_msg = format!(
                                "Updated to v{} — please restart supernova-gui manually.",
                                report.target_version
                            );
                            self.push_update_ui(ui);
                        }
                    }
                    Ok(report) => {
                        self.update_phase = UpdatePhase::Succeeded;
                        self.update_phase_msg = report.message;
                        self.push_update_ui(ui);
                    }
                    Err(err) => {
                        self.update_phase = UpdatePhase::Failed;
                        self.update_phase_msg = err;
                        self.push_update_ui(ui);
                    }
                },
                WorkerEvent::Error { message } => {
                    ui.set_last_op_error(true);
                    ui.set_last_op_text(SharedString::from(message));
                }
            }
        }
        lease_changed
    }

    fn push_update_ui(&self, ui: &AppWindow) {
        let view = derive_update_ui_view(
            APP_VERSION,
            self.update_report.as_ref(),
            self.update_dismissed_version.as_deref(),
            self.preview_update,
            self.update_phase,
            &self.update_phase_msg,
        );
        ui.set_app_version_pill_text(SharedString::from(view.pill_text));
        ui.set_update_pill_available(view.pill_update_available);
        ui.set_update_banner_visible(view.banner_visible);
        ui.set_update_banner_text(SharedString::from(view.banner_text));
        ui.set_update_preview_mode(self.preview_update);
        ui.set_update_busy(self.update_phase.is_busy());
        ui.set_update_current_version(SharedString::from(view.current_label));
        ui.set_update_latest_version(SharedString::from(view.latest_label));
        ui.set_update_origin_label(SharedString::from(view.origin_label));
        ui.set_update_auto_check(self.update_auto_check);
        ui.set_update_status_text(SharedString::from(view.status_text));
        ui.set_update_status_error(view.status_is_error);
        ui.set_update_install_allowed(view.install_allowed);
        ui.set_update_install_btn_text(SharedString::from(view.install_btn_text));
        ui.set_update_release_url_allowed(view.release_url_allowed);
        let paths: Vec<SharedString> = view
            .preserved_paths
            .into_iter()
            .map(SharedString::from)
            .collect();
        ui.set_update_preserved_paths(ModelRc::new(VecModel::from(paths)));
    }

    fn push_status_to_ui(&mut self, ui: &AppWindow) {
        ui.set_connected(self.connected);
        ui.set_demo_mode(self.demo);
        ui.set_poll_hz_pill(SharedString::from(format!("{POLLING_HZ} Hz")));
        ui.set_stream_mode(stream_mode_index(self.stream_mode));
        ui.set_unsaved_changes(self.unsaved_changes);

        let Some(st) = &self.status else {
            return;
        };

        let transport_txt = match st.connection {
            ConnectionKind::Dongle24Ghz => format!("Dongle {:04x}", PID_DONGLE),
            ConnectionKind::WiredUsbC => format!("USB-C {:04x}", PID_WIRED),
        };
        ui.set_transport_pill(SharedString::from(transport_txt));
        ui.set_pad_fw_pill(SharedString::from(format!(
            "FW {}",
            st.device_info.firmware_string()
        )));

        if let Some(dv) = &st.dongle_version {
            ui.set_dongle_present(true);
            ui.set_dongle_fw_pill(SharedString::from(format!(
                "Dongle FW {}",
                dv.firmware_hex()
            )));
        } else {
            ui.set_dongle_present(false);
            ui.set_dongle_fw_pill(SharedString::from(
                if st.connection == ConnectionKind::WiredUsbC {
                    "Dongle: N/A (USB)"
                } else {
                    "Dongle FW: —"
                },
            ));
        }

        if st.device_info.charging {
            ui.set_battery_charging(true);
            ui.set_battery_pill(SharedString::from("Charging"));
        } else if let Some(pct) = st.device_info.battery_percent {
            ui.set_battery_charging(false);
            ui.set_battery_pill(SharedString::from(format!("{pct}%")));
        } else {
            ui.set_battery_charging(false);
            ui.set_battery_pill(SharedString::from("Batt —"));
        }

        ui.set_pad_mac_text(SharedString::from(format_mac(&st.device_info.mac)));
        let fleet = FleetRegistry::load_default().unwrap_or_default();
        let active_entry = fleet.find_by_controller_mac(st.device_info.mac);
        let alias = active_entry.map(|e| e.alias.clone()).unwrap_or_default();
        self.active_gyro_bias = active_entry.and_then(|e| e.gyro_bias_mlsb);
        self.push_motion_bias_to_ui(ui);
        ui.set_active_alias_text(SharedString::from(alias.clone()));
        let fw_str = st.device_info.firmware_string();
        let fw_compat = evaluate_fw_compat(&st.device_info);
        let raw_fw_warn = fw_compat.warning_message(&fw_str).unwrap_or_default();
        ui.set_fw_unverified(fw_compat.is_unverified());
        ui.set_fw_write_unlocked(self.fw_write_unlocked);
        if let Some(dmac) = &st.dongle_mac {
            ui.set_dongle_mac_text(SharedString::from(format_mac(dmac)));
        } else {
            ui.set_dongle_mac_text(SharedString::from("N/A (USB wired)"));
        }
        ui.set_stick_cal_text(SharedString::from(format!(
            "0x{:02x}",
            st.stick_trigger_cal_status
        )));
        ui.set_gyro_cal_text(SharedString::from(format!("0x{:02x}", st.gyro_cal_status)));
        let active_mac = st.device_info.mac;
        let devs = std::mem::take(&mut self.fleet_devices);
        let active_slot =
            self.refresh_fleet_switcher_with_devices(ui, &fleet, Some(active_mac), &devs);
        self.fleet_devices = devs;
        let alias_opt = (!alias.is_empty()).then_some(alias.as_str());
        ui.set_fw_warning_text(SharedString::from(format_fw_warning_for_pad(
            active_slot,
            alias_opt,
            &raw_fw_warn,
        )));
    }

    fn push_all_configs_to_ui(&mut self, ui: &AppWindow) {
        self.push_stick_config_to_ui(ui);
        self.push_trig_config_to_ui(ui);
        if self.active_tab == Tab::Buttons {
            self.push_buttons_config_to_ui(ui, None);
        } else if self.active_tab == Tab::Motion {
            self.push_motion_config_to_ui(ui);
        } else if self.active_tab == Tab::PowerRgb {
            self.push_power_rgb_config_to_ui(ui);
        } else if self.active_tab == Tab::Overview {
            self.push_overview_static_to_ui(ui);
        }
    }

    fn rebuild_pad_base_image(&mut self, ui: &AppWindow, target_w: u32, target_h: u32) {
        let clamped_w = target_w.clamp(240, PAD_DISPLAY_MAX_W);
        let clamped_h = target_h.clamp(150, (PAD_DISPLAY_MAX_W * 16) / 25);
        if self.pad_cached_size == Some((clamped_w, clamped_h)) {
            return;
        }

        // Load override first (validated: non-symlink, <= 4 MiB, PNG IHDR <= 4096x4096),
        // then drop the full-res source RGBA buffer immediately after 2-stage area downscaling.
        let mut src: Option<(Vec<u8>, u32, u32)> = None;
        if let Some(override_path) = pad_base_override_path() {
            match load_pad_base_override_at(&override_path) {
                Ok(Some(loaded)) => {
                    self.pad_override_note =
                        "Using custom $XDG_CONFIG_HOME/supernova-ctl/pad_base.png".to_owned();
                    src = Some(loaded);
                }
                Ok(None) => {
                    self.pad_override_note.clear();
                }
                Err(err) => {
                    self.pad_override_note =
                        format!("Override rejected ({err}); using built-in template");
                }
            }
        }
        if src.is_none()
            && let Some(builtin) = &self.pad_builtin_img
            && let Some(buf) = builtin.to_rgba8()
        {
            src = Some((buf.as_bytes().to_vec(), buf.width(), buf.height()));
        }

        ui.set_pad_override_note(SharedString::from(self.pad_override_note.clone()));
        if let Some((rgba, sw, sh)) = src {
            let scaled =
                downscale_rgba_area_to_rgb8(&rgba, sw, sh, clamped_w, clamped_h, BLUEPRINT_BG_RGB);
            drop(rgba); // free ~10 MiB immediately after area downscale
            self.pad_stage = PadStageRenderer::new_from_rgb8(&scaled);
            self.pad_cached_size = Some((clamped_w, clamped_h));
            self.render_pad_stage_to_ui(ui, None);
        }
    }

    fn render_pad_stage_to_ui(&mut self, ui: &AppWindow, live: Option<&LiveState>) {
        let Some(cfg) = &self.config else {
            return;
        };
        let frame = PadStageFrame {
            selected_id: self.btn_selected_id,
            ls_x: if live.is_some() {
                self.smoothed.ls_x
            } else {
                0.0
            },
            ls_y: if live.is_some() {
                self.smoothed.ls_y
            } else {
                0.0
            },
            rs_x: if live.is_some() {
                self.smoothed.rs_x
            } else {
                0.0
            },
            rs_y: if live.is_some() {
                self.smoothed.rs_y
            } else {
                0.0
            },
            lt_norm: live.map_or(0.0, |s| f32::from(s.lt) / 255.0),
            rt_norm: live.map_or(0.0, |s| f32::from(s.rt) / 255.0),
        };
        if let Some(stage) = self.pad_stage.as_mut() {
            let img = stage.render_frame_image(frame, live, &cfg.key_mappings, &cfg.macros);
            ui.set_pad_base_image(img);
        }
    }

    fn push_buttons_config_to_ui(&mut self, ui: &AppWindow, live: Option<&LiveState>) {
        let Some(cfg) = &self.config else {
            return;
        };
        let layout = cfg.dpad.layout;
        let overlays: Vec<ButtonOverlayState> = BUTTON_ANCHORS
            .iter()
            .map(|a| ButtonOverlayState {
                id: i32::from(a.id),
                label: SharedString::from(face_label(a.id, layout, a.default_label)),
                cx: a.cx,
                cy: a.cy,
                w: a.w,
                h: a.h,
                round: a.round,
                pressed: live.is_some_and(|s| is_button_pressed(a.id, s)),
                kind: key_overlay_kind(a.id, &cfg.key_mappings, &cfg.macros),
            })
            .collect();
        self.btn_overlays_model.set_vec(overlays);

        let dock: Vec<QuickDockItem> = QUICK_DOCK_IDS
            .iter()
            .map(|&id| {
                let base = button_name(id).unwrap_or("?");
                let label = face_label(id, layout, base);
                QuickDockItem {
                    id: i32::from(id),
                    label: SharedString::from(label),
                    kind: key_overlay_kind(id, &cfg.key_mappings, &cfg.macros),
                    pressed: live.is_some_and(|s| is_button_pressed(id, s)),
                }
            })
            .collect();
        self.btn_dock_model.set_vec(dock);

        if let Some(s) = live {
            ui.set_pad_ls_x(self.smoothed.ls_x);
            ui.set_pad_ls_y(self.smoothed.ls_y);
            ui.set_pad_rs_x(self.smoothed.rs_x);
            ui.set_pad_rs_y(self.smoothed.rs_y);
            ui.set_pad_ls_pressed(is_button_pressed(6, s));
            ui.set_pad_rs_pressed(is_button_pressed(9, s));
            ui.set_lt_norm(f32::from(s.lt) / 255.0);
            ui.set_rt_norm(f32::from(s.rt) / 255.0);
            ui.set_pad_ls_xy_text(SharedString::from(format!("{}, {}", s.ls_x, s.ls_y)));
            ui.set_pad_rs_xy_text(SharedString::from(format!("{}, {}", s.rs_x, s.rs_y)));
        } else {
            ui.set_pad_ls_x(0.0);
            ui.set_pad_ls_y(0.0);
            ui.set_pad_rs_x(0.0);
            ui.set_pad_rs_y(0.0);
            ui.set_pad_ls_pressed(false);
            ui.set_pad_rs_pressed(false);
            ui.set_lt_norm(0.0);
            ui.set_rt_norm(0.0);
            ui.set_pad_ls_xy_text(SharedString::from("128, 128"));
            ui.set_pad_rs_xy_text(SharedString::from("128, 128"));
        }

        let sel = self.btn_selected_id;
        let sel_base = button_name(sel).unwrap_or("Key");
        ui.set_btn_selected_id(i32::from(sel));
        ui.set_btn_selected_label(SharedString::from(face_label(sel, layout, sel_base)));
        ui.set_btn_selected_hex(SharedString::from(format!("0x{sel:02x}")));
        ui.set_btn_live_preview(self.btn_live_preview);

        if let Some(km) = cfg.key_mappings.get(&sel) {
            ui.set_btn_map_mode(i32::from(km.mapping_type));
            let (code, target_lbl) = format_mapping_target(km);
            ui.set_btn_map_target_code(code);
            ui.set_btn_map_target_label(SharedString::from(target_lbl));
            ui.set_btn_map_kb_mod(i32::from(km.codes[0]));
            ui.set_btn_map_turbo_hz(i32::from(if km.turbo_mode == 0 {
                0
            } else {
                km.turbo_times.min(TURBO_MAX_HZ)
            }));
            ui.set_btn_map_toggle(km.toggle);
            let kind = key_overlay_kind(sel, &cfg.key_mappings, &cfg.macros);
            ui.set_btn_map_kind_text(SharedString::from(match kind {
                2 => "Macro",
                1 => "Remap",
                3 => "Off",
                _ => "Self",
            }));
        }

        ui.set_dpad_type(cfg.dpad.dpad_type as i32);
        ui.set_dpad_mode(cfg.dpad.mode as i32);
        ui.set_dpad_layout(cfg.dpad.layout as i32);
        ui.set_dpad_smart_dock(cfg.dpad.smart_start_stop);
        ui.set_dpad_fast_trigger(cfg.dpad.fast_trigger);

        let slot = self.macro_slot_key;
        ui.set_macro_slot_key(i32::from(slot));
        let steps = cfg.macros.get(&slot).map(Vec::as_slice).unwrap_or(&[]);
        if let Some(first) = steps.first() {
            ui.set_macro_trigger(i32::from(first.trigger));
            ui.set_macro_loop(first.loop_enabled);
            ui.set_macro_cycle_ms(first.loop_time.to_ms() as i32);
        }
        let step_items: Vec<MacroStepItem> = steps
            .iter()
            .enumerate()
            .map(|(idx, step)| {
                let (summary, timing) = format_macro_step(step);
                MacroStepItem {
                    index: idx as i32,
                    summary: SharedString::from(summary),
                    timing: SharedString::from(timing),
                }
            })
            .collect();
        ui.set_macro_steps(ModelRc::new(VecModel::from(step_items)));
        ui.set_macro_new_btn_id(i32::from(self.macro_new_btn_id));
        ui.set_macro_new_btn_label(SharedString::from(
            button_name(self.macro_new_btn_id).unwrap_or("A"),
        ));
        ui.set_macro_new_start_ms(self.macro_new_start_ms as i32);
        ui.set_macro_new_dur_ms(self.macro_new_dur_ms as i32);
        self.render_pad_stage_to_ui(ui, live);
    }

    fn update_buttons_live_state(&mut self, ui: &AppWindow, live: Option<&LiveState>) {
        if let Some(s) = live {
            ui.set_pad_ls_x(self.smoothed.ls_x);
            ui.set_pad_ls_y(self.smoothed.ls_y);
            ui.set_pad_rs_x(self.smoothed.rs_x);
            ui.set_pad_rs_y(self.smoothed.rs_y);
            ui.set_pad_ls_pressed(is_button_pressed(6, s));
            ui.set_pad_rs_pressed(is_button_pressed(9, s));
            ui.set_lt_norm(f32::from(s.lt) / 255.0);
            ui.set_rt_norm(f32::from(s.rt) / 255.0);
            ui.set_pad_ls_xy_text(SharedString::from(format!("{}, {}", s.ls_x, s.ls_y)));
            ui.set_pad_rs_xy_text(SharedString::from(format!("{}, {}", s.rs_x, s.rs_y)));
        } else {
            ui.set_pad_ls_x(0.0);
            ui.set_pad_ls_y(0.0);
            ui.set_pad_rs_x(0.0);
            ui.set_pad_rs_y(0.0);
            ui.set_pad_ls_pressed(false);
            ui.set_pad_rs_pressed(false);
            ui.set_lt_norm(0.0);
            ui.set_rt_norm(0.0);
            ui.set_pad_ls_xy_text(SharedString::from("128, 128"));
            ui.set_pad_rs_xy_text(SharedString::from("128, 128"));
        }
        for i in 0..self.btn_overlays_model.row_count() {
            if let Some(mut row) = self.btn_overlays_model.row_data(i) {
                let pressed = live.is_some_and(|s| is_button_pressed(row.id as u8, s));
                if row.pressed != pressed {
                    row.pressed = pressed;
                    self.btn_overlays_model.set_row_data(i, row);
                }
            }
        }
        for i in 0..self.btn_dock_model.row_count() {
            if let Some(mut row) = self.btn_dock_model.row_data(i) {
                let pressed = live.is_some_and(|s| is_button_pressed(row.id as u8, s));
                if row.pressed != pressed {
                    row.pressed = pressed;
                    self.btn_dock_model.set_row_data(i, row);
                }
            }
        }
        self.render_pad_stage_to_ui(ui, live);
    }

    fn push_motion_config_to_ui(&mut self, ui: &AppWindow) {
        let Some(cfg) = &self.config else {
            return;
        };
        let mm = &cfg.motion_mapping;
        let mc = &cfg.motion_curve;
        ui.set_motion_mode(i32::from(mm.mode));
        ui.set_motion_sensor_type(i32::from(mm.sensor_type));
        ui.set_motion_shooting_mode(i32::from(mm.shooting_mode));
        ui.set_motion_trigger_mode(i32::from(mm.trigger));
        ui.set_motion_sens_x(i32::from(mm.stick_sens_x));
        ui.set_motion_sens_y(i32::from(mm.stick_sens_y));
        ui.set_motion_cross_angle(i32::from(mm.angle));
        ui.set_motion_output_range(i32::from(mm.output_trigger_range));
        ui.set_motion_invert_x(mm.invert_x);
        ui.set_motion_invert_y(mm.invert_y);
        ui.set_motion_key_label(SharedString::from(format_motion_activation_key(
            mm.trigger, mm.key,
        )));
        ui.set_motion_axis_ratio(i32::from(mc.axis_ratio));
        ui.set_motion_dz_begin(i32::from(mc.points.begin_deadzone));
        ui.set_motion_dz_end(i32::from(mc.points.end_deadzone));
        ui.set_motion_anti_dz_begin(i32::from(mc.points.begin_anti_deadzone));
        ui.set_motion_anti_dz_end(i32::from(mc.points.end_anti_deadzone));
        ui.set_motion_curve_type(i32::from(mc.curve_type));
        ui.set_motion_curvature(i32::from(mc.curvature));
        ui.set_motion_p1_x(i32::from(mc.points.control_points[0].0));
        ui.set_motion_p1_y(i32::from(mc.points.control_points[0].1));
        ui.set_motion_p2_x(i32::from(mc.points.control_points[1].0));
        ui.set_motion_p2_y(i32::from(mc.points.control_points[1].1));
        ui.set_motion_p3_x(i32::from(mc.points.control_points[2].0));
        ui.set_motion_p3_y(i32::from(mc.points.control_points[2].1));
        if self.motion_curve_renderer.is_none() {
            self.motion_curve_renderer = ResponseCurveRenderer::default_curve();
        }
        if let Some(renderer) = self.motion_curve_renderer.as_mut() {
            let (data, w, h) = renderer.render(&mc.points);
            ui.set_motion_curve_image(image_from_premul(data, w, h));
        }
    }

    fn push_power_rgb_config_to_ui(&self, ui: &AppWindow) {
        let Some(cfg) = &self.config else {
            return;
        };
        ui.set_vib_left_grip(i32::from(cfg.vibrate.left_grip.get()));
        ui.set_vib_right_grip(i32::from(cfg.vibrate.right_grip.get()));
        ui.set_vib_left_trig_mode(i32::from(cfg.vibrate.left_trigger_mode));
        ui.set_vib_right_trig_mode(i32::from(cfg.vibrate.right_trigger_mode));
        ui.set_vib_left_trig_level(i32::from(cfg.vibrate.left_trigger_level.get()));
        ui.set_vib_right_trig_level(i32::from(cfg.vibrate.right_trigger_level.get()));

        ui.set_light_mode(cfg.light_param.mode as i32);
        ui.set_light_brightness(i32::from(cfg.light_param.brightness.get()));
        ui.set_light_speed(i32::from(cfg.light_param.speed.get()));

        let z_idx = self.rgb_zone_idx.min(3);
        let zone = UI_ZONES[z_idx];
        let led_count = zone.active_led_count();
        let l_idx = self.rgb_led_idx.min(led_count.saturating_sub(1));
        let lc = &cfg.light_colors[z_idx];
        let led = lc.leds[l_idx];
        let (sr, sg, sb) = hsv_to_rgb(led.h.0, led.s, led.v);
        ui.set_rgb_zone_idx(z_idx as i32);
        ui.set_rgb_led_idx(l_idx as i32);
        ui.set_rgb_zone_led_count(led_count as i32);
        ui.set_rgb_wire_hue(i32::from(led.h.0));
        ui.set_rgb_wire_hue_deg_text(SharedString::from(format!(
            "{}°",
            led.h.to_degrees_rounded()
        )));
        ui.set_rgb_sat(i32::from(led.s));
        ui.set_rgb_val(i32::from(led.v));
        ui.set_rgb_swatch(Color::from_rgb_u8(sr, sg, sb));

        let mk_col = |i: usize| -> Color {
            let l = lc.leds[i];
            let (r, g, b) = hsv_to_rgb(l.h.0, l.s, l.v);
            Color::from_rgb_u8(r, g, b)
        };
        ui.set_rgb_led0(mk_col(0));
        ui.set_rgb_led1(mk_col(1));
        ui.set_rgb_led2(mk_col(2));
        ui.set_rgb_led3(mk_col(3));
    }

    fn push_motion_bias_to_ui(&self, ui: &AppWindow) {
        if let Some(bias) = self.active_gyro_bias {
            ui.set_motion_bias_has_value(true);
            ui.set_motion_bias_status_text(SharedString::from(format!(
                "{}  ({:?} mLSB)",
                format_bias_dps(bias),
                bias
            )));
        } else {
            ui.set_motion_bias_has_value(false);
            ui.set_motion_bias_status_text(SharedString::from(
                "Not calibrated — click Auto-Zero with pad flat on a table",
            ));
        }
    }

    fn render_imu_from_live(&mut self, ui: &AppWindow) {
        // Tab-visibility guard: skip IMU plotting entirely when tab is hidden.
        if self.active_tab != Tab::Motion {
            return;
        }
        let (img, latest_raw, filtered_accel, bias_state) = {
            let Ok(mut live) = self.worker.live_arc().lock() else {
                return;
            };
            if self.imu_renderer.is_none() {
                self.imu_renderer = ImuPlotRenderer::new(IMU_W, IMU_H);
            }
            let img = self
                .imu_renderer
                .as_mut()
                .map(|imu| imu.render_frame_image(&live.gyro_history, &live.accel_history));
            let st = live.bias_cal.state();
            if matches!(st, BiasCalState::Done(_) | BiasCalState::MovedTooMuch) {
                live.bias_cal.cancel();
            }
            (img, live.latest, live.latest_filtered_accel, st)
        };
        if let Some(img) = img {
            ui.set_imu_image(img);
        }
        match bias_state {
            BiasCalState::Idle => {
                if ui.get_motion_bias_busy() {
                    ui.set_motion_bias_busy(false);
                    self.push_motion_bias_to_ui(ui);
                }
            }
            BiasCalState::Sampling { collected, target } => {
                ui.set_motion_bias_busy(true);
                ui.set_motion_bias_status_text(SharedString::from(format!(
                    "Sampling {collected}/{target}… keep pad flat & still"
                )));
            }
            BiasCalState::MovedTooMuch => {
                ui.set_motion_bias_busy(false);
                self.push_motion_bias_to_ui(ui);
                ui.set_last_op_error(true);
                ui.set_last_op_text(SharedString::from(
                    "Auto-zero cancelled: controller moved during sampling",
                ));
            }
            BiasCalState::Done(bias) => {
                ui.set_motion_bias_busy(false);
                self.active_gyro_bias = Some(bias);
                self.push_motion_bias_to_ui(ui);
                if self.demo {
                    ui.set_last_op_error(false);
                    ui.set_last_op_text(SharedString::from(format!(
                        "Demo gyro bias measured (not saved): {}",
                        format_bias_dps(bias)
                    )));
                } else if let Some(ref st) = self.status {
                    let mac = st.device_info.mac;
                    match FleetRegistry::modify_default(|f| {
                        f.set_gyro_bias_for_mac(mac, Some(bias))
                    }) {
                        Ok(()) => {
                            ui.set_last_op_error(false);
                            ui.set_last_op_text(SharedString::from(format!(
                                "Saved host-side gyro bias: {}",
                                format_bias_dps(bias)
                            )));
                        }
                        Err(err) => {
                            ui.set_last_op_error(true);
                            ui.set_last_op_text(SharedString::from(format!(
                                "Failed to save gyro bias: {err}"
                            )));
                        }
                    }
                }
            }
        }
        if let Some(s) = latest_raw {
            let acc = filtered_accel.unwrap_or(s.accel);
            let acc_g = accel_raw_to_g(acc);
            let gyr_dps = gyro_raw_to_dps(s.gyro, self.active_gyro_bias);
            ui.set_accel_text(SharedString::from(format!(
                "{}, {}, {}",
                acc[0], acc[1], acc[2]
            )));
            ui.set_gyro_text(SharedString::from(format!(
                "{}, {}, {}",
                s.gyro[0], s.gyro[1], s.gyro[2]
            )));
            ui.set_motion_accel_g_text(SharedString::from(format!(
                "{:+.2}, {:+.2}, {:+.2} g",
                acc_g[0], acc_g[1], acc_g[2]
            )));
            ui.set_motion_gyro_dps_text(SharedString::from(format_motion_gyro_dps(gyr_dps)));
        }
    }

    fn push_stick_config_to_ui(&mut self, ui: &AppWindow) {
        let Some(cfg) = &self.config else {
            return;
        };
        let idx = self.stick_selected.min(1);
        let curve = &cfg.stick_curves[idx];
        let map = &cfg.stick_mappings[idx];

        ui.set_stick_selected(idx as i32);
        ui.set_stick_shape(i32::from(curve.shape));
        ui.set_stick_dz_begin(i32::from(curve.points.begin_deadzone));
        ui.set_stick_dz_end(i32::from(curve.points.end_deadzone));
        ui.set_stick_anti_dz_begin(i32::from(curve.points.begin_anti_deadzone));
        ui.set_stick_anti_dz_end(i32::from(curve.points.end_anti_deadzone));
        ui.set_stick_curve_type(i32::from(curve.curve_type));
        ui.set_stick_curvature(i32::from(curve.curvature));
        ui.set_stick_p1_x(i32::from(curve.points.control_points[0].0));
        ui.set_stick_p1_y(i32::from(curve.points.control_points[0].1));
        ui.set_stick_p2_x(i32::from(curve.points.control_points[1].0));
        ui.set_stick_p2_y(i32::from(curve.points.control_points[1].1));
        ui.set_stick_p3_x(i32::from(curve.points.control_points[2].0));
        ui.set_stick_p3_y(i32::from(curve.points.control_points[2].1));
        ui.set_stick_dz_kpi_text(SharedString::from(format!(
            "In: {}% / Out: {}%",
            curve.points.begin_deadzone, curve.points.end_deadzone
        )));

        ui.set_stick_axis_ratio(i32::from(curve.axis_ratio));
        ui.set_stick_cross_angle(i32::from(map.angle));
        ui.set_stick_invert_x(map.invert_x);
        ui.set_stick_invert_y(map.invert_y);
        ui.set_stick_mouse_sens_x(i32::from(map.mouse_sens_x));
        ui.set_stick_mouse_sens_y(i32::from(map.mouse_sens_y));
        ui.set_stick_mouse_invert_x(map.mouse_invert_x);
        ui.set_stick_mouse_invert_y(map.mouse_invert_y);

        if let Some(renderer) = self.stick_curve_renderer.as_mut() {
            let (data, w, h) = renderer.render(&curve.points);
            ui.set_stick_curve_image(image_from_premul(data, w, h));
        }

        // Force one radar redraw when deadzone / shape / selected stick changes.
        self.last_seq = self.last_seq.wrapping_sub(1);
        self.last_radar_key = None;
        self.render_radar_from_live(ui);
    }

    fn push_trig_config_to_ui(&mut self, ui: &AppWindow) {
        let Some(cfg) = &self.config else {
            return;
        };
        let idx = self.trig_selected.min(1);
        let tp = &cfg.triggers[idx];

        ui.set_trig_selected(idx as i32);
        ui.set_trig_dz_begin(i32::from(tp.points.begin_deadzone));
        ui.set_trig_dz_end(i32::from(tp.points.end_deadzone));
        ui.set_trig_anti_dz_begin(i32::from(tp.points.begin_anti_deadzone));
        ui.set_trig_anti_dz_end(i32::from(tp.points.end_anti_deadzone));
        ui.set_trig_hair_mode(i32::from(tp.hair_mode));
        ui.set_trig_hair_begin(i32::from(tp.hair_begin));
        ui.set_trig_hair_end(i32::from(tp.hair_end));
        ui.set_trig_curve_type(i32::from(tp.curve_type));
        ui.set_trig_curvature(i32::from(tp.curvature));
        ui.set_trig_p1_x(i32::from(tp.points.control_points[0].0));
        ui.set_trig_p1_y(i32::from(tp.points.control_points[0].1));
        ui.set_trig_p2_x(i32::from(tp.points.control_points[1].0));
        ui.set_trig_p2_y(i32::from(tp.points.control_points[1].1));
        ui.set_trig_p3_x(i32::from(tp.points.control_points[2].0));
        ui.set_trig_p3_y(i32::from(tp.points.control_points[2].1));

        if let Some(renderer) = self.trig_curve_renderer.as_mut() {
            let (data, w, h) = renderer.render(&tp.points);
            ui.set_trig_curve_image(image_from_premul(data, w, h));
        }
    }

    fn render_radar_from_live(&mut self, ui: &AppWindow) {
        if self.active_tab != Tab::Sticks {
            return;
        }
        let Some(cfg) = &self.config else {
            return;
        };
        let idx = self.stick_selected.min(1);
        let curve = cfg.stick_curves[idx];
        let circular = curve.shape == StickShape::CircleRadial as u8;
        let radar_size = self.radar.as_ref().map_or(0, StickRadarRenderer::size);

        let Ok(live) = self.worker.live_arc().lock() else {
            return;
        };
        let (nx, ny, raw_x, raw_y, trail, trail_gen, stats) = if idx == 0 {
            let raw = live.latest.map_or((128, 128), |s| (s.ls_x, s.ls_y));
            (
                self.smoothed.ls_x,
                self.smoothed.ls_y,
                raw.0,
                raw.1,
                &live.ls_trail,
                live.ls_trail_gen,
                &live.ls_stats,
            )
        } else {
            let raw = live.latest.map_or((128, 128), |s| (s.rs_x, s.rs_y));
            (
                self.smoothed.rs_x,
                self.smoothed.rs_y,
                raw.0,
                raw.1,
                &live.rs_trail,
                live.rs_trail_gen,
                &live.rs_stats,
            )
        };

        // Skip pixel blit when stick position, trail generation, size, and config are unchanged.
        let radar_key = RadarFrameKey {
            stick: idx,
            radar_size,
            raw_x,
            raw_y,
            dz_begin: curve.points.begin_deadzone,
            dz_end: curve.points.end_deadzone,
            shape: curve.shape,
            nx_milli: (nx * 1000.0).round().clamp(-1000.0, 1000.0) as i16,
            ny_milli: (ny * 1000.0).round().clamp(-1000.0, 1000.0) as i16,
            trail_len: trail.len(),
            trail_gen,
            outer_samples: stats.outer_samples(),
        };
        if self.last_radar_key == Some(radar_key) {
            return;
        }
        self.last_radar_key = Some(radar_key);

        if let Some(radar) = self.radar.as_mut() {
            let img = radar.render_frame_image(
                nx,
                ny,
                trail,
                curve.points.begin_deadzone,
                curve.points.end_deadzone,
                circular,
            );
            ui.set_stick_radar_image(img);
        }

        // Only update KPI text nodes when their visible string actually changes
        // (avoids expanding Slint's dirty region across the 2560x1440 window on every tick).
        if self.last_kpi_pos != Some((raw_x, raw_y)) {
            self.last_kpi_pos = Some((raw_x, raw_y));
            ui.set_stick_pos_text(SharedString::from(format!("X: {raw_x:3}  Y: {raw_y:3}")));
        }
        let trail_len = trail.len();
        if self.last_kpi_trail != Some(trail_len) {
            self.last_kpi_trail = Some(trail_len);
            ui.set_stick_dz_kpi_sub(SharedString::from(format!("{trail_len} / 128 pts")));
        }
        let circ_tenths = stats.avg_error_pct().map(|p| (p * 10.0).round() as u16);
        let circ_key = (circ_tenths, stats.outer_samples());
        if self.last_kpi_circ != Some(circ_key) {
            self.last_kpi_circ = Some(circ_key);
            match stats.avg_error_pct() {
                Some(pct) => {
                    ui.set_stick_circ_text(SharedString::from(format!("{pct:.1}%")));
                    ui.set_stick_circ_sub(SharedString::from(format!(
                        "{} outer pts",
                        stats.outer_samples()
                    )));
                    let col = if pct <= 8.0 {
                        Color::from_rgb_u8(0x22, 0xC5, 0x5E)
                    } else if pct <= 12.0 {
                        Color::from_rgb_u8(0xF5, 0x9E, 0x0B)
                    } else {
                        Color::from_rgb_u8(0xEF, 0x44, 0x44)
                    };
                    ui.set_stick_circ_color(col);
                }
                None => {
                    ui.set_stick_circ_text(SharedString::from("—"));
                    ui.set_stick_circ_sub(SharedString::from("Rotate outer rim"));
                    ui.set_stick_circ_color(Color::from_rgb_u8(0x8B, 0x94, 0x9E));
                }
            }
        }
    }

    fn on_live_tick(&mut self, ui: &AppWindow) {
        if self.interrupt.load(Ordering::Relaxed) {
            self.worker.shutdown();
            let _ = slint::quit_event_loop();
            return;
        }

        // Fire debounced SaveConfigPage if auto-save is active.
        if let Some(deadline) = self.pending_autosave_at
            && Instant::now() >= deadline
        {
            self.pending_autosave_at = None;
            if self.connected && self.unsaved_changes {
                self.worker.send(WorkerCmd::SaveToPad);
            }
        }

        let now = Instant::now();
        let dt = now.duration_since(self.last_tick_at).as_secs_f32();
        self.last_tick_at = now;

        // Time-based trail decay runs even when 0x0A/0x03 throttles down to ~10 Hz on idle dongle.
        let (seq, latest, hz, expired, is_idle_throttled, stream_active, ring_len) = {
            let Ok(mut live) = self.worker.live_arc().lock() else {
                return;
            };
            let expired = if matches!(self.active_tab, Tab::Sticks | Tab::Overview) {
                live.expire_trails(now, TRAIL_MAX_AGE)
            } else {
                false
            };
            (
                live.seq,
                live.latest,
                live.hz_estimate,
                expired,
                live.is_idle_throttled(now),
                live.stream_active,
                live.diag_intervals.active_len(),
            )
        };

        let idle_changed =
            self.active_tab == Tab::Overview && self.last_idle_throttled != Some(is_idle_throttled);
        if seq == self.last_seq && !expired && !idle_changed {
            return;
        }
        self.last_seq = seq;
        self.last_idle_throttled = Some(is_idle_throttled);

        if let Some(sample) = latest {
            self.smoothed.step_toward(sample, dt);
        }
        let hz_rounded = hz.round() as i32;
        if hz_rounded != self.last_hz_rounded {
            self.last_hz_rounded = hz_rounded;
            ui.set_live_hz_text(SharedString::from(format!("{hz_rounded} Hz")));
        }
        let desired_poll_hz = if stream_active && ring_len >= 8 && hz_rounded > 0 {
            Some(hz_rounded)
        } else {
            None
        };
        if desired_poll_hz != self.last_poll_hz_pill {
            self.last_poll_hz_pill = desired_poll_hz;
            let pill_val = desired_poll_hz.unwrap_or(i32::from(POLLING_HZ));
            ui.set_poll_hz_pill(SharedString::from(format!("{pill_val} Hz")));
        }

        // Update ONLY widgets belonging to the active tab.
        match self.active_tab {
            Tab::Buttons => {
                if self.btn_live_preview {
                    self.update_buttons_live_state(ui, latest.as_ref());
                }
            }
            Tab::Sticks => self.render_radar_from_live(ui),
            Tab::Triggers => {
                let (lt_raw, rt_raw) = latest.map_or((0, 0), |s| (s.lt, s.rt));
                ui.set_lt_raw(i32::from(lt_raw));
                ui.set_rt_raw(i32::from(rt_raw));
                ui.set_lt_norm(f32::from(lt_raw) / 255.0);
                ui.set_rt_norm(f32::from(rt_raw) / 255.0);
            }
            Tab::Motion => self.render_imu_from_live(ui),
            Tab::Tester => {
                let (total, frames) = {
                    let Ok(live) = self.worker.live_arc().lock() else {
                        return;
                    };
                    let list: Vec<SharedString> = live
                        .raw_frames
                        .iter()
                        .rev()
                        .map(|s| SharedString::from(s.clone()))
                        .collect();
                    (live.total_samples, list)
                };
                ui.set_total_samples_text(SharedString::from(total.to_string()));
                ui.set_raw_frames(ModelRc::new(VecModel::from(frames)));
                if let Some(s) = latest {
                    let pressed = s.pressed_buttons();
                    ui.set_pressed_buttons_text(SharedString::from(if pressed.is_empty() {
                        "None".to_owned()
                    } else {
                        pressed.join("  +  ")
                    }));
                    ui.set_sticks_summary_text(SharedString::from(format!(
                        "LS({:3},{:3})  RS({:3},{:3})",
                        s.ls_x, s.ls_y, s.rs_x, s.rs_y
                    )));
                    ui.set_triggers_summary_text(SharedString::from(format!(
                        "LT: {:3}   RT: {:3}",
                        s.lt, s.rt
                    )));
                    ui.set_accel_text(SharedString::from(format!(
                        "{}, {}, {}",
                        s.accel[0], s.accel[1], s.accel[2]
                    )));
                    ui.set_gyro_text(SharedString::from(format!(
                        "{}, {}, {}",
                        s.gyro[0], s.gyro[1], s.gyro[2]
                    )));
                }
            }
            Tab::PowerRgb => {}
            Tab::Overview => self.render_overview_from_live(ui),
        }
    }

    fn refresh_overview_usb_meta(&mut self, ui: &AppWindow) {
        let Some(ref st) = self.status else {
            return;
        };
        let meta = if self.demo {
            UsbOverviewMeta::fallback_for_connection(st.connection, true)
        } else {
            let active_hidraw = self
                .status_snapshot
                .lock()
                .ok()
                .and_then(|s| s.active_hidraw.clone());
            UsbOverviewMeta::collect_live(st.connection, active_hidraw.as_deref())
        };
        ui.set_overview_vid_pid_text(SharedString::from(meta.vid_pid_text.as_str()));
        ui.set_overview_vendor_hid_text(SharedString::from(meta.vendor_hid_text.as_str()));
        ui.set_overview_link_text(SharedString::from(meta.link_text.as_str()));
        ui.set_overview_power_text(SharedString::from(meta.power_text.as_str()));
        ui.set_overview_hub_warn(meta.hub_warn);
        ui.set_overview_power_warn(meta.power_warn);
        ui.set_overview_nodes_text(SharedString::from(meta.nodes_text.as_str()));
        ui.set_overview_endpoint_max_text(SharedString::from(meta.endpoint_max_hz_text.as_str()));
        ui.set_overview_endpoint_max_short(SharedString::from(meta.endpoint_max_hz_short.as_str()));
        ui.set_overview_source_note(SharedString::from(meta.source_note.as_str()));
        self.overview_usb = Some(meta);
    }

    fn push_overview_pin_state_to_ui(
        &self,
        ui: &AppWindow,
        stats: Option<&supernova_core::latency::IntervalStats>,
    ) {
        if let Some(pin) = &self.overview_pinned_baseline {
            ui.set_overview_pin_btn_text(SharedString::from("Clear Pin"));
            ui.set_overview_baseline_active(true);
            let delta = match stats {
                Some(s) => format_baseline_delta(pin, s),
                None => format!(
                    "vs Pin ({}: {:.0} Hz, {:.1} ms, {:.0} µs) → collecting active samples…",
                    pin.label,
                    pin.active_hz,
                    pin.mean_us / 1000.0,
                    pin.jitter_us
                ),
            };
            ui.set_overview_baseline_delta_text(SharedString::from(delta));
        } else {
            ui.set_overview_pin_btn_text(SharedString::from("Pin Baseline"));
            ui.set_overview_baseline_active(false);
            ui.set_overview_baseline_delta_text(SharedString::default());
        }
    }

    fn push_overview_static_to_ui(&mut self, ui: &AppWindow) {
        if self.overview_usb.is_none() {
            self.refresh_overview_usb_meta(ui);
        }
        if let Some(ref cfg) = self.config {
            ui.set_overview_layout_summary(SharedString::from(format_layout_summary(&cfg.dpad)));
            let (trig_cfg, rumble_cfg) = format_triggers_and_rumble(cfg);
            ui.set_overview_triggers_config_summary(SharedString::from(trig_cfg));
            ui.set_overview_rumble_summary(SharedString::from(rumble_cfg));
        }
        let stats = self
            .worker
            .live_arc()
            .lock()
            .ok()
            .and_then(|live| live.diag_intervals.summarize());
        self.push_overview_pin_state_to_ui(ui, stats.as_ref());
    }

    fn render_overview_from_live(&mut self, ui: &AppWindow) {
        if self.active_tab != Tab::Overview {
            return;
        }
        let Some(cfg) = &self.config else {
            return;
        };
        let l_curve = cfg.stick_curves[0];
        let r_curve = cfg.stick_curves[1];
        let l_circ = l_curve.shape == StickShape::CircleRadial as u8;
        let r_circ = r_curve.shape == StickShape::CircleRadial as u8;

        let radar_phys = compute_overview_radar_phys_size(
            self.overview_radar_logical_px,
            ui.window().scale_factor(),
        );
        self.overview_radar_phys_size = radar_phys;
        match self.overview_left_radar.as_mut() {
            Some(r) => {
                if r.resize(radar_phys) {
                    self.last_overview_left_key = None;
                }
            }
            None => {
                self.overview_left_radar = StickRadarRenderer::new(radar_phys);
            }
        }
        match self.overview_right_radar.as_mut() {
            Some(r) => {
                if r.resize(radar_phys) {
                    self.last_overview_right_key = None;
                }
            }
            None => {
                self.overview_right_radar = StickRadarRenderer::new(radar_phys);
            }
        }

        let now = Instant::now();
        let pinned_active = self.overview_pinned_baseline.is_some();

        // Phase 1: Under live_arc().lock(), copy ONLY lightweight snapshots/keys
        // (zero formatting, zero finalize(), zero Slint setters).
        let (
            l_trail_snap,
            r_trail_snap,
            total_samples,
            samples_sub_key,
            link_snap,
            ls_circ_tracker,
            rs_circ_tracker,
            raw_sample,
        ) = {
            let Ok(live) = self.worker.live_arc().lock() else {
                return;
            };
            let s = live.latest;
            let (ls_raw_x, ls_raw_y, rs_raw_x, rs_raw_y) =
                s.map_or((128, 128, 128, 128), |v| (v.ls_x, v.ls_y, v.rs_x, v.rs_y));

            let l_key = RadarFrameKey {
                stick: 0,
                radar_size: radar_phys,
                raw_x: ls_raw_x,
                raw_y: ls_raw_y,
                dz_begin: l_curve.points.begin_deadzone,
                dz_end: l_curve.points.end_deadzone,
                shape: l_curve.shape,
                nx_milli: (self.smoothed.ls_x * 1000.0).round().clamp(-1000.0, 1000.0) as i16,
                ny_milli: (self.smoothed.ls_y * 1000.0).round().clamp(-1000.0, 1000.0) as i16,
                trail_len: live.ls_trail.len(),
                trail_gen: live.ls_trail_gen,
                outer_samples: live.ls_stats.outer_samples(),
            };
            let l_trail_snap = (self.last_overview_left_key != Some(l_key)).then(|| {
                self.last_overview_left_key = Some(l_key);
                live.ls_trail.clone()
            });

            let r_key = RadarFrameKey {
                stick: 1,
                radar_size: radar_phys,
                raw_x: rs_raw_x,
                raw_y: rs_raw_y,
                dz_begin: r_curve.points.begin_deadzone,
                dz_end: r_curve.points.end_deadzone,
                shape: r_curve.shape,
                nx_milli: (self.smoothed.rs_x * 1000.0).round().clamp(-1000.0, 1000.0) as i16,
                ny_milli: (self.smoothed.rs_y * 1000.0).round().clamp(-1000.0, 1000.0) as i16,
                trail_len: live.rs_trail.len(),
                trail_gen: live.rs_trail_gen,
                outer_samples: live.rs_stats.outer_samples(),
            };
            let r_trail_snap = (self.last_overview_right_key != Some(r_key)).then(|| {
                self.last_overview_right_key = Some(r_key);
                live.rs_trail.clone()
            });

            let idle_throttled = live.is_idle_throttled(now);
            let ring_len = live.diag_intervals.active_len();
            let active_total = live.diag_intervals.active_total();
            let idle_gaps = live.diag_intervals.idle_gaps();
            let link_key = OverviewLinkGateKey {
                pinned_active,
                ring_empty: ring_len == 0,
                ring_warming: ring_len < 8,
            };
            let link_snap = self
                .overview_cache
                .should_update_link(link_key, active_total, now)
                .then(|| {
                    let mut buf = [0_u64; INTERVAL_RING_CAP];
                    let n = live.diag_intervals.copy_active_intervals(&mut buf);
                    (buf, n)
                });

            let ls_circ_key = (
                live.ls_sector_cal.covered_sectors(),
                live.ls_sector_cal.edge_samples(),
                live.ls_sector_cal.has_samples(),
            );
            let ls_circ_tracker = self
                .overview_cache
                .should_update_ls_circ(ls_circ_key)
                .then(|| live.ls_sector_cal.clone());

            let rs_circ_key = (
                live.rs_sector_cal.covered_sectors(),
                live.rs_sector_cal.edge_samples(),
                live.rs_sector_cal.has_samples(),
            );
            let rs_circ_tracker = self
                .overview_cache
                .should_update_rs_circ(rs_circ_key)
                .then(|| live.rs_sector_cal.clone());

            (
                l_trail_snap,
                r_trail_snap,
                live.total_samples,
                (live.stream_active, idle_throttled, idle_gaps),
                link_snap,
                ls_circ_tracker,
                rs_circ_tracker,
                s,
            )
        };

        // Phase 2: All rendering, math, formatting, and Slint setters run AFTER releasing the lock.
        if let Some(trail) = l_trail_snap
            && let Some(img) = self.overview_left_radar.as_mut().map(|r| {
                r.render_frame_image(
                    self.smoothed.ls_x,
                    self.smoothed.ls_y,
                    &trail,
                    l_curve.points.begin_deadzone,
                    l_curve.points.end_deadzone,
                    l_circ,
                )
            })
        {
            ui.set_overview_left_radar_image(img);
        }
        if let Some(trail) = r_trail_snap
            && let Some(img) = self.overview_right_radar.as_mut().map(|r| {
                r.render_frame_image(
                    self.smoothed.rs_x,
                    self.smoothed.rs_y,
                    &trail,
                    r_curve.points.begin_deadzone,
                    r_curve.points.end_deadzone,
                    r_circ,
                )
            })
        {
            ui.set_overview_right_radar_image(img);
        }

        if self
            .overview_cache
            .should_update_total_samples(total_samples)
        {
            ui.set_total_samples_text(SharedString::from(total_samples.to_string()));
        }
        let (stream_active, idle_throttled, idle_gaps) = samples_sub_key;
        if self
            .overview_cache
            .should_update_samples_sub(samples_sub_key)
        {
            ui.set_overview_samples_sub(SharedString::from(format_overview_samples_sub(
                stream_active,
                idle_throttled,
                idle_gaps,
            )));
        }

        if let Some((mut buf, n)) = link_snap {
            let slice = &mut buf[..n];
            let stats = summarize_intervals_in_place(slice);
            let report = link_quality_for_slice(slice, stats);
            let kpis = format_overview_link_kpis(stats, &report, n);
            ui.set_overview_delay_value(SharedString::from(kpis.delay_value));
            ui.set_overview_delay_sub(SharedString::from(kpis.delay_sub));
            ui.set_overview_jitter_value(SharedString::from(kpis.jitter_value));
            ui.set_overview_jitter_sub(SharedString::from(kpis.jitter_sub));
            ui.set_overview_link_quality_text(SharedString::from(report.grade.pill_text()));
            ui.set_overview_link_quality_grade(report.grade.as_i32());
            self.push_overview_pin_state_to_ui(ui, stats.as_ref());
        }

        if let Some(tracker) = ls_circ_tracker {
            let report = tracker.finalize(RestDriftReport::skipped());
            ui.set_overview_ls_circ_text(SharedString::from(format_circularity_badge(&report)));
            ui.set_overview_ls_circ_grade(circularity_badge_grade(&report).as_i32());
        }
        if let Some(tracker) = rs_circ_tracker {
            let report = tracker.finalize(RestDriftReport::skipped());
            ui.set_overview_rs_circ_text(SharedString::from(format_circularity_badge(&report)));
            ui.set_overview_rs_circ_grade(circularity_badge_grade(&report).as_i32());
        }

        if let Some(s) = raw_sample {
            if self.overview_cache.should_update_ls((s.ls_x, s.ls_y)) {
                ui.set_overview_ls_pos_text(SharedString::from(format!(
                    "X: {:3}  Y: {:3}",
                    s.ls_x, s.ls_y
                )));
                ui.set_overview_raw_ls_text(SharedString::from(format_raw_stick(
                    "LS", s.ls_x, s.ls_y,
                )));
            }
            if self.overview_cache.should_update_rs((s.rs_x, s.rs_y)) {
                ui.set_overview_rs_pos_text(SharedString::from(format!(
                    "X: {:3}  Y: {:3}",
                    s.rs_x, s.rs_y
                )));
                ui.set_overview_raw_rs_text(SharedString::from(format_raw_stick(
                    "RS", s.rs_x, s.rs_y,
                )));
            }
            if self.overview_cache.should_update_triggers((s.lt, s.rt)) {
                ui.set_lt_raw(i32::from(s.lt));
                ui.set_rt_raw(i32::from(s.rt));
                ui.set_lt_norm(f32::from(s.lt) / 255.0);
                ui.set_rt_norm(f32::from(s.rt) / 255.0);
                ui.set_overview_raw_trig_text(SharedString::from(format_raw_triggers(s.lt, s.rt)));
            }
            if self.overview_cache.should_update_imu((s.accel, s.gyro)) {
                ui.set_accel_text(SharedString::from(format!(
                    "{}, {}, {}",
                    s.accel[0], s.accel[1], s.accel[2]
                )));
                ui.set_gyro_text(SharedString::from(format!(
                    "{}, {}, {}",
                    s.gyro[0], s.gyro[1], s.gyro[2]
                )));
            }
            if self
                .overview_cache
                .should_update_buttons((s.btn_b10, s.btn_b11, s.btn_b12, s.btn_b13, s.btn_b14))
            {
                let pressed = s.pressed_buttons();
                ui.set_pressed_buttons_text(SharedString::from(if pressed.is_empty() {
                    "None".to_owned()
                } else {
                    pressed.join("  +  ")
                }));
            }
        }
    }

    fn refresh_fleet_switcher_with_devices(
        &mut self,
        ui: &AppWindow,
        fleet: &FleetRegistry,
        active_mac: Option<[u8; 6]>,
        devs: &[DiscoveredDevice],
    ) -> u8 {
        if self.demo {
            self.fleet_device_paths.clear();
            let accent_rgb = slot_accent_rgb(1);
            let fw_txt = self
                .status
                .as_ref()
                .map(|s| s.device_info.firmware_string())
                .unwrap_or_else(|| "—".to_owned());
            let tabs = vec![PadTabItem {
                slot: 1,
                label: SharedString::from("Pad 1 • Demo"),
                meta: SharedString::from(format!("Simulated • {fw_txt}")),
                accent: color_from_rgb(accent_rgb, 0xFF),
                accent_soft: color_from_rgb(accent_rgb, 0x29),
                fw_warn: false,
                active: true,
            }];
            ui.set_pad_tabs(ModelRc::new(VecModel::from(tabs)));
            ui.set_fleet_selected_idx(0);
            apply_theme_accent(ui, accent_rgb);
            return 1;
        }

        if devs.is_empty() {
            self.fleet_device_paths.clear();
            ui.set_pad_tabs(ModelRc::new(VecModel::from(Vec::<PadTabItem>::new())));
            ui.set_fleet_selected_idx(0);
            apply_theme_accent(ui, slot_accent_rgb(1));
            return 1;
        }

        let mut entries: Vec<Option<&FleetEntry>> =
            devs.iter().map(|d| fleet.match_discovered(d)).collect();

        let mut active_idx: usize = 0;
        let mut matched_active = false;
        if let Some(mac) = active_mac {
            for (i, entry) in entries.iter().enumerate() {
                if entry.is_some_and(|e| e.controller_mac == Some(mac)) {
                    active_idx = i;
                    matched_active = true;
                    break;
                }
            }
        }
        if !matched_active
            && let Ok(prev) = usize::try_from(ui.get_fleet_selected_idx())
            && prev < devs.len()
        {
            active_idx = prev;
        }
        if !matched_active
            && let Some(mac) = active_mac
            && let Some(by_mac) = fleet.find_by_controller_mac(mac)
            && (entries[active_idx].is_none() || devs.len() == 1)
        {
            entries[active_idx] = Some(by_mac);
        }

        let pref_slots: Vec<Option<u8>> = entries.iter().map(|e| e.and_then(|x| x.slot)).collect();
        let assigned_slots = assign_gui_slots(&pref_slots);

        let mut tabs = Vec::with_capacity(devs.len());
        let mut paths = Vec::with_capacity(devs.len());
        let mut active_accent = slot_accent_rgb(1);
        let mut active_slot = 1_u8;

        for (i, d) in devs.iter().enumerate() {
            let entry = entries[i];
            let slot = assigned_slots[i];
            let is_active = i == active_idx;
            let accent_rgb = entry
                .and_then(|e| e.panel_color)
                .unwrap_or_else(|| slot_accent_rgb(slot));
            let alias = entry.map(|e| e.alias.as_str());
            let mut meta_parts: Vec<String> = Vec::with_capacity(3);
            if is_active && let Some(ref st) = self.status {
                meta_parts.push(match st.connection {
                    ConnectionKind::Dongle24Ghz => "Dongle".to_owned(),
                    ConnectionKind::WiredUsbC => "USB-C".to_owned(),
                });
                meta_parts.push(st.device_info.firmware_string());
                if st.device_info.charging {
                    meta_parts.push("Charging".to_owned());
                } else if let Some(pct) = st.device_info.battery_percent {
                    meta_parts.push(format!("{pct}%"));
                }
            } else if let Some(fw) = entry.and_then(|e| e.last_fw.as_deref()) {
                meta_parts.push(fw.to_owned());
            }
            let fw_warn = if is_active && let Some(ref st) = self.status {
                evaluate_fw_compat(&st.device_info)
                    != supernova_core::fleet::FirmwareCompat::FullVerified
            } else {
                entry
                    .and_then(|e| e.last_fw.as_deref())
                    .is_some_and(|fw| !is_fw_string_full_verified(fw))
            };

            let label = format_pad_tab_label(slot, alias);
            if is_active {
                active_accent = accent_rgb;
                active_slot = slot;
            }
            tabs.push(PadTabItem {
                slot: i32::from(slot),
                label: SharedString::from(label),
                meta: SharedString::from(meta_parts.join(" • ")),
                accent: color_from_rgb(accent_rgb, 0xFF),
                accent_soft: color_from_rgb(accent_rgb, 0x29),
                fw_warn,
                active: is_active,
            });
            paths.push(d.hidraw_path.display().to_string());
        }

        self.fleet_device_paths = paths;
        ui.set_pad_tabs(ModelRc::new(VecModel::from(tabs)));
        ui.set_fleet_selected_idx(i32::try_from(active_idx).unwrap_or(0));
        apply_theme_accent(ui, active_accent);
        active_slot
    }

    fn refresh_backup_list(&mut self, ui: &AppWindow) {
        let dir = self.status.as_ref().map_or_else(default_backup_dir, |st| {
            default_backup_dir_for_mac(st.device_info.mac)
        });
        ui.set_backup_dir_text(SharedString::from(dir.display().to_string()));
        let entries = list_backup_files(&dir);
        self.backup_entries = entries.into_iter().take(24).collect();
        let items: Vec<BackupListItem> = self
            .backup_entries
            .iter()
            .map(|e| BackupListItem {
                file_name: SharedString::from(e.file_name.clone()),
                size_text: SharedString::from(format_size(e.size_bytes)),
            })
            .collect();
        ui.set_backup_items(ModelRc::new(VecModel::from(items)));
        ui.set_backup_selected_idx(-1);
        ui.set_backup_preview_ready(false);
        ui.set_backup_confirm_restore(false);
        ui.set_backup_preview_title(SharedString::default());
        ui.set_backup_diff_rows(ModelRc::new(VecModel::from(Vec::<BackupDiffRow>::new())));
        self.backup_selected_path = None;
    }
}

fn should_ensure_tray(is_primary: bool, demo: bool, dump_preview: bool, no_tray: bool) -> bool {
    is_primary && !demo && !dump_preview && !no_tray
}

fn print_help() {
    println!(
        "supernova-gui — GameSir Super Nova (T4NPro) configurator (Slint ZERO-GL)\n\
         \n\
         USAGE:\n\
           supernova-gui [OPTIONS]\n\
         \n\
         OPTIONS:\n\
           --demo                      Run with synthetic {POLLING_HZ} Hz telemetry (no controller required)\n\
           --preview-update            Simulate v0.4.0 update UI (requires --demo; install blocked)\n\
           --device <selector>         Select target controller (alias, MAC, serial, or /dev/hidrawN)\n\
           --dump-hud-preview <path>   Render a headless PadStageRenderer PNG preview and exit\n\
           --no-tray                   Do not auto-start supernova-tray in the background\n\
           -V, --version               Print version and exit\n\
           -h, --help                  Print this help and exit"
    );
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let cli = parse_cli_args(std::env::args().skip(1))?;
    if cli.show_help {
        print_help();
        return Ok(());
    }
    if cli.show_version {
        println!("{}", format_version_line());
        return Ok(());
    }
    let demo = cli.demo;
    let preview_update = cli.preview_update;
    let no_tray = cli.no_tray;
    let device_selector = cli.device_selector;
    let device_selector_for_restart = device_selector.clone();
    let dump_preview = cli.dump_preview;

    if let Some(out_path) = dump_preview {
        let ovr = pad_base_override_path();
        let (w, h) = pad_stage::dump_hud_preview_png(&out_path, ovr.as_deref())?;
        println!("Wrote HUD preview ({w}x{h}) to {}", out_path.display());
        return Ok(());
    }

    // Acquire single-instance lock BEFORE AppWindow::new() and WorkerHandle::spawn().
    let status_snapshot = Arc::new(Mutex::new(StatusSnapshot::default()));
    let pending_raise = Arc::new(AtomicBool::new(false));
    let pending_raise_ipc = Arc::clone(&pending_raise);
    let pending_device: Arc<Mutex<Option<String>>> = Arc::new(Mutex::new(None));
    let pending_device_ipc = Arc::clone(&pending_device);
    let _instance_guard = match single_instance::acquire(
        device_selector.as_deref(),
        Arc::new(move |sel| {
            if let Some(s) = sel {
                *pending_device_ipc.lock().unwrap_or_else(|e| e.into_inner()) = Some(s);
            }
            pending_raise_ipc.store(true, Ordering::Release);
            let _ = slint::invoke_from_event_loop(|| {
                EVENT_WAKE_FN.with(|slot| {
                    if let Ok(guard) = slot.try_borrow()
                        && let Some(f) = guard.as_ref()
                    {
                        f();
                    }
                });
            });
        }),
        Arc::clone(&status_snapshot),
    )? {
        single_instance::AcquireOutcome::Primary(guard) => guard,
        single_instance::AcquireOutcome::Forwarded => return Ok(()),
    };

    let interrupt = install_interrupt_handler()?;
    let ui = AppWindow::new()?;
    // Bind Wayland/X11 app_id to installed supernova-gui.desktop so KWin resolves the app icon.
    if let Err(err) = slint::set_xdg_app_id("supernova-gui") {
        eprintln!("supernova-gui: warning: set_xdg_app_id failed: {err}");
    }

    // Best-effort background tray launch for Primary live sessions (`supernova-tray.lock` prevents duplicates).
    if should_ensure_tray(true, demo, false, no_tray)
        && let Err(err) = spawn_sibling_detached("supernova-tray")
    {
        eprintln!("supernova-gui: warning: could not start supernova-tray: {err}");
    }

    // Load 64x64 app icon from embedded RGBA buffer.
    let icon_rgba = include_bytes!("../../../assets/supernova-gui-64.rgba");
    ui.set_app_icon(image_from_premul(icon_rgba, 64, 64));
    ui.set_poll_hz_pill(SharedString::from(format!("{POLLING_HZ} Hz")));

    let weak_for_wake = ui.as_weak();
    let wake_ui: worker::WakeFn = Arc::new(move || {
        // NOTE: Only invoked for rare discrete WorkerEvents or SIGINT/SIGTERM — NEVER at 125 Hz!
        let _ = slint::invoke_from_event_loop(|| {
            EVENT_WAKE_FN.with(|slot| {
                if let Ok(guard) = slot.try_borrow()
                    && let Some(f) = guard.as_ref()
                {
                    f();
                }
            });
        });
    });

    let worker = WorkerHandle::spawn(
        demo,
        device_selector,
        interrupt,
        Arc::clone(&status_snapshot),
        wake_ui,
    );
    let ctrl = Rc::new(RefCell::new(UiController {
        worker,
        status_snapshot,
        interrupt,
        demo,
        connected: false,
        status: None,
        config: None,
        active_tab: Tab::Sticks,
        btn_live_preview: false,
        btn_selected_id: KEY_L4,
        macro_slot_key: KEY_L4,
        macro_new_btn_id: 1, // A
        macro_new_start_ms: 0,
        macro_new_dur_ms: 96,
        rgb_zone_idx: 1, // Panel (side strips)
        rgb_led_idx: 0,
        stream_mode: StateReportMode::Raw,
        last_active_stream_mode: Some(StateReportMode::Raw),
        unsaved_changes: false,
        auto_save: false,
        pending_autosave_at: None,
        stick_selected: 0,
        trig_selected: 0,
        active_stick_drag_pt: None,
        active_trig_drag_pt: None,
        active_motion_drag_pt: None,
        last_seq: u64::MAX,
        last_hz_rounded: -1,
        last_poll_hz_pill: None,
        last_idle_throttled: None,
        last_radar_key: None,
        last_kpi_pos: None,
        last_kpi_trail: None,
        last_kpi_circ: None,
        last_tick_at: Instant::now(),
        smoothed: SmoothedInput::default(),
        radar: StickRadarRenderer::default_radar(),
        overview_left_radar: None,
        overview_right_radar: None,
        overview_radar_logical_px: OVERVIEW_RADAR_SIZE as f32,
        overview_radar_phys_size: OVERVIEW_RADAR_SIZE,
        last_overview_left_key: None,
        last_overview_right_key: None,
        overview_cache: OverviewRenderCache::default(),
        overview_usb: None,
        overview_pinned_baseline: None,
        imu_renderer: None,
        stick_curve_renderer: ResponseCurveRenderer::default_curve(),
        trig_curve_renderer: ResponseCurveRenderer::default_curve(),
        motion_curve_renderer: None,
        pad_builtin_img: None,
        pad_stage: None,
        pad_cached_size: None,
        pad_pending_size: None,
        pad_override_note: String::new(),
        pad_resize_timer: Timer::default(),
        btn_overlays_model: Rc::new(VecModel::default()),
        btn_dock_model: Rc::new(VecModel::default()),
        backup_entries: Vec::new(),
        backup_selected_path: None,
        fleet_device_paths: Vec::new(),
        fleet_devices: Vec::new(),
        active_gyro_bias: None,
        fw_write_unlocked: false,
        preview_update,
        update_report: preview_update.then(|| build_preview_update_report(APP_VERSION)),
        update_dismissed_version: None,
        update_phase: UpdatePhase::Idle,
        update_phase_msg: String::new(),
        update_auto_check: read_update_prefs_at(&default_prefs_path()).auto_check,
        update_timer: Timer::default(),
        restart_target: None,
        live_timer: Timer::default(),
    }));
    {
        let g = ctrl.borrow();
        ui.set_btn_overlays(ModelRc::from(Rc::clone(&g.btn_overlays_model)));
        ui.set_btn_quick_dock(ModelRc::from(Rc::clone(&g.btn_dock_model)));
        g.push_update_ui(&ui);
    }

    // Event-driven discrete wakeup handler (zero polling timer on static tabs!).
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        let raise_flag = Arc::clone(&pending_raise);
        let device_slot = Arc::clone(&pending_device);
        EVENT_WAKE_FN.with(|slot| {
            *slot.borrow_mut() = Some(Box::new(move || {
                if let Some(app) = w.upgrade() {
                    if interrupt.load(Ordering::Relaxed) {
                        c.borrow().live_timer.stop();
                        c.borrow_mut().worker.shutdown();
                        let _ = slint::quit_event_loop();
                        return;
                    }
                    if raise_flag.swap(false, Ordering::AcqRel) {
                        if app.window().is_minimized() {
                            app.window().set_minimized(false);
                        }
                        let _ = app.window().show();
                    }
                    if let Some(sel) = device_slot.lock().unwrap_or_else(|e| e.into_inner()).take()
                    {
                        c.borrow().worker.send(WorkerCmd::SelectDevice(sel));
                    }
                    let changed = c.borrow_mut().drain_events(&app);
                    if changed {
                        UiController::sync_live_timer(&c, &w);
                    }
                }
            }));
        });
    }

    // Wire clean shutdown on window close (guarantees 0x0A/0x02 = Off).
    {
        let c = Rc::clone(&ctrl);
        ui.window().on_close_requested(move || {
            c.borrow().live_timer.stop();
            c.borrow_mut().worker.shutdown();
            CloseRequestResponse::HideWindow
        });
    }

    // Global callbacks
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_tab_changed(move |idx| {
            {
                let mut g = c.borrow_mut();
                g.active_tab = tab_from_index(idx);
                if let Some(app) = w.upgrade() {
                    g.sync_stream_lease(Some(&app));
                    match g.active_tab {
                        Tab::Buttons => {
                            g.push_buttons_config_to_ui(&app, None);
                        }
                        Tab::Sticks => g.push_stick_config_to_ui(&app),
                        Tab::Triggers => g.push_trig_config_to_ui(&app),
                        Tab::Motion => {
                            g.push_motion_config_to_ui(&app);
                            g.render_imu_from_live(&app);
                        }
                        Tab::PowerRgb => g.push_power_rgb_config_to_ui(&app),
                        Tab::Tester => {}
                        Tab::Overview => {
                            g.push_overview_static_to_ui(&app);
                            g.clear_overview_caches();
                            g.render_overview_from_live(&app);
                        }
                    }
                } else {
                    g.sync_stream_lease(None);
                }
            }
            UiController::sync_live_timer(&c, &w);
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_set_stream_mode(move |m| {
            let mode = stream_mode_from_index(m);
            {
                let mut g = c.borrow_mut();
                let mode_switched =
                    should_reset_circularity_for_mode(g.last_active_stream_mode, mode);
                if mode != StateReportMode::Off {
                    g.last_active_stream_mode = Some(mode);
                }
                if mode_switched {
                    if let Ok(mut live) = g.worker.live_arc().lock() {
                        live.reset_stick_circularity_stats();
                    }
                    g.last_radar_key = None;
                    g.last_kpi_circ = None;
                    g.last_overview_left_key = None;
                    g.last_overview_right_key = None;
                    g.overview_cache.clear_circularity();
                } else if mode == StateReportMode::Off {
                    if let Ok(mut live) = g.worker.live_arc().lock() {
                        live.mark_stream_off();
                    }
                    g.overview_cache.invalidate_link();
                }
                g.stream_mode = mode;
                if let Some(app) = w.upgrade() {
                    app.set_stream_mode(stream_mode_index(mode));
                    g.sync_stream_lease(Some(&app));
                    if g.active_tab == Tab::Overview {
                        g.render_overview_from_live(&app);
                    } else if mode_switched && g.active_tab == Tab::Sticks {
                        g.render_radar_from_live(&app);
                    }
                } else {
                    g.sync_stream_lease(None);
                }
            }
            UiController::sync_live_timer(&c, &w);
        });
    }
    {
        let c = Rc::clone(&ctrl);
        ui.on_reconnect_clicked(move || {
            c.borrow().worker.send(WorkerCmd::Connect);
        });
    }
    {
        let c = Rc::clone(&ctrl);
        ui.on_reload_clicked(move || {
            c.borrow().worker.send(WorkerCmd::Reload);
        });
    }
    {
        let c = Rc::clone(&ctrl);
        ui.on_auto_save_toggled(move |on| {
            let mut g = c.borrow_mut();
            g.auto_save = on;
            if !on {
                g.pending_autosave_at = None;
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        ui.on_save_to_pad_clicked(move || {
            let mut g = c.borrow_mut();
            g.pending_autosave_at = None;
            g.worker.send(WorkerCmd::SaveToPad);
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_toggle_backup_modal(move |open| {
            if let Some(app) = w.upgrade() {
                if open {
                    c.borrow_mut().refresh_backup_list(&app);
                }
                app.set_backup_modal_open(open);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_backup_select_preview(move |idx| {
            let mut g = c.borrow_mut();
            if idx >= 0
                && let Some(entry) = g.backup_entries.get(idx as usize)
            {
                let path = entry.path.clone();
                g.backup_selected_path = None;
                if let Some(app) = w.upgrade() {
                    app.set_backup_selected_idx(idx);
                    app.set_backup_preview_ready(false);
                    app.set_backup_confirm_restore(false);
                    app.set_backup_preview_title(SharedString::from("Loading diff…"));
                    app.set_backup_diff_rows(ModelRc::new(VecModel::from(
                        Vec::<BackupDiffRow>::new(),
                    )));
                }
                g.worker.send(WorkerCmd::PreviewRestore(path));
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        ui.on_backup_restore_confirmed(move || {
            let g = c.borrow();
            if let Some(path) = g.backup_selected_path.clone() {
                g.worker.send(WorkerCmd::RestoreBackup(path));
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        ui.on_save_backup_now(move || {
            let ts = SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .unwrap_or_default()
                .as_secs();
            let dir = c
                .borrow()
                .status
                .as_ref()
                .map_or_else(default_backup_dir, |st| {
                    default_backup_dir_for_mac(st.device_info.mac)
                });
            let path = dir.join(format!("supernova-backup-{ts}.json"));
            c.borrow().worker.send(WorkerCmd::SaveBackup(path));
        });
    }

    // Stick callbacks
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_fleet_device_selected(move |idx| {
            let Some(target_idx) = usize::try_from(idx).ok() else {
                return;
            };
            let path_opt = {
                let g = c.borrow();
                g.fleet_device_paths.get(target_idx).cloned()
            };
            if let Some(path) = path_opt {
                if let Some(app) = w.upgrade() {
                    // Optimistic 0 ms visual switch: activate tab, recolor accent, show switching status.
                    let prev_tabs = app.get_pad_tabs();
                    let mut next_tabs: Vec<PadTabItem> = Vec::with_capacity(prev_tabs.row_count());
                    let mut target_accent: Option<[u8; 3]> = None;
                    let mut target_label = String::new();
                    for (i, mut tab) in prev_tabs.iter().enumerate() {
                        let is_target = i == target_idx;
                        tab.active = is_target;
                        if is_target {
                            target_accent =
                                Some([tab.accent.red(), tab.accent.green(), tab.accent.blue()]);
                            target_label = tab.label.to_string();
                        }
                        next_tabs.push(tab);
                    }
                    if !next_tabs.is_empty() {
                        app.set_pad_tabs(ModelRc::new(VecModel::from(next_tabs)));
                    }
                    app.set_fleet_selected_idx(idx);
                    if let Some(rgb) = target_accent {
                        apply_theme_accent(&app, rgb);
                    }
                    app.set_last_op_error(false);
                    app.set_last_op_text(SharedString::from(format_switching_status_text(
                        &target_label,
                    )));
                }
                c.borrow().worker.send(WorkerCmd::SelectDevice(path));
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_open_rename_modal(move || {
            let Some(app) = w.upgrade() else {
                return;
            };
            let g = c.borrow();
            if g.demo {
                return;
            }
            let Some(ref st) = g.status else {
                return;
            };
            let fleet = FleetRegistry::load_default().unwrap_or_default();
            let entry = fleet.find_by_controller_mac(st.device_info.mac);
            let alias = entry.map(|e| e.alias.clone()).unwrap_or_default();
            let slot_idx = entry.and_then(|e| e.slot).map_or(0, i32::from);
            let active_slot = app
                .get_pad_tabs()
                .iter()
                .find(|t| t.active)
                .and_then(|t| u8::try_from(t.slot).ok())
                .unwrap_or(1);
            let color_rgb = entry.and_then(|e| e.panel_color).unwrap_or_else(|| {
                slot_accent_rgb(entry.and_then(|e| e.slot).unwrap_or(active_slot))
            });
            app.set_rename_alias_input(SharedString::from(alias));
            app.set_rename_slot_idx(slot_idx);
            app.set_rename_color_idx(profile_color_index(color_rgb));
            app.set_rename_error_text(SharedString::from(""));
            app.set_rename_modal_open(true);
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_save_pad_profile(move |raw_alias, slot_idx, color_idx| {
            let Some(app) = w.upgrade() else {
                return;
            };
            let clean_alias = match validate_alias(raw_alias.as_str()) {
                Ok(a) => a,
                Err(err) => {
                    app.set_rename_error_text(SharedString::from(err.to_string()));
                    return;
                }
            };
            let slot = match slot_idx {
                1..=3 => match validate_slot(u8::try_from(slot_idx).unwrap_or(1)) {
                    Ok(s) => Some(s),
                    Err(err) => {
                        app.set_rename_error_text(SharedString::from(err.to_string()));
                        return;
                    }
                },
                _ => None,
            };
            let rgb = usize::try_from(color_idx)
                .ok()
                .and_then(|i| PROFILE_COLOR_PRESETS.get(i).copied())
                .unwrap_or_else(|| slot_accent_rgb(1));

            let mut g = c.borrow_mut();
            if g.demo {
                return;
            }
            let Some(ref st) = g.status else {
                app.set_rename_error_text(SharedString::from("No connected controller."));
                return;
            };
            let mac = st.device_info.mac;
            let st_dongle_mac = st.dongle_mac;
            let last_fw = st.device_info.firmware_string();
            let st_dongle_fw = st.dongle_version.map(|v| v.firmware_hex());
            if let Err(err) = FleetRegistry::modify_default(|fleet| {
                let existing = fleet.find_by_controller_mac(mac).cloned();
                if let Some(other) = fleet.find_by_alias(&clean_alias)
                    && other.controller_mac != Some(mac)
                {
                    return Err(CoreError::InvalidValue {
                        field: "alias",
                        detail: format!(
                            "alias '{clean_alias}' is already used by another controller"
                        ),
                    });
                }
                if let Some(ref prev) = existing
                    && !prev.alias.eq_ignore_ascii_case(&clean_alias)
                {
                    fleet.remove(&prev.alias);
                }
                let entry = FleetEntry {
                    alias: clean_alias.clone(),
                    slot,
                    controller_mac: Some(mac),
                    dongle_mac: st_dongle_mac
                        .or_else(|| existing.as_ref().and_then(|e| e.dongle_mac)),
                    usb_serial: existing.as_ref().and_then(|e| e.usb_serial.clone()),
                    ds4_uniq: existing.as_ref().and_then(|e| e.ds4_uniq.clone()),
                    panel_color: Some(rgb),
                    last_fw: Some(last_fw),
                    last_dongle_fw: st_dongle_fw
                        .or_else(|| existing.as_ref().and_then(|e| e.last_dongle_fw.clone())),
                    gyro_bias_mlsb: existing.as_ref().and_then(|e| e.gyro_bias_mlsb),
                    notes: existing.as_ref().and_then(|e| e.notes.clone()),
                };
                fleet.upsert(entry)
            }) {
                app.set_rename_error_text(SharedString::from(err.to_string()));
                return;
            }
            {
                let mut snap = g.status_snapshot.lock().unwrap_or_else(|e| e.into_inner());
                if snap.connected && !snap.demo {
                    snap.alias = Some(clean_alias.clone());
                    snap.updated_at_epoch_ms = now_epoch_ms();
                }
            }
            app.set_rename_error_text(SharedString::from(""));
            app.set_rename_modal_open(false);
            g.push_status_to_ui(&app);
            app.set_last_op_error(false);
            app.set_last_op_text(SharedString::from(format!(
                "Saved controller profile '{clean_alias}'"
            )));
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_toggle_unverified_fw_writes(move || {
            let next = {
                let mut g = c.borrow_mut();
                g.fw_write_unlocked = !g.fw_write_unlocked;
                g.worker
                    .send(WorkerCmd::SetAllowUnverifiedFw(g.fw_write_unlocked));
                g.fw_write_unlocked
            };
            if let Some(app) = w.upgrade() {
                app.set_fw_write_unlocked(next);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_stick_select(move |s| {
            let mut g = c.borrow_mut();
            g.stick_selected = (s.clamp(0, 1)) as usize;
            g.active_stick_drag_pt = None;
            if let Some(app) = w.upgrade() {
                g.push_stick_config_to_ui(&app);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_stick_reset_stats(move || {
            let mut g = c.borrow_mut();
            if let Ok(mut live) = g.worker.live_arc().lock() {
                live.reset_trails_and_stats();
            }
            g.last_radar_key = None;
            g.last_kpi_trail = None;
            g.last_kpi_circ = None;
            g.last_hz_rounded = -1;
            g.last_poll_hz_pill = None;
            if let Some(app) = w.upgrade() {
                app.set_live_hz_text(SharedString::from("0 Hz"));
                app.set_poll_hz_pill(SharedString::from(format!("{POLLING_HZ} Hz")));
                g.render_radar_from_live(&app);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_stick_shape_changed(move |sh| {
            let mut g = c.borrow_mut();
            let idx = g.stick_selected.min(1);
            if let Some(cfg) = g.config.as_mut() {
                cfg.stick_curves[idx].shape = sh.clamp(0, 1) as u8;
            }
            if let Some(app) = w.upgrade() {
                g.push_stick_config_to_ui(&app);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_stick_dz_changed(move |field, val| {
            let v = val.clamp(0, 100) as u8;
            let mut g = c.borrow_mut();
            let idx = g.stick_selected.min(1);
            if let Some(cfg) = g.config.as_mut() {
                let p = &mut cfg.stick_curves[idx].points;
                match field {
                    0 => p.begin_deadzone = v,
                    1 => p.end_deadzone = v,
                    2 => p.begin_anti_deadzone = v,
                    3 => p.end_anti_deadzone = v,
                    _ => {}
                }
            }
            if let Some(app) = w.upgrade() {
                g.push_stick_config_to_ui(&app);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_stick_preset_selected(move |preset| {
            let mut g = c.borrow_mut();
            let idx = g.stick_selected.min(1);
            if let Some(cfg) = g.config.as_mut() {
                let sc = &mut cfg.stick_curves[idx];
                apply_curve_preset(
                    &mut sc.points,
                    &mut sc.curve_type,
                    &mut sc.curvature,
                    preset,
                );
            }
            if let Some(app) = w.upgrade() {
                g.push_stick_config_to_ui(&app);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_stick_curve_pointer(move |nx, ny, is_down| {
            let mut g = c.borrow_mut();
            let idx = g.stick_selected.min(1);
            let mut changed = false;
            let mut drag_pt = g.active_stick_drag_pt;
            if let Some(cfg) = g.config.as_mut() {
                let sc = &mut cfg.stick_curves[idx];
                if is_down || drag_pt.is_none() {
                    drag_pt = Some(nearest_control_point(&sc.points, nx, ny));
                }
                if let Some(pt_idx) = drag_pt {
                    changed =
                        move_control_point(&mut sc.points, &mut sc.curve_type, pt_idx, nx, ny);
                }
            }
            g.active_stick_drag_pt = drag_pt;
            if changed && let Some(app) = w.upgrade() {
                g.push_stick_config_to_ui(&app);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_stick_curvature_changed(move |val| {
            let v = val.clamp(0, 100) as u8;
            let mut g = c.borrow_mut();
            let idx = g.stick_selected.min(1);
            if let Some(cfg) = g.config.as_mut() {
                cfg.stick_curves[idx].curvature = v;
            }
            if let Some(app) = w.upgrade() {
                app.set_stick_curvature(i32::from(v));
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_stick_radar_resized(move |logical_px| {
            let Some(app) = w.upgrade() else {
                return;
            };
            let dpr = app.window().scale_factor().max(1.0);
            let phys = (logical_px * dpr).round().max(120.0) as u32;
            let mut g = c.borrow_mut();
            let resized = g.radar.as_mut().is_some_and(|r| r.resize(phys));
            if resized {
                g.last_seq = g.last_seq.wrapping_sub(1);
                g.last_radar_key = None;
                g.render_radar_from_live(&app);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_stick_curve_resized(move |lw, lh| {
            let Some(app) = w.upgrade() else {
                return;
            };
            let dpr = app.window().scale_factor().max(1.0);
            let pw = (lw * dpr).round().max(120.0) as u32;
            let ph = (lh * dpr).round().max(80.0) as u32;
            let mut g = c.borrow_mut();
            let resized = g
                .stick_curve_renderer
                .as_mut()
                .is_some_and(|r| r.resize(pw, ph));
            if resized {
                g.push_stick_config_to_ui(&app);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_stick_advanced_slider(move |field, val| {
            let v = val.clamp(0, 100) as u8;
            let mut g = c.borrow_mut();
            let idx = g.stick_selected.min(1);
            if let Some(cfg) = g.config.as_mut() {
                match field {
                    0 => cfg.stick_curves[idx].axis_ratio = v,
                    1 => cfg.stick_mappings[idx].angle = v,
                    2 => cfg.stick_mappings[idx].mouse_sens_x = v,
                    3 => cfg.stick_mappings[idx].mouse_sens_y = v,
                    _ => {}
                }
            }
            if let Some(app) = w.upgrade() {
                g.push_stick_config_to_ui(&app);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_stick_advanced_toggle(move |field, on| {
            let mut g = c.borrow_mut();
            let idx = g.stick_selected.min(1);
            if let Some(cfg) = g.config.as_mut() {
                let m = &mut cfg.stick_mappings[idx];
                match field {
                    0 => m.invert_x = on,
                    1 => m.invert_y = on,
                    2 => m.mouse_invert_x = on,
                    3 => m.mouse_invert_y = on,
                    _ => {}
                }
            }
            if let Some(app) = w.upgrade() {
                g.push_stick_config_to_ui(&app);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        ui.on_stick_apply(move || {
            let g = c.borrow();
            if let Some(cfg) = &g.config {
                let idx = g.stick_selected.min(1);
                g.worker.send(WorkerCmd::ApplyStick {
                    mapping: cfg.stick_mappings[idx],
                    curve: cfg.stick_curves[idx],
                });
            }
        });
    }

    // Trigger callbacks
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_trig_select(move |t| {
            let mut g = c.borrow_mut();
            g.trig_selected = (t.clamp(0, 1)) as usize;
            g.active_trig_drag_pt = None;
            if let Some(app) = w.upgrade() {
                g.push_trig_config_to_ui(&app);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_trig_dz_changed(move |field, val| {
            let v = val.clamp(0, 100) as u8;
            let mut g = c.borrow_mut();
            let idx = g.trig_selected.min(1);
            if let Some(cfg) = g.config.as_mut() {
                let p = &mut cfg.triggers[idx].points;
                match field {
                    0 => p.begin_deadzone = v,
                    1 => p.end_deadzone = v,
                    2 => p.begin_anti_deadzone = v,
                    3 => p.end_anti_deadzone = v,
                    _ => {}
                }
            }
            if let Some(app) = w.upgrade() {
                g.push_trig_config_to_ui(&app);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_trig_hair_mode_changed(move |m| {
            let mut g = c.borrow_mut();
            let idx = g.trig_selected.min(1);
            if let Some(cfg) = g.config.as_mut() {
                cfg.triggers[idx].hair_mode = m.clamp(0, 2) as u8;
            }
            if let Some(app) = w.upgrade() {
                g.push_trig_config_to_ui(&app);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_trig_hair_changed(move |field, val| {
            let v = val.clamp(0, 100) as u8;
            let mut g = c.borrow_mut();
            let idx = g.trig_selected.min(1);
            if let Some(cfg) = g.config.as_mut() {
                match field {
                    0 => cfg.triggers[idx].hair_begin = v,
                    1 => cfg.triggers[idx].hair_end = v,
                    _ => {}
                }
            }
            if let Some(app) = w.upgrade() {
                g.push_trig_config_to_ui(&app);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_trig_preset_selected(move |preset| {
            let mut g = c.borrow_mut();
            let idx = g.trig_selected.min(1);
            if let Some(cfg) = g.config.as_mut() {
                let tp = &mut cfg.triggers[idx];
                apply_curve_preset(
                    &mut tp.points,
                    &mut tp.curve_type,
                    &mut tp.curvature,
                    preset,
                );
            }
            if let Some(app) = w.upgrade() {
                g.push_trig_config_to_ui(&app);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_trig_curve_pointer(move |nx, ny, is_down| {
            let mut g = c.borrow_mut();
            let idx = g.trig_selected.min(1);
            let mut changed = false;
            let mut drag_pt = g.active_trig_drag_pt;
            if let Some(cfg) = g.config.as_mut() {
                let tp = &mut cfg.triggers[idx];
                if is_down || drag_pt.is_none() {
                    drag_pt = Some(nearest_control_point(&tp.points, nx, ny));
                }
                if let Some(pt_idx) = drag_pt {
                    changed =
                        move_control_point(&mut tp.points, &mut tp.curve_type, pt_idx, nx, ny);
                }
            }
            g.active_trig_drag_pt = drag_pt;
            if changed && let Some(app) = w.upgrade() {
                g.push_trig_config_to_ui(&app);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_trig_curvature_changed(move |val| {
            let v = val.clamp(0, 100) as u8;
            let mut g = c.borrow_mut();
            let idx = g.trig_selected.min(1);
            if let Some(cfg) = g.config.as_mut() {
                cfg.triggers[idx].curvature = v;
            }
            if let Some(app) = w.upgrade() {
                app.set_trig_curvature(i32::from(v));
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_trig_curve_resized(move |lw, lh| {
            let Some(app) = w.upgrade() else {
                return;
            };
            let dpr = app.window().scale_factor().max(1.0);
            let pw = (lw * dpr).round().max(120.0) as u32;
            let ph = (lh * dpr).round().max(80.0) as u32;
            let mut g = c.borrow_mut();
            let resized = g
                .trig_curve_renderer
                .as_mut()
                .is_some_and(|r| r.resize(pw, ph));
            if resized {
                g.push_trig_config_to_ui(&app);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        ui.on_trig_apply(move || {
            let g = c.borrow();
            if let Some(cfg) = &g.config {
                let idx = g.trig_selected.min(1);
                g.worker.send(WorkerCmd::ApplyTrigger(cfg.triggers[idx]));
            }
        });
    }

    // ---- Tab 0: 1. Buttons / D-pad / Macro callbacks ----
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_btn_toggle_live(move |on| {
            {
                let mut g = c.borrow_mut();
                g.btn_live_preview = on;
                if let Some(app) = w.upgrade() {
                    app.set_btn_live_preview(on);
                    g.sync_stream_lease(Some(&app));
                    if !on {
                        g.update_buttons_live_state(&app, None);
                    }
                }
            }
            UiController::sync_live_timer(&c, &w);
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_pad_builtin_ready(move |img, lw, lh| {
            let Some(app) = w.upgrade() else {
                return;
            };
            let dpr = app.window().scale_factor().max(1.0);
            let pw = (lw * dpr).round().clamp(240.0, PAD_DISPLAY_MAX_W as f32) as u32;
            let ph = (lh * dpr)
                .round()
                .clamp(150.0, ((PAD_DISPLAY_MAX_W * 16) / 25) as f32) as u32;
            let mut g = c.borrow_mut();
            g.pad_builtin_img = Some(img);
            g.rebuild_pad_base_image(&app, pw, ph);
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_pad_resized(move |lw, lh| {
            let Some(app) = w.upgrade() else {
                return;
            };
            let dpr = app.window().scale_factor().max(1.0);
            let pw = (lw * dpr).round().clamp(240.0, PAD_DISPLAY_MAX_W as f32) as u32;
            let ph = (lh * dpr)
                .round()
                .clamp(150.0, ((PAD_DISPLAY_MAX_W * 16) / 25) as f32) as u32;
            let c_inner = Rc::clone(&c);
            let w_inner = w.clone();
            let mut g = c.borrow_mut();
            g.pad_pending_size = Some((pw, ph));
            if g.pad_cached_size.is_none() {
                g.rebuild_pad_base_image(&app, pw, ph);
            } else {
                g.pad_resize_timer
                    .start(TimerMode::SingleShot, PAD_RESIZE_DEBOUNCE, move || {
                        let mut inner = c_inner.borrow_mut();
                        if let (Some((tw, th)), Some(app_now)) =
                            (inner.pad_pending_size.take(), w_inner.upgrade())
                        {
                            inner.rebuild_pad_base_image(&app_now, tw, th);
                        }
                    });
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_btn_select_key(move |id| {
            let mut g = c.borrow_mut();
            g.btn_selected_id = id.clamp(0, 0x2D) as u8;
            let mut slot_changed = false;
            if (g.btn_selected_id == KEY_L4 || g.btn_selected_id == KEY_R4)
                && g.macro_slot_key != g.btn_selected_id
            {
                g.macro_slot_key = g.btn_selected_id;
                slot_changed = true;
            }
            if let Some(app) = w.upgrade() {
                if slot_changed
                    && g.config
                        .as_ref()
                        .and_then(|cfg| cfg.macros.get(&g.macro_slot_key))
                        .is_none_or(Vec::is_empty)
                {
                    app.set_macro_trigger(1);
                    app.set_macro_loop(false);
                    app.set_macro_cycle_ms(0);
                }
                g.push_buttons_config_to_ui(&app, None);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_btn_map_mode_changed(move |mode| {
            let mut g = c.borrow_mut();
            let sel = g.btn_selected_id;
            if let Some(cfg) = g.config.as_mut()
                && let Some(km) = cfg.key_mappings.get_mut(&sel)
            {
                let m = mode.clamp(0, 4) as u8;
                km.mapping_type = m;
                match m {
                    0 => {
                        km.count = 0;
                        km.codes = [0; 4];
                    }
                    1 => {
                        km.count = 1;
                        km.codes = [sel, 0, 0, 0];
                    }
                    2 => {
                        km.count = 2;
                        km.codes = [0, 0x04, 0, 0]; // KB A
                    }
                    3 => {
                        km.count = 1;
                        km.codes = [0, 0, 0, 0x01]; // Mouse Left
                    }
                    4 => {
                        km.count = 1;
                        km.codes = [0, 0, 0, 0x10]; // Play/Pause
                    }
                    _ => {}
                }
            }
            if let Some(app) = w.upgrade() {
                g.push_buttons_config_to_ui(&app, None);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_btn_map_target_step(move |delta| {
            let mut g = c.borrow_mut();
            let sel = g.btn_selected_id;
            let mut changed = false;
            if let Some(cfg) = g.config.as_mut()
                && let Some(km) = cfg.key_mappings.get_mut(&sel)
            {
                changed = step_mapping_target(km, delta);
            }
            if changed && let Some(app) = w.upgrade() {
                g.push_buttons_config_to_ui(&app, None);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_btn_map_target_reset(move || {
            let mut g = c.borrow_mut();
            let sel = g.btn_selected_id;
            if let Some(cfg) = g.config.as_mut()
                && let Some(km) = cfg.key_mappings.get_mut(&sel)
            {
                km.mapping_type = MappingType::Gamepad as u8;
                km.count = 1;
                km.codes = [sel, 0, 0, 0];
                km.toggle = false;
                km.turbo_mode = 0;
                km.turbo_times = 1;
            }
            if let Some(app) = w.upgrade() {
                g.push_buttons_config_to_ui(&app, None);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_btn_map_kb_mod_changed(move |val| {
            let mut g = c.borrow_mut();
            let sel = g.btn_selected_id;
            if let Some(cfg) = g.config.as_mut()
                && let Some(km) = cfg.key_mappings.get_mut(&sel)
                && km.mapping_type == MappingType::Keyboard as u8
            {
                km.codes[0] = val.clamp(0, 255) as u8;
            }
            if let Some(app) = w.upgrade() {
                app.set_btn_map_kb_mod(val.clamp(0, 255));
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_btn_map_turbo_changed(move |val| {
            let hz = val.clamp(0, i32::from(TURBO_MAX_HZ)) as u8;
            let mut g = c.borrow_mut();
            let sel = g.btn_selected_id;
            if let Some(cfg) = g.config.as_mut()
                && let Some(km) = cfg.key_mappings.get_mut(&sel)
            {
                km.turbo_mode = turbo_mode_for_times(hz);
                km.turbo_times = if hz == 0 { 1 } else { hz };
            }
            if let Some(app) = w.upgrade() {
                g.push_buttons_config_to_ui(&app, None);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_btn_map_toggle_changed(move |on| {
            let mut g = c.borrow_mut();
            let sel = g.btn_selected_id;
            if let Some(cfg) = g.config.as_mut()
                && let Some(km) = cfg.key_mappings.get_mut(&sel)
            {
                km.toggle = on;
            }
            if let Some(app) = w.upgrade() {
                g.push_buttons_config_to_ui(&app, None);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        ui.on_btn_map_apply(move || {
            let g = c.borrow();
            let sel = g.btn_selected_id;
            if let Some(cfg) = &g.config
                && let Some(km) = cfg.key_mappings.get(&sel)
            {
                g.worker.send(WorkerCmd::ApplyKeyMapping(*km));
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_dpad_type_changed(move |t| {
            let mut g = c.borrow_mut();
            if let Some(cfg) = g.config.as_mut() {
                cfg.dpad.dpad_type = if t == 1 {
                    DpadType::FourWay as u8
                } else {
                    DpadType::EightWay as u8
                };
            }
            if let Some(app) = w.upgrade() {
                g.push_buttons_config_to_ui(&app, None);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_dpad_mode_changed(move |m| {
            let mut g = c.borrow_mut();
            if let Some(cfg) = g.config.as_mut() {
                cfg.dpad.mode = match m {
                    1 => DpadMode::SwapDpadToLeftStick,
                    2 => DpadMode::SwapDpadToRightStick,
                    3 => DpadMode::SwapLeftToRightStick,
                    _ => DpadMode::Off,
                } as u8;
            }
            if let Some(app) = w.upgrade() {
                g.push_buttons_config_to_ui(&app, None);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_dpad_layout_changed(move |l| {
            let mut g = c.borrow_mut();
            if let Some(cfg) = g.config.as_mut() {
                cfg.dpad.layout = if l == 2 {
                    DpadLayout::BayxSwitch
                } else {
                    DpadLayout::AbxyXbox
                };
            }
            if let Some(app) = w.upgrade() {
                g.push_buttons_config_to_ui(&app, None);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_dpad_smart_dock_changed(move |on| {
            let mut g = c.borrow_mut();
            if let Some(cfg) = g.config.as_mut() {
                cfg.dpad.smart_start_stop = on;
            }
            if let Some(app) = w.upgrade() {
                app.set_dpad_smart_dock(on);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_dpad_fast_trigger_changed(move |on| {
            let mut g = c.borrow_mut();
            if let Some(cfg) = g.config.as_mut() {
                cfg.dpad.fast_trigger = on;
            }
            if let Some(app) = w.upgrade() {
                app.set_dpad_fast_trigger(on);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        ui.on_dpad_apply(move || {
            let g = c.borrow();
            if let Some(cfg) = &g.config {
                g.worker.send(WorkerCmd::ApplyDpad(cfg.dpad));
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_macro_slot_changed(move |k| {
            let mut g = c.borrow_mut();
            let next_slot = if k == i32::from(KEY_R4) {
                KEY_R4
            } else {
                KEY_L4
            };
            let slot_changed = g.macro_slot_key != next_slot;
            g.macro_slot_key = next_slot;
            if let Some(app) = w.upgrade() {
                if slot_changed
                    && g.config
                        .as_ref()
                        .and_then(|cfg| cfg.macros.get(&next_slot))
                        .is_none_or(Vec::is_empty)
                {
                    app.set_macro_trigger(1);
                    app.set_macro_loop(false);
                    app.set_macro_cycle_ms(0);
                }
                g.push_buttons_config_to_ui(&app, None);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_macro_trigger_changed(move |t| {
            let trig = t.clamp(0, 3) as u8;
            let mut g = c.borrow_mut();
            let slot = g.macro_slot_key;
            if let Some(cfg) = g.config.as_mut()
                && let Some(steps) = cfg.macros.get_mut(&slot)
            {
                for s in steps.iter_mut() {
                    s.trigger = trig;
                }
            }
            if let Some(app) = w.upgrade() {
                app.set_macro_trigger(i32::from(trig));
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_macro_loop_changed(move |on| {
            let mut g = c.borrow_mut();
            let slot = g.macro_slot_key;
            if let Some(cfg) = g.config.as_mut()
                && let Some(steps) = cfg.macros.get_mut(&slot)
            {
                for s in steps.iter_mut() {
                    s.loop_enabled = on;
                }
            }
            if let Some(app) = w.upgrade() {
                app.set_macro_loop(on);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_macro_cycle_changed(move |ms| {
            let clamped = ms.clamp(0, 4000) as u32;
            let mut g = c.borrow_mut();
            let slot = g.macro_slot_key;
            if let Some(cfg) = g.config.as_mut()
                && let Some(steps) = cfg.macros.get_mut(&slot)
            {
                let tick = MacroTick::from_ms_rounded(clamped);
                for s in steps.iter_mut() {
                    s.loop_time = tick;
                }
            }
            if let Some(app) = w.upgrade() {
                app.set_macro_cycle_ms(clamped as i32);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_macro_new_btn_step(move |delta| {
            let mut g = c.borrow_mut();
            g.macro_new_btn_id = step_gamepad_id(g.macro_new_btn_id, delta);
            if let Some(app) = w.upgrade() {
                app.set_macro_new_btn_id(i32::from(g.macro_new_btn_id));
                app.set_macro_new_btn_label(SharedString::from(
                    button_name(g.macro_new_btn_id).unwrap_or("A"),
                ));
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_macro_new_start_changed(move |ms| {
            let v = ms.clamp(0, 2000) as u32;
            c.borrow_mut().macro_new_start_ms = v;
            if let Some(app) = w.upgrade() {
                app.set_macro_new_start_ms(v as i32);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_macro_new_dur_changed(move |ms| {
            let v = ms.clamp(8, 1000) as u32;
            c.borrow_mut().macro_new_dur_ms = v;
            if let Some(app) = w.upgrade() {
                app.set_macro_new_dur_ms(v as i32);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_macro_add_step(move || {
            let mut g = c.borrow_mut();
            let slot = g.macro_slot_key;
            let btn = g.macro_new_btn_id;
            let start_ms = g.macro_new_start_ms;
            let dur_ms = g.macro_new_dur_ms;
            let Some(app) = w.upgrade() else {
                return;
            };
            let trigger = app.get_macro_trigger().clamp(0, 3) as u8;
            let loop_en = app.get_macro_loop();
            let loop_time = MacroTick::from_ms_rounded(app.get_macro_cycle_ms().max(0) as u32);
            if let Some(cfg) = g.config.as_mut() {
                let steps = cfg.macros.entry(slot).or_default();
                if steps.len() < 32 {
                    steps.push(MacroStep {
                        key: slot,
                        index: steps.len() as u8,
                        trigger,
                        loop_enabled: loop_en,
                        loop_time,
                        mapping_type: MappingType::Gamepad as u8,
                        count: 1,
                        codes: [btn, 0, 0, 0],
                        start_time: MacroTick::from_ms_rounded(start_ms),
                        end_time: MacroTick::from_ms_rounded(start_ms.saturating_add(dur_ms)),
                    });
                }
            }
            g.push_buttons_config_to_ui(&app, None);
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_macro_remove_step(move |idx| {
            let mut g = c.borrow_mut();
            let slot = g.macro_slot_key;
            if let Some(cfg) = g.config.as_mut()
                && let Some(steps) = cfg.macros.get_mut(&slot)
                && idx >= 0
                && (idx as usize) < steps.len()
            {
                steps.remove(idx as usize);
                for (i, s) in steps.iter_mut().enumerate() {
                    s.index = i as u8;
                }
            }
            if let Some(app) = w.upgrade() {
                g.push_buttons_config_to_ui(&app, None);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_macro_clear(move || {
            let mut g = c.borrow_mut();
            let slot = g.macro_slot_key;
            if let Some(cfg) = g.config.as_mut() {
                cfg.macros.insert(slot, Vec::new());
            }
            g.worker.send(WorkerCmd::ClearMacro { key: slot });
            if let Some(app) = w.upgrade() {
                g.push_buttons_config_to_ui(&app, None);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        ui.on_macro_apply(move || {
            let g = c.borrow();
            let slot = g.macro_slot_key;
            if let Some(cfg) = &g.config {
                let steps = cfg.macros.get(&slot).cloned().unwrap_or_default();
                g.worker.send(WorkerCmd::ApplyMacro { key: slot, steps });
            }
        });
    }

    // ---- Tab 3: 4. Motion callbacks ----
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_motion_imu_resized(move |lw, lh| {
            let Some(app) = w.upgrade() else {
                return;
            };
            let dpr = app.window().scale_factor().max(1.0);
            let pw = (lw * dpr).round().max(240.0) as u32;
            let ph = (lh * dpr).round().max(160.0) as u32;
            let mut g = c.borrow_mut();
            if g.imu_renderer.is_none() {
                g.imu_renderer = ImuPlotRenderer::new(pw, ph);
                g.render_imu_from_live(&app);
            } else if g.imu_renderer.as_mut().is_some_and(|r| r.resize(pw, ph)) {
                g.render_imu_from_live(&app);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_motion_mode_changed(move |m| {
            let mut g = c.borrow_mut();
            if let Some(cfg) = g.config.as_mut() {
                cfg.motion_mapping.mode = m.clamp(0, 4) as u8;
            }
            if let Some(app) = w.upgrade() {
                g.push_motion_config_to_ui(&app);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_motion_sensor_type_changed(move |t| {
            let mut g = c.borrow_mut();
            if let Some(cfg) = g.config.as_mut() {
                cfg.motion_mapping.sensor_type = t.clamp(0, 1) as u8;
            }
            if let Some(app) = w.upgrade() {
                g.push_motion_config_to_ui(&app);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_motion_shooting_mode_changed(move |s| {
            let mut g = c.borrow_mut();
            if let Some(cfg) = g.config.as_mut() {
                cfg.motion_mapping.shooting_mode = s.clamp(0, 2) as u8;
            }
            if let Some(app) = w.upgrade() {
                g.push_motion_config_to_ui(&app);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_motion_trigger_mode_changed(move |t| {
            let mut g = c.borrow_mut();
            if let Some(cfg) = g.config.as_mut() {
                cfg.motion_mapping.trigger = t.clamp(0, 3) as u8;
            }
            if let Some(app) = w.upgrade() {
                g.push_motion_config_to_ui(&app);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_motion_key_step(move |delta| {
            let mut g = c.borrow_mut();
            if let Some(cfg) = g.config.as_mut() {
                cfg.motion_mapping.key = step_gamepad_id(cfg.motion_mapping.key, delta);
            }
            if let Some(app) = w.upgrade() {
                g.push_motion_config_to_ui(&app);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_motion_mapping_slider(move |field, val| {
            let v = val.clamp(0, 100) as u8;
            let mut g = c.borrow_mut();
            if let Some(cfg) = g.config.as_mut() {
                match field {
                    0 => cfg.motion_mapping.stick_sens_x = v,
                    1 => cfg.motion_mapping.stick_sens_y = v,
                    2 => cfg.motion_mapping.angle = v,
                    3 => cfg.motion_mapping.output_trigger_range = v,
                    4 => cfg.motion_curve.axis_ratio = v,
                    _ => {}
                }
            }
            if let Some(app) = w.upgrade() {
                g.push_motion_config_to_ui(&app);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_motion_invert_toggled(move |field, on| {
            let mut g = c.borrow_mut();
            if let Some(cfg) = g.config.as_mut() {
                match field {
                    0 => cfg.motion_mapping.invert_x = on,
                    1 => cfg.motion_mapping.invert_y = on,
                    _ => {}
                }
            }
            if let Some(app) = w.upgrade() {
                g.push_motion_config_to_ui(&app);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_motion_dz_changed(move |field, val| {
            let v = val.clamp(0, 100) as u8;
            let mut g = c.borrow_mut();
            if let Some(cfg) = g.config.as_mut() {
                let p = &mut cfg.motion_curve.points;
                match field {
                    0 => p.begin_deadzone = v.min(p.end_deadzone.saturating_sub(1)),
                    1 => p.end_deadzone = v.max(p.begin_deadzone.saturating_add(1)),
                    2 => p.begin_anti_deadzone = v.min(p.end_anti_deadzone.saturating_sub(1)),
                    3 => p.end_anti_deadzone = v.max(p.begin_anti_deadzone.saturating_add(1)),
                    _ => {}
                }
            }
            if let Some(app) = w.upgrade() {
                g.push_motion_config_to_ui(&app);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_motion_preset_selected(move |preset| {
            let mut g = c.borrow_mut();
            if let Some(cfg) = g.config.as_mut() {
                let mc = &mut cfg.motion_curve;
                apply_curve_preset(
                    &mut mc.points,
                    &mut mc.curve_type,
                    &mut mc.curvature,
                    preset,
                );
            }
            if let Some(app) = w.upgrade() {
                g.push_motion_config_to_ui(&app);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_motion_curve_pointer(move |nx, ny, is_down| {
            let mut g = c.borrow_mut();
            let mut changed = false;
            let mut drag_pt = g.active_motion_drag_pt;
            if let Some(cfg) = g.config.as_mut() {
                let mc = &mut cfg.motion_curve;
                if is_down || drag_pt.is_none() {
                    drag_pt = Some(nearest_control_point(&mc.points, nx, ny));
                }
                if let Some(pt_idx) = drag_pt {
                    changed =
                        move_control_point(&mut mc.points, &mut mc.curve_type, pt_idx, nx, ny);
                }
            }
            g.active_motion_drag_pt = drag_pt;
            if changed && let Some(app) = w.upgrade() {
                g.push_motion_config_to_ui(&app);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_motion_curvature_changed(move |val| {
            let v = val.clamp(0, 100) as u8;
            let mut g = c.borrow_mut();
            if let Some(cfg) = g.config.as_mut() {
                cfg.motion_curve.curvature = v;
            }
            if let Some(app) = w.upgrade() {
                app.set_motion_curvature(i32::from(v));
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_motion_curve_resized(move |lw, lh| {
            let Some(app) = w.upgrade() else {
                return;
            };
            let dpr = app.window().scale_factor().max(1.0);
            let pw = (lw * dpr).round().max(120.0) as u32;
            let ph = (lh * dpr).round().max(80.0) as u32;
            let mut g = c.borrow_mut();
            if g.motion_curve_renderer.is_none() {
                g.motion_curve_renderer = ResponseCurveRenderer::default_curve();
                if let Some(r) = g.motion_curve_renderer.as_mut() {
                    r.resize(pw, ph);
                }
                g.push_motion_config_to_ui(&app);
            } else if g
                .motion_curve_renderer
                .as_mut()
                .is_some_and(|r| r.resize(pw, ph))
            {
                g.push_motion_config_to_ui(&app);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        ui.on_motion_apply(move || {
            let g = c.borrow();
            if let Some(cfg) = &g.config {
                g.worker.send(WorkerCmd::ApplyMotion {
                    mapping: cfg.motion_mapping,
                    curve: cfg.motion_curve,
                });
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_motion_bias_calibrate(move || {
            let g = c.borrow();
            enum CalAction {
                Started,
                Cancelled,
                NoStream,
            }
            let action = {
                let Ok(mut live) = g.worker.live_arc().lock() else {
                    return;
                };
                if matches!(live.bias_cal.state(), BiasCalState::Sampling { .. }) {
                    live.bias_cal.cancel();
                    CalAction::Cancelled
                } else if !live.stream_active {
                    CalAction::NoStream
                } else {
                    live.bias_cal.start(DEFAULT_BIAS_SAMPLES);
                    CalAction::Started
                }
            };
            if let Some(app) = w.upgrade() {
                match action {
                    CalAction::Started => {
                        app.set_motion_bias_busy(true);
                        app.set_motion_bias_status_text(SharedString::from(format!(
                            "Sampling 0/{DEFAULT_BIAS_SAMPLES}… keep pad flat & still"
                        )));
                        app.set_last_op_error(false);
                        app.set_last_op_text(SharedString::from(
                            "Auto-zero started — keep controller flat on a level surface",
                        ));
                    }
                    CalAction::Cancelled => {
                        app.set_motion_bias_busy(false);
                        g.push_motion_bias_to_ui(&app);
                        app.set_last_op_error(false);
                        app.set_last_op_text(SharedString::from("Auto-zero cancelled"));
                    }
                    CalAction::NoStream => {
                        app.set_motion_bias_busy(false);
                        app.set_last_op_error(true);
                        app.set_last_op_text(SharedString::from(
                            "Auto-zero unavailable: live IMU stream is not active",
                        ));
                    }
                }
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_motion_bias_clear(move || {
            let mut g = c.borrow_mut();
            let save_err = if !g.demo
                && let Some(ref st) = g.status
            {
                let mac = st.device_info.mac;
                FleetRegistry::modify_default(|f| f.set_gyro_bias_for_mac(mac, None)).err()
            } else {
                None
            };
            if save_err.is_none() {
                g.active_gyro_bias = None;
            }
            if let Some(app) = w.upgrade() {
                g.push_motion_bias_to_ui(&app);
                if let Some(err) = save_err {
                    app.set_last_op_error(true);
                    app.set_last_op_text(SharedString::from(format!(
                        "Failed to clear gyro bias: {err}"
                    )));
                } else {
                    app.set_last_op_error(false);
                    app.set_last_op_text(SharedString::from("Cleared host-side gyro bias"));
                }
            }
        });
    }

    // ---- Tab 4: 5. Power & RGB callbacks ----
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_vib_changed(move |field, val| {
            let pct = Percent::new(val.clamp(0, 100) as u8).unwrap_or(Percent::ZERO);
            let mut g = c.borrow_mut();
            if let Some(cfg) = g.config.as_mut() {
                match field {
                    0 => cfg.vibrate.left_grip = pct,
                    1 => cfg.vibrate.right_grip = pct,
                    2 => cfg.vibrate.left_trigger_level = pct,
                    3 => cfg.vibrate.right_trigger_level = pct,
                    _ => {}
                }
            }
            if let Some(app) = w.upgrade() {
                g.push_power_rgb_config_to_ui(&app);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_vib_mode_changed(move |side, mode| {
            let m = mode.clamp(0, 2) as u8;
            let mut g = c.borrow_mut();
            if let Some(cfg) = g.config.as_mut() {
                if side == 0 {
                    cfg.vibrate.left_trigger_mode = m;
                } else {
                    cfg.vibrate.right_trigger_mode = m;
                }
            }
            if let Some(app) = w.upgrade() {
                g.push_power_rgb_config_to_ui(&app);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        ui.on_vib_apply(move || {
            let g = c.borrow();
            if let Some(cfg) = &g.config {
                g.worker.send(WorkerCmd::ApplyVibrate(cfg.vibrate));
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        ui.on_vib_test_pulse(move || {
            let g = c.borrow();
            if let Some(cfg) = &g.config {
                g.worker.send(WorkerCmd::TestPulse {
                    left: cfg.vibrate.left_grip.get(),
                    right: cfg.vibrate.right_grip.get(),
                });
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_light_mode_changed(move |m| {
            let mut g = c.borrow_mut();
            if let Some(cfg) = g.config.as_mut()
                && let Ok(mode) = LightMode::try_from_u8(m.clamp(0, 5) as u8)
            {
                cfg.light_param.mode = mode;
            }
            if let Some(app) = w.upgrade() {
                g.push_power_rgb_config_to_ui(&app);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_light_param_changed(move |field, val| {
            let pct = Percent::new(val.clamp(0, 100) as u8).unwrap_or(Percent::ZERO);
            let mut g = c.borrow_mut();
            if let Some(cfg) = g.config.as_mut() {
                if field == 0 {
                    cfg.light_param.brightness = pct;
                } else {
                    cfg.light_param.speed = pct;
                }
            }
            if let Some(app) = w.upgrade() {
                g.push_power_rgb_config_to_ui(&app);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        ui.on_light_param_apply(move || {
            let g = c.borrow();
            if let Some(cfg) = &g.config {
                g.worker.send(WorkerCmd::ApplyLightParam(cfg.light_param));
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_rgb_zone_selected(move |z| {
            let mut g = c.borrow_mut();
            g.rgb_zone_idx = z.clamp(0, 3) as usize;
            let max_leds = UI_ZONES[g.rgb_zone_idx].active_led_count();
            if g.rgb_led_idx >= max_leds {
                g.rgb_led_idx = 0;
            }
            if let Some(app) = w.upgrade() {
                g.push_power_rgb_config_to_ui(&app);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_rgb_led_selected(move |l| {
            let mut g = c.borrow_mut();
            let max_leds = UI_ZONES[g.rgb_zone_idx.min(3)].active_led_count();
            g.rgb_led_idx = (l.clamp(0, 3) as usize).min(max_leds.saturating_sub(1));
            if let Some(app) = w.upgrade() {
                g.push_power_rgb_config_to_ui(&app);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_rgb_hsv_changed(move |field, val| {
            let mut g = c.borrow_mut();
            let z = g.rgb_zone_idx.min(3);
            let l = g
                .rgb_led_idx
                .min(UI_ZONES[z].active_led_count().saturating_sub(1));
            if let Some(cfg) = g.config.as_mut() {
                let led = &mut cfg.light_colors[z].leds[l];
                match field {
                    0 => led.h = WireHue(val.clamp(0, 255) as u8),
                    1 => led.s = val.clamp(0, 100) as u8,
                    2 => led.v = val.clamp(0, 100) as u8,
                    _ => {}
                }
            }
            if let Some(app) = w.upgrade() {
                g.push_power_rgb_config_to_ui(&app);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        ui.on_rgb_zone_apply(move || {
            let g = c.borrow();
            let z = g.rgb_zone_idx.min(3);
            if let Some(cfg) = &g.config {
                g.worker
                    .send(WorkerCmd::ApplyLightColor(cfg.light_colors[z]));
            }
        });
    }

    // ---- Tab 5: 6. Tester & Tab 6: 7. Overview callbacks ----
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_tester_clear_log(move || {
            if let Ok(mut live) = c.borrow().worker.live_arc().lock() {
                live.raw_frames.clear();
            }
            if let Some(app) = w.upgrade() {
                app.set_raw_frames(ModelRc::new(VecModel::from(Vec::<SharedString>::new())));
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_overview_refresh_usb(move || {
            let mut g = c.borrow_mut();
            g.overview_usb = None;
            if let Some(app) = w.upgrade() {
                g.refresh_overview_usb_meta(&app);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_overview_reset_stats(move || {
            let mut g = c.borrow_mut();
            if let Ok(mut live) = g.worker.live_arc().lock() {
                live.reset_trails_and_stats();
            }
            g.clear_overview_caches();
            g.last_radar_key = None;
            g.last_kpi_pos = None;
            g.last_kpi_trail = None;
            g.last_kpi_circ = None;
            g.last_hz_rounded = -1;
            g.last_poll_hz_pill = None;
            if let Some(app) = w.upgrade() {
                app.set_live_hz_text(SharedString::from("0 Hz"));
                app.set_poll_hz_pill(SharedString::from(format!("{POLLING_HZ} Hz")));
                g.render_overview_from_live(&app);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_overview_toggle_pin(move || {
            let mut g = c.borrow_mut();
            if g.overview_pinned_baseline.is_some() {
                g.overview_pinned_baseline = None;
                g.overview_cache.invalidate_link();
                if let Some(app) = w.upgrade() {
                    g.push_overview_pin_state_to_ui(&app, None);
                    g.render_overview_from_live(&app);
                }
                return;
            }
            let conn = g
                .status
                .as_ref()
                .map_or(ConnectionKind::WiredUsbC, |st| st.connection);
            let snap = g.worker.live_arc().lock().ok().and_then(|live| {
                let active_len = live.diag_intervals.active_len();
                let stats = live.diag_intervals.summarize()?;
                if active_len < 8 {
                    return None;
                }
                let report = live.diag_intervals.link_quality(Some(stats));
                let active_hz = live
                    .diag_intervals
                    .active_hz()
                    .unwrap_or(stats.report_rate_hz as f32);
                Some((
                    PinnedOverviewBaseline::from_snapshot(conn, active_hz, &stats, report.grade),
                    stats,
                ))
            });
            if let Some((pin, stats)) = snap {
                g.overview_pinned_baseline = Some(pin);
                g.overview_cache.invalidate_link();
                if let Some(app) = w.upgrade() {
                    g.push_overview_pin_state_to_ui(&app, Some(&stats));
                    g.render_overview_from_live(&app);
                }
            } else if let Some(app) = w.upgrade() {
                app.set_last_op_error(false);
                app.set_last_op_text(SharedString::from(
                    "Collect at least 8 active samples before pinning baseline",
                ));
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_overview_radar_resized(move |logical_px| {
            let Some(app) = w.upgrade() else {
                return;
            };
            let phys = compute_overview_radar_phys_size(logical_px, app.window().scale_factor());
            let mut g = c.borrow_mut();
            g.overview_radar_logical_px = logical_px;
            let size_changed = g.overview_radar_phys_size != phys;
            g.overview_radar_phys_size = phys;
            let l_resized = g
                .overview_left_radar
                .as_mut()
                .is_some_and(|r| r.resize(phys));
            let r_resized = g
                .overview_right_radar
                .as_mut()
                .is_some_and(|r| r.resize(phys));
            if l_resized {
                g.last_overview_left_key = None;
            }
            if r_resized {
                g.last_overview_right_key = None;
            }
            if (size_changed || l_resized || r_resized) && g.active_tab == Tab::Overview {
                g.render_overview_from_live(&app);
            }
        });
    }

    // ---- Software Update callbacks ----
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_open_update_modal(move || {
            if let Some(app) = w.upgrade() {
                c.borrow().push_update_ui(&app);
                app.set_update_modal_open(true);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_update_dismiss_clicked(move || {
            let mut g = c.borrow_mut();
            g.update_dismissed_version = g
                .update_report
                .as_ref()
                .and_then(|r| r.latest_version.clone());
            if let Some(app) = w.upgrade() {
                g.push_update_ui(&app);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_update_auto_check_toggled(move |enabled| {
            let mut g = c.borrow_mut();
            if g.preview_update {
                g.update_auto_check = enabled;
                g.update_phase = UpdatePhase::Idle;
                g.update_phase_msg =
                    "Preview mode: auto-check toggle is not saved to disk.".to_owned();
                if let Some(app) = w.upgrade() {
                    g.push_update_ui(&app);
                }
                return;
            }
            let res = write_update_prefs_at(
                &default_prefs_path(),
                &UpdatePrefs {
                    auto_check: enabled,
                },
            );
            match res {
                Ok(()) => {
                    g.update_auto_check = enabled;
                    g.update_phase = UpdatePhase::Idle;
                    g.update_phase_msg = if enabled {
                        "Automatic startup update checks enabled.".to_owned()
                    } else {
                        "Automatic startup update checks disabled.".to_owned()
                    };
                }
                Err(err) => {
                    g.update_phase = UpdatePhase::Failed;
                    g.update_phase_msg = format!("Failed to save auto-check preference: {err}");
                }
            }
            if let Some(app) = w.upgrade() {
                g.push_update_ui(&app);
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_update_check_now_clicked(move || {
            let mut g = c.borrow_mut();
            if g.preview_update || g.update_phase.is_busy() {
                return;
            }
            g.update_dismissed_version = None;
            g.update_phase = UpdatePhase::Checking;
            g.update_phase_msg = "Checking GitHub Releases…".to_owned();
            if let Some(app) = w.upgrade() {
                g.push_update_ui(&app);
            }
            g.worker.send(WorkerCmd::CheckUpdate { force: true });
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_update_release_notes_clicked(move || {
            let url_opt = c
                .borrow()
                .update_report
                .as_ref()
                .and_then(|r| r.release_url.clone());
            if let Some(url) = url_opt
                && let Err(err) = open_release_notes_url(&url)
            {
                let mut g = c.borrow_mut();
                g.update_phase = UpdatePhase::Failed;
                g.update_phase_msg = err;
                if let Some(app) = w.upgrade() {
                    g.push_update_ui(&app);
                }
            }
        });
    }
    {
        let c = Rc::clone(&ctrl);
        let w = weak_for_wake.clone();
        ui.on_update_install_clicked(move || {
            let mut g = c.borrow_mut();
            if let Some(reason) = update_install_block_reason(
                g.update_report.as_ref(),
                g.preview_update,
                g.update_phase,
            ) {
                g.update_phase_msg = reason.to_owned();
                if let Some(app) = w.upgrade() {
                    g.push_update_ui(&app);
                }
                return;
            }
            g.update_phase = UpdatePhase::Installing;
            g.update_phase_msg = "Preparing verified update…".to_owned();
            if let Some(app) = w.upgrade() {
                g.push_update_ui(&app);
                app.set_update_modal_open(true);
            }
            g.worker.send(WorkerCmd::InstallUpdate {
                running_version: APP_VERSION.to_owned(),
            });
        });
    }

    // Schedule silent async update check ~2 s after window startup (0 ms startup overhead).
    if should_auto_check_on_start(
        demo,
        preview_update,
        ctrl.borrow().update_auto_check,
        is_update_disabled_by_env(),
    ) {
        let c = Rc::clone(&ctrl);
        ctrl.borrow().update_timer.start(
            TimerMode::SingleShot,
            Duration::from_secs(2),
            move || {
                let g = c.borrow();
                if !g.update_phase.is_busy() {
                    g.worker.send(WorkerCmd::CheckUpdate { force: false });
                }
            },
        );
    }

    // Drain any events emitted while constructing the window, then start the event loop.
    if ctrl.borrow_mut().drain_events(&ui) {
        UiController::sync_live_timer(&ctrl, &weak_for_wake);
    }
    ui.run()?;

    // Safety net after event loop exits (redundant with on_close_requested by design).
    EVENT_WAKE_FN.with(|slot| {
        *slot.borrow_mut() = None;
    });
    ctrl.borrow().pad_resize_timer.stop();
    ctrl.borrow().update_timer.stop();
    ctrl.borrow().live_timer.stop();
    ctrl.borrow_mut().worker.shutdown();
    let restart_bin = ctrl.borrow_mut().restart_target.take();
    // Release single-instance lock & socket BEFORE spawning the updated GUI instance.
    drop(_instance_guard);
    if let Some(bin) = restart_bin
        && let Err(err) = spawn_restart_gui(&bin, device_selector_for_restart.as_deref(), no_tray)
    {
        eprintln!("supernova-gui: failed to restart after update: {err}");
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::Cell;

    fn ensure_headless_platform() {
        let _ =
            slint::platform::set_platform(Box::new(i_slint_backend_testing::TestingBackend::new(
                i_slint_backend_testing::TestingBackendOptions {
                    mock_time: true,
                    threading: false,
                    ..Default::default()
                },
            )));
    }

    #[test]
    fn headless_app_window_bindings_and_callbacks() {
        let t0 = Instant::now();
        ensure_headless_platform();
        let ui = AppWindow::new().expect("headless AppWindow::new");
        assert_eq!(ui.get_active_tab(), 1); // starts on 2. Sticks

        // Exercise disconnect hint binding (DS4/Switch Pro hardware chord hint).
        ui.set_disconnect_reason(SharedString::from("No device"));
        ui.set_disconnect_hint(SharedString::from("Hold View (-) + Menu (+) for 2–3 s"));
        assert!(ui.get_disconnect_hint().contains("View (-) + Menu (+)"));

        // Switch across all 7 tabs and fire layout/callback wiring without Wayland.
        ui.set_connected(true);
        for tab in 0..7 {
            ui.set_active_tab(tab);
            assert_eq!(ui.get_active_tab(), tab);
        }

        let got_layout = Rc::new(Cell::new(0));
        let got_layout_c = Rc::clone(&got_layout);
        ui.on_dpad_layout_changed(move |l| got_layout_c.set(l));
        ui.invoke_dpad_layout_changed(2);
        assert_eq!(got_layout.get(), 2);

        let got_btn = Rc::new(Cell::new(-1));
        let got_btn_c = Rc::clone(&got_btn);
        ui.on_btn_select_key(move |id| got_btn_c.set(id));
        ui.invoke_btn_select_key(36); // L4
        assert_eq!(got_btn.get(), 36);

        assert!(
            t0.elapsed() < Duration::from_secs(2),
            "headless test took {:?}",
            t0.elapsed()
        );
    }

    #[test]
    fn motion_activation_key_distinguishes_unset_from_b_button() {
        assert_eq!(format_motion_activation_key(0, 0), "None (0x00)");
        assert_eq!(format_motion_activation_key(2, 0), "B (0x00)");
        assert_eq!(format_motion_activation_key(2, 5), "LT (0x05)");
    }

    #[test]
    fn motion_gyro_dps_normalizes_negative_zero() {
        assert_eq!(
            format_motion_gyro_dps([-0.0, -0.04, 0.049]),
            "+0.0, +0.0, +0.0 °/s"
        );
        assert_eq!(
            format_motion_gyro_dps([-0.05, 0.05, -12.3]),
            "-0.1, +0.1, -12.3 °/s"
        );
    }

    #[test]
    fn buttons_live_overlay_model_updates_in_place() {
        ensure_headless_platform();
        let ui = AppWindow::new().expect("headless AppWindow::new");
        let model: Rc<VecModel<ButtonOverlayState>> =
            Rc::new(VecModel::from(vec![ButtonOverlayState {
                id: 1,
                label: SharedString::from("A"),
                cx: 0.71,
                cy: 0.48,
                w: 0.044,
                h: 0.068,
                round: true,
                pressed: false,
                kind: 0,
            }]));
        ui.set_btn_overlays(ModelRc::from(Rc::clone(&model)));

        let live_a = LiveState {
            ls_x: 128,
            ls_y: 128,
            rs_x: 128,
            rs_y: 128,
            lt: 0,
            rt: 0,
            btn_b10: 1 << 1, // A pressed
            btn_b11: 0,
            btn_b12: 0,
            btn_b13: 0,
            btn_b14: 0,
            accel: [0; 3],
            gyro: [0; 3],
        };
        if let Some(mut row) = model.row_data(0) {
            row.pressed = is_button_pressed(row.id as u8, &live_a);
            model.set_row_data(0, row);
        }
        let ui_model = ui.get_btn_overlays();
        assert_eq!(ui_model.row_count(), 1);
        assert!(ui_model.row_data(0).is_some_and(|r| r.pressed));
        drop(ui_model);
        assert_eq!(Rc::strong_count(&model), 2); // UI still holds the same VecModel instance
    }

    #[test]
    fn should_ensure_tray_only_for_primary_live_gui_without_no_tray() {
        assert!(should_ensure_tray(true, false, false, false));
        assert!(!should_ensure_tray(false, false, false, false));
        assert!(!should_ensure_tray(true, true, false, false));
        assert!(!should_ensure_tray(true, false, true, false));
        assert!(!should_ensure_tray(true, false, false, true));
    }

    #[test]
    fn pad_tabs_slot_assignment_labels_and_theme_accent() {
        assert_eq!(assign_gui_slots(&[Some(2), None, Some(2)]), vec![2, 1, 3]);
        assert_eq!(
            assign_gui_slots(&[Some(0), Some(3), Some(4), Some(1), None]),
            vec![2, 3, 1, 1, 1]
        );
        assert_eq!(
            format_pad_tab_label(1, Some("PadAlpha")),
            "Pad 1 • PadAlpha"
        );
        assert_eq!(format_pad_tab_label(2, None), "Pad 2");
        assert_eq!(format_pad_tab_label(3, Some("   ")), "Pad 3");
        assert_eq!(
            format_fw_warning_for_pad(1, Some("PadAlpha"), "FW V1.1.9 is read-verified"),
            "Pad 1 (PadAlpha): FW V1.1.9 is read-verified"
        );
        assert_eq!(
            format_fw_warning_for_pad(2, None, "FW V1.1.9 is read-verified"),
            "Pad 2: FW V1.1.9 is read-verified"
        );
        assert_eq!(
            format_fw_warning_for_pad(3, Some("  "), "FW V1.1.9 is read-verified"),
            "Pad 3: FW V1.1.9 is read-verified"
        );
        assert_eq!(format_fw_warning_for_pad(1, None, ""), "");
        assert_eq!(
            format_switching_status_text("Pad 2 • PadBeta"),
            "Switching to Pad 2 • PadBeta…"
        );
        assert_eq!(format_switching_status_text("  "), "Switching controller…");
        assert_eq!(slot_accent_rgb(1), PROFILE_COLOR_PRESETS[0]);
        assert_eq!(slot_accent_rgb(2), PROFILE_COLOR_PRESETS[1]);
        assert_eq!(slot_accent_rgb(3), PROFILE_COLOR_PRESETS[2]);
        assert_eq!(slot_accent_rgb(0), PROFILE_COLOR_PRESETS[0]);
        assert_eq!(profile_color_index(PROFILE_COLOR_PRESETS[0]), 0);
        assert_eq!(profile_color_index(PROFILE_COLOR_PRESETS[1]), 1);
        assert_eq!(profile_color_index(PROFILE_COLOR_PRESETS[2]), 2);
        assert_eq!(profile_color_index(PROFILE_COLOR_PRESETS[3]), 3);
        assert_eq!(profile_color_index(PROFILE_COLOR_PRESETS[4]), 4);
        assert_eq!(profile_color_index([0, 0, 0]), 0);

        ensure_headless_platform();
        let ui = AppWindow::new().expect("headless AppWindow::new");
        apply_theme_accent(&ui, slot_accent_rgb(2));
        assert_eq!(
            ui.global::<Theme>().get_accent(),
            color_from_rgb(slot_accent_rgb(2), 0xFF)
        );
    }

    #[test]
    fn unified_envelope_window_fits_all_tabs_and_1440p() {
        ensure_headless_platform();
        let ui = AppWindow::new().expect("headless AppWindow::new");
        ui.show().expect("headless show");
        let logical = ui
            .window()
            .size()
            .to_logical(ui.window().scale_factor().max(1.0));
        assert_eq!((logical.width, logical.height), (1440.0, 860.0));
        assert!(
            logical.width >= 920.0 && logical.height >= 620.0,
            "unified size below min size"
        );
        assert!(
            logical.width <= 1600.0 && logical.height <= 900.0,
            "unified size must fit 1440p @ 1.5x safely"
        );

        ui.set_connected(true);
        ui.set_unsaved_changes(true);
        ui.set_update_banner_visible(true);
        ui.set_update_banner_text(SharedString::from("Update available: v0.5.0"));
        ui.set_pad_tabs(ModelRc::new(VecModel::from(vec![PadTabItem {
            slot: 1,
            label: SharedString::from("Pad 1 • Primary"),
            meta: SharedString::from("USB-C • V1.2.4"),
            accent: color_from_rgb(slot_accent_rgb(1), 0xFF),
            accent_soft: color_from_rgb(slot_accent_rgb(1), 0x29),
            fw_warn: false,
            active: true,
        }])));

        for (w, h) in [(920.0_f32, 620.0_f32), (1440.0_f32, 860.0_f32)] {
            ui.window().set_size(slint::LogicalSize::new(w, h));
            for tab in 0..7 {
                ui.set_active_tab(tab);
                ui.invoke_tab_changed(tab);
                let pill = find_elem(&ui, "app-version-pill");
                let tab7 = find_elem(&ui, "tab-overview-btn");
                let unsaved = find_elem(&ui, "ram-unsaved-pill");
                let banner = find_elem(&ui, "update-banner");
                let save_btn = find_elem(&ui, "header-save-btn");

                let pill_right = pill.absolute_position().x + pill.size().width;
                let tab7_right = tab7.absolute_position().x + tab7.size().width;
                let unsaved_left = unsaved.absolute_position().x;
                assert!(
                    pill_right <= w - 8.0,
                    "tab {tab} pill clips right edge at {w}x{h}: {pill_right}"
                );
                assert!(
                    unsaved_left - tab7_right >= 16.0,
                    "tab {tab} nav spacer < 16px at {w}x{h}"
                );
                assert!(
                    (banner.size().height - 34.0).abs() < 0.5,
                    "tab {tab} banner height wrong at {w}x{h}"
                );
                if w >= 1280.0 {
                    assert!(
                        save_btn.absolute_position().x + save_btn.size().width <= w + 0.5,
                        "tab {tab} header save button clips at {w}x{h}"
                    );
                }
            }
        }
    }

    fn apply_view_to_ui(ui: &AppWindow, view: &update_ui::UpdateUiView, preview: bool) {
        ui.set_app_version_pill_text(SharedString::from(view.pill_text.clone()));
        ui.set_update_pill_available(view.pill_update_available);
        ui.set_update_banner_visible(view.banner_visible);
        ui.set_update_banner_text(SharedString::from(view.banner_text.clone()));
        ui.set_update_preview_mode(preview);
        ui.set_update_current_version(SharedString::from(view.current_label.clone()));
        ui.set_update_latest_version(SharedString::from(view.latest_label.clone()));
        ui.set_update_origin_label(SharedString::from(view.origin_label.clone()));
        ui.set_update_status_text(SharedString::from(view.status_text.clone()));
        ui.set_update_status_error(view.status_is_error);
        ui.set_update_install_allowed(view.install_allowed);
        ui.set_update_install_btn_text(SharedString::from(view.install_btn_text.clone()));
        ui.set_update_release_url_allowed(view.release_url_allowed);
        let paths: Vec<SharedString> = view
            .preserved_paths
            .iter()
            .cloned()
            .map(SharedString::from)
            .collect();
        ui.set_update_preserved_paths(ModelRc::new(VecModel::from(paths)));
    }

    fn find_elem(ui: &AppWindow, id: &str) -> i_slint_backend_testing::ElementHandle {
        i_slint_backend_testing::ElementHandle::find_by_element_id(ui, &format!("AppWindow::{id}"))
            .next()
            .unwrap_or_else(|| panic!("missing element AppWindow::{id}"))
    }

    #[test]
    fn headless_update_geometry_at_min_and_default_sizes() {
        ensure_headless_platform();
        let ui = AppWindow::new().expect("headless AppWindow::new");
        let preview_report = build_preview_update_report(APP_VERSION);

        for (w, h) in [(920.0_f32, 620.0_f32), (1280.0_f32, 830.0_f32)] {
            ui.window().set_size(slint::LogicalSize::new(w, h));
            ui.set_connected(true);
            ui.set_unsaved_changes(true);

            // State A: no update available -> App v0.2.0 pill fits, banner absent.
            let idle = derive_update_ui_view(APP_VERSION, None, None, false, UpdatePhase::Idle, "");
            apply_view_to_ui(&ui, &idle, false);
            ui.set_update_modal_open(false);
            let pill = find_elem(&ui, "app-version-pill");
            let tab6 = find_elem(&ui, "tab-tester-btn");
            let tab7 = find_elem(&ui, "tab-overview-btn");
            let unsaved = find_elem(&ui, "ram-unsaved-pill");
            let pill_pos = pill.absolute_position();
            let pill_sz = pill.size();
            let tab6_right = tab6.absolute_position().x + tab6.size().width;
            let tab7_right = tab7.absolute_position().x + tab7.size().width;
            let unsaved_pos = unsaved.absolute_position();
            let unsaved_sz = unsaved.size();
            assert!(pill_sz.width > 0.0 && pill_sz.height > 0.0);
            assert!(
                pill_pos.x + pill_sz.width <= w - 8.0,
                "App version pill violates right padding at {w}x{h}: {} + {} > {}",
                pill_pos.x,
                pill_sz.width,
                w - 8.0
            );
            assert!(
                tab6_right <= tab7.absolute_position().x + 0.5,
                "6. Tester overlaps 7. Overview at {w}x{h}: {tab6_right} > {}",
                tab7.absolute_position().x
            );
            assert!(
                unsaved_pos.x - tab7_right >= 16.0,
                "7. Overview spacer gap < 16px at {w}x{h}: {} - {tab7_right} < 16.0",
                unsaved_pos.x
            );
            assert!(
                unsaved_pos.x + unsaved_sz.width <= pill_pos.x + 0.5,
                "RAM unsaved pill overlaps App version pill at {w}x{h}"
            );
            assert!(
                i_slint_backend_testing::ElementHandle::find_by_element_id(
                    &ui,
                    "AppWindow::update-banner"
                )
                .next()
                .is_none(),
                "banner must not be mounted when no update is available"
            );

            // State B: preview update available -> ▲ v0.4.0 pill + 34px banner + controls fit.
            let view = derive_update_ui_view(
                APP_VERSION,
                Some(&preview_report),
                None,
                true,
                UpdatePhase::Idle,
                "",
            );
            apply_view_to_ui(&ui, &view, true);
            let pill = find_elem(&ui, "app-version-pill");
            let tab7 = find_elem(&ui, "tab-overview-btn");
            let unsaved = find_elem(&ui, "ram-unsaved-pill");
            let banner = find_elem(&ui, "update-banner");
            let dismiss_btn = find_elem(&ui, "update-banner-dismiss-btn");
            let details_btn = find_elem(&ui, "update-banner-details-btn");
            let install_btn = find_elem(&ui, "update-banner-install-btn");
            let pill_pos = pill.absolute_position();
            let pill_sz = pill.size();
            let tab7_right = tab7.absolute_position().x + tab7.size().width;
            let unsaved_pos = unsaved.absolute_position();
            assert!(
                pill_pos.x + pill_sz.width <= w - 8.0,
                "update pill violates right padding at {w}x{h}: {} + {} > {}",
                pill_pos.x,
                pill_sz.width,
                w - 8.0
            );
            assert!(
                unsaved_pos.x - tab7_right >= 16.0,
                "update state 7. Overview spacer gap < 16px at {w}x{h}: {} - {tab7_right} < 16.0",
                unsaved_pos.x
            );
            assert!(
                (banner.size().height - 34.0).abs() < 0.5,
                "banner height must be 34px, got {}",
                banner.size().height
            );
            for (name, el) in [
                ("details", &details_btn),
                ("install", &install_btn),
                ("dismiss", &dismiss_btn),
            ] {
                let p = el.absolute_position();
                let s = el.size();
                assert!(
                    s.width > 0.0 && s.height > 0.0,
                    "{name} zero-sized at {w}x{h}"
                );
                assert!(
                    p.x + s.width <= w + 0.5,
                    "{name} clips right edge at {w}x{h}: {} + {} > {w}",
                    p.x,
                    s.width
                );
            }
            assert!(
                details_btn.absolute_position().x + details_btn.size().width
                    <= install_btn.absolute_position().x + 0.5,
                "details overlaps install at {w}x{h}"
            );
            assert!(
                install_btn.absolute_position().x + install_btn.size().width
                    <= dismiss_btn.absolute_position().x + 0.5,
                "install overlaps dismiss at {w}x{h}"
            );

            // State C: disconnected + update available -> banner stays visible & in-bounds.
            ui.set_connected(false);
            ui.set_disconnect_reason(SharedString::from("No controller"));
            let banner_disc = find_elem(&ui, "update-banner");
            assert!(banner_disc.size().height >= 33.5);

            // State D: Update modal fits completely inside the window.
            ui.set_update_modal_open(true);
            let modal = find_elem(&ui, "update-modal");
            let mp = modal.absolute_position();
            let ms = modal.size();
            assert!(ms.width > 0.0 && ms.height > 0.0);
            assert!(mp.x >= 0.0 && mp.y >= 0.0);
            assert!(
                mp.x + ms.width <= w + 0.5 && mp.y + ms.height <= h + 0.5,
                "update modal overflows {w}x{h}: ({}, {}) + ({}, {})",
                mp.x,
                mp.y,
                ms.width,
                ms.height
            );
            if w >= 1280.0 {
                let save_btn = find_elem(&ui, "header-save-btn");
                assert!(
                    save_btn.absolute_position().x + save_btn.size().width <= w + 0.5,
                    "header Save button clips right edge at {w}x{h}"
                );
            }
        }
    }

    #[test]
    fn headless_tester_columns_stay_fixed_on_live_updates() {
        use i_slint_backend_testing::ElementRoot as _;
        use std::collections::HashMap;
        use std::ops::ControlFlow;

        let t0 = Instant::now();
        ensure_headless_platform();
        let ui = AppWindow::new().expect("headless AppWindow::new");
        ui.set_connected(true);
        ui.set_active_tab(5);

        let mut handles: HashMap<&'static str, i_slint_backend_testing::ElementHandle> =
            HashMap::with_capacity(2);
        ui.root_element().visit_descendants(|el| {
            if let Some(id) = el.id()
                && let Some(short) = id.as_str().strip_prefix("TabTester::")
                && matches!(short, "tester-buttons-card" | "tester-analog-card")
            {
                let key = if short == "tester-buttons-card" {
                    "tester-buttons-card"
                } else {
                    "tester-analog-card"
                };
                handles.entry(key).or_insert(el);
                if handles.len() == 2 {
                    return ControlFlow::Break(());
                }
            }
            ControlFlow::Continue(())
        });
        let btn_el = handles
            .get("tester-buttons-card")
            .expect("tester-buttons-card");
        let ana_el = handles
            .get("tester-analog-card")
            .expect("tester-analog-card");

        for (w, h) in [(920.0_f32, 620.0_f32), (1280.0_f32, 830.0_f32)] {
            ui.window().set_size(slint::LogicalSize::new(w, h));
            ui.set_accel_text(SharedString::from("0, 0, 0"));
            ui.set_gyro_text(SharedString::from("0, 0, 0"));
            ui.set_pressed_buttons_text(SharedString::from("None"));
            let tb_short = (btn_el.absolute_position().x, btn_el.size().width);
            let ta_short = (ana_el.absolute_position().x, ana_el.size().width);

            ui.set_accel_text(SharedString::from("-32768, -16330, 32767"));
            ui.set_gyro_text(SharedString::from("-12450, 8820, -6410"));
            ui.set_pressed_buttons_text(SharedString::from(
                "A  +  B  +  X  +  Y  +  LB  +  RB  +  L4  +  R4",
            ));
            let tb_long = (btn_el.absolute_position().x, btn_el.size().width);
            let ta_long = (ana_el.absolute_position().x, ana_el.size().width);
            assert!(
                (tb_short.0 - tb_long.0).abs() < 0.5
                    && (tb_short.1 - tb_long.1).abs() < 0.5
                    && (ta_short.0 - ta_long.0).abs() < 0.5
                    && (ta_short.1 - ta_long.1).abs() < 0.5,
                "TabTester cards shifted at {w}x{h}: btn {:?}->{:?}, analog {:?}->{:?}",
                tb_short,
                tb_long,
                ta_short,
                ta_long
            );
        }
        assert!(
            t0.elapsed() < Duration::from_secs(2),
            "headless tester column test exceeded 2 s: {:?}",
            t0.elapsed()
        );
    }

    #[test]
    fn headless_overview_bento_geometry_and_callbacks() {
        use i_slint_backend_testing::ElementRoot as _;
        use std::collections::HashMap;
        use std::ops::ControlFlow;

        let t0 = Instant::now();
        ensure_headless_platform();
        let ui = AppWindow::new().expect("headless AppWindow::new");
        ui.set_connected(true);
        ui.set_pad_tabs(ModelRc::new(VecModel::from(vec![
            PadTabItem {
                slot: 1,
                label: SharedString::from("Pad 1 • Primary"),
                meta: SharedString::from("USB-C • V1.2.4"),
                accent: color_from_rgb(slot_accent_rgb(1), 0xFF),
                accent_soft: color_from_rgb(slot_accent_rgb(1), 0x29),
                fw_warn: false,
                active: true,
            },
            PadTabItem {
                slot: 2,
                label: SharedString::from("Pad 2 • Spare"),
                meta: SharedString::from("Dongle • V1.2.4"),
                accent: color_from_rgb(slot_accent_rgb(2), 0xFF),
                accent_soft: color_from_rgb(slot_accent_rgb(2), 0x29),
                fw_warn: false,
                active: false,
            },
        ])));
        ui.set_update_banner_visible(true);
        ui.set_update_banner_text(SharedString::from("Update available: v0.5.0"));
        ui.set_active_tab(6);
        ui.window().set_size(slint::LogicalSize::new(1280.0, 830.0));

        let radar_cb_hits = Rc::new(Cell::new(0_u32));
        let last_radar_logical = Rc::new(Cell::new(0.0_f32));
        let radar_cb_c = Rc::clone(&radar_cb_hits);
        let radar_l_c = Rc::clone(&last_radar_logical);
        ui.on_overview_radar_resized(move |logical_px| {
            radar_cb_c.set(radar_cb_c.get() + 1);
            radar_l_c.set(logical_px);
        });

        let wanted_ids = [
            "overview-scroll",
            "overview-content",
            "dual-radar-card",
            "usb-meta-card",
            "layout-rumble-card",
            "raw-axes-card",
            "raw-axes-col",
            "pressed-buttons-col",
            "overview-ls-radar",
            "overview-rs-radar",
            "pin-baseline-btn",
            "refresh-usb-btn",
            "reset-stats-btn",
            "kpi-polling-tile",
            "kpi-delay-tile",
            "kpi-jitter-tile",
            "kpi-samples-tile",
        ];
        let mut handles: HashMap<&'static str, i_slint_backend_testing::ElementHandle> =
            HashMap::with_capacity(wanted_ids.len());
        ui.root_element().visit_descendants(|el| {
            if let Some(id) = el.id()
                && let Some(short) = id.as_str().strip_prefix("TabOverview::")
                && let Some(&key) = wanted_ids.iter().find(|&&w| w == short)
                && !handles.contains_key(key)
            {
                handles.insert(key, el);
                if handles.len() == wanted_ids.len() {
                    return ControlFlow::Break(());
                }
            }
            ControlFlow::Continue(())
        });
        for &key in &wanted_ids {
            assert!(handles.contains_key(key), "missing TabOverview::{key}");
        }
        let rect = |key: &str| -> (f32, f32, f32, f32) {
            let el = &handles[key];
            let p = el.absolute_position();
            let s = el.size();
            assert!(s.width > 0.0 && s.height > 0.0, "{key} zero-sized: {s:?}");
            (p.x, p.y, p.x + s.width, p.y + s.height)
        };

        let kpi_ids = [
            "kpi-polling-tile",
            "kpi-delay-tile",
            "kpi-jitter-tile",
            "kpi-samples-tile",
        ];

        // Verify worst-case vertical stack (pad-tabs 34px + update-banner 34px) at 1280x830 and 920x620.
        let cases = [(1280.0_f32, 830.0_f32, false), (920.0_f32, 620.0_f32, true)];
        for (idx, (w, h, resize_needed)) in cases.into_iter().enumerate() {
            if idx > 0 {
                ui.set_overview_scroll_y(0.0);
            }
            if resize_needed {
                ui.window().set_size(slint::LogicalSize::new(w, h));
            }
            let (scroll_l, scroll_t, scroll_r, scroll_b) = rect("overview-scroll");
            let (content_l, content_t, content_r, content_b) = rect("overview-content");
            let (radar_l, radar_t, radar_r, _) = rect("dual-radar-card");
            let (usb_l, usb_t, usb_r, usb_b) = rect("usb-meta-card");
            let (lay_l, lay_t, lay_r, _) = rect("layout-rumble-card");

            let bottom_limit = h - 28.0 + 0.5;
            assert!(
                scroll_l >= 0.0 && scroll_t >= 0.0 && scroll_r <= w + 0.5,
                "overview-scroll out of horizontal/top bounds at {w}x{h}"
            );
            assert!(
                scroll_b <= bottom_limit,
                "overview-scroll overflows footer at {w}x{h}: {scroll_b} > {bottom_limit}"
            );
            assert!(
                content_l >= scroll_l - 0.5 && content_r <= scroll_r + 0.5,
                "overview-content exceeds scroll horizontal bounds at {w}x{h}: content=[{content_l}, {content_r}] vs scroll=[{scroll_l}, {scroll_r}]"
            );
            assert!(
                content_t >= scroll_t - 0.5,
                "overview-content top above scroll top at {w}x{h}: content_t={content_t} < scroll_t={scroll_t}"
            );

            // Dual radar Image elements stay square within [132, 220] logical px.
            let (ls_l, ls_t, ls_r, ls_b) = rect("overview-ls-radar");
            let (rs_l, rs_t, rs_r, rs_b) = rect("overview-rs-radar");
            let ls_w = ls_r - ls_l;
            let ls_h = ls_b - ls_t;
            let rs_w = rs_r - rs_l;
            let rs_h = rs_b - rs_t;
            assert!(
                (ls_w - ls_h).abs() < 0.5 && (131.5..=220.5).contains(&ls_w),
                "LS radar non-square or out of range at {w}x{h}: {ls_w}x{ls_h}"
            );
            assert!(
                (rs_w - rs_h).abs() < 0.5 && (ls_w - rs_w).abs() < 0.5,
                "RS radar mismatch at {w}x{h}: {rs_w}x{rs_h} vs {ls_w}x{ls_h}"
            );

            // Header action buttons (Pin Baseline, Refresh USB, Reset Stats) must fit inside width.
            for btn_id in ["pin-baseline-btn", "refresh-usb-btn", "reset-stats-btn"] {
                let (_, _, btn_r, _) = rect(btn_id);
                assert!(
                    btn_r <= w + 0.5,
                    "{btn_id} clips right edge at {w}x{h}: {btn_r} > {w}"
                );
            }

            // Scroll to bottom when viewport is smaller than content (e.g. 920x620) so Row 3 is visible.
            let overflow = ((content_b - content_t) - (scroll_b - scroll_t)).max(0.0);
            if h >= 830.0 {
                assert!(
                    overflow <= 0.5,
                    "Overview unexpectedly requires scrolling at {w}x{h}: overflow={overflow}"
                );
            }
            if overflow > 0.5 {
                ui.set_overview_scroll_y(-overflow);
            }
            let (_, radar_t_scrolled, _, radar_b_scrolled) = rect("dual-radar-card");
            let (_, _, _, lay_b_scrolled) = rect("layout-rumble-card");
            let (raw_l, raw_t, raw_r, raw_b) = rect("raw-axes-card");

            // Horizontal bounds and non-overlapping column/row invariants at all sizes.
            for (name, l, t, r) in [
                ("dual-radar-card", radar_l, radar_t, radar_r),
                ("usb-meta-card", usb_l, usb_t, usb_r),
                ("layout-rumble-card", lay_l, lay_t, lay_r),
                ("raw-axes-card", raw_l, raw_t, raw_r),
            ] {
                assert!(
                    l >= 0.0 && (t >= 0.0 || overflow > 0.5) && r <= w + 0.5,
                    "{name} out of horizontal/top bounds at {w}x{h}: l={l}, t={t}, r={r}"
                );
            }
            assert!(
                radar_r <= usb_l + 0.5 && radar_r <= lay_l + 0.5,
                "dual-radar-card overlaps right column at {w}x{h}: {radar_r} > ({usb_l}, {lay_l})"
            );
            assert!(
                usb_b <= lay_t + 0.5,
                "usb-meta-card overlaps layout-rumble-card at {w}x{h}: {usb_b} > {lay_t}"
            );
            assert!(
                radar_b_scrolled <= raw_t + 0.5 && lay_b_scrolled <= raw_t + 0.5,
                "Row 2 overlaps raw-axes-card at {w}x{h}: ({radar_b_scrolled}, {lay_b_scrolled}) > {raw_t} (radar_t_scrolled={radar_t_scrolled})"
            );
            assert!(
                raw_b <= bottom_limit,
                "raw-axes-card clips footer at {w}x{h}: {raw_b} > {bottom_limit}"
            );

            if idx == 1 {
                // Overview raw-axes / pressed-buttons columns must not shift on live text changes (already scrolled).
                ui.set_accel_text(SharedString::from("0, 0, 0"));
                ui.set_gyro_text(SharedString::from("0, 0, 0"));
                ui.set_pressed_buttons_text(SharedString::from("None"));
                let raw_short = {
                    let (l, _, r, _) = rect("raw-axes-col");
                    (l, r - l)
                };
                let btn_short = {
                    let (l, _, r, _) = rect("pressed-buttons-col");
                    (l, r - l)
                };
                ui.set_accel_text(SharedString::from("-32768, -16330, 32767"));
                ui.set_gyro_text(SharedString::from("-12450, 8820, -6410"));
                ui.set_pressed_buttons_text(SharedString::from(
                    "A  +  B  +  X  +  Y  +  LB  +  RB  +  L4  +  R4",
                ));
                let raw_long = {
                    let (l, _, r, _) = rect("raw-axes-col");
                    (l, r - l)
                };
                let btn_long = {
                    let (l, _, r, _) = rect("pressed-buttons-col");
                    (l, r - l)
                };
                assert!(
                    (raw_short.0 - raw_long.0).abs() < 0.5
                        && (raw_short.1 - raw_long.1).abs() < 0.5
                        && (btn_short.0 - btn_long.0).abs() < 0.5
                        && (btn_short.1 - btn_long.1).abs() < 0.5,
                    "Overview raw/pressed columns shifted at {w}x{h}: raw {:?}->{:?}, btn {:?}->{:?}",
                    raw_short,
                    raw_long,
                    btn_short,
                    btn_long
                );

                // KPI tiles must keep strictly invariant equal widths across short vs long values.
                ui.set_overview_scroll_y(0.0);
                ui.set_live_hz_text(SharedString::from("9 Hz"));
                ui.set_overview_endpoint_max_short(SharedString::from("EP cap: —"));
                ui.set_overview_delay_value(SharedString::from("—"));
                ui.set_overview_delay_sub(SharedString::from("Wait"));
                ui.set_overview_jitter_value(SharedString::from("0 µs"));
                ui.set_overview_jitter_sub(SharedString::from("ring 0/256"));
                ui.set_total_samples_text(SharedString::from("1"));
                ui.set_overview_samples_sub(SharedString::from("live"));
                let short_rects: Vec<(f32, f32)> = kpi_ids
                    .iter()
                    .map(|id| {
                        let (l, _, r, _) = rect(id);
                        (l, r - l)
                    })
                    .collect();

                ui.set_live_hz_text(SharedString::from("125 Hz"));
                ui.set_overview_endpoint_max_short(SharedString::from("EP cap: 1000 Hz"));
                ui.set_overview_delay_value(SharedString::from("10.0 / 10.1 ms"));
                ui.set_overview_delay_sub(SharedString::from("p99 14.0 • tail +4.0 • max 16.0 ms"));
                ui.set_overview_jitter_value(SharedString::from("1877 µs"));
                ui.set_overview_jitter_sub(SharedString::from("ring 256/256 • miss 12 • burst 3"));
                ui.set_total_samples_text(SharedString::from("14977"));
                ui.set_overview_samples_sub(SharedString::from(
                    "0x0A/0x03 • idle (~10 Hz) • gaps 99",
                ));
                let long_rects: Vec<(f32, f32)> = kpi_ids
                    .iter()
                    .map(|id| {
                        let (l, _, r, _) = rect(id);
                        (l, r - l)
                    })
                    .collect();

                for (i, id) in kpi_ids.iter().enumerate() {
                    assert!(
                        (short_rects[i].0 - long_rects[i].0).abs() < 0.5
                            && (short_rects[i].1 - long_rects[i].1).abs() < 0.5,
                        "{id} shifted/resized at {w}x{h}: {:?} -> {:?}",
                        short_rects[i],
                        long_rects[i]
                    );
                    assert!(
                        (long_rects[i].1 - long_rects[0].1).abs() < 1.0,
                        "{id} width unequal to polling tile at {w}x{h}: {} vs {}",
                        long_rects[i].1,
                        long_rects[0].1
                    );
                }
            }
        }

        let refresh_hits = Rc::new(Cell::new(0));
        let reset_hits = Rc::new(Cell::new(0));
        let pin_hits = Rc::new(Cell::new(0));
        let rf_c = Rc::clone(&refresh_hits);
        let rs_c = Rc::clone(&reset_hits);
        let pin_c = Rc::clone(&pin_hits);
        ui.on_overview_refresh_usb(move || rf_c.set(rf_c.get() + 1));
        ui.on_overview_reset_stats(move || rs_c.set(rs_c.get() + 1));
        ui.on_overview_toggle_pin(move || pin_c.set(pin_c.get() + 1));
        ui.invoke_overview_refresh_usb();
        ui.invoke_overview_reset_stats();
        ui.invoke_overview_toggle_pin();
        assert_eq!(refresh_hits.get(), 1);
        assert_eq!(reset_hits.get(), 1);
        assert_eq!(pin_hits.get(), 1);

        assert!(radar_cb_hits.get() >= 1);
        assert!(last_radar_logical.get() >= 132.0);
        assert!(
            t0.elapsed() < Duration::from_secs(2),
            "headless overview geometry test exceeded 2 s: {:?}",
            t0.elapsed()
        );
    }

    #[test]
    fn headless_overview_bento_without_banner_geometry() {
        use i_slint_backend_testing::ElementRoot as _;
        use std::collections::HashMap;
        use std::ops::ControlFlow;

        let t0 = Instant::now();
        ensure_headless_platform();
        let ui = AppWindow::new().expect("headless AppWindow::new");
        ui.set_connected(true);
        ui.set_pad_tabs(ModelRc::new(VecModel::from(vec![PadTabItem {
            slot: 1,
            label: SharedString::from("Pad 1 • Primary"),
            meta: SharedString::from("USB-C • V1.2.4"),
            accent: color_from_rgb(slot_accent_rgb(1), 0xFF),
            accent_soft: color_from_rgb(slot_accent_rgb(1), 0x29),
            fw_warn: false,
            active: true,
        }])));
        ui.set_update_banner_visible(false);
        ui.set_active_tab(6);
        ui.window().set_size(slint::LogicalSize::new(1280.0, 830.0));

        let wanted = [
            "overview-scroll",
            "overview-content",
            "dual-radar-card",
            "layout-rumble-card",
            "raw-axes-card",
        ];
        let mut handles: HashMap<&'static str, i_slint_backend_testing::ElementHandle> =
            HashMap::with_capacity(wanted.len());
        ui.root_element().visit_descendants(|el| {
            if let Some(id) = el.id()
                && let Some(short) = id.as_str().strip_prefix("TabOverview::")
                && let Some(&key) = wanted.iter().find(|&&w| w == short)
                && !handles.contains_key(key)
            {
                handles.insert(key, el);
                if handles.len() == wanted.len() {
                    return ControlFlow::Break(());
                }
            }
            ControlFlow::Continue(())
        });
        let rect = |key: &str| {
            let el = &handles[key];
            let p = el.absolute_position();
            let s = el.size();
            (p.x, p.y, p.x + s.width, p.y + s.height)
        };

        for (idx, (w, h)) in [(1280.0_f32, 830.0_f32), (920.0_f32, 620.0_f32)]
            .into_iter()
            .enumerate()
        {
            if idx > 0 {
                ui.set_overview_scroll_y(0.0);
                ui.window().set_size(slint::LogicalSize::new(w, h));
            }
            let (_, scroll_t, scroll_r, scroll_b) = rect("overview-scroll");
            let (_, content_t, content_r, content_b) = rect("overview-content");
            let bottom_limit = h - 28.0 + 0.5;
            assert!(scroll_b <= bottom_limit);
            assert!(content_r <= scroll_r + 0.5);
            let overflow = ((content_b - content_t) - (scroll_b - scroll_t)).max(0.0);
            if h >= 830.0 {
                assert!(overflow <= 0.5, "unexpected scroll at {w}x{h}");
            }
            if overflow > 0.5 {
                ui.set_overview_scroll_y(-overflow);
            }
            let (_, _, _, radar_b) = rect("dual-radar-card");
            let (_, _, _, lay_b) = rect("layout-rumble-card");
            let (_, raw_t, raw_r, raw_b) = rect("raw-axes-card");
            assert!(raw_r <= w + 0.5 && radar_b <= raw_t + 0.5 && lay_b <= raw_t + 0.5);
            assert!(raw_b <= bottom_limit);
        }
        assert!(
            t0.elapsed() < Duration::from_secs(2),
            "headless overview no-banner test exceeded 2 s: {:?}",
            t0.elapsed()
        );
    }

    #[test]
    fn headless_overview_radar_hidpi_physical_pixels() {
        let t0 = Instant::now();
        ensure_headless_platform();
        let ui = AppWindow::new().expect("headless AppWindow::new");
        let empty = std::collections::VecDeque::new();
        let mut left = StickRadarRenderer::new(OVERVIEW_RADAR_SIZE).expect("left radar");
        let mut right = StickRadarRenderer::new(OVERVIEW_RADAR_SIZE).expect("right radar");
        for dpr in [1.0_f32, 1.25, 1.5, 2.0] {
            ui.window()
                .dispatch_event(slint::platform::WindowEvent::ScaleFactorChanged {
                    scale_factor: dpr,
                });
            let logical_px = 220.0_f32;
            let phys = compute_overview_radar_phys_size(logical_px, ui.window().scale_factor());
            let expected = (logical_px * dpr).round() as u32;
            assert_eq!(phys, expected, "1:1 physical mismatch at dpr={dpr}");
            left.resize(phys);
            right.resize(phys);
            ui.set_overview_left_radar_image(
                left.render_frame_image(0.0, 0.0, &empty, 5, 100, true),
            );
            ui.set_overview_right_radar_image(
                right.render_frame_image(0.2, -0.3, &empty, 5, 100, true),
            );
            assert_eq!(ui.get_overview_left_radar_image().size().width, phys);
            assert_eq!(ui.get_overview_right_radar_image().size().height, phys);
        }
        assert_eq!(compute_overview_radar_phys_size(80.0, 1.0), 120);
        assert_eq!(compute_overview_radar_phys_size(600.0, 2.0), RADAR_MAX_SIZE);
        assert_eq!(
            compute_overview_radar_phys_size(f32::NAN, f32::NAN),
            OVERVIEW_RADAR_SIZE
        );
        assert!(
            t0.elapsed() < Duration::from_secs(2),
            "headless radar HiDPI test exceeded 2 s: {:?}",
            t0.elapsed()
        );
    }

    #[test]
    fn wants_live_stream_stops_when_stream_mode_off_and_mode_switch_guards_circularity() {
        assert!(should_run_live_stream(
            true,
            StateReportMode::Raw,
            Tab::Overview,
            false
        ));
        assert!(should_run_live_stream(
            true,
            StateReportMode::Mapped,
            Tab::Buttons,
            true
        ));
        assert!(!should_run_live_stream(
            true,
            StateReportMode::Raw,
            Tab::Buttons,
            false
        ));
        assert!(!should_run_live_stream(
            true,
            StateReportMode::Raw,
            Tab::PowerRgb,
            true
        ));
        assert!(!should_run_live_stream(
            true,
            StateReportMode::Off,
            Tab::Overview,
            false
        ));
        assert!(!should_run_live_stream(
            true,
            StateReportMode::Off,
            Tab::Buttons,
            true
        ));
        assert!(!should_run_live_stream(
            false,
            StateReportMode::Raw,
            Tab::Overview,
            false
        ));

        assert!(should_reset_circularity_for_mode(
            Some(StateReportMode::Raw),
            StateReportMode::Mapped
        ));
        assert!(should_reset_circularity_for_mode(
            Some(StateReportMode::Mapped),
            StateReportMode::Raw
        ));
        assert!(!should_reset_circularity_for_mode(
            Some(StateReportMode::Raw),
            StateReportMode::Off
        ));
        assert!(!should_reset_circularity_for_mode(
            Some(StateReportMode::Raw),
            StateReportMode::Raw
        ));
        assert!(!should_reset_circularity_for_mode(
            None,
            StateReportMode::Mapped
        ));
    }

    #[test]
    fn reset_live_ui_fields_clears_stale_controller_readouts() {
        ensure_headless_platform();
        let ui = AppWindow::new().expect("headless AppWindow::new");
        ui.set_total_samples_text(SharedString::from("999"));
        ui.set_pressed_buttons_text(SharedString::from("A  +  B"));
        ui.set_overview_ls_circ_text(SharedString::from("72/72 • 1.23% RMSE"));
        ui.set_overview_rs_circ_text(SharedString::from("10/72 (14%) • sweep rim"));
        ui.set_overview_ls_circ_grade(1);
        ui.set_overview_rs_circ_grade(2);
        ui.set_overview_delay_value(SharedString::from("8.0 / 8.1 ms"));
        ui.set_overview_link_quality_text(SharedString::from("LINK: EXCELLENT"));
        ui.set_overview_link_quality_grade(1);

        reset_live_ui_fields(&ui);
        assert_eq!(ui.get_total_samples_text().as_str(), "0");
        assert_eq!(ui.get_pressed_buttons_text().as_str(), "None");
        assert_eq!(ui.get_overview_ls_circ_text().as_str(), "No samples");
        assert_eq!(ui.get_overview_rs_circ_text().as_str(), "No samples");
        assert_eq!(ui.get_overview_ls_circ_grade(), 0);
        assert_eq!(ui.get_overview_rs_circ_grade(), 0);
        assert_eq!(ui.get_overview_delay_value().as_str(), "—");
        assert_eq!(
            ui.get_overview_link_quality_text().as_str(),
            "LINK: WAITING"
        );
        assert_eq!(ui.get_overview_link_quality_grade(), 0);
    }
}
