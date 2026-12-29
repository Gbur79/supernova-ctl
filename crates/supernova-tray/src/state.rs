//! Headless state model, battery alert hysteresis, adaptive polling intervals,
//! XML escaping for D-Bus markup, and tooltip/menu text formatting.

use std::collections::BTreeMap;
use std::time::Duration;

use supernova_core::fleet::{FleetRegistry, MAX_FLEET_SLOT, MIN_FLEET_SLOT};
use supernova_core::ipc::{DeviceSummary, StatusSnapshot, validate_device_selector};
use supernova_core::model::{ConnectionKind, DpadLayout};
use supernova_core::update::{
    RELEASE_CACHE_TTL_SECS, UpdateCheckReport, is_cache_fresh, normalize_version_str,
};

use crate::icon::{PadIconKind, slot_accent_rgb};

/// D-Bus `StatusNotifierWatcher` reconnect backoff sequence (seconds).
pub const WATCHER_BACKOFF_SECS: [u64; 5] = [1, 2, 5, 10, 30];

/// Active polling interval when controller is connected and discharging.
pub const POLL_ACTIVE_SECS: u64 = 30;

/// Relaxed polling interval when controller is connected and charging.
pub const POLL_CHARGING_IDLE_SECS: u64 = 120;

/// Fast retry interval when any controller reports `busy` / `gui_busy`,
/// so the tray recovers quickly after a lock release or GUI close.
pub const POLL_BUSY_RETRY_SECS: u64 = 3;

/// Backoff sequence when device is missing, asleep, or unreadable.
/// Starts at `5 s` to pick up sleeping wireless pads on a docked dongle quickly,
/// while preserving the `120 s` ceiling to spare radio/battery.
pub const POLL_DISCONNECTED_BACKOFF_SECS: [u64; 5] = [5, 10, 20, 40, 120];

/// Battery alert thresholds and hysteresis recovery floor.
pub const BATTERY_LOW_PERCENT: u8 = 20;
pub const BATTERY_CRITICAL_PERCENT: u8 = 10;
pub const BATTERY_RESET_PERCENT: u8 = 25;

/// Maximum number of concurrent Multi-SNI tray slots (`supernova-pad-1..=3`).
pub const MAX_TRAY_SLOTS: usize = 3;

/// Minimum battery percentage delta triggering a `48×48` icon re-render.
pub const BATTERY_ICON_DELTA_THRESHOLD: u8 = 5;

/// Quick-menu brightness presets (`0%`, `25%`, `50%`, `100%`).
pub const BRIGHTNESS_PRESETS: [u8; 4] = [0, 25, 50, 100];

/// Quick-menu vibration presets (`Off`, `50%`, `100%`).
pub const VIBRATION_PRESETS: [u8; 3] = [0, 50, 100];

/// Host-side fleet metadata (`fleet.json`) attached to a discovered device ID.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct PadMeta {
    pub slot: Option<u8>,
    pub panel_color: Option<[u8; 3]>,
}

/// Per-device mutable menu/RAM state tracked independently across Multi-SNI pads.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct PerPadState {
    pub layout: Option<DpadLayout>,
    pub brightness: Option<u8>,
    pub vibration_level: Option<u8>,
    pub dirty_ram: bool,
    pub local_dirty_since_ms: Option<u64>,
    pub last_seen_saved_ms: u64,
}

impl PerPadState {
    pub fn mark_local_dirty(&mut self, now_ms: u64) {
        self.dirty_ram = true;
        self.local_dirty_since_ms = Some(now_ms.max(self.last_seen_saved_ms.saturating_add(1)));
    }

    pub fn mark_saved(&mut self, now_ms: u64) {
        self.dirty_ram = false;
        self.local_dirty_since_ms = None;
        self.last_seen_saved_ms = self.last_seen_saved_ms.max(now_ms);
    }
}

/// Visual mode category used in `PadIconCacheKey` to detect real state deltas.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PadIconMode {
    Active,
    AltMode,
}

/// Cache key gating `48×48` SDF icon re-renders strictly to meaningful state deltas.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PadIconCacheKey {
    pub slot: u8,
    pub accent_rgb: [u8; 3],
    pub mode: PadIconMode,
    pub battery_percent: Option<u8>,
    pub charging: bool,
}

/// Resolved Multi-SNI pad entry bound to slot `1..=3`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AssignedPad {
    pub slot: u8,
    pub sni_id: String,
    pub device: DeviceSummary,
    pub accent_rgb: [u8; 3],
    pub is_alt_mode: bool,
    pub is_busy: bool,
    pub is_gui_busy: bool,
    pub read_only: bool,
    pub can_write: bool,
    pub dirty_ram: bool,
    pub layout: Option<DpadLayout>,
    pub brightness: Option<u8>,
    pub vibration_level: Option<u8>,
    /// Safe selector for `--device` / `SHOW <selector>` (hidraw/MAC/serial, NEVER alias).
    pub gui_selector: Option<String>,
    /// Explicit selector for direct HID writes/identify targeting this pad.
    pub write_selector: Option<String>,
}

/// Non-blocking user actions emitted by `ksni` menu/click callbacks to the worker thread.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum MenuAction {
    OpenGui,
    OpenGuiForPad {
        slot: u8,
        device_id: String,
    },
    IdentifyPad {
        device_id: String,
    },
    SetLayout {
        device_id: String,
        layout: DpadLayout,
    },
    SetBrightness {
        device_id: String,
        percent: u8,
    },
    SetVibration {
        device_id: String,
        percent: u8,
    },
    SaveToPad {
        device_id: String,
    },
    RefreshNow,
    UpdateCheckResult {
        version: Option<String>,
    },
    Quit,
}

/// Complete snapshot rendered by the tray icon, tooltip, and context menu.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct TraySnapshot {
    pub connected: bool,
    pub demo: bool,
    pub busy: bool,
    pub connection: Option<ConnectionKind>,
    pub battery_percent: Option<u8>,
    pub charging: bool,
    pub pad_fw: Option<String>,
    pub dongle_fw: Option<String>,
    pub layout: Option<DpadLayout>,
    pub brightness: Option<u8>,
    pub vibration_level: Option<u8>,
    pub dirty_ram: bool,
    pub local_dirty_since_ms: Option<u64>,
    pub last_seen_saved_ms: u64,
    pub access_hint: Option<String>,
    pub last_error: Option<String>,
    pub available_update: Option<String>,
    pub updated_at_epoch_ms: u64,
    pub pad_mac: Option<String>,
    pub alias: Option<String>,
    pub selected_target: Option<String>,
    /// Live `DeviceSummary.id -> /dev/hidrawN` map from `DirectHardware` polls so
    /// `resolve_target` resolves unregistered and wired pads deterministically.
    pub target_selectors: BTreeMap<String, String>,
    /// Fleet metadata (`slot`, `panel_color`) keyed by `DeviceSummary.id`.
    pub pad_meta: BTreeMap<String, PadMeta>,
    /// Independent RAM/config state keyed by `DeviceSummary.id`.
    pub per_pad_state: BTreeMap<String, PerPadState>,
    pub devices: Vec<DeviceSummary>,
}

impl TraySnapshot {
    /// Marks a local tray RAM-only write as unsaved with a monotonic timestamp
    /// strictly newer than any previously observed Flash save.
    pub fn mark_local_dirty(&mut self, now_ms: u64) {
        self.dirty_ram = true;
        self.local_dirty_since_ms = Some(now_ms.max(self.last_seen_saved_ms.saturating_add(1)));
    }

    /// Clears unsaved RAM markers after an explicit Flash commit (`0x08/03`).
    pub fn mark_saved(&mut self, now_ms: u64) {
        self.dirty_ram = false;
        self.local_dirty_since_ms = None;
        self.last_seen_saved_ms = self.last_seen_saved_ms.max(now_ms);
    }

    /// Applies a read-only `STATUS\n` snapshot received from `supernova-gui.sock`.
    pub fn apply_ipc_status(&mut self, status: StatusSnapshot) {
        self.connected = status.connected;
        self.demo = status.demo;
        self.busy = status.busy;
        self.connection = status.connection;
        self.battery_percent = status.battery_percent;
        self.charging = status.charging;
        self.pad_fw = status.pad_fw;
        self.dongle_fw = status.dongle_fw;
        self.layout = status.layout;
        self.brightness = status.brightness;
        self.vibration_level = status.vibration_level;
        self.updated_at_epoch_ms = status.updated_at_epoch_ms;
        self.pad_mac = status.pad_mac;
        self.alias = status.alias;
        self.devices = status.devices;
        if status.connected && !status.demo {
            let ipc_mac = self
                .pad_mac
                .as_deref()
                .map(normalize_mac_key)
                .filter(|m| m.len() == 12);
            if self.devices.is_empty() {
                let id = ipc_mac.unwrap_or_else(|| "primary".to_owned());
                let mode = if status.busy { "gui_busy" } else { "xinput" };
                self.devices.push(DeviceSummary {
                    id,
                    alias: self.alias.clone(),
                    pad_mac: self.pad_mac.clone(),
                    pad_fw: self.pad_fw.clone(),
                    dongle_fw: self.dongle_fw.clone(),
                    connection: self.connection,
                    mode: Some(mode.to_owned()),
                    battery_percent: self.battery_percent,
                    charging: self.charging,
                    fw_unverified: false,
                });
            } else if status.busy {
                if let Some(mac_key) = ipc_mac {
                    for dev in &mut self.devices {
                        if dev.mode.as_deref() == Some("busy")
                            && dev.pad_mac.as_deref().map(normalize_mac_key).as_deref()
                                == Some(mac_key.as_str())
                        {
                            dev.mode = Some("gui_busy".to_owned());
                        }
                    }
                } else if let [only] = self.devices.as_mut_slice()
                    && only.mode.as_deref() == Some("busy")
                {
                    only.mode = Some("gui_busy".to_owned());
                }
            }
        }
        self.last_seen_saved_ms = self.last_seen_saved_ms.max(status.last_saved_epoch_ms);
        if !status.connected {
            self.dirty_ram = false;
            self.local_dirty_since_ms = None;
        } else {
            let local_cleared = self
                .local_dirty_since_ms
                .is_some_and(|since| status.last_saved_epoch_ms >= since);
            if local_cleared {
                self.local_dirty_since_ms = None;
            }
            self.dirty_ram = status.dirty_ram || self.local_dirty_since_ms.is_some();
        }
        if status.connected {
            self.access_hint = None;
        }
        if !status.connected || status.demo {
            self.vibration_level = None;
        }
        self.last_error = None;
    }

    #[cfg(test)]
    #[must_use]
    pub fn is_low_battery(&self) -> bool {
        self.connected
            && !self.demo
            && !self.charging
            && self
                .battery_percent
                .is_some_and(|pct| pct <= BATTERY_LOW_PERCENT)
    }
}

/// Battery alert notification level.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BatteryAlertEvent {
    Low20(u8),
    Critical10(u8),
}

/// Hysteresis state machine preventing duplicate low-battery notifications.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct BatteryAlertState {
    warned_low: bool,
    warned_critical: bool,
}

impl BatteryAlertState {
    /// Evaluates the latest battery reading and emits at most one notification event.
    /// Resets strictly when charging or when charge recovers to `>= 25%`.
    pub fn update(
        &mut self,
        connected: bool,
        charging: bool,
        battery_percent: Option<u8>,
    ) -> Option<BatteryAlertEvent> {
        if !connected {
            return None;
        }
        if charging {
            self.reset();
            return None;
        }
        let pct = battery_percent?;
        if pct >= BATTERY_RESET_PERCENT {
            self.reset();
            return None;
        }
        if pct <= BATTERY_CRITICAL_PERCENT {
            if !self.warned_critical {
                self.warned_low = true;
                self.warned_critical = true;
                return Some(BatteryAlertEvent::Critical10(pct));
            }
            return None;
        }
        if pct <= BATTERY_LOW_PERCENT && !self.warned_low {
            self.warned_low = true;
            return Some(BatteryAlertEvent::Low20(pct));
        }
        None
    }

    pub fn reset(&mut self) {
        self.warned_low = false;
        self.warned_critical = false;
    }
}

/// Per-device low-battery alert hysteresis tracker for multi-controller fleets.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct FleetAlertTracker {
    per_device: BTreeMap<String, BatteryAlertState>,
}

impl FleetAlertTracker {
    /// Updates hysteresis state for one controller identity key and returns an alert if crossed.
    pub fn update_device(
        &mut self,
        key: &str,
        connected: bool,
        charging: bool,
        battery_percent: Option<u8>,
    ) -> Option<BatteryAlertEvent> {
        let state = self.per_device.entry(key.to_owned()).or_default();
        state.update(connected, charging, battery_percent)
    }

    /// Resets hysteresis for any tracked controller absent from `active_keys`.
    pub fn mark_missing_disconnected(&mut self, active_keys: &[&str]) {
        for (key, state) in &mut self.per_device {
            if !active_keys.contains(&key.as_str()) {
                state.reset();
            }
        }
    }
}

/// Escapes `&`, `<`, and `>` for XML/Pango markup used by D-Bus tooltips and notifications.
#[must_use]
pub fn xml_escape(input: &str) -> String {
    let mut out = String::with_capacity(input.len());
    for ch in input.chars() {
        match ch {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            _ => out.push(ch),
        }
    }
    out
}

/// Returns the D-Bus watcher reconnect delay for the given 0-based retry attempt.
#[must_use]
pub fn watcher_backoff_delay(attempt: usize) -> Duration {
    let idx = attempt.min(WATCHER_BACKOFF_SECS.len() - 1);
    Duration::from_secs(WATCHER_BACKOFF_SECS[idx])
}

/// Returns `true` when `mode` represents any controller-lock busy state (`"busy"` or `"gui_busy"`).
#[must_use]
pub fn is_busy_mode(mode: Option<&str>) -> bool {
    matches!(mode, Some("busy" | "gui_busy"))
}

/// Returns `true` when `mode` confirms the controller lock is held by `supernova-gui` via IPC.
#[must_use]
pub fn is_gui_busy_mode(mode: Option<&str>) -> bool {
    mode == Some("gui_busy")
}

pub use supernova_core::ipc::normalize_mac_key;

fn matches_same_pad(cur: &DeviceSummary, prev: &DeviceSummary) -> bool {
    if let (Some(cm), Some(pm)) = (cur.pad_mac.as_deref(), prev.pad_mac.as_deref()) {
        let c = normalize_mac_key(cm);
        let p = normalize_mac_key(pm);
        if c.len() == 12 && p.len() == 12 {
            return c == p;
        }
    }
    cur.id == prev.id
}

/// Preserves last-known `battery_percent`, `charging`, and `connection` from `prev_devices`
/// for any `busy` device that lacks fresh IPC telemetry. Matches strictly per controller
/// (normalized 12-hex `pad_mac` when both exist, otherwise exact `id`) to avoid cross-pad leakage.
pub fn carry_forward_busy_device_telemetry(
    devices: &mut [DeviceSummary],
    prev_devices: &[DeviceSummary],
) {
    for dev in devices {
        if !is_busy_mode(dev.mode.as_deref()) {
            continue;
        }
        let Some(prev) = prev_devices.iter().find(|p| matches_same_pad(dev, p)) else {
            continue;
        };
        if dev.battery_percent.is_none() && !dev.charging {
            dev.battery_percent = prev.battery_percent;
            dev.charging = prev.charging;
        }
        if dev.connection.is_none() {
            dev.connection = prev.connection;
        }
    }
}

/// Computes the next hardware/IPC polling interval according to device state.
#[must_use]
pub fn next_poll_interval(state: &TraySnapshot, consecutive_misses: u32) -> Duration {
    if state.busy
        || state
            .devices
            .iter()
            .any(|d| is_busy_mode(d.mode.as_deref()))
    {
        return Duration::from_secs(POLL_BUSY_RETRY_SECS);
    }
    if state.connected {
        if state.charging {
            Duration::from_secs(POLL_CHARGING_IDLE_SECS)
        } else {
            Duration::from_secs(POLL_ACTIVE_SECS)
        }
    } else {
        let idx = usize::try_from(consecutive_misses)
            .unwrap_or(usize::MAX)
            .min(POLL_DISCONNECTED_BACKOFF_SECS.len() - 1);
        Duration::from_secs(POLL_DISCONNECTED_BACKOFF_SECS[idx])
    }
}

/// Maps battery percentage into icon threshold bands (`<15`, `<20`, `<50`, `>=50`).
#[must_use]
pub const fn battery_band(pct: u8) -> u8 {
    if pct < 15 {
        0
    } else if pct < 20 {
        1
    } else if pct < 50 {
        2
    } else {
        3
    }
}

/// Returns `true` when the `48×48` SDF icon must be re-rendered for a real state delta:
/// connect/disconnect, slot/color/mode change, charging flip, `>= 5%` jump, or crossing
/// `50%` / `20%` / `15%`.
#[must_use]
pub fn icon_state_needs_rerender(prev: Option<&PadIconCacheKey>, next: &PadIconCacheKey) -> bool {
    let Some(old) = prev else {
        return true;
    };
    if old.slot != next.slot
        || old.accent_rgb != next.accent_rgb
        || old.mode != next.mode
        || old.charging != next.charging
    {
        return true;
    }
    match (old.battery_percent, next.battery_percent) {
        (None, None) => false,
        (Some(_), None) | (None, Some(_)) => true,
        (Some(a), Some(b)) => {
            a.abs_diff(b) >= BATTERY_ICON_DELTA_THRESHOLD || battery_band(a) != battery_band(b)
        }
    }
}

/// Assigns up to `3` connected devices to Multi-SNI slots `1..=3`:
/// honors explicit `FleetEntry.slot` first (sorted by `id`), then fills lowest free slots
/// deterministically (sorted by `id`).
#[must_use]
pub fn assign_slots<'a>(
    devices: &'a [DeviceSummary],
    pad_meta: &BTreeMap<String, PadMeta>,
) -> Vec<(u8, &'a DeviceSummary)> {
    let mut sorted: Vec<&DeviceSummary> = devices.iter().collect();
    sorted.sort_by(|a, b| a.id.cmp(&b.id));

    let mut slots: [Option<&DeviceSummary>; MAX_TRAY_SLOTS] = [None, None, None];
    let mut unassigned: Vec<&DeviceSummary> = Vec::new();

    for dev in sorted {
        let preferred = pad_meta
            .get(&dev.id)
            .and_then(|m| m.slot)
            .filter(|s| (MIN_FLEET_SLOT..=MAX_FLEET_SLOT).contains(s));
        if let Some(s) = preferred {
            let idx = usize::from(s - MIN_FLEET_SLOT);
            if slots[idx].is_none() {
                slots[idx] = Some(dev);
                continue;
            }
        }
        unassigned.push(dev);
    }

    for dev in unassigned {
        if let Some(free) = slots.iter_mut().find(|slot| slot.is_none()) {
            *free = Some(dev);
        }
    }

    let mut out = Vec::with_capacity(MAX_TRAY_SLOTS);
    for (idx, entry) in slots.into_iter().enumerate() {
        if let Some(dev) = entry {
            let slot = u8::try_from(idx + 1).unwrap_or(1);
            out.push((slot, dev));
        }
    }
    out
}

/// Resolves a validated `--device` / `SHOW <selector>` string for one pad.
/// Strictly prefers live `/dev/hidrawN`, then `pad_mac`, then `dev.id` — NEVER `FleetEntry.alias`
/// (since aliases permit spaces while `validate_device_selector` forbids whitespace).
#[must_use]
pub fn safe_gui_device_selector(
    dev: &DeviceSummary,
    target_selectors: &BTreeMap<String, String>,
) -> Option<String> {
    if let Some(hidraw) = target_selectors.get(&dev.id)
        && let Ok(clean) = validate_device_selector(hidraw)
    {
        return Some(clean);
    }
    if let Some(mac) = dev.pad_mac.as_deref()
        && let Ok(clean) = validate_device_selector(mac)
    {
        return Some(clean);
    }
    validate_device_selector(&dev.id).ok()
}

/// Builds the full Multi-SNI descriptor list (at most 3 items, sorted by slot `1..=3`).
#[must_use]
pub fn build_assigned_pads(state: &TraySnapshot) -> Vec<AssignedPad> {
    let assigned = assign_slots(&state.devices, &state.pad_meta);
    assigned
        .into_iter()
        .map(|(slot, dev)| {
            let mode = dev.mode.as_deref();
            let is_alt_mode = matches!(mode, Some("switch_pro" | "ds4" | "x360_generic"));
            let is_busy = is_busy_mode(mode);
            let is_gui_busy = is_gui_busy_mode(mode);
            let read_only = is_alt_mode || is_busy || state.demo || dev.fw_unverified;
            let can_write = mode == Some("xinput") && !state.demo && !dev.fw_unverified;
            let accent_rgb = state
                .pad_meta
                .get(&dev.id)
                .and_then(|m| m.panel_color)
                .unwrap_or_else(|| slot_accent_rgb(slot));
            let per = state.per_pad_state.get(&dev.id);
            let is_primary_fallback = state.devices.len() == 1 && !state.demo;
            let layout = per.and_then(|p| p.layout).or(if is_primary_fallback {
                state.layout
            } else {
                None
            });
            let brightness = per.and_then(|p| p.brightness).or(if is_primary_fallback {
                state.brightness
            } else {
                None
            });
            let vibration_level = per
                .and_then(|p| p.vibration_level)
                .or(if is_primary_fallback {
                    state.vibration_level
                } else {
                    None
                });
            let dirty_ram = per.map_or(is_primary_fallback && state.dirty_ram, |p| p.dirty_ram);
            let gui_selector = safe_gui_device_selector(dev, &state.target_selectors);
            let write_selector = state
                .target_selectors
                .get(&dev.id)
                .cloned()
                .or_else(|| Some(dev.id.clone()));

            AssignedPad {
                slot,
                sni_id: format!("supernova-pad-{slot}"),
                device: dev.clone(),
                accent_rgb,
                is_alt_mode,
                is_busy,
                is_gui_busy,
                read_only,
                can_write,
                dirty_ram,
                layout,
                brightness,
                vibration_level,
                gui_selector,
                write_selector,
            }
        })
        .collect()
}

/// Derives the icon cache key for one assigned Multi-SNI pad.
#[must_use]
pub fn pad_icon_cache_key(pad: &AssignedPad) -> PadIconCacheKey {
    PadIconCacheKey {
        slot: pad.slot,
        accent_rgb: pad.accent_rgb,
        mode: if pad.is_alt_mode {
            PadIconMode::AltMode
        } else {
            PadIconMode::Active
        },
        battery_percent: if pad.is_alt_mode {
            None
        } else {
            pad.device.battery_percent
        },
        charging: !pad.is_alt_mode && pad.device.charging,
    }
}

/// Converts a `PadIconCacheKey` into the exact `48×48` SDF `PadIconKind`.
#[must_use]
pub fn pad_icon_kind_from_key(key: &PadIconCacheKey) -> PadIconKind {
    match key.mode {
        PadIconMode::AltMode => PadIconKind::AltMode {
            slot: Some(key.slot),
            accent_rgb: key.accent_rgb,
        },
        PadIconMode::Active => PadIconKind::Active {
            slot: Some(key.slot),
            accent_rgb: key.accent_rgb,
            battery_percent: key.battery_percent,
            charging: key.charging,
        },
    }
}

/// Formats a per-pad battery status string (`Charging (72%)`, `72%`, or `Unknown`).
#[must_use]
pub fn format_pad_battery_text(charging: bool, battery_percent: Option<u8>) -> String {
    if charging {
        match battery_percent {
            Some(pct) => format!("Charging ({pct}%)"),
            None => "Charging".to_owned(),
        }
    } else {
        match battery_percent {
            Some(pct) => format!("{pct}%"),
            None => "Unknown".to_owned(),
        }
    }
}

/// Builds `DeviceSummary.id -> PadMeta` by matching each device against `FleetRegistry`.
#[must_use]
pub fn collect_pad_meta(
    devices: &[DeviceSummary],
    fleet: &FleetRegistry,
) -> BTreeMap<String, PadMeta> {
    let mut map = BTreeMap::new();
    for dev in devices {
        let matched = dev
            .alias
            .as_deref()
            .and_then(|a| fleet.find_by_alias(a))
            .or_else(|| {
                dev.pad_mac
                    .as_deref()
                    .and_then(|m| fleet.find_by_ds4_uniq(m))
            });
        if let Some(entry) = matched {
            map.insert(
                dev.id.clone(),
                PadMeta {
                    slot: entry.slot,
                    panel_color: entry.panel_color,
                },
            );
        }
    }
    map
}

/// Formats the disabled header item for a per-pad Multi-SNI context menu.
#[must_use]
pub fn format_pad_header_label(pad: &AssignedPad, demo: bool) -> String {
    let mut parts = Vec::with_capacity(5);
    parts.push(format!("Pad {}", pad.slot));
    if let Some(ref alias) = pad.device.alias {
        parts.push(alias.clone());
    }
    if demo {
        parts.push("Demo".to_owned());
    } else if pad.is_alt_mode {
        let label = match pad.device.mode.as_deref() {
            Some("ds4") => "DS4 (read-only)",
            Some("switch_pro") => "Switch Pro (read-only)",
            Some("x360_generic") => "Generic Xbox 360 (read-only)",
            _ => "Alt mode (read-only)",
        };
        parts.push(label.to_owned());
    } else if pad.is_busy {
        if pad.device.charging || pad.device.battery_percent.is_some() {
            parts.push(format_pad_battery_text(
                pad.device.charging,
                pad.device.battery_percent,
            ));
        }
        parts.push(if pad.is_gui_busy {
            "GUI Active".to_owned()
        } else {
            "Busy".to_owned()
        });
    } else {
        parts.push(connection_short_label(pad.device.connection).to_owned());
        parts.push(format_pad_battery_text(
            pad.device.charging,
            pad.device.battery_percent,
        ));
    }
    if pad.device.fw_unverified {
        parts.push("FW unverified".to_owned());
    }
    if pad.dirty_ram {
        parts.push("Unsaved".to_owned());
    }
    parts.join(" • ")
}

/// Returns the informational read-only mode line shown when quick writes are disabled.
#[must_use]
pub fn pad_read_only_note(pad: &AssignedPad, demo: bool) -> Option<&'static str> {
    if demo {
        Some("Mode: Demo (read-only)")
    } else if pad.is_alt_mode {
        match pad.device.mode.as_deref() {
            Some("ds4") => Some("Mode: DS4 (read-only — hold View+Menu 2-3s for XInput)"),
            Some("x360_generic") => {
                Some("Mode: Xbox 360 (read-only — hold M + Home 3 s for GameSir mode)")
            }
            _ => Some("Mode: Switch Pro boot-probe (read-only — see `supernova-ctl doctor usb`)"),
        }
    } else if pad.is_busy {
        if pad.is_gui_busy {
            Some("Mode: Read-only (telemetry synced from GUI)")
        } else {
            Some("Mode: Busy (device lock held)")
        }
    } else if pad.device.fw_unverified {
        Some("Mode: Read-only (FW unverified)")
    } else {
        None
    }
}

/// Returns `(title, xml_escaped_description)` for a per-pad Multi-SNI tooltip.
#[must_use]
pub fn build_pad_tooltip_text(
    pad: &AssignedPad,
    demo: bool,
    last_error: Option<&str>,
) -> (String, String) {
    let name = pad.device.alias.as_deref().unwrap_or(&pad.device.id);
    let title = if pad.is_alt_mode {
        let mode_str = match pad.device.mode.as_deref() {
            Some("ds4") => "DS4",
            Some("x360_generic") => "Generic Xbox 360",
            _ => "Switch Pro",
        };
        format!("Pad {} ({name}) — {mode_str} (read-only)", pad.slot)
    } else if pad.is_busy {
        let busy_tag = if pad.is_gui_busy {
            "GUI Active"
        } else {
            "Busy"
        };
        if pad.device.charging || pad.device.battery_percent.is_some() {
            let bat = format_pad_battery_text(pad.device.charging, pad.device.battery_percent);
            format!("Pad {} ({name}) — {bat} • {busy_tag}", pad.slot)
        } else {
            format!("Pad {} ({name}) — {busy_tag}", pad.slot)
        }
    } else {
        let bat = format_pad_battery_text(pad.device.charging, pad.device.battery_percent);
        if pad.dirty_ram {
            format!("Pad {} ({name}) — {bat} • Unsaved", pad.slot)
        } else {
            format!("Pad {} ({name}) — {bat}", pad.slot)
        }
    };

    let mut lines = Vec::new();
    if let Some(note) = pad_read_only_note(pad, demo) {
        lines.push(note.to_owned());
    } else {
        lines.push("Status: Connected".to_owned());
    }
    if let Some(conn) = pad.device.connection {
        lines.push(format!("Link: {conn}"));
    }
    if !pad.is_alt_mode
        && (!pad.is_busy || pad.device.charging || pad.device.battery_percent.is_some())
    {
        lines.push(format!(
            "Battery: {}",
            format_pad_battery_text(pad.device.charging, pad.device.battery_percent)
        ));
    }
    if let Some(ref fw) = pad.device.pad_fw {
        lines.push(format!("Pad FW: {fw}"));
    }
    if let Some(ref dfw) = pad.device.dongle_fw {
        lines.push(format!("Dongle FW: {dfw}"));
    } else if pad.device.connection == Some(ConnectionKind::WiredUsbC) {
        lines.push("Dongle FW: N/A (USB wired)".to_owned());
    }
    if pad.dirty_ram {
        lines.push("Changes: • Unsaved in RAM (use Save to Pad 0x08/03)".to_owned());
    }
    if let Some(err) = last_error
        && !err.is_empty()
    {
        lines.push(format!("Error: {err}"));
    }
    (title, xml_escape(&lines.join("\n")))
}

/// Returns `(title, xml_escaped_description)` for the idle `supernova-idle` tooltip.
#[must_use]
pub fn build_idle_tooltip_text(state: &TraySnapshot) -> (String, String) {
    let title = if state.busy {
        "SuperNova — GUI Busy".to_owned()
    } else {
        "SuperNova — No Controllers".to_owned()
    };
    let mut lines = Vec::new();
    lines.push(if state.busy {
        "Status: Unavailable (GUI holds device)".to_owned()
    } else {
        "Status: No connected controllers".to_owned()
    });
    if let Some(ref hint) = state.access_hint
        && !hint.is_empty()
    {
        lines.push(format!("Hint: {hint}"));
    }
    if let Some(ref err) = state.last_error
        && !err.is_empty()
    {
        lines.push(format!("Error: {err}"));
    }
    (title, xml_escape(&lines.join("\n")))
}

/// Returns `true` when the assigned pad is discharging at or below `BATTERY_LOW_PERCENT`.
#[must_use]
pub fn pad_is_low_battery(pad: &AssignedPad, demo: bool) -> bool {
    !demo
        && !pad.is_alt_mode
        && !pad.is_busy
        && !pad.device.charging
        && pad
            .device
            .battery_percent
            .is_some_and(|pct| pct <= BATTERY_LOW_PERCENT)
}

/// Formats short connection label for menus and tooltips.
#[must_use]
pub fn connection_short_label(conn: Option<ConnectionKind>) -> &'static str {
    match conn {
        Some(ConnectionKind::Dongle24Ghz) => "Dongle 2.4 GHz",
        Some(ConnectionKind::WiredUsbC) => "USB-C Wired",
        None => "Disconnected",
    }
}

/// Formats battery display text (`Charging`, `75%`, or `Unknown`).
#[cfg(test)]
#[must_use]
pub fn battery_label(state: &TraySnapshot) -> String {
    if !state.connected {
        return "Offline".to_owned();
    }
    if state.charging {
        match state.battery_percent {
            Some(pct) => format!("Charging ({pct}%)"),
            None => "Charging".to_owned(),
        }
    } else {
        match state.battery_percent {
            Some(pct) => format!("{pct}%"),
            None => "Unknown".to_owned(),
        }
    }
}

/// Formats the disabled header item shown at the top of the tray context menu.
#[cfg(test)]
#[must_use]
pub fn format_header_label(state: &TraySnapshot) -> String {
    let mut parts = Vec::with_capacity(4);
    let title = state.alias.as_deref().unwrap_or("SuperNova");
    parts.push(title.to_owned());
    if state.demo {
        parts.push("Demo".to_owned());
    } else if state.connected {
        parts.push(connection_short_label(state.connection).to_owned());
        parts.push(battery_label(state));
    } else if state.busy {
        parts.push("GUI Active".to_owned());
    } else {
        parts.push("Disconnected".to_owned());
    }
    if state.dirty_ram {
        parts.push("Unsaved".to_owned());
    }
    parts.join(" • ")
}

/// Formats one compact fleet row label for the tray menu / tooltip (`PadAlpha: 82%`, `PadBeta: DS4`).
#[cfg(test)]
#[must_use]
pub fn format_fleet_device_line(dev: &DeviceSummary) -> String {
    let name = dev.alias.as_deref().unwrap_or(&dev.id);
    let status = if dev.charging {
        "Charging".to_owned()
    } else if let Some(pct) = dev.battery_percent {
        format!("{pct}%")
    } else if let Some(ref mode) = dev.mode {
        match mode.as_str() {
            "ds4" => "DS4 mode".to_owned(),
            "switch_pro" => "Switch Pro mode".to_owned(),
            "x360_generic" => "Generic Xbox 360 mode".to_owned(),
            "busy" | "gui_busy" => "Busy".to_owned(),
            other => other.to_owned(),
        }
    } else {
        "Unknown".to_owned()
    };
    if dev.fw_unverified {
        format!("{name}: {status} (FW unverified)")
    } else {
        format!("{name}: {status}")
    }
}

/// Returns XInput devices that can be explicitly targeted for tray quick actions.
#[cfg(test)]
#[must_use]
pub fn selectable_xinput_targets(devices: &[DeviceSummary]) -> Vec<&DeviceSummary> {
    devices
        .iter()
        .filter(|d| d.mode.as_deref() == Some("xinput"))
        .collect()
}

/// Resolves the active tray write target selector without implicitly guessing `devs[0]`.
/// Returns `Some(id)` when the user selected a connected XInput pad or when exactly one
/// XInput pad is connected; otherwise returns `None` so core `resolve_target` fails closed.
#[cfg(test)]
#[must_use]
pub fn effective_target_id(state: &TraySnapshot) -> Option<&str> {
    let targets = selectable_xinput_targets(&state.devices);
    if let Some(sel) = state.selected_target.as_deref()
        && let Some(found) = targets.iter().find(|d| d.id == sel)
    {
        return Some(found.id.as_str());
    }
    if targets.len() == 1 {
        return Some(targets[0].id.as_str());
    }
    None
}

/// Resolves the `resolve_target` selector for the active tray write target.
/// Prefers the live hidraw path captured during `DirectHardware` polling so unregistered
/// and wired pads resolve deterministically; falls back to `None` for a single unambiguous
/// pad under GUI IPC (so `resolve_target` still fails closed if `>= 2` pads exist).
#[cfg(test)]
#[must_use]
pub fn effective_target_selector(state: &TraySnapshot) -> Option<&str> {
    let id = effective_target_id(state)?;
    if let Some(hidraw) = state.target_selectors.get(id) {
        return Some(hidraw.as_str());
    }
    let targets = selectable_xinput_targets(&state.devices);
    let has_busy = state
        .devices
        .iter()
        .any(|d| is_busy_mode(d.mode.as_deref()));
    if targets.len() == 1 && !has_busy {
        None
    } else {
        Some(id)
    }
}

/// Returns `true` when the currently targeted pad reports unverified older firmware.
#[cfg(test)]
#[must_use]
pub fn is_active_target_fw_unverified(state: &TraySnapshot) -> bool {
    let Some(id) = effective_target_id(state) else {
        return false;
    };
    state
        .devices
        .iter()
        .find(|d| d.id == id)
        .is_some_and(|d| d.fw_unverified)
}

/// Formats the explicit Flash save action label.
#[must_use]
pub fn format_save_label(dirty_ram: bool) -> String {
    if dirty_ram {
        "Save to Pad (0x08/03) • Unsaved".to_owned()
    } else {
        "Save to Pad (0x08/03)".to_owned()
    }
}

/// Formats the tray menu entry for an available update (`Update available: vX.Y.Z`).
#[must_use]
pub fn format_update_menu_label(version: &str) -> String {
    format!("Update available: v{}", normalize_version_str(version))
}

/// Returns `true` when the tray should re-run its background update check (never attempted yet or
/// older than `RELEASE_CACHE_TTL_SECS`, including clock skew where `now < prev`).
#[must_use]
pub fn should_poll_update_cache(last_check_epoch_secs: Option<u64>, now_epoch_secs: u64) -> bool {
    last_check_epoch_secs
        .is_none_or(|prev| !is_cache_fresh(prev, now_epoch_secs, RELEASE_CACHE_TTL_SECS))
}

/// Extracts a normalized version string from an [`UpdateCheckReport`] only when an update is
/// available and automatic checks are enabled (neither disabled by preference nor environment).
#[must_use]
pub fn extract_available_update(report: &UpdateCheckReport) -> Option<String> {
    if !report.update_available || report.disabled_by_env || !report.auto_check_enabled {
        return None;
    }
    report.latest_version.as_deref().map(normalize_version_str)
}

/// Returns `(title, xml_escaped_description)` for the SNI tray tooltip.
#[cfg(test)]
#[must_use]
pub fn build_tooltip_text(state: &TraySnapshot) -> (String, String) {
    let title = if state.connected {
        let bat = battery_label(state);
        if state.dirty_ram {
            format!("SuperNova — {bat} • Unsaved")
        } else {
            format!("SuperNova — {bat}")
        }
    } else if state.busy {
        "SuperNova — GUI Busy".to_owned()
    } else {
        "SuperNova — Disconnected".to_owned()
    };

    let mut lines = Vec::new();
    let status_word = if state.demo {
        "Demo mode (via GUI)"
    } else if state.connected && state.busy {
        "Connected (via GUI)"
    } else if state.connected {
        "Connected"
    } else if state.busy {
        "Unavailable (GUI holds device)"
    } else {
        "Not connected"
    };
    lines.push(format!("Status: {status_word}"));

    if let Some(conn) = state.connection {
        lines.push(format!("Link: {conn}"));
    }
    if state.connected {
        lines.push(format!("Battery: {}", battery_label(state)));
    }
    if let Some(ref fw) = state.pad_fw {
        lines.push(format!("Pad FW: {fw}"));
    }
    if state.devices.len() > 1 {
        lines.push("Fleet:".to_owned());
        for dev in &state.devices {
            lines.push(format!("  {}", format_fleet_device_line(dev)));
        }
    }
    if let Some(ref dfw) = state.dongle_fw {
        lines.push(format!("Dongle FW: {dfw}"));
    } else if state.connection == Some(ConnectionKind::WiredUsbC) {
        lines.push("Dongle FW: N/A (USB wired)".to_owned());
    }
    if state.dirty_ram {
        lines.push("Changes: • Unsaved in RAM (use Save to Pad 0x08/03)".to_owned());
    }
    if let Some(ref hint) = state.access_hint
        && !hint.is_empty()
    {
        lines.push(format!("Hint: {hint}"));
    }
    if let Some(ref err) = state.last_error
        && !err.is_empty()
    {
        lines.push(format!("Error: {err}"));
    }

    let description = xml_escape(&lines.join("\n"));
    (title, description)
}

/// Maps `DpadLayout` to the `Layout` radio submenu index.
#[must_use]
pub const fn layout_index(layout: Option<DpadLayout>) -> usize {
    match layout {
        Some(DpadLayout::BayxSwitch) => 1,
        _ => 0,
    }
}

/// Maps a brightness percentage to the closest preset index.
#[must_use]
pub fn brightness_index(brightness: Option<u8>) -> usize {
    let Some(val) = brightness else {
        return 0;
    };
    BRIGHTNESS_PRESETS
        .iter()
        .enumerate()
        .min_by_key(|(_, preset)| val.abs_diff(**preset))
        .map_or(0, |(idx, _)| idx)
}

/// Maps a vibration grip percentage to the closest preset index.
#[must_use]
pub fn vibration_index(vibration: Option<u8>) -> usize {
    let Some(val) = vibration else {
        return 0;
    };
    VIBRATION_PRESETS
        .iter()
        .enumerate()
        .min_by_key(|(_, preset)| val.abs_diff(**preset))
        .map_or(0, |(idx, _)| idx)
}

/// Formats plain-text notification `(summary, body, critical)` for battery alert events.
/// Callers sending over D-Bus markup apply `xml_escape` once at the transport boundary.
#[must_use]
pub fn format_battery_alert(event: BatteryAlertEvent) -> (&'static str, String, bool) {
    match event {
        BatteryAlertEvent::Low20(pct) => (
            "SuperNova Battery Low",
            format!("Controller battery is at {pct}%. Consider charging soon."),
            false,
        ),
        BatteryAlertEvent::Critical10(pct) => (
            "SuperNova Battery Critical",
            format!("Controller battery is critically low ({pct}%). Plug in USB-C now."),
            true,
        ),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn battery_alert_thresholds_and_hysteresis() {
        let mut st = BatteryAlertState::default();

        assert_eq!(st.update(false, false, Some(5)), None);
        assert_eq!(st.update(true, false, Some(25)), None);
        assert_eq!(st.update(true, false, Some(21)), None);

        // Hits <= 20% once, suppresses repeat until reset.
        assert_eq!(
            st.update(true, false, Some(20)),
            Some(BatteryAlertEvent::Low20(20))
        );
        assert_eq!(st.update(true, false, Some(18)), None);

        // Recovery between 21..=24 MUST NOT reset hysteresis.
        assert_eq!(st.update(true, false, Some(24)), None);
        assert_eq!(st.update(true, false, Some(20)), None);

        // Hits <= 10% once, suppresses repeat.
        assert_eq!(
            st.update(true, false, Some(10)),
            Some(BatteryAlertEvent::Critical10(10))
        );
        assert_eq!(st.update(true, false, Some(5)), None);

        // Recovery to >= 25% resets both thresholds.
        assert_eq!(st.update(true, false, Some(25)), None);
        assert_eq!(
            st.update(true, false, Some(19)),
            Some(BatteryAlertEvent::Low20(19))
        );

        // Charging resets both thresholds immediately.
        assert_eq!(st.update(true, true, Some(15)), None);
        assert_eq!(
            st.update(true, false, Some(8)),
            Some(BatteryAlertEvent::Critical10(8))
        );
        assert_eq!(st.update(true, false, Some(15)), None);
    }

    #[test]
    fn xml_escape_escapes_markup_characters() {
        assert_eq!(
            xml_escape("A & B <tag> > \"x\""),
            "A &amp; B &lt;tag&gt; &gt; \"x\""
        );
        assert_eq!(xml_escape("plain text"), "plain text");
    }

    #[test]
    fn adaptive_polling_and_watcher_backoff() {
        let mut s = TraySnapshot::default();
        assert_eq!(next_poll_interval(&s, 0), Duration::from_secs(5));
        assert_eq!(next_poll_interval(&s, 1), Duration::from_secs(10));
        assert_eq!(next_poll_interval(&s, 2), Duration::from_secs(20));
        assert_eq!(next_poll_interval(&s, 3), Duration::from_secs(40));
        assert_eq!(next_poll_interval(&s, 9), Duration::from_secs(120));

        s.connected = true;
        s.charging = false;
        assert_eq!(next_poll_interval(&s, 5), Duration::from_secs(30));

        s.charging = true;
        assert_eq!(next_poll_interval(&s, 0), Duration::from_secs(120));

        assert_eq!(watcher_backoff_delay(0), Duration::from_secs(1));
        assert_eq!(watcher_backoff_delay(1), Duration::from_secs(2));
        assert_eq!(watcher_backoff_delay(2), Duration::from_secs(5));
        assert_eq!(watcher_backoff_delay(3), Duration::from_secs(10));
        assert_eq!(watcher_backoff_delay(4), Duration::from_secs(30));
        assert_eq!(watcher_backoff_delay(99), Duration::from_secs(30));
    }

    #[test]
    fn menu_labels_and_tooltip_include_unsaved_fw_and_escaped_hints() {
        let s = TraySnapshot {
            connected: true,
            connection: Some(ConnectionKind::Dongle24Ghz),
            battery_percent: Some(72),
            pad_fw: Some("V1.2.4".to_owned()),
            dongle_fw: Some("0250917A".to_owned()),
            layout: Some(DpadLayout::BayxSwitch),
            brightness: Some(50),
            vibration_level: Some(100),
            dirty_ram: true,
            access_hint: Some("Hold <View> & <Menu>".to_owned()),
            ..Default::default()
        };

        assert_eq!(
            format_header_label(&s),
            "SuperNova • Dongle 2.4 GHz • 72% • Unsaved"
        );
        assert_eq!(format_save_label(true), "Save to Pad (0x08/03) • Unsaved");
        assert_eq!(format_save_label(false), "Save to Pad (0x08/03)");
        assert_eq!(layout_index(s.layout), 1);
        assert_eq!(brightness_index(s.brightness), 2);
        assert_eq!(vibration_index(s.vibration_level), 2);

        let (title, desc) = build_tooltip_text(&s);
        assert!(title.contains("72%"));
        assert!(title.contains("• Unsaved"));
        assert!(desc.contains("Pad FW: V1.2.4"));
        assert!(desc.contains("Dongle FW: 0250917A"));
        assert!(desc.contains("• Unsaved in RAM"));
        assert!(desc.contains("Hold &lt;View&gt; &amp; &lt;Menu&gt;"));

        let (_, alert_body, critical) = format_battery_alert(BatteryAlertEvent::Critical10(9));
        assert!(critical);
        assert!(alert_body.contains("9%"));
    }

    #[test]
    fn preset_index_mapping_handles_missing_and_intermediate_values() {
        assert_eq!(layout_index(None), 0);
        assert_eq!(layout_index(Some(DpadLayout::AbxyXbox)), 0);
        assert_eq!(layout_index(Some(DpadLayout::BayxSwitch)), 1);

        assert_eq!(brightness_index(None), 0);
        assert_eq!(brightness_index(Some(0)), 0);
        assert_eq!(brightness_index(Some(20)), 1);
        assert_eq!(brightness_index(Some(60)), 2);
        assert_eq!(brightness_index(Some(90)), 3);

        assert_eq!(vibration_index(None), 0);
        assert_eq!(vibration_index(Some(10)), 0);
        assert_eq!(vibration_index(Some(45)), 1);
        assert_eq!(vibration_index(Some(80)), 2);
    }

    #[test]
    fn apply_ipc_status_and_is_low_battery_guards_demo_and_disconnected() {
        let mut snap = TraySnapshot {
            vibration_level: Some(75),
            access_hint: Some("old hint".to_owned()),
            last_error: Some("old error".to_owned()),
            ..Default::default()
        };

        // Connected non-demo syncs vibration_level from StatusSnapshot and clears access_hint/last_error.
        snap.apply_ipc_status(StatusSnapshot {
            connected: true,
            demo: false,
            busy: true,
            connection: Some(ConnectionKind::WiredUsbC),
            battery_percent: Some(20),
            charging: false,
            pad_fw: Some("V1.2.4".to_owned()),
            dongle_fw: None,
            layout: Some(DpadLayout::AbxyXbox),
            brightness: Some(50),
            vibration_level: Some(40),
            dirty_ram: true,
            last_saved_epoch_ms: 0,
            updated_at_epoch_ms: 42,
            ..StatusSnapshot::default()
        });
        assert!(snap.connected);
        assert_eq!(snap.vibration_level, Some(40));
        assert_eq!(snap.access_hint, None);
        assert_eq!(snap.last_error, None);
        assert!(snap.is_low_battery());

        // 21% is not low battery.
        snap.battery_percent = Some(21);
        assert!(!snap.is_low_battery());

        // Charging suppresses low battery.
        snap.battery_percent = Some(10);
        snap.charging = true;
        assert!(!snap.is_low_battery());

        // Demo mode clears vibration_level and suppresses low battery.
        snap.apply_ipc_status(StatusSnapshot {
            connected: true,
            demo: true,
            battery_percent: Some(5),
            charging: false,
            vibration_level: Some(80),
            ..Default::default()
        });
        assert_eq!(snap.vibration_level, None);
        assert!(!snap.is_low_battery());

        // Disconnected non-demo also clears vibration_level and suppresses low battery.
        snap.vibration_level = Some(50);
        snap.apply_ipc_status(StatusSnapshot {
            connected: false,
            demo: false,
            battery_percent: Some(5),
            ..Default::default()
        });
        assert_eq!(snap.vibration_level, None);
        assert!(!snap.is_low_battery());
    }

    #[test]
    fn dirty_ram_persists_across_handover_until_gui_save_or_disconnect() {
        let mut snap = TraySnapshot::default();
        snap.mark_local_dirty(1000);
        assert!(snap.dirty_ram);
        assert_eq!(snap.local_dirty_since_ms, Some(1000));

        // GUI opens with clean local state (last_saved_epoch_ms = 0): tray keeps • Unsaved!
        snap.apply_ipc_status(StatusSnapshot {
            connected: true,
            busy: true,
            dirty_ram: false,
            last_saved_epoch_ms: 0,
            ..Default::default()
        });
        assert!(snap.dirty_ram);
        assert_eq!(snap.local_dirty_since_ms, Some(1000));

        // GUI saves to Flash at t=5000: clears tray • Unsaved!
        snap.apply_ipc_status(StatusSnapshot {
            connected: true,
            busy: false,
            dirty_ram: false,
            last_saved_epoch_ms: 5000,
            ..Default::default()
        });
        assert!(!snap.dirty_ram);
        assert_eq!(snap.local_dirty_since_ms, None);
        assert_eq!(snap.last_seen_saved_ms, 5000);

        // Same-millisecond tray edit after save MUST stay dirty against old save timestamp.
        snap.mark_local_dirty(5000);
        assert_eq!(snap.local_dirty_since_ms, Some(5001));
        snap.apply_ipc_status(StatusSnapshot {
            connected: true,
            dirty_ram: false,
            last_saved_epoch_ms: 5000,
            ..Default::default()
        });
        assert!(snap.dirty_ram);

        // Disconnect clears dirty flag cleanly.
        snap.apply_ipc_status(StatusSnapshot {
            connected: false,
            ..Default::default()
        });
        assert!(!snap.dirty_ram);
        assert_eq!(snap.local_dirty_since_ms, None);

        // mark_saved clears dirty flag and advances last_seen_saved_ms.
        snap.mark_local_dirty(6000);
        snap.mark_saved(7000);
        assert!(!snap.dirty_ram);
        assert_eq!(snap.local_dirty_since_ms, None);
        assert_eq!(snap.last_seen_saved_ms, 7000);
    }

    #[test]
    fn tooltip_covers_wired_busy_and_error_branches() {
        let wired_busy = TraySnapshot {
            connected: true,
            busy: true,
            connection: Some(ConnectionKind::WiredUsbC),
            battery_percent: Some(80),
            access_hint: Some(String::new()),
            last_error: Some("timeout <x>".to_owned()),
            ..Default::default()
        };
        let (_, desc) = build_tooltip_text(&wired_busy);
        assert!(desc.contains("Status: Connected (via GUI)"));
        assert!(desc.contains("Dongle FW: N/A (USB wired)"));
        assert!(!desc.contains("Hint:"));
        assert!(desc.contains("Error: timeout &lt;x&gt;"));

        let offline_busy = TraySnapshot {
            connected: false,
            busy: true,
            last_error: Some(String::new()),
            ..Default::default()
        };
        let (title, desc_off) = build_tooltip_text(&offline_busy);
        assert_eq!(title, "SuperNova — GUI Busy");
        assert!(desc_off.contains("Status: Unavailable (GUI holds device)"));
        assert!(!desc_off.contains("Error:"));
    }

    #[test]
    fn fleet_alert_tracker_isolates_hysteresis_per_device() {
        let mut tracker = FleetAlertTracker::default();
        assert_eq!(
            tracker.update_device("pad-a", true, false, Some(15)),
            Some(BatteryAlertEvent::Low20(15))
        );
        // Repeat on pad-a is suppressed, while pad-b alerts independently.
        assert_eq!(tracker.update_device("pad-a", true, false, Some(14)), None);
        assert_eq!(
            tracker.update_device("pad-b", true, false, Some(8)),
            Some(BatteryAlertEvent::Critical10(8))
        );
        // Recovery on pad-a resets only pad-a.
        assert_eq!(tracker.update_device("pad-a", true, false, Some(25)), None);
        assert_eq!(
            tracker.update_device("pad-a", true, false, Some(19)),
            Some(BatteryAlertEvent::Low20(19))
        );
        assert_eq!(tracker.update_device("pad-b", true, false, Some(5)), None);
        // Missing pad-b resets its hysteresis; present pad-a stays suppressed.
        tracker.mark_missing_disconnected(&["pad-a"]);
        assert_eq!(tracker.update_device("pad-a", true, false, Some(18)), None);
        assert_eq!(
            tracker.update_device("pad-b", true, false, Some(5)),
            Some(BatteryAlertEvent::Critical10(5))
        );
    }

    #[test]
    fn format_fleet_device_line_handles_modes_and_unverified_fw() {
        let mut dev = DeviceSummary {
            id: "021122334402".to_owned(),
            alias: Some("PadBeta".to_owned()),
            battery_percent: Some(45),
            fw_unverified: true,
            ..Default::default()
        };
        assert_eq!(
            format_fleet_device_line(&dev),
            "PadBeta: 45% (FW unverified)"
        );
        dev.battery_percent = None;
        dev.mode = Some("ds4".to_owned());
        dev.fw_unverified = false;
        assert_eq!(format_fleet_device_line(&dev), "PadBeta: DS4 mode");
        dev.charging = true;
        assert_eq!(format_fleet_device_line(&dev), "PadBeta: Charging");

        let busy = DeviceSummary {
            id: "hidraw2".to_owned(),
            alias: Some("PadGamma".to_owned()),
            mode: Some("busy".to_owned()),
            ..Default::default()
        };
        assert_eq!(format_fleet_device_line(&busy), "PadGamma: Busy");
    }

    #[test]
    fn tray_targeting_filters_xinput_and_never_guesses_ambiguous_target() {
        let pad_a = DeviceSummary {
            id: "aabbccddeeff".to_owned(),
            alias: Some("PadAlpha".to_owned()),
            mode: Some("xinput".to_owned()),
            fw_unverified: false,
            ..Default::default()
        };
        let pad_b = DeviceSummary {
            id: "112233445566".to_owned(),
            alias: Some("PadBeta".to_owned()),
            mode: Some("xinput".to_owned()),
            fw_unverified: true,
            ..Default::default()
        };
        let busy = DeviceSummary {
            id: "hidraw9".to_owned(),
            mode: Some("busy".to_owned()),
            ..Default::default()
        };
        let alt = DeviceSummary {
            id: "hidraw0".to_owned(),
            mode: Some("switch_pro".to_owned()),
            ..Default::default()
        };

        // Single XInput pad alongside busy + alt-mode auto-targets that XInput pad.
        let single = TraySnapshot {
            devices: vec![busy.clone(), pad_a.clone(), alt.clone()],
            ..Default::default()
        };
        assert_eq!(selectable_xinput_targets(&single.devices).len(), 1);
        assert_eq!(effective_target_id(&single), Some("aabbccddeeff"));
        assert!(!is_active_target_fw_unverified(&single));

        // Multiple XInput pads without explicit selection return None (fail-closed).
        let multi = TraySnapshot {
            devices: vec![pad_a, pad_b, busy, alt],
            ..Default::default()
        };
        assert_eq!(selectable_xinput_targets(&multi.devices).len(), 2);
        assert_eq!(effective_target_id(&multi), None);
        assert!(!is_active_target_fw_unverified(&multi));

        // Explicit selection routes to PadBeta and surfaces its unverified FW flag.
        let mut targeted = multi;
        targeted.selected_target = Some("112233445566".to_owned());
        assert_eq!(effective_target_id(&targeted), Some("112233445566"));
        assert!(is_active_target_fw_unverified(&targeted));

        // Stale selection falls back to None when multiple XInput pads remain.
        targeted.selected_target = Some("deadbeef0000".to_owned());
        assert_eq!(effective_target_id(&targeted), None);
        assert_eq!(effective_target_selector(&targeted), None);

        // Live hidraw mapping takes precedence for unregistered / busy-mixed pads.
        let mut mapped = single.clone();
        mapped
            .target_selectors
            .insert("aabbccddeeff".to_owned(), "/dev/hidraw5".to_owned());
        assert_eq!(effective_target_selector(&mapped), Some("/dev/hidraw5"));
        // Without hidraw map + busy sibling present, preserve explicit id (never pass None).
        assert_eq!(effective_target_selector(&single), Some("aabbccddeeff"));
        // Single XInput pad with no busy sibling and no hidraw map (GUI IPC) -> None.
        let sole_ipc = TraySnapshot {
            devices: vec![DeviceSummary {
                id: "aabbccddeeff".to_owned(),
                mode: Some("xinput".to_owned()),
                ..Default::default()
            }],
            ..Default::default()
        };
        assert_eq!(effective_target_selector(&sole_ipc), None);
        // Multi-pad explicit selection without hidraw map falls back to DeviceSummary.id.
        targeted.selected_target = Some("112233445566".to_owned());
        assert_eq!(effective_target_selector(&targeted), Some("112233445566"));
    }

    #[test]
    fn assign_slots_respects_fleet_slots_and_fills_free_slots_deterministically() {
        let dev_a = DeviceSummary {
            id: "aaaa".to_owned(),
            alias: Some("PadAlpha".to_owned()),
            mode: Some("xinput".to_owned()),
            battery_percent: Some(80),
            ..Default::default()
        };
        let dev_b = DeviceSummary {
            id: "bbbb".to_owned(),
            alias: Some("Pad Beta".to_owned()), // contains space on purpose
            mode: Some("xinput".to_owned()),
            battery_percent: Some(60),
            ..Default::default()
        };
        let dev_c = DeviceSummary {
            id: "cccc".to_owned(),
            alias: Some("PadGamma".to_owned()),
            mode: Some("switch_pro".to_owned()),
            ..Default::default()
        };
        let dev_d = DeviceSummary {
            id: "dddd".to_owned(),
            mode: Some("ds4".to_owned()),
            ..Default::default()
        };

        let mut meta = BTreeMap::new();
        meta.insert(
            "bbbb".to_owned(),
            PadMeta {
                slot: Some(3),
                panel_color: Some([0x11, 0x22, 0x33]),
            },
        );
        // Duplicate slot request falls back cleanly to a free slot.
        meta.insert(
            "cccc".to_owned(),
            PadMeta {
                slot: Some(3),
                panel_color: None,
            },
        );

        let devices = vec![dev_d, dev_c.clone(), dev_b.clone(), dev_a];
        let assigned = assign_slots(&devices, &meta);
        assert_eq!(assigned.len(), 3);
        assert_eq!(assigned[0].0, 1);
        assert_eq!(assigned[0].1.id, "aaaa");
        assert_eq!(assigned[1].0, 2);
        assert_eq!(assigned[1].1.id, "cccc");
        assert_eq!(assigned[2].0, 3);
        assert_eq!(assigned[2].1.id, "bbbb");

        // GUI selector MUST never return an alias with spaces.
        let mut hidraws = BTreeMap::new();
        assert_eq!(
            safe_gui_device_selector(&dev_b, &hidraws),
            Some("bbbb".to_owned())
        );
        hidraws.insert("bbbb".to_owned(), "/dev/hidraw2".to_owned());
        assert_eq!(
            safe_gui_device_selector(&dev_b, &hidraws),
            Some("/dev/hidraw2".to_owned())
        );
        let mac_only = DeviceSummary {
            id: "bad alias".to_owned(),
            alias: Some("My Pad".to_owned()),
            pad_mac: Some("02:00:00:00:00:01".to_owned()),
            ..Default::default()
        };
        assert_eq!(
            safe_gui_device_selector(&mac_only, &BTreeMap::new()),
            Some("02:00:00:00:00:01".to_owned())
        );
        let invalid_only = DeviceSummary {
            id: "bad alias".to_owned(),
            alias: Some("My Pad".to_owned()),
            pad_mac: None,
            ..Default::default()
        };
        assert_eq!(
            safe_gui_device_selector(&invalid_only, &BTreeMap::new()),
            None
        );
    }

    #[test]
    fn icon_cache_delta_rerenders_only_on_meaningful_changes() {
        let base = PadIconCacheKey {
            slot: 1,
            accent_rgb: [0x38, 0xBD, 0xF8],
            mode: PadIconMode::Active,
            battery_percent: Some(80),
            charging: false,
        };
        assert!(icon_state_needs_rerender(None, &base));
        assert!(!icon_state_needs_rerender(Some(&base), &base));

        // 4% drift away from thresholds does NOT re-render.
        let small = PadIconCacheKey {
            battery_percent: Some(76),
            ..base
        };
        assert!(!icon_state_needs_rerender(Some(&base), &small));

        // 5% jump DOES re-render.
        let jump5 = PadIconCacheKey {
            battery_percent: Some(75),
            ..base
        };
        assert!(icon_state_needs_rerender(Some(&base), &jump5));

        // Crossing 50%, 20%, and 15% by 1% DOES re-render.
        for (from, to) in [(50, 49), (20, 19), (15, 14)] {
            let a = PadIconCacheKey {
                battery_percent: Some(from),
                ..base
            };
            let b = PadIconCacheKey {
                battery_percent: Some(to),
                ..base
            };
            assert!(
                icon_state_needs_rerender(Some(&a), &b),
                "crossing {from}->{to} must re-render"
            );
        }

        // Charging, mode, slot, accent, and Some<->None DO re-render.
        assert!(icon_state_needs_rerender(
            Some(&base),
            &PadIconCacheKey {
                charging: true,
                ..base
            }
        ));
        assert!(icon_state_needs_rerender(
            Some(&base),
            &PadIconCacheKey {
                mode: PadIconMode::AltMode,
                ..base
            }
        ));
        assert!(icon_state_needs_rerender(
            Some(&base),
            &PadIconCacheKey { slot: 2, ..base }
        ));
        assert!(icon_state_needs_rerender(
            Some(&base),
            &PadIconCacheKey {
                accent_rgb: [0xF4, 0x72, 0xB6],
                ..base
            }
        ));
        assert!(icon_state_needs_rerender(
            Some(&base),
            &PadIconCacheKey {
                battery_percent: None,
                ..base
            }
        ));
    }

    #[test]
    fn build_assigned_pads_marks_alt_mode_read_only_without_fake_battery() {
        let mut snap = TraySnapshot {
            connected: true,
            devices: vec![
                DeviceSummary {
                    id: "pad1".to_owned(),
                    alias: Some("PadAlpha".to_owned()),
                    mode: Some("xinput".to_owned()),
                    connection: Some(ConnectionKind::Dongle24Ghz),
                    battery_percent: Some(85),
                    ..Default::default()
                },
                DeviceSummary {
                    id: "hidraw2".to_owned(),
                    alias: Some("PadBeta".to_owned()),
                    mode: Some("switch_pro".to_owned()),
                    battery_percent: Some(99), // ignored for alt-mode icon key
                    ..Default::default()
                },
            ],
            ..Default::default()
        };
        snap.target_selectors
            .insert("pad1".to_owned(), "/dev/hidraw0".to_owned());

        let pads = build_assigned_pads(&snap);
        assert_eq!(pads.len(), 2);
        let p_alt = &pads[0];
        assert_eq!(p_alt.sni_id, "supernova-pad-1");
        assert!(p_alt.is_alt_mode);
        assert!(p_alt.read_only);
        assert!(!p_alt.can_write);
        assert_eq!(pad_icon_cache_key(p_alt).mode, PadIconMode::AltMode);
        assert_eq!(pad_icon_cache_key(p_alt).battery_percent, None);
        assert_eq!(
            pad_read_only_note(p_alt, false),
            Some("Mode: Switch Pro boot-probe (read-only — see `supernova-ctl doctor usb`)")
        );

        let p_xi = &pads[1];
        assert_eq!(p_xi.sni_id, "supernova-pad-2");
        assert!(p_xi.can_write);
        assert_eq!(p_xi.gui_selector.as_deref(), Some("/dev/hidraw0"));
        assert!(!pad_is_low_battery(p_xi, false));
        assert_eq!(pad_read_only_note(p_xi, false), None);

        // Exact battery_band boundary coverage (catches < vs == mutants).
        assert_eq!(battery_band(0), 0);
        assert_eq!(battery_band(10), 0);
        assert_eq!(battery_band(14), 0);
        assert_eq!(battery_band(15), 1);
        assert_eq!(battery_band(18), 1);
        assert_eq!(battery_band(19), 1);
        assert_eq!(battery_band(20), 2);
        assert_eq!(battery_band(35), 2);
        assert_eq!(battery_band(49), 2);
        assert_eq!(battery_band(50), 3);
        assert_eq!(battery_band(85), 3);

        // Alt-mode charging=true MUST still suppress charging icon state; active charging=true keeps it.
        let mut alt_charge = p_alt.clone();
        alt_charge.device.charging = true;
        assert!(!pad_icon_cache_key(&alt_charge).charging);
        let mut xi_charge = p_xi.clone();
        xi_charge.device.charging = true;
        assert!(pad_icon_cache_key(&xi_charge).charging);

        // DS4, busy, demo, unverified FW read-only notes and flags.
        let ds4_snap = TraySnapshot {
            connected: true,
            dirty_ram: true,
            devices: vec![DeviceSummary {
                id: "ds4_1".to_owned(),
                mode: Some("ds4".to_owned()),
                ..Default::default()
            }],
            ..Default::default()
        };
        let ds4_pad = &build_assigned_pads(&ds4_snap)[0];
        assert!(ds4_pad.read_only);
        assert!(ds4_pad.dirty_ram);
        assert!(!ds4_pad.is_busy);
        assert_eq!(
            pad_read_only_note(ds4_pad, false),
            Some("Mode: DS4 (read-only — hold View+Menu 2-3s for XInput)")
        );
        assert_eq!(
            pad_read_only_note(ds4_pad, true),
            Some("Mode: Demo (read-only)")
        );

        let x360_snap = TraySnapshot {
            connected: true,
            devices: vec![DeviceSummary {
                id: "usb:2-3".to_owned(),
                alias: Some("PadGamma".to_owned()),
                mode: Some("x360_generic".to_owned()),
                ..Default::default()
            }],
            ..Default::default()
        };
        let x360_pad = &build_assigned_pads(&x360_snap)[0];
        assert!(x360_pad.is_alt_mode);
        assert!(x360_pad.read_only);
        assert!(!x360_pad.can_write);
        assert_eq!(
            format_pad_header_label(x360_pad, false),
            "Pad 1 • PadGamma • Generic Xbox 360 (read-only)"
        );
        assert_eq!(
            pad_read_only_note(x360_pad, false),
            Some("Mode: Xbox 360 (read-only — hold M + Home 3 s for GameSir mode)")
        );
        let (x360_title, _) = build_pad_tooltip_text(x360_pad, false, None);
        assert_eq!(
            x360_title,
            "Pad 1 (PadGamma) — Generic Xbox 360 (read-only)"
        );
        assert_eq!(
            format_fleet_device_line(&x360_pad.device),
            "PadGamma: Generic Xbox 360 mode"
        );

        let busy_snap = TraySnapshot {
            connected: true,
            dirty_ram: true,
            devices: vec![DeviceSummary {
                id: "busy_1".to_owned(),
                mode: Some("busy".to_owned()),
                ..Default::default()
            }],
            ..Default::default()
        };
        let busy_pad = &build_assigned_pads(&busy_snap)[0];
        assert!(busy_pad.is_busy);
        assert!(!busy_pad.is_gui_busy);
        assert!(busy_pad.read_only);
        assert!(!busy_pad.can_write);
        assert_eq!(
            pad_read_only_note(busy_pad, false),
            Some("Mode: Busy (device lock held)")
        );

        let gui_busy_snap = TraySnapshot {
            connected: true,
            devices: vec![DeviceSummary {
                id: "busy_gui".to_owned(),
                mode: Some("gui_busy".to_owned()),
                ..Default::default()
            }],
            ..Default::default()
        };
        let gui_busy_pad = &build_assigned_pads(&gui_busy_snap)[0];
        assert!(gui_busy_pad.is_busy);
        assert!(gui_busy_pad.is_gui_busy);
        assert!(gui_busy_pad.read_only);
        assert!(!gui_busy_pad.can_write);
        assert_eq!(
            pad_read_only_note(gui_busy_pad, false),
            Some("Mode: Read-only (telemetry synced from GUI)")
        );

        let unverified_snap = TraySnapshot {
            connected: true,
            demo: false,
            dirty_ram: true,
            devices: vec![DeviceSummary {
                id: "old_1".to_owned(),
                mode: Some("xinput".to_owned()),
                fw_unverified: true,
                ..Default::default()
            }],
            ..Default::default()
        };
        let unv_pad = &build_assigned_pads(&unverified_snap)[0];
        assert!(unv_pad.read_only);
        assert!(!unv_pad.can_write);
        assert!(unv_pad.dirty_ram);
        assert_eq!(
            pad_read_only_note(unv_pad, false),
            Some("Mode: Read-only (FW unverified)")
        );

        let demo_snap = TraySnapshot {
            connected: true,
            demo: true,
            dirty_ram: true,
            devices: vec![DeviceSummary {
                id: "demo_1".to_owned(),
                mode: Some("xinput".to_owned()),
                fw_unverified: false,
                ..Default::default()
            }],
            ..Default::default()
        };
        let demo_pad = &build_assigned_pads(&demo_snap)[0];
        assert!(demo_pad.read_only);
        assert!(!demo_pad.can_write);
        // Demo suppresses primary fallback dirty_ram.
        assert!(!demo_pad.dirty_ram);

        // Two XInput pads with global dirty_ram=true MUST NOT leak dirty_ram onto either pad.
        let multi_dirty = TraySnapshot {
            connected: true,
            dirty_ram: true,
            devices: vec![
                DeviceSummary {
                    id: "p1".to_owned(),
                    mode: Some("xinput".to_owned()),
                    ..Default::default()
                },
                DeviceSummary {
                    id: "p2".to_owned(),
                    mode: Some("xinput".to_owned()),
                    ..Default::default()
                },
            ],
            ..Default::default()
        };
        for pad in build_assigned_pads(&multi_dirty) {
            assert!(!pad.dirty_ram);
            assert!(pad.can_write);
            assert!(!pad.read_only);
        }
    }

    #[test]
    fn busy_retry_interval_overrides_active_and_charging_intervals() {
        let mut s = TraySnapshot {
            connected: true,
            charging: true,
            devices: vec![
                DeviceSummary {
                    id: "pad1".to_owned(),
                    mode: Some("xinput".to_owned()),
                    ..Default::default()
                },
                DeviceSummary {
                    id: "pad2".to_owned(),
                    mode: Some("busy".to_owned()),
                    ..Default::default()
                },
            ],
            ..Default::default()
        };
        assert_eq!(
            next_poll_interval(&s, 0),
            Duration::from_secs(POLL_BUSY_RETRY_SECS)
        );
        s.devices[1].mode = Some("gui_busy".to_owned());
        assert_eq!(
            next_poll_interval(&s, 5),
            Duration::from_secs(POLL_BUSY_RETRY_SECS)
        );
        s.devices[1].mode = Some("xinput".to_owned());
        assert_eq!(
            next_poll_interval(&s, 0),
            Duration::from_secs(POLL_CHARGING_IDLE_SECS)
        );
        s.busy = true;
        assert_eq!(
            next_poll_interval(&s, 0),
            Duration::from_secs(POLL_BUSY_RETRY_SECS)
        );
    }

    #[test]
    fn carry_forward_busy_telemetry_preserves_matching_pad_only() {
        let prev = vec![
            DeviceSummary {
                id: "aabbccddeeff".to_owned(),
                alias: Some("PadAlpha".to_owned()),
                pad_mac: Some("AA:BB:CC:DD:EE:FF".to_owned()),
                connection: Some(ConnectionKind::Dongle24Ghz),
                mode: Some("xinput".to_owned()),
                battery_percent: Some(97),
                charging: false,
                ..Default::default()
            },
            DeviceSummary {
                id: "112233445566".to_owned(),
                alias: Some("PadBeta".to_owned()),
                pad_mac: Some("11:22:33:44:55:66".to_owned()),
                connection: Some(ConnectionKind::WiredUsbC),
                mode: Some("xinput".to_owned()),
                battery_percent: Some(93),
                charging: true,
                ..Default::default()
            },
        ];

        let mut cur = vec![
            DeviceSummary {
                id: "hidraw0".to_owned(),
                alias: Some("PadAlpha".to_owned()),
                pad_mac: Some("aa-bb-cc-dd-ee-ff".to_owned()),
                mode: Some("busy".to_owned()),
                battery_percent: None,
                charging: false,
                connection: None,
                ..Default::default()
            },
            DeviceSummary {
                id: "unknown_busy".to_owned(),
                pad_mac: Some("99:88:77:66:55:44".to_owned()),
                mode: Some("busy".to_owned()),
                battery_percent: None,
                ..Default::default()
            },
            DeviceSummary {
                id: "112233445566".to_owned(),
                alias: Some("PadBeta".to_owned()),
                pad_mac: Some("11:22:33:44:55:66".to_owned()),
                mode: Some("xinput".to_owned()),
                battery_percent: Some(91),
                charging: false,
                connection: Some(ConnectionKind::WiredUsbC),
                ..Default::default()
            },
        ];

        carry_forward_busy_device_telemetry(&mut cur, &prev);

        assert_eq!(cur[0].battery_percent, Some(97));
        assert!(!cur[0].charging);
        assert_eq!(cur[0].connection, Some(ConnectionKind::Dongle24Ghz));
        // Unmatched busy pad stays unknown (zero cross-pad leak).
        assert_eq!(cur[1].battery_percent, None);
        assert_eq!(cur[1].connection, None);
        // Fresh non-busy pad keeps its new reading.
        assert_eq!(cur[2].battery_percent, Some(91));
        assert!(!cur[2].charging);

        // Fresh IPC battery on a busy pad is never overwritten by older telemetry.
        let mut fresh_ipc = vec![DeviceSummary {
            id: "aabbccddeeff".to_owned(),
            pad_mac: Some("aa:bb:cc:dd:ee:ff".to_owned()),
            mode: Some("gui_busy".to_owned()),
            battery_percent: Some(88),
            charging: true,
            connection: None,
            ..Default::default()
        }];
        carry_forward_busy_device_telemetry(&mut fresh_ipc, &prev);
        assert_eq!(fresh_ipc[0].battery_percent, Some(88));
        assert!(fresh_ipc[0].charging);
        assert_eq!(fresh_ipc[0].connection, Some(ConnectionKind::Dongle24Ghz));

        // Charging with unknown percentage must NOT be overwritten by older non-charging reading.
        let mut charging_unknown = vec![DeviceSummary {
            id: "aabbccddeeff".to_owned(),
            pad_mac: Some("aa:bb:cc:dd:ee:ff".to_owned()),
            mode: Some("gui_busy".to_owned()),
            battery_percent: None,
            charging: true,
            connection: None,
            ..Default::default()
        }];
        carry_forward_busy_device_telemetry(&mut charging_unknown, &prev);
        assert_eq!(charging_unknown[0].battery_percent, None);
        assert!(charging_unknown[0].charging);
        assert_eq!(
            charging_unknown[0].connection,
            Some(ConnectionKind::Dongle24Ghz)
        );

        // Fallback to exact id when MAC is absent or one side is malformed (< 12 hex digits).
        let mut by_id = vec![
            DeviceSummary {
                id: "112233445566".to_owned(),
                pad_mac: Some("11:22".to_owned()),
                mode: Some("busy".to_owned()),
                battery_percent: None,
                ..Default::default()
            },
            DeviceSummary {
                id: "no_such_id".to_owned(),
                pad_mac: None,
                mode: Some("busy".to_owned()),
                battery_percent: None,
                ..Default::default()
            },
        ];
        carry_forward_busy_device_telemetry(&mut by_id, &prev);
        assert_eq!(by_id[0].battery_percent, Some(93));
        assert!(by_id[0].charging);
        assert_eq!(by_id[0].connection, Some(ConnectionKind::WiredUsbC));
        assert_eq!(by_id[1].battery_percent, None);
    }

    #[test]
    fn busy_tooltip_and_header_show_battery_and_distinguish_gui_vs_lock() {
        let gui_snap = TraySnapshot {
            connected: true,
            devices: vec![DeviceSummary {
                id: "aabbccddeeff".to_owned(),
                alias: Some("PadAlpha".to_owned()),
                mode: Some("gui_busy".to_owned()),
                battery_percent: Some(97),
                connection: Some(ConnectionKind::Dongle24Ghz),
                ..Default::default()
            }],
            ..Default::default()
        };
        let gui_pad = &build_assigned_pads(&gui_snap)[0];
        assert_eq!(
            format_pad_header_label(gui_pad, false),
            "Pad 1 • PadAlpha • 97% • GUI Active"
        );
        let (title, desc) = build_pad_tooltip_text(gui_pad, false, None);
        assert_eq!(title, "Pad 1 (PadAlpha) — 97% • GUI Active");
        assert!(desc.contains("Mode: Read-only (telemetry synced from GUI)"));
        assert!(desc.contains("Battery: 97%"));

        let lock_with_bat_snap = TraySnapshot {
            connected: true,
            devices: vec![DeviceSummary {
                id: "aabbccddeeff".to_owned(),
                alias: Some("PadAlpha".to_owned()),
                mode: Some("busy".to_owned()),
                battery_percent: Some(97),
                ..Default::default()
            }],
            ..Default::default()
        };
        let lock_bat_pad = &build_assigned_pads(&lock_with_bat_snap)[0];
        assert_eq!(
            format_pad_header_label(lock_bat_pad, false),
            "Pad 1 • PadAlpha • 97% • Busy"
        );
        let (title, desc) = build_pad_tooltip_text(lock_bat_pad, false, None);
        assert_eq!(title, "Pad 1 (PadAlpha) — 97% • Busy");
        assert!(desc.contains("Mode: Busy (device lock held)"));
        assert!(desc.contains("Battery: 97%"));
        assert!(!desc.contains("telemetry synced from GUI"));

        let lock_no_bat_snap = TraySnapshot {
            connected: true,
            devices: vec![DeviceSummary {
                id: "hidraw0".to_owned(),
                alias: Some("PadAlpha".to_owned()),
                mode: Some("busy".to_owned()),
                battery_percent: None,
                charging: false,
                ..Default::default()
            }],
            ..Default::default()
        };
        let lock_no_bat_pad = &build_assigned_pads(&lock_no_bat_snap)[0];
        assert_eq!(
            format_pad_header_label(lock_no_bat_pad, false),
            "Pad 1 • PadAlpha • Busy"
        );
        let (title, desc) = build_pad_tooltip_text(lock_no_bat_pad, false, None);
        assert_eq!(title, "Pad 1 (PadAlpha) — Busy");
        assert!(desc.contains("Mode: Busy (device lock held)"));
        assert!(!desc.contains("Battery:"));

        let gui_no_bat_snap = TraySnapshot {
            connected: true,
            devices: vec![DeviceSummary {
                id: "hidraw0".to_owned(),
                alias: Some("PadAlpha".to_owned()),
                mode: Some("gui_busy".to_owned()),
                battery_percent: None,
                charging: false,
                ..Default::default()
            }],
            ..Default::default()
        };
        let gui_no_bat_pad = &build_assigned_pads(&gui_no_bat_snap)[0];
        assert_eq!(
            format_pad_header_label(gui_no_bat_pad, false),
            "Pad 1 • PadAlpha • GUI Active"
        );
        let (title, desc) = build_pad_tooltip_text(gui_no_bat_pad, false, None);
        assert_eq!(title, "Pad 1 (PadAlpha) — GUI Active");
        assert!(desc.contains("Mode: Read-only (telemetry synced from GUI)"));
        assert!(!desc.contains("Battery:"));

        let gui_charging_no_pct_snap = TraySnapshot {
            connected: true,
            devices: vec![DeviceSummary {
                id: "hidraw0".to_owned(),
                alias: Some("PadAlpha".to_owned()),
                mode: Some("gui_busy".to_owned()),
                battery_percent: None,
                charging: true,
                ..Default::default()
            }],
            ..Default::default()
        };
        let gui_charging_pad = &build_assigned_pads(&gui_charging_no_pct_snap)[0];
        let (title, desc) = build_pad_tooltip_text(gui_charging_pad, false, None);
        assert_eq!(title, "Pad 1 (PadAlpha) — Charging • GUI Active");
        assert!(desc.contains("Battery: Charging"));
    }

    #[test]
    fn apply_ipc_status_synthesizes_gui_busy_device_and_upgrades_existing() {
        // Single-pad IPC with empty devices synthesizes a gui_busy DeviceSummary.
        let mut snap = TraySnapshot::default();
        snap.apply_ipc_status(StatusSnapshot {
            connected: true,
            demo: false,
            busy: true,
            connection: Some(ConnectionKind::Dongle24Ghz),
            battery_percent: Some(97),
            charging: false,
            pad_fw: Some("V1.2.4".to_owned()),
            dongle_fw: Some("0250917A".to_owned()),
            pad_mac: Some("AA:BB:CC:DD:EE:FF".to_owned()),
            alias: Some("PadAlpha".to_owned()),
            ..Default::default()
        });
        assert_eq!(snap.devices.len(), 1);
        assert_eq!(snap.devices[0].id, "aabbccddeeff");
        assert_eq!(snap.devices[0].alias.as_deref(), Some("PadAlpha"));
        assert_eq!(snap.devices[0].mode.as_deref(), Some("gui_busy"));
        assert_eq!(snap.devices[0].battery_percent, Some(97));
        assert_eq!(
            snap.devices[0].connection,
            Some(ConnectionKind::Dongle24Ghz)
        );
        assert_eq!(snap.devices[0].pad_fw.as_deref(), Some("V1.2.4"));
        assert_eq!(snap.devices[0].dongle_fw.as_deref(), Some("0250917A"));

        let assigned = build_assigned_pads(&snap);
        assert_eq!(assigned.len(), 1);
        assert!(assigned[0].is_busy);
        assert!(assigned[0].is_gui_busy);
        assert_eq!(
            pad_read_only_note(&assigned[0], false),
            Some("Mode: Read-only (telemetry synced from GUI)")
        );

        // Open idle GUI (busy=false) with absent/malformed MAC synthesizes "xinput" as "primary".
        snap.apply_ipc_status(StatusSnapshot {
            connected: true,
            demo: false,
            busy: false,
            pad_mac: Some("aa:bb".to_owned()),
            battery_percent: Some(90),
            ..Default::default()
        });
        assert_eq!(snap.devices.len(), 1);
        assert_eq!(snap.devices[0].id, "primary");
        assert_eq!(snap.devices[0].mode.as_deref(), Some("xinput"));

        // Demo or disconnected must NOT synthesize devices.
        snap.apply_ipc_status(StatusSnapshot {
            connected: true,
            demo: true,
            busy: true,
            ..Default::default()
        });
        assert!(snap.devices.is_empty());

        snap.apply_ipc_status(StatusSnapshot {
            connected: false,
            demo: false,
            busy: true,
            ..Default::default()
        });
        assert!(snap.devices.is_empty());

        // Existing multi-device list upgrades ONLY the MAC-matching "busy" entry to "gui_busy".
        snap.apply_ipc_status(StatusSnapshot {
            connected: true,
            demo: false,
            busy: true,
            pad_mac: Some("aa-bb-cc-dd-ee-ff".to_owned()),
            devices: vec![
                DeviceSummary {
                    id: "aabbccddeeff".to_owned(),
                    pad_mac: Some("AA:BB:CC:DD:EE:FF".to_owned()),
                    mode: Some("busy".to_owned()),
                    ..Default::default()
                },
                DeviceSummary {
                    id: "112233445566".to_owned(),
                    pad_mac: Some("11:22:33:44:55:66".to_owned()),
                    mode: Some("busy".to_owned()),
                    ..Default::default()
                },
            ],
            ..Default::default()
        });
        assert_eq!(snap.devices[0].mode.as_deref(), Some("gui_busy"));
        assert_eq!(snap.devices[1].mode.as_deref(), Some("busy"));

        // Single existing "busy" entry without IPC pad_mac still upgrades to "gui_busy".
        snap.apply_ipc_status(StatusSnapshot {
            connected: true,
            demo: false,
            busy: true,
            pad_mac: None,
            devices: vec![DeviceSummary {
                id: "hidraw0".to_owned(),
                mode: Some("busy".to_owned()),
                ..Default::default()
            }],
            ..Default::default()
        });
        assert_eq!(snap.devices[0].mode.as_deref(), Some("gui_busy"));

        // Single existing "xinput" entry must stay "xinput" even if status.busy=true.
        snap.apply_ipc_status(StatusSnapshot {
            connected: true,
            demo: false,
            busy: true,
            pad_mac: None,
            devices: vec![DeviceSummary {
                id: "hidraw0".to_owned(),
                mode: Some("xinput".to_owned()),
                ..Default::default()
            }],
            ..Default::default()
        });
        assert_eq!(snap.devices[0].mode.as_deref(), Some("xinput"));
    }

    #[test]
    fn update_menu_label_normalizes_version_prefix() {
        assert_eq!(
            format_update_menu_label("0.4.0"),
            "Update available: v0.4.0"
        );
        assert_eq!(
            format_update_menu_label("v0.4.1"),
            "Update available: v0.4.1"
        );
        assert_eq!(
            format_update_menu_label("V0.5.0-rc.1"),
            "Update available: v0.5.0-rc.1"
        );
    }

    #[test]
    fn should_poll_update_cache_respects_ttl_and_clock_skew() {
        assert!(should_poll_update_cache(None, 1_000));
        assert!(!should_poll_update_cache(Some(1_000), 1_000));
        assert!(!should_poll_update_cache(
            Some(1_000),
            1_000 + RELEASE_CACHE_TTL_SECS - 1
        ));
        assert!(should_poll_update_cache(
            Some(1_000),
            1_000 + RELEASE_CACHE_TTL_SECS
        ));
        assert!(should_poll_update_cache(Some(2_000), 1_000));
    }

    #[test]
    fn extract_available_update_requires_enabled_and_available_report() {
        use supernova_core::update::{InstallOrigin, UPDATE_CHECK_FORMAT};
        let base = UpdateCheckReport {
            format: UPDATE_CHECK_FORMAT.to_owned(),
            repo: "Gbur79/supernova-ctl".to_owned(),
            current_version: "0.3.0".to_owned(),
            origin: InstallOrigin::StandaloneUser,
            auto_check_enabled: true,
            disabled_by_env: false,
            update_available: true,
            latest_version: Some("v0.4.0".to_owned()),
            release_url: None,
            asset_ready: true,
            asset_name: None,
            from_cache: false,
            checked_at_epoch_secs: Some(100),
            status_note: None,
            preserved_paths: vec![],
        };
        assert_eq!(extract_available_update(&base).as_deref(), Some("0.4.0"));

        let mut not_available = base.clone();
        not_available.update_available = false;
        assert_eq!(extract_available_update(&not_available), None);

        let mut env_disabled = base.clone();
        env_disabled.disabled_by_env = true;
        assert_eq!(extract_available_update(&env_disabled), None);

        let mut pref_disabled = base.clone();
        pref_disabled.auto_check_enabled = false;
        assert_eq!(extract_available_update(&pref_disabled), None);

        let mut no_latest = base;
        no_latest.latest_version = None;
        assert_eq!(extract_available_update(&no_latest), None);
    }
}
