//! Headless state model, battery alert hysteresis, adaptive polling intervals,
//! XML escaping for D-Bus markup, and tooltip/menu text formatting.

use std::time::Duration;

use supernova_core::ipc::StatusSnapshot;
use supernova_core::model::{ConnectionKind, DpadLayout};

/// D-Bus `StatusNotifierWatcher` reconnect backoff sequence (seconds).
pub const WATCHER_BACKOFF_SECS: [u64; 5] = [1, 2, 5, 10, 30];

/// Active polling interval when controller is connected and discharging.
pub const POLL_ACTIVE_SECS: u64 = 30;

/// Relaxed polling interval when controller is connected and charging.
pub const POLL_CHARGING_IDLE_SECS: u64 = 120;

/// Backoff sequence when device is missing, asleep, or unreadable.
pub const POLL_DISCONNECTED_BACKOFF_SECS: [u64; 5] = [10, 20, 40, 60, 120];

/// Battery alert thresholds and hysteresis recovery floor.
pub const BATTERY_LOW_PERCENT: u8 = 20;
pub const BATTERY_CRITICAL_PERCENT: u8 = 10;
pub const BATTERY_RESET_PERCENT: u8 = 25;

/// Quick-menu brightness presets (`0%`, `25%`, `50%`, `100%`).
pub const BRIGHTNESS_PRESETS: [u8; 4] = [0, 25, 50, 100];

/// Quick-menu vibration presets (`Off`, `50%`, `100%`).
pub const VIBRATION_PRESETS: [u8; 3] = [0, 50, 100];

/// Non-blocking user actions emitted by the `ksni` menu callbacks to the worker thread.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MenuAction {
    OpenGui,
    SetLayout(DpadLayout),
    SetBrightness(u8),
    SetVibration(u8),
    SaveToPad,
    RefreshNow,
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
    pub updated_at_epoch_ms: u64,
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

/// Computes the next hardware/IPC polling interval according to device state.
#[must_use]
pub fn next_poll_interval(state: &TraySnapshot, consecutive_misses: u32) -> Duration {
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
#[must_use]
pub fn format_header_label(state: &TraySnapshot) -> String {
    let mut parts = Vec::with_capacity(4);
    parts.push("SuperNova".to_owned());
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

/// Formats the explicit Flash save action label.
#[must_use]
pub fn format_save_label(dirty_ram: bool) -> String {
    if dirty_ram {
        "Save to Pad (0x08/03) • Unsaved".to_owned()
    } else {
        "Save to Pad (0x08/03)".to_owned()
    }
}

/// Returns `(title, xml_escaped_description)` for the SNI tray tooltip.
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
        assert_eq!(next_poll_interval(&s, 0), Duration::from_secs(10));
        assert_eq!(next_poll_interval(&s, 1), Duration::from_secs(20));
        assert_eq!(next_poll_interval(&s, 2), Duration::from_secs(40));
        assert_eq!(next_poll_interval(&s, 3), Duration::from_secs(60));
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
}
