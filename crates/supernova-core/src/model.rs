//! Typed domain model for GameSir Super Nova (`T4NPro`).
//! Newtypes and enums enforce hardware bounds before anything reaches the wire.

use crate::error::CoreError;
use serde::{Deserialize, Serialize};
use std::fmt;

/// Bounded percentage `0..=100`. Prevents out-of-range values like `255`
/// (which the T4NPro firmware accepts in RAM without clamping).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(try_from = "u8", into = "u8")]
pub struct Percent(u8);

impl Percent {
    pub const ZERO: Self = Self(0);
    pub const MAX: Self = Self(100);

    pub fn new(value: u8) -> Result<Self, CoreError> {
        if value <= 100 {
            Ok(Self(value))
        } else {
            Err(CoreError::InvalidValue {
                field: "percent",
                detail: format!("{value} out of range 0..=100"),
            })
        }
    }

    #[must_use]
    pub const fn get(self) -> u8 {
        self.0
    }
}

impl TryFrom<u8> for Percent {
    type Error = CoreError;
    fn try_from(value: u8) -> Result<Self, Self::Error> {
        Self::new(value)
    }
}

impl From<Percent> for u8 {
    fn from(value: Percent) -> Self {
        value.0
    }
}

impl fmt::Display for Percent {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}%", self.0)
    }
}

/// Raw wire hue `0..=255` mapping linearly to `0..360°`.
/// Stored natively to avoid GameSir Connect's `trunc()` drift bug (`0x2a -> 0x29`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct WireHue(pub u8);

impl WireHue {
    #[must_use]
    pub fn to_degrees_rounded(self) -> u16 {
        ((u32::from(self.0) * 360 + 127) / 255) as u16
    }

    #[must_use]
    pub fn from_degrees_rounded(deg: u16) -> Self {
        let wrapped = u32::from(deg % 360);
        Self(((wrapped * 255 + 180) / 360) as u8)
    }
}

/// Macro timing unit in 8 ms ticks (`timeScale = 8` on T4NPro).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct MacroTick(pub u16);

impl MacroTick {
    pub const MS_PER_TICK: u32 = 8;

    #[must_use]
    pub fn from_ms_rounded(ms: u32) -> Self {
        let ticks = (ms.saturating_add(Self::MS_PER_TICK / 2)) / Self::MS_PER_TICK;
        Self(u16::try_from(ticks).unwrap_or(u16::MAX))
    }

    #[must_use]
    pub const fn to_ms(self) -> u32 {
        (self.0 as u32) * Self::MS_PER_TICK
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ConnectionKind {
    Dongle24Ghz,
    WiredUsbC,
}

impl fmt::Display for ConnectionKind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Dongle24Ghz => f.write_str("Dongle 2.4 GHz (3537:103e)"),
            Self::WiredUsbC => f.write_str("Wired USB-C (3537:100e)"),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct DeviceInfo {
    pub device_type: u8,
    pub fw_major: u8,
    pub fw_minor: u8,
    pub fw_patch: u8,
    pub mac: [u8; 6],
    /// `None` when charging (`0xFF` on the wire).
    pub battery_percent: Option<u8>,
    pub charging: bool,
    pub theme_id: u8,
}

impl DeviceInfo {
    #[must_use]
    pub fn firmware_string(&self) -> String {
        format!("V{}.{}.{}", self.fw_major, self.fw_minor, self.fw_patch)
    }

    #[must_use]
    pub fn mac_string(&self) -> String {
        format_mac(&self.mac)
    }
}

/// Formats a 6-byte hardware MAC address as lowercase colon-separated hex.
#[must_use]
pub fn format_mac(mac: &[u8; 6]) -> String {
    let [a, b, c, d, e, f] = *mac;
    format!("{a:02x}:{b:02x}:{c:02x}:{d:02x}:{e:02x}:{f:02x}")
}

/// Formats a 6-byte hardware MAC address as 12 lowercase hex chars without separators.
#[must_use]
pub fn mac_hex(mac: &[u8; 6]) -> String {
    let [a, b, c, d, e, f] = *mac;
    format!("{a:02x}{b:02x}{c:02x}{d:02x}{e:02x}{f:02x}")
}

/// Reverses byte order of a 6-byte MAC address (`GetDeviceInfo.mac` LE ↔ DS4 `HID_UNIQ` BE).
#[must_use]
pub const fn reverse_mac(mac: [u8; 6]) -> [u8; 6] {
    [mac[5], mac[4], mac[3], mac[2], mac[1], mac[0]]
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct VersionInfo {
    pub dev_id: u8,
    pub engineer: [u8; 3],
    pub protocol: [u8; 3],
    pub firmware: [u8; 4],
    pub hardware: [u8; 3],
}

impl VersionInfo {
    #[must_use]
    pub fn firmware_hex(&self) -> String {
        let [a, b, c, d] = self.firmware;
        format!("{a:02X}{b:02X}{c:02X}{d:02X}")
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum BatteryStatus {
    Percent(u8),
    Charging,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[repr(u8)]
pub enum StickShape {
    RawSquare = 0,
    CircleRadial = 1,
}

impl StickShape {
    pub fn try_from_u8(v: u8) -> Result<Self, CoreError> {
        match v {
            0 => Ok(Self::RawSquare),
            1 => Ok(Self::CircleRadial),
            _ => Err(CoreError::InvalidValue {
                field: "stick_shape",
                detail: format!("{v} not in 0..=1 (0=raw, 1=circle)"),
            }),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[repr(u8)]
pub enum HairTriggerMode {
    LinearOff = 0,
    AdaptiveFast = 1,
    FixedFast = 2,
}

impl HairTriggerMode {
    pub fn try_from_u8(v: u8) -> Result<Self, CoreError> {
        match v {
            0 => Ok(Self::LinearOff),
            1 => Ok(Self::AdaptiveFast),
            2 => Ok(Self::FixedFast),
            _ => Err(CoreError::InvalidValue {
                field: "hair_trigger_mode",
                detail: format!("{v} not in 0..=2 (0=off, 1=adaptive, 2=fixed)"),
            }),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[repr(u8)]
pub enum LightMode {
    Off = 0,
    Static = 1,
    Breathing = 2,
    Colorful = 3,
    Rainbow = 4,
    Radar = 5,
}

impl LightMode {
    pub fn try_from_u8(v: u8) -> Result<Self, CoreError> {
        match v {
            0 => Ok(Self::Off),
            1 => Ok(Self::Static),
            2 => Ok(Self::Breathing),
            3 => Ok(Self::Colorful),
            4 => Ok(Self::Rainbow),
            5 => Ok(Self::Radar),
            _ => Err(CoreError::InvalidValue {
                field: "light_mode",
                detail: format!("{v} not in 0..=5 (Off..=Radar)"),
            }),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[repr(u8)]
pub enum LightZone {
    Home = 0,
    Pedestal = 1,
    Left = 2,
    Right = 3,
    Panel = 4,
    Abxy = 5,
    Bayx = 6,
}

impl LightZone {
    pub const ALL: [Self; 7] = [
        Self::Home,
        Self::Pedestal,
        Self::Left,
        Self::Right,
        Self::Panel,
        Self::Abxy,
        Self::Bayx,
    ];

    pub const UI_ZONES: [Self; 4] = [Self::Home, Self::Panel, Self::Abxy, Self::Bayx];

    pub fn try_from_u8(v: u8) -> Result<Self, CoreError> {
        match v {
            0 => Ok(Self::Home),
            1 => Ok(Self::Pedestal),
            2 => Ok(Self::Left),
            3 => Ok(Self::Right),
            4 => Ok(Self::Panel),
            5 => Ok(Self::Abxy),
            6 => Ok(Self::Bayx),
            _ => Err(CoreError::InvalidValue {
                field: "light_zone",
                detail: format!("{v} not in 0..=6"),
            }),
        }
    }

    /// Number of addressable LEDs retained in firmware RAM on `T4NPro`.
    /// Empirically verified on `3537:100e` (FW `V1.2.4`): zones `0..=4` store
    /// only `led0` (zeroing `led1..3` on read-back); `Abxy`/`Bayx` store 4 LEDs.
    #[must_use]
    pub const fn active_led_count(self) -> usize {
        match self {
            Self::Home | Self::Pedestal | Self::Left | Self::Right | Self::Panel => 1,
            Self::Abxy | Self::Bayx => 4,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[repr(u8)]
pub enum DpadType {
    EightWay = 0,
    FourWay = 1,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[repr(u8)]
pub enum DpadMode {
    Off = 0,
    SwapDpadToLeftStick = 1,
    SwapDpadToRightStick = 2,
    SwapLeftToRightStick = 3,
}

/// Physical ABXY face button layout. Value `0` is ignored by firmware and is unrepresentable.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[repr(u8)]
pub enum DpadLayout {
    AbxyXbox = 1,
    BayxSwitch = 2,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[repr(u8)]
pub enum MappingType {
    Vacant = 0,
    Gamepad = 1,
    Keyboard = 2,
    Mouse = 3,
    Media = 4,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[repr(u8)]
pub enum StateReportMode {
    Off = 0,
    Raw = 1,
    Mapped = 2,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct CurvePoints {
    pub begin_deadzone: u8,
    pub begin_anti_deadzone: u8,
    pub control_points: [(u8, u8); 3],
    pub end_deadzone: u8,
    pub end_anti_deadzone: u8,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct StickCurve {
    pub stick: u8,
    pub page: u8,
    pub key: u8,
    pub trigger: u8,
    pub color: [u8; 3],
    pub shape: u8,
    pub axis_ratio: u8,
    pub points: CurvePoints,
    pub curve_type: u8,
    pub curvature: u8,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct StickMapping {
    pub stick: u8,
    pub angle: u8,
    pub inner_trigger_range: u8,
    pub outer_trigger_range: u8,
    pub invert_x: bool,
    pub invert_y: bool,
    pub mode: u8,
    pub state: u8,
    pub mouse_sens_x: u8,
    pub mouse_sens_y: u8,
    pub mouse_invert_x: bool,
    pub mouse_invert_y: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct TriggerParam {
    pub trigger: u8,
    pub hair_mode: u8,
    pub hair_begin: u8,
    pub hair_end: u8,
    pub points: CurvePoints,
    pub curve_type: u8,
    pub curvature: u8,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct MotionCurve {
    pub page: u8,
    pub key: u8,
    pub trigger: u8,
    pub color: [u8; 3],
    pub axis_ratio: u8,
    pub points: CurvePoints,
    pub curve_type: u8,
    pub curvature: u8,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct MotionMapping {
    pub angle: u8,
    pub output_trigger_range: u8,
    pub mode: u8,
    pub sensor_type: u8,
    pub shooting_mode: u8,
    pub key: u8,
    pub trigger: u8,
    pub stick_sens_x: u8,
    pub stick_sens_y: u8,
    pub invert_x: bool,
    pub invert_y: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct KeyMapping {
    pub page: u8,
    pub shift_key: u8,
    pub trigger: u8,
    pub color: [u8; 3],
    pub source_key: u8,
    pub toggle: bool,
    pub turbo_mode: u8,
    pub turbo_times: u8,
    pub mapping_type: u8,
    pub count: u8,
    pub codes: [u8; 4],
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct MacroStep {
    pub key: u8,
    pub index: u8,
    pub trigger: u8,
    pub loop_enabled: bool,
    pub loop_time: MacroTick,
    pub mapping_type: u8,
    pub count: u8,
    pub codes: [u8; 4],
    pub start_time: MacroTick,
    pub end_time: MacroTick,
}

impl MacroStep {
    /// Live FW quirk: T4NPro shares `trigger` (byte 2) across all 32 slots,
    /// so emptiness is defined strictly by zero action and timing fields.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.mapping_type == 0 && self.count == 0 && self.start_time.0 == 0 && self.end_time.0 == 0
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct VibrateParam {
    pub left_grip: Percent,
    pub right_grip: Percent,
    pub left_trigger_mode: u8,
    pub right_trigger_mode: u8,
    pub left_trigger_level: Percent,
    pub right_trigger_level: Percent,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct LightParam {
    pub brightness: Percent,
    pub speed: Percent,
    pub mode: LightMode,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct HsvLed {
    pub h: WireHue,
    pub s: u8,
    pub v: u8,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct LightColor {
    pub zone: u8,
    pub leds: [HsvLed; 4],
}

/// D-pad & hardware layout parameters (`0x09/0x01, 0x02`).
/// NOTE: On the wire `smart_start_stop` and `fast_trigger` are INVERTED (`0 = ON, 1 = OFF`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct DpadParam {
    pub dpad_type: u8,
    pub mode: u8,
    pub layout: DpadLayout,
    pub smart_start_stop: bool,
    pub fast_trigger: bool,
    pub macro_switch: u8,
}

/// Decoded live controller state from unsolicited report `0x0A/0x03` (`125 Hz`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct LiveState {
    pub ls_x: u8,
    pub ls_y: u8,
    pub rs_x: u8,
    pub rs_y: u8,
    pub lt: u8,
    pub rt: u8,
    pub btn_b10: u8,
    pub btn_b11: u8,
    pub btn_b12: u8,
    pub btn_b13: u8,
    pub btn_b14: u8,
    pub accel: [i16; 3],
    pub gyro: [i16; 3],
}

impl LiveState {
    #[must_use]
    pub fn pressed_buttons(&self) -> Vec<&'static str> {
        let mut out = Vec::new();
        let bits: [(u8, u8, &'static str); 22] = [
            (self.btn_b10, 0, "B"),
            (self.btn_b10, 1, "A"),
            (self.btn_b10, 2, "Y"),
            (self.btn_b10, 3, "X"),
            (self.btn_b10, 4, "LB"),
            (self.btn_b10, 5, "LT"),
            (self.btn_b10, 6, "L3"),
            (self.btn_b10, 7, "RB"),
            (self.btn_b11, 0, "RT"),
            (self.btn_b11, 1, "R3"),
            (self.btn_b11, 2, "View"),
            (self.btn_b11, 3, "Menu"),
            (self.btn_b11, 4, "Left"),
            (self.btn_b11, 5, "Right"),
            (self.btn_b11, 6, "Up"),
            (self.btn_b11, 7, "Down"),
            (self.btn_b12, 0, "Home"),
            (self.btn_b12, 1, "Capture"),
            (self.btn_b12, 2, "Mode"),
            (self.btn_b13, 0, "L4"),
            (self.btn_b13, 1, "R4"),
            (self.btn_b14, 0, "M9"),
        ];
        for (byte, bit, name) in bits {
            if (byte & (1 << bit)) != 0 {
                out.push(name);
            }
        }
        out
    }
}

/// Known button IDs read during a full snapshot (`0x00..=0x2D`).
pub const KEY_ID_RANGE: std::ops::RangeInclusive<u8> = 0x00..=0x2D;
pub const KEY_L4: u8 = 0x24;
pub const KEY_R4: u8 = 0x25;
pub const MACRO_KEYS: [u8; 2] = [KEY_L4, KEY_R4];
pub const MAX_MACRO_STEPS: u8 = 32;
pub const MACRO_CLEAR_INDEX: u8 = 0xFF;
/// Hardware live-state notification stream rate (`0x0A/0x03`) in Hz.
pub const POLLING_HZ: u16 = 125;
/// Maximum supported firmware turbo rate (`turboTimes`) in Hz.
pub const TURBO_MAX_HZ: u8 = 30;

fn check_range(field: &'static str, v: u8, max: u8) -> Result<(), CoreError> {
    if v <= max {
        Ok(())
    } else {
        Err(CoreError::InvalidValue {
            field,
            detail: format!("{v} out of range 0..={max}"),
        })
    }
}

pub fn validate_curve_points(p: &CurvePoints) -> Result<(), CoreError> {
    check_range("begin_deadzone", p.begin_deadzone, 100)?;
    check_range("begin_anti_deadzone", p.begin_anti_deadzone, 100)?;
    for (x, y) in p.control_points {
        check_range("control_point.x", x, 100)?;
        check_range("control_point.y", y, 100)?;
    }
    check_range("end_deadzone", p.end_deadzone, 100)?;
    check_range("end_anti_deadzone", p.end_anti_deadzone, 100)?;
    Ok(())
}

impl StickCurve {
    pub fn validate(&self) -> Result<(), CoreError> {
        check_range("stick", self.stick, 1)?;
        check_range("page", self.page, 0)?;
        StickShape::try_from_u8(self.shape)?;
        check_range("axis_ratio", self.axis_ratio, 100)?;
        validate_curve_points(&self.points)?;
        check_range("curve_type", self.curve_type, 3)?;
        check_range("curvature", self.curvature, 100)?;
        Ok(())
    }
}

impl StickMapping {
    pub fn validate(&self) -> Result<(), CoreError> {
        check_range("stick", self.stick, 1)?;
        check_range("angle", self.angle, 100)?;
        check_range("inner_trigger_range", self.inner_trigger_range, 100)?;
        check_range("outer_trigger_range", self.outer_trigger_range, 100)?;
        check_range("stick_mode", self.mode, 3)?;
        check_range("stick_state", self.state, 1)?;
        check_range("mouse_sens_x", self.mouse_sens_x, 100)?;
        check_range("mouse_sens_y", self.mouse_sens_y, 100)?;
        Ok(())
    }
}

impl TriggerParam {
    pub fn validate(&self) -> Result<(), CoreError> {
        check_range("trigger", self.trigger, 1)?;
        HairTriggerMode::try_from_u8(self.hair_mode)?;
        check_range("hair_begin", self.hair_begin, 100)?;
        check_range("hair_end", self.hair_end, 100)?;
        validate_curve_points(&self.points)?;
        check_range("curve_type", self.curve_type, 3)?;
        check_range("curvature", self.curvature, 100)?;
        Ok(())
    }
}

impl MotionCurve {
    pub fn validate(&self) -> Result<(), CoreError> {
        check_range("page", self.page, 0)?;
        check_range("axis_ratio", self.axis_ratio, 100)?;
        validate_curve_points(&self.points)?;
        check_range("curve_type", self.curve_type, 3)?;
        check_range("curvature", self.curvature, 100)?;
        Ok(())
    }
}

impl MotionMapping {
    pub fn validate(&self) -> Result<(), CoreError> {
        check_range("angle", self.angle, 100)?;
        check_range("output_trigger_range", self.output_trigger_range, 100)?;
        check_range("motion_mode", self.mode, 4)?;
        check_range("sensor_type", self.sensor_type, 1)?;
        check_range("shooting_mode", self.shooting_mode, 2)?;
        check_range("motion_trigger", self.trigger, 3)?;
        check_range("stick_sens_x", self.stick_sens_x, 100)?;
        check_range("stick_sens_y", self.stick_sens_y, 100)?;
        Ok(())
    }
}

impl KeyMapping {
    pub fn validate(&self) -> Result<(), CoreError> {
        check_range("page", self.page, 0)?;
        check_range("key_trigger", self.trigger, 3)?;
        check_range("source_key", self.source_key, *KEY_ID_RANGE.end())?;
        check_range("turbo_mode", self.turbo_mode, 3)?;
        check_range("turbo_times", self.turbo_times, TURBO_MAX_HZ)?;
        check_range("mapping_type", self.mapping_type, 4)?;
        check_range("gamepad_key_count", self.count, 4)?;
        Ok(())
    }
}

impl MacroStep {
    pub fn validate(&self) -> Result<(), CoreError> {
        if !MACRO_KEYS.contains(&self.key) {
            return Err(CoreError::InvalidValue {
                field: "macro_key",
                detail: format!("{:#04x} is not L4 (0x24) or R4 (0x25)", self.key),
            });
        }
        if self.index >= MAX_MACRO_STEPS && self.index != MACRO_CLEAR_INDEX {
            return Err(CoreError::InvalidValue {
                field: "macro_index",
                detail: format!("{} out of range 0..=31 (or 0xFF for clear)", self.index),
            });
        }
        check_range("macro_trigger", self.trigger, 3)?;
        check_range("mapping_type", self.mapping_type, 4)?;
        check_range("gamepad_key_count", self.count, 4)?;
        if self.index != MACRO_CLEAR_INDEX && self.end_time < self.start_time {
            return Err(CoreError::InvalidValue {
                field: "macro_time",
                detail: format!(
                    "end_time ({}ms) < start_time ({}ms)",
                    self.end_time.to_ms(),
                    self.start_time.to_ms()
                ),
            });
        }
        Ok(())
    }
}

impl VibrateParam {
    pub fn validate(&self) -> Result<(), CoreError> {
        check_range("left_trigger_mode", self.left_trigger_mode, 2)?;
        check_range("right_trigger_mode", self.right_trigger_mode, 2)?;
        Ok(())
    }
}

impl LightColor {
    pub fn validate(&self) -> Result<(), CoreError> {
        LightZone::try_from_u8(self.zone)?;
        for led in self.leds {
            check_range("led.s", led.s, 100)?;
            check_range("led.v", led.v, 100)?;
        }
        Ok(())
    }
}

impl DpadParam {
    pub fn validate(&self) -> Result<(), CoreError> {
        check_range("dpad_type", self.dpad_type, 1)?;
        check_range("dpad_mode", self.mode, 3)?;
        Ok(())
    }
}

/// Maps `turboTimes` to the wire `turboMode` bucket.
#[must_use]
pub const fn turbo_mode_for_times(times: u8) -> u8 {
    match times {
        0 | 1 => 0,
        2..=11 => 1,
        12..=19 => 2,
        _ => 3,
    }
}

/// Parses a `SAPJoyUniKey` name or numeric ID (`0x..` or decimal `0..=45`).
pub fn parse_button_id(raw: &str) -> Result<u8, CoreError> {
    let lower = raw.trim().to_ascii_lowercase();
    let named = match lower.as_str() {
        "b" => Some(0),
        "a" => Some(1),
        "y" => Some(2),
        "x" => Some(3),
        "lb" | "l1" => Some(4),
        "lt" | "l2" => Some(5),
        "l3" | "lsb" => Some(6),
        "rb" | "r1" => Some(7),
        "rt" | "r2" => Some(8),
        "r3" | "rsb" => Some(9),
        "view" | "sel" | "select" | "minus" => Some(10),
        "menu" | "sta" | "start" | "plus" => Some(11),
        "left" | "dpad-left" | "dpad_left" => Some(12),
        "right" | "dpad-right" | "dpad_right" => Some(13),
        "up" | "dpad-up" | "dpad_up" => Some(14),
        "down" | "dpad-down" | "dpad_down" => Some(15),
        "l4" | "fl1" | "m1" => Some(KEY_L4),
        "r4" | "fr1" | "m2" => Some(KEY_R4),
        "capture" | "cap" | "camera" => Some(45),
        _ => None,
    };
    if let Some(id) = named {
        return Ok(id);
    }
    let parsed = if let Some(hex) = lower.strip_prefix("0x") {
        u8::from_str_radix(hex, 16)
    } else {
        lower.parse::<u8>()
    }
    .map_err(|_| CoreError::InvalidValue {
        field: "button",
        detail: format!("unknown button '{raw}'"),
    })?;
    check_range("button", parsed, *KEY_ID_RANGE.end())?;
    Ok(parsed)
}

#[must_use]
pub const fn button_name(id: u8) -> Option<&'static str> {
    match id {
        0 => Some("B"),
        1 => Some("A"),
        2 => Some("Y"),
        3 => Some("X"),
        4 => Some("LB"),
        5 => Some("LT"),
        6 => Some("L3"),
        7 => Some("RB"),
        8 => Some("RT"),
        9 => Some("R3"),
        10 => Some("View"),
        11 => Some("Menu"),
        12 => Some("Left"),
        13 => Some("Right"),
        14 => Some("Up"),
        15 => Some("Down"),
        KEY_L4 => Some("L4"),
        KEY_R4 => Some("R4"),
        45 => Some("Capture"),
        _ => None,
    }
}

/// Parses a USB HID Usage Page `0x07` keyboard code by name or numeric value.
pub fn parse_hid_key_code(raw: &str) -> Result<u8, CoreError> {
    let lower = raw.trim().to_ascii_lowercase();
    if lower.len() == 1
        && let Some(ch) = lower.bytes().next()
    {
        if ch.is_ascii_lowercase() {
            return Ok(4 + (ch - b'a'));
        }
        if (b'1'..=b'9').contains(&ch) {
            return Ok(30 + (ch - b'1'));
        }
        if ch == b'0' {
            return Ok(39);
        }
    }
    let named = match lower.as_str() {
        "enter" | "return" => Some(40),
        "esc" | "escape" => Some(41),
        "backspace" | "bs" => Some(42),
        "tab" => Some(43),
        "space" => Some(44),
        "f1" => Some(58),
        "f2" => Some(59),
        "f3" => Some(60),
        "f4" => Some(61),
        "f5" => Some(62),
        "f6" => Some(63),
        "f7" => Some(64),
        "f8" => Some(65),
        "f9" => Some(66),
        "f10" => Some(67),
        "f11" => Some(68),
        "f12" => Some(69),
        "right" => Some(79),
        "left" => Some(80),
        "down" => Some(81),
        "up" => Some(82),
        _ => None,
    };
    if let Some(code) = named {
        return Ok(code);
    }
    let parsed = if let Some(hex) = lower.strip_prefix("0x") {
        u8::from_str_radix(hex, 16)
    } else {
        lower.parse::<u8>()
    }
    .map_err(|_| CoreError::InvalidValue {
        field: "hid_key",
        detail: format!("unknown HID keyboard key '{raw}'"),
    })?;
    if parsed == 0 || parsed > 231 {
        return Err(CoreError::InvalidValue {
            field: "hid_key",
            detail: format!("{parsed} out of range 1..=231"),
        });
    }
    Ok(parsed)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn key_mapping_rejects_turbo_times_over_30() {
        let mut km = KeyMapping {
            page: 0,
            shift_key: 0,
            trigger: 0,
            color: [0; 3],
            source_key: 1,
            toggle: false,
            turbo_mode: 3,
            turbo_times: 30,
            mapping_type: 1,
            count: 1,
            codes: [1, 0, 0, 0],
        };
        assert!(km.validate().is_ok());
        km.turbo_times = 31;
        assert!(matches!(
            km.validate(),
            Err(CoreError::InvalidValue {
                field: "turbo_times",
                ..
            })
        ));
    }

    #[test]
    fn light_zone_active_led_counts_match_t4npro_hardware() {
        for z in [
            LightZone::Home,
            LightZone::Pedestal,
            LightZone::Left,
            LightZone::Right,
            LightZone::Panel,
        ] {
            assert_eq!(z.active_led_count(), 1, "{z:?} should be single-LED");
        }
        assert_eq!(LightZone::Abxy.active_led_count(), 4);
        assert_eq!(LightZone::Bayx.active_led_count(), 4);
    }

    #[test]
    fn macro_step_is_empty_ignores_shared_trigger_and_checks_all_four_fields() {
        let base = MacroStep {
            key: KEY_L4,
            index: 0,
            trigger: 2, // shared across all 32 slots on live T4NPro FW
            loop_enabled: true,
            loop_time: MacroTick(10),
            mapping_type: 0,
            count: 0,
            codes: [0; 4],
            start_time: MacroTick(0),
            end_time: MacroTick(0),
        };
        assert!(base.is_empty());
        assert!(
            !MacroStep {
                mapping_type: 1,
                ..base
            }
            .is_empty()
        );
        assert!(!MacroStep { count: 1, ..base }.is_empty());
        assert!(
            !MacroStep {
                start_time: MacroTick(1),
                ..base
            }
            .is_empty()
        );
        assert!(
            !MacroStep {
                end_time: MacroTick(1),
                ..base
            }
            .is_empty()
        );
    }
}
