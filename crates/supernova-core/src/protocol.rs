//! Wire framing, encoders, and parsers for the GameSir Super Nova (`0xFFA0`) protocol.
//! Every function checks lengths explicitly and avoids panicking indexing.

use crate::error::CoreError;
use crate::model::{
    CurvePoints, DeviceInfo, DpadLayout, DpadParam, HsvLed, KeyMapping, LightColor, LightMode,
    LightParam, LiveState, MacroStep, MacroTick, MotionCurve, MotionMapping, Percent, StickCurve,
    StickMapping, TriggerParam, VersionInfo, VibrateParam, WireHue,
};
use crate::safety::{
    AllowedOpcode, REPORT_ID_IN, REPORT_ID_OUT, assert_is_super_nova, assert_not_blacklisted,
};
use serde::Serialize;

pub const OUT_REPORT_LEN: usize = 32;
pub const IN_REPORT_LEN: usize = 64;
pub const MAX_PAYLOAD_LEN: usize = OUT_REPORT_LEN - 4;
pub const NOTIFY_GAMEPAD_STATE: (u8, u8) = (0x0A, 0x03);
pub const NOTIFY_DATA_SYNC: (u8, u8) = (0x0A, 0x0D);
pub const NOTIFY_BT_RECONNECTED: (u8, u8) = (0x84, 0x0F);

/// Encodes one 32-byte Interrupt OUT report (`0x07`).
/// Enforces both the `AllowedOpcode` allowlist and explicit blacklist check.
pub fn encode_request(
    opcode: AllowedOpcode,
    payload: &[u8],
) -> Result<[u8; OUT_REPORT_LEN], CoreError> {
    let (group, op) = opcode.pair();
    assert_not_blacklisted(group, op)?;
    if payload.len() > MAX_PAYLOAD_LEN {
        return Err(CoreError::PayloadTooLong {
            found: payload.len(),
            max: MAX_PAYLOAD_LEN,
        });
    }
    let mut frame = [0u8; OUT_REPORT_LEN];
    let wire_len = u8::try_from(payload.len() + 3).map_err(|_| CoreError::PayloadTooLong {
        found: payload.len(),
        max: MAX_PAYLOAD_LEN,
    })?;
    frame[0] = REPORT_ID_OUT;
    frame[1] = wire_len;
    frame[2] = group;
    frame[3] = op;
    if let Some(dst) = frame.get_mut(4..4 + payload.len()) {
        dst.copy_from_slice(payload);
    }
    Ok(frame)
}

/// Decoded header + body slice of a `0x06` Interrupt IN report.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DecodedReply<'a> {
    pub group: u8,
    pub op: u8,
    pub body: &'a [u8],
}

/// Parses a `0x06` reply/notification frame using its declared `len` byte.
/// Note: for `0x0A/0x03` (`NOTIFY_GamepadState`), use `parse_live_state` directly
/// on the full raw report because the firmware leaves `len = 0x1A` even though
/// 57 bytes carry live IMU + RGB data.
#[must_use]
pub fn decode_reply(report: &[u8]) -> Option<DecodedReply<'_>> {
    let (&rid, rest) = report.split_first()?;
    if rid != REPORT_ID_IN || rest.len() < 3 {
        return None;
    }
    let len = usize::from(rest[0]);
    if len < 3 {
        return None;
    }
    let end = (1 + len).min(report.len());
    let body = report.get(4..end)?;
    Some(DecodedReply {
        group: rest[1],
        op: rest[2],
        body,
    })
}

/// Checks a SET command reply (`status == 0` means success).
pub fn check_set_status(opcode: AllowedOpcode, body: &[u8]) -> Result<(), CoreError> {
    let (group, op) = opcode.pair();
    let Some(&status) = body.first() else {
        return Err(CoreError::InvalidFrame {
            reason: "empty SET status reply",
        });
    };
    if status != 0 {
        return Err(CoreError::DeviceRejected { group, op, status });
    }
    Ok(())
}

pub fn parse_device_info(data: &[u8]) -> Result<DeviceInfo, CoreError> {
    if data.len() < 11 {
        return Err(CoreError::InvalidFrame {
            reason: "GetDeviceInfo shorter than 11 bytes",
        });
    }
    assert_is_super_nova(data)?;
    let mut mac = [0u8; 6];
    mac.copy_from_slice(&data[3..9]);
    let raw_batt = data[9];
    let (battery_percent, charging) = if raw_batt == 0xFF {
        (None, true)
    } else if raw_batt <= 100 {
        (Some(raw_batt), false)
    } else {
        (None, false)
    };
    Ok(DeviceInfo {
        device_type: data[0],
        fw_major: data[1],
        // Verified on V1.1.9 (0x13 = 19) and V1.2.4 (0x18 = 24).
        fw_minor: data[2] / 10,
        fw_patch: data[2] % 10,
        mac,
        battery_percent,
        charging,
        theme_id: data[10],
    })
}

pub fn parse_version(data: &[u8]) -> Result<VersionInfo, CoreError> {
    if data.len() < 14 {
        return Err(CoreError::InvalidFrame {
            reason: "GetVersion shorter than 14 bytes",
        });
    }
    let mut engineer = [0u8; 3];
    let mut protocol = [0u8; 3];
    let mut firmware = [0u8; 4];
    let mut hardware = [0u8; 3];
    engineer.copy_from_slice(&data[1..4]);
    protocol.copy_from_slice(&data[4..7]);
    firmware.copy_from_slice(&data[7..11]);
    hardware.copy_from_slice(&data[11..14]);
    Ok(VersionInfo {
        dev_id: data[0],
        engineer,
        protocol,
        firmware,
        hardware,
    })
}

pub fn parse_mac_address(data: &[u8]) -> Result<[u8; 6], CoreError> {
    if data.len() < 7 {
        return Err(CoreError::InvalidFrame {
            reason: "GetMacAddress shorter than 7 bytes",
        });
    }
    let mut mac = [0u8; 6];
    mac.copy_from_slice(&data[1..7]);
    Ok(mac)
}

fn parse_curve_points(s: &[u8]) -> Result<CurvePoints, CoreError> {
    if s.len() < 10 {
        return Err(CoreError::InvalidFrame {
            reason: "curve points slice shorter than 10 bytes",
        });
    }
    Ok(CurvePoints {
        begin_deadzone: s[0],
        begin_anti_deadzone: s[1],
        control_points: [(s[2], s[3]), (s[4], s[5]), (s[6], s[7])],
        end_deadzone: s[8],
        end_anti_deadzone: s[9],
    })
}

fn encode_curve_points(p: &CurvePoints) -> [u8; 10] {
    [
        p.begin_deadzone,
        p.begin_anti_deadzone,
        p.control_points[0].0,
        p.control_points[0].1,
        p.control_points[1].0,
        p.control_points[1].1,
        p.control_points[2].0,
        p.control_points[2].1,
        p.end_deadzone,
        p.end_anti_deadzone,
    ]
}

pub fn parse_stick_curve(data: &[u8]) -> Result<StickCurve, CoreError> {
    if data.len() < 21 {
        return Err(CoreError::InvalidFrame {
            reason: "StickCurve shorter than 21 bytes",
        });
    }
    Ok(StickCurve {
        stick: data[0],
        page: data[1],
        key: data[2],
        trigger: data[3],
        color: [data[4], data[5], data[6]],
        shape: data[7],
        axis_ratio: data[8],
        points: parse_curve_points(&data[9..19])?,
        curve_type: data[19],
        curvature: data[20],
    })
}

#[must_use]
pub fn encode_stick_curve(c: &StickCurve) -> [u8; 21] {
    let pts = encode_curve_points(&c.points);
    [
        c.stick,
        c.page,
        c.key,
        c.trigger,
        c.color[0],
        c.color[1],
        c.color[2],
        c.shape,
        c.axis_ratio,
        pts[0],
        pts[1],
        pts[2],
        pts[3],
        pts[4],
        pts[5],
        pts[6],
        pts[7],
        pts[8],
        pts[9],
        c.curve_type,
        c.curvature,
    ]
}

pub fn parse_stick_mapping(data: &[u8]) -> Result<StickMapping, CoreError> {
    if data.len() < 12 {
        return Err(CoreError::InvalidFrame {
            reason: "StickMapping shorter than 12 bytes",
        });
    }
    Ok(StickMapping {
        stick: data[0],
        angle: data[1],
        inner_trigger_range: data[2],
        outer_trigger_range: data[3],
        invert_x: data[4] != 0,
        invert_y: data[5] != 0,
        mode: data[6],
        state: data[7],
        mouse_sens_x: data[8],
        mouse_sens_y: data[9],
        mouse_invert_x: data[10] != 0,
        mouse_invert_y: data[11] != 0,
    })
}

#[must_use]
pub fn encode_stick_mapping(m: &StickMapping) -> [u8; 12] {
    [
        m.stick,
        m.angle,
        m.inner_trigger_range,
        m.outer_trigger_range,
        u8::from(m.invert_x),
        u8::from(m.invert_y),
        m.mode,
        m.state,
        m.mouse_sens_x,
        m.mouse_sens_y,
        u8::from(m.mouse_invert_x),
        u8::from(m.mouse_invert_y),
    ]
}

pub fn parse_trigger_param(data: &[u8]) -> Result<TriggerParam, CoreError> {
    if data.len() < 16 {
        return Err(CoreError::InvalidFrame {
            reason: "TriggerParam shorter than 16 bytes",
        });
    }
    Ok(TriggerParam {
        trigger: data[0],
        hair_mode: data[1],
        hair_begin: data[2],
        hair_end: data[3],
        points: parse_curve_points(&data[4..14])?,
        curve_type: data[14],
        curvature: data[15],
    })
}

#[must_use]
pub fn encode_trigger_param(t: &TriggerParam) -> [u8; 16] {
    let pts = encode_curve_points(&t.points);
    [
        t.trigger,
        t.hair_mode,
        t.hair_begin,
        t.hair_end,
        pts[0],
        pts[1],
        pts[2],
        pts[3],
        pts[4],
        pts[5],
        pts[6],
        pts[7],
        pts[8],
        pts[9],
        t.curve_type,
        t.curvature,
    ]
}

pub fn parse_motion_curve(data: &[u8]) -> Result<MotionCurve, CoreError> {
    if data.len() < 19 {
        return Err(CoreError::InvalidFrame {
            reason: "MotionCurve shorter than 19 bytes",
        });
    }
    Ok(MotionCurve {
        page: data[0],
        key: data[1],
        trigger: data[2],
        color: [data[3], data[4], data[5]],
        axis_ratio: data[6],
        points: parse_curve_points(&data[7..17])?,
        curve_type: data[17],
        curvature: data[18],
    })
}

#[must_use]
pub fn encode_motion_curve(m: &MotionCurve) -> [u8; 19] {
    let pts = encode_curve_points(&m.points);
    [
        m.page,
        m.key,
        m.trigger,
        m.color[0],
        m.color[1],
        m.color[2],
        m.axis_ratio,
        pts[0],
        pts[1],
        pts[2],
        pts[3],
        pts[4],
        pts[5],
        pts[6],
        pts[7],
        pts[8],
        pts[9],
        m.curve_type,
        m.curvature,
    ]
}

pub fn parse_motion_mapping(data: &[u8]) -> Result<MotionMapping, CoreError> {
    if data.len() < 11 {
        return Err(CoreError::InvalidFrame {
            reason: "MotionMapping shorter than 11 bytes",
        });
    }
    Ok(MotionMapping {
        angle: data[0],
        output_trigger_range: data[1],
        mode: data[2],
        sensor_type: data[3],
        shooting_mode: data[4],
        key: data[5],
        trigger: data[6],
        stick_sens_x: data[7],
        stick_sens_y: data[8],
        invert_x: data[9] != 0,
        invert_y: data[10] != 0,
    })
}

#[must_use]
pub fn encode_motion_mapping(m: &MotionMapping) -> [u8; 11] {
    [
        m.angle,
        m.output_trigger_range,
        m.mode,
        m.sensor_type,
        m.shooting_mode,
        m.key,
        m.trigger,
        m.stick_sens_x,
        m.stick_sens_y,
        u8::from(m.invert_x),
        u8::from(m.invert_y),
    ]
}

pub fn parse_key_mapping(data: &[u8]) -> Result<KeyMapping, CoreError> {
    if data.len() < 16 {
        return Err(CoreError::InvalidFrame {
            reason: "KeyMapping shorter than 16 bytes",
        });
    }
    Ok(KeyMapping {
        page: data[0],
        shift_key: data[1],
        trigger: data[2],
        color: [data[3], data[4], data[5]],
        source_key: data[6],
        toggle: data[7] != 0,
        turbo_mode: data[8],
        turbo_times: data[9],
        mapping_type: data[10],
        count: data[11],
        codes: [data[12], data[13], data[14], data[15]],
    })
}

#[must_use]
pub fn encode_key_mapping(k: &KeyMapping) -> [u8; 16] {
    [
        k.page,
        k.shift_key,
        k.trigger,
        k.color[0],
        k.color[1],
        k.color[2],
        k.source_key,
        u8::from(k.toggle),
        k.turbo_mode,
        k.turbo_times,
        k.mapping_type,
        k.count,
        k.codes[0],
        k.codes[1],
        k.codes[2],
        k.codes[3],
    ]
}

pub fn parse_macro_step(data: &[u8]) -> Result<MacroStep, CoreError> {
    if data.len() < 16 {
        return Err(CoreError::InvalidFrame {
            reason: "MacroStep shorter than 16 bytes",
        });
    }
    Ok(MacroStep {
        key: data[0],
        index: data[1],
        trigger: data[2],
        loop_enabled: data[3] != 0,
        loop_time: MacroTick(u16::from_be_bytes([data[4], data[5]])),
        mapping_type: data[6],
        count: data[7],
        codes: [data[8], data[9], data[10], data[11]],
        start_time: MacroTick(u16::from_be_bytes([data[12], data[13]])),
        end_time: MacroTick(u16::from_be_bytes([data[14], data[15]])),
    })
}

#[must_use]
pub fn encode_macro_step(m: &MacroStep) -> [u8; 16] {
    let [lt_hi, lt_lo] = m.loop_time.0.to_be_bytes();
    let [st_hi, st_lo] = m.start_time.0.to_be_bytes();
    let [et_hi, et_lo] = m.end_time.0.to_be_bytes();
    [
        m.key,
        m.index,
        m.trigger,
        u8::from(m.loop_enabled),
        lt_hi,
        lt_lo,
        m.mapping_type,
        m.count,
        m.codes[0],
        m.codes[1],
        m.codes[2],
        m.codes[3],
        st_hi,
        st_lo,
        et_hi,
        et_lo,
    ]
}

pub fn parse_vibrate_param(data: &[u8]) -> Result<VibrateParam, CoreError> {
    if data.len() < 6 {
        return Err(CoreError::InvalidFrame {
            reason: "VibrateParam shorter than 6 bytes",
        });
    }
    Ok(VibrateParam {
        left_grip: Percent::new(data[0])?,
        right_grip: Percent::new(data[1])?,
        left_trigger_mode: data[2],
        right_trigger_mode: data[3],
        left_trigger_level: Percent::new(data[4])?,
        right_trigger_level: Percent::new(data[5])?,
    })
}

#[must_use]
pub fn encode_vibrate_param(v: &VibrateParam) -> [u8; 6] {
    [
        v.left_grip.get(),
        v.right_grip.get(),
        v.left_trigger_mode,
        v.right_trigger_mode,
        v.left_trigger_level.get(),
        v.right_trigger_level.get(),
    ]
}

pub fn parse_light_param(data: &[u8]) -> Result<LightParam, CoreError> {
    if data.len() < 3 {
        return Err(CoreError::InvalidFrame {
            reason: "LightParam shorter than 3 bytes",
        });
    }
    Ok(LightParam {
        brightness: Percent::new(data[0])?,
        speed: Percent::new(data[1])?,
        mode: LightMode::try_from_u8(data[2])?,
    })
}

#[must_use]
pub fn encode_light_param(l: &LightParam) -> [u8; 3] {
    [l.brightness.get(), l.speed.get(), l.mode as u8]
}

pub fn parse_light_color(data: &[u8]) -> Result<LightColor, CoreError> {
    if data.len() < 13 {
        return Err(CoreError::InvalidFrame {
            reason: "LightColor shorter than 13 bytes",
        });
    }
    Ok(LightColor {
        zone: data[0],
        leds: [
            HsvLed {
                h: WireHue(data[1]),
                s: data[2],
                v: data[3],
            },
            HsvLed {
                h: WireHue(data[4]),
                s: data[5],
                v: data[6],
            },
            HsvLed {
                h: WireHue(data[7]),
                s: data[8],
                v: data[9],
            },
            HsvLed {
                h: WireHue(data[10]),
                s: data[11],
                v: data[12],
            },
        ],
    })
}

#[must_use]
pub fn encode_light_color(l: &LightColor) -> [u8; 13] {
    [
        l.zone,
        l.leds[0].h.0,
        l.leds[0].s,
        l.leds[0].v,
        l.leds[1].h.0,
        l.leds[1].s,
        l.leds[1].v,
        l.leds[2].h.0,
        l.leds[2].s,
        l.leds[2].v,
        l.leds[3].h.0,
        l.leds[3].s,
        l.leds[3].v,
    ]
}

pub fn parse_dpad_param(data: &[u8]) -> Result<DpadParam, CoreError> {
    if data.len() < 6 {
        return Err(CoreError::InvalidFrame {
            reason: "DPadParam shorter than 6 bytes",
        });
    }
    let layout = match data[2] {
        1 => DpadLayout::AbxyXbox,
        2 => DpadLayout::BayxSwitch,
        other => {
            return Err(CoreError::InvalidValue {
                field: "dpad_layout",
                detail: format!("{other} (expected 1=ABXY or 2=BAYX)"),
            });
        }
    };
    Ok(DpadParam {
        dpad_type: data[0],
        mode: data[1],
        layout,
        // QUIRK: bytes 3 and 4 are inverted on the wire (0 = ON, 1 = OFF).
        smart_start_stop: data[3] == 0,
        fast_trigger: data[4] == 0,
        macro_switch: data[5],
    })
}

#[must_use]
pub fn encode_dpad_param(d: &DpadParam) -> [u8; 6] {
    [
        d.dpad_type,
        d.mode,
        d.layout as u8,
        u8::from(!d.smart_start_stop),
        u8::from(!d.fast_trigger),
        d.macro_switch,
    ]
}

/// Single changed byte between two consecutive 64-byte raw HID input reports.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub struct ByteDiff {
    pub offset: usize,
    pub prev: u8,
    pub curr: u8,
}

/// Returns `true` when `report` carries the `0x06 .. 0x0A 0x03` (`NOTIFY_GamepadState`) header.
#[must_use]
pub fn is_live_state_report(report: &[u8]) -> bool {
    report.len() >= 4
        && report[0] == REPORT_ID_IN
        && report[2] == NOTIFY_GAMEPAD_STATE.0
        && report[3] == NOTIFY_GAMEPAD_STATE.1
}

/// Formats a raw HID report as lowercase space-separated hex bytes (e.g. `"06 1a 0a 03 ..."`).
#[must_use]
pub fn format_raw_report_hex(report: &[u8]) -> String {
    use std::fmt::Write;
    let mut out = String::with_capacity(report.len().saturating_mul(3));
    for (i, b) in report.iter().enumerate() {
        if i > 0 {
            out.push(' ');
        }
        let _ = write!(&mut out, "{b:02x}");
    }
    out
}

/// Computes byte-level differences between two 64-byte HID input reports in ascending offset order.
#[must_use]
pub fn diff_raw_reports(prev: &[u8; IN_REPORT_LEN], curr: &[u8; IN_REPORT_LEN]) -> Vec<ByteDiff> {
    prev.iter()
        .zip(curr.iter())
        .enumerate()
        .filter_map(|(offset, (&p, &c))| {
            (p != c).then_some(ByteDiff {
                offset,
                prev: p,
                curr: c,
            })
        })
        .collect()
}

/// Formats byte diffs as compact lowercase `off:prev->curr` pairs, or `"none"` when empty.
#[must_use]
pub fn format_raw_report_diff(diffs: &[ByteDiff]) -> String {
    use std::fmt::Write;
    if diffs.is_empty() {
        return "none".to_owned();
    }
    let mut out = String::with_capacity(diffs.len().saturating_mul(9));
    for (i, d) in diffs.iter().enumerate() {
        if i > 0 {
            out.push(' ');
        }
        let _ = write!(&mut out, "{:02x}:{:02x}->{:02x}", d.offset, d.prev, d.curr);
    }
    out
}

/// Formats a complete 64-byte raw HID report with a byte-level diff summary against `prev`.
#[must_use]
pub fn format_raw_report_line(
    curr: &[u8; IN_REPORT_LEN],
    prev: Option<&[u8; IN_REPORT_LEN]>,
) -> String {
    let hex = format_raw_report_hex(curr);
    match prev {
        None => format!("{hex} | diff: initial"),
        Some(p) => {
            let diffs = diff_raw_reports(p, curr);
            format!("{hex} | diff: {}", format_raw_report_diff(&diffs))
        }
    }
}

/// Parses a full 64-byte `0x0A/0x03` (`NOTIFY_GamepadState`) raw report.
#[must_use]
pub fn parse_live_state(report: &[u8]) -> Option<LiveState> {
    if report.len() < 27 || !is_live_state_report(report) {
        return None;
    }
    Some(LiveState {
        ls_x: report[4],
        ls_y: report[5],
        rs_x: report[6],
        rs_y: report[7],
        lt: report[8],
        rt: report[9],
        btn_b10: report[10],
        btn_b11: report[11],
        btn_b12: report[12],
        btn_b13: report[13],
        btn_b14: report[14],
        accel: [
            i16::from_be_bytes([report[15], report[16]]),
            i16::from_be_bytes([report[17], report[18]]),
            i16::from_be_bytes([report[19], report[20]]),
        ],
        gyro: [
            i16::from_be_bytes([report[21], report[22]]),
            i16::from_be_bytes([report[23], report[24]]),
            i16::from_be_bytes([report[25], report[26]]),
        ],
    })
}

#[cfg(test)]
#[expect(clippy::unwrap_used, reason = "unit test module")]
mod tests {
    use super::*;

    fn hex(s: &str) -> Vec<u8> {
        s.split_whitespace()
            .map(|b| u8::from_str_radix(b, 16).unwrap())
            .collect()
    }

    #[test]
    fn encode_request_pads_to_32_bytes() {
        let frame = encode_request(AllowedOpcode::GetDeviceInfo, &[]).unwrap();
        assert_eq!(&frame[..4], &[0x07, 0x03, 0x0A, 0x01]);
        assert!(frame[4..].iter().all(|&b| b == 0));
    }

    #[test]
    fn parse_real_v124_device_info_and_dongle_version() {
        // Anonymized V1.2.4 payload vector (charging on USB-C).
        let raw_v124 = hex("03 01 18 02 00 00 00 00 01 ff 00");
        let info = parse_device_info(&raw_v124).unwrap();
        assert_eq!(info.firmware_string(), "V1.2.4");
        assert!(info.charging);
        assert_eq!(info.battery_percent, None);
        assert_eq!(info.mac_string(), "02:00:00:00:00:01");

        // Anonymized V1.1.9 wireless dongle payload vector (74% battery).
        let raw_v119 = hex("03 01 13 02 00 00 00 00 01 4a 00");
        let info2 = parse_device_info(&raw_v119).unwrap();
        assert_eq!(info2.firmware_string(), "V1.1.9");
        assert!(!info2.charging);
        assert_eq!(info2.battery_percent, Some(74));

        // Real vector from 0x84/0x01 dongle version.
        let raw_ver = hex("02 76 04 02 03 00 00 02 50 91 7a 01 00 00 00");
        let ver = parse_version(&raw_ver).unwrap();
        assert_eq!(ver.dev_id, 2);
        assert_eq!(ver.firmware_hex(), "0250917A");
    }

    #[test]
    fn roundtrip_all_captured_v124_blocks() {
        type RoundtripFn = fn(&[u8]) -> Vec<u8>;
        let cases: &[(&str, RoundtripFn)] = &[
            ("00 00 01 00 00 00", |b| {
                let p = parse_dpad_param(b).unwrap();
                assert_eq!(p.layout, DpadLayout::AbxyXbox);
                assert!(p.smart_start_stop);
                assert!(p.fast_trigger);
                encode_dpad_param(&p).to_vec()
            }),
            ("4b 4b 00 00 4b 4b", |b| {
                encode_vibrate_param(&parse_vibrate_param(b).unwrap()).to_vec()
            }),
            ("32 32 05", |b| {
                let p = parse_light_param(b).unwrap();
                assert_eq!(p.mode, LightMode::Radar);
                encode_light_param(&p).to_vec()
            }),
            ("05 55 64 06 00 64 06 aa 64 06 2a 64 06", |b| {
                let c = parse_light_color(b).unwrap();
                // Wire hue 0x2a must stay 0x2a (no GameSir Connect 0x29 drift!).
                assert_eq!(c.leds[3].h.0, 0x2a);
                encode_light_color(&c).to_vec()
            }),
            (
                "00 00 00 00 00 00 00 01 32 05 00 1e 1e 32 32 46 46 64 64 00 32",
                |b| encode_stick_curve(&parse_stick_curve(b).unwrap()).to_vec(),
            ),
            ("00 64 28 50 00 00 00 00 32 32 00 00", |b| {
                encode_stick_mapping(&parse_stick_mapping(b).unwrap()).to_vec()
            }),
            ("00 00 0a 14 05 00 1e 1e 32 32 46 46 5f 64 00 32", |b| {
                encode_trigger_param(&parse_trigger_param(b).unwrap()).to_vec()
            }),
            (
                "00 00 00 00 00 00 32 00 00 1e 1e 32 32 46 46 64 64 00 32",
                |b| encode_motion_curve(&parse_motion_curve(b).unwrap()).to_vec(),
            ),
            ("28 28 00 00 00 00 00 32 32 00 00", |b| {
                encode_motion_mapping(&parse_motion_mapping(b).unwrap()).to_vec()
            }),
            ("00 00 00 00 00 00 01 00 00 00 01 01 01 00 00 00", |b| {
                encode_key_mapping(&parse_key_mapping(b).unwrap()).to_vec()
            }),
            ("24 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00", |b| {
                encode_macro_step(&parse_macro_step(b).unwrap()).to_vec()
            }),
        ];
        for (raw_hex, rt) in cases {
            let input = hex(raw_hex);
            assert_eq!(rt(&input), input, "roundtrip mismatch on {raw_hex}");
        }
    }

    #[test]
    fn reject_invalid_light_mode_and_brightness() {
        assert!(parse_light_param(&[0xFF, 0x32, 0x01]).is_err());
        assert!(parse_light_param(&[0x32, 0x32, 0x06]).is_err());
        assert!(parse_dpad_param(&[0, 0, 0, 0, 0, 0]).is_err());
    }

    #[test]
    fn parse_real_idle_live_state_frame() {
        let raw = hex(
            "06 1a 0a 03 80 80 80 80 00 00 00 00 00 00 00 00 26 0d 61 08 c0 ff fd 00 03 ff f8 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00",
        );
        let st = parse_live_state(&raw).unwrap();
        assert_eq!((st.ls_x, st.ls_y, st.rs_x, st.rs_y), (128, 128, 128, 128));
        assert_eq!(st.accel, [0x0026, 0x0d61, 0x08c0]);
        assert_eq!(st.gyro, [-3, 3, -8]);
        assert!(st.pressed_buttons().is_empty());
    }

    #[test]
    fn is_live_state_report_checks_len_and_header_bytes() {
        assert!(!is_live_state_report(&[]));
        assert!(!is_live_state_report(&[0x06, 0x1a, 0x0a]));
        assert!(is_live_state_report(&[0x06, 0x1a, 0x0a, 0x03]));
        assert!(!is_live_state_report(&[0x07, 0x1a, 0x0a, 0x03]));
        assert!(!is_live_state_report(&[0x06, 0x1a, 0x0b, 0x03]));
        assert!(!is_live_state_report(&[0x06, 0x1a, 0x0a, 0x04]));

        let mut short = [0u8; 26];
        short[0] = 0x06;
        short[2] = 0x0a;
        short[3] = 0x03;
        assert!(parse_live_state(&short).is_none());

        let mut ok = [0u8; 27];
        ok[0] = 0x06;
        ok[2] = 0x0a;
        ok[3] = 0x03;
        assert!(parse_live_state(&ok).is_some());
    }

    #[test]
    fn raw_report_hex_and_diff_helpers_cover_boundaries() {
        assert_eq!(format_raw_report_hex(&[]), "");
        assert_eq!(format_raw_report_hex(&[0x0a]), "0a");
        assert_eq!(
            format_raw_report_hex(&[0x06, 0x1a, 0x0a, 0x03]),
            "06 1a 0a 03"
        );

        let mut a = [0u8; IN_REPORT_LEN];
        a[0] = 0x06;
        a[1] = 0x1a;
        a[2] = 0x0a;
        a[3] = 0x03;
        a[4] = 0x80;
        let b = a;

        assert!(diff_raw_reports(&a, &b).is_empty());
        assert_eq!(format_raw_report_diff(&[]), "none");

        let hex_a = format_raw_report_hex(&a);
        assert_eq!(hex_a.len(), IN_REPORT_LEN * 3 - 1);
        assert!(hex_a.starts_with("06 1a 0a 03 80 "));
        assert_eq!(
            format_raw_report_line(&a, None),
            format!("{hex_a} | diff: initial")
        );
        assert_eq!(
            format_raw_report_line(&b, Some(&a)),
            format!("{hex_a} | diff: none")
        );

        let mut c = a;
        c[0] = 0x07;
        c[4] = 0x81;
        c[IN_REPORT_LEN - 1] = 0xff;
        let diffs = diff_raw_reports(&a, &c);
        assert_eq!(
            diffs,
            vec![
                ByteDiff {
                    offset: 0,
                    prev: 0x06,
                    curr: 0x07,
                },
                ByteDiff {
                    offset: 4,
                    prev: 0x80,
                    curr: 0x81,
                },
                ByteDiff {
                    offset: 63,
                    prev: 0x00,
                    curr: 0xff,
                },
            ]
        );
        assert_eq!(
            format_raw_report_diff(&diffs),
            "00:06->07 04:80->81 3f:00->ff"
        );
        assert_eq!(
            format_raw_report_line(&c, Some(&a)),
            format!(
                "{} | diff: 00:06->07 04:80->81 3f:00->ff",
                format_raw_report_hex(&c)
            )
        );
    }
}
