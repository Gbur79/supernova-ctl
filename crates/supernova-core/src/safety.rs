//! Defense-in-depth safety layer:
//! 1. Only explicitly enumerated `AllowedOpcode` variants can be constructed.
//! 2. Explicit `is_blacklisted(group, op)` rejects DFU, bootloader, pairing,
//!    device-type overwrite, and factory-reset opcodes even before framing.
//! 3. Strict USB identity check: VID 0x3537, PID 0x103E/0x100E, interface 1,
//!    Usage Page 0xFFA0, Report IDs 0x06 (IN) and 0x07 (OUT) — never `MI_02`.
//! 4. Device-type guard: `GetDeviceInfo` byte 0 must equal `0x03` (Super Nova),
//!    rejecting T3 Pro paired to the shared `3537:103e` dongle.

use crate::error::CoreError;

pub const VENDOR_ID: u16 = 0x3537;
pub const PID_DONGLE: u16 = 0x103E;
pub const PID_WIRED: u16 = 0x100E;
pub const ALLOWED_INTERFACE_NUM: u8 = 1;
pub const CONFIG_USAGE_PAGE: u16 = 0xFFA0;
pub const REPORT_ID_IN: u8 = 0x06;
pub const REPORT_ID_OUT: u8 = 0x07;
pub const SUPER_NOVA_DEVICE_TYPE: u8 = 0x03;

/// Every command `supernova-core` is permitted to emit on the wire.
/// DFU / bootloader / pairing / BT key / SetDeviceType / ResetConfigPage
/// variants deliberately do not exist in this enum.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum AllowedOpcode {
    SetMacroStep,
    GetMacroStep,
    SetStickCurve,
    GetStickCurve,
    SetStickMapping,
    GetStickMapping,
    SetTriggerParam,
    GetTriggerParam,
    SetMotionCurve,
    GetMotionCurve,
    SetMotionMapping,
    GetMotionMapping,
    SetKeyMapping,
    GetKeyMapping,
    SetVibrateParam,
    GetVibrateParam,
    SetLightParam,
    GetLightParam,
    SetLightColor,
    GetLightColor,
    SaveConfigPage,
    SetDpadParam,
    GetDpadParam,
    GetDeviceType,
    GetDeviceInfo,
    SetGamepadStateReport,
    SetVibrateTest,
    GetStickTriggerCalibration,
    GetGyroCalibration,
    SetLightColorTest,
    SetAbxyRotationTest,
    GetVersion,
    GetMacAddress,
}

impl AllowedOpcode {
    /// Returns `(group, op)` wire pair.
    #[must_use]
    pub const fn pair(self) -> (u8, u8) {
        match self {
            Self::SetMacroStep => (0x01, 0x01),
            Self::GetMacroStep => (0x01, 0x02),
            Self::SetStickCurve => (0x02, 0x01),
            Self::GetStickCurve => (0x02, 0x02),
            Self::SetStickMapping => (0x02, 0x03),
            Self::GetStickMapping => (0x02, 0x04),
            Self::SetTriggerParam => (0x03, 0x01),
            Self::GetTriggerParam => (0x03, 0x02),
            Self::SetMotionCurve => (0x04, 0x01),
            Self::GetMotionCurve => (0x04, 0x02),
            Self::SetMotionMapping => (0x04, 0x03),
            Self::GetMotionMapping => (0x04, 0x04),
            Self::SetKeyMapping => (0x05, 0x01),
            Self::GetKeyMapping => (0x05, 0x02),
            Self::SetVibrateParam => (0x06, 0x01),
            Self::GetVibrateParam => (0x06, 0x02),
            Self::SetLightParam => (0x07, 0x01),
            Self::GetLightParam => (0x07, 0x02),
            Self::SetLightColor => (0x07, 0x03),
            Self::GetLightColor => (0x07, 0x04),
            Self::SaveConfigPage => (0x08, 0x03),
            Self::SetDpadParam => (0x09, 0x01),
            Self::GetDpadParam => (0x09, 0x02),
            Self::GetDeviceType => (0x09, 0x04),
            Self::GetDeviceInfo => (0x0A, 0x01),
            Self::SetGamepadStateReport => (0x0A, 0x02),
            Self::SetVibrateTest => (0x0A, 0x04),
            Self::GetStickTriggerCalibration => (0x0A, 0x06),
            Self::GetGyroCalibration => (0x0A, 0x08),
            Self::SetLightColorTest => (0x0A, 0x09),
            Self::SetAbxyRotationTest => (0x0A, 0x0A),
            Self::GetVersion => (0x84, 0x01),
            Self::GetMacAddress => (0x84, 0x02),
        }
    }

    #[must_use]
    pub const fn is_read_only(self) -> bool {
        matches!(
            self,
            Self::GetMacroStep
                | Self::GetStickCurve
                | Self::GetStickMapping
                | Self::GetTriggerParam
                | Self::GetMotionCurve
                | Self::GetMotionMapping
                | Self::GetKeyMapping
                | Self::GetVibrateParam
                | Self::GetLightParam
                | Self::GetLightColor
                | Self::GetDpadParam
                | Self::GetDeviceType
                | Self::GetDeviceInfo
                | Self::GetStickTriggerCalibration
                | Self::GetGyroCalibration
                | Self::GetVersion
                | Self::GetMacAddress
        )
    }
}

/// Hard-blocked `(group, op)` pairs derived from `BLACKLIST_OPCODES.md`.
/// Returns `Some(reason)` when blocked.
#[must_use]
pub const fn blacklist_reason(group: u8, op: u8) -> Option<&'static str> {
    match (group, op) {
        (0x53, _) => Some("DFU / firmware update group blocked"),
        (0x84, 0x03) => Some("SetISPMode (bootloader/DFU) blocked"),
        (0x84, 0x04) => Some("SetPairMode (radio pairing) blocked"),
        (0x84, 0x0E) => Some("SetPairInfo (radio pairing overwrite) blocked"),
        (0x0A, 0x0B) => Some("ExchangeBTAddress blocked"),
        (0x0A, 0x0C) => Some("ExchangeBTLinkKey blocked"),
        (0x09, 0x03) => Some("SetDeviceType (identity overwrite) blocked"),
        (0x08, 0x04) => Some("ResetConfigPage blocked (use JSON backup restore instead)"),
        _ => None,
    }
}

#[must_use]
pub const fn is_blacklisted(group: u8, op: u8) -> bool {
    blacklist_reason(group, op).is_some()
}

/// Verifies an opcode pair is not on the blacklist.
pub fn assert_not_blacklisted(group: u8, op: u8) -> Result<(), CoreError> {
    if let Some(reason) = blacklist_reason(group, op) {
        return Err(CoreError::BlacklistedOpcode { group, op, reason });
    }
    Ok(())
}

/// Checks whether a `(vid, pid, interface_num)` tuple refers to the permitted
/// configuration interface (`MI_01`). Strictly rejects `MI_02` on `3537:100e`.
#[must_use]
pub const fn is_allowed_usb_interface(vid: u16, pid: u16, interface_num: u8) -> bool {
    vid == VENDOR_ID
        && (pid == PID_DONGLE || pid == PID_WIRED)
        && interface_num == ALLOWED_INTERFACE_NUM
}

/// Verifies a raw HID report descriptor contains the Super Nova config collection:
/// Usage Page `0xFFA0` (`06 A0 FF`) plus Report IDs `0x06` (`85 06`) and `0x07` (`85 07`).
/// This rejects `3537:100e` `MI_02`, which uses Report IDs `0x04`/`0x05`.
#[must_use]
pub fn descriptor_matches_config_channel(desc: &[u8]) -> bool {
    let has_usage_page = desc.windows(3).any(|w| w == [0x06, 0xA0, 0xFF]);
    let has_report_in = desc.windows(2).any(|w| w == [0x85, REPORT_ID_IN]);
    let has_report_out = desc.windows(2).any(|w| w == [0x85, REPORT_ID_OUT]);
    has_usage_page && has_report_in && has_report_out
}

/// Verifies the device type byte in `GetDeviceInfo` (byte 0) or `GetDeviceType` (byte 0).
pub fn assert_is_super_nova(data: &[u8]) -> Result<(), CoreError> {
    let Some(&found) = data.first() else {
        return Err(CoreError::InvalidFrame {
            reason: "empty device info reply",
        });
    };
    if found != SUPER_NOVA_DEVICE_TYPE {
        return Err(CoreError::UnexpectedDeviceType { found });
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn no_allowed_opcode_is_blacklisted() {
        let all = [
            AllowedOpcode::SetMacroStep,
            AllowedOpcode::GetMacroStep,
            AllowedOpcode::SetStickCurve,
            AllowedOpcode::GetStickCurve,
            AllowedOpcode::SetStickMapping,
            AllowedOpcode::GetStickMapping,
            AllowedOpcode::SetTriggerParam,
            AllowedOpcode::GetTriggerParam,
            AllowedOpcode::SetMotionCurve,
            AllowedOpcode::GetMotionCurve,
            AllowedOpcode::SetMotionMapping,
            AllowedOpcode::GetMotionMapping,
            AllowedOpcode::SetKeyMapping,
            AllowedOpcode::GetKeyMapping,
            AllowedOpcode::SetVibrateParam,
            AllowedOpcode::GetVibrateParam,
            AllowedOpcode::SetLightParam,
            AllowedOpcode::GetLightParam,
            AllowedOpcode::SetLightColor,
            AllowedOpcode::GetLightColor,
            AllowedOpcode::SaveConfigPage,
            AllowedOpcode::SetDpadParam,
            AllowedOpcode::GetDpadParam,
            AllowedOpcode::GetDeviceType,
            AllowedOpcode::GetDeviceInfo,
            AllowedOpcode::SetGamepadStateReport,
            AllowedOpcode::SetVibrateTest,
            AllowedOpcode::GetStickTriggerCalibration,
            AllowedOpcode::GetGyroCalibration,
            AllowedOpcode::SetLightColorTest,
            AllowedOpcode::SetAbxyRotationTest,
            AllowedOpcode::GetVersion,
            AllowedOpcode::GetMacAddress,
        ];
        for cmd in all {
            let (g, o) = cmd.pair();
            assert!(!is_blacklisted(g, o), "{cmd:?} ({g:#x}/{o:#x}) blacklisted");
        }
    }

    #[test]
    fn blacklist_catches_all_dangerous_opcodes() {
        assert!(is_blacklisted(0x53, 0x00));
        assert!(is_blacklisted(0x53, 0x11));
        assert!(is_blacklisted(0x84, 0x03));
        assert!(is_blacklisted(0x84, 0x04));
        assert!(is_blacklisted(0x84, 0x0E));
        assert!(is_blacklisted(0x0A, 0x0B));
        assert!(is_blacklisted(0x0A, 0x0C));
        assert!(is_blacklisted(0x09, 0x03));
        assert!(is_blacklisted(0x08, 0x04));
        // Safe reads in 0x84 / 0x0A / 0x09 remain permitted.
        assert!(!is_blacklisted(0x84, 0x01));
        assert!(!is_blacklisted(0x84, 0x02));
        assert!(!is_blacklisted(0x0A, 0x01));
        assert!(!is_blacklisted(0x09, 0x04));
    }

    #[test]
    fn interface_guard_rejects_mi02() {
        assert!(is_allowed_usb_interface(VENDOR_ID, PID_DONGLE, 1));
        assert!(is_allowed_usb_interface(VENDOR_ID, PID_WIRED, 1));
        assert!(!is_allowed_usb_interface(VENDOR_ID, PID_WIRED, 2));
        assert!(!is_allowed_usb_interface(VENDOR_ID, PID_DONGLE, 0));
        assert!(!is_allowed_usb_interface(0x057E, 0x2009, 1));
    }

    #[test]
    fn descriptor_guard_requires_ffa0_and_06_07() {
        // 40-byte Super Nova 0xFFA0 HID report descriptor fixture.
        let valid: [u8; 40] = [
            0x06, 0xA0, 0xFF, 0x09, 0x01, 0xA1, 0x01, 0x85, 0x06, 0x09, 0x03, 0x15, 0x80, 0x25,
            0x7F, 0x35, 0x00, 0x45, 0xFF, 0x75, 0x08, 0x95, 0x3F, 0x81, 0x02, 0x85, 0x07, 0x09,
            0x05, 0x15, 0x80, 0x25, 0x7F, 0x75, 0x08, 0x95, 0x1F, 0x91, 0x02, 0xC0,
        ];
        assert!(descriptor_matches_config_channel(&valid));

        // Simulated MI_02 descriptor with report IDs 0x04 / 0x05.
        let wrong_ids = [0x06, 0xA0, 0xFF, 0x85, 0x04, 0x85, 0x05];
        assert!(!descriptor_matches_config_channel(&wrong_ids));
    }

    #[test]
    fn device_type_guard_rejects_t3_pro() {
        assert!(assert_is_super_nova(&[0x03, 0x01, 0x18]).is_ok());
        assert!(matches!(
            assert_is_super_nova(&[0x02, 0x01, 0x00]),
            Err(CoreError::UnexpectedDeviceType { found: 0x02 })
        ));
    }
}
