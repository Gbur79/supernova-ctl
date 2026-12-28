//! `supernova-ctl doctor usb [--json]` — read-only USB-C enumeration diagnostics.
//!
//! Strictly read-only (`sysfs` + `/lib/modules`); never opens `/dev/hidraw*` for
//! foreign VID/PIDs and never mutates bootloader/modprobe configuration.

use supernova_core::error::CoreError;
use supernova_core::fleet::FleetRegistry;
use supernova_core::usb_env::{UsbDoctorReport, collect_usb_doctor_report};

use crate::strip_json_flag;

pub fn cmd_doctor(args: &[String]) -> Result<(), CoreError> {
    let Some(sub) = args.first().map(String::as_str) else {
        return Err(CoreError::InvalidValue {
            field: "doctor",
            detail: "usage: supernova-ctl doctor usb [--json]".to_owned(),
        });
    };
    match sub {
        "usb" => cmd_doctor_usb(&args[1..]),
        "help" | "-h" | "--help" => {
            println!("usage: supernova-ctl doctor usb [--json]");
            Ok(())
        }
        other => Err(CoreError::InvalidValue {
            field: "doctor",
            detail: format!("unknown doctor subcommand '{other}' (expected usb)"),
        }),
    }
}

fn cmd_doctor_usb(args: &[String]) -> Result<(), CoreError> {
    let (json, rest) = strip_json_flag(args);
    if let Some(extra) = rest.first() {
        return Err(CoreError::InvalidValue {
            field: "doctor usb",
            detail: format!(
                "unexpected argument '{extra}' (usage: supernova-ctl doctor usb [--json])"
            ),
        });
    }
    let fleet = FleetRegistry::load_default().unwrap_or_default();
    let report = collect_usb_doctor_report(&fleet);
    if json {
        println!("{}", serde_json::to_string_pretty(&report)?);
    } else {
        print!("{}", format_usb_doctor_text(&report));
    }
    Ok(())
}

#[must_use]
pub fn format_usb_doctor_text(report: &UsbDoctorReport) -> String {
    use std::fmt::Write;
    let mut out = String::new();
    let quirk = match report.env.quirk_057e_2009_i {
        Some(true) => "present",
        Some(false) => "missing",
        None => "unknown",
    };
    let krel = report.env.kernel_release.as_deref().unwrap_or("unknown");
    let _ = writeln!(out, "Kernel:                 {krel}");
    let _ = writeln!(out, "usbcore 057e:2009:i:    {quirk}");
    let _ = writeln!(
        out,
        "hid_nintendo module:    {}",
        report.env.hid_nintendo.as_str()
    );

    let _ = writeln!(
        out,
        "\nNative Super Nova USB devices ({}):",
        report.native_usb.len()
    );
    if report.native_usb.is_empty() {
        let _ = writeln!(out, "  (none)");
    } else {
        for d in &report.native_usb {
            let bcd = d.bcd_device.as_deref().unwrap_or("-");
            let ser = d.usb_serial.as_deref().unwrap_or("-");
            let _ = writeln!(
                out,
                "  {}  {:04x}:{:04x}  kind={}  bcd={}  serial={}  confidence={}",
                d.sysfs_name,
                d.vid,
                d.pid,
                d.kind,
                bcd,
                ser,
                d.confidence.as_str()
            );
        }
    }

    let _ = writeln!(
        out,
        "\nForeign-mode USB candidates ({}):",
        report.foreign_usb.len()
    );
    if report.foreign_usb.is_empty() {
        let _ = writeln!(out, "  (none)");
    } else {
        for d in &report.foreign_usb {
            let bcd = d.bcd_device.as_deref().unwrap_or("-");
            let alias = d.matched_alias.as_deref().unwrap_or("-");
            let uniq = d.hid_uniq.as_deref().unwrap_or("-");
            let _ = writeln!(
                out,
                "  {}  {:04x}:{:04x}  personality={}  bcd={}  confidence={}  alias={}  hid_uniq={}",
                d.sysfs_name,
                d.vid,
                d.pid,
                d.personality.as_str(),
                bcd,
                d.confidence.as_str(),
                alias,
                uniq
            );
        }
    }

    if !report.remediation_hints.is_empty() {
        let _ = writeln!(out, "\nHints:");
        for h in &report.remediation_hints {
            let _ = writeln!(out, "  - {h}");
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use supernova_core::model::ConnectionKind;
    use supernova_core::usb_env::{
        ForeignPersonality, ForeignUsbDevice, IdentityConfidence, ModuleState, NativeUsbDevice,
        UsbcEnv,
    };

    #[test]
    fn format_usb_doctor_text_renders_all_sections_and_hints() {
        let report = UsbDoctorReport {
            native_usb: vec![NativeUsbDevice {
                sysfs_name: "2-3".to_owned(),
                vid: 0x3537,
                pid: 0x100e,
                kind: ConnectionKind::WiredUsbC,
                bcd_device: Some("0110".to_owned()),
                usb_serial: None,
                confidence: IdentityConfidence::ConfirmedNative,
            }],
            foreign_usb: vec![ForeignUsbDevice {
                sysfs_name: "2-4".to_owned(),
                vid: 0x057e,
                pid: 0x2009,
                bcd_device: Some("0020".to_owned()),
                personality: ForeignPersonality::SwitchProBootProbe,
                confidence: IdentityConfidence::CompatDeclaredPersonality,
                matched_alias: None,
                hid_uniq: None,
                usb_serial: None,
            }],
            env: UsbcEnv {
                quirk_057e_2009_i: Some(false),
                hid_nintendo: ModuleState::Loaded,
                kernel_release: Some("7.3.11-test".to_owned()),
            },
            remediation_hints: vec!["Add usbcore.quirks=057e:2009:i to kernel cmdline.".to_owned()],
        };
        let text = format_usb_doctor_text(&report);
        assert!(text.contains("7.3.11-test"));
        assert!(text.contains("usbcore 057e:2009:i:    missing"));
        assert!(text.contains("hid_nintendo module:    loaded"));
        assert!(text.contains("3537:100e"));
        assert!(text.contains("switch_pro_boot_probe"));
        assert!(text.contains("bcd=0020"));
        assert!(text.contains("Add usbcore.quirks=057e:2009:i"));

        let empty_report = UsbDoctorReport {
            native_usb: vec![],
            foreign_usb: vec![],
            env: UsbcEnv {
                quirk_057e_2009_i: Some(true),
                hid_nintendo: ModuleState::NotLoaded,
                kernel_release: None,
            },
            remediation_hints: vec![],
        };
        let empty_text = format_usb_doctor_text(&empty_report);
        assert!(empty_text.contains("usbcore 057e:2009:i:    present"));
        assert!(empty_text.contains("(none)"));
        assert!(!empty_text.contains("Hints:"));
    }
}
