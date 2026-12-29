//! Read-only USB topology forensics, bounded `journalctl -k` parsing, and OPSEC redaction.
//!
//! Strict hands-off invariant:
//! - Inspects `sysfs` only (never opens `/dev/hidraw*` for foreign VID/PIDs).
//! - Caps `report_descriptor` reads at 4 KiB strictly on matched `3537:*` or compat devices.
//! - Spawns `journalctl` exclusively via `exec::run_allowed_strs` (no shell, no `sudo`/`pkexec`,
//!   `LC_ALL=C`, 2 s timeout, 256 KiB stdout cap with concurrent pipe draining).

use crate::exec::{ExecError, ExecOpts, run_allowed_strs};
use crate::fleet::FleetRegistry;
use crate::model::ConnectionKind;
use crate::safety::{PID_DONGLE, PID_WIRED, VENDOR_ID, descriptor_matches_config_channel};
use crate::transport::normalize_device_id_hint;
use crate::usb_env::{
    ForeignPersonality, ForeignUsbDevice, IdentityConfidence, NativeUsbDevice, UsbDoctorReport,
    build_usb_remediation_hints, classify_foreign_usb, collect_hid_uniq_by_usb_name,
    current_kernel_release, match_foreign_fleet_alias, probe_usbc_env_at, read_trimmed_file,
};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};
use std::fs::{self, File};
use std::io::Read;
use std::path::{Path, PathBuf};

const SYS_USB_DEVICES: &str = "/sys/bus/usb/devices";
const SYS_HIDRAW: &str = "/sys/class/hidraw";
const MAX_REPORT_DESCRIPTOR_BYTES: usize = 4096;
const JOURNALCTL_TIMEOUT_SECS: u64 = 2;
const JOURNALCTL_MAX_STDOUT_BYTES: usize = 256 * 1024;
const JOURNALCTL_MAX_STDERR_BYTES: usize = 16 * 1024;
const REDACTED_TOKEN: &str = "<REDACTED>";
const REDACTED_MAC: &str = "<REDACTED_MAC>";
const REDACTED_HOST: &str = "<REDACTED_HOST>";

const LOG_ERROR_KEYWORDS: &[&str] = &[
    "-71",
    "-110",
    "-19",
    "-32",
    "unable to enumerate",
    "reset",
    "hid-playstation",
    "hid-nintendo",
    "device descriptor",
    "timeout",
];

/// Options controlling read-only USB forensics collection.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ForensicsOptions {
    pub include_logs: bool,
    pub redact: bool,
}

impl Default for ForensicsOptions {
    fn default() -> Self {
        Self {
            include_logs: false,
            redact: true,
        }
    }
}

/// Enriched `sysfs` topology record for a native `3537:*` or compat USB device.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct UsbTopologyDevice {
    pub port_path: String,
    pub vid: u16,
    pub pid: u16,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub busnum: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub devnum: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub devpath: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub speed: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bcd_device: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub b_num_interfaces: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub power_control: Option<String>,
    pub has_ffa0_config: bool,
    #[serde(default)]
    pub hidraw_nodes: Vec<String>,
    #[serde(default)]
    pub input_events: Vec<String>,
    pub confidence: IdentityConfidence,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub personality: Option<ForeignPersonality>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub matched_alias: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub hid_uniq: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub usb_serial: Option<String>,
}

/// Status of the optional bounded `journalctl -k` inspection.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum KernelLogStatus {
    Disabled,
    Ok,
    PermissionDenied,
    Timeout,
    Unavailable,
}

impl KernelLogStatus {
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Disabled => "disabled",
            Self::Ok => "ok",
            Self::PermissionDenied => "permission_denied",
            Self::Timeout => "timeout",
            Self::Unavailable => "unavailable",
        }
    }
}

/// A single filtered (and optionally redacted) kernel log line.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct UsbKernelLogEntry {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub port_prefix: Option<String>,
    pub line: String,
}

/// Result of the optional `journalctl -k` query.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct UsbKernelLogReport {
    pub status: KernelLogStatus,
    pub truncated: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
    #[serde(default)]
    pub entries: Vec<UsbKernelLogEntry>,
}

impl UsbKernelLogReport {
    #[must_use]
    pub const fn disabled() -> Self {
        Self {
            status: KernelLogStatus::Disabled,
            truncated: false,
            note: None,
            entries: Vec::new(),
        }
    }
}

/// Combined read-only USB forensics snapshot.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct UsbTopologySnapshot {
    pub devices: Vec<UsbTopologyDevice>,
    pub redacted: bool,
    pub kernel_logs: UsbKernelLogReport,
}

/// Combined payload emitted by `supernova-ctl doctor usb [--json] [--logs] [--no-redact]`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct UsbDoctorFullReport {
    #[serde(flatten)]
    pub doctor: UsbDoctorReport,
    pub topology: Vec<UsbTopologyDevice>,
    pub redacted: bool,
    pub kernel_logs: UsbKernelLogReport,
}

/// Redacts sensitive device identifiers (`iSerial`, `HID_UNIQ`) when `redact` is enabled.
#[must_use]
pub fn maybe_redact_identifier(raw: Option<String>, redact: bool) -> Option<String> {
    if redact {
        raw.map(|_| REDACTED_TOKEN.to_owned())
    } else {
        raw
    }
}

/// Redacts `usb_serial` and `hid_uniq` fields across a `UsbDoctorReport` in place.
pub fn redact_usb_doctor_report(report: &mut UsbDoctorReport) {
    for d in &mut report.native_usb {
        d.usb_serial = maybe_redact_identifier(d.usb_serial.take(), true);
    }
    for d in &mut report.foreign_usb {
        d.hid_uniq = maybe_redact_identifier(d.hid_uniq.take(), true);
        d.usb_serial = maybe_redact_identifier(d.usb_serial.take(), true);
    }
}

fn is_exact_mac_token(token: &str) -> bool {
    let bytes = token.as_bytes();
    if bytes.len() != 17 {
        return false;
    }
    let sep = bytes[2];
    if sep != b':' && sep != b'-' {
        return false;
    }
    let mut parts = token.split(sep as char);
    let mut count = 0usize;
    for part in &mut parts {
        if part.len() != 2 || !part.bytes().all(|b| b.is_ascii_hexdigit()) {
            return false;
        }
        count += 1;
    }
    count == 6
}

fn mac_end_at(input: &str, start: usize) -> Option<usize> {
    let end = start.checked_add(17)?;
    let core = input.get(start..end)?;
    if !is_exact_mac_token(core) {
        return None;
    }
    let bytes = input.as_bytes();
    let sep = *bytes.get(start + 2)?;
    if let Some(&next) = bytes.get(end) {
        if next.is_ascii_hexdigit() {
            return None;
        }
        if next == sep && bytes.get(end + 1).is_some_and(u8::is_ascii_hexdigit) {
            return None;
        }
    }
    if start > 0 {
        let prev = *bytes.get(start - 1)?;
        if prev.is_ascii_hexdigit() {
            return None;
        }
        if prev == sep {
            let before_sep = bytes.get(..start - 1)?;
            let run_len = before_sep
                .iter()
                .rev()
                .take_while(|b| b.is_ascii_alphanumeric() || **b == b'_')
                .count();
            if run_len > 0
                && before_sep
                    .get(before_sep.len() - run_len..)
                    .is_some_and(|prefix| prefix.iter().all(u8::is_ascii_hexdigit))
            {
                return None;
            }
        }
    }
    Some(end)
}

fn mask_mac_addresses(input: &str) -> String {
    let mut out = String::with_capacity(input.len());
    let mut skip_until = 0usize;
    for (idx, ch) in input.char_indices() {
        if idx < skip_until {
            continue;
        }
        if let Some(end) = ch
            .is_ascii_hexdigit()
            .then(|| mac_end_at(input, idx))
            .flatten()
        {
            out.push_str(REDACTED_MAC);
            skip_until = end;
            continue;
        }
        out.push(ch);
    }
    out
}

fn mask_serial_field(input: &str) -> String {
    const MARKER: &str = "SerialNumber:";
    let mut out = String::with_capacity(input.len());
    let mut rest = input;
    while let Some(pos) = rest.find(MARKER) {
        let split = pos + MARKER.len();
        out.push_str(&rest[..split]);
        let after = &rest[split..];
        let ws_len = after
            .bytes()
            .take_while(|b| *b == b' ' || *b == b'\t')
            .count();
        out.push_str(&after[..ws_len]);
        let value = &after[ws_len..];
        let raw_len = value
            .bytes()
            .take_while(|b| *b != b',' && *b != b';' && *b != b'\r' && *b != b'\n')
            .count();
        let trailing_ws = value.get(..raw_len).map_or(0, |s| {
            s.bytes()
                .rev()
                .take_while(|b| *b == b' ' || *b == b'\t')
                .count()
        });
        let val_len = raw_len.saturating_sub(trailing_ws);
        if val_len > 0 {
            out.push_str(REDACTED_TOKEN);
            rest = &value[val_len..];
        } else {
            rest = value;
        }
    }
    out.push_str(rest);
    out
}

fn mask_monotonic_hostname(input: &str) -> String {
    let Some(rest_after_open) = input.strip_prefix('[') else {
        return input.to_owned();
    };
    let Some(close_rel) = rest_after_open.find("] ") else {
        return input.to_owned();
    };
    let host_start = close_rel + 3;
    let after_ts = &input[host_start..];
    let Some(kernel_rel) = after_ts.find(" kernel:") else {
        return input.to_owned();
    };
    let host = &after_ts[..kernel_rel];
    if host.is_empty() || host.bytes().any(|b| b.is_ascii_whitespace()) {
        return input.to_owned();
    }
    format!(
        "{}{}{}",
        &input[..host_start],
        REDACTED_HOST,
        &after_ts[kernel_rel..]
    )
}

/// Redacts hostnames (`short-monotonic`), MAC addresses, and `SerialNumber:` values for safe sharing.
#[must_use]
pub fn redact_sensitive_text(input: &str) -> String {
    let masked_host = mask_monotonic_hostname(input);
    let masked_serial = mask_serial_field(&masked_host);
    mask_mac_addresses(&masked_serial)
}

fn parse_u32_file(path: &Path) -> Option<u32> {
    read_trimmed_file(path)?.parse::<u32>().ok()
}

fn read_bounded_descriptor(path: &Path) -> Option<Vec<u8>> {
    let file = File::open(path).ok()?;
    let mut buf = Vec::with_capacity(256);
    let mut reader = file.take((MAX_REPORT_DESCRIPTOR_BYTES + 1) as u64);
    reader.read_to_end(&mut buf).ok()?;
    if buf.len() > MAX_REPORT_DESCRIPTOR_BYTES {
        return None;
    }
    Some(buf)
}

fn collect_input_events_under(input_dir: &Path, out: &mut BTreeSet<String>) {
    let Ok(entries) = fs::read_dir(input_dir) else {
        return;
    };
    for entry in entries.flatten() {
        let name = entry.file_name();
        let Some(name_str) = name.to_str() else {
            continue;
        };
        if !name_str.starts_with("input") {
            continue;
        }
        let Ok(children) = fs::read_dir(entry.path()) else {
            continue;
        };
        for child in children.flatten() {
            let child_name = child.file_name();
            if let Some(ev) = child_name.to_str()
                && ev.starts_with("event")
            {
                out.insert(ev.to_owned());
            }
        }
    }
}

fn collect_hidraw_and_descriptor(
    hid_dev_dir: &Path,
    hidraw_nodes: &mut BTreeSet<String>,
    input_events: &mut BTreeSet<String>,
    has_ffa0: &mut bool,
) {
    if !*has_ffa0
        && let Some(desc) = read_bounded_descriptor(&hid_dev_dir.join("report_descriptor"))
        && descriptor_matches_config_channel(&desc)
    {
        *has_ffa0 = true;
    }
    if let Ok(nodes) = fs::read_dir(hid_dev_dir.join("hidraw")) {
        for node in nodes.flatten() {
            if let Some(name) = node.file_name().to_str()
                && name.starts_with("hidraw")
            {
                hidraw_nodes.insert(name.to_owned());
            }
        }
    }
    collect_input_events_under(&hid_dev_dir.join("input"), input_events);
}

fn inspect_device_interfaces(iface_paths: &[PathBuf]) -> (bool, Vec<String>, Vec<String>) {
    let mut has_ffa0 = false;
    let mut hidraw_nodes = BTreeSet::new();
    let mut input_events = BTreeSet::new();

    for iface_path in iface_paths {
        // Direct input subtree covers `xpad` (`045e:028e`) without `0003:*`.
        collect_input_events_under(&iface_path.join("input"), &mut input_events);
        // `usbhid` subtree covers `3537:*`, `054c:09cc`, and `057e:2009`.
        let Ok(children) = fs::read_dir(iface_path) else {
            continue;
        };
        for child in children.flatten() {
            let child_name_os = child.file_name();
            if let Some(child_name) = child_name_os.to_str()
                && child_name.starts_with("0003:")
            {
                collect_hidraw_and_descriptor(
                    &child.path(),
                    &mut hidraw_nodes,
                    &mut input_events,
                    &mut has_ffa0,
                );
            }
        }
    }

    (
        has_ffa0,
        hidraw_nodes.into_iter().collect(),
        input_events.into_iter().collect(),
    )
}

/// Scans `usb_sysfs` (read-only) for enriched topology of native `3537:*` and compat devices.
/// Never opens `/dev/hidraw*`.
#[must_use]
pub fn scan_sysfs_at(
    usb_sysfs: &Path,
    hidraw_sysfs: Option<&Path>,
    fleet: Option<&FleetRegistry>,
    redact: bool,
) -> Vec<UsbTopologyDevice> {
    let uniq_map = hidraw_sysfs
        .map(collect_hid_uniq_by_usb_name)
        .unwrap_or_default();
    let mut out = Vec::new();

    let Ok(entries) = fs::read_dir(usb_sysfs) else {
        return out;
    };
    // Single-pass directory read: partition USB device nodes and `<port>:*` interfaces together.
    let mut device_entries: Vec<(String, PathBuf)> = Vec::new();
    let mut iface_by_port: BTreeMap<String, Vec<PathBuf>> = BTreeMap::new();
    for entry in entries.flatten() {
        let p = entry.path();
        let Some(name) = p.file_name().and_then(|n| n.to_str()) else {
            continue;
        };
        if let Some((port, _iface)) = name.split_once(':') {
            iface_by_port.entry(port.to_owned()).or_default().push(p);
            continue;
        }
        if name.starts_with("usb") {
            continue;
        }
        device_entries.push((name.to_owned(), p));
    }

    for (port_path, p) in device_entries {
        let Some(vid_raw) = read_trimmed_file(&p.join("idVendor")) else {
            continue;
        };
        let Some(pid_raw) = read_trimmed_file(&p.join("idProduct")) else {
            continue;
        };
        let Ok(vid) = u16::from_str_radix(&vid_raw, 16) else {
            continue;
        };
        let Ok(pid) = u16::from_str_radix(&pid_raw, 16) else {
            continue;
        };

        let bcd_device = read_trimmed_file(&p.join("bcdDevice"));
        let is_native = vid == VENDOR_ID && (pid == PID_WIRED || pid == PID_DONGLE);
        let personality = if is_native {
            None
        } else {
            let Some(pers) = classify_foreign_usb(vid, pid, bcd_device.as_deref()) else {
                continue;
            };
            Some(pers)
        };

        let raw_usb_serial =
            read_trimmed_file(&p.join("serial")).and_then(|s| normalize_device_id_hint(&s));
        let raw_hid_uniq = uniq_map.get(&port_path).cloned();
        let matched_alias = if is_native {
            None
        } else {
            match_foreign_fleet_alias(fleet, raw_hid_uniq.as_deref(), raw_usb_serial.as_deref())
        };
        let confidence = if is_native {
            IdentityConfidence::ConfirmedNative
        } else if matched_alias.is_some() {
            IdentityConfidence::MatchedFleet
        } else {
            IdentityConfidence::CompatDeclaredPersonality
        };
        let (has_ffa0_config, hidraw_nodes, input_events) =
            iface_by_port.get(&port_path).map_or_else(
                || (false, Vec::new(), Vec::new()),
                |ifaces| inspect_device_interfaces(ifaces),
            );

        out.push(UsbTopologyDevice {
            port_path,
            vid,
            pid,
            busnum: parse_u32_file(&p.join("busnum")),
            devnum: parse_u32_file(&p.join("devnum")),
            devpath: read_trimmed_file(&p.join("devpath")),
            speed: read_trimmed_file(&p.join("speed")),
            bcd_device,
            b_num_interfaces: parse_u32_file(&p.join("bNumInterfaces")),
            power_control: read_trimmed_file(&p.join("power").join("control")),
            has_ffa0_config,
            hidraw_nodes,
            input_events,
            confidence,
            personality,
            matched_alias,
            hid_uniq: maybe_redact_identifier(raw_hid_uniq, redact),
            usb_serial: maybe_redact_identifier(raw_usb_serial, redact),
        });
    }

    out.sort_by(|a, b| a.port_path.cmp(&b.port_path));
    out
}

fn match_port_prefix(line: &str, port_prefixes: &[String]) -> Option<String> {
    for port in port_prefixes {
        let colon = format!("usb {port}:");
        let dot = format!("usb {port}.");
        let usbhid = format!("usbhid {port}:");
        if line.contains(&colon) || line.contains(&dot) || line.contains(&usbhid) {
            return Some(port.clone());
        }
    }
    None
}

fn line_has_usb_error_keyword(line_lower: &str) -> bool {
    LOG_ERROR_KEYWORDS.iter().any(|kw| line_lower.contains(kw))
}

fn trim_truncated_trailing_line(raw: &str, truncated: bool) -> &str {
    if !truncated {
        return raw;
    }
    raw.rfind('\n')
        .map_or("", |idx| raw.get(..=idx).unwrap_or(""))
}

/// Filters `journalctl -k --output=short-monotonic` output to matched USB port prefixes
/// and enumeration failure keywords. Redacts MACs and `SerialNumber:` values when `redact` is set.
#[must_use]
pub fn parse_usb_kernel_log(
    raw: &str,
    port_prefixes: &[String],
    redact: bool,
) -> Vec<UsbKernelLogEntry> {
    let mut entries = Vec::new();
    for raw_line in raw.lines() {
        let line = raw_line.trim();
        if line.is_empty() {
            continue;
        }
        let lower = line.to_ascii_lowercase();
        let matched_port = match_port_prefix(line, port_prefixes);
        let has_kw = line_has_usb_error_keyword(&lower);
        let is_usb_line = lower.contains("usb ")
            || lower.contains("usbhid ")
            || lower.contains("xhci_hcd")
            || lower.contains("hid-playstation")
            || lower.contains("hid-nintendo");

        let include = match matched_port {
            Some(_) => true,
            None => is_usb_line && has_kw,
        };
        if !include {
            continue;
        }
        let sanitized = if redact {
            redact_sensitive_text(line)
        } else {
            line.to_owned()
        };
        entries.push(UsbKernelLogEntry {
            port_prefix: matched_port,
            line: sanitized,
        });
    }
    entries
}

/// Maps a non-zero `journalctl` stderr or `ExecError` to a graceful degraded `UsbKernelLogReport`.
#[must_use]
pub fn classify_journalctl_stderr_error(stderr: &str) -> UsbKernelLogReport {
    let lower = stderr.to_ascii_lowercase();
    if lower.contains("permission denied")
        || lower.contains("insufficient permissions")
        || lower.contains("not seeing messages from other users")
        || lower.contains("no journal files were opened")
    {
        UsbKernelLogReport {
            status: KernelLogStatus::PermissionDenied,
            truncated: false,
            note: Some(
                "Kernel log access denied; add your user to the `systemd-journal` group or omit `--logs` for sysfs-only output."
                    .to_owned(),
            ),
            entries: Vec::new(),
        }
    } else {
        let detail = stderr.trim();
        let note = if detail.is_empty() {
            "journalctl exited with non-zero status".to_owned()
        } else {
            format!("journalctl failed: {detail}")
        };
        UsbKernelLogReport {
            status: KernelLogStatus::Unavailable,
            truncated: false,
            note: Some(note),
            entries: Vec::new(),
        }
    }
}

/// Runs bounded `journalctl -k` (2 s timeout, 256 KiB cap, zero `sudo`/`pkexec`) and filters entries.
#[must_use]
pub fn collect_usb_kernel_logs(port_prefixes: &[String], redact: bool) -> UsbKernelLogReport {
    let opts = ExecOpts::new(
        JOURNALCTL_TIMEOUT_SECS,
        JOURNALCTL_MAX_STDOUT_BYTES,
        JOURNALCTL_MAX_STDERR_BYTES,
    );
    match run_allowed_strs(
        "journalctl",
        &[
            "-k",
            "-b",
            "--no-pager",
            "--output=short-monotonic",
            "-n",
            "1500",
        ],
        None,
        opts,
    ) {
        Ok(out) => {
            let stderr = String::from_utf8_lossy(&out.stderr);
            if !out.status.success() {
                return classify_journalctl_stderr_error(&stderr);
            }
            if !stderr.trim().is_empty() {
                let classified = classify_journalctl_stderr_error(&stderr);
                if classified.status == KernelLogStatus::PermissionDenied {
                    return classified;
                }
            }
            let stdout = String::from_utf8_lossy(&out.stdout);
            let parse_input = trim_truncated_trailing_line(&stdout, out.stdout_truncated);
            let entries = parse_usb_kernel_log(parse_input, port_prefixes, redact);
            let note = out.stdout_truncated.then(|| {
                "journalctl output exceeded 256 KiB cap and was truncated before parsing."
                    .to_owned()
            });
            UsbKernelLogReport {
                status: KernelLogStatus::Ok,
                truncated: out.stdout_truncated,
                note,
                entries,
            }
        }
        Err(ExecError::Timeout { secs, .. }) => UsbKernelLogReport {
            status: KernelLogStatus::Timeout,
            truncated: false,
            note: Some(format!("journalctl timed out after {secs}s.")),
            entries: Vec::new(),
        },
        Err(err) => UsbKernelLogReport {
            status: KernelLogStatus::Unavailable,
            truncated: false,
            note: Some(format!("journalctl unavailable: {err}")),
            entries: Vec::new(),
        },
    }
}

/// Collects a full live read-only `UsbTopologySnapshot`.
#[must_use]
pub fn collect_usb_forensics(
    opts: &ForensicsOptions,
    fleet: &FleetRegistry,
) -> UsbTopologySnapshot {
    let devices = scan_sysfs_at(
        Path::new(SYS_USB_DEVICES),
        Some(Path::new(SYS_HIDRAW)),
        Some(fleet),
        opts.redact,
    );
    let kernel_logs = if opts.include_logs {
        let prefixes: Vec<String> = devices.iter().map(|d| d.port_path.clone()).collect();
        collect_usb_kernel_logs(&prefixes, opts.redact)
    } else {
        UsbKernelLogReport::disabled()
    };
    UsbTopologySnapshot {
        devices,
        redacted: opts.redact,
        kernel_logs,
    }
}

fn doctor_devices_from_topology(
    topology: &[UsbTopologyDevice],
) -> (Vec<NativeUsbDevice>, Vec<ForeignUsbDevice>) {
    let mut native = Vec::new();
    let mut foreign = Vec::new();
    for dev in topology {
        if let Some(personality) = dev.personality {
            foreign.push(ForeignUsbDevice {
                sysfs_name: dev.port_path.clone(),
                vid: dev.vid,
                pid: dev.pid,
                bcd_device: dev.bcd_device.clone(),
                personality,
                confidence: dev.confidence,
                matched_alias: dev.matched_alias.clone(),
                hid_uniq: dev.hid_uniq.clone(),
                usb_serial: dev.usb_serial.clone(),
            });
        } else {
            let kind = if dev.pid == PID_DONGLE {
                ConnectionKind::Dongle24Ghz
            } else {
                ConnectionKind::WiredUsbC
            };
            native.push(NativeUsbDevice {
                sysfs_name: dev.port_path.clone(),
                vid: dev.vid,
                pid: dev.pid,
                kind,
                bcd_device: dev.bcd_device.clone(),
                usb_serial: dev.usb_serial.clone(),
                confidence: dev.confidence,
            });
        }
    }
    (native, foreign)
}

/// Collects the complete `doctor usb` report using a single point-in-time `sysfs` pass.
#[must_use]
pub fn collect_usb_doctor_full_report(
    opts: &ForensicsOptions,
    fleet: &FleetRegistry,
) -> UsbDoctorFullReport {
    let rel = current_kernel_release();
    collect_usb_doctor_full_report_at(Path::new("/"), rel.as_deref(), opts, fleet)
}

/// Collects the complete `doctor usb` report against an explicit filesystem root (single pass).
#[must_use]
pub fn collect_usb_doctor_full_report_at(
    root: &Path,
    kernel_release: Option<&str>,
    opts: &ForensicsOptions,
    fleet: &FleetRegistry,
) -> UsbDoctorFullReport {
    let usb_sysfs = root.join(SYS_USB_DEVICES.trim_start_matches('/'));
    let hidraw_sysfs = root.join(SYS_HIDRAW.trim_start_matches('/'));
    let topology = scan_sysfs_at(&usb_sysfs, Some(&hidraw_sysfs), Some(fleet), opts.redact);
    let (native_usb, foreign_usb) = doctor_devices_from_topology(&topology);
    let env = probe_usbc_env_at(root, kernel_release);
    let remediation_hints = build_usb_remediation_hints(&native_usb, &foreign_usb, &env);
    let kernel_logs = if opts.include_logs {
        let prefixes: Vec<String> = topology.iter().map(|d| d.port_path.clone()).collect();
        collect_usb_kernel_logs(&prefixes, opts.redact)
    } else {
        UsbKernelLogReport::disabled()
    };
    UsbDoctorFullReport {
        doctor: UsbDoctorReport {
            native_usb,
            foreign_usb,
            env,
            remediation_hints,
        },
        topology,
        redacted: opts.redact,
        kernel_logs,
    }
}

#[cfg(test)]
#[expect(clippy::unwrap_used, reason = "unit test module")]
mod tests {
    use super::*;
    use crate::fleet::FleetEntry;
    use crate::model::ConnectionKind;
    use crate::usb_env::{ForeignUsbDevice, ModuleState, NativeUsbDevice, UsbcEnv};
    use std::path::PathBuf;
    use std::sync::atomic::{AtomicU64, Ordering};

    static TEST_SEQ: AtomicU64 = AtomicU64::new(0);

    fn temp_dir(tag: &str) -> PathBuf {
        let id = TEST_SEQ.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "supernova-usb-topo-{tag}-{}-{id}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        dir
    }

    fn write_file(path: &Path, content: impl AsRef<[u8]>) {
        if let Some(parent) = path.parent() {
            fs::create_dir_all(parent).unwrap();
        }
        fs::write(path, content).unwrap();
    }

    #[test]
    fn scan_sysfs_at_covers_native_usbhid_xpad_switch_filter_and_redaction() {
        let root = temp_dir("scan");
        let usb = root.join("usb");
        let hidraw = root.join("hidraw");
        fs::create_dir_all(&hidraw).unwrap();

        // Root hub must be ignored even if idVendor/idProduct existed.
        let hub = usb.join("usb2");
        write_file(&hub.join("idVendor"), "3537\n");
        write_file(&hub.join("idProduct"), "100e\n");

        // Native dongle 3537:103e must be classified ConfirmedNative.
        let dongle = usb.join("2-2");
        write_file(&dongle.join("idVendor"), "3537\n");
        write_file(&dongle.join("idProduct"), "103e\n");
        write_file(&dongle.join("bcdDevice"), "0100\n");

        // Unknown PID under GameSir vendor must be ignored.
        let unknown_vendor = usb.join("2-7");
        write_file(&unknown_vendor.join("idVendor"), "3537\n");
        write_file(&unknown_vendor.join("idProduct"), "9999\n");

        // Native wired 3537:100e with usbhid + 0xFFA0 descriptor + hidraw + event.
        let native = usb.join("2-3");
        write_file(&native.join("idVendor"), "3537\n");
        write_file(&native.join("idProduct"), "100e\n");
        write_file(&native.join("busnum"), "2\n");
        write_file(&native.join("devnum"), "17\n");
        write_file(&native.join("devpath"), "3\n");
        write_file(&native.join("speed"), "12\n");
        write_file(&native.join("bcdDevice"), "0110\n");
        write_file(&native.join("bNumInterfaces"), "3\n");
        write_file(&native.join("power/control"), "on\n");
        write_file(&native.join("serial"), "SN-TEST-001\n");

        let iface_cfg = usb.join("2-3:1.1/0003:3537:100E.0002");
        let config_desc: [u8; 7] = [0x06, 0xA0, 0xFF, 0x85, 0x06, 0x85, 0x07];
        write_file(&iface_cfg.join("report_descriptor"), config_desc);
        fs::create_dir_all(iface_cfg.join("hidraw/hidraw4")).unwrap();
        fs::create_dir_all(iface_cfg.join("input/input9/event12")).unwrap();

        // xpad 045e:028e with direct input/input*/event* (no 0003:* / no hidraw).
        let xpad = usb.join("2-4");
        write_file(&xpad.join("idVendor"), "045e\n");
        write_file(&xpad.join("idProduct"), "028e\n");
        write_file(&xpad.join("bcdDevice"), "0114\n");
        write_file(&xpad.join("speed"), "12\n");
        write_file(&xpad.join("power/control"), "auto\n");
        fs::create_dir_all(usb.join("2-4:1.0/input/input11/event15")).unwrap();

        // Genuine Nintendo Switch Pro (bcdDevice 0200) must be ignored.
        let genuine_switch = usb.join("2-5");
        write_file(&genuine_switch.join("idVendor"), "057e\n");
        write_file(&genuine_switch.join("idProduct"), "2009\n");
        write_file(&genuine_switch.join("bcdDevice"), "0200\n");

        // DS4 compat matched via hidraw uevent HID_UNIQ to fleet.json.
        // Mirror real Linux sysfs: `<port>:1.0` lives under `<port>/` and is symlinked in `usb/`.
        let ds4 = usb.join("2-6");
        write_file(&ds4.join("idVendor"), "054c\n");
        write_file(&ds4.join("idProduct"), "09cc\n");
        write_file(&ds4.join("bcdDevice"), "0100\n");
        let ds4_iface = ds4.join("2-6:1.0");
        let ds4_hid = ds4_iface.join("0003:054C:09CC.0005");
        write_file(&ds4_hid.join("uevent"), "HID_UNIQ=aa:bb:cc:dd:ee:ff\n");
        write_file(&ds4_hid.join("report_descriptor"), [0x05, 0x01, 0x09, 0x05]);
        std::os::unix::fs::symlink(&ds4_iface, usb.join("2-6:1.0")).unwrap();
        let hr_dir = hidraw.join("hidraw7");
        fs::create_dir_all(&hr_dir).unwrap();
        std::os::unix::fs::symlink(&ds4_hid, hr_dir.join("device")).unwrap();

        let mut fleet = FleetRegistry::default();
        fleet
            .upsert(FleetEntry {
                alias: "living-room".to_owned(),
                slot: Some(1),
                controller_mac: None,
                dongle_mac: None,
                usb_serial: None,
                ds4_uniq: Some("aa:bb:cc:dd:ee:ff".to_owned()),
                panel_color: None,
                last_fw: None,
                last_dongle_fw: None,
                gyro_bias_mlsb: None,
                notes: None,
            })
            .unwrap();

        let redacted = scan_sysfs_at(&usb, Some(&hidraw), Some(&fleet), true);
        assert_eq!(redacted.len(), 4);
        assert_eq!(redacted[0].port_path, "2-2");
        assert_eq!(redacted[0].pid, 0x103e);
        assert_eq!(redacted[0].confidence, IdentityConfidence::ConfirmedNative);
        assert!(redacted[0].personality.is_none());

        let d0 = &redacted[1];
        assert_eq!(d0.port_path, "2-3");
        assert_eq!(d0.busnum, Some(2));
        assert_eq!(d0.devnum, Some(17));
        assert_eq!(d0.devpath.as_deref(), Some("3"));
        assert_eq!(d0.speed.as_deref(), Some("12"));
        assert_eq!(d0.b_num_interfaces, Some(3));
        assert_eq!(d0.power_control.as_deref(), Some("on"));
        assert!(d0.has_ffa0_config);
        assert_eq!(d0.hidraw_nodes, vec!["hidraw4"]);
        assert_eq!(d0.input_events, vec!["event12"]);
        assert_eq!(d0.confidence, IdentityConfidence::ConfirmedNative);
        assert_eq!(d0.usb_serial.as_deref(), Some("<REDACTED>"));

        let d1 = &redacted[2];
        assert_eq!(d1.port_path, "2-4");
        assert!(!d1.has_ffa0_config);
        assert!(d1.hidraw_nodes.is_empty());
        assert_eq!(d1.input_events, vec!["event15"]);
        assert_eq!(d1.personality, Some(ForeignPersonality::GenericX360Compat));
        assert_eq!(d1.confidence, IdentityConfidence::CompatDeclaredPersonality);
        assert!(d1.usb_serial.is_none());

        let d2 = &redacted[3];
        assert_eq!(d2.port_path, "2-6");
        assert!(!d2.has_ffa0_config);
        assert_eq!(d2.confidence, IdentityConfidence::MatchedFleet);
        assert_eq!(d2.matched_alias.as_deref(), Some("living-room"));
        assert_eq!(d2.hid_uniq.as_deref(), Some("<REDACTED>"));

        let raw = scan_sysfs_at(&usb, Some(&hidraw), Some(&fleet), false);
        assert_eq!(raw[1].usb_serial.as_deref(), Some("sn-test-001"));
        assert_eq!(raw[3].hid_uniq.as_deref(), Some("aa:bb:cc:dd:ee:ff"));

        let _ = fs::remove_dir_all(&root);
    }

    #[test]
    fn parse_usb_kernel_log_respects_port_boundaries_keywords_and_redaction() {
        let log = "\
[  10.100000] kernel: usb 2-3: SerialNumber: ABC123456
[  10.200000] kernel: usb 2-31: unrelated mouse attached
[  11.000000] kernel: usb 2-4: device descriptor read/64, error -71
[  11.500000] kernel: hid-playstation 0003:054C:09CC.0002: failed to read MAC aa:bb:cc:dd:ee:ff
[  12.000000] kernel: usb 1-2: normal keyboard attached
[  12.100000] kernel: usb 2-3.1: reset full-speed USB device
[  12.200000] kernel: usbhid 2-3:1.0: can't add hid device: -71
[  12.300000] kernel: xhci_hcd 0000:00:14.0: Transfer error -110
[  12.400000] kernel: xhci_hcd 0000:00:14.0: routine hub info
";
        let prefixes = vec!["2-3".to_owned()];
        let redacted = parse_usb_kernel_log(log, &prefixes, true);
        assert_eq!(redacted.len(), 6);
        assert_eq!(redacted[0].port_prefix.as_deref(), Some("2-3"));
        assert_eq!(
            redacted[0].line,
            "[  10.100000] kernel: usb 2-3: SerialNumber: <REDACTED>"
        );
        assert!(redacted[1].port_prefix.is_none());
        assert!(redacted[1].line.contains("-71"));
        assert!(redacted[2].line.contains("0003:054C:09CC.0002"));
        assert!(redacted[2].line.contains("<REDACTED_MAC>"));
        assert!(!redacted[2].line.contains("aa:bb:cc:dd:ee:ff"));
        assert_eq!(redacted[3].port_prefix.as_deref(), Some("2-3"));
        assert_eq!(redacted[4].port_prefix.as_deref(), Some("2-3"));
        assert!(redacted[4].line.contains("usbhid 2-3:1.0"));
        assert!(redacted[5].port_prefix.is_none());
        assert!(redacted[5].line.contains("xhci_hcd"));

        let raw = parse_usb_kernel_log(log, &prefixes, false);
        assert!(raw[0].line.contains("ABC123456"));
        assert!(raw[2].line.contains("aa:bb:cc:dd:ee:ff"));
    }

    #[test]
    fn collect_usb_doctor_full_report_at_uses_single_consistent_sysfs_snapshot() {
        let root = temp_dir("single-pass");
        let usb = root.join("sys/bus/usb/devices");
        let hidraw = root.join("sys/class/hidraw");
        fs::create_dir_all(&hidraw).unwrap();

        let native = usb.join("2-3");
        write_file(&native.join("idVendor"), "3537\n");
        write_file(&native.join("idProduct"), "103e\n");
        write_file(&native.join("serial"), "SER-NATIVE\n");

        let ds4 = usb.join("2-4");
        write_file(&ds4.join("idVendor"), "054c\n");
        write_file(&ds4.join("idProduct"), "09cc\n");
        write_file(&ds4.join("bcdDevice"), "0100\n");

        let fleet = FleetRegistry::default();
        let report = collect_usb_doctor_full_report_at(
            &root,
            Some("7.0"),
            &ForensicsOptions {
                include_logs: false,
                redact: true,
            },
            &fleet,
        );
        assert!(report.redacted);
        assert_eq!(report.topology.len(), 2);
        assert_eq!(report.doctor.native_usb.len(), 1);
        assert_eq!(
            report.doctor.native_usb[0].kind,
            ConnectionKind::Dongle24Ghz
        );
        assert_eq!(
            report.doctor.native_usb[0].usb_serial.as_deref(),
            Some("<REDACTED>")
        );
        assert_eq!(report.doctor.foreign_usb.len(), 1);
        assert_eq!(
            report.doctor.foreign_usb[0].personality,
            ForeignPersonality::Ds4Compat
        );
        assert_eq!(report.kernel_logs.status, KernelLogStatus::Disabled);

        let _ = fs::remove_dir_all(&root);
    }

    #[test]
    fn redact_sensitive_text_masks_mac_and_serial_variants() {
        let line =
            "dev 057e:2009 SerialNumber: X1Y2Z3, mac=AA-BB-CC-DD-EE-FF and 11:22:33:44:55:66";
        let out = redact_sensitive_text(line);
        assert_eq!(
            out,
            "dev 057e:2009 SerialNumber: <REDACTED>, mac=<REDACTED_MAC> and <REDACTED_MAC>"
        );
        // Must not corrupt longer hex runs or USB IDs, and must leave empty SerialNumber intact.
        assert_eq!(
            redact_sensitive_text("usb 0003:054C:09CC.0002 aa:bb:cc:dd:ee:ff:00"),
            "usb 0003:054C:09CC.0002 aa:bb:cc:dd:ee:ff:00"
        );
        assert_eq!(redact_sensitive_text("SerialNumber: "), "SerialNumber: ");
        assert_eq!(
            redact_sensitive_text("usb 2-3: SerialNumber: SN 1234"),
            "usb 2-3: SerialNumber: <REDACTED>"
        );
        assert_eq!(
            redact_sensitive_text("usb 2-3: SerialNumber: SN 1234  "),
            "usb 2-3: SerialNumber: <REDACTED>  "
        );
        assert_eq!(
            redact_sensitive_text("SerialNumber: AB 12; ok"),
            "SerialNumber: <REDACTED>; ok"
        );
        assert_eq!(
            redact_sensitive_text("SerialNumber:   , ok"),
            "SerialNumber:   , ok"
        );
        assert_eq!(redact_sensitive_text("aa:bb:cc:dd:ee:ff"), "<REDACTED_MAC>");
        assert_eq!(
            redact_sensitive_text("aa:bb:cc:dd:ee:gg"),
            "aa:bb:cc:dd:ee:gg"
        );
        assert_eq!(
            redact_sensitive_text("aa:bb:cc:dd-ee:ff"),
            "aa:bb:cc:dd-ee:ff"
        );
        assert_eq!(
            redact_sensitive_text("aa:b:cc:dd:ee:fff"),
            "aa:b:cc:dd:ee:fff"
        );
        // Delimiter-adjacent MACs (trailing colon / leading colon / hyphens).
        assert_eq!(
            redact_sensitive_text(":aa:bb:cc:dd:ee:ff"),
            ":<REDACTED_MAC>"
        );
        assert_eq!(
            redact_sensitive_text("addr:aa:bb:cc:dd:ee:ff:"),
            "addr:<REDACTED_MAC>:"
        );
        assert_eq!(
            redact_sensitive_text("bt-aa:bb:cc:dd:ee:ff-"),
            "bt-<REDACTED_MAC>-"
        );
        // Hex-ending non-hex prefixes must NOT swallow and expose the following MAC.
        assert_eq!(
            redact_sensitive_text("mac:aa:bb:cc:dd:ee:ff"),
            "mac:<REDACTED_MAC>"
        );
        assert_eq!(
            redact_sensitive_text("mac-aa-bb-cc-dd-ee-ff"),
            "mac-<REDACTED_MAC>"
        );
        assert_eq!(
            redact_sensitive_text("id:aa:bb:cc:dd:ee:ff"),
            "id:<REDACTED_MAC>"
        );
        assert_eq!(
            redact_sensitive_text("device-aa:bb:cc:dd:ee:ff"),
            "device-<REDACTED_MAC>"
        );
        assert_eq!(
            redact_sensitive_text("pad1:aa:bb:cc:dd:ee:ff"),
            "pad1:<REDACTED_MAC>"
        );
        assert_eq!(
            redact_sensitive_text("pad1-aa-bb-cc-dd-ee-ff"),
            "pad1-<REDACTED_MAC>"
        );
        assert_eq!(
            redact_sensitive_text("0xdead:aa:bb:cc:dd:ee:ff"),
            "0xdead:<REDACTED_MAC>"
        );
        // Pure-hex prefix before the same separator indicates a longer hex run and stays intact.
        assert_eq!(
            redact_sensitive_text("a1b2:aa:bb:cc:dd:ee:ff"),
            "a1b2:aa:bb:cc:dd:ee:ff"
        );
        assert_eq!(
            redact_sensitive_text("00aa:bb:cc:dd:ee:ff"),
            "00aa:bb:cc:dd:ee:ff"
        );
        // short-monotonic hostname redaction (single token only; hostless or multi-word untouched).
        assert_eq!(
            redact_sensitive_text("[  10.100000] work-host kernel: usb 2-3: SerialNumber: ABC"),
            "[  10.100000] <REDACTED_HOST> kernel: usb 2-3: SerialNumber: <REDACTED>"
        );
        assert_eq!(
            redact_sensitive_text("[  10.100000] kernel: usb 2-3: ok"),
            "[  10.100000] kernel: usb 2-3: ok"
        );
        assert_eq!(
            redact_sensitive_text("[  10.100000]  kernel: usb 2-3: ok"),
            "[  10.100000]  kernel: usb 2-3: ok"
        );
        assert_eq!(
            redact_sensitive_text("[  10.100000] two words kernel: usb 2-3: ok"),
            "[  10.100000] two words kernel: usb 2-3: ok"
        );
    }

    #[test]
    fn classify_journalctl_stderr_error_handles_permission_denied_and_generic() {
        for msg in [
            "Permission denied",
            "Insufficient permissions",
            "Hint: You are currently not seeing messages from other users and the system.",
            "No journal files were opened due to insufficient permissions.",
        ] {
            let denied = classify_journalctl_stderr_error(msg);
            assert_eq!(denied.status, KernelLogStatus::PermissionDenied);
            assert!(denied.note.as_deref().unwrap().contains("systemd-journal"));
        }

        let other = classify_journalctl_stderr_error("boom");
        assert_eq!(other.status, KernelLogStatus::Unavailable);
        assert!(other.note.as_deref().unwrap().contains("boom"));

        let empty = classify_journalctl_stderr_error("   ");
        assert_eq!(empty.status, KernelLogStatus::Unavailable);
        assert!(empty.note.as_deref().unwrap().contains("non-zero"));
    }

    #[test]
    fn redact_usb_doctor_report_masks_serials_and_uniq() {
        let mut report = UsbDoctorReport {
            native_usb: vec![NativeUsbDevice {
                sysfs_name: "2-3".to_owned(),
                vid: 0x3537,
                pid: 0x100e,
                kind: ConnectionKind::WiredUsbC,
                bcd_device: Some("0110".to_owned()),
                usb_serial: Some("SER-1".to_owned()),
                confidence: IdentityConfidence::ConfirmedNative,
            }],
            foreign_usb: vec![ForeignUsbDevice {
                sysfs_name: "2-4".to_owned(),
                vid: 0x054c,
                pid: 0x09cc,
                bcd_device: Some("0100".to_owned()),
                personality: ForeignPersonality::Ds4Compat,
                confidence: IdentityConfidence::MatchedFleet,
                matched_alias: Some("pad1".to_owned()),
                hid_uniq: Some("aa:bb:cc:dd:ee:ff".to_owned()),
                usb_serial: Some("SER-2".to_owned()),
            }],
            env: UsbcEnv {
                quirk_057e_2009_i: Some(true),
                hid_nintendo: ModuleState::NotLoaded,
                kernel_release: Some("7.0".to_owned()),
            },
            remediation_hints: vec![],
        };
        redact_usb_doctor_report(&mut report);
        assert_eq!(
            report.native_usb[0].usb_serial.as_deref(),
            Some("<REDACTED>")
        );
        assert_eq!(
            report.foreign_usb[0].hid_uniq.as_deref(),
            Some("<REDACTED>")
        );
        assert_eq!(
            report.foreign_usb[0].usb_serial.as_deref(),
            Some("<REDACTED>")
        );
    }

    #[test]
    fn read_bounded_descriptor_rejects_oversized_file() {
        let root = temp_dir("desc-cap");
        let ok_path = root.join("ok");
        write_file(&ok_path, vec![0x06u8; MAX_REPORT_DESCRIPTOR_BYTES]);
        assert_eq!(
            read_bounded_descriptor(&ok_path).map(|v| v.len()),
            Some(MAX_REPORT_DESCRIPTOR_BYTES)
        );
        let big_path = root.join("big");
        write_file(&big_path, vec![0x06u8; MAX_REPORT_DESCRIPTOR_BYTES + 1]);
        assert!(read_bounded_descriptor(&big_path).is_none());
        let _ = fs::remove_dir_all(&root);
    }

    #[test]
    fn trim_truncated_trailing_line_drops_partial_mac_line() {
        let partial = "line1\nusb 2-3: error -71 aa:bb:cc:dd:";
        assert_eq!(trim_truncated_trailing_line(partial, false), partial);
        assert_eq!(trim_truncated_trailing_line(partial, true), "line1\n");
        assert_eq!(
            trim_truncated_trailing_line("no-newline aa:bb:cc", true),
            ""
        );
    }
}
