//! Read-only `evdev` input latency probe (P2 vertical slice: Input Latency Lab).
//!
//! Design invariants:
//! - Zero external crates beyond existing `libc`, `serde`, and `thiserror`.
//! - Opens `/dev/input/eventN` strictly with `O_RDONLY | O_NONBLOCK | O_CLOEXEC | O_NOFOLLOW`.
//! - NEVER invokes `EVIOCGRAB` (games, Steam Input, and compositors keep uninterrupted input).
//! - NEVER opens `/dev/hidraw*` (avoids observer interference with the `0x0A/0x03` stream).
//! - Uses `EVIOCSCLOCKID(CLOCK_MONOTONIC)` so NTP steps cannot corrupt inter-report intervals.
//! - Computes `dt` strictly between `EV_SYN`/`SYN_REPORT` events, discards intervals spanning
//!   `SYN_DROPPED`, and separates idle gaps (`dt > 50 ms`) from active-motion jitter.
//! - Reports `evdev_*` metrics, world-readable `usb_endpoint_max_hz` from `sysfs`, and leaves
//!   `usb_polling_rate_hz` strictly `None` (`unavailable_without_usbmon`).

use crate::error::CoreError;
use crate::fleet::FleetRegistry;
use crate::hotplug::poll_timeout_ms;
use crate::ipc::check_posix_rc;
use crate::usb_env::{IdentityConfidence, read_trimmed_file};
use crate::usb_topology::{UsbTopologyDevice, scan_sysfs_at};
use serde::{Deserialize, Serialize};
use std::fs::{self, File, OpenOptions};
use std::io::{self, Read};
use std::mem::{offset_of, size_of};
use std::os::fd::AsRawFd;
use std::os::unix::fs::OpenOptionsExt;
use std::path::Path;
use std::time::{Duration, Instant};

pub(crate) const SYS_USB_DEVICES: &str = "/sys/bus/usb/devices";
pub(crate) const SYS_HIDRAW: &str = "/sys/class/hidraw";
const SYS_CLASS_INPUT: &str = "/sys/class/input";

/// Default measurement window in seconds.
pub const DEFAULT_LATENCY_DURATION_SECS: u64 = 3;
/// Minimum allowed measurement window in seconds.
pub const MIN_LATENCY_DURATION_SECS: u64 = 1;
/// Maximum allowed measurement window in seconds.
pub const MAX_LATENCY_DURATION_SECS: u64 = 60;
/// Intervals strictly greater than this (50 ms) are counted as idle pauses, not active jitter.
pub const IDLE_GAP_THRESHOLD_US: u64 = 50_000;
/// Upper bound on retained active-interval samples to keep memory strictly bounded.
pub const MAX_RETAINED_INTERVALS: usize = 200_000;

pub(crate) const EV_SYN: u16 = 0x00;
pub(crate) const EV_ABS: u16 = 0x03;
pub(crate) const SYN_REPORT: u16 = 0;
pub(crate) const SYN_DROPPED: u16 = 3;
pub(crate) const ABS_X: u16 = 0x00;
pub(crate) const ABS_Y: u16 = 0x01;
const EV_MAX: usize = 0x1f;
const ABS_MAX: usize = 0x3f;
const EV_BIT_BYTES: usize = (EV_MAX + 8) / 8;
pub(crate) const ABS_BIT_BYTES: usize = (ABS_MAX + 8) / 8;
const EV_NAME_BUF_LEN: usize = 128;
pub(crate) const READ_BATCH_EVENTS: usize = 64;
const EVDEV_READ_BUF_BYTES: usize = READ_BATCH_EVENTS * INPUT_EVENT_SIZE;
const MAX_PRE_DRAIN_READS: usize = 64;

pub(crate) const INPUT_EVENT_SIZE: usize = size_of::<libc::input_event>();
const INPUT_EVENT_TYPE_OFFSET: usize = offset_of!(libc::input_event, type_);
const INPUT_EVENT_CODE_OFFSET: usize = offset_of!(libc::input_event, code);
const INPUT_EVENT_VALUE_OFFSET: usize = offset_of!(libc::input_event, value);

#[cfg(target_pointer_width = "64")]
const TIMEVAL_SEC_BYTE_OFFSET: usize =
    offset_of!(libc::input_event, time) + offset_of!(libc::timeval, tv_sec);
#[cfg(target_pointer_width = "64")]
const TIMEVAL_USEC_BYTE_OFFSET: usize =
    offset_of!(libc::input_event, time) + offset_of!(libc::timeval, tv_usec);
#[cfg(target_pointer_width = "64")]
const TIMEVAL_SEC_SIZE: usize = size_of::<libc::time_t>();
#[cfg(target_pointer_width = "64")]
const TIMEVAL_USEC_SIZE: usize = size_of::<libc::suseconds_t>();

// On 32-bit Linux (both legacy time32 `timeval` and Y2038 time64 `input_event_sec/usec` as
// `__kernel_ulong_t`), kernel `struct input_event` always places two 4-byte timestamps at 0..8.
// Using pointer-width cfg avoids relying on `libc`'s internal `linux_time_bits64` cfg.
#[cfg(target_pointer_width = "32")]
const TIMEVAL_SEC_BYTE_OFFSET: usize = 0;
#[cfg(target_pointer_width = "32")]
const TIMEVAL_USEC_BYTE_OFFSET: usize = 4;
#[cfg(target_pointer_width = "32")]
const TIMEVAL_SEC_SIZE: usize = 4;
#[cfg(target_pointer_width = "32")]
const TIMEVAL_USEC_SIZE: usize = 4;
#[cfg(target_pointer_width = "32")]
const _: () = assert!(INPUT_EVENT_TYPE_OFFSET == 8);

// Compile-time ABI checks against `libc` on 64-bit Linux.
#[cfg(target_pointer_width = "64")]
const _: () = assert!(INPUT_EVENT_SIZE == 24);
#[cfg(target_pointer_width = "64")]
const _: () = assert!(INPUT_EVENT_TYPE_OFFSET == 16);
#[cfg(target_pointer_width = "64")]
const _: () = assert!(INPUT_EVENT_CODE_OFFSET == 18);
#[cfg(target_pointer_width = "64")]
const _: () = assert!(INPUT_EVENT_VALUE_OFFSET == 20);

// Linux generic `_IOC(dir, type, nr, size)` layout (`asm-generic/ioctl.h`).
#[cfg(not(any(
    target_arch = "mips",
    target_arch = "mips64",
    target_arch = "powerpc",
    target_arch = "powerpc64",
    target_arch = "sparc",
    target_arch = "sparc64"
)))]
pub(crate) const fn linux_ioc(dir: u32, ty: u8, nr: u8, size: usize) -> libc::Ioctl {
    let val = (dir << 30) | ((size as u32) << 16) | ((ty as u32) << 8) | (nr as u32);
    val as libc::Ioctl
}

#[cfg(any(
    target_arch = "mips",
    target_arch = "mips64",
    target_arch = "powerpc",
    target_arch = "powerpc64",
    target_arch = "sparc",
    target_arch = "sparc64"
))]
pub(crate) const fn linux_ioc(dir: u32, ty: u8, nr: u8, size: usize) -> libc::Ioctl {
    let val = (dir << 29) | ((size as u32) << 16) | ((ty as u32) << 8) | (nr as u32);
    val as libc::Ioctl
}

#[cfg(not(any(
    target_arch = "mips",
    target_arch = "mips64",
    target_arch = "powerpc",
    target_arch = "powerpc64",
    target_arch = "sparc",
    target_arch = "sparc64"
)))]
const IOC_WRITE: u32 = 1;
#[cfg(not(any(
    target_arch = "mips",
    target_arch = "mips64",
    target_arch = "powerpc",
    target_arch = "powerpc64",
    target_arch = "sparc",
    target_arch = "sparc64"
)))]
pub(crate) const IOC_READ: u32 = 2;

#[cfg(any(
    target_arch = "mips",
    target_arch = "mips64",
    target_arch = "powerpc",
    target_arch = "powerpc64",
    target_arch = "sparc",
    target_arch = "sparc64"
))]
const IOC_WRITE: u32 = 4;
#[cfg(any(
    target_arch = "mips",
    target_arch = "mips64",
    target_arch = "powerpc",
    target_arch = "powerpc64",
    target_arch = "sparc",
    target_arch = "sparc64"
))]
pub(crate) const IOC_READ: u32 = 2;

const fn eviocgbit(ev: u8, len: usize) -> libc::Ioctl {
    linux_ioc(IOC_READ, b'E', 0x20 + ev, len)
}

const fn eviocgname(len: usize) -> libc::Ioctl {
    linux_ioc(IOC_READ, b'E', 0x06, len)
}

const EVIOCSCLOCKID: libc::Ioctl = linux_ioc(IOC_WRITE, b'E', 0xa0, size_of::<libc::c_int>());

// Verify generic Linux `ioctl` request numbers match `<linux/input.h>`.
#[cfg(not(any(
    target_arch = "mips",
    target_arch = "mips64",
    target_arch = "powerpc",
    target_arch = "powerpc64",
    target_arch = "sparc",
    target_arch = "sparc64"
)))]
const _: () = {
    assert!(EVIOCSCLOCKID as u32 == 0x4004_45a0);
    assert!(eviocgbit(0, EV_BIT_BYTES) as u32 == 0x8004_4520);
    assert!(eviocgbit(EV_ABS as u8, ABS_BIT_BYTES) as u32 == 0x8008_4523);
    assert!(eviocgname(EV_NAME_BUF_LEN) as u32 == 0x8080_4506);
};

/// Options controlling a read-only `evdev` latency measurement.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LatencyOptions {
    pub duration: Duration,
    pub event: Option<String>,
}

impl Default for LatencyOptions {
    fn default() -> Self {
        Self {
            duration: Duration::from_secs(DEFAULT_LATENCY_DURATION_SECS),
            event: None,
        }
    }
}

/// Overall outcome of a read-only `evdev` latency measurement.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LatencyStatus {
    Ok,
    NoDevice,
    NoGamepadEventNode,
    PermissionDenied,
    ClockError,
    NoSamples,
    IoError,
}

impl LatencyStatus {
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Ok => "ok",
            Self::NoDevice => "no_device",
            Self::NoGamepadEventNode => "no_gamepad_event_node",
            Self::PermissionDenied => "permission_denied",
            Self::ClockError => "clock_error",
            Self::NoSamples => "no_samples",
            Self::IoError => "io_error",
        }
    }
}

/// Explicit honesty marker explaining why real USB bus polling rate is unavailable unprivileged.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum UsbPollingRateStatus {
    UnavailableWithoutUsbmon,
}

impl UsbPollingRateStatus {
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::UnavailableWithoutUsbmon => "unavailable_without_usbmon",
        }
    }
}

/// World-readable USB Interrupt-IN descriptor metadata read from `sysfs`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct UsbEndpointInfo {
    pub interface_name: String,
    pub endpoint_name: String,
    pub speed_mbps: String,
    pub b_interval_hex: String,
    pub b_interval: u8,
    pub max_hz: f64,
}

/// Aggregated `evdev` interval statistics derived strictly from active `SYN_REPORT` batches.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
pub struct LatencyMetrics {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub evdev_report_rate_hz: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub evdev_interval_jitter_us: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub evdev_p50_interval_us: Option<u64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub evdev_p99_interval_us: Option<u64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub evdev_min_interval_us: Option<u64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub evdev_mean_interval_us: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub evdev_max_interval_us: Option<u64>,
    pub active_samples: u64,
    pub idle_gaps: u64,
    pub dropped_batches: u64,
    pub discarded_non_monotonic: u64,
    pub intervals_capped: bool,
    pub syn_reports: u64,
    pub total_events: u64,
}

/// Full report emitted by `supernova-ctl doctor latency [--duration N] [--event eventN] [--json]`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LatencyReport {
    pub status: LatencyStatus,
    pub duration_secs: u64,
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
    pub hidraw_opened: bool,
    #[serde(flatten)]
    pub metrics: LatencyMetrics,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub usb_endpoint_max_hz: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub usb_endpoint: Option<UsbEndpointInfo>,
    /// Always `None`: true USB wire polling requires `usbmon`/privileged capture.
    pub usb_polling_rate_hz: Option<f64>,
    pub usb_polling_rate_status: UsbPollingRateStatus,
    #[serde(default)]
    pub notes: Vec<String>,
}

impl LatencyReport {
    fn base(status: LatencyStatus, duration_secs: u64) -> Self {
        Self {
            status,
            duration_secs,
            selected_event: None,
            device_name: None,
            vid: None,
            pid: None,
            port_path: None,
            confidence: None,
            clock_source: None,
            hidraw_opened: false,
            metrics: LatencyMetrics::default(),
            usb_endpoint_max_hz: None,
            usb_endpoint: None,
            usb_polling_rate_hz: None,
            usb_polling_rate_status: UsbPollingRateStatus::UnavailableWithoutUsbmon,
            notes: Vec::new(),
        }
    }
}

/// Validates an `--event` selector (`event12` or `/dev/input/event12`).
pub fn parse_event_selector(raw: &str) -> Result<String, CoreError> {
    let trimmed = raw.trim();
    let name = trimmed.strip_prefix("/dev/input/").unwrap_or(trimmed);
    let Some(digits) = name.strip_prefix("event") else {
        return Err(CoreError::InvalidValue {
            field: "--event",
            detail: format!("expected eventN or /dev/input/eventN, got '{raw}'"),
        });
    };
    if digits.is_empty() || !digits.bytes().all(|b| b.is_ascii_digit()) {
        return Err(CoreError::InvalidValue {
            field: "--event",
            detail: format!("expected eventN with numeric suffix, got '{raw}'"),
        });
    }
    Ok(name.to_owned())
}

/// Returns `true` when bit `bit` is set in a Linux `evdev` capability bitfield.
#[must_use]
pub fn evdev_bit_is_set(bits: &[u8], bit: u16) -> bool {
    let idx = usize::from(bit / 8);
    let shift = bit % 8;
    bits.get(idx).is_some_and(|b| (b & (1_u8 << shift)) != 0)
}

/// Returns `true` when the node advertises `EV_ABS` with both `ABS_X` and `ABS_Y`.
#[must_use]
pub fn has_gamepad_abs_axes(ev_bits: &[u8], abs_bits: &[u8]) -> bool {
    evdev_bit_is_set(ev_bits, EV_ABS)
        && evdev_bit_is_set(abs_bits, ABS_X)
        && evdev_bit_is_set(abs_bits, ABS_Y)
}

/// Parses a single `struct input_event` byte slice into `(timestamp_us, type_, code, value)`.
#[must_use]
pub fn parse_input_event_bytes(chunk: &[u8]) -> Option<(u64, u16, u16, i32)> {
    if chunk.len() < INPUT_EVENT_SIZE {
        return None;
    }
    let (sec_raw, usec_raw) = parse_event_time(chunk)?;
    if sec_raw < 0 || !(0..1_000_000).contains(&usec_raw) {
        return None;
    }
    let sec = u64::try_from(sec_raw).ok()?;
    let usec = u64::try_from(usec_raw).ok()?;
    let ts_us = sec.checked_mul(1_000_000)?.checked_add(usec)?;

    let type_bytes: [u8; 2] = chunk
        .get(INPUT_EVENT_TYPE_OFFSET..INPUT_EVENT_TYPE_OFFSET + 2)?
        .try_into()
        .ok()?;
    let code_bytes: [u8; 2] = chunk
        .get(INPUT_EVENT_CODE_OFFSET..INPUT_EVENT_CODE_OFFSET + 2)?
        .try_into()
        .ok()?;
    let val_bytes: [u8; 4] = chunk
        .get(INPUT_EVENT_VALUE_OFFSET..INPUT_EVENT_VALUE_OFFSET + 4)?
        .try_into()
        .ok()?;

    Some((
        ts_us,
        u16::from_ne_bytes(type_bytes),
        u16::from_ne_bytes(code_bytes),
        i32::from_ne_bytes(val_bytes),
    ))
}

fn parse_event_time(chunk: &[u8]) -> Option<(i64, i64)> {
    let sec = read_signed_ne(
        chunk.get(TIMEVAL_SEC_BYTE_OFFSET..TIMEVAL_SEC_BYTE_OFFSET + TIMEVAL_SEC_SIZE)?,
    )?;
    let usec = read_signed_ne(
        chunk.get(TIMEVAL_USEC_BYTE_OFFSET..TIMEVAL_USEC_BYTE_OFFSET + TIMEVAL_USEC_SIZE)?,
    )?;
    Some((sec, usec))
}

fn read_signed_ne(bytes: &[u8]) -> Option<i64> {
    match bytes.len() {
        4 => {
            let arr: [u8; 4] = bytes.try_into().ok()?;
            Some(i64::from(i32::from_ne_bytes(arr)))
        }
        8 => {
            let arr: [u8; 8] = bytes.try_into().ok()?;
            Some(i64::from_ne_bytes(arr))
        }
        _ => None,
    }
}

/// Computes theoretical max USB Interrupt-IN polling frequency (Hz) from `speed` and `bInterval`.
///
/// Follows USB 2.0 §9.6.6:
/// - Low-speed (`1.5`) / Full-speed (`12`): period = `bInterval` ms (`1..=255`).
/// - High-speed (`480`) / SuperSpeed (`5000`, `10000`, `20000`): period = `125 µs * 2^(bInterval - 1)`.
#[must_use]
pub fn calc_usb_interrupt_max_hz(speed: &str, b_interval: u8) -> Option<f64> {
    if b_interval == 0 {
        return None;
    }
    match speed.trim() {
        "1.5" | "12" => Some(1000.0 / f64::from(b_interval)),
        "480" | "5000" | "10000" | "20000" => {
            if b_interval > 16 {
                return None;
            }
            let shift = u32::from(b_interval - 1);
            let denom = 1_u32.checked_shl(shift)?;
            Some(8000.0 / f64::from(denom))
        }
        _ => None,
    }
}

/// Parses a Linux `sysfs` `ep_*/bInterval` value (hexadecimal byte, e.g. `"01"`, `"0c"`).
#[must_use]
pub fn parse_ep_b_interval(raw: &str) -> Option<u8> {
    let trimmed = raw.trim();
    if trimmed.is_empty() {
        return None;
    }
    let val = u8::from_str_radix(trimmed, 16).ok()?;
    (val > 0).then_some(val)
}

/// Finds the highest-rate world-readable Interrupt-IN endpoint on a USB interface directory.
#[must_use]
pub fn read_interrupt_in_endpoint_at(iface_dir: &Path, speed: &str) -> Option<UsbEndpointInfo> {
    let iface_name = iface_dir.file_name()?.to_str()?.to_owned();
    let mut ep_entries: Vec<(String, std::path::PathBuf)> = fs::read_dir(iface_dir)
        .ok()?
        .flatten()
        .filter_map(|e| {
            let name = e.file_name().to_str()?.to_owned();
            name.starts_with("ep_").then(|| (name, e.path()))
        })
        .collect();
    ep_entries.sort_by(|a, b| a.0.cmp(&b.0));
    let mut best: Option<UsbEndpointInfo> = None;

    for (ep_name, ep_dir) in ep_entries {
        let Some(ep_type) = read_trimmed_file(&ep_dir.join("type")) else {
            continue;
        };
        let Some(ep_dir_str) = read_trimmed_file(&ep_dir.join("direction")) else {
            continue;
        };
        if !ep_type.eq_ignore_ascii_case("interrupt") || !ep_dir_str.eq_ignore_ascii_case("in") {
            continue;
        }
        let Some(b_interval_hex) = read_trimmed_file(&ep_dir.join("bInterval")) else {
            continue;
        };
        let Some(b_interval) = parse_ep_b_interval(&b_interval_hex) else {
            continue;
        };
        let Some(max_hz) = calc_usb_interrupt_max_hz(speed, b_interval) else {
            continue;
        };
        let replace = best.as_ref().is_none_or(|cur| max_hz > cur.max_hz);
        if replace {
            best = Some(UsbEndpointInfo {
                interface_name: iface_name.clone(),
                endpoint_name: ep_name,
                speed_mbps: speed.trim().to_owned(),
                b_interval_hex,
                b_interval,
                max_hz,
            });
        }
    }
    best
}

/// Walks up from `<input_sysfs>/<eventN>/device` to its USB interface and device directories
/// to read the world-readable Interrupt-IN `bInterval` and link `speed`.
#[must_use]
pub fn probe_event_usb_endpoint_at(
    input_sysfs: &Path,
    event_name: &str,
) -> Option<UsbEndpointInfo> {
    let safe_event = parse_event_selector(event_name).ok()?;
    let dev_link = fs::canonicalize(input_sysfs.join(safe_event).join("device")).ok()?;
    let mut iface_dir: Option<&Path> = None;
    let mut speed: Option<String> = None;

    for ancestor in dev_link.ancestors().take(7) {
        if iface_dir.is_none() {
            if ancestor.join("bInterfaceNumber").is_file() {
                iface_dir = Some(ancestor);
            }
            continue;
        }
        if ancestor.join("idVendor").is_file()
            && let Some(sp) = read_trimmed_file(&ancestor.join("speed"))
        {
            speed = Some(sp);
            break;
        }
    }

    read_interrupt_in_endpoint_at(iface_dir?, speed.as_deref()?)
}

/// Probes the live host's world-readable `sysfs` endpoint metadata for `event_name`.
#[must_use]
pub fn probe_event_usb_endpoint(event_name: &str) -> Option<UsbEndpointInfo> {
    probe_event_usb_endpoint_at(Path::new(SYS_CLASS_INPUT), event_name)
}

/// Pure interval summary statistics computed over active `SYN_REPORT` intervals (in µs).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct IntervalStats {
    pub report_rate_hz: f64,
    pub jitter_us: f64,
    pub p50_us: u64,
    pub p99_us: u64,
    pub min_us: u64,
    pub mean_us: f64,
    pub max_us: u64,
}

fn percentile_nearest_rank(sorted: &[u64], pct: usize) -> Option<u64> {
    if sorted.is_empty() {
        return None;
    }
    let idx = (sorted.len().saturating_mul(pct))
        .div_ceil(100)
        .saturating_sub(1);
    sorted.get(idx).copied()
}

/// Summarizes active `dt` intervals (µs) in place using exact nearest-rank P50/P99
/// and population stddev jitter.
#[must_use]
pub fn summarize_intervals_in_place(buf: &mut [u64]) -> Option<IntervalStats> {
    if buf.is_empty() {
        return None;
    }
    buf.sort_unstable();
    let n = buf.len();
    let min_us = *buf.first()?;
    let max_us = *buf.last()?;
    let p50_us = percentile_nearest_rank(buf, 50)?;
    let p99_us = percentile_nearest_rank(buf, 99)?;

    let sum: f64 = buf.iter().map(|&v| v as f64).sum();
    let mean_us = sum / (n as f64);
    let report_rate_hz = if mean_us > 0.0 {
        1_000_000.0 / mean_us
    } else {
        return None;
    };
    let variance: f64 = buf
        .iter()
        .map(|&v| {
            let d = (v as f64) - mean_us;
            d * d
        })
        .sum::<f64>()
        / (n as f64);
    let jitter_us = variance.sqrt();

    Some(IntervalStats {
        report_rate_hz,
        jitter_us,
        p50_us,
        p99_us,
        min_us,
        mean_us,
        max_us,
    })
}

/// Summarizes active `dt` intervals (µs) using exact nearest-rank P50/P99 and population stddev jitter.
#[must_use]
pub fn summarize_intervals(intervals_us: &[u64]) -> Option<IntervalStats> {
    if intervals_us.is_empty() {
        return None;
    }
    let mut sorted = intervals_us.to_vec();
    summarize_intervals_in_place(&mut sorted)
}

/// State machine tracking `EV_SYN`/`SYN_REPORT` intervals with `SYN_DROPPED` and idle-gap guards.
#[derive(Debug, Clone)]
pub struct BatchTracker {
    last_syn_us: Option<u64>,
    discard_next_batch: bool,
    active_intervals_us: Vec<u64>,
    max_retained: usize,
    active_samples: u64,
    idle_gaps: u64,
    dropped_batches: u64,
    discarded_non_monotonic: u64,
    intervals_capped: bool,
    syn_reports: u64,
    total_events: u64,
}

impl Default for BatchTracker {
    fn default() -> Self {
        Self::new()
    }
}

impl BatchTracker {
    #[must_use]
    pub fn new() -> Self {
        Self::with_capacity_limit(MAX_RETAINED_INTERVALS)
    }

    #[must_use]
    pub fn with_capacity_limit(max_retained: usize) -> Self {
        Self {
            last_syn_us: None,
            discard_next_batch: false,
            active_intervals_us: Vec::with_capacity(max_retained.min(4096)),
            max_retained,
            active_samples: 0,
            idle_gaps: 0,
            dropped_batches: 0,
            discarded_non_monotonic: 0,
            intervals_capped: false,
            syn_reports: 0,
            total_events: 0,
        }
    }

    /// Feeds one decoded event `(timestamp_us, type_, code)` into the tracker.
    pub fn record_event(&mut self, ts_us: u64, type_: u16, code: u16) {
        self.total_events = self.total_events.saturating_add(1);
        if type_ != EV_SYN {
            return;
        }
        if code == SYN_DROPPED {
            self.dropped_batches = self.dropped_batches.saturating_add(1);
            self.discard_next_batch = true;
            self.last_syn_us = None;
            return;
        }
        if code != SYN_REPORT {
            return;
        }
        self.syn_reports = self.syn_reports.saturating_add(1);
        if self.discard_next_batch {
            // Skip both the dropped interval and the kernel resync batch.
            self.discard_next_batch = false;
            self.last_syn_us = None;
            return;
        }
        let Some(prev) = self.last_syn_us else {
            self.last_syn_us = Some(ts_us);
            return;
        };
        let Some(dt_us) = ts_us.checked_sub(prev) else {
            self.discarded_non_monotonic = self.discarded_non_monotonic.saturating_add(1);
            // Reset baseline so the next valid SYN_REPORT cannot fabricate an interval from a bogus timestamp.
            self.last_syn_us = None;
            return;
        };
        self.last_syn_us = Some(ts_us);
        if dt_us > IDLE_GAP_THRESHOLD_US {
            self.idle_gaps = self.idle_gaps.saturating_add(1);
            return;
        }
        self.active_samples = self.active_samples.saturating_add(1);
        if self.active_intervals_us.len() < self.max_retained {
            self.active_intervals_us.push(dt_us);
        } else {
            self.intervals_capped = true;
        }
    }

    /// Finalizes collected intervals into `LatencyMetrics`.
    #[must_use]
    pub fn finalize(&self) -> LatencyMetrics {
        let stats = summarize_intervals(&self.active_intervals_us);
        LatencyMetrics {
            evdev_report_rate_hz: stats.map(|s| s.report_rate_hz),
            evdev_interval_jitter_us: stats.map(|s| s.jitter_us),
            evdev_p50_interval_us: stats.map(|s| s.p50_us),
            evdev_p99_interval_us: stats.map(|s| s.p99_us),
            evdev_min_interval_us: stats.map(|s| s.min_us),
            evdev_mean_interval_us: stats.map(|s| s.mean_us),
            evdev_max_interval_us: stats.map(|s| s.max_us),
            active_samples: self.active_samples,
            idle_gaps: self.idle_gaps,
            dropped_batches: self.dropped_batches,
            discarded_non_monotonic: self.discarded_non_monotonic,
            intervals_capped: self.intervals_capped,
            syn_reports: self.syn_reports,
            total_events: self.total_events,
        }
    }
}

/// Safe, narrow remediation hint when `/dev/input/eventN` cannot be opened unprivileged.
/// Intentionally never suggests broad `KERNEL=="event*"` udev rules or mode `0666`.
#[must_use]
pub fn format_permission_denied_hint(event_name: &str) -> String {
    format!(
        "Permission denied opening /dev/input/{event_name}. Check `ls -l /dev/input/{event_name}` and `udevadm info /dev/input/{event_name} | grep -E 'ID_INPUT_JOYSTICK|seat|uaccess'`. Avoid broad udev rules matching all event nodes or mode 0666."
    )
}

/// Prioritizes candidate USB devices for automatic `evdev` selection:
/// native `3537:*` first, then `MatchedFleet`, and finally `CompatDeclaredPersonality`.
#[must_use]
pub fn select_candidate_devices(devices: &[UsbTopologyDevice]) -> Vec<&UsbTopologyDevice> {
    let native: Vec<_> = devices
        .iter()
        .filter(|d| {
            d.confidence == IdentityConfidence::ConfirmedNative && !d.input_events.is_empty()
        })
        .collect();
    if !native.is_empty() {
        return native;
    }
    let matched: Vec<_> = devices
        .iter()
        .filter(|d| d.confidence == IdentityConfidence::MatchedFleet && !d.input_events.is_empty())
        .collect();
    if !matched.is_empty() {
        return matched;
    }
    devices
        .iter()
        .filter(|d| !d.input_events.is_empty())
        .collect()
}

pub(crate) fn open_evdev_readonly(event_name: &str) -> io::Result<File> {
    let safe_name = parse_event_selector(event_name)
        .map_err(|err| io::Error::new(io::ErrorKind::InvalidInput, err.to_string()))?;
    let path = Path::new("/dev/input").join(safe_name);
    OpenOptions::new()
        .read(true)
        .custom_flags(libc::O_NONBLOCK | libc::O_CLOEXEC | libc::O_NOFOLLOW)
        .open(path)
}

pub(crate) fn probe_evdev_abs_bits(fd: &File) -> io::Result<Option<[u8; ABS_BIT_BYTES]>> {
    let mut ev_bits = [0_u8; EV_BIT_BYTES];
    // SAFETY: `fd` is an open evdev descriptor; `ev_bits` is a valid writable 4-byte buffer
    // matching `EVIOCGBIT(0, EV_BIT_BYTES)`.
    check_posix_rc(unsafe {
        libc::ioctl(
            fd.as_raw_fd(),
            eviocgbit(0, ev_bits.len()),
            ev_bits.as_mut_ptr(),
        )
    })?;
    if !evdev_bit_is_set(&ev_bits, EV_ABS) {
        return Ok(None);
    }
    let mut abs_bits = [0_u8; ABS_BIT_BYTES];
    // SAFETY: `fd` is an open evdev descriptor; `abs_bits` is a valid writable 8-byte buffer
    // matching `EVIOCGBIT(EV_ABS, ABS_BIT_BYTES)`.
    check_posix_rc(unsafe {
        libc::ioctl(
            fd.as_raw_fd(),
            eviocgbit(EV_ABS as u8, abs_bits.len()),
            abs_bits.as_mut_ptr(),
        )
    })?;
    Ok(Some(abs_bits))
}

fn probe_evdev_abs_axes(fd: &File) -> io::Result<bool> {
    Ok(probe_evdev_abs_bits(fd)?.is_some_and(|abs_bits| {
        evdev_bit_is_set(&abs_bits, ABS_X) && evdev_bit_is_set(&abs_bits, ABS_Y)
    }))
}

fn sanitize_evdev_name(raw: &[u8]) -> Option<String> {
    let nul_pos = raw.iter().position(|&b| b == 0).unwrap_or(raw.len());
    let cleaned: String = String::from_utf8_lossy(raw.get(..nul_pos)?)
        .chars()
        .filter(|c| !c.is_control())
        .collect();
    let trimmed = cleaned.trim();
    (!trimmed.is_empty()).then(|| trimmed.to_owned())
}

pub(crate) fn read_evdev_name(fd: &File) -> Option<String> {
    let mut buf = [0_u8; EV_NAME_BUF_LEN];
    // SAFETY: `fd` is an open evdev descriptor; `buf` is a valid writable 128-byte buffer
    // matching `EVIOCGNAME(EV_NAME_BUF_LEN)`.
    let rc = unsafe { libc::ioctl(fd.as_raw_fd(), eviocgname(buf.len()), buf.as_mut_ptr()) };
    if rc < 0 {
        return None;
    }
    let len = usize::try_from(rc).ok()?.min(buf.len());
    sanitize_evdev_name(buf.get(..len)?)
}

pub(crate) fn set_evdev_monotonic_clock(fd: &File) -> io::Result<()> {
    let clock_id: libc::c_int = libc::CLOCK_MONOTONIC;
    // SAFETY: `fd` is an open evdev descriptor and `&clock_id` points to a valid `c_int`.
    check_posix_rc(unsafe { libc::ioctl(fd.as_raw_fd(), EVIOCSCLOCKID, &clock_id) })?;
    Ok(())
}

struct SelectedEvdev {
    event_name: String,
    file: File,
    device_name: Option<String>,
    vid: Option<u16>,
    pid: Option<u16>,
    port_path: Option<String>,
    confidence: Option<IdentityConfidence>,
}

pub(crate) fn find_matching_device_meta<'a>(
    devices: &'a [UsbTopologyDevice],
    event_name: &str,
) -> Option<&'a UsbTopologyDevice> {
    devices
        .iter()
        .find(|d| d.input_events.iter().any(|ev| ev == event_name))
}

fn resolve_explicit_event_meta<'a>(
    raw: &str,
    topology: &'a [UsbTopologyDevice],
) -> Result<(String, Option<&'a UsbTopologyDevice>), CoreError> {
    let safe_event = parse_event_selector(raw)?;
    let meta = find_matching_device_meta(topology, &safe_event);
    Ok((safe_event, meta))
}

fn select_evdev_node(
    opts: &LatencyOptions,
    topology: &[UsbTopologyDevice],
    duration_secs: u64,
) -> Result<SelectedEvdev, Box<LatencyReport>> {
    if let Some(explicit) = &opts.event {
        let (safe_event, meta) = match resolve_explicit_event_meta(explicit, topology) {
            Ok(res) => res,
            Err(err) => {
                let mut r = LatencyReport::base(LatencyStatus::NoDevice, duration_secs);
                r.notes.push(err.to_string());
                return Err(Box::new(r));
            }
        };
        let file = match open_evdev_readonly(&safe_event) {
            Ok(f) => f,
            Err(err) if err.kind() == io::ErrorKind::PermissionDenied => {
                let mut r = LatencyReport::base(LatencyStatus::PermissionDenied, duration_secs);
                r.selected_event = Some(safe_event.clone());
                r.notes.push(format_permission_denied_hint(&safe_event));
                return Err(Box::new(r));
            }
            Err(err) => {
                let status = if err.kind() == io::ErrorKind::NotFound {
                    LatencyStatus::NoDevice
                } else {
                    LatencyStatus::IoError
                };
                let mut r = LatencyReport::base(status, duration_secs);
                r.selected_event = Some(safe_event.clone());
                r.notes
                    .push(format!("failed to open /dev/input/{safe_event}: {err}"));
                return Err(Box::new(r));
            }
        };
        let has_axes = match probe_evdev_abs_axes(&file) {
            Ok(ok) => ok,
            Err(err) => {
                let mut r = LatencyReport::base(LatencyStatus::IoError, duration_secs);
                r.selected_event = Some(safe_event.clone());
                r.notes.push(format!(
                    "EVIOCGBIT failed on /dev/input/{safe_event}: {err}"
                ));
                return Err(Box::new(r));
            }
        };
        if !has_axes {
            let mut r = LatencyReport::base(LatencyStatus::NoGamepadEventNode, duration_secs);
            r.selected_event = Some(safe_event.clone());
            r.notes.push(format!(
                "/dev/input/{safe_event} does not expose EV_ABS with ABS_X + ABS_Y."
            ));
            return Err(Box::new(r));
        }
        let device_name = read_evdev_name(&file);
        return Ok(SelectedEvdev {
            event_name: safe_event,
            file,
            device_name,
            vid: meta.map(|m| m.vid),
            pid: meta.map(|m| m.pid),
            port_path: meta.map(|m| m.port_path.clone()),
            confidence: meta.map(|m| m.confidence),
        });
    }

    let candidates = select_candidate_devices(topology);
    if candidates.is_empty() {
        let mut r = LatencyReport::base(LatencyStatus::NoDevice, duration_secs);
        r.notes
            .push("No matching GameSir Super Nova USB input event node found in sysfs.".to_owned());
        return Err(Box::new(r));
    }

    let mut denied_event: Option<String> = None;
    let mut saw_opened_node = false;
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
            saw_opened_node = true;
            if probe_evdev_abs_axes(&file).unwrap_or(false) {
                let device_name = read_evdev_name(&file);
                return Ok(SelectedEvdev {
                    event_name: ev.clone(),
                    file,
                    device_name,
                    vid: Some(dev.vid),
                    pid: Some(dev.pid),
                    port_path: Some(dev.port_path.clone()),
                    confidence: Some(dev.confidence),
                });
            }
        }
    }

    if let Some(ev) = denied_event {
        let mut r = LatencyReport::base(LatencyStatus::PermissionDenied, duration_secs);
        r.selected_event = Some(ev.clone());
        r.notes.push(format_permission_denied_hint(&ev));
        return Err(Box::new(r));
    }

    let status = if saw_opened_node {
        LatencyStatus::NoGamepadEventNode
    } else {
        LatencyStatus::NoDevice
    };
    let mut r = LatencyReport::base(status, duration_secs);
    r.notes
        .push("No accessible candidate event node exposed EV_ABS with ABS_X + ABS_Y.".to_owned());
    Err(Box::new(r))
}

fn read_evdev_loop(file: &mut File, duration: Duration) -> (BatchTracker, Option<String>) {
    let mut tracker = BatchTracker::new();
    let deadline = Instant::now() + duration;
    let mut raw_buf = [0_u8; READ_BATCH_EVENTS * INPUT_EVENT_SIZE];
    let mut io_err: Option<String> = None;

    loop {
        let now = Instant::now();
        if now >= deadline {
            break;
        }
        let rem = deadline.saturating_duration_since(now);
        let mut pfd = libc::pollfd {
            fd: file.as_raw_fd(),
            events: libc::POLLIN,
            revents: 0,
        };
        // SAFETY: `pfd` points to a single initialized `libc::pollfd` valid for this call.
        let rc = unsafe { libc::poll(&mut pfd, 1, poll_timeout_ms(rem)) };
        if rc < 0 {
            let err = io::Error::last_os_error();
            if err.kind() == io::ErrorKind::Interrupted {
                continue;
            }
            io_err = Some(format!("poll failed: {err}"));
            break;
        }
        if rc == 0 {
            break;
        }
        if (pfd.revents & (libc::POLLERR | libc::POLLHUP | libc::POLLNVAL)) != 0 {
            io_err = Some("input device disconnected or returned poll error".to_owned());
            break;
        }
        if (pfd.revents & libc::POLLIN) == 0 {
            continue;
        }
        loop {
            match file.read(&mut raw_buf) {
                Ok(0) => {
                    io_err = Some("input device reached EOF".to_owned());
                    return (tracker, io_err);
                }
                Ok(n) => {
                    let complete = n - (n % INPUT_EVENT_SIZE);
                    for chunk in raw_buf[..complete].chunks_exact(INPUT_EVENT_SIZE) {
                        if let Some((ts_us, type_, code, _value)) = parse_input_event_bytes(chunk) {
                            tracker.record_event(ts_us, type_, code);
                        }
                    }
                    if Instant::now() >= deadline {
                        return (tracker, io_err);
                    }
                }
                Err(err) if err.kind() == io::ErrorKind::WouldBlock => break,
                Err(err) if err.kind() == io::ErrorKind::Interrupted => continue,
                Err(err) => {
                    io_err = Some(format!("read failed: {err}"));
                    return (tracker, io_err);
                }
            }
        }
    }

    (tracker, io_err)
}

pub(crate) fn drain_pending_evdev(file: &mut File) -> io::Result<()> {
    drain_pending_evdev_from(file)
}

fn drain_pending_evdev_from(reader: &mut impl Read) -> io::Result<()> {
    let mut raw_buf = [0_u8; EVDEV_READ_BUF_BYTES];
    let mut reads = 0usize;
    let mut eintr_retries = 0usize;
    while reads < MAX_PRE_DRAIN_READS {
        match reader.read(&mut raw_buf) {
            Ok(0) => {
                return Err(io::Error::new(
                    io::ErrorKind::UnexpectedEof,
                    "input device reached EOF during evdev queue drain",
                ));
            }
            Ok(_) => {
                reads = reads.saturating_add(1);
            }
            Err(err) if err.kind() == io::ErrorKind::WouldBlock => return Ok(()),
            Err(err) if err.kind() == io::ErrorKind::Interrupted => {
                eintr_retries = eintr_retries.saturating_add(1);
                if eintr_retries >= MAX_PRE_DRAIN_READS {
                    return Err(io::Error::new(
                        io::ErrorKind::Interrupted,
                        "too many EINTR interruptions while draining evdev queue",
                    ));
                }
            }
            Err(err) => return Err(err),
        }
    }
    Err(io::Error::other(
        "evdev queue did not drain to WouldBlock within pre-drain limit",
    ))
}

/// Runs a read-only `evdev` latency measurement on the live system.
/// Never opens `/dev/hidraw*` and never invokes `EVIOCGRAB`.
#[must_use]
pub fn collect_evdev_latency(opts: &LatencyOptions, fleet: &FleetRegistry) -> LatencyReport {
    let duration = opts.duration.clamp(
        Duration::from_secs(MIN_LATENCY_DURATION_SECS),
        Duration::from_secs(MAX_LATENCY_DURATION_SECS),
    );
    let duration_secs = duration.as_secs();
    let topology = scan_sysfs_at(
        Path::new(SYS_USB_DEVICES),
        Some(Path::new(SYS_HIDRAW)),
        Some(fleet),
        true,
    );
    let mut selected = match select_evdev_node(opts, &topology, duration_secs) {
        Ok(s) => s,
        Err(report) => return *report,
    };

    let endpoint = probe_event_usb_endpoint(&selected.event_name);
    let mut report = LatencyReport::base(LatencyStatus::Ok, duration_secs);
    report.selected_event = Some(selected.event_name.clone());
    report.device_name = selected.device_name;
    report.vid = selected.vid;
    report.pid = selected.pid;
    report.port_path = selected.port_path;
    report.confidence = selected.confidence;
    report.usb_endpoint_max_hz = endpoint.as_ref().map(|e| e.max_hz);
    report.usb_endpoint = endpoint;

    if let Err(err) = set_evdev_monotonic_clock(&selected.file) {
        report.status = LatencyStatus::ClockError;
        report.notes.push(format!(
            "EVIOCSCLOCKID(CLOCK_MONOTONIC) failed on /dev/input/{}: {err}",
            selected.event_name
        ));
        return report;
    }
    report.clock_source = Some("CLOCK_MONOTONIC".to_owned());

    if let Err(err) = drain_pending_evdev(&mut selected.file) {
        report.status = LatencyStatus::IoError;
        report
            .notes
            .push(format!("pre-measurement drain failed: {err}"));
        return report;
    }

    let (tracker, io_err) = read_evdev_loop(&mut selected.file, duration);
    report.metrics = tracker.finalize();

    if let Some(err) = io_err {
        report.status = LatencyStatus::IoError;
        report.notes.push(err);
    } else if report.metrics.active_samples == 0 || report.metrics.evdev_report_rate_hz.is_none() {
        report.status = LatencyStatus::NoSamples;
        report.notes.push(
            "No active SYN_REPORT intervals (<= 50 ms) captured; move a stick continuously during the measurement."
                .to_owned(),
        );
    }
    report.notes.push(
        "usb_polling_rate_hz is intentionally unavailable without usbmon; evdev reports change events only. If supernova-gui is streaming live 0x0A/0x03 telemetry, pause live tabs during measurement."
            .to_owned(),
    );
    report
}

#[cfg(test)]
#[expect(clippy::unwrap_used, reason = "unit test module")]
mod tests {
    use super::*;
    use crate::usb_env::ForeignPersonality;
    use std::path::PathBuf;
    use std::sync::atomic::{AtomicU64, Ordering};

    static TEST_SEQ: AtomicU64 = AtomicU64::new(0);

    fn temp_dir(tag: &str) -> PathBuf {
        let id = TEST_SEQ.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "supernova-latency-{tag}-{}-{id}",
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

    fn encode_input_event(sec: i64, usec: i64, type_: u16, code: u16, value: i32) -> Vec<u8> {
        let mut buf = vec![0_u8; INPUT_EVENT_SIZE];
        if TIMEVAL_SEC_SIZE == 8 {
            buf[TIMEVAL_SEC_BYTE_OFFSET..TIMEVAL_SEC_BYTE_OFFSET + 8]
                .copy_from_slice(&sec.to_ne_bytes());
        } else {
            buf[TIMEVAL_SEC_BYTE_OFFSET..TIMEVAL_SEC_BYTE_OFFSET + 4]
                .copy_from_slice(&(sec as i32).to_ne_bytes());
        }
        if TIMEVAL_USEC_SIZE == 8 {
            buf[TIMEVAL_USEC_BYTE_OFFSET..TIMEVAL_USEC_BYTE_OFFSET + 8]
                .copy_from_slice(&usec.to_ne_bytes());
        } else {
            buf[TIMEVAL_USEC_BYTE_OFFSET..TIMEVAL_USEC_BYTE_OFFSET + 4]
                .copy_from_slice(&(usec as i32).to_ne_bytes());
        }
        buf[INPUT_EVENT_TYPE_OFFSET..INPUT_EVENT_TYPE_OFFSET + 2]
            .copy_from_slice(&type_.to_ne_bytes());
        buf[INPUT_EVENT_CODE_OFFSET..INPUT_EVENT_CODE_OFFSET + 2]
            .copy_from_slice(&code.to_ne_bytes());
        buf[INPUT_EVENT_VALUE_OFFSET..INPUT_EVENT_VALUE_OFFSET + 4]
            .copy_from_slice(&value.to_ne_bytes());
        buf
    }

    fn make_topo(
        port: &str,
        confidence: IdentityConfidence,
        events: Vec<&str>,
    ) -> UsbTopologyDevice {
        UsbTopologyDevice {
            port_path: port.to_owned(),
            vid: 0x3537,
            pid: 0x100e,
            busnum: Some(1),
            devnum: Some(2),
            devpath: Some("1".to_owned()),
            speed: Some("12".to_owned()),
            bcd_device: Some("0110".to_owned()),
            b_num_interfaces: Some(2),
            power_control: Some("on".to_owned()),
            has_ffa0_config: true,
            hidraw_nodes: vec![],
            input_events: events.into_iter().map(str::to_owned).collect(),
            confidence,
            personality: (confidence != IdentityConfidence::ConfirmedNative)
                .then_some(ForeignPersonality::Ds4Compat),
            matched_alias: None,
            hid_uniq: None,
            usb_serial: None,
        }
    }

    #[test]
    fn parse_event_selector_accepts_valid_and_rejects_traversal() {
        assert_eq!(parse_event_selector("event0").unwrap(), "event0");
        assert_eq!(parse_event_selector("event12").unwrap(), "event12");
        assert_eq!(parse_event_selector("/dev/input/event7").unwrap(), "event7");
        assert_eq!(parse_event_selector("  event3  ").unwrap(), "event3");

        for bad in [
            "",
            "event",
            "eventX",
            "hidraw0",
            "../event0",
            "/tmp/event0",
            "/dev/input/event1a",
            "/dev/input/../event1",
        ] {
            assert!(parse_event_selector(bad).is_err(), "must reject {bad}");
        }
    }

    #[test]
    fn evdev_bitfields_detect_gamepad_abs_axes() {
        let mut ev = [0_u8; EV_BIT_BYTES];
        ev[0] = 1 << EV_ABS;
        let mut abs = [0_u8; ABS_BIT_BYTES];
        abs[0] = (1 << ABS_X) | (1 << ABS_Y);
        assert!(has_gamepad_abs_axes(&ev, &abs));

        let mut only_x = [0_u8; ABS_BIT_BYTES];
        only_x[0] = 1 << ABS_X;
        assert!(!has_gamepad_abs_axes(&ev, &only_x));

        let mut only_y = [0_u8; ABS_BIT_BYTES];
        only_y[0] = 1 << ABS_Y;
        assert!(!has_gamepad_abs_axes(&ev, &only_y));

        let no_ev_abs = [0_u8; EV_BIT_BYTES];
        assert!(!has_gamepad_abs_axes(&no_ev_abs, &abs));
        assert!(!evdev_bit_is_set(&[], 0));
    }

    #[test]
    fn parse_input_event_bytes_decodes_valid_and_rejects_invalid_times() {
        let raw = encode_input_event(12, 345_678, EV_ABS, ABS_X, -42);
        let decoded = parse_input_event_bytes(&raw).unwrap();
        assert_eq!(decoded, (12_345_678, EV_ABS, ABS_X, -42));

        // Longer slice still parses the leading event cleanly; shorter slice fails.
        let mut longer = raw.clone();
        longer.push(0xaa);
        assert_eq!(parse_input_event_bytes(&longer).unwrap(), decoded);
        assert!(parse_input_event_bytes(&raw[..INPUT_EVENT_SIZE - 1]).is_none());

        // Zero seconds is valid; negative seconds must be rejected.
        let zero_sec = encode_input_event(0, 500, EV_SYN, SYN_REPORT, 0);
        assert_eq!(parse_input_event_bytes(&zero_sec).unwrap().0, 500);
        let neg_sec = encode_input_event(-1, 10, EV_SYN, SYN_REPORT, 0);
        assert!(parse_input_event_bytes(&neg_sec).is_none());
        let neg_sec_two = encode_input_event(-2, 10, EV_SYN, SYN_REPORT, 0);
        assert!(parse_input_event_bytes(&neg_sec_two).is_none());
        let neg_usec = encode_input_event(1, -1, EV_SYN, SYN_REPORT, 0);
        assert!(parse_input_event_bytes(&neg_usec).is_none());
        let big_usec = encode_input_event(1, 1_000_000, EV_SYN, SYN_REPORT, 0);
        assert!(parse_input_event_bytes(&big_usec).is_none());
        let edge_usec = encode_input_event(1, 999_999, EV_SYN, SYN_REPORT, 0);
        assert_eq!(parse_input_event_bytes(&edge_usec).unwrap().0, 1_999_999);

        // read_signed_ne supports 4-byte and 8-byte signed values and rejects other widths.
        assert_eq!(read_signed_ne(&(-7_i32).to_ne_bytes()), Some(-7));
        assert_eq!(read_signed_ne(&(-9_i64).to_ne_bytes()), Some(-9));
        assert_eq!(read_signed_ne(&[1, 2, 3]), None);
    }

    #[test]
    fn batch_tracker_handles_syn_dropped_idle_gaps_non_monotonic_and_cap() {
        let mut tracker = BatchTracker::with_capacity_limit(5);
        // Non-SYN event should only bump total_events.
        tracker.record_event(1_000, EV_ABS, ABS_X);
        // Baseline SYN_REPORT.
        tracker.record_event(1_000, EV_SYN, SYN_REPORT);
        // Normal 1000 us and 2000 us active intervals.
        tracker.record_event(2_000, EV_SYN, SYN_REPORT);
        tracker.record_event(4_000, EV_SYN, SYN_REPORT);
        // Exact boundary 50_000 us is active (not idle).
        tracker.record_event(54_000, EV_SYN, SYN_REPORT);
        // 50_001 us is an idle gap.
        tracker.record_event(104_001, EV_SYN, SYN_REPORT);
        // SYN_DROPPED discards both the gap across drop and the resync SYN_REPORT.
        tracker.record_event(105_000, EV_SYN, SYN_DROPPED);
        tracker.record_event(106_000, EV_SYN, SYN_REPORT);
        // Non-SYN_REPORT / non-SYN_DROPPED code (e.g. SYN_MT_REPORT = 2) ignored.
        tracker.record_event(106_500, EV_SYN, 2);
        // Fresh baseline + valid interval.
        tracker.record_event(107_000, EV_SYN, SYN_REPORT);
        tracker.record_event(110_000, EV_SYN, SYN_REPORT);
        // Non-monotonic timestamp discarded and resets baseline (111_000 becomes the new baseline,
        // NOT a fabricated 2_000 us interval from 109_000).
        tracker.record_event(109_000, EV_SYN, SYN_REPORT);
        tracker.record_event(111_000, EV_SYN, SYN_REPORT);
        // 112_000 fills cap=5 (1_000 us), 115_000 triggers intervals_capped.
        tracker.record_event(112_000, EV_SYN, SYN_REPORT);
        tracker.record_event(115_000, EV_SYN, SYN_REPORT);

        let m = tracker.finalize();
        assert_eq!(m.total_events, 15);
        assert_eq!(m.syn_reports, 12);
        assert_eq!(m.dropped_batches, 1);
        assert_eq!(m.idle_gaps, 1);
        assert_eq!(m.discarded_non_monotonic, 1);
        assert_eq!(m.active_samples, 6);
        assert!(m.intervals_capped);
        assert_eq!(m.evdev_min_interval_us, Some(1_000));
        assert_eq!(m.evdev_max_interval_us, Some(50_000));
        assert_eq!(m.evdev_p50_interval_us, Some(2_000));
        assert_eq!(m.evdev_p99_interval_us, Some(50_000));
    }

    #[test]
    fn summarize_intervals_computes_rate_jitter_and_nearest_rank_p99() {
        assert!(summarize_intervals(&[]).is_none());
        assert!(summarize_intervals(&[0, 0]).is_none());
        assert_eq!(percentile_nearest_rank(&[], 50), None);

        let one = summarize_intervals(&[1_000]).unwrap();
        assert!((one.report_rate_hz - 1_000.0).abs() < 1e-9);
        assert!((one.jitter_us - 0.0).abs() < 1e-9);
        assert_eq!(one.p50_us, 1_000);
        assert_eq!(one.p99_us, 1_000);

        let mut samples = vec![1_000_u64; 99];
        samples.push(5_000);
        let s = summarize_intervals(&samples).unwrap();
        assert_eq!(s.min_us, 1_000);
        assert_eq!(s.max_us, 5_000);
        assert_eq!(s.p50_us, 1_000);
        assert_eq!(s.p99_us, 1_000);
        assert!((s.mean_us - 1_040.0).abs() < 1e-9);
        assert!((s.report_rate_hz - (1_000_000.0 / 1_040.0)).abs() < 1e-6);
        assert!(s.jitter_us > 397.0 && s.jitter_us < 399.0);

        // Single brief hand pause (40 ms) skews mean/stddev, while P50 stays anchored at 1000 us.
        let skewed = summarize_intervals(&[1_000, 1_000, 1_000, 1_000, 40_000]).unwrap();
        assert_eq!(skewed.p50_us, 1_000);
        assert_eq!(skewed.p99_us, 40_000);
        assert!(skewed.mean_us > 8_000.0);
    }

    #[test]
    fn summarize_intervals_in_place_covers_zero_one_even_odd_and_256_samples() {
        assert!(summarize_intervals_in_place(&mut []).is_none());
        assert!(summarize_intervals_in_place(&mut [0, 0]).is_none());

        let mut one_buf = [8_000_u64];
        let one = summarize_intervals_in_place(&mut one_buf).unwrap();
        assert!((one.report_rate_hz - 125.0).abs() < 1e-9);
        assert_eq!(one.p50_us, 8_000);
        assert_eq!(one.p99_us, 8_000);
        assert!((one.jitter_us - 0.0).abs() < 1e-9);

        // Even count, unsorted input -> sorted in place, nearest-rank P50/P99 & population sigma.
        let mut even_buf = [12_000_u64, 4_000, 10_000, 6_000];
        let even = summarize_intervals_in_place(&mut even_buf).unwrap();
        assert_eq!(even_buf, [4_000, 6_000, 10_000, 12_000]);
        assert_eq!(even.min_us, 4_000);
        assert_eq!(even.max_us, 12_000);
        assert_eq!(even.p50_us, 6_000);
        assert_eq!(even.p99_us, 12_000);
        assert!((even.mean_us - 8_000.0).abs() < 1e-9);
        assert!((even.jitter_us - 10_000_000.0_f64.sqrt()).abs() < 1e-9);

        // Odd count, unsorted input.
        let mut odd_buf = [15_000_u64, 5_000, 11_000, 7_000, 9_000];
        let odd = summarize_intervals_in_place(&mut odd_buf).unwrap();
        assert_eq!(odd_buf, [5_000, 7_000, 9_000, 11_000, 15_000]);
        assert_eq!(odd.p50_us, 9_000);
        assert_eq!(odd.p99_us, 15_000);
        assert!((odd.mean_us - 9_400.0).abs() < 1e-9);

        // Full 256-sample ring buffer parity against allocating wrapper.
        let mut ring_input: Vec<u64> = (0..256).map(|i| 7_500 + ((i * 37) % 1_500)).collect();
        let expected = summarize_intervals(&ring_input).unwrap();
        let actual = summarize_intervals_in_place(&mut ring_input).unwrap();
        assert_eq!(actual, expected);
    }

    #[test]
    fn calc_usb_interrupt_max_hz_and_b_interval_cover_all_speeds() {
        assert_eq!(calc_usb_interrupt_max_hz("12", 1), Some(1000.0));
        assert_eq!(calc_usb_interrupt_max_hz("1.5", 10), Some(100.0));
        assert_eq!(calc_usb_interrupt_max_hz("12", 8), Some(125.0));
        assert_eq!(calc_usb_interrupt_max_hz("480", 1), Some(8000.0));
        assert_eq!(calc_usb_interrupt_max_hz("480", 4), Some(1000.0));
        assert_eq!(calc_usb_interrupt_max_hz("5000", 4), Some(1000.0));
        assert_eq!(calc_usb_interrupt_max_hz("10000", 1), Some(8000.0));
        assert_eq!(
            calc_usb_interrupt_max_hz("20000", 16),
            Some(8000.0 / 32768.0)
        );
        assert_eq!(calc_usb_interrupt_max_hz("480", 17), None);
        assert_eq!(calc_usb_interrupt_max_hz("12", 0), None);
        assert_eq!(calc_usb_interrupt_max_hz("unknown", 1), None);

        assert_eq!(parse_ep_b_interval("01"), Some(1));
        assert_eq!(parse_ep_b_interval("0c\n"), Some(12));
        assert_eq!(parse_ep_b_interval("00"), None);
        assert_eq!(parse_ep_b_interval(""), None);
        assert_eq!(parse_ep_b_interval("zz"), None);
    }

    #[test]
    fn probe_event_usb_endpoint_at_reads_interrupt_in_only_and_picks_fastest() {
        let root = temp_dir("ep-probe");
        let usb_dev = root.join("usb/2-3");
        write_file(&usb_dev.join("idVendor"), "3537\n");
        write_file(&usb_dev.join("speed"), "12\n");

        // Intermediate dir with `speed` but no `idVendor` must NOT be treated as the USB device.
        let fake_mid = usb_dev.join("bridge");
        write_file(&fake_mid.join("speed"), "480\n");

        let iface = fake_mid.join("2-3:1.0");
        write_file(&iface.join("bInterfaceNumber"), "00\n");

        // Interrupt-OUT must be ignored.
        write_file(&iface.join("ep_01/type"), "Interrupt\n");
        write_file(&iface.join("ep_01/direction"), "out\n");
        write_file(&iface.join("ep_01/bInterval"), "01\n");

        // Bulk-IN must be ignored.
        write_file(&iface.join("ep_82/type"), "Bulk\n");
        write_file(&iface.join("ep_82/direction"), "in\n");
        write_file(&iface.join("ep_82/bInterval"), "01\n");

        // Slower Interrupt-IN (125 Hz) sorted BEFORE tied faster Interrupt-IN (1000 Hz) endpoints.
        write_file(&iface.join("ep_80/type"), "Interrupt\n");
        write_file(&iface.join("ep_80/direction"), "in\n");
        write_file(&iface.join("ep_80/bInterval"), "08\n");

        write_file(&iface.join("ep_83/type"), "Interrupt\n");
        write_file(&iface.join("ep_83/direction"), "in\n");
        write_file(&iface.join("ep_83/bInterval"), "08\n");

        write_file(&iface.join("ep_84/type"), "Interrupt\n");
        write_file(&iface.join("ep_84/direction"), "in\n");
        write_file(&iface.join("ep_84/bInterval"), "01\n");

        write_file(&iface.join("ep_81/type"), "Interrupt\n");
        write_file(&iface.join("ep_81/direction"), "in\n");
        write_file(&iface.join("ep_81/bInterval"), "01\n");

        let input_node = iface.join("0003:3537:100E.0001/input/input9");
        fs::create_dir_all(&input_node).unwrap();

        let class_ev = root.join("class_input/event12");
        fs::create_dir_all(&class_ev).unwrap();
        std::os::unix::fs::symlink(&input_node, class_ev.join("device")).unwrap();

        assert!(probe_event_usb_endpoint_at(&root.join("class_input"), "../event12").is_none());
        let info = probe_event_usb_endpoint_at(&root.join("class_input"), "event12").unwrap();
        assert_eq!(info.interface_name, "2-3:1.0");
        assert_eq!(info.endpoint_name, "ep_81");
        assert_eq!(info.speed_mbps, "12");
        assert_eq!(info.b_interval_hex, "01");
        assert_eq!(info.b_interval, 1);
        assert_eq!(info.max_hz, 1000.0);

        // Non-matching endpoints alone (Interrupt-OUT + Bulk-IN) must yield None.
        let rejected_iface = usb_dev.join("2-3:1.1");
        write_file(&rejected_iface.join("ep_01/type"), "Interrupt\n");
        write_file(&rejected_iface.join("ep_01/direction"), "out\n");
        write_file(&rejected_iface.join("ep_01/bInterval"), "01\n");
        write_file(&rejected_iface.join("ep_82/type"), "Bulk\n");
        write_file(&rejected_iface.join("ep_82/direction"), "in\n");
        write_file(&rejected_iface.join("ep_82/bInterval"), "01\n");
        assert!(read_interrupt_in_endpoint_at(&rejected_iface, "12").is_none());

        let _ = fs::remove_dir_all(&root);
    }

    #[test]
    fn select_candidate_devices_prioritizes_native_then_matched_then_compat() {
        let compat = make_topo(
            "2-1",
            IdentityConfidence::CompatDeclaredPersonality,
            vec!["event1"],
        );
        let matched = make_topo("2-2", IdentityConfidence::MatchedFleet, vec!["event2"]);
        let native_empty = make_topo("2-3", IdentityConfidence::ConfirmedNative, vec![]);
        let native = make_topo("2-4", IdentityConfidence::ConfirmedNative, vec!["event4"]);

        let all = vec![compat.clone(), matched.clone(), native_empty, native];
        let picked = select_candidate_devices(&all);
        assert_eq!(picked.len(), 1);
        assert_eq!(picked[0].port_path, "2-4");

        let no_native = vec![compat.clone(), matched];
        let picked = select_candidate_devices(&no_native);
        assert_eq!(picked.len(), 1);
        assert_eq!(picked[0].port_path, "2-2");

        let only_compat = vec![compat];
        let picked = select_candidate_devices(&only_compat);
        assert_eq!(picked.len(), 1);
        assert_eq!(picked[0].port_path, "2-1");
    }

    #[test]
    fn permission_hint_avoids_broad_event_udev_rules() {
        let hint = format_permission_denied_hint("event12");
        assert!(hint.contains("/dev/input/event12"));
        assert!(hint.contains("ID_INPUT_JOYSTICK"));
        assert!(!hint.contains("KERNEL==\"event*\""));
        assert!(!hint.contains("MODE=\"0666\""));
    }

    #[test]
    fn resolve_explicit_event_meta_normalizes_dev_input_prefix() {
        let dev = make_topo("2-4", IdentityConfidence::ConfirmedNative, vec!["event12"]);
        let topo = vec![dev];
        let (safe, meta) = resolve_explicit_event_meta("/dev/input/event12", &topo).unwrap();
        assert_eq!(safe, "event12");
        assert_eq!(meta.map(|m| m.port_path.as_str()), Some("2-4"));
        assert!(resolve_explicit_event_meta("../event12", &topo).is_err());
    }

    #[test]
    fn sanitize_evdev_name_strips_control_chars() {
        let raw = b"GameSir\x1b[31m\r\n Pad\0ignored";
        assert_eq!(sanitize_evdev_name(raw).as_deref(), Some("GameSir[31m Pad"));
        assert!(sanitize_evdev_name(b"\x1b\r\n\0").is_none());
    }

    #[test]
    fn unix_stream_hermetic_drain_and_read_evdev_loop() {
        use std::io::Write;
        use std::os::fd::OwnedFd;
        use std::os::unix::net::UnixStream;

        let (reader_sock, mut writer_sock) = UnixStream::pair().unwrap();
        reader_sock.set_nonblocking(true).unwrap();
        let mut reader_file = File::from(OwnedFd::from(reader_sock));

        // Drains buffered bytes cleanly until WouldBlock.
        writer_sock
            .write_all(&encode_input_event(1, 0, EV_SYN, SYN_REPORT, 0))
            .unwrap();
        drain_pending_evdev(&mut reader_file).unwrap();

        // Overflowing beyond MAX_PRE_DRAIN_READS fails explicitly after exactly MAX_PRE_DRAIN_READS calls.
        struct EndlessReader {
            calls: usize,
        }
        impl Read for EndlessReader {
            fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
                self.calls += 1;
                Ok(buf.len())
            }
        }
        let mut endless = EndlessReader { calls: 0 };
        let err = drain_pending_evdev_from(&mut endless).expect_err("overflow must fail closed");
        assert_eq!(err.kind(), io::ErrorKind::Other);
        assert_eq!(endless.calls, MAX_PRE_DRAIN_READS);

        // Transient EINTR retries cleanly until WouldBlock.
        struct TransientEintrReader {
            eintr_left: usize,
        }
        impl Read for TransientEintrReader {
            fn read(&mut self, _buf: &mut [u8]) -> io::Result<usize> {
                if self.eintr_left > 0 {
                    self.eintr_left -= 1;
                    Err(io::Error::from(io::ErrorKind::Interrupted))
                } else {
                    Err(io::Error::from(io::ErrorKind::WouldBlock))
                }
            }
        }
        let mut transient = TransientEintrReader { eintr_left: 2 };
        drain_pending_evdev_from(&mut transient).unwrap();
        assert_eq!(transient.eintr_left, 0);

        // Non-EINTR errors abort immediately without retrying.
        struct ImmediateErrReader {
            calls: usize,
        }
        impl Read for ImmediateErrReader {
            fn read(&mut self, _buf: &mut [u8]) -> io::Result<usize> {
                self.calls += 1;
                Err(io::Error::from(io::ErrorKind::PermissionDenied))
            }
        }
        let mut imm_err = ImmediateErrReader { calls: 0 };
        let p_err =
            drain_pending_evdev_from(&mut imm_err).expect_err("permission error must propagate");
        assert_eq!(p_err.kind(), io::ErrorKind::PermissionDenied);
        assert_eq!(imm_err.calls, 1);

        // Excessive EINTR retries also fail closed instead of looping indefinitely.
        struct AlwaysEintrReader {
            calls: usize,
        }
        impl Read for AlwaysEintrReader {
            fn read(&mut self, _buf: &mut [u8]) -> io::Result<usize> {
                self.calls += 1;
                Err(io::Error::from(io::ErrorKind::Interrupted))
            }
        }
        let mut eintr_storm = AlwaysEintrReader { calls: 0 };
        let eintr_err =
            drain_pending_evdev_from(&mut eintr_storm).expect_err("EINTR storm must fail closed");
        assert_eq!(eintr_err.kind(), io::ErrorKind::Interrupted);
        assert_eq!(eintr_storm.calls, MAX_PRE_DRAIN_READS);

        drop(writer_sock);

        // Closed peer yields UnexpectedEof.
        let eof_err = drain_pending_evdev(&mut reader_file).expect_err("EOF must error");
        assert_eq!(eof_err.kind(), io::ErrorKind::UnexpectedEof);

        // read_evdev_loop decodes events from stream and exits cleanly on EOF.
        let (r2, mut w2) = UnixStream::pair().unwrap();
        r2.set_nonblocking(true).unwrap();
        let mut f2 = File::from(OwnedFd::from(r2));
        let mut payload = Vec::new();
        payload.extend_from_slice(&encode_input_event(10, 0, EV_SYN, SYN_REPORT, 0));
        payload.extend_from_slice(&encode_input_event(10, 1_000, EV_SYN, SYN_REPORT, 0));
        payload.extend_from_slice(&encode_input_event(10, 2_000, EV_SYN, SYN_REPORT, 0));
        w2.write_all(&payload).unwrap();
        let (tracker, io_err) = read_evdev_loop(&mut f2, Duration::from_millis(40));
        let m = tracker.finalize();
        assert!(io_err.is_none(), "unexpected io_err: {io_err:?}");
        assert_eq!(m.active_samples, 2);
        assert_eq!(m.evdev_p50_interval_us, Some(1_000));
        drop(w2);
        let (_, disc_err) = read_evdev_loop(&mut f2, Duration::from_millis(40));
        assert!(
            disc_err
                .as_deref()
                .is_some_and(|s| s.contains("disconnected") || s.contains("EOF"))
        );
    }
}
