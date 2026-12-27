use std::io;
use thiserror::Error;

/// Typed error surface for `supernova-core`.
#[derive(Debug, Error)]
pub enum CoreError {
    #[error(
        "no GameSir Super Nova config channel found (3537:103e or 3537:100e, if=1, usage page 0xFFA0, report IDs 0x06/0x07)"
    )]
    DeviceNotFound,

    #[error("multiple matching devices found: {detail}")]
    AmbiguousDevice { detail: String },

    #[error(
        "firmware {fw} is older than verified V1.1.9; pass --force-unverified-fw (or unlock writes in GUI) to allow writes"
    )]
    UnverifiedFirmware { fw: String },

    #[error("device is busy (held by another process; waited {waited_ms} ms)")]
    DeviceBusy { waited_ms: u64 },

    #[error(
        "device reported type {found:#04x}, expected 0x03 (GameSir Super Nova); refusing to communicate"
    )]
    UnexpectedDeviceType { found: u8 },

    #[error("blocked blacklisted opcode {group:#04x}/{op:#04x} ({reason})")]
    BlacklistedOpcode {
        group: u8,
        op: u8,
        reason: &'static str,
    },

    #[error("payload length {found} exceeds protocol max {max}")]
    PayloadTooLong { found: usize, max: usize },

    #[error("invalid reply frame: {reason}")]
    InvalidFrame { reason: &'static str },

    #[error(
        "unexpected reply opcode: expected {exp_group:#04x}/{exp_op:#04x}, got {got_group:#04x}/{got_op:#04x}"
    )]
    UnexpectedOpcode {
        exp_group: u8,
        exp_op: u8,
        got_group: u8,
        got_op: u8,
    },

    #[error("device rejected write {group:#04x}/{op:#04x} with status {status:#04x}")]
    DeviceRejected { group: u8, op: u8, status: u8 },

    #[error("device did not reply to {group:#04x}/{op:#04x} within {timeout_ms} ms")]
    Timeout { group: u8, op: u8, timeout_ms: u64 },

    #[error("invalid value for {field}: {detail}")]
    InvalidValue { field: &'static str, detail: String },

    #[error("block '{key}' integrity check failed: {detail}")]
    BlockMismatch { key: String, detail: String },

    #[error(
        "read-back mismatch on '{label}': expected {expected}, got {actual} (rollback succeeded)"
    )]
    VerifyMismatch {
        label: String,
        expected: String,
        actual: String,
    },

    #[error("write failed on '{label}' ({write_err}) AND rollback failed ({rollback_err})")]
    RollbackFailed {
        label: String,
        write_err: String,
        rollback_err: String,
    },

    #[error("I/O error on {context}: {source}")]
    Io {
        context: String,
        #[source]
        source: io::Error,
    },

    #[error("JSON error: {0}")]
    Json(#[from] serde_json::Error),

    #[error("invalid backup format: {0}")]
    InvalidBackup(String),

    #[error("update error: {0}")]
    Update(String),
}
