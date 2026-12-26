//! Core library for configuring the GameSir Super Nova (`T4NPro`) on Linux.

pub mod error;
pub mod fleet;
pub mod hotplug;
pub mod ipc;
pub mod model;
pub mod ops;
pub mod protocol;
pub mod safety;
pub mod snapshot;
pub mod sync;
pub mod transport;

pub use model::{POLLING_HZ, TURBO_MAX_HZ};
pub use safety::{PID_DONGLE, PID_WIRED, VENDOR_ID};
