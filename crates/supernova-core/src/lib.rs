//! Core library for configuring the GameSir Super Nova (`T4NPro`) on Linux.

pub mod calibration;
pub mod error;
pub mod exec;
pub mod fleet;
pub mod fw_intel;
pub mod hotplug;
pub mod imu;
pub mod ipc;
pub mod latency;
pub mod model;
pub mod ops;
pub mod profiles;
pub mod protocol;
pub mod safety;
pub mod snapshot;
pub mod sync;
pub mod transport;
pub mod update;
pub mod usb_env;
pub mod usb_topology;

pub use imu::{ACCEL_FULL_SCALE_G, ACCEL_LSB_PER_G, GYRO_FULL_SCALE_DPS, GYRO_LSB_PER_DPS};
pub use model::{POLLING_HZ, TURBO_MAX_HZ};
pub use safety::{PID_DONGLE, PID_WIRED, VENDOR_ID};
