//! IMU scaling constants, `accel_x` glitch filter (`med3`), and host-side gyroscope bias
//! calibrator for the GameSir Super Nova (`T4NPro`).
//!
//! Hardware-verified against `3537:100e` (USB-C, `125.0 Hz`) and `3537:103e` (2.4 GHz dongle,
//! `95.5 Hz` with jitter) on firmware `V1.2.4`:
//! - Gyroscope: `16.384 LSB/(°/s)` (`±2000 °/s` full scale).
//! - Accelerometer: `4096 LSB/g` (`±8g` full scale).
//! - Right-handed axes (`+Z = Up` perpendicular to ABXY, `X = Pitch`, `Y = Roll`, `Z = Yaw CW-`).
//! - Quirk: `accel_x` (`report[15]` MSB) exhibits isolated single-byte bit corruptions
//!   (`~0.46%` at rest on USB-C, period `1.208 s`); a 3-sample median filter removes them cleanly.

use crate::error::CoreError;

/// Gyroscope sensitivity in raw `i16` LSB per degree per second (`32768 / 2000`).
pub const GYRO_LSB_PER_DPS: f32 = 16.384;
/// Gyroscope full-scale range in degrees per second.
pub const GYRO_FULL_SCALE_DPS: f32 = 2000.0;
/// Accelerometer sensitivity in raw `i16` LSB per `g` (`32768 / 8`).
pub const ACCEL_LSB_PER_G: f32 = 4096.0;
/// Accelerometer full-scale range in `g`.
pub const ACCEL_FULL_SCALE_G: f32 = 8.0;

/// Maximum accepted host-side gyro bias magnitude in milli-LSB (`±500 LSB ≈ ±30.5 °/s`).
pub const MAX_GYRO_BIAS_MLSB: i32 = 500_000;
/// Default number of rest samples for host-side auto-zero (`~1.2 s` wired, `~1.6 s` wireless).
pub const DEFAULT_BIAS_SAMPLES: u32 = 150;
/// Minimum allowed sample count for `GyroBiasCalibrator::start`.
pub const MIN_BIAS_SAMPLES: u32 = 10;
/// Maximum allowed sample count for `GyroBiasCalibrator::start`.
pub const MAX_BIAS_SAMPLES: u32 = 1000;
/// Maximum allowed peak-to-peak LSB spread per axis while calibrating at rest (`~3.7 °/s`).
pub const MAX_STILL_SPAN_LSB: i16 = 60;

/// Converts raw gyroscope `[x, y, z]` (`i16`) into degrees per second (`°/s`),
/// optionally subtracting a per-controller resting bias stored in milli-LSB (`1000 = 1.0 LSB`).
#[must_use]
pub fn gyro_raw_to_dps(raw: [i16; 3], bias_mlsb: Option<[i32; 3]>) -> [f32; 3] {
    let bias = bias_mlsb.unwrap_or([0; 3]);
    let inv = 1.0 / GYRO_LSB_PER_DPS;
    [
        (f32::from(raw[0]) - (bias[0] as f32 * 0.001)) * inv,
        (f32::from(raw[1]) - (bias[1] as f32 * 0.001)) * inv,
        (f32::from(raw[2]) - (bias[2] as f32 * 0.001)) * inv,
    ]
}

/// Converts raw accelerometer `[x, y, z]` (`i16`) into units of `g`.
#[must_use]
pub fn accel_raw_to_g(raw: [i16; 3]) -> [f32; 3] {
    let inv = 1.0 / ACCEL_LSB_PER_G;
    [
        f32::from(raw[0]) * inv,
        f32::from(raw[1]) * inv,
        f32::from(raw[2]) * inv,
    ]
}

/// Validates a host-side gyroscope bias vector in milli-LSB.
pub fn validate_gyro_bias_mlsb(bias: [i32; 3]) -> Result<(), CoreError> {
    for (axis, val) in bias.iter().copied().enumerate() {
        if !(-MAX_GYRO_BIAS_MLSB..=MAX_GYRO_BIAS_MLSB).contains(&val) {
            return Err(CoreError::InvalidValue {
                field: "gyro_bias_mlsb",
                detail: format!("axis {axis} bias {val} mLSB outside ±{MAX_GYRO_BIAS_MLSB} mLSB"),
            });
        }
    }
    Ok(())
}

/// Converts a milli-LSB gyroscope bias vector into degrees per second (`°/s`).
#[must_use]
pub fn gyro_bias_mlsb_to_dps(bias_mlsb: [i32; 3]) -> [f32; 3] {
    let inv = 1.0 / GYRO_LSB_PER_DPS;
    [
        (bias_mlsb[0] as f32 * 0.001) * inv,
        (bias_mlsb[1] as f32 * 0.001) * inv,
        (bias_mlsb[2] as f32 * 0.001) * inv,
    ]
}

/// Formats a milli-LSB gyroscope bias vector as concise `°/s` text.
#[must_use]
pub fn format_bias_dps(bias_mlsb: [i32; 3]) -> String {
    let dps = gyro_bias_mlsb_to_dps(bias_mlsb);
    format!("X {:+.2} / Y {:+.2} / Z {:+.2} °/s", dps[0], dps[1], dps[2])
}

/// Exact branch-free median of three `i16` values (zero overflow).
#[must_use]
pub const fn median3_i16(a: i16, b: i16, c: i16) -> i16 {
    let (lo, hi) = if a <= b { (a, b) } else { (b, a) };
    if c <= lo {
        lo
    } else if c >= hi {
        hi
    } else {
        c
    }
}

/// Streaming 3-sample median filter dedicated to `accel_x` (`report[15]` MSB glitch guard).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct AccelXMedian3 {
    prev: [i16; 2],
    count: u8,
}

impl AccelXMedian3 {
    /// Clears history (call on controller switch, disconnect, or stream restart).
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// Filters the next `accel_x` sample. The first two samples pass through unchanged
    /// so startup never introduces a spurious zero pull.
    #[must_use]
    pub fn filter(&mut self, x: i16) -> i16 {
        let out = if self.count < 2 {
            self.count = self.count.saturating_add(1);
            x
        } else {
            median3_i16(self.prev[0], self.prev[1], x)
        };
        self.prev[0] = self.prev[1];
        self.prev[1] = x;
        out
    }
}

/// State of a host-side resting gyroscope bias calibration run.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BiasCalState {
    Idle,
    Sampling { collected: u32, target: u32 },
    Done([i32; 3]),
    MovedTooMuch,
}

/// Zero-allocation resting gyroscope bias estimator.
/// Rejects runs where any axis exceeds [`MAX_STILL_SPAN_LSB`] peak-to-peak variation.
#[derive(Debug, Clone, Copy)]
pub struct GyroBiasCalibrator {
    state: BiasCalState,
    sum: [i64; 3],
    min: [i16; 3],
    max: [i16; 3],
    collected: u32,
    target: u32,
}

impl Default for GyroBiasCalibrator {
    fn default() -> Self {
        Self {
            state: BiasCalState::Idle,
            sum: [0; 3],
            min: [i16::MAX; 3],
            max: [i16::MIN; 3],
            collected: 0,
            target: DEFAULT_BIAS_SAMPLES,
        }
    }
}

impl GyroBiasCalibrator {
    /// Returns the current calibration state.
    #[must_use]
    pub const fn state(&self) -> BiasCalState {
        self.state
    }

    /// Starts a new sampling run targeting `target` samples (clamped to `10..=1000`).
    pub fn start(&mut self, target: u32) {
        let clamped = target.clamp(MIN_BIAS_SAMPLES, MAX_BIAS_SAMPLES);
        *self = Self {
            state: BiasCalState::Sampling {
                collected: 0,
                target: clamped,
            },
            sum: [0; 3],
            min: [i16::MAX; 3],
            max: [i16::MIN; 3],
            collected: 0,
            target: clamped,
        };
    }

    /// Resets the calibrator back to `Idle`.
    pub fn cancel(&mut self) {
        *self = Self::default();
    }

    /// Feeds one raw gyroscope sample `[x, y, z]` (`i16`) if currently sampling.
    pub fn push(&mut self, gyro: [i16; 3]) -> BiasCalState {
        if !matches!(self.state, BiasCalState::Sampling { .. }) {
            return self.state;
        }
        for i in 0..3 {
            self.min[i] = self.min[i].min(gyro[i]);
            self.max[i] = self.max[i].max(gyro[i]);
            let span = i32::from(self.max[i]) - i32::from(self.min[i]);
            if span > i32::from(MAX_STILL_SPAN_LSB) {
                self.state = BiasCalState::MovedTooMuch;
                return self.state;
            }
            self.sum[i] += i64::from(gyro[i]);
        }
        self.collected = self.collected.saturating_add(1);
        if self.collected >= self.target {
            let n = i64::from(self.collected);
            let mut bias = [0i32; 3];
            for (dst, &s) in bias.iter_mut().zip(self.sum.iter()) {
                let scaled = s.saturating_mul(1000);
                let rounded = if scaled >= 0 {
                    (scaled + n / 2) / n
                } else {
                    (scaled - n / 2) / n
                };
                *dst = rounded.clamp(i64::from(i32::MIN), i64::from(i32::MAX)) as i32;
            }
            if validate_gyro_bias_mlsb(bias).is_err() {
                self.state = BiasCalState::MovedTooMuch;
            } else {
                self.state = BiasCalState::Done(bias);
            }
        } else {
            self.state = BiasCalState::Sampling {
                collected: self.collected,
                target: self.target,
            };
        }
        self.state
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scale_conversions_match_verified_hardware_constants() {
        let dps = gyro_raw_to_dps([16_384, -16_384, 0], None);
        assert!((dps[0] - 1000.0).abs() < 0.01);
        assert!((dps[1] + 1000.0).abs() < 0.01);
        assert_eq!(dps[2], 0.0);

        // Bias subtraction matches measured resting bias (gy ≈ +22.80 LSB = +1.39 °/s).
        let corr = gyro_raw_to_dps([-10, 23, 5], Some([-9_520, 22_800, 4_850]));
        assert!(corr[0].abs() < 0.05);
        assert!(corr[1].abs() < 0.05);
        assert!(corr[2].abs() < 0.05);

        let g = accel_raw_to_g([4096, -8192, 2048]);
        assert!((g[0] - 1.0).abs() < 0.001);
        assert!((g[1] + 2.0).abs() < 0.001);
        assert!((g[2] - 0.5).abs() < 0.001);
    }

    #[test]
    fn median3_and_accel_x_filter_suppress_report15_glitches() {
        assert_eq!(median3_i16(-187, -32_000, -185), -187);
        assert_eq!(median3_i16(100, 200, 300), 200);
        assert_eq!(median3_i16(300, 200, 100), 200);
        assert_eq!(median3_i16(i16::MIN, i16::MAX, 0), 0);

        let mut f = AccelXMedian3::default();
        assert_eq!(f.filter(-187), -187);
        assert_eq!(f.filter(-186), -186);
        // Single-frame MSB glitch (0xff -> 0x7f style jump) is completely removed.
        assert_eq!(f.filter(32_581), -186);
        assert_eq!(f.filter(-188), -186);
        assert_eq!(f.filter(-185), -185);

        // Reset prevents stale history from leaking across controllers.
        f.reset();
        assert_eq!(f.filter(420), 420);
        assert_eq!(f.filter(418), 418);
    }

    #[test]
    fn bias_calibrator_computes_mean_and_rejects_motion() {
        let mut cal = GyroBiasCalibrator::default();
        assert_eq!(cal.state(), BiasCalState::Idle);
        // Ignore pushes while Idle.
        assert_eq!(cal.push([10, 20, 30]), BiasCalState::Idle);

        // Target below minimum clamps to MIN_BIAS_SAMPLES (10).
        cal.start(3);
        for i in 0..9 {
            let s = cal.push([-10 + (i % 2), 23 - (i % 2), 5]);
            assert_eq!(
                s,
                BiasCalState::Sampling {
                    collected: (i + 1) as u32,
                    target: MIN_BIAS_SAMPLES
                }
            );
        }
        let done = cal.push([-9, 22, 5]);
        assert_eq!(done, BiasCalState::Done([-9_500, 22_500, 5_000]));

        // Exact half-up/half-down rounding with n=16 (n/2=8 != n%2=0):
        // sum=+1 -> +1000/16 = +62.5 -> +63 mLSB; sum=-1 -> -62.5 -> -63 mLSB;
        // also exercises positive non-zero baseline (40..=100, span == 60 exact boundary).
        cal.start(16);
        assert!(matches!(
            cal.push([1, -1, 40]),
            BiasCalState::Sampling { collected: 1, .. }
        ));
        for _ in 1..15 {
            assert!(matches!(
                cal.push([0, 0, 40]),
                BiasCalState::Sampling { .. }
            ));
        }
        assert_eq!(cal.push([0, 0, 100]), BiasCalState::Done([63, -63, 43_750]));

        // Excessive motion (span == 61 > MAX_STILL_SPAN_LSB) aborts cleanly.
        cal.start(20);
        assert!(matches!(
            cal.push([0, 0, 0]),
            BiasCalState::Sampling { collected: 1, .. }
        ));
        assert_eq!(cal.push([61, 0, 0]), BiasCalState::MovedTooMuch);
        assert_eq!(cal.push([0, 0, 0]), BiasCalState::MovedTooMuch);

        // Out-of-range constant bias fails safety check even if perfectly still.
        cal.start(MIN_BIAS_SAMPLES);
        let mut last = BiasCalState::Idle;
        for _ in 0..MIN_BIAS_SAMPLES {
            last = cal.push([600, 0, 0]);
        }
        assert_eq!(last, BiasCalState::MovedTooMuch);

        cal.cancel();
        assert_eq!(cal.state(), BiasCalState::Idle);
    }

    #[test]
    fn validate_and_format_bias_mlsb() {
        assert!(validate_gyro_bias_mlsb([0, 0, 0]).is_ok());
        assert!(validate_gyro_bias_mlsb([-MAX_GYRO_BIAS_MLSB, MAX_GYRO_BIAS_MLSB, 0]).is_ok());
        assert!(validate_gyro_bias_mlsb([MAX_GYRO_BIAS_MLSB + 1, 0, 0]).is_err());
        assert!(validate_gyro_bias_mlsb([0, -MAX_GYRO_BIAS_MLSB - 1, 0]).is_err());
        let dps = gyro_bias_mlsb_to_dps([0, 16_384, -32_768]);
        assert!(dps[0].is_sign_positive() && dps[0] == 0.0);
        assert!((dps[1] - 1.0).abs() < 0.001);
        assert!((dps[2] + 2.0).abs() < 0.001);
        let txt = format_bias_dps([-9_520, 22_800, 4_850]);
        assert!(txt.contains("X -0.58"));
        assert!(txt.contains("Y +1.39"));
        assert!(txt.contains("Z +0.30"));
    }
}
