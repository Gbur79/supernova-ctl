# Changelog

All notable changes to `supernova-ctl` are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [0.2.0] - 2026-12-26

First feature and hardening update after the initial GitHub release.

### Added
- `supernova-core::imu` module exporting hardware IMU scale constants (`16.384 LSB/(°/s)` ±2000 °/s, `4096 LSB/g` ±8g), unit conversion helpers, `med3` `accel_x` glitch filter, and `GyroBiasCalibrator` for host-side resting bias measurement.
- Host-side per-MAC gyroscope bias persistence (`gyro_bias_mlsb`) in `FleetRegistry` (never writes to controller flash or sends calibration opcodes).
- CLI subcommand `supernova-ctl motion bias show|measure|clear` with `--samples 10..=1000`, `--json` output, and unit tests for the extracted iterator-based argument parser (`parse_motion_bias_args`).
- Motion tab physical unit readouts (`°/s` and `g`), right-handed axis labels (`X=Right / Y=Fwd / Z=Up`), scale info, and host-side gyro bias auto-zero controls in `supernova-gui`.

### Changed
- Raised the default gyro waveform scale in `ImuPlotRenderer` to `±8000 LSB` (`~±488 °/s`) to cover fast hardware motion peaks without immediate rescaling.
- Bumped workspace version and Arch Linux packaging (`packaging/PKGBUILD`, `packaging/.SRCINFO`) to `0.2.0`.
- Updated `README.md` (`4. Motion`) to document physical units, `med3` filtering, and `supernova-ctl motion bias`.

### Fixed
- Filtered intermittent single-sample `accel_x` MSB glitches in live GUI telemetry and plots using a 3-sample median (`med3`), leaving raw `0x0A/0x03` frames untouched in the inspector.
- Normalized `-0.0 °/s` to `+0.0 °/s` in the `GYRO` KPI display at rest (`format_motion_gyro_dps`).
- Replaced internal measurement shorthand in source comments with neutral hardware descriptions.

## [0.1.0] - 2026-12-26

Initial public release of `supernova-ctl`.

### Added
- Pure Rust Cargo workspace (`supernova-core`, `supernova-cli`, `supernova-gui`, `supernova-tray`) supporting GameSir Super Nova (T4NPro) over USB-C (`3537:100e`) and 2.4 GHz dongle (`3537:103e`).
- ZERO-GL desktop GUI (`Slint` software renderer + `tiny-skia`) covering Buttons, Sticks, Triggers, Motion, Power & RGB, and Tester & Backups.
- Multi-controller fleet registry, selective Batch Sync, event-driven `inotify` hotplug watcher, and Multi-SNI system tray with per-pad live battery icons and quick RAM-only actions.
- Atomic read-modify-write updates with rollback on mismatch, JSON backup/diff/restore, read-only raw `0x0A/0x03` HID inspector, and non-root `udev` rule (`udev/70-gamesir-supernova.rules`).
- Release packaging and verification infrastructure (`README.md`, `CONTRIBUTING.md`, `deny.toml`, `.github/workflows/ci.yml`, `packaging/PKGBUILD`, `dev-tools/verify-rust.sh` with `--zero-gl` and `--release-strip`, `dev-tools/install-local.sh`).
