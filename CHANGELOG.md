# Changelog

All notable changes to `supernova-ctl` are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [0.3.1] - 2026-12-27

USB-C reliability fix, `read_usb_serial` boundary hardening, and wired autosuspend parity.

### Fixed
- Stopped `read_usb_serial()` at the first sysfs directory containing both `idVendor` and `idProduct` so devices without `iSerialNumber` (such as DS4 `054c:09cc`) return `None` instead of leaking the parent root hub's PCI bus address from `usbN/serial` (`crates/supernova-core/src/transport.rs`).

### Added
- Unit test `read_usb_serial_stops_at_usb_device_boundary_without_root_hub_fallback` covering missing serial, whitespace-only serial, valid serial, and partial `idVendor`-only child marker.
- `USB-C Cable & Firmware Update Warning` section in `README.md` covering cable sensitivity, critical *GameSir Connect* firmware update guidance, USB Full-Speed (`12 Mbps`) bandwidth vs shielding/power notes, and `View (-) + Menu (+)` re-enumeration fallback.

### Changed
- Extended `format_wrong_mode_hint()` (`crates/supernova-core/src/ipc.rs`) to explain that `View (-) + Menu (+)` re-enumerates USB and to suggest a thick shielded USB-C data cable or the 2.4 GHz dongle (`3537:103e`) on `error -71` / no response.
- Added `ATTR{power/control}="on"` for wired USB-C (`3537:100e`) in `udev/70-gamesir-supernova.rules` for parity with the 2.4 GHz dongle (`3537:103e`).
- Bumped workspace version and Arch Linux packaging metadata (`packaging/PKGBUILD`, `packaging/.SRCINFO`) to `0.3.1`.

## [0.3.0] - 2026-12-27

Self-update engine, GUI update UX, and automated GitHub release workflow.

### Added
- `supernova-core::exec` and `supernova-core::update` providing strict SemVer comparison, allowlisted GitHub Releases checking, `SHA256SUMS` verification, flat GNU tar manifest validation, `ldd` ZERO-GL checks, `--version` smoke checks across all 3 managed binaries, and atomic swap with rollback.
- CLI subcommand `supernova-ctl update [check|install|auto-check]` with `--json`, `--refresh`, and `--dry-run` flags plus unit tests for argument parsing and JSON/text formatting (`crates/supernova-cli/src/update_cmd.rs`).
- GUI self-update pill (`App vX.Y.Z` / `▲ vX.Y.Z`), dismissible `34px` update banner, Update Modal with preserved-path summary, `-V`/`--version`, `--demo --preview-update` offline preview mode, and headless geometry regression tests (`crates/supernova-gui/src/update_ui.rs`, `ui/main.slint`).
- System tray `Update available: vX.Y.Z` menu entry in `supernova-tray` reusing `supernova-core::update` (non-blocking background check respecting `auto_check`, `SUPERNOVA_NO_UPDATE_CHECK`, and the 6-hour cache TTL) to open or raise `supernova-gui`.
- `.github/workflows/release.yml` publishing `supernova-ctl-<tag>-x86_64-linux.tar.gz` and `SHA256SUMS` on `v*` tags using SHA-pinned actions, verifying tag/version parity, `stripped` binaries, `ZERO-GL` linkage (including `libdrm.so`), `--version` output, and clean CI environment (`SLINT_EMIT_DEBUG_INFO` unset).

### Changed
- Bumped workspace version and Arch Linux packaging (`packaging/PKGBUILD`, `packaging/.SRCINFO`) to `0.3.0`.
- Enabled Slint debug info in `crates/supernova-gui/build.rs` exclusively for `PROFILE == "debug"` builds so headless `ElementHandle` geometry tests run without adding overhead to release builds.
- Preserved `--no-tray` alongside `--device` across GUI self-update restarts (`build_restart_args` / `spawn_restart_gui`).
- Narrowed `.github/workflows/release.yml` workflow-level permissions to `permissions: {}` with `contents: write` scoped strictly to the `publish` job.
- Documented Self-Update CLI/GUI/tray usage, flags, opt-out environment variable, preserved paths, and `SHA256SUMS` + `ZERO-GL` verification in `README.md`.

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
