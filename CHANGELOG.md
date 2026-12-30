# Changelog

All notable changes to `supernova-ctl` are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [0.4.4] - 2026-12-30

HiDPI 1:1 Overview radar scaling, zero-alloc interval statistics, per-pad sub-key state isolation, and invariant IMU/semantic UI theme tokens.

### Fixed
- `supernova-gui::overview`: switched `TabOverview` dual stick radars (`LS`/`RS`) to dynamic 1:1 HiDPI `radar-resized` scaling inside a `ScrollView` (`content-width: self.visible-width`) under a `1440×860` unified window envelope, with sub-key Overview state gating, session isolation across pad/reconnect switches, and `StreamLease` timer stop on `Stream Off`.
- `supernova-gui::motion`: decoupled the `X` axis legend pill from dynamic `Theme.accent` (which collided with `Y` on Lime Slot 3) via invariant `Theme.imu-{x,y,z}` tokens (`#38BDF8`, `#22C55E`, `#C084FC`) synchronized with `render::IMU_AXIS_COLORS` and verified by `include_str!("../ui/theme.slint")` parity + pixel tests.

### Changed
- `supernova-core`: added zero-allocation `latency::summarize_intervals_in_place` and `calibration` edge-sample accessors (`edge_samples`, `has_samples`) to eliminate hot-path sorting allocations in live telemetry.
- `supernova-gui`: added semantic theme tokens (`actuation-emerald`, `amber-accent`, `green-accent`, `red-accent`) across `tab_buttons.slint`, `main.slint` backup diff rows, and `pad_stage::ACTUATION_EMERALD_RGB` (with theme parity and ring geometry assertions), and normalized `tab_overview.slint` Bento Rows 1–3 indentation.
- Bumped workspace version and Arch Linux packaging metadata (`packaging/PKGBUILD`, `packaging/.SRCINFO`) to `0.4.4`.

## [0.4.3] - 2026-12-30

Diagnostic Overview telemetry truth, link-quality grading, RAM-only A/B baseline pinning, passive `sysfs` warnings, and zero-jitter layout hardening.

### Added
- `supernova-gui::overview`: deterministic `LinkQualityGrade` (`WAITING`, `EXCELLENT`, `FAIR`, `SPIKES`) and `LinkQualityReport` (`missed_slots` `> 1.5× p50`, `burst_pairs` `< 4.0 ms`, `tail_spread_us`, `max_active_us`) displayed in the `TabOverview` header pill and enriched KPI sub-labels.
- `supernova-gui`: RAM-only, OPSEC-clean `Pin Baseline` A/B comparison (`USB-C 3537:100e` / `Dongle 3537:103e`, zero MAC/serial/disk persistence) that survives disconnect/reconnect and `Reset Stats`.
- `supernova-gui::overview`: passive `sysfs` topology warnings (`hub_hops` indirect hub indicator and `power=auto` USB autosuspend warning in amber), explicit separation of USB descriptor cap (`EP cap: 1000 Hz`), `0x0A/0x03` stream rate, and `evdev` (`doctor latency`), merged `Vendor HID` row, and the Hall rim `~12–14%` circularity RMSE note.

### Fixed
- `supernova-gui`: eliminated the `9 Hz` polling rate drop on idle `0x0A/0x03` heartbeats and transient RMW writes via $O(1)$ `DiagIntervalRing::active_hz()`, `is_idle_throttled()`, and lossless `pause_stream_for_tx()` / `on_stream_resumed()` transitions in `StreamLease`; synchronized top-bar `poll-hz-pill` and `samples_sub` (`live` / `idle (~10 Hz) • gaps` / `off • gaps`).
- `supernova-gui`: locked `KpiTile`, `Overview` `RAW AXES & IMU` / `PRESSED BUTTONS`, `Tester` `LIVE PRESSED BUTTONS` / `ANALOG & IMU SNAPSHOT`, `Hz` pills, and footer `live-hz-text` widths (`min-width: 0px; preferred-width: 0px; overflow: elide`) to prevent horizontal layout jitter during live telemetry updates, backed by headless Slint geometry regression tests at `920×620` and `1280×830`.

### Changed
- Bumped workspace version and Arch Linux packaging metadata (`packaging/PKGBUILD`, `packaging/.SRCINFO`) to `0.4.3`.

## [0.4.2] - 2026-12-29

Hotfix release for live `T4NPro` `WireHue` read-back truncation, Ubuntu CI `920×620` tab-bar geometry, and tray IPC read-only status copy.

### Fixed
- `supernova-core::ops`: added `wire_hue_readback_matches` and `block_readback_matches` helpers and wired them into both `write_verify_or_rollback` and `rollback_block`. Matches live `T4NPro` (`V1.2.4`, `3537:100e`) integer degree round-trip (`WireHue` `-1` truncation for probed values `{1, 42, 58, 59, 128, 254}`, exact on `0`/`170`, `255 -> 0` wrap) while keeping `zone`, `s`, `v`, and zeroed inactive LED bytes strict and keeping all non-`SetLightColor` opcodes byte-for-byte exact. Fixes `Identify Pad` failures and non-idempotent `WireHue` rollbacks across `rgb color`, `restore_backup`, profiles, and sync.
- `supernova-gui`: reduced `TabButton` horizontal padding from `14px` to `10px` (`+56px` margin across 7 tabs) to fix the `920×620` Ubuntu CI pill clip (`839 + 83 > 920`); hardened `headless_update_geometry_at_min_and_default_sizes` to assert `pill_right <= w - 8.0` and `unsaved_x - tab7_right >= 16.0` in both idle and update-available states.

### Changed
- `supernova-gui::worker`: updated LED zone write status message from `"WireHue exact, read-back OK"` to `"RMW + read-back OK"`.
- `supernova-tray`: updated GUI-synced read-only mode copy from `"Mode: Busy (GUI holds this controller)"` to `"Mode: Read-only (telemetry synced from GUI)"` and aligned all unit tests.
- Bumped workspace version and Arch Linux packaging metadata (`packaging/PKGBUILD`, `packaging/.SRCINFO`) to `0.4.2`.

## [0.4.1] - 2026-12-29

Hardening release for `doctor usb`, `doctor latency`, `doctor calibration`, and subprocess pipe handling.

### Fixed
- `supernova-core::usb_topology`: tightened MAC redaction boundaries (skip hex-prefixed tokens while catching separator-prefixed tokens like `mac:aa:bb:...` / `device-aa:bb:...`), hardened `SerialNumber` masking against embedded whitespace/delimiters, dropped truncated trailing log lines before redaction, and factored `inspect_device_interfaces` helper.
- `supernova-core::latency`: replaced internal `libc` `linux_time_bits64` cfg with portable `target_pointer_width` offsets and a compile-time `INPUT_EVENT_TYPE_OFFSET` assertion on 32-bit targets; sanitized `evdev` names via `sanitize_evdev_name`; factored `resolve_explicit_event_meta`; bounded `EINTR` retries in `drain_pending_evdev_from` and generalized its `UnexpectedEof` message to `"input device reached EOF during evdev queue drain"`.
- `supernova-core::calibration`: discarded stale trailing events after `SYN_DROPPED`, drained the `evdev` queue to `WouldBlock` before `EVIOCGABS` resync (`poll_evdev_window_with_resync`), and switched `deadline` / `next_tick` calculation to `checked_add`.
- `supernova-core::exec`: bounded `EINTR` retries in `read_capped` (`MAX_READ_EINTR_RETRIES = 64`) on both overflow probe and drain sink loops, with regression tests covering `EINTR` storms and large-pipe timeout draining.

### Changed
- Bumped workspace version and Arch Linux packaging metadata (`packaging/PKGBUILD`, `packaging/.SRCINFO`) to `0.4.1`.

## [0.4.0] - 2026-12-29

Read-only diagnostics suite (`doctor usb/latency/calibration/firmware`), `7. Overview` bento tab, opt-in RAM-only Gaming Profiles, and hardened verification gates.

### Added
- `supernova-core::usb_topology` + `supernova-ctl doctor usb [--json] [--logs] [--no-redact]`: single-pass `sysfs` USB topology forensics (`speed`, `ifaces`, `power`, `0xFFA0` descriptor check, `hidraw*`, `event*`), optional bounded `journalctl -k` inspection (`exec::ALLOWED_BINS`), redaction of serials, MACs, and monotonic hostnames, and `usbhid`/`xhci_hcd` error parsing.
- `supernova-core::latency` + `supernova-ctl doctor latency [--duration <1..=60>] [--event <eventN>] [--json]`: non-root read-only `evdev` latency probe (`O_RDONLY | O_NONBLOCK | O_CLOEXEC | O_NOFOLLOW`, zero `EVIOCGRAB`, zero `hidraw`), `CLOCK_MONOTONIC` pre-drain, `evdev_p50_interval_us`, jitter, `p99`, `dropped_batches`, `(capped at 200000)` indicator, and `usb_endpoint_max_hz` from `ep_*/bInterval` + `speed`.
- `supernova-core::calibration` + `supernova-ctl doctor calibration [--stick <left|right|both>] [--duration <1..=60>] [--rest-secs <0..=30>] [--event <eventN>] [--json]`: `72 × 5°` edge circularity RMSE, axis asymmetry, `RestDriftTracker`, `SYN_DROPPED` resync via `EVIOCGABS`, and optional single-line TTY progress counter on `stderr`.
- `supernova-gui` **7. Overview** bento tab (`overview.rs`, `ui/tab_overview.slint`): ZERO-GL 1:1 `Rgb8Pixel` dual stick radar, `DiagIntervalRing` KPIs (polling/delay/jitter/samples), USB/HID metadata, layout/triggers/rumble, raw axes/IMU view, `Theme.imu-accent` token, and headless geometry assertions at `1280×830` and `920×620`.
- `supernova-core::fw_intel` + `supernova-ctl doctor firmware [--current-fw <Vx.y.z>] [--current-dongle-fw <HEX>] [--with-usb] [--logs] [--json]`: read-only firmware delta vs `fleet.json`, `V1.1.9`/`V1.2.4` block annotations, backup directory inspection, USB cable readiness, and pre-update checklist (hard-blocked `0x53/*` and `0x84/0x03`, always redacted).
- `supernova-core::profiles` + `supernova-ctl profile <list|match|watch [--interval <2..=3>] [--once]> [--json]`: opt-in RAM-only Gaming Profiles (`supernova-profiles/1`), strict `uid == geteuid()` dual `/proc/<pid>` verification, NUL-delimited `/proc/<pid>/cmdline` matching (handles Steam/Proton wrappers without raw `cmdline` logging), pre-normalized match patterns, non-blocking `HidLock` yield on `DeviceBusy`, baseline snapshot overlay & restore (zero `SaveConfigPage`), `device_type` + untrimmed control-char validation, `--once` non-reverting mode, and `poll()` prompt `SIGINT`/`SIGTERM` wake-up.

### Changed
- `dev-tools/verify-rust.sh`: extended `ZERO-GL` `ldd` check to reject `libudev.so`, `libevdev.so`, and `libdbus`; added static fail-closed `udev` rule lint (`0666`, broad `event*`, `idVendor=="3537"`); fail-closed when an explicit `--mutants-filter` matches `0` mutants.
- Bumped workspace version and Arch Linux packaging metadata (`packaging/PKGBUILD`, `packaging/.SRCINFO`) to `0.4.0`.

## [0.3.3] - 2026-12-28

Cross-process IPC coexistence, confidence-gated alt-mode tray slots, serialized `fleet.json` RMW, and cleanup hardening.

### Added
- `StatusSnapshot` extended with `active_hidraw`, `active_usb_phys`, `dongle_mac`, and `fw_unverified`; shared `normalize_mac_key`, `status_matches_busy_target`, and `merge_status_into_device_summary` helpers in `supernova-core::ipc`.
- `60 s` live-stream battery heartbeat (`WorkerEvent::BatteryUpdated` with `StreamLease` pause/restore) and alias sync into `status_snapshot` after rename in `supernova-gui`.
- `supernova-ctl info [--json] [--allow-cached]` opt-in fallback returning cached telemetry from `supernova-gui.sock` when the controller is busy (default `info` keeps returning `DeviceBusy` with a hint).
- `FleetRegistry::modify_at` / `modify_default` in `supernova-core::fleet` serializing RMW updates under sibling `.<filename>.lock` (`O_NOFOLLOW | O_CLOEXEC`, `0o600`, `0o700` parent, `2 s` timeout, lockfile never unlinked).
- Shared foreign USB helpers in `supernova-core::usb_env`: `filter_unmatched_foreign_usb`, `ForeignPersonality::canonical_mode_key()` (`switch_pro`/`ds4`/`x360_generic`), `is_tray_slot_eligible`, `USB_QUIRK_CMDLINE`, `switch_pro_lock_summary`, `format_x360_recovery_hint`, and `format_ds4_recovery_hint`.
- Unit tests covering `discover_devices_at` / `probe_hidraw_sysfs` (`supernova-core::transport`), `should_hint_allow_cached` / `format_cli_error` (`supernova-cli`), `select_primary_pad_id` (`supernova-tray`), and `dongle_fw` propagation in `eligible_alt_summaries_exclude_unmatched_ds4_and_x360`.

### Changed
- `supernova-ctl fleet list` / `fleet status` fall back lazily to `supernova-gui.sock` when a device is busy, marking cached rows with `"busy": true`, `"cached": true`, `fw_unverified`, and `connection`.
- `supernova-tray` polls battery state in a single op using a self-healing `warm_ids` set, merges unregistered busy pads by `active_hidraw` + `active_usb_phys`, gates alt-mode / hidraw-less SNI slots via `collect_eligible_alt_device_summaries` (preventing unmatched `045e:028e` / `054c:09cc` devices from hijacking a tray slot), renders `x360_generic` (`M + Home 3 s`) guidance, and extracts `select_primary_pad_id`.
- Migrated all 6 `fleet.json` RMW sites across `supernova-cli` (`fleet alias set/remove`, `motion bias clear/measure`) and `supernova-gui` (`BiasCalState::Done`, `on_save_pad_profile`, `on_motion_bias_clear`) to `FleetRegistry::modify_default`, releasing any `HidLock` before entering the registry lock.
- Unified fail-closed `probe_hidraw_config_descriptor` across `transport` and `ipc` and removed dead global `HIDRAW_LOCK_NAME` / `hidraw_lock_path*` / `HidLock::{try_acquire,acquire_timeout}` APIs.
- Bumped workspace version and Arch Linux packaging metadata (`packaging/PKGBUILD`, `packaging/.SRCINFO`) to `0.3.3`.

### Fixed
- `format_cli_error` in `supernova-cli` no longer scans raw `env::args()`, so `--device info dump` / `--device=info dump` never prints the `--allow-cached` hint.
- `select_primary_pad_id` in `supernova-tray` skips MAC matching when `snap.pad_mac` is `None` instead of matching `None == None` ahead of an `xinput` device with a known MAC.
- `on_motion_bias_clear` in `supernova-gui` clears in-memory `active_gyro_bias` only after `FleetRegistry::modify_default(...)` returns `Ok(())`, preventing UI/disk divergence on lock or IO failure.

## [0.3.2] - 2026-12-28

USB-C enumeration diagnostics, `doctor usb`, conditional wrong-mode hints, and split USB-C documentation.

### Added
- `supernova-core::usb_env` (`crates/supernova-core/src/usb_env.rs`): strictly read-only `sysfs` + `/lib/modules` probe (never opens `/dev/hidraw*` for foreign VID/PIDs), `ForeignPersonality::{SwitchProBootProbe, Ds4Compat, GenericX360Compat}`, `IdentityConfidence::{ConfirmedNative, MatchedFleet, CompatDeclaredPersonality}`, `ModuleState::{Loaded, Builtin, NotLoaded, Unknown}` (checking `modules.builtin` before `/sys/module/hid_nintendo` so built-in `=y` HID drivers are never misreported as `Loaded`), and multi-entry/multi-flag `usbcore.quirks` parser accepting optional `0x` hex prefixes.
- CLI command `supernova-ctl doctor usb [--json]` (`crates/supernova-cli/src/doctor_cmd.rs`) reporting native `3537:*` devices, foreign USB candidates (`bcdDevice`, confidence, optional `HID_UNIQ` / fleet match), `UsbcEnv`, and copyable kernel cmdline remediation hints (explicitly avoiding `tmpfiles.d`).
- `fleet list [--json]` fallback merging unmatched foreign USB devices discovered under `/sys/bus/usb/devices` even when `/dev/hidraw*` is absent, with optional `confidence`, `bcd_device`, and `sysfs_path` JSON fields (`filter_unmatched_foreign_usb`).
- `read_usb_bcd_device()` in `crates/supernova-core/src/transport.rs` stopping at the first `idVendor && idProduct` ancestor boundary (with negative unit test against parent hub bleed-through).

### Changed
- Gated `057e:2009` foreign-mode detection strictly on `bcdDevice == "0020"` across `usb_env`, `ipc`, and `transport` so genuine Nintendo Switch Pro controllers (`0200`/`0210`) are ignored.
- Replaced unconditional wrong-mode hints with `UsbcEnv`- and fleet-aware `format_wrong_mode_hint_with_context()` / `diagnose_disconnect_hint_with_env_at()` (`045e:028e` → `M + Home (3 s)`, `054c:09cc` → `usbcore.quirks=057e:2009:i` workaround or `View (-) + Menu (+) (2–3 s)`, `057e:2009` `bcdDevice=0020` → `hid_nintendo` / Steam Input lock-in note); `supernova-gui` passes live `probe_usbc_env()` only on disconnect.
- Split `README.md` into **Linux Wired USB-C Mode Fallback (`057e:2009` -> `054c:09cc` -> `3537:100e`)** (2.4 GHz dongle OOTB, kernel cmdline persistence, `blacklist` vs `install /bin/true`, Switch Pro trade-off, Steam Input `60-steam-input.rules` note, rollback, and an OS-neutral `<details>` USB 2.0 §9.6.2 / §9.2.7 + USB-IF USBCV Chapter 9 report) and **USB-C Cable Quality & Firmware Updates** (brand-neutral guidance).
- Bumped workspace version and Arch Linux packaging metadata (`packaging/PKGBUILD`, `packaging/.SRCINFO`) to `0.3.2`.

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
