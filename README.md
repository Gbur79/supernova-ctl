# supernova-ctl

<img width="1444" height="802" alt="image" src="https://github.com/user-attachments/assets/bff18a31-24f9-4030-ac21-fcc7cc1b2cbf" />
<img width="1284" height="862" alt="image" src="https://github.com/user-attachments/assets/63f07500-8859-47cc-ae42-5e9855394189" />

Linux configurator (CLI + ZERO-GL GUI + Multi-SNI tray) for the **GameSir Super Nova (T4NPro)** controller over USB-C (`3537:100e`) and the 2.4 GHz dongle (`3537:103e`).

> Unofficial community project. Not affiliated with or endorsed by GameSir.

## Why `supernova-ctl` vs GameSir Connect (Windows)?

- **Native Linux, zero Windows/Wine/VM:** non-root `/dev/hidraw*` via `udev` `uaccess`, Wayland & X11 support, and event-driven `inotify` hotplug.
- **ZERO-GL & tiny footprint:** pure Rust + Slint software renderer + `tiny-skia` — stripped release binaries (`~17 MB` GUI, `~2.4 MB` tray, `~850 KB` CLI) with zero OpenGL/Vulkan/EGL/GBM dependencies.
- **Multi-controller fleet & Batch Sync:** persistent MAC-keyed aliases, slots, and colors (`fleet`), selective `fleet sync`, color-coded folder tabs, and Multi-SNI tray icons (one live battery/status icon per connected pad).
- **Safer writes & explicit persistence:** atomic RMW with automatic rollback on mismatch, descriptor/device-type & firmware write gates, JSON backup/diff/restore, and explicit RAM-only edits vs flash save (`0x08/03`).
- **Scriptable & transparent:** full CLI parity with `--json` output and a read-only raw `0x0A/0x03` HID inspector with byte diffs.

## Workspace Layout

- `crates/supernova-core` — HID protocol codec, snapshot/diff/backup engine, fleet registry & Batch Sync, `inotify` hotplug watcher, IPC coexistence (`supernova-gui.sock`, `flock`), and atomic RMW + rollback.
- `crates/supernova-cli` — `supernova-ctl` CLI for inspection, raw monitoring, backups, fleet management, and verified writes (`--json`).
- `crates/supernova-gui` — ZERO-GL desktop UI (`Slint` software renderer + `tiny-skia`) with color-coded controller tabs and auto-start of `supernova-tray` (skip with `--no-tray`).
- `crates/supernova-tray` — ZERO-GL StatusNotifierItem daemon (`ksni`) with per-pad battery/mode icons, low-battery D-Bus alerts, adaptive polling, and RAM-only quick actions.
- `udev/70-gamesir-supernova.rules` — non-root `/dev/hidraw*` permissions (`TAG+="uaccess"`) and 2.4 GHz dongle autosuspend workaround.
- `assets/` — desktop entries, SVG icon, and built-in controller artwork (see `assets/PAD_TEMPLATE_CONTRACT.md` for optional local override).

## Features (T4NPro Real Wire Protocol)

- **1. Buttons:** 3-zone HUD, remapping (`0x05/0x01–02`), Turbo (`0..30 Hz`), D-pad/hardware layout (`0x09/0x01`, `ABXY ↔ BAYX`), and `L4`/`R4` macros (`0x01/0x01–02`). USB protocol mode (`Switch ↔ XInput ↔ DS4`) is hardware-only (`View (-) + Menu (+)` for `2–3 s`).
- **2. Sticks:** 1:1 `tiny-skia` ping-pong radar, circularity KPI, deadzones (`0x02/0x01–02`), interactive curve, and advanced options.
- **3. Triggers:** 60 Hz trigger gauges, deadzones, software hair trigger (`0x03/0x01–02`), and response curve.
- **4. Motion:** live IMU waveform (`°/s` & `g`, RHS `X=Right / Y=Fwd / Z=Up`, `med3` `accel_x` glitch filter), host-side per-MAC gyroscope bias auto-zero (`supernova-ctl motion bias show|measure|clear`), and gyroscope mapping/curve settings (`0x04/0x01–04`).
- **5. Power & RGB:** grip/trigger vibration (`0x06/0x01–02`) with safe test pulse and 4-zone `WireHue` RGB (`0x07/0x01–04`).
- **6. Tester & Backups:** live `0x0A/0x03` (`125 Hz`) frame inspector, MAC/FW identity, and JSON backup/diff/restore (`Save to Pad: 0x08/03`).

## Setup & Build

### 1. udev Rule (Non-Root HID Access)

```bash
sudo install -m 0644 udev/70-gamesir-supernova.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=hidraw
```

Reconnect the controller or dongle afterwards.

### 2. Build, Verify & Install

```bash
./dev-tools/verify-rust.sh --zero-gl --deny
cargo build --release --locked -p supernova-gui -p supernova-cli -p supernova-tray
./dev-tools/verify-rust.sh --zero-gl --release-strip
./dev-tools/install-local.sh --desktop-shortcut --autostart
```

Preview without hardware (or skip background tray autostart):

```bash
./target/release/supernova-gui --demo
./target/release/supernova-gui --no-tray
```

## USB-C Cable & Firmware Update Warning

- **Cable sensitivity:** GameSir Super Nova controllers are sensitive to marginal USB-C cables — even the bundled cable can produce `error -71` / `EPROTO` on Linux (`xhci_hcd`) or `VID_0000` / `0xc0000011` enumeration errors on Windows.
- **Firmware updates (critical):** before updating controller firmware in the official *GameSir Connect* app (Windows), use only a proven, stable, well-shielded USB data cable to avoid dropping the link mid-flash.
- **Verified example & why it matters:** a thick, braided **Amazon Basics USB-A → USB-C USB 3.1 Gen1 (3 m, 15W)** cable passed full re-enumeration cleanly on both Linux and Windows. Shielding, thick `VBUS`/`GND` power conductors, and a snug USB-C plug are the deciding factors — because the controller enumerates as **USB Full-Speed (`12 Mbps`)**, any solid shielded USB 2.0 or 3.x data cable has plenty of bandwidth for full 1000 Hz input polling (do not confuse input polling with the `125 Hz` `0x0A/0x03` config/telemetry stream).
- **Mode switching:** holding `View (-) + Menu (+)` for `2–3 s` forces a USB re-enumeration. If a wired cable drops or ignores the combo, try a better shielded cable or switch modes via the 2.4 GHz dongle (`3537:103e`).

## Self-Update

Check, configure, or install verified GitHub Release updates from the CLI:

```bash
supernova-ctl update check [--json] [--refresh]
supernova-ctl update install [--dry-run] [--json]
supernova-ctl update auto-check on|off [--json]
```

- **GUI & tray:** the GUI header shows `App vX.Y.Z` (or `▲ vX.Y.Z` when an update is available) with a dismissible `34px` banner and an Update Modal; `supernova-tray` adds an `Update available: vX.Y.Z` menu entry that opens or raises `supernova-gui` without blocking the SNI thread. Both share the 6-hour cache and `auto_check` preference from `supernova-core::update`.
- **Opt-out:** set `SUPERNOVA_NO_UPDATE_CHECK=1` (also accepts `true`/`yes`) or run `supernova-ctl update auto-check off`.
- **Safety & preserved state:** downloads are restricted to allowlisted GitHub release endpoints, verified against `SHA256SUMS`, validated for flat GNU tar layout, `ldd` `ZERO-GL` linkage, and `--version` parity across all 3 binaries, then swapped atomically with rollback on failure. User data is preserved:
  - `$XDG_CONFIG_HOME/supernova-ctl/fleet.json`
  - `$XDG_STATE_HOME/supernova-ctl/backups/`

## License

Project source code is licensed under the [MIT License](LICENSE). GUI/tray binaries link [Slint](https://slint.dev/), which is dual/triple-licensed under `GPL-3.0-only OR LicenseRef-Slint-Royalty-free-2.0 OR LicenseRef-Slint-Software-3.0`.
