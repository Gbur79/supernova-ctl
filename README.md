# supernova-ctl

Linux configurator (CLI + ZERO-GL GUI + SNI tray) for the **GameSir Super Nova (T4NPro)** controller over USB-C (`3537:100e`) and the 2.4 GHz dongle (`3537:103e`).

> Unofficial community project. Not affiliated with or endorsed by GameSir.

## Workspace Layout

- `crates/supernova-core` — safe HID protocol codec, snapshot/diff/backup engine, IPC coexistence (`supernova-gui.sock`, `flock`), descriptor & device-type guards, atomic RMW + rollback.
- `crates/supernova-cli` — command-line tool (`supernova-ctl`) for inspection, read-only monitoring, backups, and verified configuration writes (`--json`).
- `crates/supernova-gui` — lightweight ZERO-GL desktop UI (`Slint` software renderer + `tiny-skia`, `~40 MiB RSS` live/demo, zero OpenGL/Vulkan/EGL/GBM dependencies; auto-starts `supernova-tray` on primary launch unless `--no-tray` is passed).
- `crates/supernova-tray` — ultra-light ZERO-GL StatusNotifierItem tray daemon (`ksni`, `< 8 MiB RSS`) with dynamic ARGB32 battery icon, low-battery D-Bus alerts, adaptive polling, and RAM-only quick actions (`Save to Pad 0x08/03` persists explicitly).
- `udev/70-gamesir-supernova.rules` — non-root `/dev/hidraw*` permissions (`TAG+="uaccess"`) and USB autosuspend workaround for the 2.4 GHz dongle.
- `assets/` — desktop entries (`supernova-gui.desktop`, `supernova-tray.desktop`), SVG icon, and built-in controller artwork (see `assets/PAD_TEMPLATE_CONTRACT.md` for optional local override).

## Features (T4NPro Real Wire Protocol)

- **1. Buttons:** 3-zone HUD with live state rings & stick reticles, remapping (`0x05/0x01–02`), Turbo (`0..30 Hz`), D-pad/hardware layout (`0x09/0x01`, `ABXY ↔ BAYX`), and `L4`/`R4` macros (`0x01/0x01–02`).
  - Note: USB protocol mode (`Switch ↔ XInput ↔ DS4`) is hardware-only — hold `View (-) + Menu (+)` for `2–3 s`.
- **2. Sticks:** 1:1 `tiny-skia` ping-pong radar, circularity error KPI, deadzones (`0x02/0x01–02`), interactive response curve, and collapsible advanced options.
- **3. Triggers:** direct 60 Hz trigger gauges, deadzones, software hair trigger (`0x03/0x01–02`), and response curve.
- **4. Motion:** stacked live IMU waveform (`<= 760×300`) and gyroscope mapping/curve settings (`0x04/0x01–04`).
- **5. Power & RGB:** grip/trigger vibration (`0x06/0x01–02`) with safe `300 ms` test pulse and 4-zone exact `WireHue` RGB editor (`0x07/0x01–04`).
- **6. Tester & Backups:** live `0x0A/0x03` (`125 Hz`) frame inspector, MAC/FW identity, and JSON backup/diff/restore (`Save to Pad: 0x08/03`).

## Setup & Build

### 1. udev Rule (Non-Root HID Access)

```bash
sudo install -m 0644 udev/70-gamesir-supernova.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=hidraw
```

Reconnect the controller or dongle afterwards.

### 2. Build & Test

```bash
cargo test --workspace
cargo build --release -p supernova-gui -p supernova-cli -p supernova-tray
```

Local XDG installation (with optional desktop shortcut and tray autostart):

```bash
./dev-tools/install-local.sh --desktop-shortcut --autostart
```

Preview the GUI without hardware (or skip auto-starting the background tray with `--no-tray`):

```bash
./target/release/supernova-gui --demo
./target/release/supernova-gui --no-tray
```

### 3. Verify ZERO-GL & Packaging

```bash
for b in supernova-ctl supernova-gui supernova-tray; do
    ldd "./target/release/$b" | grep -iE 'libGL|libEGL|libvulkan|libgbm|libdrm' && echo "FAIL: $b" || echo "PASS: ZERO-GL ($b)"
done
namcap packaging/PKGBUILD
```
