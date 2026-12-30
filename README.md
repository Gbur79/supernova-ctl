# supernova-ctl

<img width="1442" height="890" alt="image" src="https://github.com/user-attachments/assets/00ca4301-ecec-42a4-b66f-d020dc71a103" />
<img width="1444" height="892" alt="image" src="https://github.com/user-attachments/assets/7b1f441f-c075-4bc0-b3e3-a630514ea430" />

Linux configurator (CLI + ZERO-GL GUI + Multi-SNI tray) for the **GameSir Super Nova (T4NPro)** controller over USB-C (`3537:100e`) and the 2.4 GHz dongle (`3537:103e`).

> Unofficial community project. Not affiliated with or endorsed by GameSir.

## Why `supernova-ctl` vs GameSir Connect (Windows)?

- **Native Linux, zero Windows/Wine/VM:** non-root `/dev/hidraw*` via `udev` `uaccess`, Wayland & X11 support, and event-driven `inotify` hotplug.
- **ZERO-GL & tiny footprint:** pure Rust + Slint software renderer + `tiny-skia` — stripped release binaries (`~17 MB` GUI, `~2.4 MB` tray, `~850 KB` CLI) with zero OpenGL/Vulkan/EGL/GBM dependencies.
- **Multi-controller fleet & Batch Sync:** persistent MAC-keyed aliases, slots, and colors (`fleet`), selective `fleet sync`, color-coded folder tabs, and Multi-SNI tray icons (one live battery/status icon per connected pad).
- **Safer writes & explicit persistence:** atomic RMW with automatic rollback on mismatch, descriptor/device-type & firmware write gates, JSON backup/diff/restore, and explicit RAM-only edits vs flash save (`0x08/03`).
- **Scriptable & transparent:** full CLI parity with `--json` output and a read-only raw `0x0A/0x03` HID inspector with byte diffs.

## Workspace Layout

- `crates/supernova-core` — HID protocol codec, snapshot/diff/backup engine, fleet registry (serialized via `.fleet.json.lock` `flock`) & Batch Sync, `inotify` hotplug watcher, IPC coexistence (`supernova-gui.sock`, per-device `flock`), read-only diagnostics (`usb_topology`, `latency`, `calibration`, `fw_intel`), opt-in RAM-only `profiles`, and atomic RMW + rollback.
- `crates/supernova-cli` — `supernova-ctl` CLI for inspection (`info --allow-cached`, `fleet list`/`status` cached IPC fallback when the GUI holds the pad), raw monitoring, backups, fleet management, and verified writes (`--json`).
- `crates/supernova-gui` — ZERO-GL desktop UI (`Slint` software renderer + `tiny-skia`) with color-coded controller tabs, 60 s live-stream battery heartbeat, and auto-start of `supernova-tray` (skip with `--no-tray`).
- `crates/supernova-tray` — ZERO-GL StatusNotifierItem daemon (`ksni`) with confidence-gated per-pad battery/mode icons (excludes unmatched `045e:028e` / `054c:09cc` pads), `x360_generic` recovery hints, low-battery D-Bus alerts, 1-op adaptive polling, and RAM-only quick actions.
- `udev/70-gamesir-supernova.rules` — non-root `/dev/hidraw*` permissions (`TAG+="uaccess"`) and 2.4 GHz dongle autosuspend workaround.
- `assets/` — desktop entries, SVG icon, and built-in controller artwork (see `assets/PAD_TEMPLATE_CONTRACT.md` for optional local override).

## Features (T4NPro Real Wire Protocol)

- **1. Buttons:** 3-zone HUD, remapping (`0x05/0x01–02`), Turbo (`0..30 Hz`), D-pad/hardware layout (`0x09/0x01`, `ABXY ↔ BAYX`), and `L4`/`R4` macros (`0x01/0x01–02`). USB protocol mode (`Switch ↔ XInput ↔ DS4`) is hardware-only (`View (-) + Menu (+)` for `2–3 s`).
- **2. Sticks:** 1:1 `tiny-skia` ping-pong radar, circularity KPI, deadzones (`0x02/0x01–02`), interactive curve, and advanced options.
- **3. Triggers:** 60 Hz trigger gauges, deadzones, software hair trigger (`0x03/0x01–02`), and response curve.
- **4. Motion:** live IMU waveform (`°/s` & `g`, fixed `X`/`Y`/`Z` axis palette, RHS `X=Right / Y=Fwd / Z=Up`, `med3` `accel_x` glitch filter), host-side per-MAC gyroscope bias auto-zero (`supernova-ctl motion bias show|measure|clear`), and gyroscope mapping/curve settings (`0x04/0x01–04`).
- **5. Power & RGB:** grip/trigger vibration (`0x06/0x01–02`) with safe test pulse and 4-zone `WireHue` RGB (`0x07/0x01–04`).
- **6. Tester & Backups:** live `0x0A/0x03` (`125 Hz`) frame inspector, MAC/FW identity, and JSON backup/diff/restore (`Save to Pad: 0x08/03`). When the GUI holds a live tab, `supernova-ctl fleet list`/`status` automatically fall back to cached IPC telemetry and `supernova-ctl info --allow-cached` opts in to cached identity/battery reads.
- **7. Overview:** ZERO-GL bento diagnostic dashboard (`ScrollView` inside a `1440×860` unified envelope) combining dynamic 1:1 HiDPI `Rgb8Pixel` dual stick radars, zero-alloc O(1) active `0x0A/0x03` polling/delay/jitter/sample KPIs with `Link Quality` grading (`EXCELLENT`/`FAIR`/`SPIKES`) and anomaly counters (`miss`/`burst`/`tail`), RAM-only `Pin Baseline` A/B transport comparison, read-only `sysfs` USB/HID metadata with hub-hop & `power=auto` autosuspend warnings (explicitly separating USB EP cap, `0x0A/0x03` stream, and `evdev` `doctor latency`), layout/trigger/rumble overview, and raw axis/IMU readouts.

## Diagnostics & Gaming Profiles (CLI)

All `doctor` commands are strictly read-only (never open `/dev/hidraw*` for foreign VID/PIDs and never grab `evdev`):

```bash
supernova-ctl doctor usb [--json] [--logs] [--no-redact]
supernova-ctl doctor latency [--duration <1..=60>] [--event <eventN>] [--json]
supernova-ctl doctor calibration [--stick <left|right|both>] [--duration <1..=60>] [--rest-secs <0..=30>] [--event <eventN>] [--json]
supernova-ctl doctor firmware [--current-fw <Vx.y.z>] [--current-dongle-fw <HEX>] [--with-usb] [--logs] [--json]
```

Opt-in, foreground-only **Gaming Profiles** (configured via `$XDG_CONFIG_HOME/supernova-ctl/profiles.json`, format `supernova-profiles/1`):

```bash
supernova-ctl profile list [--json]
supernova-ctl profile match [--json]
supernova-ctl profile watch [--interval <2..=3>] [--once] [--json]
```

`profile watch` matches `/proc/<pid>/cmdline` strictly for `uid == geteuid()` (never logs raw command lines), yields immediately when `HidLock` is busy, applies profiles **strictly RAM-only** (never emits `SaveConfigPage` `0x08/0x03`), and restores the captured baseline RAM state on game exit or `SIGINT`/`SIGTERM`.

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

## Linux Wired USB-C Mode Fallback (`057e:2009` -> `054c:09cc` -> `3537:100e`)

> **Zero-config alternative:** the **2.4 GHz dongle (`3537:103e`) works out-of-the-box** with no kernel command-line or `modprobe.d` changes. The steps below apply only if you want **wired USB-C** (`3537:100e`) to enumerate cleanly after switching back from the dongle or Switch mode.

On wired USB-C plug-in, the GameSir Super Nova (`T4NPro`) initially enumerates as **`057e:2009`** (`bcdUSB=2.00`, `bcdDevice=0020`) for a ~1.05 s host auto-detection window before switching to **`3537:100e`** (XInput + `0xFFA0`). Two separate host interactions prevent that transition on Linux:

1. **Kernel `DEVICE_QUALIFIER` probe (`057e:2009` -> `054c:09cc` fallback):** Linux requests `GET_DESCRIPTOR(DEVICE_QUALIFIER, 0x0600)` on `bcdUSB=2.00` devices. The controller's `057e:2009` boot-probe fails to return a clean `STALL`, stalls for ~5 s on retry, disconnects, and falls back to DS4 mode (`054c:09cc`). That is why `View (-) + Menu (+)` mode switching can appear unresponsive on wired USB-C even with a good cable.
2. **Switch Pro handshake lock-in (`hid_nintendo` / Steam Input):** once `057e:2009` enumerates cleanly, `hid_nintendo` immediately sends Switch Pro handshake packets, locking the controller in `057e:2009`. Note that `60-steam-input.rules` also grants `uaccess` on `057e:2009`, so Steam Input / SDL HIDAPI may send a userspace handshake even when `hid_nintendo` is not loaded.

Run the read-only diagnostics command first to inspect your current state:

```bash
supernova-ctl doctor usb
```

### Persistent Workaround (Two Steps)

1. **Skip `DEVICE_QUALIFIER` for `057e:2009` on the kernel command line** (required because `usbcore` is built in on most Arch/EndeavourOS kernels; do **not** use `tmpfiles.d` to overwrite `/sys/module/usbcore/parameters/quirks`):
   - **systemd-boot / dracut:** append `usbcore.quirks=057e:2009:i` to `/etc/kernel/cmdline` and run `sudo reinstall-kernels`.
   - **GRUB:** append `usbcore.quirks=057e:2009:i` to `GRUB_CMDLINE_LINUX_DEFAULT` in `/etc/default/grub` and run `sudo grub-mkconfig -o /boot/grub/grub.cfg`.
   - *(Temporary runtime test only — check `cat /sys/module/usbcore/parameters/quirks` first so you preserve existing entries):* `echo '057e:2009:i' | sudo tee /sys/module/usbcore/parameters/quirks`.
2. **Prevent `hid_nintendo` from auto-binding to `057e:2009`:**
   - Create `/etc/modprobe.d/99-gamesir-no-nintendo.conf` with `blacklist hid_nintendo` (allows manual `sudo modprobe hid_nintendo` when needed) — or `install hid_nintendo /bin/true` if `udev` still triggers automatic loading on hotplug.
   - **Trade-off for genuine Nintendo Switch Pro owners:** disabling `hid_nintendo` affects authentic Nintendo Switch Pro controllers (`bcdDevice` `0200`/`0210`) too. If you own both, prefer the 2.4 GHz dongle (`3537:103e`) for the Super Nova.
   - **Steam Input note:** if Steam is running in the background during USB-C plug-in and `057e:2009` (`bcdDevice=0020`) remains locked even with `hid_nintendo` unloaded, Steam's `60-steam-input.rules` `uaccess` grant is likely completing the handshake from userspace. An optional guard can scope `057e:2009` permissions by `ATTRS{bcdDevice}!="0020"` or connect via the 2.4 GHz dongle.

### Rollback

```bash
sudo rm -f /etc/modprobe.d/99-gamesir-no-nintendo.conf
# Remove usbcore.quirks=057e:2009:i from your kernel command line and rebuild boot entries.
```

<details>
<summary>Upstream firmware bug report (OS-neutral, USB 2.0 §9.6.2 / §9.2.7)</summary>

- **Summary:** During initial wired USB enumeration, the device exposes `VID 0x057E / PID 0x2009` (`bcdUSB = 0x0200`, `bcdDevice = 0x0020`).
- **Observed violation:** When the host issues `GET_DESCRIPTOR(DEVICE_QUALIFIER, wValue = 0x0600, wLength = 10)` per **USB 2.0 §9.6.2**, the endpoint fails with a bus transaction error instead of returning a Request Error (`STALL` handshake, **USB 2.0 §9.2.7**), and stops responding to retries for ~5.3 s before disconnecting and re-enumerating as `054C:09CC`. (By contrast, the `054C:09CC` personality responds with a clean `STALL` in ~0.2 ms.)
- **Expected behavior:** Return a clean `STALL` on `GET_DESCRIPTOR(DEVICE_QUALIFIER)` when operating as a Full-Speed-only device (passing **USB-IF USBCV Chapter 9** tests), so the ~1.05 s host auto-detection window completes reliably.

</details>

## USB-C Cable Quality & Firmware Updates

- **Real cable sensitivity:** marginal or unshielded USB-C cables and noisy front-panel hubs can cause genuine bus drops and `VID_0000` enumeration errors on wired connections — separate from the `057e:2009` firmware quirk above.
- **Firmware updates (critical):** before updating controller firmware in the official *GameSir Connect* app, use a **short, well-shielded USB data cable connected directly to a rear motherboard port** to avoid dropping the link mid-flash.
- **Bandwidth note:** the controller enumerates as **USB Full-Speed (`12 Mbps`)**, so any solid shielded USB 2.0 or 3.x data cable has ample bandwidth for full `1000 Hz` input polling (distinct from the `125 Hz` `0x0A/0x03` config/telemetry stream).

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
