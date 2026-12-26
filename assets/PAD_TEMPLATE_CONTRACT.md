# Controller Template Contract (`pad_base.png`)

`supernova-gui` renders a static controller silhouette as the base layer of **`1. Buttons`** and composites live, interactive `.slint` overlays (buttons, D-pad, `L3`/`R3` thumbsticks, `L4`/`R4` paddles) on top using normalized coordinates.

## 1. Built-in Asset & Branding Rules
- **Source artwork:** Normalized from owner's approved CAD blueprint line-art render (Option B, `#0B131E` background extracted cleanly to `RGBA alpha=0` with background unmixing and zero dark halo, `-alpha background -trim +repage -resize 1760x1080 -gravity center -extent 2000x1280 -strip`), then downscaled for binary/RAM efficiency (`-background none -filter Catrom -resize 1000x640 -strip -define png:compression-level=9 -define png:compression-filter=1 PNG32:`) into **`1000×640` PNG32 RGBA** (`594 KiB`, `608281` bytes, SHA-256 `69e22990bf7994377c0786ddac04f07dd541cf732ae94368aeac0c3c232cad7e`).
- **Rendered PNG:** `assets/pad_base.png` (`1000×640`, exact aspect ratio `25:16`, transparent RGBA PNG, `%[opaque]=False`).
- **Runtime display:** Downscaled on CPU via a 2-stage box/area filter to `1:1` physical `Rgb8Pixel` (`<= 880 px` wide) on a debounced resize (`~100 ms`) to bypass nearest-neighbor `row.truncate()` in `i-slint-renderer-software`.
- **Layout & Branding:** Clean CAD blueprint silhouette matching the Super Nova hardware layout: top utility row `View (-)` / empty `Home` ring / `Menu (+)`, two lower pill buttons (`Capture` left, secondary utility pill right), 4 vertical player LEDs, `M` pill button below LEDs, and diagonal grip light strips. Background outside the line-art stays **100% transparent** (composited onto `#0B131E` during downscale). Do **not** include trademarked GameSir graphic logos.

## 2. Optional User Override
Users may replace the base artwork locally without rebuilding by placing a PNG at:

```text
$XDG_CONFIG_HOME/supernova-ctl/pad_base.png
```

(Falls back to `~/.config/supernova-ctl/pad_base.png` when `XDG_CONFIG_HOME` is unset.)

### Security & Validation Limits (Fail-Closed)
1. Must be a regular file (symlinks rejected via `symlink_metadata` check).
2. File size must be `<= 4 MiB` (`4 194 304` bytes).
3. Valid PNG signature + `IHDR` header checked **before** decoding.
4. Dimensions must satisfy `64 <= width <= 4096` and `64 <= height <= 4096`.
5. Any failed check falls back silently to the built-in `pad_base.png` and records a concise warning in the status bar.

## 3. Normalized Overlay Anchor Table (`0.0..=1.0`; reference px shown at `2000×1280` calibration master)

| Control | Center `(x, y)` | Reference px `(2000×1280)` | Overlay Notes |
|---|---|---|---|
| `LT` (`0x05`) | `(0.312, 0.090)` | `(624, 115)` | Shoulder trigger + live analog pressure bar above |
| `LB` (`0x04`) | `(0.242, 0.150)` | `(484, 192)` | Curved bumper |
| `RT` (`0x08`) | `(0.688, 0.090)` | `(1376, 115)` | Shoulder trigger + live analog pressure bar above |
| `RB` (`0x07`) | `(0.758, 0.150)` | `(1516, 192)` | Curved bumper |
| `LS / L3` (`0x06`) | `(0.281, 0.321)` | `(562, 411)` | Movable stick cap |
| `D-Pad Up` (`0x0e`) | `(0.385, 0.456)` | `(770, 584)` | Cross arm |
| `D-Pad Down` (`0x0f`) | `(0.385, 0.592)` | `(770, 758)` | Cross arm |
| `D-Pad Left` (`0x0c`) | `(0.343, 0.523)` | `(686, 669)` | Cross arm |
| `D-Pad Right` (`0x0d`) | `(0.427, 0.523)` | `(854, 669)` | Cross arm |
| `RS / R3` (`0x09`) | `(0.612, 0.516)` | `(1224, 660)` | Movable stick cap |
| `Face Top` (`Y`/`X`) | `(0.718, 0.239)` | `(1436, 306)` | Flips with `0x09/0x01` layout |
| `Face Bottom` (`A`/`B`) | `(0.718, 0.410)` | `(1436, 525)` | Flips with `0x09/0x01` layout |
| `Face Left` (`X`/`Y`) | `(0.664, 0.325)` | `(1328, 416)` | Flips with `0x09/0x01` layout |
| `Face Right` (`B`/`A`) | `(0.773, 0.325)` | `(1546, 416)` | Flips with `0x09/0x01` layout |
| `View (-)` (`0x0a`) | `(0.410, 0.224)` | `(820, 287)` | Hardware mode chord (`View+Menu 2–3 s`) |
| `Home` (empty ring) | `(0.500, 0.220)` | `(1000, 282)` | Center unbranded empty Home ring |
| `Menu (+)` (`0x0b`) | `(0.589, 0.224)` | `(1178, 287)` | Hardware mode chord (`View+Menu 2–3 s`) |
| `Capture` (`0x2d`) | `(0.437, 0.324)` | `(874, 415)` | Left-center utility pill below `-` |
| `Utility Pill (R)` | `(0.562, 0.324)` | `(1124, 415)` | Right-center utility pill below `+` |
| `4 Vertical LEDs` | `(0.499, 0.545)` | `(998, 698)` | Center player-indicator LED stack |
| `M` button | `(0.499, 0.616)` | `(998, 788)` | Center lower mode pill button |
| `L4` (`0x24`) | `(0.240, 0.760)` | `(480, 973)` | Rear inner left paddle (macro slot) |
| `R4` (`0x25`) | `(0.760, 0.760)` | `(1520, 973)` | Rear inner right paddle (macro slot) |
