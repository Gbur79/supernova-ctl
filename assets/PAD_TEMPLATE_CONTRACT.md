# Controller Template Contract (`pad_base.png`)

`supernova-gui` renders a static controller silhouette as the base layer of **`1. Buttons`** and composites live, interactive `.slint` overlays (buttons, D-pad, `L3`/`R3` thumbsticks, `L4`/`R4` paddles) on top using normalized coordinates.

## 1. Built-in Asset & Branding Rules
- **Source artwork:** Resized cleanly from owner's high-resolution transparent render (`2500×1600` RGBA) via Lanczos + centered padding into **`2000×1280` RGBA PNG** (`1.9 MiB`, SHA-256 `cdbf9657a23fdcf40a6e5189a87a82dae392531122aaf9518c01faaa445b1a23`).
- **Rendered PNG:** `assets/pad_base.png` (`2000×1280`, aspect ratio `25:16`, transparent RGBA PNG).
- **Runtime display:** Downscaled on CPU via a 2-stage box/area filter to `1:1` physical `Rgb8Pixel` (`<= 880 px` wide) on a debounced resize (`~100 ms`) to bypass nearest-neighbor `row.truncate()` in `i-slint-renderer-software`.
- **Branding:** Uses the owner's crisp vector **G 79** pixel mark (`#8D7DC2` / `#1993D1`) inside the center faceplate. Background outside the controller silhouette stays **100% transparent** (composited onto `#0B131E` during downscale). Do **not** include trademarked GameSir graphic logos.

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

## 3. Normalized Overlay Anchor Table (`0.0..=1.0` of `2000×1280`)

| Control | Center `(x, y)` | Reference px `(2000×1280)` | Overlay Notes |
|---|---|---|---|
| `LT` (`0x05`) | `(0.274, 0.088)` | `(548, 113)` | Shoulder trigger + live analog pressure bar above |
| `LB` (`0x04`) | `(0.292, 0.132)` | `(584, 169)` | Curved bumper |
| `RT` (`0x08`) | `(0.726, 0.088)` | `(1452, 113)` | Shoulder trigger + live analog pressure bar above |
| `RB` (`0x07`) | `(0.708, 0.132)` | `(1416, 169)` | Curved bumper |
| `LS / L3` (`0x06`) | `(0.271, 0.352)` | `(542, 451)` | Movable stick cap |
| `D-Pad Up` (`0x0e`) | `(0.392, 0.461)` | `(784, 590)` | Cross arm |
| `D-Pad Down` (`0x0f`) | `(0.392, 0.590)` | `(784, 755)` | Cross arm |
| `D-Pad Left` (`0x0c`) | `(0.350, 0.525)` | `(700, 672)` | Cross arm |
| `D-Pad Right` (`0x0d`) | `(0.434, 0.525)` | `(868, 672)` | Cross arm |
| `RS / R3` (`0x09`) | `(0.602, 0.528)` | `(1204, 676)` | Movable stick cap |
| `Face Top` (`Y`/`X`) | `(0.713, 0.271)` | `(1426, 347)` | Flips with `0x09/0x01` layout |
| `Face Bottom` (`A`/`B`) | `(0.713, 0.443)` | `(1426, 567)` | Flips with `0x09/0x01` layout |
| `Face Left` (`X`/`Y`) | `(0.657, 0.357)` | `(1314, 457)` | Flips with `0x09/0x01` layout |
| `Face Right` (`B`/`A`) | `(0.766, 0.356)` | `(1532, 456)` | Flips with `0x09/0x01` layout |
| `View (-)` (`0x0a`) | `(0.422, 0.229)` | `(844, 293)` | Hardware mode chord (`View+Menu 2–3 s`) |
| `G 79 Logo` | `(0.500, 0.230)` | `(1000, 294)` | Center faceplate pixel emblem |
| `Menu (+)` (`0x0b`) | `(0.577, 0.229)` | `(1154, 293)` | Hardware mode chord (`View+Menu 2–3 s`) |
| `Capture` (`0x2d`) | `(0.447, 0.307)` | `(894, 393)` | Left-center utility pill |
| `L4` (`0x24`) | `(0.295, 0.748)` | `(590, 957)` | Tucked rear inner paddle (macro slot) |
| `R4` (`0x25`) | `(0.705, 0.748)` | `(1410, 957)` | Tucked rear inner paddle (macro slot) |
