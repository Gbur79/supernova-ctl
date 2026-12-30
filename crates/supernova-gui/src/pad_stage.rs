//! Two-layer `tiny-skia` renderer for the `1. Buttons` 3-Zone Split HUD (`ZERO-GL`, `1:1 Rgb8Pixel`).
//!
//! Static layer caches the area-downscaled `pad_base.png` composited onto `#0B131E` plus subtle
//! blueprint leader lines (`y_port(i) = (i + 0.5) / 5.0`) connecting hardware anchors to the
//! 5-slot Left/Right perimeter rails. Dynamic layer copies the static cache and draws crisp
//! non-colliding state rings (`Pressed = green halo`, `Selected = white`, `Macro = purple`,
//! `Remap = amber`, `Off = red`) plus live `L3`/`R3` thumbstick reticles.

use std::collections::BTreeMap;

use slint::{Image, Rgb8Pixel, SharedPixelBuffer};
use supernova_core::model::{KEY_L4, KEY_R4, KeyMapping, LiveState, MacroStep};
use tiny_skia::{
    Color, FillRule, GradientStop, LineCap, LineJoin, Paint, PathBuilder, Pixmap, Point,
    RadialGradient, SpreadMode, Stroke, Transform,
};

use crate::render::BLUEPRINT_BG_RGB;
use crate::render::{PingPongRgbCanvas, sanitize_f32};
use crate::ui_helpers::{is_button_pressed, key_overlay_kind};

/// Electric green actuation ring/bar RGB (`Theme.actuation-emerald: #22E58A`).
pub const ACTUATION_EMERALD_RGB: [u8; 3] = [0x22, 0xE5, 0x8A];

/// Anchor definition for the 3-zone HUD stage (normalized `0.0..=1.0` of `2000×1280`).
#[derive(Debug, Clone, Copy)]
pub struct HudAnchor {
    pub id: u8,
    pub x: f32,
    pub y: f32,
    pub radius_w: f32, // fraction of stage width
    pub rail: RailPort,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RailPort {
    None,
    Left(u8),  // slot 0..4 -> y = (slot + 0.5) / 5
    Right(u8), // slot 0..4 -> y = (slot + 0.5) / 5
}

/// Calibrated pixel-accurate anchors verified against `assets/pad_base.png` (`2000×1280`).
pub const HUD_ANCHORS: &[HudAnchor] = &[
    // Left rail (slots 0..4: LT, LB, L3, D-PAD, L4)
    HudAnchor {
        id: 5,
        x: 0.312,
        y: 0.090,
        radius_w: 0.021,
        rail: RailPort::Left(0),
    }, // LT
    HudAnchor {
        id: 4,
        x: 0.242,
        y: 0.150,
        radius_w: 0.018,
        rail: RailPort::Left(1),
    }, // LB
    HudAnchor {
        id: 6,
        x: 0.281,
        y: 0.321,
        radius_w: 0.053,
        rail: RailPort::Left(2),
    }, // L3
    HudAnchor {
        id: 14,
        x: 0.385,
        y: 0.456,
        radius_w: 0.018,
        rail: RailPort::Left(3),
    }, // D-Pad Up (primary leader)
    HudAnchor {
        id: 15,
        x: 0.385,
        y: 0.592,
        radius_w: 0.018,
        rail: RailPort::None,
    }, // Down
    HudAnchor {
        id: 12,
        x: 0.343,
        y: 0.523,
        radius_w: 0.018,
        rail: RailPort::None,
    }, // Left
    HudAnchor {
        id: 13,
        x: 0.427,
        y: 0.523,
        radius_w: 0.018,
        rail: RailPort::None,
    }, // Right
    HudAnchor {
        id: KEY_L4,
        x: 0.240,
        y: 0.760,
        radius_w: 0.021,
        rail: RailPort::Left(4),
    }, // L4
    // Right rail (slots 0..4: RT, RB, ABXY, R3, R4)
    HudAnchor {
        id: 8,
        x: 0.688,
        y: 0.090,
        radius_w: 0.021,
        rail: RailPort::Right(0),
    }, // RT
    HudAnchor {
        id: 7,
        x: 0.758,
        y: 0.150,
        radius_w: 0.018,
        rail: RailPort::Right(1),
    }, // RB
    HudAnchor {
        id: 2,
        x: 0.718,
        y: 0.239,
        radius_w: 0.0285,
        rail: RailPort::None,
    }, // Face Top (Y/X)
    HudAnchor {
        id: 3,
        x: 0.664,
        y: 0.325,
        radius_w: 0.0285,
        rail: RailPort::None,
    }, // Face Left (X/Y)
    HudAnchor {
        id: 0,
        x: 0.773,
        y: 0.325,
        radius_w: 0.0285,
        rail: RailPort::Right(2),
    }, // Face Right (B/A — primary ABXY leader)
    HudAnchor {
        id: 1,
        x: 0.718,
        y: 0.410,
        radius_w: 0.0285,
        rail: RailPort::None,
    }, // Face Bottom (A/B)
    HudAnchor {
        id: 9,
        x: 0.612,
        y: 0.516,
        radius_w: 0.053,
        rail: RailPort::Right(3),
    }, // R3
    HudAnchor {
        id: KEY_R4,
        x: 0.760,
        y: 0.760,
        radius_w: 0.021,
        rail: RailPort::Right(4),
    }, // R4
    // Bottom utility strip (View, Capture, Menu)
    HudAnchor {
        id: 10,
        x: 0.410,
        y: 0.224,
        radius_w: 0.0185,
        rail: RailPort::None,
    }, // View (-)
    HudAnchor {
        id: 45,
        x: 0.437,
        y: 0.324,
        radius_w: 0.020,
        rail: RailPort::None,
    }, // Capture
    HudAnchor {
        id: 11,
        x: 0.589,
        y: 0.224,
        radius_w: 0.0185,
        rail: RailPort::None,
    }, // Menu (+)
];

/// Dynamic snapshot fed into `PadStageRenderer`.
#[derive(Debug, Clone, Copy)]
pub struct PadStageFrame {
    pub selected_id: u8,
    pub ls_x: f32,
    pub ls_y: f32,
    pub rs_x: f32,
    pub rs_y: f32,
    pub lt_norm: f32,
    pub rt_norm: f32,
}

/// Reusable 2-layer `tiny-skia` renderer for the 3-zone controller HUD.
pub struct PadStageRenderer {
    width: u32,
    height: u32,
    bg_pixmap: Pixmap,
    frame_pixmap: Pixmap,
    canvas: PingPongRgbCanvas,
}

impl PadStageRenderer {
    /// Builds a new renderer seeded from an area-downscaled opaque `Rgb8Pixel` controller buffer.
    #[must_use]
    pub fn new_from_rgb8(pad_rgb: &SharedPixelBuffer<Rgb8Pixel>) -> Option<Self> {
        let w = pad_rgb.width().max(1);
        let h = pad_rgb.height().max(1);
        let mut bg_pixmap = Pixmap::new(w, h)?;
        let frame_pixmap = Pixmap::new(w, h)?;

        // Seed static layer from opaque RGB8 pad image + blueprint base.
        let src = pad_rgb.as_slice();
        let dst = bg_pixmap.data_mut();
        for (s_px, d_px) in src.iter().zip(dst.as_chunks_mut::<4>().0.iter_mut()) {
            d_px[0] = s_px.r;
            d_px[1] = s_px.g;
            d_px[2] = s_px.b;
            d_px[3] = 0xFF;
        }

        // Draw subtle resting leader lines + tiny hardware anchor dots once into static cache.
        Self::draw_resting_guides(&mut bg_pixmap);

        let mut canvas = PingPongRgbCanvas::new(w, h);
        canvas.fill_both_from_rgba(bg_pixmap.data());

        Some(Self {
            width: w,
            height: h,
            bg_pixmap,
            frame_pixmap,
            canvas,
        })
    }

    #[cfg(test)]
    #[must_use]
    pub const fn size(&self) -> (u32, u32) {
        (self.width, self.height)
    }

    fn leader_path(w: f32, h: f32, anchor: &HudAnchor) -> Option<tiny_skia::Path> {
        let (is_left, slot) = match anchor.rail {
            RailPort::None => return None,
            RailPort::Left(s) => (true, s),
            RailPort::Right(s) => (false, s),
        };
        let ax = anchor.x * w;
        let ay = anchor.y * h;
        let py = ((f32::from(slot) + 0.5) / 5.0) * h;
        let px = if is_left { 0.0 } else { w };
        let dx_diag = (ay - py).abs() * 0.68 + 16.0;
        let elbow_x = if is_left {
            (ax - dx_diag).max(12.0)
        } else {
            (ax + dx_diag).min(w - 12.0)
        };
        let mut pb = PathBuilder::new();
        pb.move_to(ax, ay);
        pb.line_to(elbow_x, py);
        pb.line_to(px, py);
        pb.finish()
    }

    fn draw_resting_guides(pixmap: &mut Pixmap) {
        let w = pixmap.width() as f32;
        let h = pixmap.height() as f32;

        // Subtle center reticle behind sticks (keeps visual depth even when idle).
        let mut line_paint = Paint::default();
        line_paint.set_color_rgba8(0x78, 0xAF, 0xE6, 0x7A);
        let line_stroke = Stroke {
            width: 1.25,
            line_cap: LineCap::Round,
            line_join: LineJoin::Round,
            ..Stroke::default()
        };

        let mut dot_paint = Paint::default();
        dot_paint.set_color_rgba8(0x00, 0xD2, 0xFF, 0xB8);

        for a in HUD_ANCHORS {
            if let Some(path) = Self::leader_path(w, h, a) {
                pixmap.stroke_path(
                    &path,
                    &line_paint,
                    &line_stroke,
                    Transform::identity(),
                    None,
                );
            }
            if !matches!(a.id, 0..=3)
                && let Some(dot) = PathBuilder::from_circle(a.x * w, a.y * h, 2.2)
            {
                pixmap.fill_path(
                    &dot,
                    &dot_paint,
                    FillRule::Winding,
                    Transform::identity(),
                    None,
                );
            }
        }
    }

    fn draw_glow_ring(
        pixmap: &mut Pixmap,
        cx: f32,
        cy: f32,
        radius: f32,
        rgb: [u8; 3],
        stroke_w: f32,
        with_halo: bool,
    ) {
        if with_halo
            && let Some(halo) = PathBuilder::from_circle(cx, cy, radius * 1.55)
            && let Some(shader) = RadialGradient::new(
                Point::from_xy(cx, cy),
                0.0,
                Point::from_xy(cx, cy),
                radius * 1.55,
                vec![
                    GradientStop::new(0.0, Color::from_rgba8(rgb[0], rgb[1], rgb[2], 0x85)),
                    GradientStop::new(0.55, Color::from_rgba8(rgb[0], rgb[1], rgb[2], 0x38)),
                    GradientStop::new(1.0, Color::from_rgba8(rgb[0], rgb[1], rgb[2], 0x00)),
                ],
                SpreadMode::Pad,
                Transform::identity(),
            )
        {
            let paint = Paint {
                shader,
                anti_alias: true,
                ..Paint::default()
            };
            pixmap.fill_path(
                &halo,
                &paint,
                FillRule::Winding,
                Transform::identity(),
                None,
            );
        }

        if let Some(ring) = PathBuilder::from_circle(cx, cy, radius) {
            let mut p = Paint::default();
            p.set_color_rgba8(rgb[0], rgb[1], rgb[2], 0xF5);
            let st = Stroke {
                width: stroke_w,
                ..Stroke::default()
            };
            pixmap.stroke_path(&ring, &p, &st, Transform::identity(), None);
        }
    }

    fn draw_stick_reticle(pixmap: &mut Pixmap, cx: f32, cy: f32, r: f32, nx: f32, ny: f32) {
        let mut hair_p = Paint::default();
        hair_p.set_color_rgba8(0x00, 0xD2, 0xFF, 0x6E);
        let mut pb = PathBuilder::new();
        pb.move_to(cx - r * 0.92, cy);
        pb.line_to(cx + r * 0.92, cy);
        pb.move_to(cx, cy - r * 0.92);
        pb.line_to(cx, cy + r * 0.92);
        if let Some(path) = pb.finish() {
            pixmap.stroke_path(
                &path,
                &hair_p,
                &Stroke {
                    width: 1.0,
                    ..Stroke::default()
                },
                Transform::identity(),
                None,
            );
        }
        let dx = sanitize_f32(nx, -1.0, 1.0, 0.0) * r * 0.70;
        let dy = sanitize_f32(ny, -1.0, 1.0, 0.0) * r * 0.70;
        if let Some(dot) = PathBuilder::from_circle(cx + dx, cy + dy, (r * 0.14).max(3.5)) {
            let mut p = Paint::default();
            p.set_color_rgba8(0x00, 0xE5, 0xFF, 0xF0);
            pixmap.fill_path(&dot, &p, FillRule::Winding, Transform::identity(), None);
            let mut rim = Paint::default();
            rim.set_color_rgba8(0x06, 0x10, 0x1A, 0xFF);
            pixmap.stroke_path(
                &dot,
                &rim,
                &Stroke {
                    width: 1.4,
                    ..Stroke::default()
                },
                Transform::identity(),
                None,
            );
        }
    }

    /// Renders a dynamic frame into `frame_pixmap` and presents via ping-pong `Rgb8Pixel`.
    pub fn render_frame_image(
        &mut self,
        frame: PadStageFrame,
        live: Option<&LiveState>,
        mappings: &BTreeMap<u8, KeyMapping>,
        macros: &BTreeMap<u8, Vec<MacroStep>>,
    ) -> Image {
        self.render_into_frame_pixmap(frame, live, mappings, macros);
        self.canvas
            .present_from_rgba(self.frame_pixmap.data(), Some((0, self.height as usize)))
    }

    fn render_into_frame_pixmap(
        &mut self,
        frame: PadStageFrame,
        live: Option<&LiveState>,
        mappings: &BTreeMap<u8, KeyMapping>,
        macros: &BTreeMap<u8, Vec<MacroStep>>,
    ) {
        self.frame_pixmap
            .data_mut()
            .copy_from_slice(self.bg_pixmap.data());

        let w = self.width as f32;
        let h = self.height as f32;
        let scale = (w / 780.0).max(0.65);

        let highlight_stroke = Stroke {
            width: 2.2 * scale,
            line_cap: LineCap::Round,
            line_join: LineJoin::Round,
            ..Stroke::default()
        };

        for a in HUD_ANCHORS {
            let ax = a.x * w;
            let ay = a.y * h;
            let radius = (a.radius_w * w).max(8.0);
            let kind = key_overlay_kind(a.id, mappings, macros);
            let selected = a.id == frame.selected_id;
            let pressed = match a.id {
                5 => frame.lt_norm > 0.08 || live.is_some_and(|s| is_button_pressed(5, s)),
                8 => frame.rt_norm > 0.08 || live.is_some_and(|s| is_button_pressed(8, s)),
                id => live.is_some_and(|s| is_button_pressed(id, s)),
            };

            // Live stick reticles inside L3 / R3 wells.
            if a.id == 6 {
                Self::draw_stick_reticle(
                    &mut self.frame_pixmap,
                    ax,
                    ay,
                    radius * 0.85,
                    frame.ls_x,
                    frame.ls_y,
                );
            } else if a.id == 9 {
                Self::draw_stick_reticle(
                    &mut self.frame_pixmap,
                    ax,
                    ay,
                    radius * 0.85,
                    frame.rs_x,
                    frame.rs_y,
                );
            }

            // Remap / Macro / Off non-colliding hardware ring channel.
            let kind_rgb = match kind {
                2 => Some([0xA8, 0x55, 0xF7]), // Macro: purple
                1 => Some([0xF5, 0x9E, 0x0B]), // Remap: amber
                3 => Some([0xEF, 0x44, 0x44]), // Off: red
                _ => None,
            };
            if let Some(rgb) = kind_rgb {
                Self::draw_glow_ring(
                    &mut self.frame_pixmap,
                    ax,
                    ay,
                    radius * 1.12,
                    rgb,
                    1.6 * scale,
                    false,
                );
            }

            // Selected channel (crisp white ring + brightened leader line).
            if selected {
                if let Some(path) = Self::leader_path(w, h, a) {
                    let mut p = Paint::default();
                    p.set_color_rgba8(0xFF, 0xFF, 0xFF, 0xD8);
                    self.frame_pixmap.stroke_path(
                        &path,
                        &p,
                        &highlight_stroke,
                        Transform::identity(),
                        None,
                    );
                }
                Self::draw_glow_ring(
                    &mut self.frame_pixmap,
                    ax,
                    ay,
                    radius,
                    [0xFF, 0xFF, 0xFF],
                    2.1 * scale,
                    false,
                );
            }

            // Pressed channel (unmistakable electric green halo + ring + bright leader line).
            if pressed {
                let [er, eg, eb] = ACTUATION_EMERALD_RGB;
                if let Some(path) = Self::leader_path(w, h, a) {
                    let mut p = Paint::default();
                    p.set_color_rgba8(er, eg, eb, 0xF2);
                    self.frame_pixmap.stroke_path(
                        &path,
                        &p,
                        &highlight_stroke,
                        Transform::identity(),
                        None,
                    );
                }
                Self::draw_glow_ring(
                    &mut self.frame_pixmap,
                    ax,
                    ay,
                    radius * 1.02,
                    ACTUATION_EMERALD_RGB,
                    2.8 * scale,
                    true,
                );
            }
        }
    }

    /// Exports the latest rendered HUD frame as an 8-bit RGB PNG using the locked `png` crate.
    pub fn write_png(&self, path: &std::path::Path) -> Result<(), String> {
        let file =
            std::fs::File::create(path).map_err(|e| format!("create '{}': {e}", path.display()))?;
        let w = std::io::BufWriter::new(file);
        let mut encoder = png::Encoder::new(w, self.width, self.height);
        encoder.set_color(png::ColorType::Rgb);
        encoder.set_depth(png::BitDepth::Eight);
        let mut writer = encoder
            .write_header()
            .map_err(|e| format!("png header '{}': {e}", path.display()))?;
        let mut rgb = Vec::with_capacity((self.width as usize) * (self.height as usize) * 3);
        for px in self.frame_pixmap.data().as_chunks::<4>().0 {
            rgb.extend_from_slice(&px[..3]);
        }
        writer
            .write_image_data(&rgb)
            .map_err(|e| format!("png write '{}': {e}", path.display()))?;
        writer
            .finish()
            .map_err(|e| format!("png finish '{}': {e}", path.display()))
    }

    /// Exports the latest rendered HUD frame as a dependency-free binary PPM (`P6`) snapshot.
    #[cfg(test)]
    pub fn write_ppm_p6(&self, path: &std::path::Path) -> std::io::Result<()> {
        use std::io::Write;
        let mut f = std::fs::File::create(path)?;
        write!(f, "P6\n{} {}\n255\n", self.width, self.height)?;
        let mut rgb = Vec::with_capacity((self.width * self.height * 3) as usize);
        for px in self.frame_pixmap.data().as_chunks::<4>().0 {
            rgb.extend_from_slice(&px[..3]);
        }
        f.write_all(&rgb)
    }
}

/// Renders a headless demo snapshot of `PadStageRenderer` directly to a PNG file.
/// Uses an optional validated override PNG if supplied, otherwise falls back to the
/// `#0B131E` blueprint stage (avoiding embedding a second copy of `assets/pad_base.png`).
pub fn dump_hud_preview_png(
    out_path: &std::path::Path,
    override_path: Option<&std::path::Path>,
) -> Result<(u32, u32), String> {
    let (w, h) = (880u32, 563u32);
    let bg = if let Some(p) = override_path
        && let Ok(Some((rgba, sw, sh))) = crate::render::load_pad_base_override_at(p)
    {
        crate::render::downscale_rgba_area_to_rgb8(&rgba, sw, sh, w, h, BLUEPRINT_BG_RGB)
    } else {
        solid_blueprint_rgb8(w, h)
    };
    let mut stage = PadStageRenderer::new_from_rgb8(&bg)
        .ok_or_else(|| "failed to allocate PadStageRenderer".to_owned())?;
    let demo_live = LiveState {
        ls_x: 210,
        ls_y: 78,
        rs_x: 112,
        rs_y: 152,
        lt: 255,
        rt: 0,
        btn_b10: (1 << 1) | (1 << 3), // A + X
        btn_b11: 0,
        btn_b12: 0,
        btn_b13: 1 << 0, // L4
        btn_b14: 0,
        accel: [0; 3],
        gyro: [0; 3],
    };
    let frame = PadStageFrame {
        selected_id: KEY_L4,
        ls_x: 0.65,
        ls_y: -0.39,
        rs_x: -0.13,
        rs_y: 0.19,
        lt_norm: 1.0,
        rt_norm: 0.0,
    };
    let cfg = crate::state::EditableConfig::demo_default();
    stage.render_into_frame_pixmap(frame, Some(&demo_live), &cfg.key_mappings, &cfg.macros);
    stage.write_png(out_path)?;
    Ok((w, h))
}

/// Convenience helper for blank fallback background when no image is loaded yet.
#[must_use]
pub fn solid_blueprint_rgb8(w: u32, h: u32) -> SharedPixelBuffer<Rgb8Pixel> {
    let mut buf = SharedPixelBuffer::<Rgb8Pixel>::new(w.max(1), h.max(1));
    buf.make_mut_slice().fill(Rgb8Pixel::new(
        BLUEPRINT_BG_RGB[0],
        BLUEPRINT_BG_RGB[1],
        BLUEPRINT_BG_RGB[2],
    ));
    buf
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pad_stage_draws_pressed_green_selected_white_and_exports_ppm() {
        let bg = solid_blueprint_rgb8(640, 410);
        let mut stage = PadStageRenderer::new_from_rgb8(&bg).expect("stage alloc");
        assert_eq!(stage.size(), (640, 410));

        let live = LiveState {
            ls_x: 200,
            ls_y: 80,
            rs_x: 128,
            rs_y: 128,
            lt: 255,
            rt: 0,
            btn_b10: 1 << 3, // X pressed
            btn_b11: 0,
            btn_b12: 0,
            btn_b13: 0,
            btn_b14: 0,
            accel: [0; 3],
            gyro: [0; 3],
        };
        let frame = PadStageFrame {
            selected_id: KEY_L4,
            ls_x: 0.56,
            ls_y: -0.37,
            rs_x: 0.0,
            rs_y: 0.0,
            lt_norm: 1.0,
            rt_norm: 0.0,
        };
        let maps = BTreeMap::new();
        let macros = BTreeMap::new();
        let t0 = std::time::Instant::now();
        let img = stage.render_frame_image(frame, Some(&live), &maps, &macros);
        let elapsed_ms = t0.elapsed().as_secs_f64() * 1000.0;
        assert_eq!((img.size().width, img.size().height), (640, 410));
        eprintln!("pad_stage 640x410 dynamic blit: {elapsed_ms:.2} ms");

        // Pressed X dome ring should contain electric green energy near its center.
        let x_anchor = HUD_ANCHORS.iter().find(|a| a.id == 3).expect("X anchor");
        let px = (x_anchor.x * 640.0) as usize;
        let py = (x_anchor.y * 410.0) as usize;
        let idx = (py * 640 + px) * 4;
        let rgba = stage.frame_pixmap.data();
        assert!(
            rgba[idx + 1] > rgba[idx],
            "expected green halo on pressed X"
        );
        // Verify pressed ring stroke thickness (2.8 * scale ≈ 2.3 px) and exact radius (radius * 1.02).
        let g_at = |x: usize| rgba[(py * 640 + x) * 4 + 1];
        assert!(
            g_at(px - 20) < 75,
            "outer edge should be halo only: {}",
            g_at(px - 20)
        );
        assert!(
            (160..=200).contains(&g_at(px - 19)),
            "ring outer shoulder: {}",
            g_at(px - 19)
        );
        assert!(g_at(px - 18) > 200, "ring peak: {}", g_at(px - 18));
        assert!(
            (120..=165).contains(&g_at(px - 17)),
            "ring inner shoulder: {}",
            g_at(px - 17)
        );
        let sum_green_excess: u32 = (px.saturating_sub(22)..=px + 22)
            .map(|x| {
                let off = (py * 640 + x) * 4;
                u32::from(rgba[off + 1].saturating_sub(rgba[off]))
            })
            .sum();
        assert!(
            (3400..=3850).contains(&sum_green_excess),
            "unexpected pressed X ring green excess: {sum_green_excess}"
        );

        let out =
            std::env::temp_dir().join(format!("supernova-hud-test-{}.ppm", std::process::id()));
        stage.write_ppm_p6(&out).expect("ppm write");
        assert!(std::fs::metadata(&out).expect("stat").len() > 100_000);
        let _ = std::fs::remove_file(&out);

        let png_out =
            std::env::temp_dir().join(format!("supernova-hud-test-{}.png", std::process::id()));
        let (pw, ph) = dump_hud_preview_png(&png_out, None).expect("png dump");
        assert_eq!((pw, ph), (880, 563));
        let hdr = std::fs::read(&png_out).expect("read png");
        assert!(hdr.len() > 1000);
        assert_eq!(
            crate::render::validate_png_header(&hdr[..24]),
            Ok((880, 563))
        );
        let _ = std::fs::remove_file(&png_out);
    }

    #[test]
    fn hud_anchors_match_button_anchors() {
        use std::collections::BTreeSet;

        use crate::ui_helpers::BUTTON_ANCHORS;

        let mut hud_ids = BTreeSet::new();
        for h in HUD_ANCHORS {
            assert!(hud_ids.insert(h.id), "duplicate id {} in HUD_ANCHORS", h.id);
            assert!(
                (0.0..=1.0).contains(&h.x) && (0.0..=1.0).contains(&h.y),
                "HUD_ANCHORS id {} out of bounds: ({}, {})",
                h.id,
                h.x,
                h.y
            );
        }

        let mut btn_ids = BTreeSet::new();
        let mut shared = 0usize;
        for b in BUTTON_ANCHORS {
            assert!(
                btn_ids.insert(b.id),
                "duplicate id {} in BUTTON_ANCHORS",
                b.id
            );
            assert!(
                (0.0..=1.0).contains(&b.cx) && (0.0..=1.0).contains(&b.cy),
                "BUTTON_ANCHORS id {} out of bounds: ({}, {})",
                b.id,
                b.cx,
                b.cy
            );
            if let Some(h) = HUD_ANCHORS.iter().find(|h| h.id == b.id) {
                shared += 1;
                assert!(
                    (h.x - b.cx).abs() < 1e-4 && (h.y - b.cy).abs() < 1e-4,
                    "anchor drift for id {}: HUD=({}, {}) vs BUTTON=({}, {})",
                    b.id,
                    h.x,
                    h.y,
                    b.cx,
                    b.cy
                );
            }
        }
        assert_eq!(
            shared,
            BUTTON_ANCHORS.len(),
            "every BUTTON_ANCHORS id must have a matching HUD_ANCHORS entry"
        );
    }

    #[test]
    fn actuation_emerald_matches_theme_token() {
        let theme = include_str!("../ui/theme.slint");
        assert_eq!(
            crate::render::parse_theme_hex_color(theme, "actuation-emerald"),
            ACTUATION_EMERALD_RGB
        );
    }
}
