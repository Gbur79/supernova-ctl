//! Pure-Rust ARGB32 tray icon renderer (network byte order `[A, R, G, B]`).
//! Strictly zero image crates, zero Slint, zero GL dependencies.

#[cfg(test)]
use crate::state::{BATTERY_CRITICAL_PERCENT, BATTERY_LOW_PERCENT, TraySnapshot};

#[cfg(test)]
pub const ICON_SIZE: usize = 22;

const COLOR_TRANSPARENT: [u8; 4] = [0, 0, 0, 0];
#[cfg(test)]
const COLOR_BORDER_ACTIVE: [u8; 4] = [0xFF, 0xE6, 0xED, 0xF3];
#[cfg(test)]
const COLOR_BORDER_MUTED: [u8; 4] = [0xFF, 0x7A, 0x86, 0x94];
#[cfg(test)]
const COLOR_BORDER_BUSY: [u8; 4] = [0xFF, 0xF5, 0x9E, 0x0B];
#[cfg(test)]
const COLOR_BG_INNER: [u8; 4] = [0xC8, 0x16, 0x1C, 0x24];
#[cfg(test)]
const COLOR_FILL_OK: [u8; 4] = [0xFF, 0x22, 0xC5, 0x5E];
#[cfg(test)]
const COLOR_FILL_LOW: [u8; 4] = [0xFF, 0xF5, 0x9E, 0x0B];
#[cfg(test)]
const COLOR_FILL_CRIT: [u8; 4] = [0xFF, 0xEF, 0x44, 0x44];
#[cfg(test)]
const COLOR_FILL_CHARGE: [u8; 4] = [0xFF, 0x38, 0xBD, 0xF8];
#[cfg(test)]
const COLOR_BOLT: [u8; 4] = [0xFF, 0xFF, 0xFB, 0xEB];
#[cfg(test)]
const COLOR_SLASH: [u8; 4] = [0xFF, 0x94, 0xA3, 0xB8];
#[cfg(test)]
const COLOR_DIRTY_DOT: [u8; 4] = [0xFF, 0xFB, 0xBF, 0x24];

/// Headless ARGB32 icon buffer convertible directly into `ksni::Icon`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct IconBuffer {
    pub width: usize,
    pub height: usize,
    /// ARGB32 pixels in network byte order (`[A, R, G, B]`).
    pub data: Vec<u8>,
}

impl IconBuffer {
    fn new(width: usize, height: usize) -> Self {
        Self {
            width,
            height,
            data: vec![0; width * height * 4],
        }
    }

    fn set_px(&mut self, x: usize, y: usize, argb: [u8; 4]) {
        if x >= self.width || y >= self.height {
            return;
        }
        let idx = (y * self.width + x) * 4;
        if let Some(dst) = self.data.get_mut(idx..idx + 4) {
            dst.copy_from_slice(&argb);
        }
    }

    fn fill_rect(&mut self, x0: usize, y0: usize, x1: usize, y1: usize, argb: [u8; 4]) {
        for y in y0..y1 {
            for x in x0..x1 {
                self.set_px(x, y, argb);
            }
        }
    }

    fn blend_px(&mut self, x: usize, y: usize, rgb: [u8; 3], src_alpha: f32) {
        if x >= self.width || y >= self.height {
            return;
        }
        let sa = src_alpha.clamp(0.0, 1.0);
        if sa <= 0.001 {
            return;
        }
        let idx = (y * self.width + x) * 4;
        let Some(dst) = self.data.get_mut(idx..idx + 4) else {
            return;
        };
        let da = f32::from(dst[0]) / 255.0;
        let out_a = sa + da * (1.0 - sa);
        if out_a <= 0.001 {
            dst.copy_from_slice(&COLOR_TRANSPARENT);
            return;
        }
        for ch in 0..3 {
            let sc = f32::from(rgb[ch]) / 255.0;
            let dc = f32::from(dst[ch + 1]) / 255.0;
            let out_c = (sc * sa + dc * da * (1.0 - sa)) / out_a;
            dst[ch + 1] = (out_c * 255.0).round().clamp(0.0, 255.0) as u8;
        }
        dst[0] = (out_a * 255.0).round().clamp(0.0, 255.0) as u8;
    }

    #[must_use]
    pub fn into_ksni_icon(self) -> ksni::Icon {
        ksni::Icon {
            width: i32::try_from(self.width).unwrap_or(0),
            height: i32::try_from(self.height).unwrap_or(0),
            data: self.data,
        }
    }
}

#[cfg(test)]
#[must_use]
pub fn render_battery_icon_buffer(state: &TraySnapshot) -> IconBuffer {
    let mut buf = IconBuffer::new(ICON_SIZE, ICON_SIZE);
    buf.fill_rect(0, 0, ICON_SIZE, ICON_SIZE, COLOR_TRANSPARENT);

    let border = if !state.connected {
        if state.busy {
            COLOR_BORDER_BUSY
        } else {
            COLOR_BORDER_MUTED
        }
    } else {
        COLOR_BORDER_ACTIVE
    };

    // Battery body outline: x=[1..19), y=[6..17).
    let bx0 = 1usize;
    let by0 = 6usize;
    let bx1 = 19usize;
    let by1 = 17usize;
    buf.fill_rect(bx0, by0, bx1, by0 + 1, border);
    buf.fill_rect(bx0, by1 - 1, bx1, by1, border);
    buf.fill_rect(bx0, by0, bx0 + 1, by1, border);
    buf.fill_rect(bx1 - 1, by0, bx1, by1, border);

    // Battery positive terminal nub: x=[19..21), y=[9..14).
    buf.fill_rect(19, 9, 21, 14, border);

    // Inner cavity: x=[3..17), y=[8..15) => 14 px max bar width.
    let ix0 = 3usize;
    let iy0 = 8usize;
    let ix1 = 17usize;
    let iy1 = 15usize;
    buf.fill_rect(ix0, iy0, ix1, iy1, COLOR_BG_INNER);

    if state.connected {
        let max_w = ix1 - ix0;
        let pct = state
            .battery_percent
            .unwrap_or(if state.charging { 100 } else { 0 })
            .min(100);
        let fill_w = fill_bar_width(pct, max_w);
        let fill_color = if state.charging {
            COLOR_FILL_CHARGE
        } else if pct <= BATTERY_CRITICAL_PERCENT {
            COLOR_FILL_CRIT
        } else if pct <= BATTERY_LOW_PERCENT {
            COLOR_FILL_LOW
        } else {
            COLOR_FILL_OK
        };
        if fill_w > 0 {
            buf.fill_rect(ix0, iy0, ix0 + fill_w, iy1, fill_color);
        }
        if state.charging {
            draw_charging_bolt(&mut buf);
        }
    } else {
        // Subtle diagonal slash across disconnected battery outline.
        for step in 0..11usize {
            buf.set_px(4 + step, 15 - step.min(9), COLOR_SLASH);
        }
    }

    // Top-right amber dot badge indicating unsaved RAM changes (`• Unsaved`).
    if state.dirty_ram {
        buf.fill_rect(17, 1, 21, 5, COLOR_DIRTY_DOT);
    }

    buf
}

#[cfg(test)]
#[must_use]
pub const fn fill_bar_width(pct: u8, max_w: usize) -> usize {
    if pct == 0 || max_w == 0 {
        return 0;
    }
    let clamped = if pct > 100 { 100 } else { pct };
    let scaled = (clamped as usize * max_w + 50) / 100;
    if scaled == 0 {
        1
    } else if scaled > max_w {
        max_w
    } else {
        scaled
    }
}

#[cfg(test)]
fn draw_charging_bolt(buf: &mut IconBuffer) {
    const BOLT: [(usize, usize); 11] = [
        (11, 7),
        (10, 8),
        (9, 9),
        (10, 10),
        (11, 10),
        (9, 11),
        (10, 11),
        (11, 11),
        (12, 11),
        (10, 12),
        (9, 13),
    ];
    for (x, y) in BOLT {
        buf.set_px(x, y, COLOR_BOLT);
    }
}

mod multi_sni {
    use super::IconBuffer;

    pub const PAD_ICON_SIZE: usize = 48;
    pub const CRITICAL_BADGE_PERCENT: u8 = 15;
    pub const SLOT_COLORS: [[u8; 3]; 3] = [
        [0x38, 0xBD, 0xF8], // Slot 1: Cyan
        [0xF4, 0x72, 0xB6], // Slot 2: Magenta
        [0xA3, 0xE6, 0x35], // Slot 3: Lime
    ];

    pub(super) const RGB_WHITE: [u8; 3] = [0xFF, 0xFF, 0xFF];
    pub(super) const RGB_INK: [u8; 3] = [0x0F, 0x17, 0x2A];
    pub(super) const RGB_CRITICAL: [u8; 3] = [0xEF, 0x44, 0x44];
    pub(super) const RGB_UNKNOWN_BAR: [u8; 3] = [0x94, 0xA3, 0xB8];
    const RGB_IDLE_DARK: [u8; 3] = [0xE2, 0xE8, 0xF0];
    const RGB_IDLE_LIGHT: [u8; 3] = [0x1E, 0x29, 0x3B];

    /// Visual state for a `48×48` Multi-SNI StatusNotifierItem icon.
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub enum PadIconKind {
        /// Zero connected controllers: dimmed monochrome outlined gamepad silhouette.
        Idle { light_theme: bool },
        /// Connected controller with optional slot digit (`1..=3`), accent RGB, battery, and charging.
        Active {
            slot: Option<u8>,
            accent_rgb: [u8; 3],
            battery_percent: Option<u8>,
            charging: bool,
        },
        /// Connected alternate-mode controller (`switch_pro` / `ds4`): no battery bar or false `%`.
        AltMode {
            slot: Option<u8>,
            accent_rgb: [u8; 3],
        },
    }

    /// Default profile accent RGB for Multi-SNI slot `1..=3` (falls back to slot 1 cyan).
    #[must_use]
    pub const fn slot_accent_rgb(slot: u8) -> [u8; 3] {
        match slot {
            2 => SLOT_COLORS[1],
            3 => SLOT_COLORS[2],
            _ => SLOT_COLORS[0],
        }
    }

    /// Maps battery percentage (`0..=100`) to the logical `20×4` bar fill width:
    /// `0` for `0%`, otherwise `clamp(round((pct / 100) * 20), 2, 20)`.
    #[must_use]
    pub fn battery_bar_width_logical(pct: u8) -> usize {
        if pct == 0 {
            return 0;
        }
        let clamped = usize::from(pct.min(100));
        ((clamped * 20 + 50) / 100).max(2)
    }

    fn aa_cov(sdf: f32) -> f32 {
        (0.5 - sdf).clamp(0.0, 1.0)
    }

    fn sdf_rounded_rect(px: f32, py: f32, cx: f32, cy: f32, hw: f32, hh: f32, r: f32) -> f32 {
        let qx = (px - cx).abs() - (hw - r);
        let qy = (py - cy).abs() - (hh - r);
        let ox = qx.max(0.0);
        let oy = qy.max(0.0);
        (ox * ox + oy * oy).sqrt() + qx.max(qy).min(0.0) - r
    }

    fn sdf_segment(px: f32, py: f32, ax: f32, ay: f32, bx: f32, by: f32, r: f32) -> f32 {
        let pax = px - ax;
        let pay = py - ay;
        let bax = bx - ax;
        let bay = by - ay;
        let denom = bax * bax + bay * bay;
        let h = if denom > 1e-6 {
            ((pax * bax + pay * bay) / denom).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let dx = pax - bax * h;
        let dy = pay - bay * h;
        (dx * dx + dy * dy).sqrt() - r
    }

    fn sdf_circle(px: f32, py: f32, cx: f32, cy: f32, r: f32) -> f32 {
        let dx = px - cx;
        let dy = py - cy;
        (dx * dx + dy * dy).sqrt() - r
    }

    fn sdf_gamepad(px: f32, py: f32) -> f32 {
        // Symmetric around vertical centerline x = 24.0 on the 48x48 canvas.
        let mx = 24.0 + (px - 24.0).abs();
        let bridge = sdf_rounded_rect(mx, py, 24.0, 15.0, 13.0, 7.0, 3.5);
        let shoulder = sdf_circle(mx, py, 34.0, 13.5, 7.0);
        let grip = sdf_segment(mx, py, 36.0, 15.5, 39.8, 27.5, 4.8);
        let palm = sdf_segment(mx, py, 31.0, 17.5, 36.5, 22.0, 4.2);
        bridge.min(shoulder).min(grip).min(palm)
    }

    fn sdf_dpad(px: f32, py: f32) -> f32 {
        let h = sdf_rounded_rect(px, py, 12.0, 16.0, 3.6, 1.25, 0.5);
        let v = sdf_rounded_rect(px, py, 12.0, 16.0, 1.25, 3.6, 0.5);
        h.min(v)
    }

    fn sdf_abxy(px: f32, py: f32) -> f32 {
        let top = sdf_circle(px, py, 36.0, 12.9, 1.35);
        let bot = sdf_circle(px, py, 36.0, 19.1, 1.35);
        let left = sdf_circle(px, py, 32.9, 16.0, 1.35);
        let right = sdf_circle(px, py, 39.1, 16.0, 1.35);
        top.min(bot).min(left).min(right)
    }

    fn sdf_digit(digit: u8, px: f32, py: f32) -> f32 {
        let r = 1.25;
        match digit {
            1 => {
                let stem = sdf_segment(px, py, 24.2, 10.2, 24.2, 19.8, r);
                let serif = sdf_segment(px, py, 21.8, 12.0, 24.2, 10.2, r * 0.9);
                let base = sdf_segment(px, py, 21.8, 19.8, 26.6, 19.8, r * 0.9);
                stem.min(serif).min(base)
            }
            2 => {
                let s0 = sdf_segment(px, py, 21.3, 12.0, 22.8, 10.3, r);
                let s1 = sdf_segment(px, py, 22.8, 10.3, 25.5, 10.3, r);
                let s2 = sdf_segment(px, py, 25.5, 10.3, 26.8, 12.0, r);
                let s3 = sdf_segment(px, py, 26.8, 12.0, 26.4, 14.0, r);
                let s4 = sdf_segment(px, py, 26.4, 14.0, 21.2, 19.8, r);
                let s5 = sdf_segment(px, py, 21.2, 19.8, 27.0, 19.8, r);
                s0.min(s1).min(s2).min(s3).min(s4).min(s5)
            }
            3 => {
                let s0 = sdf_segment(px, py, 21.4, 10.6, 25.8, 10.6, r);
                let s1 = sdf_segment(px, py, 25.8, 10.6, 26.8, 12.6, r);
                let s2 = sdf_segment(px, py, 26.8, 12.6, 25.5, 14.9, r);
                let s3 = sdf_segment(px, py, 25.5, 14.9, 22.9, 14.9, r * 0.9);
                let s4 = sdf_segment(px, py, 25.5, 14.9, 27.0, 17.3, r);
                let s5 = sdf_segment(px, py, 27.0, 17.3, 25.8, 19.8, r);
                let s6 = sdf_segment(px, py, 25.8, 19.8, 21.3, 19.8, r);
                s0.min(s1).min(s2).min(s3).min(s4).min(s5).min(s6)
            }
            _ => f32::MAX,
        }
    }

    fn sdf_bolt(px: f32, py: f32) -> f32 {
        // Crisp lightning bolt overlaid at bottom-right of the gamepad silhouette.
        let top_diag = sdf_segment(px, py, 35.0, 19.8, 30.8, 26.8, 1.3);
        let mid_bar = sdf_segment(px, py, 30.8, 26.8, 35.4, 26.8, 1.3);
        let bot_diag = sdf_segment(px, py, 35.4, 26.8, 31.6, 33.8, 1.2);
        top_diag.min(mid_bar).min(bot_diag)
    }

    fn draw_battery_bar(buf: &mut IconBuffer, bar_rgb: [u8; 3], pct: u8) {
        // Logical 20x4 bar at y=19..23 => physical x=4..44 (40 px), y=38..46 (8 px).
        let x0 = 4usize;
        let y0 = 38usize;
        let x1 = 44usize;
        let y1 = 46usize;
        let border_argb = [0xFF, bar_rgb[0], bar_rgb[1], bar_rgb[2]];
        let cavity_argb = [0xD8, RGB_INK[0], RGB_INK[1], RGB_INK[2]];

        buf.fill_rect(x0, y0, x1, y0 + 1, border_argb);
        buf.fill_rect(x0, y1 - 1, x1, y1, border_argb);
        buf.fill_rect(x0, y0, x0 + 1, y1, border_argb);
        buf.fill_rect(x1 - 1, y0, x1, y1, border_argb);

        // Positive terminal nub on right side (x=44..46, y=40..44).
        buf.fill_rect(44, 40, 46, 44, border_argb);

        // Dark recessed interior (x=5..43 => 38 px max fill width, y=39..45).
        buf.fill_rect(5, 39, 43, 45, cavity_argb);

        let logical_w = battery_bar_width_logical(pct);
        let fill_w = (logical_w * 38 + 10) / 20;
        let clamped_w = fill_w.min(38);
        if clamped_w > 0 {
            buf.fill_rect(5, 39, 5 + clamped_w, 45, border_argb);
        }
    }

    fn draw_unknown_battery_bar(buf: &mut IconBuffer) {
        // Dimmed neutral frame + three centered dashes so unknown battery never looks like 0%.
        let x0 = 4usize;
        let y0 = 38usize;
        let x1 = 44usize;
        let y1 = 46usize;
        let border_argb = [
            0xB0,
            RGB_UNKNOWN_BAR[0],
            RGB_UNKNOWN_BAR[1],
            RGB_UNKNOWN_BAR[2],
        ];
        let dash_argb = [
            0xCC,
            RGB_UNKNOWN_BAR[0],
            RGB_UNKNOWN_BAR[1],
            RGB_UNKNOWN_BAR[2],
        ];
        let cavity_argb = [0xD8, RGB_INK[0], RGB_INK[1], RGB_INK[2]];

        buf.fill_rect(x0, y0, x1, y0 + 1, border_argb);
        buf.fill_rect(x0, y1 - 1, x1, y1, border_argb);
        buf.fill_rect(x0, y0, x0 + 1, y1, border_argb);
        buf.fill_rect(x1 - 1, y0, x1, y1, border_argb);
        buf.fill_rect(44, 40, 46, 44, border_argb);
        buf.fill_rect(5, 39, 43, 45, cavity_argb);

        for dash_x in [16usize, 22, 28] {
            buf.fill_rect(dash_x, 41, dash_x + 4, 43, dash_argb);
        }
    }

    /// Renders a crisp `48×48` ARGB32 Multi-SNI icon (pure-Rust SDF, zero external image crates).
    #[must_use]
    pub fn render_pad_icon_buffer(kind: PadIconKind) -> IconBuffer {
        let mut buf = IconBuffer::new(PAD_ICON_SIZE, PAD_ICON_SIZE);
        match kind {
            PadIconKind::Idle { light_theme } => {
                let stroke_rgb = if light_theme {
                    RGB_IDLE_LIGHT
                } else {
                    RGB_IDLE_DARK
                };
                for y in 0..PAD_ICON_SIZE {
                    for x in 0..PAD_ICON_SIZE {
                        let px = x as f32 + 0.5;
                        let py = y as f32 + 0.5;
                        let outline = sdf_gamepad(px, py).abs() - 1.15;
                        let out_cov = aa_cov(outline);
                        if out_cov > 0.0 {
                            buf.blend_px(x, y, stroke_rgb, out_cov * 0.6);
                        }
                        let details = sdf_dpad(px, py).min(sdf_abxy(px, py));
                        let det_cov = aa_cov(details);
                        if det_cov > 0.0 {
                            buf.blend_px(x, y, stroke_rgb, det_cov * 0.45);
                        }
                    }
                }
            }
            PadIconKind::Active {
                slot,
                accent_rgb,
                battery_percent,
                charging,
            } => {
                let is_unknown = !charging && battery_percent.is_none();
                let pct = battery_percent
                    .unwrap_or(if charging { 100 } else { 0 })
                    .min(100);
                let is_critical =
                    !charging && battery_percent.is_some_and(|p| p < CRITICAL_BADGE_PERCENT);
                let bar_rgb = if is_critical {
                    RGB_CRITICAL
                } else {
                    accent_rgb
                };

                for y in 0..PAD_ICON_SIZE {
                    for x in 0..PAD_ICON_SIZE {
                        let px = x as f32 + 0.5;
                        let py = y as f32 + 0.5;

                        let body_cov = aa_cov(sdf_gamepad(px, py));
                        if body_cov > 0.0 {
                            buf.blend_px(x, y, RGB_WHITE, body_cov);
                        }

                        let ink_cov = aa_cov(sdf_dpad(px, py).min(sdf_abxy(px, py)));
                        if ink_cov > 0.0 {
                            buf.blend_px(x, y, RGB_INK, ink_cov);
                        }

                        if let Some(s) = slot
                            && (1..=3).contains(&s)
                        {
                            let digit_cov = aa_cov(sdf_digit(s, px, py));
                            if digit_cov > 0.0 {
                                buf.blend_px(x, y, accent_rgb, digit_cov);
                            }
                        }

                        if charging {
                            let d_bolt = sdf_bolt(px, py);
                            let ring_cov = aa_cov(d_bolt - 1.35);
                            if ring_cov > 0.0 {
                                buf.blend_px(x, y, RGB_INK, ring_cov);
                            }
                            let fill_cov = aa_cov(d_bolt);
                            if fill_cov > 0.0 {
                                buf.blend_px(x, y, RGB_WHITE, fill_cov);
                            }
                        }

                        if is_critical {
                            let d_badge = sdf_circle(px, py, 41.5, 7.0, 4.0);
                            let ring_cov = aa_cov(d_badge - 1.2);
                            if ring_cov > 0.0 {
                                buf.blend_px(x, y, RGB_INK, ring_cov);
                            }
                            let dot_cov = aa_cov(d_badge);
                            if dot_cov > 0.0 {
                                buf.blend_px(x, y, RGB_CRITICAL, dot_cov);
                            }
                        }
                    }
                }

                if is_unknown {
                    draw_unknown_battery_bar(&mut buf);
                } else {
                    draw_battery_bar(&mut buf, bar_rgb, pct);
                }
            }
            PadIconKind::AltMode { slot, accent_rgb } => {
                for y in 0..PAD_ICON_SIZE {
                    for x in 0..PAD_ICON_SIZE {
                        let px = x as f32 + 0.5;
                        let py = y as f32 + 0.5;

                        let body_cov = aa_cov(sdf_gamepad(px, py));
                        if body_cov > 0.0 {
                            buf.blend_px(x, y, RGB_WHITE, body_cov);
                        }

                        let ink_cov = aa_cov(sdf_dpad(px, py).min(sdf_abxy(px, py)));
                        if ink_cov > 0.0 {
                            buf.blend_px(x, y, RGB_INK, ink_cov);
                        }

                        if let Some(s) = slot
                            && (1..=3).contains(&s)
                        {
                            let digit_cov = aa_cov(sdf_digit(s, px, py));
                            if digit_cov > 0.0 {
                                buf.blend_px(x, y, accent_rgb, digit_cov);
                            }
                        }
                    }
                }
            }
        }
        buf
    }

    /// Convenience wrapper converting a `48×48` Multi-SNI icon directly to `ksni::Icon`.
    #[must_use]
    pub fn render_pad_icon(kind: PadIconKind) -> ksni::Icon {
        render_pad_icon_buffer(kind).into_ksni_icon()
    }
}

#[cfg(test)]
pub use multi_sni::{PAD_ICON_SIZE, battery_bar_width_logical, render_pad_icon_buffer};
pub use multi_sni::{PadIconKind, render_pad_icon, slot_accent_rgb};

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fill_bar_width_handles_bounds() {
        assert_eq!(fill_bar_width(0, 14), 0);
        assert_eq!(fill_bar_width(1, 14), 1);
        assert_eq!(fill_bar_width(50, 14), 7);
        assert_eq!(fill_bar_width(100, 14), 14);
        assert_eq!(fill_bar_width(200, 14), 14);
        assert_eq!(fill_bar_width(50, 0), 0);
    }

    #[test]
    fn icon_buffer_dimensions_and_visual_states_differ() {
        let off = render_battery_icon_buffer(&TraySnapshot::default());
        assert_eq!(off.width, ICON_SIZE);
        assert_eq!(off.height, ICON_SIZE);
        assert_eq!(off.data.len(), ICON_SIZE * ICON_SIZE * 4);
        assert!(off.data.as_chunks::<4>().0.iter().any(|px| px[0] > 0));

        let full = render_battery_icon_buffer(&TraySnapshot {
            connected: true,
            battery_percent: Some(95),
            ..Default::default()
        });
        let low = render_battery_icon_buffer(&TraySnapshot {
            connected: true,
            battery_percent: Some(15),
            ..Default::default()
        });
        let crit = render_battery_icon_buffer(&TraySnapshot {
            connected: true,
            battery_percent: Some(8),
            ..Default::default()
        });
        let charging = render_battery_icon_buffer(&TraySnapshot {
            connected: true,
            charging: true,
            battery_percent: Some(60),
            ..Default::default()
        });
        let dirty = render_battery_icon_buffer(&TraySnapshot {
            connected: true,
            battery_percent: Some(95),
            dirty_ram: true,
            ..Default::default()
        });

        assert_ne!(off.data, full.data);
        assert_ne!(full.data, low.data);
        assert_ne!(low.data, crit.data);
        assert_ne!(full.data, charging.data);
        assert_ne!(full.data, dirty.data);

        // Verify top-right unsaved dot pixel (x=18, y=2) is amber on dirty and transparent otherwise.
        let dot_idx = (2 * ICON_SIZE + 18) * 4;
        assert_eq!(&dirty.data[dot_idx..dot_idx + 4], &COLOR_DIRTY_DOT);
        assert_eq!(&full.data[dot_idx..dot_idx + 4], &COLOR_TRANSPARENT);

        let px = |buf: &IconBuffer, x: usize, y: usize| -> [u8; 4] {
            let i = (y * ICON_SIZE + x) * 4;
            [
                buf.data[i],
                buf.data[i + 1],
                buf.data[i + 2],
                buf.data[i + 3],
            ]
        };

        // Borders: top, bottom, left, right on active vs disconnected vs busy.
        let busy_off = render_battery_icon_buffer(&TraySnapshot {
            busy: true,
            ..Default::default()
        });
        for (x, y) in [(2, 6), (2, 16), (1, 10), (18, 10)] {
            assert_eq!(px(&full, x, y), COLOR_BORDER_ACTIVE);
            assert_eq!(px(&off, x, y), COLOR_BORDER_MUTED);
            assert_eq!(px(&busy_off, x, y), COLOR_BORDER_BUSY);
        }

        // Exact fill colors and proportional bar (95% -> 13/14 px => x=3..=15, x=16 unlit).
        assert_eq!(px(&full, 3, 10), COLOR_FILL_OK);
        assert_eq!(px(&full, 15, 10), COLOR_FILL_OK);
        assert_eq!(px(&full, 16, 10), COLOR_BG_INNER);
        assert_eq!(px(&low, 3, 10), COLOR_FILL_LOW);
        assert_eq!(px(&crit, 3, 10), COLOR_FILL_CRIT);
        assert_eq!(px(&charging, 3, 10), COLOR_FILL_CHARGE);
        assert_eq!(px(&charging, 11, 7), COLOR_BOLT);

        // 0% connected leaves inner cavity unlit (COLOR_BG_INNER).
        let empty = render_battery_icon_buffer(&TraySnapshot {
            connected: true,
            battery_percent: Some(0),
            ..Default::default()
        });
        assert_eq!(px(&empty, 3, 10), COLOR_BG_INNER);

        // Disconnected diagonal slash.
        assert_eq!(px(&off, 4, 15), COLOR_SLASH);
        assert_eq!(px(&off, 5, 14), COLOR_SLASH);

        // Out-of-bounds set_px must safely ignore single-axis overflow.
        let mut oob = empty.clone();
        oob.set_px(ICON_SIZE, 0, COLOR_DIRTY_DOT);
        oob.set_px(0, ICON_SIZE, COLOR_DIRTY_DOT);
        assert_eq!(oob.data, empty.data);

        let ksni_icon = dirty.into_ksni_icon();
        assert_eq!(ksni_icon.width, 22);
        assert_eq!(ksni_icon.height, 22);
        assert_eq!(ksni_icon.data.len(), 22 * 22 * 4);
    }

    #[test]
    fn battery_bar_width_logical_matches_spec_bounds() {
        assert_eq!(battery_bar_width_logical(0), 0);
        assert_eq!(battery_bar_width_logical(1), 2);
        assert_eq!(battery_bar_width_logical(5), 2);
        assert_eq!(battery_bar_width_logical(12), 2);
        assert_eq!(battery_bar_width_logical(40), 8);
        assert_eq!(battery_bar_width_logical(60), 12);
        assert_eq!(battery_bar_width_logical(85), 17);
        assert_eq!(battery_bar_width_logical(100), 20);
        assert_eq!(battery_bar_width_logical(200), 20);
    }

    #[test]
    fn slot_accent_rgb_maps_slots_and_falls_back() {
        assert_eq!(slot_accent_rgb(1), [0x38, 0xBD, 0xF8]);
        assert_eq!(slot_accent_rgb(2), [0xF4, 0x72, 0xB6]);
        assert_eq!(slot_accent_rgb(3), [0xA3, 0xE6, 0x35]);
        assert_eq!(slot_accent_rgb(0), [0x38, 0xBD, 0xF8]);
        assert_eq!(slot_accent_rgb(99), [0x38, 0xBD, 0xF8]);
    }

    #[test]
    fn pad_icon_48x48_renders_idle_slots_charging_and_critical_states() {
        let px48 = |buf: &IconBuffer, x: usize, y: usize| -> [u8; 4] {
            let i = (y * PAD_ICON_SIZE + x) * 4;
            [
                buf.data[i],
                buf.data[i + 1],
                buf.data[i + 2],
                buf.data[i + 3],
            ]
        };

        let idle_dark = render_pad_icon_buffer(PadIconKind::Idle { light_theme: false });
        let idle_light = render_pad_icon_buffer(PadIconKind::Idle { light_theme: true });
        assert_eq!(idle_dark.width, PAD_ICON_SIZE);
        assert_eq!(idle_dark.height, PAD_ICON_SIZE);
        assert_eq!(idle_dark.data.len(), PAD_ICON_SIZE * PAD_ICON_SIZE * 4);
        assert_ne!(idle_dark.data, idle_light.data);
        // Idle has no battery bar at y=42 and transparent interior center at (24, 15).
        assert_eq!(px48(&idle_dark, 24, 15), COLOR_TRANSPARENT);
        assert_eq!(px48(&idle_dark, 20, 42), COLOR_TRANSPARENT);
        assert_eq!(px48(&idle_dark, 41, 7), COLOR_TRANSPARENT);
        assert!(idle_dark.data.as_chunks::<4>().0.iter().any(|p| p[0] > 0));

        let pad1 = render_pad_icon_buffer(PadIconKind::Active {
            slot: Some(1),
            accent_rgb: slot_accent_rgb(1),
            battery_percent: Some(85),
            charging: false,
        });
        let pad2 = render_pad_icon_buffer(PadIconKind::Active {
            slot: Some(2),
            accent_rgb: slot_accent_rgb(2),
            battery_percent: Some(40),
            charging: false,
        });
        let pad3 = render_pad_icon_buffer(PadIconKind::Active {
            slot: Some(3),
            accent_rgb: slot_accent_rgb(3),
            battery_percent: Some(100),
            charging: true,
        });
        let crit = render_pad_icon_buffer(PadIconKind::Active {
            slot: Some(1),
            accent_rgb: slot_accent_rgb(1),
            battery_percent: Some(14),
            charging: false,
        });
        let at_15 = render_pad_icon_buffer(PadIconKind::Active {
            slot: Some(1),
            accent_rgb: slot_accent_rgb(1),
            battery_percent: Some(15),
            charging: false,
        });
        let charge_low = render_pad_icon_buffer(PadIconKind::Active {
            slot: Some(1),
            accent_rgb: slot_accent_rgb(1),
            battery_percent: Some(10),
            charging: true,
        });

        assert_ne!(pad1.data, pad2.data);
        assert_ne!(pad2.data, pad3.data);
        assert_ne!(pad1.data, crit.data);
        assert_ne!(crit.data, at_15.data);

        // Active gamepad body is solid white away from digit/D-pad/ABXY (e.g., x=18, y=15).
        assert_eq!(px48(&pad1, 18, 15), [0xFF, 0xFF, 0xFF, 0xFF]);

        // Digit 1 stem center is slot 1 accent cyan.
        let d1_px = px48(&pad1, 24, 15);
        assert_eq!(d1_px[0], 0xFF);
        assert_eq!([d1_px[1], d1_px[2], d1_px[3]], slot_accent_rgb(1));

        // 2 px logical (4 px physical) gap between silhouette and battery bar (y=34..37).
        assert_eq!(px48(&pad1, 24, 35), COLOR_TRANSPARENT);

        // Battery bar border & fill proportionality (85% -> filled at x=30, empty at x=40).
        assert_eq!(px48(&pad1, 10, 42), [0xFF, 0x38, 0xBD, 0xF8]);
        assert_eq!(px48(&pad1, 30, 42), [0xFF, 0x38, 0xBD, 0xF8]);
        assert_eq!(
            px48(&pad1, 40, 42),
            [
                0xD8,
                multi_sni::RGB_INK[0],
                multi_sni::RGB_INK[1],
                multi_sni::RGB_INK[2]
            ]
        );
        assert_eq!(px48(&pad2, 10, 42), [0xFF, 0xF4, 0x72, 0xB6]);
        assert_eq!(
            px48(&pad2, 30, 42),
            [
                0xD8,
                multi_sni::RGB_INK[0],
                multi_sni::RGB_INK[1],
                multi_sni::RGB_INK[2]
            ]
        );

        // Critical dot (< 15%, not charging) at (41, 7) is red; absent at 15% and while charging.
        assert_eq!(px48(&crit, 41, 7), [0xFF, 0xEF, 0x44, 0x44]);
        assert_eq!(px48(&crit, 6, 42), [0xFF, 0xEF, 0x44, 0x44]);
        assert_eq!(px48(&at_15, 41, 7), COLOR_TRANSPARENT);
        assert_eq!(px48(&at_15, 6, 42), [0xFF, 0x38, 0xBD, 0xF8]);
        assert_eq!(px48(&charge_low, 41, 7), COLOR_TRANSPARENT);
        assert_eq!(px48(&charge_low, 6, 42), [0xFF, 0x38, 0xBD, 0xF8]);

        // Unknown battery (None, not charging) renders dimmed neutral dashes, distinct from 0%.
        let zero_bat = render_pad_icon_buffer(PadIconKind::Active {
            slot: Some(1),
            accent_rgb: slot_accent_rgb(1),
            battery_percent: Some(0),
            charging: false,
        });
        let unknown_bat = render_pad_icon_buffer(PadIconKind::Active {
            slot: Some(1),
            accent_rgb: slot_accent_rgb(1),
            battery_percent: None,
            charging: false,
        });
        assert_ne!(unknown_bat.data, zero_bat.data);
        assert_eq!(px48(&unknown_bat, 41, 7), COLOR_TRANSPARENT);
        let border_expected = [
            0xB0,
            multi_sni::RGB_UNKNOWN_BAR[0],
            multi_sni::RGB_UNKNOWN_BAR[1],
            multi_sni::RGB_UNKNOWN_BAR[2],
        ];
        let cavity_expected = [
            0xD8,
            multi_sni::RGB_INK[0],
            multi_sni::RGB_INK[1],
            multi_sni::RGB_INK[2],
        ];
        let dash_expected = [
            0xCC,
            multi_sni::RGB_UNKNOWN_BAR[0],
            multi_sni::RGB_UNKNOWN_BAR[1],
            multi_sni::RGB_UNKNOWN_BAR[2],
        ];
        assert_eq!(px48(&unknown_bat, 4, 38), border_expected);
        assert_eq!(px48(&unknown_bat, 20, 38), border_expected);
        assert_eq!(px48(&unknown_bat, 20, 45), border_expected);
        assert_eq!(px48(&unknown_bat, 4, 42), border_expected);
        assert_eq!(px48(&unknown_bat, 43, 42), border_expected);
        assert_eq!(px48(&unknown_bat, 45, 42), border_expected);
        assert_eq!(px48(&unknown_bat, 10, 42), cavity_expected);
        assert_eq!(px48(&unknown_bat, 20, 42), cavity_expected);
        assert_eq!(px48(&unknown_bat, 18, 42), dash_expected);
        assert_eq!(px48(&unknown_bat, 24, 42), dash_expected);
        assert_eq!(px48(&unknown_bat, 30, 42), dash_expected);

        // Charging bolt alters (33, 26) relative to non-charging icon.
        assert_ne!(px48(&charge_low, 33, 26), px48(&at_15, 33, 26));

        let ksni_pad = render_pad_icon(PadIconKind::Active {
            slot: Some(3),
            accent_rgb: slot_accent_rgb(3),
            battery_percent: Some(60),
            charging: true,
        });
        assert_eq!(ksni_pad.width, 48);
        assert_eq!(ksni_pad.height, 48);
        assert_eq!(ksni_pad.data.len(), 48 * 48 * 4);

        // AltMode (switch_pro / ds4) renders silhouette + digit without battery bar or critical dot.
        let alt_mode = render_pad_icon_buffer(PadIconKind::AltMode {
            slot: Some(2),
            accent_rgb: slot_accent_rgb(2),
        });
        assert_eq!(px48(&alt_mode, 18, 15), [0xFF, 0xFF, 0xFF, 0xFF]);
        assert_eq!(px48(&alt_mode, 4, 38), COLOR_TRANSPARENT);
        assert_eq!(px48(&alt_mode, 20, 42), COLOR_TRANSPARENT);
        assert_eq!(px48(&alt_mode, 41, 7), COLOR_TRANSPARENT);
        assert_ne!(alt_mode.data, unknown_bat.data);
    }
}
