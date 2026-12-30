//! Pure Rust `tiny-skia` two-layer renderers for the stick radar and response curve.
//!
//! Safety invariants:
//! - Every float coordinate is validated with `is_finite()` and clamped before hitting `tiny-skia`.
//! - Stick radar caches static blueprint geometry in `bg_pixmap` and only copies + draws trail/knob
//!   on dirty `seq` ticks (60 Hz max).
//! - Response curve is redrawn solely on user interaction or selection changes.

use std::collections::VecDeque;
use std::fs;
use std::io::Read;
use std::path::{Path, PathBuf};

use slint::{Image, Rgb8Pixel, SharedPixelBuffer};
use supernova_core::model::CurvePoints;
use tiny_skia::{
    Color, FillRule, LineCap, LineJoin, Paint, PathBuilder, Pixmap, Rect, Stroke, Transform,
};

pub const RADAR_SIZE: u32 = 540;
pub const RADAR_MAX_SIZE: u32 = 768;
pub const CURVE_W: u32 = 640;
pub const CURVE_H: u32 = 360;
pub const CURVE_MAX_W: u32 = 800;
pub const CURVE_MAX_H: u32 = 450;
pub const IMU_W: u32 = 680;
pub const IMU_H: u32 = 280;
pub const IMU_MAX_W: u32 = 760;
pub const IMU_MAX_H: u32 = 300;
pub const PAD_DISPLAY_MAX_W: u32 = 880;
pub const PAD_OVERRIDE_MAX_BYTES: u64 = 4 * 1024 * 1024;
pub const PAD_OVERRIDE_MIN_DIM: u32 = 64;
pub const PAD_OVERRIDE_MAX_DIM: u32 = 4096;
pub const BLUEPRINT_BG_RGB: [u8; 3] = [0x0B, 0x13, 0x1E];
/// Fixed IMU X/Y/Z axis palette matching `Theme.imu-{x,y,z}` in `ui/theme.slint`.
pub const IMU_AXIS_COLORS: [[u8; 3]; 3] = [
    [0x38, 0xBD, 0xF8], // X: Sky Blue (#38BDF8)
    [0x22, 0xC5, 0x5E], // Y: Green (#22C55E)
    [0xC0, 0x84, 0xFC], // Z: Purple (#C084FC)
];

#[inline]
pub fn sanitize_f32(v: f32, min: f32, max: f32, fallback: f32) -> f32 {
    if v.is_finite() {
        v.clamp(min, max)
    } else {
        fallback.clamp(min, max)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct RadarBgKey {
    deadzone_begin: u8,
    deadzone_end: u8,
    circular: bool,
}

fn pack_rgba_into_rgb_slot(src_rgba: &[u8], dst_px: &mut [Rgb8Pixel]) {
    for (s_px, d_px) in src_rgba.as_chunks::<4>().0.iter().zip(dst_px.iter_mut()) {
        *d_px = Rgb8Pixel::new(s_px[0], s_px[1], s_px[2]);
    }
}

/// Reusable 2-slot ping-pong `SharedPixelBuffer<Rgb8Pixel>` canvas with `slot_stale_rows` tracking.
/// Steady-state frames perform zero `mmap`/`munmap` allocations and hit `i-slint-renderer-software`'s
/// blend-free contiguous RGB copy path (`TargetPixel::from_rgb`).
pub struct PingPongRgbCanvas {
    width: u32,
    height: u32,
    rgb_slots: [SharedPixelBuffer<Rgb8Pixel>; 2],
    slot_stale_rows: [Option<(usize, usize)>; 2],
    next_slot: usize,
}

impl PingPongRgbCanvas {
    #[must_use]
    pub fn new(width: u32, height: u32) -> Self {
        let w = width.max(1);
        let h = height.max(1);
        Self {
            width: w,
            height: h,
            rgb_slots: [
                SharedPixelBuffer::<Rgb8Pixel>::new(w, h),
                SharedPixelBuffer::<Rgb8Pixel>::new(w, h),
            ],
            slot_stale_rows: [None, None],
            next_slot: 0,
        }
    }

    /// Reallocates both ping-pong slots only when dimensions change.
    pub fn resize(&mut self, width: u32, height: u32) -> bool {
        let w = width.max(1);
        let h = height.max(1);
        if w == self.width && h == self.height {
            return false;
        }
        self.width = w;
        self.height = h;
        self.rgb_slots = [
            SharedPixelBuffer::<Rgb8Pixel>::new(w, h),
            SharedPixelBuffer::<Rgb8Pixel>::new(w, h),
        ];
        self.slot_stale_rows = [None, None];
        self.next_slot = 0;
        true
    }

    /// Seeds both slots from a full RGBA8 background buffer and clears stale-row markers.
    pub fn fill_both_from_rgba(&mut self, bg_rgba: &[u8]) {
        for slot_buf in &mut self.rgb_slots {
            pack_rgba_into_rgb_slot(bg_rgba, slot_buf.make_mut_slice());
        }
        self.slot_stale_rows = [None, None];
    }

    /// Syncs the union of `slot_stale_rows[slot]` (frame N-2) and `curr_rows` (frame N) into the
    /// idle slot, flips `next_slot`, and returns a zero-copy refcounted `Image::from_rgb8`.
    pub fn present_from_rgba(
        &mut self,
        frame_rgba: &[u8],
        curr_rows: Option<(usize, usize)>,
    ) -> Image {
        let w = self.width as usize;
        let stride_rgba = w.saturating_mul(4);
        let slot = self.next_slot;
        let sync_rows = match (self.slot_stale_rows[slot], curr_rows) {
            (Some((a0, a1)), Some((b0, b1))) => Some((a0.min(b0), a1.max(b1))),
            (Some(r), None) | (None, Some(r)) => Some(r),
            (None, None) => None,
        };
        if let Some((y0, y1)) = sync_rows {
            let y1c = y1.min(self.height as usize);
            let src_start = y0.saturating_mul(stride_rgba);
            let src_end = y1c.saturating_mul(stride_rgba).min(frame_rgba.len());
            let dst_px = self.rgb_slots[slot].make_mut_slice();
            let px_start = y0.saturating_mul(w).min(dst_px.len());
            let px_end = y1c.saturating_mul(w).min(dst_px.len());
            if src_start < src_end && px_start < px_end {
                pack_rgba_into_rgb_slot(
                    &frame_rgba[src_start..src_end],
                    &mut dst_px[px_start..px_end],
                );
            }
        }
        self.slot_stale_rows[slot] = curr_rows;
        self.next_slot = slot ^ 1;
        // O(1) refcount bump: UI holds `slot ^ 1`, so `rgb_slots[slot]` stays uniquely owned on next tick.
        Image::from_rgb8(self.rgb_slots[slot].clone())
    }
}

/// Two-layer software renderer for the 125 Hz analog stick radar (1:1 physical RGB8 opaque).
/// Reuses `PingPongRgbCanvas` for zero steady-state `mmap`/`munmap` allocations.
pub struct StickRadarRenderer {
    size: u32,
    bg_key: Option<RadarBgKey>,
    bg_pixmap: Pixmap,
    frame_pixmap: Pixmap,
    canvas: PingPongRgbCanvas,
    prev_dirty_rows: Option<(usize, usize)>,
}

impl StickRadarRenderer {
    #[must_use]
    pub fn new(size: u32) -> Option<Self> {
        let clamped = size.clamp(120, RADAR_MAX_SIZE);
        let bg_pixmap = Pixmap::new(clamped, clamped)?;
        let frame_pixmap = Pixmap::new(clamped, clamped)?;
        Some(Self {
            size: clamped,
            bg_key: None,
            bg_pixmap,
            frame_pixmap,
            canvas: PingPongRgbCanvas::new(clamped, clamped),
            prev_dirty_rows: None,
        })
    }

    #[must_use]
    pub const fn size(&self) -> u32 {
        self.size
    }

    /// Resizes backing pixmaps to match actual 1:1 physical screen pixels (clamped <= 768).
    /// Returns `true` if resized.
    pub fn resize(&mut self, size: u32) -> bool {
        let clamped = size.clamp(120, RADAR_MAX_SIZE);
        if clamped == self.size {
            return false;
        }
        if let (Some(bg), Some(frame)) =
            (Pixmap::new(clamped, clamped), Pixmap::new(clamped, clamped))
        {
            self.size = clamped;
            self.bg_pixmap = bg;
            self.frame_pixmap = frame;
            self.canvas.resize(clamped, clamped);
            self.bg_key = None;
            self.prev_dirty_rows = None;
            true
        } else {
            false
        }
    }

    #[must_use]
    pub fn default_radar() -> Option<Self> {
        Self::new(RADAR_SIZE)
    }

    fn ensure_bg(&mut self, key: RadarBgKey) {
        if self.bg_key == Some(key) {
            return;
        }
        self.bg_key = Some(key);
        let s = self.size as f32;
        // Snap hairlines to physical half-pixel centers so every grid line is an exact 1px stroke.
        let scale = (s / 540.0).max(0.75);
        let cx = (s * 0.5).floor() + 0.5;
        let cy = (s * 0.5).floor() + 0.5;
        let r = (s * 0.43).floor();

        self.bg_pixmap
            .fill(Color::from_rgba8(0x0B, 0x13, 0x1E, 0xFF));

        // Blueprint minor grid (exact 1px crisp hairlines, 12 divisions across radar)
        let mut grid_paint = Paint::default();
        grid_paint.set_color_rgba8(0x38, 0x98, 0xFF, 0x18);
        let grid_stroke = Stroke {
            width: 1.0,
            ..Stroke::default()
        };
        let mut pb = PathBuilder::new();
        let step = (s / 12.0).max(16.0);
        let mut idx = 1u32;
        loop {
            let pos = (idx as f32 * step).floor() + 0.5;
            if pos >= s {
                break;
            }
            pb.move_to(pos, 0.0);
            pb.line_to(pos, s);
            pb.move_to(0.0, pos);
            pb.line_to(s, pos);
            idx += 1;
        }
        if let Some(path) = pb.finish() {
            self.bg_pixmap.stroke_path(
                &path,
                &grid_paint,
                &grid_stroke,
                Transform::identity(),
                None,
            );
        }

        // Outer unit square corners (guides for Raw Square mode)
        let mut sq_paint = Paint::default();
        sq_paint.set_color_rgba8(0x64, 0x74, 0x8B, if key.circular { 0x4C } else { 0xA8 });
        let sq_stroke = Stroke {
            width: if key.circular { 1.2 } else { 1.8 },
            ..Stroke::default()
        };
        let tick = (r * 0.14).floor();
        let mut sq = PathBuilder::new();
        for (sx, sy) in [(-1.0f32, -1.0f32), (1.0, -1.0), (-1.0, 1.0), (1.0, 1.0)] {
            let ex = cx + sx * r;
            let ey = cy + sy * r;
            sq.move_to(ex, ey);
            sq.line_to(ex - sx * tick, ey);
            sq.move_to(ex, ey);
            sq.line_to(ex, ey - sy * tick);
        }
        if let Some(path) = sq.finish() {
            self.bg_pixmap
                .stroke_path(&path, &sq_paint, &sq_stroke, Transform::identity(), None);
        }

        // Filled inner radar disc
        if let Some(disc) = PathBuilder::from_circle(cx, cy, r) {
            let mut disc_paint = Paint::default();
            disc_paint.set_color_rgba8(0x0E, 0x17, 0x26, 0xDC);
            self.bg_pixmap.fill_path(
                &disc,
                &disc_paint,
                FillRule::Winding,
                Transform::identity(),
                None,
            );
        }

        // Concentric rings (25%, 50%, 75%, 100%)
        for (frac, alpha, width) in [
            (0.25f32, 0x36, 1.0f32),
            (0.50f32, 0x52, 1.0f32),
            (0.75f32, 0x3C, 1.0f32),
            (1.00f32, 0xD8, 2.0f32),
        ] {
            if let Some(circle) = PathBuilder::from_circle(cx, cy, r * frac) {
                let mut ring_paint = Paint::default();
                if frac >= 1.0 {
                    ring_paint.set_color_rgba8(0x38, 0x98, 0xFF, alpha);
                } else {
                    ring_paint.set_color_rgba8(0x64, 0x74, 0x8B, alpha);
                }
                let st = Stroke {
                    width: if frac >= 1.0 { width * scale } else { 1.0 },
                    ..Stroke::default()
                };
                self.bg_pixmap
                    .stroke_path(&circle, &ring_paint, &st, Transform::identity(), None);
            }
        }

        // Crosshair axes (exact 1px crisp hairlines)
        let mut ch_paint = Paint::default();
        ch_paint.set_color_rgba8(0x64, 0x74, 0x8B, 0x62);
        let mut ch = PathBuilder::new();
        ch.move_to(cx - r, cy);
        ch.line_to(cx + r, cy);
        ch.move_to(cx, cy - r);
        ch.line_to(cx, cy + r);
        if let Some(path) = ch.finish() {
            self.bg_pixmap
                .stroke_path(&path, &ch_paint, &grid_stroke, Transform::identity(), None);
        }

        // Outer deadzone end ring (if < 100%)
        if key.deadzone_end < 100 {
            let dz_e_r = r * (f32::from(key.deadzone_end.min(100)) / 100.0);
            if let Some(c) = PathBuilder::from_circle(cx, cy, dz_e_r) {
                let mut p = Paint::default();
                p.set_color_rgba8(0xF5, 0x9E, 0x0B, 0x90);
                let st = Stroke {
                    width: 1.5 * scale,
                    ..Stroke::default()
                };
                self.bg_pixmap
                    .stroke_path(&c, &p, &st, Transform::identity(), None);
            }
        }

        // Inner deadzone disc + amber ring
        if key.deadzone_begin > 0 {
            let dz_r = r * (f32::from(key.deadzone_begin.min(100)) / 100.0);
            if let Some(c) = PathBuilder::from_circle(cx, cy, dz_r.max(1.5)) {
                let mut fill_p = Paint::default();
                fill_p.set_color_rgba8(0xF5, 0x9E, 0x0B, 0x24);
                self.bg_pixmap.fill_path(
                    &c,
                    &fill_p,
                    FillRule::Winding,
                    Transform::identity(),
                    None,
                );
                let mut ring_p = Paint::default();
                ring_p.set_color_rgba8(0xF5, 0x9E, 0x0B, 0xE0);
                let st = Stroke {
                    width: 1.6 * scale,
                    ..Stroke::default()
                };
                self.bg_pixmap
                    .stroke_path(&c, &ring_p, &st, Transform::identity(), None);
            }
        }
    }

    /// Renders a live frame restoring only previous dirty rows, drawing batched continuous
    /// polylines, and updating only touched rows of the idle ping-pong `SharedPixelBuffer<Rgb8Pixel>`.
    /// Steady-state calls perform zero heap/mmap allocations.
    pub fn render_frame_image(
        &mut self,
        nx: f32,
        ny: f32,
        trail: &VecDeque<(f32, f32)>,
        deadzone_begin: u8,
        deadzone_end: u8,
        circular: bool,
    ) -> Image {
        let key = RadarBgKey {
            deadzone_begin: deadzone_begin.min(100),
            deadzone_end: deadzone_end.min(100),
            circular,
        };
        let bg_changed = self.bg_key != Some(key);
        self.ensure_bg(key);

        let stride_rgba = (self.size as usize) * 4;
        if bg_changed {
            self.frame_pixmap
                .data_mut()
                .copy_from_slice(self.bg_pixmap.data());
            self.canvas.fill_both_from_rgba(self.bg_pixmap.data());
            self.prev_dirty_rows = None;
        } else if let Some((y0, y1)) = self.prev_dirty_rows.take() {
            let start = y0.saturating_mul(stride_rgba);
            let end = y1
                .saturating_mul(stride_rgba)
                .min(self.bg_pixmap.data().len());
            if start < end {
                self.frame_pixmap.data_mut()[start..end]
                    .copy_from_slice(&self.bg_pixmap.data()[start..end]);
            }
        }

        let s = self.size as f32;
        let scale = (s / 540.0).max(0.75);
        let cx = (s * 0.5).floor() + 0.5;
        let cy = (s * 0.5).floor() + 0.5;
        let r = (s * 0.43).floor();

        let mut dirty_min_y = s;
        let mut dirty_max_y = 0.0f32;
        let mut mark_y = |y: f32, pad: f32| {
            dirty_min_y = dirty_min_y.min(y - pad);
            dirty_max_y = dirty_max_y.max(y + pad);
        };

        // Batched continuous-polyline trail rendering (4 alpha buckets; avoids per-segment endcap tessellation).
        const BUCKETS: usize = 4;
        let n = trail.len();
        if n > 1 {
            let stroke = Stroke {
                width: 2.6 * scale,
                line_cap: LineCap::Round,
                line_join: LineJoin::Round,
                ..Stroke::default()
            };
            let trail_pad = 3.0 * scale + 2.0;
            for bucket in 0..BUCKETS {
                let start_i = 1 + ((n - 1) * bucket) / BUCKETS;
                let end_i = 1 + ((n - 1) * (bucket + 1)) / BUCKETS;
                if start_i >= end_i {
                    continue;
                }
                let mut cyan_pb = PathBuilder::new();
                let mut amber_pb = PathBuilder::new();
                let mut has_cyan = false;
                let mut has_amber = false;
                let mut prev_amber: Option<bool> = None;
                for i in start_i..end_i {
                    let (rx0, ry0) = trail[i - 1];
                    let (rx1, ry1) = trail[i];
                    let x0 = sanitize_f32(rx0, -1.0, 1.0, 0.0);
                    let y0 = sanitize_f32(ry0, -1.0, 1.0, 0.0);
                    let x1 = sanitize_f32(rx1, -1.0, 1.0, 0.0);
                    let y1 = sanitize_f32(ry1, -1.0, 1.0, 0.0);
                    let px0 = cx + x0 * r;
                    let py0 = cy + y0 * r;
                    let px1 = cx + x1 * r;
                    let py1 = cy + y1 * r;
                    mark_y(py0, trail_pad);
                    mark_y(py1, trail_pad);
                    let is_amber = x1 * x1 + y1 * y1 > 1.02 * 1.02;
                    if is_amber {
                        if prev_amber != Some(true) {
                            amber_pb.move_to(px0, py0);
                        }
                        amber_pb.line_to(px1, py1);
                        has_amber = true;
                    } else {
                        if prev_amber != Some(false) {
                            cyan_pb.move_to(px0, py0);
                        }
                        cyan_pb.line_to(px1, py1);
                        has_cyan = true;
                    }
                    prev_amber = Some(is_amber);
                }
                let frac = (bucket as f32 + 0.75) / BUCKETS as f32;
                let alpha = (sanitize_f32(0.14 + 0.76 * frac, 0.0, 1.0, 0.5) * 255.0).round() as u8;
                if has_cyan && let Some(path) = cyan_pb.finish() {
                    let mut p = Paint::default();
                    p.set_color_rgba8(0x00, 0xD2, 0xFF, alpha);
                    self.frame_pixmap
                        .stroke_path(&path, &p, &stroke, Transform::identity(), None);
                }
                if has_amber && let Some(path) = amber_pb.finish() {
                    let mut p = Paint::default();
                    p.set_color_rgba8(0xF5, 0x9E, 0x0B, alpha);
                    self.frame_pixmap
                        .stroke_path(&path, &p, &stroke, Transform::identity(), None);
                }
            }
        }

        // Live knob crosshair + dot
        let knx = sanitize_f32(nx, -1.0, 1.0, 0.0);
        let kny = sanitize_f32(ny, -1.0, 1.0, 0.0);
        let kx = cx + knx * r;
        let ky = cy + kny * r;
        let outside = (knx * knx + kny * kny).sqrt() > 1.02;

        // Subtle live tracking hairlines (exact 1px)
        let mut hair_p = Paint::default();
        hair_p.set_color_rgba8(0x00, 0xD2, 0xFF, 0x50);
        let mut hair = PathBuilder::new();
        let hair_len = (18.0 * scale).floor();
        mark_y(ky, hair_len + 4.0);
        hair.move_to(kx - hair_len, ky);
        hair.line_to(kx + hair_len, ky);
        hair.move_to(kx, ky - hair_len);
        hair.line_to(kx, ky + hair_len);
        if let Some(path) = hair.finish() {
            let st = Stroke {
                width: 1.0,
                ..Stroke::default()
            };
            self.frame_pixmap
                .stroke_path(&path, &hair_p, &st, Transform::identity(), None);
        }

        // Knob dot with dark crisp ring
        let knob_r = 8.5 * scale;
        mark_y(ky, knob_r + 4.0 * scale);
        if let Some(dot) = PathBuilder::from_circle(kx, ky, knob_r) {
            let mut fill_p = Paint::default();
            if outside {
                fill_p.set_color_rgba8(0xF5, 0x9E, 0x0B, 0xFF);
            } else {
                fill_p.set_color_rgba8(0x00, 0xD2, 0xFF, 0xFF);
            }
            self.frame_pixmap.fill_path(
                &dot,
                &fill_p,
                FillRule::Winding,
                Transform::identity(),
                None,
            );

            let mut rim_p = Paint::default();
            rim_p.set_color_rgba8(0x0B, 0x10, 0x17, 0xFF);
            let st = Stroke {
                width: 2.0 * scale,
                ..Stroke::default()
            };
            self.frame_pixmap
                .stroke_path(&dot, &rim_p, &st, Transform::identity(), None);
        }

        let curr_rows = if dirty_min_y <= dirty_max_y {
            let y0 = dirty_min_y.floor().max(0.0) as usize;
            let y1 = (dirty_max_y.ceil().max(0.0) as usize).min(self.size as usize);
            self.prev_dirty_rows = Some((y0, y1));
            Some((y0, y1))
        } else {
            None
        };

        self.canvas
            .present_from_rgba(self.frame_pixmap.data(), curr_rows)
    }
}

/// Live stacked IMU waveform plotter (`GYRO` + `ACCEL`, 3 continuous polylines each)
/// backed by `PingPongRgbCanvas` (`<= 760×300`, `LineCap::Butt`, `LineJoin::Bevel`).
pub struct ImuPlotRenderer {
    width: u32,
    height: u32,
    bg_ready: bool,
    bg_pixmap: Pixmap,
    frame_pixmap: Pixmap,
    canvas: PingPongRgbCanvas,
}

impl ImuPlotRenderer {
    #[must_use]
    pub fn new(width: u32, height: u32) -> Option<Self> {
        let w = width.clamp(240, IMU_MAX_W);
        let h = height.clamp(160, IMU_MAX_H);
        let bg_pixmap = Pixmap::new(w, h)?;
        let frame_pixmap = Pixmap::new(w, h)?;
        Some(Self {
            width: w,
            height: h,
            bg_ready: false,
            bg_pixmap,
            frame_pixmap,
            canvas: PingPongRgbCanvas::new(w, h),
        })
    }

    #[cfg(test)]
    #[must_use]
    pub const fn size(&self) -> (u32, u32) {
        (self.width, self.height)
    }

    pub fn resize(&mut self, width: u32, height: u32) -> bool {
        let w = width.clamp(240, IMU_MAX_W);
        let h = height.clamp(160, IMU_MAX_H);
        if w == self.width && h == self.height {
            return false;
        }
        if let (Some(bg), Some(frame)) = (Pixmap::new(w, h), Pixmap::new(w, h)) {
            self.width = w;
            self.height = h;
            self.bg_pixmap = bg;
            self.frame_pixmap = frame;
            self.canvas.resize(w, h);
            self.bg_ready = false;
            true
        } else {
            false
        }
    }

    fn ensure_bg(&mut self) {
        if self.bg_ready {
            return;
        }
        self.bg_ready = true;
        let w = self.width as f32;
        let h = self.height as f32;
        self.bg_pixmap
            .fill(Color::from_rgba8(0x0B, 0x13, 0x1E, 0xFF));

        let pad_x = 12.0f32;
        let pad_y = 10.0f32;
        let gap = 14.0f32;
        let sub_h = ((h - pad_y * 2.0 - gap) * 0.5).max(40.0);
        let sub_w = (w - pad_x * 2.0).max(80.0);

        let mut grid_paint = Paint::default();
        grid_paint.set_color_rgba8(0x38, 0x98, 0xFF, 0x22);
        let grid_stroke = Stroke {
            width: 1.0,
            ..Stroke::default()
        };

        let mut zero_paint = Paint::default();
        zero_paint.set_color_rgba8(0x64, 0x74, 0x8B, 0x78);

        let mut well_paint = Paint::default();
        well_paint.set_color_rgba8(0x0E, 0x17, 0x26, 0xEE);

        let mut border_paint = Paint::default();
        border_paint.set_color_rgba8(0x24, 0x34, 0x47, 0xFF);

        for band in 0..2 {
            let top = pad_y + (band as f32) * (sub_h + gap);
            if let Some(rect) = Rect::from_xywh(pad_x, top, sub_w, sub_h) {
                self.bg_pixmap
                    .fill_rect(rect, &well_paint, Transform::identity(), None);
                let mut bp = PathBuilder::new();
                bp.push_rect(rect);
                if let Some(path) = bp.finish() {
                    self.bg_pixmap.stroke_path(
                        &path,
                        &border_paint,
                        &grid_stroke,
                        Transform::identity(),
                        None,
                    );
                }
            }
            let mut gp = PathBuilder::new();
            for i in 1..4 {
                let gx = (pad_x + sub_w * (i as f32 / 4.0)).floor() + 0.5;
                gp.move_to(gx, top);
                gp.line_to(gx, top + sub_h);
            }
            for frac in [0.25f32, 0.75f32] {
                let gy = (top + sub_h * frac).floor() + 0.5;
                gp.move_to(pad_x, gy);
                gp.line_to(pad_x + sub_w, gy);
            }
            if let Some(path) = gp.finish() {
                self.bg_pixmap.stroke_path(
                    &path,
                    &grid_paint,
                    &grid_stroke,
                    Transform::identity(),
                    None,
                );
            }
            let mid_y = (top + sub_h * 0.5).floor() + 0.5;
            let mut zp = PathBuilder::new();
            zp.move_to(pad_x, mid_y);
            zp.line_to(pad_x + sub_w, mid_y);
            if let Some(path) = zp.finish() {
                self.bg_pixmap.stroke_path(
                    &path,
                    &zero_paint,
                    &grid_stroke,
                    Transform::identity(),
                    None,
                );
            }
        }
        self.canvas.fill_both_from_rgba(self.bg_pixmap.data());
    }

    fn draw_series(
        pixmap: &mut Pixmap,
        samples: &VecDeque<[i16; 3]>,
        left: f32,
        top: f32,
        width: f32,
        height: f32,
        scale_max: f32,
    ) {
        if samples.len() < 2 {
            return;
        }
        let n = samples.len();
        let inv_n = 1.0 / (n.saturating_sub(1).max(1) as f32);
        let mid_y = top + height * 0.5;
        let half_h = (height * 0.44).max(8.0);
        let inv_scale = 1.0 / scale_max.max(1.0);
        let stroke = Stroke {
            width: 1.75,
            line_cap: LineCap::Butt,
            line_join: LineJoin::Bevel,
            ..Stroke::default()
        };
        for (axis, &[r, g, b]) in IMU_AXIS_COLORS.iter().enumerate() {
            let mut pb = PathBuilder::new();
            for (i, sample) in samples.iter().enumerate() {
                let x = left + width * (i as f32) * inv_n;
                let norm = sanitize_f32(f32::from(sample[axis]) * inv_scale, -1.0, 1.0, 0.0);
                let y = mid_y - norm * half_h;
                if i == 0 {
                    pb.move_to(x, y);
                } else {
                    pb.line_to(x, y);
                }
            }
            if let Some(path) = pb.finish() {
                let mut paint = Paint::default();
                paint.set_color_rgba8(r, g, b, 0xEE);
                pixmap.stroke_path(&path, &paint, &stroke, Transform::identity(), None);
            }
        }
    }

    /// Renders stacked `GYRO` (top) and `ACCEL` (bottom) 3-axis continuous polylines.
    pub fn render_frame_image(
        &mut self,
        gyro_history: &VecDeque<[i16; 3]>,
        accel_history: &VecDeque<[i16; 3]>,
    ) -> Image {
        self.ensure_bg();
        let pad_x = 12.0f32;
        let pad_y = 10.0f32;
        let gap = 14.0f32;
        let sub_h = ((self.height as f32 - pad_y * 2.0 - gap) * 0.5).max(40.0);
        let sub_w = (self.width as f32 - pad_x * 2.0).max(80.0);

        let y0 = pad_y.floor().max(0.0) as usize;
        let y1 = (self.height as usize).saturating_sub(pad_y.floor() as usize);
        let stride_rgba = (self.width as usize).saturating_mul(4);
        let start = y0.saturating_mul(stride_rgba);
        let end = y1
            .saturating_mul(stride_rgba)
            .min(self.bg_pixmap.data().len());
        if start < end {
            self.frame_pixmap.data_mut()[start..end]
                .copy_from_slice(&self.bg_pixmap.data()[start..end]);
        }

        // Auto-fit gyro (+/- 8000 LSB ~ 488 dps default, covering ±473 dps peaks measured on hardware)
        // & accel (+/- 6600 LSB default ~ 1.6g on T4NPro 4096 LSB/g ±8g).
        let mut gyro_peak = 8000.0f32;
        for s in gyro_history {
            for v in s {
                gyro_peak = gyro_peak.max(f32::from(*v).abs());
            }
        }
        let mut accel_peak = 6000.0f32;
        for s in accel_history {
            for v in s {
                accel_peak = accel_peak.max(f32::from(*v).abs());
            }
        }

        Self::draw_series(
            &mut self.frame_pixmap,
            gyro_history,
            pad_x,
            pad_y,
            sub_w,
            sub_h,
            gyro_peak * 1.1,
        );
        Self::draw_series(
            &mut self.frame_pixmap,
            accel_history,
            pad_x,
            pad_y + sub_h + gap,
            sub_w,
            sub_h,
            accel_peak * 1.1,
        );

        self.canvas
            .present_from_rgba(self.frame_pixmap.data(), Some((y0, y1)))
    }
}

/// Validates PNG magic signature and IHDR dimensions *before* full decoding (anti-bomb guard).
pub fn validate_png_header(header: &[u8]) -> Result<(u32, u32), String> {
    const PNG_SIG: [u8; 8] = [0x89, b'P', b'N', b'G', b'\r', b'\n', 0x1A, b'\n'];
    if header.len() < 24 {
        return Err("PNG file truncated (< 24 bytes)".to_owned());
    }
    if header[0..8] != PNG_SIG {
        return Err("invalid PNG signature".to_owned());
    }
    if &header[12..16] != b"IHDR" {
        return Err("missing PNG IHDR chunk".to_owned());
    }
    let width = u32::from_be_bytes([header[16], header[17], header[18], header[19]]);
    let height = u32::from_be_bytes([header[20], header[21], header[22], header[23]]);
    if !(PAD_OVERRIDE_MIN_DIM..=PAD_OVERRIDE_MAX_DIM).contains(&width)
        || !(PAD_OVERRIDE_MIN_DIM..=PAD_OVERRIDE_MAX_DIM).contains(&height)
    {
        return Err(format!(
            "PNG dimensions {width}x{height} outside {PAD_OVERRIDE_MIN_DIM}..={PAD_OVERRIDE_MAX_DIM}"
        ));
    }
    Ok((width, height))
}

/// Resolves `$XDG_CONFIG_HOME/supernova-ctl/pad_base.png` (fallback `~/.config/...`).
#[must_use]
pub fn pad_base_override_path() -> Option<PathBuf> {
    if let Some(xdg) = std::env::var_os("XDG_CONFIG_HOME").filter(|v| !v.is_empty()) {
        return Some(
            PathBuf::from(xdg)
                .join("supernova-ctl")
                .join("pad_base.png"),
        );
    }
    let home = std::env::var_os("HOME").filter(|v| !v.is_empty())?;
    Some(
        PathBuf::from(home)
            .join(".config")
            .join("supernova-ctl")
            .join("pad_base.png"),
    )
}

/// Validates and loads an optional user override PNG without following symlinks.
/// Returns `Ok(Some((rgba, w, h)))` on valid override, `Ok(None)` if absent, or `Err(reason)` if rejected.
pub fn load_pad_base_override_at(path: &Path) -> Result<Option<(Vec<u8>, u32, u32)>, String> {
    let meta = match fs::symlink_metadata(path) {
        Ok(m) => m,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(None),
        Err(e) => return Err(format!("override stat failed: {e}")),
    };
    if meta.file_type().is_symlink() || !meta.is_file() {
        return Err("override must be a regular non-symlink file".to_owned());
    }
    if meta.len() > PAD_OVERRIDE_MAX_BYTES {
        return Err(format!(
            "override exceeds {} MiB limit ({} B)",
            PAD_OVERRIDE_MAX_BYTES / (1024 * 1024),
            meta.len()
        ));
    }
    let mut header = [0u8; 24];
    {
        let mut f = fs::File::open(path).map_err(|e| format!("override open failed: {e}"))?;
        f.read_exact(&mut header)
            .map_err(|e| format!("override header read failed: {e}"))?;
    }
    let (hdr_w, hdr_h) = validate_png_header(&header)?;
    let img = Image::load_from_path(path).map_err(|_| "override PNG decode failed".to_owned())?;
    let buf = img
        .to_rgba8()
        .ok_or_else(|| "override PNG has no readable RGBA8 pixels".to_owned())?;
    let (w, h) = (buf.width(), buf.height());
    if w != hdr_w || h != hdr_h {
        return Err("override PNG dimensions mismatch IHDR".to_owned());
    }
    Ok(Some((buf.as_bytes().to_vec(), w, h)))
}

/// Lightweight 2-stage separable CPU box/area downscaler (zero external crates).
/// Stage 1 integrates horizontally into an `f32` premultiplied RGBA strip buffer (`dst_w × src_h`).
/// Stage 2 integrates vertically and alpha-composites onto opaque `bg_rgb` (`dst_w × dst_h` `Rgb8Pixel`).
#[must_use]
pub fn downscale_rgba_area_to_rgb8(
    src_rgba: &[u8],
    src_w: u32,
    src_h: u32,
    dst_w: u32,
    dst_h: u32,
    bg_rgb: [u8; 3],
) -> SharedPixelBuffer<Rgb8Pixel> {
    let dw = dst_w.max(1);
    let dh = dst_h.max(1);
    let mut out = SharedPixelBuffer::<Rgb8Pixel>::new(dw, dh);
    let bg_r = f32::from(bg_rgb[0]);
    let bg_g = f32::from(bg_rgb[1]);
    let bg_b = f32::from(bg_rgb[2]);
    let expected = (src_w as usize)
        .saturating_mul(src_h as usize)
        .saturating_mul(4);
    if src_w == 0 || src_h == 0 || src_rgba.len() < expected {
        out.make_mut_slice()
            .fill(Rgb8Pixel::new(bg_rgb[0], bg_rgb[1], bg_rgb[2]));
        return out;
    }

    let sw = src_w as usize;
    let sh = src_h as usize;
    let dw_u = dw as usize;
    let dh_u = dh as usize;

    // Fast path: 1:1 size (composite straight RGBA onto opaque blueprint bg).
    if sw == dw_u && sh == dh_u {
        let dst = out.make_mut_slice();
        for (s_px, d_px) in src_rgba.as_chunks::<4>().0.iter().zip(dst.iter_mut()) {
            let a = f32::from(s_px[3]) * (1.0 / 255.0);
            let inv_a = 1.0 - a;
            let r = (f32::from(s_px[0]) * a + bg_r * inv_a)
                .round()
                .clamp(0.0, 255.0) as u8;
            let g = (f32::from(s_px[1]) * a + bg_g * inv_a)
                .round()
                .clamp(0.0, 255.0) as u8;
            let b = (f32::from(s_px[2]) * a + bg_b * inv_a)
                .round()
                .clamp(0.0, 255.0) as u8;
            *d_px = Rgb8Pixel::new(r, g, b);
        }
        return out;
    }

    // Stage 1: horizontal box/area resample into premultiplied RGBA f32 buffer (dw × sh).
    let mut horiz = vec![[0.0f32; 4]; dw_u.saturating_mul(sh)];
    let scale_x = sw as f32 / dw_u as f32;
    for y in 0..sh {
        let row_off = y * sw * 4;
        let h_row_off = y * dw_u;
        for dx in 0..dw_u {
            let x0 = dx as f32 * scale_x;
            let x1 = ((dx + 1) as f32 * scale_x).min(sw as f32);
            let ix0 = x0.floor() as usize;
            let ix1 = (x1.ceil() as usize).min(sw);
            let mut acc = [0.0f32; 4];
            let mut w_sum = 0.0f32;
            for sx in ix0..ix1 {
                let left = x0.max(sx as f32);
                let right = x1.min((sx + 1) as f32);
                let wt = (right - left).max(0.0);
                if wt <= 0.0 {
                    continue;
                }
                let p = row_off + sx * 4;
                let a = f32::from(src_rgba[p + 3]) * (1.0 / 255.0);
                acc[0] += f32::from(src_rgba[p]) * a * wt;
                acc[1] += f32::from(src_rgba[p + 1]) * a * wt;
                acc[2] += f32::from(src_rgba[p + 2]) * a * wt;
                acc[3] += a * wt;
                w_sum += wt;
            }
            if w_sum > 0.0 {
                let inv_w = 1.0 / w_sum;
                horiz[h_row_off + dx] = [
                    acc[0] * inv_w,
                    acc[1] * inv_w,
                    acc[2] * inv_w,
                    acc[3] * inv_w,
                ];
            }
        }
    }

    // Stage 2: vertical box/area resample + composite onto opaque background.
    let scale_y = sh as f32 / dh_u as f32;
    let dst = out.make_mut_slice();
    for dy in 0..dh_u {
        let y0 = dy as f32 * scale_y;
        let y1 = ((dy + 1) as f32 * scale_y).min(sh as f32);
        let iy0 = y0.floor() as usize;
        let iy1 = (y1.ceil() as usize).min(sh);
        let dst_row = dy * dw_u;
        for dx in 0..dw_u {
            let mut acc = [0.0f32; 4];
            let mut w_sum = 0.0f32;
            for sy in iy0..iy1 {
                let top = y0.max(sy as f32);
                let bot = y1.min((sy + 1) as f32);
                let wt = (bot - top).max(0.0);
                if wt <= 0.0 {
                    continue;
                }
                let px = horiz[sy * dw_u + dx];
                acc[0] += px[0] * wt;
                acc[1] += px[1] * wt;
                acc[2] += px[2] * wt;
                acc[3] += px[3] * wt;
                w_sum += wt;
            }
            if w_sum > 0.0 {
                let inv_w = 1.0 / w_sum;
                let a = (acc[3] * inv_w).clamp(0.0, 1.0);
                let inv_a = 1.0 - a;
                let r = (acc[0] * inv_w + bg_r * inv_a).round().clamp(0.0, 255.0) as u8;
                let g = (acc[1] * inv_w + bg_g * inv_a).round().clamp(0.0, 255.0) as u8;
                let b = (acc[2] * inv_w + bg_b * inv_a).round().clamp(0.0, 255.0) as u8;
                dst[dst_row + dx] = Rgb8Pixel::new(r, g, b);
            } else {
                dst[dst_row + dx] = Rgb8Pixel::new(bg_rgb[0], bg_rgb[1], bg_rgb[2]);
            }
        }
    }
    out
}

/// Converts wire HSV (`wire_hue: 0..=255`, `sat_pct: 0..=100`, `val_pct: 0..=100`) to sRGB swatch.
#[must_use]
pub fn hsv_to_rgb(wire_hue: u8, sat_pct: u8, val_pct: u8) -> (u8, u8, u8) {
    let h = (f32::from(wire_hue) / 255.0) * 6.0;
    let s = (f32::from(sat_pct.min(100)) / 100.0).clamp(0.0, 1.0);
    let v = (f32::from(val_pct.min(100)) / 100.0).clamp(0.0, 1.0);
    let c = v * s;
    let x = c * (1.0 - ((h % 2.0) - 1.0).abs());
    let m = v - c;
    let (r1, g1, b1) = if h < 1.0 {
        (c, x, 0.0)
    } else if h < 2.0 {
        (x, c, 0.0)
    } else if h < 3.0 {
        (0.0, c, x)
    } else if h < 4.0 {
        (0.0, x, c)
    } else if h < 5.0 {
        (x, 0.0, c)
    } else {
        (c, 0.0, x)
    };
    (
        ((r1 + m) * 255.0).round().clamp(0.0, 255.0) as u8,
        ((g1 + m) * 255.0).round().clamp(0.0, 255.0) as u8,
        ((b1 + m) * 255.0).round().clamp(0.0, 255.0) as u8,
    )
}

/// Software renderer for the 3-point response curve plot (redrawn only on user interaction).
pub struct ResponseCurveRenderer {
    width: u32,
    height: u32,
    pixmap: Pixmap,
}

impl ResponseCurveRenderer {
    #[must_use]
    pub fn new(width: u32, height: u32) -> Option<Self> {
        let w = width.clamp(120, CURVE_MAX_W);
        let h = height.clamp(80, CURVE_MAX_H);
        let pixmap = Pixmap::new(w, h)?;
        Some(Self {
            width: w,
            height: h,
            pixmap,
        })
    }

    /// Resizes backing pixmap to match actual 1:1 physical plot pixels. Returns `true` if resized.
    pub fn resize(&mut self, width: u32, height: u32) -> bool {
        let w = width.clamp(120, CURVE_MAX_W);
        let h = height.clamp(80, CURVE_MAX_H);
        if w == self.width && h == self.height {
            return false;
        }
        if let Some(pm) = Pixmap::new(w, h) {
            self.width = w;
            self.height = h;
            self.pixmap = pm;
            true
        } else {
            false
        }
    }

    #[must_use]
    pub fn default_curve() -> Option<Self> {
        Self::new(CURVE_W, CURVE_H)
    }

    pub fn render(&mut self, points: &CurvePoints) -> (&[u8], u32, u32) {
        let w = self.width as f32;
        let h = self.height as f32;

        self.pixmap.fill(Color::from_rgba8(0x0B, 0x10, 0x17, 0xFF));

        // Deadzone vertical amber bands
        let dz_b = sanitize_f32(
            f32::from(points.begin_deadzone.min(100)) / 100.0,
            0.0,
            1.0,
            0.0,
        );
        let dz_e = sanitize_f32(
            f32::from(points.end_deadzone.min(100)) / 100.0,
            0.0,
            1.0,
            1.0,
        );
        let mut dz_paint = Paint::default();
        dz_paint.set_color_rgba8(0xF5, 0x9E, 0x0B, 0x22);
        if dz_b > 0.001
            && let Some(rect) = Rect::from_ltrb(0.0, 0.0, w * dz_b, h)
        {
            self.pixmap
                .fill_rect(rect, &dz_paint, Transform::identity(), None);
        }
        if dz_e < 0.999
            && let Some(rect) = Rect::from_ltrb(w * dz_e, 0.0, w, h)
        {
            self.pixmap
                .fill_rect(rect, &dz_paint, Transform::identity(), None);
        }

        // 4x4 grid snapped to physical half-pixel centers (exact 1px hairlines)
        let mut grid_paint = Paint::default();
        grid_paint.set_color_rgba8(0x24, 0x34, 0x47, 0xC0);
        let grid_stroke = Stroke {
            width: 1.0,
            ..Stroke::default()
        };
        let mut grid = PathBuilder::new();
        for i in 1..4 {
            let frac = i as f32 / 4.0;
            let gx = (w * frac).floor() + 0.5;
            let gy = (h * frac).floor() + 0.5;
            grid.move_to(gx, 0.0);
            grid.line_to(gx, h);
            grid.move_to(0.0, gy);
            grid.line_to(w, gy);
        }
        if let Some(path) = grid.finish() {
            self.pixmap.stroke_path(
                &path,
                &grid_paint,
                &grid_stroke,
                Transform::identity(),
                None,
            );
        }

        // Diagonal linear reference (exact 1px anti-aliased)
        let mut ref_paint = Paint::default();
        ref_paint.set_color_rgba8(0x47, 0x55, 0x69, 0x80);
        let mut ref_pb = PathBuilder::new();
        ref_pb.move_to(0.0, h);
        ref_pb.line_to(w, 0.0);
        if let Some(path) = ref_pb.finish() {
            self.pixmap
                .stroke_path(&path, &ref_paint, &grid_stroke, Transform::identity(), None);
        }

        let to_px = |x: u8, y: u8| -> (f32, f32) {
            let nx = sanitize_f32(f32::from(x.min(100)) / 100.0, 0.0, 1.0, 0.0);
            let ny = sanitize_f32(f32::from(y.min(100)) / 100.0, 0.0, 1.0, 0.0);
            (nx * w, (1.0 - ny) * h)
        };

        let pts = [
            (0.0f32, h),
            to_px(points.control_points[0].0, points.control_points[0].1),
            to_px(points.control_points[1].0, points.control_points[1].1),
            to_px(points.control_points[2].0, points.control_points[2].1),
            (w, 0.0f32),
        ];

        // Translucent fill under curve
        let mut area = PathBuilder::new();
        area.move_to(0.0, h);
        for &(px, py) in &pts[1..] {
            area.line_to(px, py);
        }
        area.line_to(w, h);
        area.close();
        if let Some(path) = area.finish() {
            let mut fill_p = Paint::default();
            fill_p.set_color_rgba8(0x00, 0xD2, 0xFF, 0x2E);
            self.pixmap.fill_path(
                &path,
                &fill_p,
                FillRule::Winding,
                Transform::identity(),
                None,
            );
        }

        // Main cyan curve stroke (1:1 physical pixels — zero nearest-neighbor stair-stepping!)
        let mut line = PathBuilder::new();
        line.move_to(pts[0].0, pts[0].1);
        for &(px, py) in &pts[1..] {
            line.line_to(px, py);
        }
        if let Some(path) = line.finish() {
            let mut line_p = Paint::default();
            line_p.set_color_rgba8(0x00, 0xD2, 0xFF, 0xFF);
            let st = Stroke {
                width: 2.5,
                line_cap: LineCap::Round,
                line_join: LineJoin::Round,
                ..Stroke::default()
            };
            self.pixmap
                .stroke_path(&path, &line_p, &st, Transform::identity(), None);
        }

        (self.pixmap.data(), self.width, self.height)
    }
}

/// Applies a named response curve preset (0=Linear, 1=Smooth, 2=Fast, 3=Custom).
pub fn apply_curve_preset(
    points: &mut CurvePoints,
    curve_type: &mut u8,
    curvature: &mut u8,
    preset: i32,
) {
    match preset {
        0 => {
            *curve_type = 0;
            points.control_points = [(30, 30), (50, 50), (70, 70)];
            *curvature = 50;
        }
        1 => {
            *curve_type = 1;
            points.control_points = [(30, 22), (55, 48), (78, 82)];
            *curvature = 45;
        }
        2 => {
            *curve_type = 2;
            points.control_points = [(25, 42), (50, 72), (75, 90)];
            *curvature = 70;
        }
        _ => {
            *curve_type = 3;
        }
    }
}

/// Picks the nearest control point index (`0..=2`) to normalized `(norm_x, norm_y)`.
#[must_use]
pub fn nearest_control_point(points: &CurvePoints, norm_x: f32, norm_y: f32) -> usize {
    let tx = sanitize_f32(norm_x, 0.0, 1.0, 0.5) * 100.0;
    let ty = sanitize_f32(norm_y, 0.0, 1.0, 0.5) * 100.0;
    let mut best_idx = 0usize;
    let mut best_d2 = f32::INFINITY;
    for (i, &(px, py)) in points.control_points.iter().enumerate() {
        let dx = tx - f32::from(px);
        let dy = ty - f32::from(py);
        let d2 = dx * dx + dy * dy;
        if d2 < best_d2 {
            best_d2 = d2;
            best_idx = i;
        }
    }
    best_idx
}

/// Moves control point `idx` while strictly preserving monotonicity `0 < p1.x < p2.x < p3.x < 100`.
/// Returns `true` when the point changed.
pub fn move_control_point(
    points: &mut CurvePoints,
    curve_type: &mut u8,
    idx: usize,
    norm_x: f32,
    norm_y: f32,
) -> bool {
    if idx >= 3 {
        return false;
    }
    let nx = (sanitize_f32(norm_x, 0.0, 1.0, 0.5) * 100.0).round() as u8;
    let ny = (sanitize_f32(norm_y, 0.0, 1.0, 0.5) * 100.0).round() as u8;
    let min_x = if idx == 0 {
        1
    } else {
        points.control_points[idx - 1].0.saturating_add(1)
    };
    let max_x = if idx == 2 {
        99
    } else {
        points.control_points[idx + 1].0.saturating_sub(1)
    };
    let clamped_x = nx.clamp(min_x, max_x.max(min_x));
    if (clamped_x, ny) != points.control_points[idx] {
        points.control_points[idx] = (clamped_x, ny);
        *curve_type = 3; // Custom
        true
    } else {
        false
    }
}

#[cfg(test)]
pub(crate) fn parse_theme_hex_color(theme_slint: &str, token: &str) -> [u8; 3] {
    let needle = format!("{token}: #");
    let rest = theme_slint
        .split_once(&needle)
        .map(|(_, r)| r)
        .unwrap_or_else(|| panic!("missing theme token '{token}'"));
    let hex = rest
        .get(..6)
        .unwrap_or_else(|| panic!("short hex color for '{token}'"));
    [
        u8::from_str_radix(&hex[0..2], 16).expect("red hex"),
        u8::from_str_radix(&hex[2..4], 16).expect("green hex"),
        u8::from_str_radix(&hex[4..6], 16).expect("blue hex"),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_curve() -> CurvePoints {
        CurvePoints {
            begin_deadzone: 5,
            begin_anti_deadzone: 0,
            control_points: [(30, 30), (50, 50), (70, 70)],
            end_deadzone: 95,
            end_anti_deadzone: 100,
        }
    }

    #[test]
    fn sanitize_rejects_nan_and_inf() {
        assert_eq!(sanitize_f32(f32::NAN, -1.0, 1.0, 0.0), 0.0);
        assert_eq!(sanitize_f32(f32::INFINITY, -1.0, 1.0, 0.0), 0.0);
        assert_eq!(sanitize_f32(f32::NEG_INFINITY, 0.0, 1.0, 0.5), 0.5);
        assert_eq!(sanitize_f32(2.5, -1.0, 1.0, 0.0), 1.0);
    }

    #[test]
    fn radar_handles_nan_and_renders_two_layer_trail() {
        let mut radar = StickRadarRenderer::new(180).expect("radar allocation");
        let mut trail = VecDeque::new();
        trail.push_back((0.0, 0.0));
        trail.push_back((0.5, 0.5));
        trail.push_back((f32::NAN, f32::INFINITY));
        trail.push_back((1.1, 0.0));
        let img = radar.render_frame_image(f32::NAN, 0.2, &trail, 10, 100, true);
        assert_eq!((img.size().width, img.size().height), (180, 180));

        // Verify ping-pong frame N-2 ghosting prevention when knob jumps across the canvas.
        let empty = VecDeque::new();
        let _ = radar.render_frame_image(0.0, -0.9, &empty, 5, 100, true);
        let _ = radar.render_frame_image(0.0, 0.9, &empty, 5, 100, true);
        let _ = radar.render_frame_image(0.0, 0.0, &empty, 5, 100, true);
        let _ = radar.render_frame_image(0.0, 0.0, &empty, 5, 100, true);
        let slot_a = radar.canvas.rgb_slots[0].as_slice();
        let slot_b = radar.canvas.rgb_slots[1].as_slice();
        // Top-knob row area in both slots must return cleanly to background after knob returns to center.
        let top_sample_idx = (18usize * 180usize) + 90usize;
        assert_eq!(slot_a[top_sample_idx], slot_b[top_sample_idx]);

        // Verify capped 768x768 continuous-polyline + ping-pong RGB8 frame budget.
        assert!(radar.resize(1050)); // must clamp to RADAR_MAX_SIZE (768)
        assert_eq!(radar.size(), RADAR_MAX_SIZE);
        let mut full_trail = VecDeque::with_capacity(128);
        for i in 0..128 {
            let a = (i as f32) * 0.1;
            full_trail.push_back((a.cos() * 0.85, a.sin() * 0.85));
        }
        // Warm up bg cache once.
        let _ = radar.render_frame_image(0.85, 0.0, &full_trail, 5, 100, true);
        let t0 = std::time::Instant::now();
        for i in 0..20 {
            let off = (i as f32) * 0.002;
            let _ = radar.render_frame_image(0.84, off, &full_trail, 5, 100, true);
        }
        let avg_ms = t0.elapsed().as_secs_f64() * 50.0;
        eprintln!(
            "radar {RADAR_MAX_SIZE}x{RADAR_MAX_SIZE} ping-pong RGB8 (128 pts) avg frame: {avg_ms:.2} ms"
        );
    }

    #[test]
    fn curve_renderer_and_monotonic_drag() {
        let mut renderer = ResponseCurveRenderer::new(240, 160).expect("curve allocation");
        let mut pts = sample_curve();
        let mut ty = 0u8;
        let mut curv = 50u8;

        apply_curve_preset(&mut pts, &mut ty, &mut curv, 2);
        assert_eq!(ty, 2);
        assert_eq!(pts.control_points[0], (25, 42));

        // Attempt dragging p0 past p1.x (50) — must clamp to 49.
        assert!(move_control_point(&mut pts, &mut ty, 0, 0.85, 0.15));
        assert_eq!(ty, 3); // switches to Custom
        assert_eq!(pts.control_points[0], (49, 15));
        assert!(pts.control_points[0].0 < pts.control_points[1].0);
        assert!(pts.control_points[1].0 < pts.control_points[2].0);

        let (buf, w, h) = renderer.render(&pts);
        assert_eq!((w, h), (240, 160));
        assert_eq!(buf.len(), (240 * 160 * 4) as usize);
    }

    #[test]
    fn imu_plot_renders_within_cap_and_handles_empty() {
        let mut imu = ImuPlotRenderer::new(1200, 500).expect("imu alloc");
        assert_eq!(imu.size(), (IMU_MAX_W, IMU_MAX_H));
        let mut gyro = VecDeque::with_capacity(250);
        let mut accel = VecDeque::with_capacity(250);
        let empty_img = imu.render_frame_image(&gyro, &accel);
        assert_eq!(
            (empty_img.size().width, empty_img.size().height),
            (IMU_MAX_W, IMU_MAX_H)
        );
        for i in 0..250 {
            let t = i as f32 * 0.08;
            gyro.push_back([
                (t.sin() * 3000.0) as i16,
                (t.cos() * 2000.0) as i16,
                ((t * 1.5).sin() * 1000.0) as i16,
            ]);
            accel.push_back([(t.cos() * 1200.0) as i16, (t.sin() * 1800.0) as i16, 4096]);
        }
        let _ = imu.render_frame_image(&gyro, &accel);
        let t0 = std::time::Instant::now();
        for _ in 0..20 {
            let _ = imu.render_frame_image(&gyro, &accel);
        }
        let avg_ms = t0.elapsed().as_secs_f64() * 50.0;
        eprintln!(
            "imu {IMU_MAX_W}x{IMU_MAX_H} ping-pong RGB8 (250 pts x 6) avg frame: {avg_ms:.2} ms"
        );
    }

    #[test]
    fn downscaler_averages_area_and_composites_bg() {
        // 4x4 checkerboard: top-left 2x2 white opaque, rest transparent.
        let mut src = vec![0u8; 4 * 4 * 4];
        for y in 0..2usize {
            for x in 0..2usize {
                let i = (y * 4 + x) * 4;
                src[i..i + 4].copy_from_slice(&[255, 255, 255, 255]);
            }
        }
        let out = downscale_rgba_area_to_rgb8(&src, 4, 4, 2, 2, [0, 0, 0]);
        assert_eq!((out.width(), out.height()), (2, 2));
        assert_eq!(out.as_slice()[0], Rgb8Pixel::new(255, 255, 255));
        assert_eq!(out.as_slice()[1], Rgb8Pixel::new(0, 0, 0));

        // 2x1 white + black -> 1x1 mid-gray (proves area average, not nearest-neighbor).
        let pair = [255, 255, 255, 255, 0, 0, 0, 255];
        let avg = downscale_rgba_area_to_rgb8(&pair, 2, 1, 1, 1, [0, 0, 0]);
        assert!((127..=128).contains(&avg.as_slice()[0].r));
    }

    #[test]
    fn png_header_validation_and_hsv_conversion() {
        let mut hdr = [0u8; 24];
        hdr[0..8].copy_from_slice(&[0x89, b'P', b'N', b'G', b'\r', b'\n', 0x1A, b'\n']);
        hdr[12..16].copy_from_slice(b"IHDR");
        hdr[16..20].copy_from_slice(&2000u32.to_be_bytes());
        hdr[20..24].copy_from_slice(&1280u32.to_be_bytes());
        assert_eq!(validate_png_header(&hdr), Ok((2000, 1280)));

        hdr[16..20].copy_from_slice(&8192u32.to_be_bytes());
        assert!(validate_png_header(&hdr).is_err());
        assert!(validate_png_header(&[0u8; 10]).is_err());

        assert_eq!(hsv_to_rgb(0, 100, 100), (255, 0, 0));
        assert_eq!(hsv_to_rgb(85, 100, 100), (0, 255, 0));
        assert_eq!(hsv_to_rgb(170, 100, 100), (0, 0, 255));
        assert_eq!(hsv_to_rgb(42, 0, 50), (128, 128, 128));
    }

    #[test]
    fn imu_axis_colors_match_theme_and_render_distinct_series() {
        let theme = include_str!("../ui/theme.slint");
        assert_eq!(parse_theme_hex_color(theme, "imu-x"), IMU_AXIS_COLORS[0]);
        assert_eq!(parse_theme_hex_color(theme, "imu-y"), IMU_AXIS_COLORS[1]);
        assert_eq!(parse_theme_hex_color(theme, "imu-z"), IMU_AXIS_COLORS[2]);

        let mut imu = ImuPlotRenderer::new(IMU_W, IMU_H).expect("imu alloc");
        let gyro: VecDeque<[i16; 3]> = std::iter::repeat_n([6000, -2000, -6000], 32).collect();
        let accel: VecDeque<[i16; 3]> = std::iter::repeat_n([0, 0, 4096], 32).collect();
        let img = imu.render_frame_image(&gyro, &accel);
        assert_eq!((img.size().width, img.size().height), (IMU_W, IMU_H));

        // Top band geometry for (IMU_W=680, IMU_H=280): pad_y=10, gap=14 -> sub_h=123,
        // mid_y=71.5, half_h=54.12, default gyro_peak=8000.
        let sub_h = ((IMU_H as f32 - 20.0 - 14.0) * 0.5).max(40.0);
        let mid_y = 10.0 + sub_h * 0.5;
        let half_h = (sub_h * 0.44).max(8.0);
        let scale_max = 8000.0 * 1.1;
        let sample_norms = [6000.0 / scale_max, -2000.0 / scale_max, -6000.0 / scale_max];
        let well_bg = [0x0Eu8, 0x17u8, 0x26u8];
        let x = 250usize; // clear of 1/4 (176) and 1/2 (340) gridlines
        let stride = (IMU_W as usize) * 4;
        let rgba = imu.frame_pixmap.data();

        for (axis, norm) in sample_norms.iter().enumerate() {
            let expected_y = (mid_y - norm * half_h).round() as usize;
            let [sr, sg, sb] = IMU_AXIS_COLORS[axis];
            let blend = |fg: u8, bg: u8| -> u8 {
                ((u16::from(fg) * 0xEE + u16::from(bg) * 0x11 + 127) / 255) as u8
            };
            let target = [
                blend(sr, well_bg[0]),
                blend(sg, well_bg[1]),
                blend(sb, well_bg[2]),
            ];
            let best_dist = (expected_y.saturating_sub(2)..=expected_y + 2)
                .map(|y| {
                    let off = y * stride + x * 4;
                    let px = [rgba[off], rgba[off + 1], rgba[off + 2]];
                    px.iter()
                        .zip(target.iter())
                        .map(|(&a, &b)| u16::from(a.abs_diff(b)))
                        .max()
                        .unwrap_or(u16::MAX)
                })
                .min()
                .unwrap_or(u16::MAX);
            assert!(
                best_dist <= 12,
                "axis {axis} at y≈{expected_y} missed target {target:?} (max channel err {best_dist})"
            );
        }
    }
}
