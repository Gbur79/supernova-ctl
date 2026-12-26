//! Pure-Rust ARGB32 battery icon renderer (network byte order `[A, R, G, B]`).
//! Strictly zero image crates, zero Slint, zero GL dependencies.

use crate::state::{BATTERY_CRITICAL_PERCENT, BATTERY_LOW_PERCENT, TraySnapshot};

pub const ICON_SIZE: usize = 22;

const COLOR_TRANSPARENT: [u8; 4] = [0, 0, 0, 0];
const COLOR_BORDER_ACTIVE: [u8; 4] = [0xFF, 0xE6, 0xED, 0xF3];
const COLOR_BORDER_MUTED: [u8; 4] = [0xFF, 0x7A, 0x86, 0x94];
const COLOR_BORDER_BUSY: [u8; 4] = [0xFF, 0xF5, 0x9E, 0x0B];
const COLOR_BG_INNER: [u8; 4] = [0xC8, 0x16, 0x1C, 0x24];
const COLOR_FILL_OK: [u8; 4] = [0xFF, 0x22, 0xC5, 0x5E];
const COLOR_FILL_LOW: [u8; 4] = [0xFF, 0xF5, 0x9E, 0x0B];
const COLOR_FILL_CRIT: [u8; 4] = [0xFF, 0xEF, 0x44, 0x44];
const COLOR_FILL_CHARGE: [u8; 4] = [0xFF, 0x38, 0xBD, 0xF8];
const COLOR_BOLT: [u8; 4] = [0xFF, 0xFF, 0xFB, 0xEB];
const COLOR_SLASH: [u8; 4] = [0xFF, 0x94, 0xA3, 0xB8];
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

    #[must_use]
    pub fn into_ksni_icon(self) -> ksni::Icon {
        ksni::Icon {
            width: i32::try_from(self.width).unwrap_or(0),
            height: i32::try_from(self.height).unwrap_or(0),
            data: self.data,
        }
    }
}

/// Renders a crisp `22×22` horizontal battery status icon reflecting charge,
/// charging state, connectivity, busy lock state, and unsaved RAM changes.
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

/// Computes filled bar pixel width (`0..=max_w`), guaranteeing at least `1 px` for `pct > 0`.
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

/// Convenience wrapper converting directly to `ksni::Icon`.
#[must_use]
pub fn render_battery_icon(state: &TraySnapshot) -> ksni::Icon {
    render_battery_icon_buffer(state).into_ksni_icon()
}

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
}
