//! Pure UI metadata helpers for `1. Buttons` overlays, quick-select dock, target cycling,
//! and macro step formatting. Coordinates mirror `assets/PAD_TEMPLATE_CONTRACT.md` (2000×1280).

use std::collections::BTreeMap;

use supernova_core::model::{
    DpadLayout, KEY_L4, KEY_R4, KeyMapping, LiveState, MacroStep, MappingType, button_name,
};

/// Normalized button overlay anchor (`0.0..=1.0` of `2000×1280`).
#[derive(Debug, Clone, Copy)]
pub struct ButtonAnchor {
    pub id: u8,
    pub default_label: &'static str,
    pub cx: f32,
    pub cy: f32,
    pub w: f32,
    pub h: f32,
    pub round: bool,
}

/// Overlay button descriptors (excludes L3/R3, rendered as moving stick caps in `tab_buttons.slint`).
pub const BUTTON_ANCHORS: &[ButtonAnchor] = &[
    ButtonAnchor {
        id: 5,
        default_label: "LT",
        cx: 0.312,
        cy: 0.090,
        w: 0.072,
        h: 0.036,
        round: false,
    },
    ButtonAnchor {
        id: 4,
        default_label: "LB",
        cx: 0.242,
        cy: 0.150,
        w: 0.082,
        h: 0.036,
        round: false,
    },
    ButtonAnchor {
        id: 8,
        default_label: "RT",
        cx: 0.688,
        cy: 0.090,
        w: 0.072,
        h: 0.036,
        round: false,
    },
    ButtonAnchor {
        id: 7,
        default_label: "RB",
        cx: 0.758,
        cy: 0.150,
        w: 0.082,
        h: 0.036,
        round: false,
    },
    ButtonAnchor {
        id: 14,
        default_label: "▲",
        cx: 0.385,
        cy: 0.456,
        w: 0.035,
        h: 0.050,
        round: false,
    },
    ButtonAnchor {
        id: 15,
        default_label: "▼",
        cx: 0.385,
        cy: 0.592,
        w: 0.035,
        h: 0.050,
        round: false,
    },
    ButtonAnchor {
        id: 12,
        default_label: "◀",
        cx: 0.343,
        cy: 0.523,
        w: 0.035,
        h: 0.050,
        round: false,
    },
    ButtonAnchor {
        id: 13,
        default_label: "▶",
        cx: 0.427,
        cy: 0.523,
        w: 0.035,
        h: 0.050,
        round: false,
    },
    ButtonAnchor {
        id: 2,
        default_label: "Y",
        cx: 0.718,
        cy: 0.239,
        w: 0.057,
        h: 0.088,
        round: true,
    },
    ButtonAnchor {
        id: 1,
        default_label: "A",
        cx: 0.718,
        cy: 0.410,
        w: 0.057,
        h: 0.088,
        round: true,
    },
    ButtonAnchor {
        id: 3,
        default_label: "X",
        cx: 0.664,
        cy: 0.325,
        w: 0.057,
        h: 0.088,
        round: true,
    },
    ButtonAnchor {
        id: 0,
        default_label: "B",
        cx: 0.773,
        cy: 0.325,
        w: 0.057,
        h: 0.088,
        round: true,
    },
    ButtonAnchor {
        id: 10,
        default_label: "−",
        cx: 0.410,
        cy: 0.224,
        w: 0.037,
        h: 0.056,
        round: true,
    },
    ButtonAnchor {
        id: 11,
        default_label: "+",
        cx: 0.589,
        cy: 0.224,
        w: 0.037,
        h: 0.056,
        round: true,
    },
    ButtonAnchor {
        id: 45,
        default_label: "CAP",
        cx: 0.437,
        cy: 0.324,
        w: 0.048,
        h: 0.039,
        round: false,
    },
    ButtonAnchor {
        id: KEY_L4,
        default_label: "L4",
        cx: 0.240,
        cy: 0.760,
        w: 0.048,
        h: 0.048,
        round: false,
    },
    ButtonAnchor {
        id: KEY_R4,
        default_label: "R4",
        cx: 0.760,
        cy: 0.760,
        w: 0.048,
        h: 0.048,
        round: false,
    },
];

/// Ordered quick-select dock IDs (19 controls across 2 centered rows).
pub const QUICK_DOCK_IDS: &[u8] = &[
    1, 0, 3, 2, 4, 7, 5, 8, 6, 9, // row 1: A B X Y LB RB LT RT L3 R3
    10, 11, 14, 15, 12, 13, 45, KEY_L4,
    KEY_R4, // row 2: View Menu Up Down Left Right Cap L4 R4
];

/// Valid gamepad target IDs for remapping & macro step selection.
pub const GAMEPAD_TARGET_IDS: &[u8] = &[
    1, 0, 3, 2, 4, 7, 5, 8, 6, 9, 10, 11, 14, 15, 12, 13, 45, KEY_L4, KEY_R4,
];

/// Common USB HID Usage Page 0x07 keyboard codes for remapping.
pub const KB_TARGETS: &[(u8, &str)] = &[
    (0x04, "A"),
    (0x05, "B"),
    (0x06, "C"),
    (0x07, "D"),
    (0x08, "E"),
    (0x09, "F"),
    (0x0A, "G"),
    (0x0B, "H"),
    (0x0C, "I"),
    (0x0D, "J"),
    (0x0E, "K"),
    (0x0F, "L"),
    (0x10, "M"),
    (0x11, "N"),
    (0x12, "O"),
    (0x13, "P"),
    (0x14, "Q"),
    (0x15, "R"),
    (0x16, "S"),
    (0x17, "T"),
    (0x18, "U"),
    (0x19, "V"),
    (0x1A, "W"),
    (0x1B, "X"),
    (0x1C, "Y"),
    (0x1D, "Z"),
    (0x1E, "1"),
    (0x1F, "2"),
    (0x20, "3"),
    (0x21, "4"),
    (0x22, "5"),
    (0x28, "Enter"),
    (0x29, "Esc"),
    (0x2C, "Space"),
    (0x3A, "F1"),
    (0x3B, "F2"),
    (0x3C, "F3"),
    (0x3D, "F4"),
    (0x4F, "Right"),
    (0x50, "Left"),
    (0x51, "Down"),
    (0x52, "Up"),
];

pub const MOUSE_TARGETS: &[(u8, &str)] = &[
    (0x01, "Mouse Left"),
    (0x02, "Mouse Right"),
    (0x04, "Mouse Middle"),
    (0x08, "Mouse Btn5"),
    (0x10, "Mouse Btn4"),
];

pub const MEDIA_TARGETS: &[(u8, &str)] = &[
    (0x01, "Mute"),
    (0x02, "Vol Down"),
    (0x04, "Vol Up"),
    (0x08, "Mic Mute"),
    (0x10, "Play/Pause"),
    (0x20, "Prev Track"),
    (0x40, "Stop"),
    (0x80, "Next Track"),
];

/// Returns face button label obeying physical `ABXY (Xbox)` vs `BAYX (Switch)` rotation.
#[must_use]
pub fn face_label(id: u8, layout: DpadLayout, fallback: &'static str) -> &'static str {
    if layout == DpadLayout::BayxSwitch {
        match id {
            1 => "B",
            0 => "A",
            3 => "Y",
            2 => "X",
            _ => fallback,
        }
    } else {
        fallback
    }
}

/// Classifies a button overlay badge color: `0=Default`, `1=Remap (Amber)`, `2=Macro (Purple)`, `3=Off`.
#[must_use]
pub fn key_overlay_kind(
    id: u8,
    mappings: &BTreeMap<u8, KeyMapping>,
    macros: &BTreeMap<u8, Vec<MacroStep>>,
) -> i32 {
    if let Some(steps) = macros.get(&id)
        && !steps.is_empty()
    {
        return 2;
    }
    let Some(km) = mappings.get(&id) else {
        return 0;
    };
    if km.mapping_type == MappingType::Vacant as u8 {
        return 3;
    }
    let is_self = km.mapping_type == MappingType::Gamepad as u8
        && km.count == 1
        && km.codes[0] == id
        && !km.toggle
        && km.turbo_mode == 0;
    if is_self { 0 } else { 1 }
}

/// Checks whether `id` is currently pressed in `0x0A/0x03` `LiveState` bitfields.
#[must_use]
pub const fn is_button_pressed(id: u8, live: &LiveState) -> bool {
    match id {
        0 => (live.btn_b10 & (1 << 0)) != 0,      // B
        1 => (live.btn_b10 & (1 << 1)) != 0,      // A
        2 => (live.btn_b10 & (1 << 2)) != 0,      // Y
        3 => (live.btn_b10 & (1 << 3)) != 0,      // X
        4 => (live.btn_b10 & (1 << 4)) != 0,      // LB
        5 => (live.btn_b10 & (1 << 5)) != 0,      // LT
        6 => (live.btn_b10 & (1 << 6)) != 0,      // L3
        7 => (live.btn_b10 & (1 << 7)) != 0,      // RB
        8 => (live.btn_b11 & (1 << 0)) != 0,      // RT
        9 => (live.btn_b11 & (1 << 1)) != 0,      // R3
        10 => (live.btn_b11 & (1 << 2)) != 0,     // View
        11 => (live.btn_b11 & (1 << 3)) != 0,     // Menu
        12 => (live.btn_b11 & (1 << 4)) != 0,     // Left
        13 => (live.btn_b11 & (1 << 5)) != 0,     // Right
        14 => (live.btn_b11 & (1 << 6)) != 0,     // Up
        15 => (live.btn_b11 & (1 << 7)) != 0,     // Down
        45 => (live.btn_b12 & (1 << 1)) != 0,     // Capture
        KEY_L4 => (live.btn_b13 & (1 << 0)) != 0, // L4
        KEY_R4 => (live.btn_b13 & (1 << 1)) != 0, // R4
        _ => false,
    }
}

/// Human-readable target label for the current `KeyMapping`.
#[must_use]
pub fn format_mapping_target(km: &KeyMapping) -> (i32, String) {
    match km.mapping_type {
        0 => (0, "Disabled / Macro".to_owned()),
        1 => {
            let id = km.codes[0];
            let name = button_name(id).unwrap_or("Key");
            (i32::from(id), format!("{name} (0x{id:02x})"))
        }
        2 => {
            let code = km.codes[1];
            let label = KB_TARGETS
                .iter()
                .find(|(c, _)| *c == code)
                .map_or("HID Key", |(_, n)| *n);
            (i32::from(code), format!("KB {label} (0x{code:02x})"))
        }
        3 => {
            let mask = km.codes[3];
            let label = MOUSE_TARGETS
                .iter()
                .find(|(c, _)| *c == mask)
                .map_or("Mouse", |(_, n)| *n);
            (i32::from(mask), format!("{label} (0x{mask:02x})"))
        }
        4 => {
            let mask = km.codes[3];
            let label = MEDIA_TARGETS
                .iter()
                .find(|(c, _)| *c == mask)
                .map_or("Media", |(_, n)| *n);
            (i32::from(mask), format!("{label} (0x{mask:02x})"))
        }
        other => (i32::from(other), format!("Type {other}")),
    }
}

/// Steps `code` forward/backward within the active mapping type's target list.
#[must_use]
pub fn step_mapping_target(km: &mut KeyMapping, delta: i32) -> bool {
    let step_u8 = |list: &[u8], cur: u8| -> u8 {
        if list.is_empty() {
            return cur;
        }
        let pos = list.iter().position(|&x| x == cur).unwrap_or(0) as isize;
        let len = list.len() as isize;
        let next = (pos + delta as isize).rem_euclid(len) as usize;
        list[next]
    };
    let step_pair = |list: &[(u8, &str)], cur: u8| -> u8 {
        if list.is_empty() {
            return cur;
        }
        let pos = list.iter().position(|(x, _)| *x == cur).unwrap_or(0) as isize;
        let len = list.len() as isize;
        let next = (pos + delta as isize).rem_euclid(len) as usize;
        list[next].0
    };
    match km.mapping_type {
        1 => {
            km.codes = [step_u8(GAMEPAD_TARGET_IDS, km.codes[0]), 0, 0, 0];
            km.count = 1;
            true
        }
        2 => {
            let next = step_pair(KB_TARGETS, km.codes[1]);
            km.codes[1] = next;
            km.codes[2] = 0;
            km.codes[3] = 0;
            km.count = 2;
            true
        }
        3 => {
            km.codes = [0, 0, 0, step_pair(MOUSE_TARGETS, km.codes[3])];
            km.count = 1;
            true
        }
        4 => {
            km.codes = [0, 0, 0, step_pair(MEDIA_TARGETS, km.codes[3])];
            km.count = 1;
            true
        }
        _ => false,
    }
}

/// Formats a macro step concisely for the `tab_buttons.slint` step list.
#[must_use]
pub fn format_macro_step(step: &MacroStep) -> (String, String) {
    let summary = match step.mapping_type {
        1 => format!("Pad {}", button_name(step.codes[0]).unwrap_or("?")),
        2 => format!("KB 0x{:02x}", step.codes[1]),
        3 => format!("Mouse 0x{:02x}", step.codes[3]),
        4 => format!("Media 0x{:02x}", step.codes[3]),
        _ => "Empty".to_owned(),
    };
    let start_ms = step.start_time.to_ms();
    let end_ms = step.end_time.to_ms();
    let dur_ms = end_ms.saturating_sub(start_ms);
    (summary, format!("@{start_ms}ms +{dur_ms}ms"))
}

/// Steps a gamepad button ID forward/backward in `GAMEPAD_TARGET_IDS`.
#[must_use]
pub fn step_gamepad_id(cur: u8, delta: i32) -> u8 {
    let pos = GAMEPAD_TARGET_IDS
        .iter()
        .position(|&x| x == cur)
        .unwrap_or(0) as isize;
    let len = GAMEPAD_TARGET_IDS.len() as isize;
    GAMEPAD_TARGET_IDS[(pos + delta as isize).rem_euclid(len) as usize]
}
