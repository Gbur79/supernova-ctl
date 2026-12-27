//! `ksni` Multi-SNI StatusNotifierItem implementations (`supernova-idle` and `supernova-pad-{1|2|3}`).
//! All callbacks remain strictly non-blocking and dispatch work to the worker thread.

use std::sync::mpsc::Sender;

use ksni::menu::{Disposition, MenuItem, RadioGroup, RadioItem, StandardItem, SubMenu};
use ksni::{Category, Icon, OfflineReason, Status, ToolTip, Tray};
use supernova_core::model::DpadLayout;

use crate::icon::{PadIconKind, render_pad_icon};
use crate::state::{
    AssignedPad, BRIGHTNESS_PRESETS, MenuAction, PadIconCacheKey, TraySnapshot, VIBRATION_PRESETS,
    brightness_index, build_idle_tooltip_text, build_pad_tooltip_text, format_pad_header_label,
    format_save_label, format_update_menu_label, icon_state_needs_rerender, layout_index,
    pad_icon_cache_key, pad_icon_kind_from_key, pad_is_low_battery, pad_read_only_note,
    vibration_index,
};

/// Single dimmed StatusNotifierItem shown when zero controllers are connected.
pub struct IdleTray {
    pub state: TraySnapshot,
    cached_icon: Icon,
    action_tx: Sender<MenuAction>,
}

impl IdleTray {
    #[must_use]
    pub fn new(state: TraySnapshot, action_tx: Sender<MenuAction>) -> Self {
        let cached_icon = render_pad_icon(PadIconKind::Idle { light_theme: false });
        Self {
            state,
            cached_icon,
            action_tx,
        }
    }

    fn emit(&self, action: MenuAction) {
        let _ = self.action_tx.send(action);
    }
}

impl Tray for IdleTray {
    fn id(&self) -> String {
        "supernova-idle".to_owned()
    }

    fn category(&self) -> Category {
        Category::Hardware
    }

    fn title(&self) -> String {
        "SuperNova Controller (Idle)".to_owned()
    }

    fn status(&self) -> Status {
        Status::Active
    }

    fn activate(&mut self, _x: i32, _y: i32) {
        self.emit(MenuAction::OpenGui);
    }

    fn icon_pixmap(&self) -> Vec<Icon> {
        vec![self.cached_icon.clone()]
    }

    fn tool_tip(&self) -> ToolTip {
        let (title, description) = build_idle_tooltip_text(&self.state);
        ToolTip {
            title,
            description,
            ..Default::default()
        }
    }

    fn watcher_offline(&self, reason: OfflineReason) -> bool {
        eprintln!("supernova-tray: StatusNotifierWatcher offline ({reason:?}), waiting...");
        true
    }

    fn menu(&self) -> Vec<MenuItem<Self>> {
        let header = if self.state.busy {
            "SuperNova • GUI Active"
        } else {
            "SuperNova • No Controllers"
        };
        let mut items: Vec<MenuItem<Self>> = vec![
            StandardItem {
                label: header.to_owned(),
                enabled: false,
                ..Default::default()
            }
            .into(),
        ];
        if let Some(ref hint) = self.state.access_hint
            && !hint.is_empty()
        {
            items.push(
                StandardItem {
                    label: hint.clone(),
                    enabled: false,
                    ..Default::default()
                }
                .into(),
            );
        }
        items.extend([
            MenuItem::Separator,
            StandardItem {
                label: "Open SuperNova GUI".to_owned(),
                activate: Box::new(|this: &mut Self| this.emit(MenuAction::OpenGui)),
                ..Default::default()
            }
            .into(),
        ]);
        if let Some(ref version) = self.state.available_update {
            items.push(
                StandardItem {
                    label: format_update_menu_label(version),
                    activate: Box::new(|this: &mut Self| this.emit(MenuAction::OpenGui)),
                    ..Default::default()
                }
                .into(),
            );
        }
        items.extend([
            MenuItem::Separator,
            StandardItem {
                label: "Refresh Now".to_owned(),
                activate: Box::new(|this: &mut Self| this.emit(MenuAction::RefreshNow)),
                ..Default::default()
            }
            .into(),
            StandardItem {
                label: "Quit".to_owned(),
                activate: Box::new(|this: &mut Self| this.emit(MenuAction::Quit)),
                ..Default::default()
            }
            .into(),
        ]);
        items
    }
}

/// Per-controller StatusNotifierItem (`supernova-pad-1..=3`) with delta-cached `48×48` icon.
pub struct PadTray {
    pub pad: AssignedPad,
    pub demo: bool,
    pub last_error: Option<String>,
    pub available_update: Option<String>,
    cached_key: PadIconCacheKey,
    cached_icon: Icon,
    action_tx: Sender<MenuAction>,
}

impl PadTray {
    #[must_use]
    pub fn new(
        pad: AssignedPad,
        demo: bool,
        last_error: Option<String>,
        available_update: Option<String>,
        action_tx: Sender<MenuAction>,
    ) -> Self {
        let cached_key = pad_icon_cache_key(&pad);
        let cached_icon = render_pad_icon(pad_icon_kind_from_key(&cached_key));
        Self {
            pad,
            demo,
            last_error,
            available_update,
            cached_key,
            cached_icon,
            action_tx,
        }
    }

    /// Updates state and re-renders the `48×48` SDF icon strictly when a meaningful delta occurred.
    pub fn apply_update(
        &mut self,
        pad: AssignedPad,
        demo: bool,
        last_error: Option<String>,
        available_update: Option<String>,
    ) {
        let next_key = pad_icon_cache_key(&pad);
        if icon_state_needs_rerender(Some(&self.cached_key), &next_key) {
            self.cached_icon = render_pad_icon(pad_icon_kind_from_key(&next_key));
            self.cached_key = next_key;
        }
        self.pad = pad;
        self.demo = demo;
        self.last_error = last_error;
        self.available_update = available_update;
    }

    fn emit(&self, action: MenuAction) {
        let _ = self.action_tx.send(action);
    }
}

impl Tray for PadTray {
    fn id(&self) -> String {
        self.pad.sni_id.clone()
    }

    fn category(&self) -> Category {
        Category::Hardware
    }

    fn title(&self) -> String {
        let name = self
            .pad
            .device
            .alias
            .as_deref()
            .unwrap_or(&self.pad.device.id);
        format!("SuperNova Pad {} ({name})", self.pad.slot)
    }

    fn status(&self) -> Status {
        if pad_is_low_battery(&self.pad, self.demo) {
            Status::NeedsAttention
        } else {
            Status::Active
        }
    }

    fn activate(&mut self, _x: i32, _y: i32) {
        self.emit(MenuAction::OpenGuiForPad {
            slot: self.pad.slot,
            device_id: self.pad.device.id.clone(),
        });
    }

    fn icon_pixmap(&self) -> Vec<Icon> {
        vec![self.cached_icon.clone()]
    }

    fn tool_tip(&self) -> ToolTip {
        let (title, description) =
            build_pad_tooltip_text(&self.pad, self.demo, self.last_error.as_deref());
        ToolTip {
            title,
            description,
            ..Default::default()
        }
    }

    fn watcher_offline(&self, reason: OfflineReason) -> bool {
        eprintln!(
            "supernova-tray: StatusNotifierWatcher offline for {} ({reason:?}), waiting...",
            self.pad.sni_id
        );
        true
    }

    fn menu(&self) -> Vec<MenuItem<Self>> {
        let slot = self.pad.slot;
        let can_write = self.pad.can_write;
        let save_label = format_save_label(self.pad.dirty_ram);
        let save_disp = if self.pad.dirty_ram {
            Disposition::Warning
        } else {
            Disposition::Normal
        };

        let mut items: Vec<MenuItem<Self>> = vec![
            StandardItem {
                label: format_pad_header_label(&self.pad, self.demo),
                enabled: false,
                ..Default::default()
            }
            .into(),
        ];

        if let Some(note) = pad_read_only_note(&self.pad, self.demo) {
            items.push(
                StandardItem {
                    label: note.to_owned(),
                    enabled: false,
                    ..Default::default()
                }
                .into(),
            );
        }

        let dev_open = self.pad.device.id.clone();
        let dev_ident = self.pad.device.id.clone();
        let dev_layout = self.pad.device.id.clone();
        let dev_bright = self.pad.device.id.clone();
        let dev_vib = self.pad.device.id.clone();
        let dev_save = self.pad.device.id.clone();

        items.extend([
            MenuItem::Separator,
            StandardItem {
                label: format!("Open Pad {slot}"),
                activate: Box::new(move |this: &mut Self| {
                    this.emit(MenuAction::OpenGuiForPad {
                        slot,
                        device_id: dev_open.clone(),
                    });
                }),
                ..Default::default()
            }
            .into(),
        ]);
        if let Some(ref version) = self.available_update {
            items.push(
                StandardItem {
                    label: format_update_menu_label(version),
                    activate: Box::new(|this: &mut Self| this.emit(MenuAction::OpenGui)),
                    ..Default::default()
                }
                .into(),
            );
        }
        items.extend([
            StandardItem {
                label: "Identify Pad".to_owned(),
                enabled: can_write,
                activate: Box::new(move |this: &mut Self| {
                    this.emit(MenuAction::IdentifyPad {
                        device_id: dev_ident.clone(),
                    });
                }),
                ..Default::default()
            }
            .into(),
            MenuItem::Separator,
            SubMenu {
                label: "Layout".to_owned(),
                enabled: can_write,
                submenu: vec![
                    RadioGroup {
                        selected: layout_index(self.pad.layout),
                        select: Box::new(move |this: &mut Self, idx: usize| {
                            let layout = if idx == 1 {
                                DpadLayout::BayxSwitch
                            } else {
                                DpadLayout::AbxyXbox
                            };
                            this.emit(MenuAction::SetLayout {
                                device_id: dev_layout.clone(),
                                layout,
                            });
                        }),
                        options: vec![
                            RadioItem {
                                label: "ABXY (Xbox)".to_owned(),
                                enabled: can_write,
                                ..Default::default()
                            },
                            RadioItem {
                                label: "BAYX (Switch)".to_owned(),
                                enabled: can_write,
                                ..Default::default()
                            },
                        ],
                    }
                    .into(),
                ],
                ..Default::default()
            }
            .into(),
            SubMenu {
                label: "RGB Brightness".to_owned(),
                enabled: can_write,
                submenu: vec![
                    RadioGroup {
                        selected: brightness_index(self.pad.brightness),
                        select: Box::new(move |this: &mut Self, idx: usize| {
                            if let Some(&pct) = BRIGHTNESS_PRESETS.get(idx) {
                                this.emit(MenuAction::SetBrightness {
                                    device_id: dev_bright.clone(),
                                    percent: pct,
                                });
                            }
                        }),
                        options: BRIGHTNESS_PRESETS
                            .iter()
                            .map(|pct| RadioItem {
                                label: format!("{pct}%"),
                                enabled: can_write,
                                ..Default::default()
                            })
                            .collect(),
                    }
                    .into(),
                ],
                ..Default::default()
            }
            .into(),
            SubMenu {
                label: "Vibration".to_owned(),
                enabled: can_write,
                submenu: vec![
                    RadioGroup {
                        selected: vibration_index(self.pad.vibration_level),
                        select: Box::new(move |this: &mut Self, idx: usize| {
                            if let Some(&pct) = VIBRATION_PRESETS.get(idx) {
                                this.emit(MenuAction::SetVibration {
                                    device_id: dev_vib.clone(),
                                    percent: pct,
                                });
                            }
                        }),
                        options: vec![
                            RadioItem {
                                label: "Off".to_owned(),
                                enabled: can_write,
                                ..Default::default()
                            },
                            RadioItem {
                                label: "50%".to_owned(),
                                enabled: can_write,
                                ..Default::default()
                            },
                            RadioItem {
                                label: "100%".to_owned(),
                                enabled: can_write,
                                ..Default::default()
                            },
                        ],
                    }
                    .into(),
                ],
                ..Default::default()
            }
            .into(),
            StandardItem {
                label: save_label,
                enabled: can_write,
                disposition: save_disp,
                activate: Box::new(move |this: &mut Self| {
                    this.emit(MenuAction::SaveToPad {
                        device_id: dev_save.clone(),
                    });
                }),
                ..Default::default()
            }
            .into(),
            MenuItem::Separator,
            StandardItem {
                label: "Refresh Now".to_owned(),
                activate: Box::new(|this: &mut Self| this.emit(MenuAction::RefreshNow)),
                ..Default::default()
            }
            .into(),
            StandardItem {
                label: "Quit".to_owned(),
                activate: Box::new(|this: &mut Self| this.emit(MenuAction::Quit)),
                ..Default::default()
            }
            .into(),
        ]);
        items
    }
}
