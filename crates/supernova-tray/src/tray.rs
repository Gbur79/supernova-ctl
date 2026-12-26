//! `ksni` StatusNotifierItem implementation with strictly non-blocking callbacks.

use std::sync::mpsc::Sender;

use ksni::menu::{Disposition, MenuItem, RadioGroup, RadioItem, StandardItem, SubMenu};
use ksni::{Category, Icon, OfflineReason, Status, ToolTip, Tray};
use supernova_core::model::DpadLayout;

use crate::icon::render_battery_icon;
use crate::state::{
    BRIGHTNESS_PRESETS, MenuAction, TraySnapshot, VIBRATION_PRESETS, brightness_index,
    build_tooltip_text, format_header_label, format_save_label, layout_index, vibration_index,
};

pub struct SuperNovaTray {
    pub state: TraySnapshot,
    action_tx: Sender<MenuAction>,
}

impl SuperNovaTray {
    #[must_use]
    pub const fn new(state: TraySnapshot, action_tx: Sender<MenuAction>) -> Self {
        Self { state, action_tx }
    }

    fn emit(&self, action: MenuAction) {
        let _ = self.action_tx.send(action);
    }
}

impl Tray for SuperNovaTray {
    fn id(&self) -> String {
        "supernova-tray".to_owned()
    }

    fn category(&self) -> Category {
        Category::Hardware
    }

    fn title(&self) -> String {
        "SuperNova Controller".to_owned()
    }

    fn status(&self) -> Status {
        if self.state.is_low_battery() {
            Status::NeedsAttention
        } else {
            Status::Active
        }
    }

    fn activate(&mut self, _x: i32, _y: i32) {
        self.emit(MenuAction::OpenGui);
    }

    fn icon_pixmap(&self) -> Vec<Icon> {
        vec![render_battery_icon(&self.state)]
    }

    fn tool_tip(&self) -> ToolTip {
        let (title, description) = build_tooltip_text(&self.state);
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
        let can_write = self.state.connected && !self.state.demo;
        let save_label = format_save_label(self.state.dirty_ram);
        let save_disp = if self.state.dirty_ram {
            Disposition::Warning
        } else {
            Disposition::Normal
        };

        vec![
            StandardItem {
                label: format_header_label(&self.state),
                enabled: false,
                ..Default::default()
            }
            .into(),
            MenuItem::Separator,
            StandardItem {
                label: "Open SuperNova GUI".to_owned(),
                activate: Box::new(|this: &mut Self| this.emit(MenuAction::OpenGui)),
                ..Default::default()
            }
            .into(),
            MenuItem::Separator,
            SubMenu {
                label: "Layout".to_owned(),
                enabled: can_write,
                submenu: vec![
                    RadioGroup {
                        selected: layout_index(self.state.layout),
                        select: Box::new(|this: &mut Self, idx: usize| {
                            let layout = if idx == 1 {
                                DpadLayout::BayxSwitch
                            } else {
                                DpadLayout::AbxyXbox
                            };
                            this.emit(MenuAction::SetLayout(layout));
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
                        selected: brightness_index(self.state.brightness),
                        select: Box::new(|this: &mut Self, idx: usize| {
                            if let Some(&pct) = BRIGHTNESS_PRESETS.get(idx) {
                                this.emit(MenuAction::SetBrightness(pct));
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
                        selected: vibration_index(self.state.vibration_level),
                        select: Box::new(|this: &mut Self, idx: usize| {
                            if let Some(&pct) = VIBRATION_PRESETS.get(idx) {
                                this.emit(MenuAction::SetVibration(pct));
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
                activate: Box::new(|this: &mut Self| this.emit(MenuAction::SaveToPad)),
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
        ]
    }
}
