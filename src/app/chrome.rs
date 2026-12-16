use eframe::egui;

use crate::types::MotorDirection;

use super::{ActiveTab, FpvFlasherApp};

impl FpvFlasherApp {
    pub(super) fn render_top_bar(&mut self, ctx: &egui::Context) {
        egui::TopBottomPanel::top("top_bar")
            .exact_height(58.0)
            .show(ctx, |ui| {
                ui.add_space(6.0);
                ui.horizontal_centered(|ui| {
                    ui.label(
                        egui::RichText::new("FPV STUDIO FLASHER")
                            .strong()
                            .size(17.0)
                            .color(egui::Color32::from_rgb(56, 189, 248)),
                    );
                    ui.separator();

                    // 串口下拉列表
                    ui.label(self.t("串口:", "Port:"));
                    let current_label = self
                        .available_ports
                        .iter()
                        .find(|p| p.name == self.selected_port)
                        .map(|p| p.label.as_str())
                        .unwrap_or_else(|| {
                            if self.selected_port.is_empty() {
                                self.t("未检测到串口", "No Ports")
                            } else {
                                self.selected_port.as_str()
                            }
                        });

                    egui::ComboBox::from_id_salt("port_selector")
                        .width(230.0)
                        .selected_text(current_label)
                        .show_ui(ui, |ui| {
                            for p in &self.available_ports {
                                ui.selectable_value(&mut self.selected_port, p.name.clone(), &p.label);
                            }
                        });

                    if ui
                        .add_enabled(!self.is_busy, egui::Button::new(self.t("刷新端口", "Refresh")))
                        .clicked()
                    {
                        self.refresh_ports();
                    }

                    // 波特率
                    egui::ComboBox::from_id_salt("baud_selector")
                        .width(88.0)
                        .selected_text(format!("{}", self.baud_rate))
                        .show_ui(ui, |ui| {
                            for &b in &[115200u32, 230400, 460800, 921600, 57600] {
                                ui.selectable_value(&mut self.baud_rate, b, format!("{}", b));
                            }
                        });

                    // 读取飞控 & 电调版本按钮
                    let read_btn = egui::Button::new(
                        egui::RichText::new(self.t("🔍 读取飞控/电调版本", "🔍 Read FC & ESC"))
                            .strong()
                            .color(egui::Color32::WHITE),
                    )
                    .fill(egui::Color32::from_rgb(37, 99, 235));
                    if ui.add_enabled(!self.is_busy, read_btn).clicked() {
                        self.start_read_info(ctx);
                    }

                    // DFU 实时徽章
                    if let Some(ref dfu) = self.dfu_status {
                        ui.label(
                            egui::RichText::new(format!("● {}", dfu))
                                .color(egui::Color32::from_rgb(52, 211, 153))
                                .small(),
                        );
                    }

                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        // 主题切换
                        if ui
                            .button(if self.dark_mode { "☀" } else { "🌙" })
                            .on_hover_text(self.t("切换亮暗主题", "Toggle Theme"))
                            .clicked()
                        {
                            self.dark_mode = !self.dark_mode;
                            Self::apply_theme(ctx, self.dark_mode);
                        }

                        // 语言切换
                        if ui.button(if self.zh { "EN" } else { "中文" }).clicked() {
                            self.zh = !self.zh;
                        }

                        // 模拟模式开关
                        let mock_label = self.t("模拟演示", "Mock");
                        let mock_hint = self.t(
                            "无需连接真实无人机即可测试界面与全自动刷机流程",
                            "Simulate FC & 4 ESCs without hardware",
                        );
                        ui.add_enabled(
                            !self.is_busy,
                            egui::Checkbox::new(&mut self.mock_mode, mock_label),
                        )
                        .on_hover_text(mock_hint);
                    });
                });
            });
    }

    pub(super) fn render_sidebar(&mut self, ctx: &egui::Context) {
        egui::SidePanel::left("nav_sidebar")
            .exact_width(190.0)
            .show(ctx, |ui| {
                ui.add_space(10.0);
                ui.label(
                    egui::RichText::new(self.t("功能导航", "NAVIGATION"))
                        .small()
                        .weak(),
                );
                ui.add_space(6.0);

                let tabs = [
                    (
                        ActiveTab::OneClick,
                        self.t("⚡ 一键全自动刷机", "⚡ One-Click Auto"),
                    ),
                    (
                        ActiveTab::Betaflight,
                        self.t("✈ 飞控 Betaflight", "✈ Betaflight FC"),
                    ),
                    (
                        ActiveTab::Bluejay,
                        self.t("⚙ 电调 Bluejay", "⚙ Bluejay ESC"),
                    ),
                    (
                        ActiveTab::Console,
                        self.t("📜 通信日志终端", "📜 Serial Console"),
                    ),
                ];

                for (tab, label) in tabs {
                    let selected = self.active_tab == tab;
                    let btn = egui::Button::new(
                        egui::RichText::new(label).size(14.0).color(if selected {
                            egui::Color32::WHITE
                        } else {
                            ui.visuals().text_color()
                        }),
                    )
                    .min_size(egui::vec2(170.0, 36.0))
                    .fill(if selected {
                        egui::Color32::from_rgb(37, 99, 235)
                    } else {
                        egui::Color32::TRANSPARENT
                    });
                    if ui.add(btn).clicked() {
                        self.active_tab = tab;
                    }
                    ui.add_space(4.0);
                }

                ui.add_space(16.0);
                ui.separator();
                ui.add_space(8.0);

                // 当前已载入文件快速总览
                ui.label(
                    egui::RichText::new(self.t("已载入资源", "LOADED ASSETS"))
                        .small()
                        .weak(),
                );
                ui.add_space(6.0);
                self.render_asset_badge(
                    ui,
                    self.t("BF 固件", "BF HEX"),
                    self.bf_fw.as_ref().map(|f| f.file_name.as_str()),
                );
                self.render_asset_badge(
                    ui,
                    self.t("BF 参数", "diff all"),
                    self.bf_diff.as_ref().map(|f| f.file_name.as_str()),
                );
                self.render_asset_badge(
                    ui,
                    self.t("电调固件", "ESC HEX"),
                    self.esc_fw.as_ref().map(|f| f.file_name.as_str()),
                );
                self.render_asset_badge(
                    ui,
                    self.t("电调配置", "ESC JSON"),
                    self.esc_params_file_name.as_deref(),
                );

                ui.with_layout(egui::Layout::bottom_up(egui::Align::LEFT), |ui| {
                    ui.add_space(8.0);
                    egui::Frame::none()
                        .fill(egui::Color32::from_rgba_unmultiplied(239, 68, 68, 28))
                        .stroke(egui::Stroke::new(1.0_f32, egui::Color32::from_rgb(220, 38, 38)))
                        .rounding(egui::Rounding::same(8.0))
                        .inner_margin(egui::Margin::same(8.0))
                        .show(ui, |ui| {
                            ui.label(
                                egui::RichText::new(self.t(
                                    "⚠ 安全须知\n1. 操作前务必拆下桨叶！\n2. 刷电调需接电池供电。",
                                    "⚠ SAFETY FIRST\n1. Remove all props!\n2. Battery needed for ESC.",
                                ))
                                .small()
                                .color(egui::Color32::from_rgb(248, 113, 113)),
                            );
                        });
                });
            });
    }

    fn render_asset_badge(&self, ui: &mut egui::Ui, label: &str, name: Option<&str>) {
        ui.horizontal(|ui| {
            let color = if name.is_some() {
                egui::Color32::from_rgb(52, 211, 153)
            } else {
                egui::Color32::GRAY
            };
            ui.label(egui::RichText::new("●").color(color));
            ui.vertical(|ui| {
                ui.label(egui::RichText::new(label).small().strong());
                ui.label(
                    egui::RichText::new(name.unwrap_or(self.t("未载入", "Not loaded")))
                        .small()
                        .weak(),
                );
            });
        });
        ui.add_space(4.0);
    }

    pub(super) fn render_bottom_status_bar(&mut self, ctx: &egui::Context) {
        egui::TopBottomPanel::bottom("bottom_status")
            .exact_height(44.0)
            .show(ctx, |ui| {
                ui.horizontal_centered(|ui| {
                    let color = match self.status_ok {
                        Some(true) => egui::Color32::from_rgb(52, 211, 153),
                        Some(false) => egui::Color32::from_rgb(248, 113, 113),
                        None => egui::Color32::from_rgb(96, 165, 250),
                    };
                    ui.label(egui::RichText::new("●").color(color));
                    ui.label(egui::RichText::new(&self.status_banner).strong());

                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.add(
                            egui::ProgressBar::new(self.progress)
                                .desired_width(240.0)
                                .show_percentage()
                                .animate(self.is_busy),
                        );
                    });
                });
            });
    }

    /// 仪表盘卡片：实时显示当前飞控与电调固件版本信息
    pub(super) fn render_hardware_info_cards(&mut self, ui: &mut egui::Ui) {
        ui.columns(2, |cols| {
            // 左侧：飞控版本卡片
            self.card_frame().show(&mut cols[0], |ui| {
                ui.horizontal(|ui| {
                    ui.label(
                        egui::RichText::new(self.t("✈ 当前飞控固件信息 (Betaflight)", "✈ Flight Controller Info"))
                            .strong()
                            .size(15.0),
                    );
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        let (txt, col) = if self.fc_info.connected {
                            (self.t("已识别", "Detected"), egui::Color32::from_rgb(52, 211, 153))
                        } else {
                            (self.t("未读取", "Unknown"), egui::Color32::GRAY)
                        };
                        ui.label(egui::RichText::new(txt).color(col).strong());
                    });
                });
                ui.separator();

                egui::Grid::new("fc_info_grid")
                    .num_columns(2)
                    .spacing([14.0, 5.0])
                    .show(ui, |ui| {
                        let empty = "-";
                        ui.label(self.t("固件版本:", "Firmware:"));
                        ui.label(
                            egui::RichText::new(if self.fc_info.connected {
                                format!("{} {}", self.fc_info.fc_variant, self.fc_info.fc_version)
                            } else {
                                empty.into()
                            })
                            .strong()
                            .color(egui::Color32::from_rgb(56, 189, 248)),
                        );
                        ui.end_row();

                        ui.label(self.t("目标板型号:", "Board Target:"));
                        ui.label(if self.fc_info.target_name.is_empty() {
                            empty
                        } else {
                            &self.fc_info.target_name
                        });
                        ui.end_row();

                        ui.label(self.t("MSP API:", "MSP API:"));
                        ui.label(if self.fc_info.api_version.is_empty() {
                            empty
                        } else {
                            &self.fc_info.api_version
                        });
                        ui.end_row();

                        ui.label(self.t("构建时间:", "Build Info:"));
                        ui.label(if self.fc_info.build_info.is_empty() {
                            empty
                        } else {
                            &self.fc_info.build_info
                        });
                        ui.end_row();

                        ui.label("MCU UID:");
                        ui.label(
                            egui::RichText::new(if self.fc_info.uid.is_empty() {
                                empty
                            } else {
                                &self.fc_info.uid
                            })
                            .monospace()
                            .small(),
                        );
                        ui.end_row();
                    });
            });

            // 右侧：电调版本卡片
            self.card_frame().show(&mut cols[1], |ui| {
                ui.horizontal(|ui| {
                    ui.label(
                        egui::RichText::new(self.t("⚙ 当前电调固件信息 (Bluejay / 4-Way)", "⚙ ESC Info (Bluejay)"))
                            .strong()
                            .size(15.0),
                    );
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        let detected_n = self.esc_list.iter().filter(|e| e.detected).count();
                        let txt = format!("{} {}", detected_n, self.t("颗在线", "ESCs"));
                        let col = if detected_n > 0 {
                            egui::Color32::from_rgb(52, 211, 153)
                        } else {
                            egui::Color32::GRAY
                        };
                        ui.label(egui::RichText::new(txt).color(col).strong());
                    });
                });
                ui.separator();

                if self.esc_list.is_empty() {
                    ui.add_space(22.0);
                    ui.centered_and_justified(|ui| {
                        ui.label(
                            egui::RichText::new(self.t(
                                "点击顶部「读取飞控/电调版本」获取电调信息",
                                "Click 'Read FC & ESC' above to scan ESCs",
                            ))
                            .weak(),
                        );
                    });
                } else {
                    egui::Grid::new("esc_summary_grid")
                        .num_columns(4)
                        .striped(true)
                        .spacing([10.0, 4.0])
                        .show(ui, |ui| {
                            ui.label(egui::RichText::new("ESC").strong());
                            ui.label(egui::RichText::new(self.t("固件版本", "Version")).strong());
                            ui.label(egui::RichText::new("Layout").strong());
                            ui.label(egui::RichText::new(self.t("转向", "Dir")).strong());
                            ui.end_row();

                            for esc in &self.esc_list {
                                ui.label(format!("ESC {}", esc.index + 1));
                                let ver_text = if esc.detected && esc.has_custom_melody {
                                    format!("{} 🎵", esc.version_string())
                                } else {
                                    esc.version_string()
                                };
                                ui.label(
                                    egui::RichText::new(ver_text).color(if esc.detected {
                                        egui::Color32::from_rgb(250, 204, 21)
                                    } else {
                                        egui::Color32::GRAY
                                    }),
                                );
                                ui.label(if esc.layout_name.is_empty() {
                                    "-"
                                } else {
                                    &esc.layout_name
                                });
                                ui.label(if esc.detected {
                                    MotorDirection::from_u8(esc.motor_direction).label(self.zh)
                                } else {
                                    "-"
                                });
                                ui.end_row();
                            }
                        });
                }
            });
        });
    }

    /// 刷机前内嵌安全确认弹窗（无外部系统弹窗阻塞）
    pub(super) fn render_safety_confirm_modal(&mut self, ctx: &egui::Context) {
        if !self.confirm_flash_modal {
            return;
        }
        egui::Window::new(self.t("⚠ 刷机前安全确认", "⚠ Pre-Flash Safety Check"))
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::CENTER_CENTER, egui::vec2(0.0, 0.0))
            .show(ctx, |ui| {
                ui.set_min_width(400.0);
                ui.label(
                    egui::RichText::new(self.t(
                        "即将开始自动刷机与调参流程，请务必确认以下安全事项：",
                        "Before starting auto-flash, please verify:",
                    ))
                    .strong(),
                );
                ui.add_space(6.0);
                ui.label(self.t("• 所有螺旋桨已完全拆下！", "• ALL propellers have been removed!"));
                ui.label(self.t(
                    "• 如需刷新 Bluejay 电调固件/参数，无人机已连接电池供电（建议串联防短路烟雾止损器）。",
                    "• Battery is connected if flashing Bluejay ESCs.",
                ));
                ui.label(self.t(
                    "• 刷写过程中请勿拔出 USB 数据线或断开电池电源。",
                    "• Do NOT disconnect USB or battery during flashing.",
                ));
                ui.add_space(12.0);
                ui.horizontal(|ui| {
                    let confirm_btn = egui::Button::new(
                        egui::RichText::new(self.t("确认安全，立即开始", "Confirmed, Start Now"))
                            .strong()
                            .color(egui::Color32::WHITE),
                    )
                    .fill(egui::Color32::from_rgb(16, 185, 129));
                    if ui.add(confirm_btn).clicked() {
                        self.confirm_flash_modal = false;
                        let job = self.build_current_job();
                        self.start_pipeline(ctx, job);
                    }
                    if ui.button(self.t("取消", "Cancel")).clicked() {
                        self.confirm_flash_modal = false;
                    }
                });
            });
    }
}
