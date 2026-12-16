use eframe::egui;
use std::sync::atomic::Ordering;

use crate::types::{LogLevel, StepState};

use super::{ActiveTab, FpvFlasherApp};

impl FpvFlasherApp {
    /// 标签页 1：一键全自动刷机调参主面板
    pub(super) fn render_one_click_tab(&mut self, ui: &mut egui::Ui, ctx: &egui::Context) {
        self.render_hardware_info_cards(ui);
        ui.add_space(12.0);

        ui.columns(2, |cols| {
            // 左侧：一键载入与任务勾选
            self.card_frame().show(&mut cols[0], |ui| {
                ui.label(
                    egui::RichText::new(self.t("📦 一键刷机任务包配置", "📦 Auto-Flash Bundle"))
                        .strong()
                        .size(15.0),
                );
                ui.separator();

                // 1. Betaflight 固件
                ui.horizontal(|ui| {
                    let bf_fw_label =
                        self.t("刷新 Betaflight 固件 (.hex)", "Flash Betaflight (.hex)");
                    ui.checkbox(&mut self.enable_bf_fw, bf_fw_label);
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui
                            .add_enabled(!self.is_busy, egui::Button::new(self.t("载入 .hex", "Load .hex")))
                            .clicked()
                        {
                            self.pick_bf_firmware();
                        }
                    });
                });
                if let Some(ref fw) = self.bf_fw {
                    ui.label(
                        egui::RichText::new(format!(
                            "   ✓ {} ({:.1} KB)",
                            fw.file_name,
                            fw.total_bytes as f32 / 1024.0
                        ))
                        .small()
                        .color(egui::Color32::from_rgb(52, 211, 153)),
                    );
                } else {
                    ui.label(
                        egui::RichText::new(self.t("   尚未载入 Betaflight 固件", "   No Betaflight .hex loaded"))
                            .small()
                            .weak(),
                    );
                }
                ui.add_space(6.0);

                // 2. Betaflight diff all
                ui.horizontal(|ui| {
                    let bf_diff_label =
                        self.t("写入 Betaflight 参数 (diff all)", "Apply Betaflight diff all");
                    ui.checkbox(&mut self.enable_bf_diff, bf_diff_label);
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui
                            .add_enabled(!self.is_busy, egui::Button::new(self.t("载入 diff", "Load diff")))
                            .clicked()
                        {
                            self.pick_bf_diff();
                        }
                    });
                });
                if let Some(ref diff) = self.bf_diff {
                    ui.label(
                        egui::RichText::new(format!(
                            "   ✓ {} ({} 条 CLI 指令)",
                            diff.file_name,
                            diff.commands.len()
                        ))
                        .small()
                        .color(egui::Color32::from_rgb(52, 211, 153)),
                    );
                } else {
                    ui.label(
                        egui::RichText::new(self.t("   尚未载入 diff all 参数文件", "   No diff all loaded"))
                            .small()
                            .weak(),
                    );
                }
                ui.add_space(6.0);

                // 3. Bluejay 电调固件
                ui.horizontal(|ui| {
                    let esc_fw_label =
                        self.t("刷新 Bluejay 电调固件 (.hex)", "Flash Bluejay ESC (.hex)");
                    ui.checkbox(&mut self.enable_esc_fw, esc_fw_label);
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui
                            .add_enabled(!self.is_busy, egui::Button::new(self.t("载入 .hex", "Load .hex")))
                            .clicked()
                        {
                            self.pick_esc_firmware();
                        }
                    });
                });
                if let Some(ref fw) = self.esc_fw {
                    let hint = fw.detected_layout_hint.as_deref().unwrap_or("未知Layout");
                    ui.label(
                        egui::RichText::new(format!("   ✓ {} (Layout: {})", fw.file_name, hint))
                            .small()
                            .color(egui::Color32::from_rgb(52, 211, 153)),
                    );
                } else {
                    ui.label(
                        egui::RichText::new(self.t("   尚未载入 Bluejay 电调固件", "   No Bluejay .hex loaded"))
                            .small()
                            .weak(),
                    );
                }
                ui.add_space(6.0);

                // 4. Bluejay 电调参数与开机音乐 (支持直接载入 JSON 配置)
                ui.horizontal(|ui| {
                    let esc_params_label = self.t(
                        "写入 Bluejay 电调参数与开机音乐 (.json)",
                        "Write Bluejay Params & Melody (.json)",
                    );
                    ui.checkbox(&mut self.enable_esc_params, esc_params_label);
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui.button(self.t("编辑 →", "Edit →")).clicked() {
                            self.active_tab = ActiveTab::Bluejay;
                        }
                        if ui
                            .add_enabled(
                                !self.is_busy,
                                egui::Button::new(self.t("载入 .json", "Load .json")),
                            )
                            .clicked()
                        {
                            self.load_esc_params_json();
                        }
                    });
                });
                if let Some(ref fname) = self.esc_params_file_name {
                    let lbl = ui.label(
                        egui::RichText::new(format!("   ✓ {} ({})", fname, self.esc_melody_summary()))
                            .small()
                            .color(egui::Color32::from_rgb(52, 211, 153)),
                    );
                    if let Some(ref p) = self.esc_params_path {
                        lbl.on_hover_text(p.display().to_string());
                    }
                } else {
                    ui.label(
                        egui::RichText::new(format!(
                            "   {} ({})",
                            self.t("当前使用手动/默认配置（可点击右侧载入 JSON）", "Manual/default config (or load .json)"),
                            self.esc_melody_summary()
                        ))
                        .small()
                        .weak(),
                    );
                }
                ui.label(
                    egui::RichText::new(format!(
                        "   起转功率: {}-{} | 进角: {} | 消磁: {}",
                        self.esc_params.startup_power_min,
                        self.esc_params.startup_power_max,
                        self.esc_params.motor_timing.label(self.zh),
                        self.esc_params.demag_compensation.label(self.zh)
                    ))
                    .small()
                    .weak(),
                );

                ui.add_space(8.0);
                ui.separator();
                let layout_check_label = self.t(
                    "开启电调 Layout 防刷砖强制校验（强烈推荐）",
                    "Enforce ESC Layout Safety Check",
                );
                ui.checkbox(&mut self.enforce_esc_layout_check, layout_check_label);

                ui.add_space(10.0);
                let job_preview = self.build_current_job();
                let has_any_task = job_preview.flash_bf_fw
                    || job_preview.apply_bf_diff
                    || job_preview.flash_esc_fw
                    || job_preview.apply_esc_params;

                ui.horizontal(|ui| {
                    let go_btn = egui::Button::new(
                        egui::RichText::new(self.t("🚀 一键自动完成全部刷新与调参", "🚀 Start One-Click Auto Flash"))
                            .size(15.0)
                            .strong()
                            .color(egui::Color32::WHITE),
                    )
                    .min_size(egui::vec2(260.0, 42.0))
                    .fill(if has_any_task && !self.is_busy {
                        egui::Color32::from_rgb(16, 185, 129)
                    } else {
                        egui::Color32::from_rgb(75, 85, 99)
                    });

                    if ui.add_enabled(has_any_task && !self.is_busy, go_btn).clicked() {
                        if self.mock_mode {
                            self.start_pipeline(ctx, job_preview);
                        } else {
                            self.confirm_flash_modal = true;
                        }
                    }

                    if self.is_busy {
                        let cancel_btn = egui::Button::new(
                            egui::RichText::new(self.t("⏹ 紧急中止", "⏹ Cancel"))
                                .strong()
                                .color(egui::Color32::WHITE),
                        )
                        .min_size(egui::vec2(100.0, 42.0))
                        .fill(egui::Color32::from_rgb(220, 38, 38));
                        if ui.add(cancel_btn).clicked() {
                            self.cancel_flag.store(true, Ordering::Relaxed);
                            self.push_log(LogLevel::Warn, "正在请求中止当前操作...".into());
                        }
                    }
                });
            });

            // 右侧：自动化流水线实时状态追踪
            self.card_frame().show(&mut cols[1], |ui| {
                ui.label(
                    egui::RichText::new(self.t("🔄 自动执行流水线进度", "🔄 Auto-Flash Pipeline"))
                        .strong()
                        .size(15.0),
                );
                ui.separator();

                for step in &self.pipeline_steps {
                    let (icon, color) = match step.state {
                        StepState::Pending => ("○", egui::Color32::GRAY),
                        StepState::Skipped => ("—", egui::Color32::from_rgb(148, 163, 184)),
                        StepState::Running => ("▶", egui::Color32::from_rgb(56, 189, 248)),
                        StepState::Done => ("✔", egui::Color32::from_rgb(52, 211, 153)),
                        StepState::Failed => ("✖", egui::Color32::from_rgb(248, 113, 113)),
                    };
                    ui.horizontal(|ui| {
                        ui.label(egui::RichText::new(icon).color(color).strong().size(15.0));
                        ui.label(
                            egui::RichText::new(if self.zh { step.title_zh } else { step.title_en })
                                .strong()
                                .color(if step.state == StepState::Running {
                                    egui::Color32::from_rgb(56, 189, 248)
                                } else {
                                    ui.visuals().text_color()
                                }),
                        );
                        if !step.detail.is_empty() {
                            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                ui.label(egui::RichText::new(&step.detail).small().color(color));
                            });
                        }
                    });
                    ui.add_space(6.0);
                }

                ui.add_space(8.0);
                ui.separator();
                ui.label(egui::RichText::new(self.t("最新通信日志:", "Recent Logs:")).small().weak());
                egui::ScrollArea::vertical()
                    .id_salt("mini_log_scroll")
                    .max_height(130.0)
                    .stick_to_bottom(true)
                    .show(ui, |ui| {
                        let start = self.logs.len().saturating_sub(12);
                        for entry in &self.logs[start..] {
                            let col = Self::log_color(entry.level);
                            ui.label(
                                egui::RichText::new(format!("[{}] {}", entry.timestamp, entry.message))
                                    .monospace()
                                    .small()
                                    .color(col),
                            );
                        }
                    });
            });
        });
    }
}
