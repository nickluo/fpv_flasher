use eframe::egui;

use crate::firmware::LoadedDiffAll;
use crate::types::BfFlashMethod;

use super::FpvFlasherApp;

impl FpvFlasherApp {
    /// 标签页 2：Betaflight 飞控独立管理与 `diff all` 编辑器
    pub(super) fn render_betaflight_tab(&mut self, ui: &mut egui::Ui, ctx: &egui::Context) {
        self.card_frame().show(ui, |ui| {
            ui.label(
                egui::RichText::new(self.t("✈ Betaflight 固件刷写设置", "✈ Betaflight Firmware Settings"))
                    .strong()
                    .size(15.0),
            );
            ui.separator();

            ui.horizontal(|ui| {
                ui.label(self.t("刷写通道:", "Flash Transport:"));
                let auto_method_label =
                    self.t("自动 (优先 USB DFU，回退串口 AN3155)", "Auto (USB DFU -> Serial)");
                ui.radio_value(
                    &mut self.bf_flash_method,
                    BfFlashMethod::Auto,
                    auto_method_label,
                );
                ui.radio_value(&mut self.bf_flash_method, BfFlashMethod::UsbDfu, "USB DFU (DfuSe)");
                ui.radio_value(
                    &mut self.bf_flash_method,
                    BfFlashMethod::SerialAn3155,
                    "Serial AN3155",
                );
            });

            ui.add_space(8.0);
            ui.horizontal(|ui| {
                if ui
                    .add_enabled(
                        !self.is_busy,
                        egui::Button::new(self.t("📂 载入 Betaflight 固件 (.hex)", "📂 Load Betaflight .hex")),
                    )
                    .clicked()
                {
                    self.pick_bf_firmware();
                }
                if let Some(ref fw) = self.bf_fw {
                    ui.label(
                        egui::RichText::new(format!(
                            "{} | {} 字节 | 段数: {} | 地址: 0x{:08X}..0x{:08X}",
                            fw.file_name,
                            fw.total_bytes,
                            fw.segments.len(),
                            fw.min_addr,
                            fw.max_addr
                        ))
                        .color(egui::Color32::from_rgb(52, 211, 153)),
                    );
                }
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let can_flash = !self.is_busy && self.bf_fw.is_some();
                    if ui
                        .add_enabled(can_flash, egui::Button::new(self.t("⚡ 仅刷新飞控固件", "⚡ Flash FC Only")))
                        .clicked()
                    {
                        let mut job = self.build_current_job();
                        job.flash_bf_fw = true;
                        job.apply_bf_diff = false;
                        job.flash_esc_fw = false;
                        job.apply_esc_params = false;
                        self.start_pipeline(ctx, job);
                    }
                });
            });
        });

        ui.add_space(12.0);

        // Betaflight diff all 预览与独立下发
        self.card_frame().show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label(
                    egui::RichText::new(self.t("📝 Betaflight CLI diff all 参数文件", "📝 Betaflight CLI diff all"))
                        .strong()
                        .size(15.0),
                );
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let can_apply = !self.is_busy && self.bf_diff.is_some();
                    if ui
                        .add_enabled(
                            can_apply,
                            egui::Button::new(self.t("📤 仅写入 diff all", "📤 Apply diff all Only")),
                        )
                        .clicked()
                    {
                        let mut job = self.build_current_job();
                        job.flash_bf_fw = false;
                        job.apply_bf_diff = true;
                        job.flash_esc_fw = false;
                        job.apply_esc_params = false;
                        self.start_pipeline(ctx, job);
                    }
                    if ui
                        .add_enabled(!self.is_busy, egui::Button::new(self.t("📂 载入 diff all 文件", "📂 Load diff all")))
                        .clicked()
                    {
                        self.pick_bf_diff();
                    }
                });
            });
            ui.separator();

            if let Some(ref mut diff) = self.bf_diff {
                if let Some(ref hdr) = diff.source_header {
                    ui.label(
                        egui::RichText::new(format!("来源固件标识: {}", hdr))
                            .small()
                            .color(egui::Color32::from_rgb(56, 189, 248)),
                    );
                }
                ui.label(
                    egui::RichText::new(format!(
                        "共解析到 {} 条有效 CLI 指令（注释与空行将自动忽略，末尾自动执行 save）：",
                        diff.commands.len()
                    ))
                    .small()
                    .weak(),
                );
                ui.add_space(4.0);
                egui::ScrollArea::vertical()
                    .id_salt("diff_preview_scroll")
                    .max_height(320.0)
                    .show(ui, |ui| {
                        let resp = ui.add(
                            egui::TextEdit::multiline(&mut diff.raw_text)
                                .font(egui::TextStyle::Monospace)
                                .desired_width(f32::INFINITY)
                                .desired_rows(16),
                        );
                        if resp.changed() {
                            // 用户直接编辑了 diff 文本时同步刷新解析后的命令列表
                            let updated = LoadedDiffAll::from_text(
                                diff.path.clone(),
                                diff.file_name.clone(),
                                diff.raw_text.clone(),
                            );
                            diff.commands = updated.commands;
                            diff.source_header = updated.source_header;
                        }
                    });
            } else {
                ui.add_space(30.0);
                ui.centered_and_justified(|ui| {
                    ui.label(
                        egui::RichText::new(self.t(
                            "请点击右上角载入 Betaflight 导出的 diff all (.txt/.cfg) 参数文件",
                            "Load a Betaflight CLI diff all text file to preview and edit",
                        ))
                        .weak(),
                    );
                });
            }
        });
    }
}
