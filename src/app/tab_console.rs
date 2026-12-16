use eframe::egui;

use super::FpvFlasherApp;

impl FpvFlasherApp {
    /// 标签页 4：完整通信日志终端
    pub(super) fn render_console_tab(&mut self, ui: &mut egui::Ui) {
        self.card_frame().show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label(
                    egui::RichText::new(self.t("📜 串口 / DFU / 4-Way 详细日志", "📜 Detailed Communication Logs"))
                        .strong()
                        .size(15.0),
                );
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui.button(self.t("清空日志", "Clear")).clicked() {
                        self.logs.clear();
                    }
                    if ui.button(self.t("复制全部", "Copy All")).clicked() {
                        let all = self
                            .logs
                            .iter()
                            .map(|l| format!("[{}] {}", l.timestamp, l.message))
                            .collect::<Vec<_>>()
                            .join("\n");
                        ui.output_mut(|o| o.copied_text = all);
                    }
                    let auto_scroll_label = self.t("自动滚屏", "Auto-scroll");
                    ui.checkbox(&mut self.auto_scroll_logs, auto_scroll_label);
                });
            });
            ui.separator();

            egui::ScrollArea::vertical()
                .id_salt("full_console_scroll")
                .stick_to_bottom(self.auto_scroll_logs)
                .show(ui, |ui| {
                    for entry in &self.logs {
                        ui.label(
                            egui::RichText::new(format!("[{}] {}", entry.timestamp, entry.message))
                                .monospace()
                                .color(Self::log_color(entry.level)),
                        );
                    }
                });
        });
    }
}
