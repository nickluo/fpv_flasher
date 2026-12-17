mod chrome;
mod tab_betaflight;
mod tab_bluejay;
mod tab_console;
mod tab_one_click;

use chrono::Local;
use eframe::egui;
use serialport::SerialPortType;
use std::fs;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver};
use std::sync::Arc;
use std::thread;
use std::time::Duration;

use crate::dfu::detect_dfu_device_info;
use crate::firmware::{LoadedDiffAll, LoadedFirmware};
use crate::melody::{encode_rtttl_to_bluejay, validate_melody_config};
use crate::types::{
    AutoFlashJob, BfFlashMethod, BluejayMelodyMode, BluejayParams, DemagCompensation, EscInfo,
    FcInfo, LogEntry, LogLevel, MotorDirection, MotorTiming, PipelineStep, StepState, WorkerEvent,
};
use crate::worker::{run_auto_flash_pipeline, run_read_all_info};

// ============================================================================
// 跨平台中文字体自动检测与加载 (Windows / macOS / Linux)
// ============================================================================

fn configure_cross_platform_fonts(ctx: &egui::Context) {
    let mut fonts = egui::FontDefinitions::default();

    // 按操作系统候选常见高质量无衬线中文字体路径
    let candidates: &[&str] = if cfg!(target_os = "windows") {
        &[
            r"C:\Windows\Fonts\msyh.ttc",
            r"C:\Windows\Fonts\msyh.ttf",
            r"C:\Windows\Fonts\simhei.ttf",
            r"C:\Windows\Fonts\simsun.ttc",
        ]
    } else if cfg!(target_os = "macos") {
        &[
            "/System/Library/Fonts/PingFang.ttc",
            "/System/Library/Fonts/STHeiti Light.ttc",
            "/System/Library/Fonts/Hiragino Sans GB.ttc",
            "/Library/Fonts/Arial Unicode.ttf",
        ]
    } else {
        &[
            "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
            "/usr/share/fonts/noto-cjk/NotoSansCJK-Regular.ttc",
            "/usr/share/fonts/truetype/noto/NotoSansCJK-Regular.ttc",
            "/usr/share/fonts/truetype/wqy/wqy-microhei.ttc",
            "/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc",
            "/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf",
        ]
    };

    for path in candidates {
        if let Ok(bytes) = fs::read(path) {
            fonts
                .font_data
                .insert("system_cjk".to_owned(), egui::FontData::from_owned(bytes));
            fonts
                .families
                .entry(egui::FontFamily::Proportional)
                .or_default()
                .push("system_cjk".to_owned());
            fonts
                .families
                .entry(egui::FontFamily::Monospace)
                .or_default()
                .push("system_cjk".to_owned());
            break;
        }
    }

    ctx.set_fonts(fonts);
}

// ============================================================================
// GUI 主应用结构与状态管理 (eframe::App)
// ============================================================================

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum ActiveTab {
    OneClick,
    Betaflight,
    Bluejay,
    Console,
}

pub(super) struct SerialPortEntry {
    pub name: String,
    pub label: String,
}

pub struct FpvFlasherApp {
    // UI 偏好
    pub(super) zh: bool,
    pub(super) dark_mode: bool,
    pub(super) active_tab: ActiveTab,

    // 连接与设备状态
    pub(super) available_ports: Vec<SerialPortEntry>,
    pub(super) selected_port: String,
    pub(super) baud_rate: u32,
    pub(super) dfu_status: Option<String>,
    pub(super) mock_mode: bool,
    pub(super) fc_info: FcInfo,
    pub(super) esc_list: Vec<EscInfo>,

    // 载入的文件与配置
    pub(super) bf_fw: Option<LoadedFirmware>,
    pub(super) bf_diff: Option<LoadedDiffAll>,
    pub(super) esc_fw: Option<LoadedFirmware>,
    pub(super) esc_params: BluejayParams,
    pub(super) esc_params_path: Option<PathBuf>,
    pub(super) esc_params_file_name: Option<String>,
    pub(super) bf_flash_method: BfFlashMethod,

    // 一键刷机勾选开关
    pub(super) enable_bf_fw: bool,
    pub(super) enable_bf_diff: bool,
    pub(super) enable_esc_fw: bool,
    pub(super) enable_esc_params: bool,
    pub(super) enforce_esc_layout_check: bool,

    // 后台任务状态机
    pub(super) is_busy: bool,
    pub(super) progress: f32,
    pub(super) status_banner: String,
    pub(super) status_ok: Option<bool>,
    pub(super) pipeline_steps: Vec<PipelineStep>,
    pub(super) cancel_flag: Arc<AtomicBool>,
    pub(super) event_rx: Option<Receiver<WorkerEvent>>,
    pub(super) confirm_flash_modal: bool,

    // 日志控制台
    pub(super) logs: Vec<LogEntry>,
    pub(super) auto_scroll_logs: bool,
}

impl FpvFlasherApp {
    pub fn new(cc: &eframe::CreationContext<'_>) -> Self {
        configure_cross_platform_fonts(&cc.egui_ctx);
        Self::apply_theme(&cc.egui_ctx, true);

        let mut app = Self {
            zh: true,
            dark_mode: true,
            active_tab: ActiveTab::OneClick,
            available_ports: Vec::new(),
            selected_port: String::new(),
            baud_rate: 115200,
            dfu_status: None,
            mock_mode: false,
            fc_info: FcInfo::default(),
            esc_list: Vec::new(),
            bf_fw: None,
            bf_diff: None,
            esc_fw: None,
            esc_params: BluejayParams::default(),
            esc_params_path: None,
            esc_params_file_name: None,
            bf_flash_method: BfFlashMethod::Auto,
            enable_bf_fw: true,
            enable_bf_diff: true,
            enable_esc_fw: true,
            enable_esc_params: true,
            enforce_esc_layout_check: true,
            is_busy: false,
            progress: 0.0,
            status_banner: "就绪 — 请连接飞控 USB，载入固件/参数文件后点击一键刷新".into(),
            status_ok: None,
            pipeline_steps: Self::default_pipeline_steps(),
            cancel_flag: Arc::new(AtomicBool::new(false)),
            event_rx: None,
            confirm_flash_modal: false,
            logs: Vec::new(),
            auto_scroll_logs: true,
        };

        app.push_log(
            LogLevel::Info,
            "FPV Studio Flasher 已启动。安全提示：刷机与调参前请务必卸下所有桨叶！".into(),
        );
        app.refresh_ports();
        app
    }

    pub(super) fn default_pipeline_steps() -> Vec<PipelineStep> {
        vec![
            PipelineStep {
                id: "connect",
                title_zh: "1. 连接与设备检测",
                title_en: "1. Port / DFU Check",
                state: StepState::Pending,
                detail: String::new(),
            },
            PipelineStep {
                id: "bf_fw",
                title_zh: "2. 刷新 Betaflight 飞控固件",
                title_en: "2. Flash Betaflight Firmware",
                state: StepState::Pending,
                detail: String::new(),
            },
            PipelineStep {
                id: "bf_diff",
                title_zh: "3. 写入 Betaflight diff all 参数",
                title_en: "3. Apply Betaflight diff all",
                state: StepState::Pending,
                detail: String::new(),
            },
            PipelineStep {
                id: "esc_fw",
                title_zh: "4. 4-Way 刷新 Bluejay 电调固件",
                title_en: "4. Flash Bluejay ESC Firmware",
                state: StepState::Pending,
                detail: String::new(),
            },
            PipelineStep {
                id: "esc_params",
                title_zh: "5. 写入 Bluejay 电调参数与开机音乐",
                title_en: "5. Write Bluejay Settings & Melody",
                state: StepState::Pending,
                detail: String::new(),
            },
            PipelineStep {
                id: "verify",
                title_zh: "6. 最终回读版本验证",
                title_en: "6. Final Verification Readback",
                state: StepState::Pending,
                detail: String::new(),
            },
        ]
    }

    pub(super) fn apply_theme(ctx: &egui::Context, dark: bool) {
        let theme = if dark {
            egui::Theme::Dark
        } else {
            egui::Theme::Light
        };
        ctx.set_theme(theme);

        let mut visuals = if dark {
            egui::Visuals::dark()
        } else {
            egui::Visuals::light()
        };
        if dark {
            visuals.panel_fill = egui::Color32::from_rgb(17, 20, 26);
            visuals.window_fill = egui::Color32::from_rgb(22, 26, 34);
            visuals.extreme_bg_color = egui::Color32::from_rgb(12, 15, 20);
            visuals.selection.bg_fill = egui::Color32::from_rgb(37, 99, 235);
        }
        visuals.window_rounding = egui::Rounding::same(10.0);
        visuals.widgets.noninteractive.rounding = egui::Rounding::same(6.0);
        visuals.widgets.inactive.rounding = egui::Rounding::same(6.0);
        visuals.widgets.hovered.rounding = egui::Rounding::same(6.0);
        visuals.widgets.active.rounding = egui::Rounding::same(6.0);
        ctx.set_visuals_of(theme, visuals);
    }

    pub(super) fn t<'a>(&self, zh_str: &'a str, en_str: &'a str) -> &'a str {
        if self.zh {
            zh_str
        } else {
            en_str
        }
    }

    pub(super) fn push_log(&mut self, level: LogLevel, message: String) {
        self.logs.push(LogEntry {
            timestamp: Local::now().format("%H:%M:%S").to_string(),
            level,
            message,
        });
        if self.logs.len() > 1500 {
            self.logs.drain(0..300);
        }
    }

    pub(super) fn refresh_ports(&mut self) {
        self.available_ports.clear();
        match serialport::available_ports() {
            Ok(ports) => {
                for p in ports {
                    let label = match &p.port_type {
                        SerialPortType::UsbPort(u) => {
                            let prod = u.product.as_deref().unwrap_or("USB Serial");
                            format!("{} — {} ({:04X}:{:04X})", p.port_name, prod, u.vid, u.pid)
                        }
                        _ => p.port_name.clone(),
                    };
                    self.available_ports.push(SerialPortEntry {
                        name: p.port_name,
                        label,
                    });
                }
            }
            Err(e) => {
                self.push_log(LogLevel::Warn, format!("枚举串口失败: {}", e));
            }
        }

        if self.selected_port.is_empty()
            || !self
                .available_ports
                .iter()
                .any(|p| p.name == self.selected_port)
        {
            self.selected_port = self
                .available_ports
                .first()
                .map(|p| p.name.clone())
                .unwrap_or_default();
        }

        self.dfu_status = detect_dfu_device_info();
        if let Some(ref dfu) = self.dfu_status {
            self.push_log(LogLevel::Info, format!("检测到 DFU 设备: {}", dfu));
        }
    }

    pub(super) fn start_read_info(&mut self, ctx: &egui::Context) {
        if self.is_busy {
            return;
        }
        let (tx, rx) = mpsc::channel();
        self.event_rx = Some(rx);
        self.is_busy = true;
        self.progress = 0.0;
        self.status_ok = None;
        self.status_banner = self
            .t("正在读取飞控与电调版本信息...", "Reading FC & ESC info...")
            .into();

        let port = self.selected_port.clone();
        let baud = self.baud_rate;
        let mock = self.mock_mode;
        let ctx_clone = ctx.clone();

        thread::spawn(move || {
            run_read_all_info(port, baud, mock, tx, ctx_clone);
        });
    }

    pub(super) fn start_pipeline(&mut self, ctx: &egui::Context, job: AutoFlashJob) {
        if self.is_busy {
            return;
        }
        if job.apply_esc_params {
            let esc_n = self.esc_list.len().clamp(4, 8);
            if let Err(e) = validate_melody_config(&job.esc_params.melody, esc_n) {
                let msg = format!("无法开始刷写 — {}", e);
                self.push_log(LogLevel::Error, msg.clone());
                self.status_ok = Some(false);
                self.status_banner = msg;
                return;
            }
        }
        let (tx, rx) = mpsc::channel();
        self.event_rx = Some(rx);
        self.is_busy = true;
        self.progress = 0.0;
        self.status_ok = None;
        self.pipeline_steps = Self::default_pipeline_steps();
        self.cancel_flag.store(false, Ordering::Relaxed);
        self.status_banner = self
            .t(
                "正在执行全自动刷新与调参，请勿断开 USB 或电池！",
                "Flashing in progress — DO NOT unplug!",
            )
            .into();

        let cancel = Arc::clone(&self.cancel_flag);
        let ctx_clone = ctx.clone();

        thread::spawn(move || {
            run_auto_flash_pipeline(job, cancel, tx, ctx_clone);
        });
    }

    fn poll_worker_events(&mut self) {
        let mut finished = false;
        let mut pending = Vec::new();
        if let Some(ref rx) = self.event_rx {
            while let Ok(ev) = rx.try_recv() {
                pending.push(ev);
            }
        }
        for ev in pending {
            match ev {
                WorkerEvent::Log(lvl, msg) => self.push_log(lvl, msg),
                WorkerEvent::Progress(p) => self.progress = p,
                WorkerEvent::StepUpdate(id, st, detail) => {
                    if let Some(step) = self.pipeline_steps.iter_mut().find(|s| s.id == id) {
                        step.state = st;
                        step.detail = detail;
                    }
                }
                WorkerEvent::FcInfoUpdated(info) => self.fc_info = info,
                WorkerEvent::EscListUpdated(list) => {
                    // 将读取到的电调转向和基础参数同步回参数编辑器，方便微调
                    for esc in &list {
                        if esc.detected && (esc.index as usize) < 8 {
                            self.esc_params.motor_directions[esc.index as usize] =
                                MotorDirection::from_u8(esc.motor_direction);
                        }
                    }
                    if let Some(first) = list.iter().find(|e| e.detected) {
                        self.esc_params.startup_power_min = first.startup_power_min;
                        self.esc_params.startup_power_max = first.startup_power_max;
                        self.esc_params.demag_compensation = DemagCompensation::from_u8(first.demag);
                        self.esc_params.motor_timing = MotorTiming::from_u8(first.timing);
                        self.esc_params.temp_protection = first.temp_prot;
                    }
                    self.esc_list = list;
                }
                WorkerEvent::PortSwitched(new_port) => {
                    self.selected_port = new_port;
                }
                WorkerEvent::Finished { ok, summary } => {
                    self.is_busy = false;
                    self.status_ok = Some(ok);
                    self.status_banner = summary;
                    finished = true;
                }
            }
        }
        if finished {
            self.event_rx = None;
            self.refresh_ports();
        }
    }

    // 文件载入动作
    pub(super) fn pick_bf_firmware(&mut self) {
        if let Some(path) = rfd::FileDialog::new()
            .set_title("选择 Betaflight 飞控固件 (.hex)")
            .add_filter("Intel HEX Firmware", &["hex", "HEX"])
            .pick_file()
        {
            match LoadedFirmware::parse_hex_file(path) {
                Ok(fw) => {
                    self.push_log(
                        LogLevel::Success,
                        format!(
                            "已载入 Betaflight 固件: {} ({} 字节, 0x{:08X}..0x{:08X}, CRC32={:08X})",
                            fw.file_name, fw.total_bytes, fw.min_addr, fw.max_addr, fw.crc32
                        ),
                    );
                    self.bf_fw = Some(fw);
                    self.enable_bf_fw = true;
                }
                Err(e) => self.push_log(LogLevel::Error, format!("Betaflight 固件解析失败: {}", e)),
            }
        }
    }

    pub(super) fn pick_bf_diff(&mut self) {
        if let Some(path) = rfd::FileDialog::new()
            .set_title("选择 Betaflight CLI diff all 参数文件")
            .add_filter("CLI Diff / Text", &["txt", "cfg", "diff", "cli"])
            .pick_file()
        {
            match LoadedDiffAll::load_file(path) {
                Ok(diff) => {
                    self.push_log(
                        LogLevel::Success,
                        format!(
                            "已载入 Betaflight diff all: {} ({} 条有效命令)",
                            diff.file_name,
                            diff.commands.len()
                        ),
                    );
                    self.bf_diff = Some(diff);
                    self.enable_bf_diff = true;
                }
                Err(e) => self.push_log(LogLevel::Error, format!("diff all 文件读取失败: {}", e)),
            }
        }
    }

    pub(super) fn pick_esc_firmware(&mut self) {
        if let Some(path) = rfd::FileDialog::new()
            .set_title("选择 Bluejay 电调固件 (.hex)")
            .add_filter("Bluejay Intel HEX", &["hex", "HEX"])
            .pick_file()
        {
            match LoadedFirmware::parse_hex_file(path) {
                Ok(fw) => {
                    let layout_info = fw
                        .detected_layout_hint
                        .as_deref()
                        .unwrap_or("未识别(请核对型号)");
                    self.push_log(
                        LogLevel::Success,
                        format!(
                            "已载入 Bluejay 电调固件: {} ({} 字节, Layout提示: {})",
                            fw.file_name, fw.total_bytes, layout_info
                        ),
                    );
                    self.esc_fw = Some(fw);
                    self.enable_esc_fw = true;
                }
                Err(e) => self.push_log(LogLevel::Error, format!("Bluejay 固件解析失败: {}", e)),
            }
        }
    }

    pub(super) fn save_esc_params_json(&mut self) {
        let default_name = self
            .esc_params_file_name
            .as_deref()
            .unwrap_or("bluejay_config.json");
        if let Some(path) = rfd::FileDialog::new()
            .set_title("导出 Bluejay 电调配置与开机音乐 (.json)")
            .set_file_name(default_name)
            .add_filter("Bluejay JSON Config", &["json"])
            .save_file()
        {
            match serde_json::to_string_pretty(&self.esc_params) {
                Ok(json) => match fs::write(&path, json) {
                    Ok(_) => {
                        let fname = path
                            .file_name()
                            .map(|s| s.to_string_lossy().to_string())
                            .unwrap_or_else(|| "bluejay_config.json".into());
                        self.esc_params_path = Some(path.clone());
                        self.esc_params_file_name = Some(fname.clone());
                        self.push_log(
                            LogLevel::Success,
                            format!(
                                "已导出 Bluejay 配置与开机音乐至 {} ({})",
                                fname,
                                self.esc_melody_summary()
                            ),
                        );
                    }
                    Err(e) => self.push_log(LogLevel::Error, format!("导出失败: {}", e)),
                },
                Err(e) => self.push_log(LogLevel::Error, format!("序列化失败: {}", e)),
            }
        }
    }

    pub(super) fn load_esc_params_json(&mut self) {
        if let Some(path) = rfd::FileDialog::new()
            .set_title("载入 Bluejay 电调配置与开机音乐 (.json)")
            .add_filter("Bluejay JSON Config", &["json"])
            .pick_file()
        {
            match fs::read_to_string(&path)
                .map_err(|e| e.to_string())
                .and_then(|s| serde_json::from_str::<BluejayParams>(&s).map_err(|e| e.to_string()))
            {
                Ok(params) => {
                    let fname = path
                        .file_name()
                        .map(|s| s.to_string_lossy().to_string())
                        .unwrap_or_else(|| "bluejay_config.json".into());
                    self.esc_params = params;
                    self.esc_params_path = Some(path);
                    self.esc_params_file_name = Some(fname.clone());
                    self.enable_esc_params = true;
                    let summary = self.esc_melody_summary();
                    self.push_log(
                        LogLevel::Success,
                        format!(
                            "已载入 Bluejay 电调配置 JSON: {} (起转 {}-{} | {})",
                            fname,
                            self.esc_params.startup_power_min,
                            self.esc_params.startup_power_max,
                            summary
                        ),
                    );
                }
                Err(e) => self.push_log(LogLevel::Error, format!("载入电调配置 JSON 失败: {}", e)),
            }
        }
    }

    pub(super) fn esc_melody_summary(&self) -> String {
        match self.esc_params.melody.mode {
            BluejayMelodyMode::KeepExisting => self.t("音乐: 保持现有", "Melody: Keep").into(),
            BluejayMelodyMode::DefaultBeep => self.t("音乐: 默认蜂鸣", "Melody: Default").into(),
            BluejayMelodyMode::CustomShared => {
                match encode_rtttl_to_bluejay(
                    &self.esc_params.melody.shared_rtttl,
                    self.esc_params.melody.gen_interval,
                ) {
                    Ok(enc) => format!(
                        "{}: {} ({} {})",
                        self.t("🎵统一旋律", "🎵Shared"),
                        enc.name,
                        enc.note_count,
                        self.t("音符", "notes")
                    ),
                    Err(_) => self.t("⚠统一旋律语法有误", "⚠Invalid RTTTL").into(),
                }
            }
            BluejayMelodyMode::CustomPerEsc => {
                let n = self.esc_list.len().clamp(4, 8);
                let active = (0..n)
                    .filter(|&i| !self.esc_params.melody.per_esc_rtttl[i].trim().is_empty())
                    .count();
                format!("{} ({}/{})", self.t("🎵多声部旋律", "🎵Per-ESC"), active, n)
            }
        }
    }

    pub(super) fn build_current_job(&self) -> AutoFlashJob {
        AutoFlashJob {
            port_name: self.selected_port.clone(),
            baud_rate: self.baud_rate,
            mock_mode: self.mock_mode,
            bf_flash_method: self.bf_flash_method,
            flash_bf_fw: self.enable_bf_fw && self.bf_fw.is_some(),
            apply_bf_diff: self.enable_bf_diff && self.bf_diff.is_some(),
            flash_esc_fw: self.enable_esc_fw && self.esc_fw.is_some(),
            apply_esc_params: self.enable_esc_params,
            enforce_esc_layout_check: self.enforce_esc_layout_check,
            bf_fw: self.bf_fw.clone(),
            bf_diff: self.bf_diff.clone(),
            esc_fw: self.esc_fw.clone(),
            esc_params: self.esc_params.clone(),
        }
    }

    pub(super) fn card_frame(&self) -> egui::Frame {
        let fill = if self.dark_mode {
            egui::Color32::from_rgb(24, 29, 38)
        } else {
            egui::Color32::from_rgb(246, 248, 252)
        };
        let stroke_color = if self.dark_mode {
            egui::Color32::from_rgb(44, 52, 68)
        } else {
            egui::Color32::from_rgb(212, 220, 232)
        };
        egui::Frame::none()
            .fill(fill)
            .stroke(egui::Stroke::new(1.0_f32, stroke_color))
            .rounding(egui::Rounding::same(10.0))
            .inner_margin(egui::Margin::same(14.0))
    }

    pub(super) fn log_color(level: LogLevel) -> egui::Color32 {
        match level {
            LogLevel::Info => egui::Color32::from_rgb(203, 213, 225),
            LogLevel::Success => egui::Color32::from_rgb(52, 211, 153),
            LogLevel::Warn => egui::Color32::from_rgb(251, 191, 36),
            LogLevel::Error => egui::Color32::from_rgb(248, 113, 113),
            LogLevel::Cli => egui::Color32::from_rgb(125, 211, 252),
        }
    }
}

impl eframe::App for FpvFlasherApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        self.poll_worker_events();
        if self.is_busy {
            ctx.request_repaint_after(Duration::from_millis(60));
        }

        self.render_top_bar(ctx);
        self.render_sidebar(ctx);
        self.render_bottom_status_bar(ctx);

        egui::CentralPanel::default().show(ctx, |ui| {
            egui::ScrollArea::vertical().show(ui, |ui| {
                ui.add_space(4.0);
                match self.active_tab {
                    ActiveTab::OneClick => self.render_one_click_tab(ui, ctx),
                    ActiveTab::Betaflight => self.render_betaflight_tab(ui, ctx),
                    ActiveTab::Bluejay => self.render_bluejay_tab(ui, ctx),
                    ActiveTab::Console => self.render_console_tab(ui),
                }
            });
        });

        self.render_safety_confirm_modal(ctx);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn apply_theme_pins_explicit_theme_regardless_of_system_theme() {
        let ctx = egui::Context::default();
        FpvFlasherApp::apply_theme(&ctx, true);

        let mut light_os_input = egui::RawInput::default();
        light_os_input.system_theme = Some(egui::Theme::Light);
        ctx.begin_pass(light_os_input);
        let _ = ctx.end_pass();

        assert_eq!(ctx.theme(), egui::Theme::Dark);
        assert!(ctx.style().visuals.dark_mode);
        assert_eq!(
            ctx.style().visuals.panel_fill,
            egui::Color32::from_rgb(17, 20, 26)
        );

        FpvFlasherApp::apply_theme(&ctx, false);
        let mut dark_os_input = egui::RawInput::default();
        dark_os_input.system_theme = Some(egui::Theme::Dark);
        ctx.begin_pass(dark_os_input);
        let _ = ctx.end_pass();

        assert_eq!(ctx.theme(), egui::Theme::Light);
        assert!(!ctx.style().visuals.dark_mode);
    }
}
