//! ============================================================================
//! FPV Studio Flasher — 跨平台 FPV 无人机 Betaflight & Bluejay 一键刷机调参工具
//! ============================================================================
//!
//! 模块结构：
//! - `types`    : 错误类型、核心数据结构与跨模块事件定义
//! - `firmware` : Intel HEX (`.hex`) 与 Betaflight CLI `diff all` 文件解析器
//! - `msp`      : Betaflight MSP v1 通信、飞控信息读取与 Bootloader / 4-Way 入口
//! - `cli`      : Betaflight CLI 批处理引擎 (`diff all` 流式写入与校验)
//! - `dfu`      : STM32/AT32 USB DFU (DfuSe) 与 STM32 USART AN3155 刷写器
//! - `fourway`  : 4-Way Interface (4WIF) 协议、MCU 规格及 Bluejay EEPROM 读写
//! - `melody`   : Bluejay RTTTL 开机音乐编码器与内置预设
//! - `worker`   : 后台读取与一键全自动刷机调参流水线
//! - `app`      : 跨平台 GUI (`eframe` / `egui`) 主窗口、各功能标签页与状态管理
//! ============================================================================

#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

mod app;
mod cli;
mod dfu;
mod firmware;
mod fourway;
mod melody;
mod msp;
mod types;
mod worker;

use app::FpvFlasherApp;
use eframe::egui;

fn main() -> eframe::Result<()> {
    let native_options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title("FPV Studio Flasher — Betaflight & Bluejay 一键刷机调参工具")
            .with_inner_size([1160.0, 760.0])
            .with_min_inner_size([920.0, 620.0]),
        ..Default::default()
    };

    eframe::run_native(
        "FPV Studio Flasher",
        native_options,
        Box::new(|cc| Ok(Box::new(FpvFlasherApp::new(cc)))),
    )
}