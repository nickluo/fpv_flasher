//! ============================================================================
//! FPV Studio Flasher — 跨平台 FPV 无人机 Betaflight & Bluejay 一键刷机调参工具
//! ============================================================================
//!
//! 功能特性：
//! 1. 跨平台原生 GUI (Windows / macOS / Linux)，基于 `eframe` / `egui`，自动加载系统中文字体。
//! 2. 飞控信息读取：通过 MSP v1 读取 Betaflight 固件版本、目标板型号、构建日期、API 版本与 UID。
//! 3. 电调信息读取：通过 MSP 4-Way Passthrough (`0x2F`/`0x2E`) 读取每颗电调的 Bluejay/BLHeli_S
//!    固件版本、Layout 型号、MCU 信息及当前 EEPROM (`0x1A00`) 参数。
//! 4. 固件与参数载入：
//!    - 支持解析标准 Intel HEX (`.hex`) 格式的 Betaflight 飞控固件与 Bluejay 电调固件。
//!    - 支持解析 Betaflight CLI `diff all` 参数文件（自动提取来源版本、过滤注释与空行）。
//!    - 支持可视化的 Bluejay 参数与自定义开机音乐 (RTTTL 统一/多声部和弦) 编辑，支持作为 JSON 配置文件载入、导出并用于一键刷新。
//! 5. 一键全自动流水线：
//!    连接检测 -> Betaflight 固件刷写 (自动切 Bootloader / USB DFU 或串口 AN3155) ->
//!    等待重连并自动写入 `diff all` -> 进入 4-Way 透传刷写 Bluejay 固件（带 Bootloader 区保护与 Layout 校验） ->
//!    写入 Bluejay 参数 -> 退出透传并回读最新固件版本信息验证。
//! 6. 内置安全模拟模式 (Mock Mode)：未连接真实无人机时也可完整体验界面交互与全自动流水线。
//!
//! ----------------------------------------------------------------------------
//! 构建与运行指南 (Cargo.toml 配置参考)
//! ----------------------------------------------------------------------------
//! 请在项目根目录创建 `Cargo.toml`，将本文件保存为 `src/main.rs`，然后运行 `cargo run --release`：
//!
//! ```toml
//! [package]
//! name = "fpv_flasher"
//! version = "1.0.0"
//! edition = "2021"
//!
//! [dependencies]
//! eframe = "0.29"
//! egui = "0.29"
//! serialport = "4.6"
//! rusb = "0.9"
//! rfd = "0.15"
//! serde = { version = "1.0", features = ["derive"] }
//! serde_json = "1.0"
//! chrono = "0.4"
//! ```
//!
//! 平台驱动说明：
//! - Windows: 若使用 USB DFU 刷写 Betaflight，请确保已通过 ImpulseRC Driver Fixer 或 Zadig 为 STM32 BOOTLOADER 安装 WinUSB 驱动。
//! - Linux: 请将当前用户加入 `dialout` / `uucp` 组，并为 STM32 DFU (`0483:df11`) 配置 udev 权限规则。
//! - macOS: 无需额外驱动，开箱即用。
//! ============================================================================

#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

use chrono::Local;
use eframe::egui;
use serde::{Deserialize, Serialize};
use serialport::{ClearBuffer, DataBits, Parity, SerialPort, SerialPortType, StopBits};
use std::collections::BTreeMap;
use std::fmt;
use std::fs;
use std::io::Write;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, Sender};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

// ============================================================================
// 1. 错误类型与基础数据结构定义
// ============================================================================

#[derive(Debug, Clone)]
pub struct FlasherError(pub String);

impl fmt::Display for FlasherError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}", self.0)
    }
}

impl std::error::Error for FlasherError {}

impl From<std::io::Error> for FlasherError {
    fn from(e: std::io::Error) -> Self {
        Self(format!("IO 错误: {}", e))
    }
}

impl From<serialport::Error> for FlasherError {
    fn from(e: serialport::Error) -> Self {
        Self(format!("串口错误: {}", e))
    }
}

impl From<rusb::Error> for FlasherError {
    fn from(e: rusb::Error) -> Self {
        Self(format!("USB DFU 错误: {}", e))
    }
}

type Result<T> = std::result::Result<T, FlasherError>;

/// 日志级别
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LogLevel {
    Info,
    Success,
    Warn,
    Error,
    Cli,
}

/// 单条日志记录
#[derive(Debug, Clone)]
pub struct LogEntry {
    pub timestamp: String,
    pub level: LogLevel,
    pub message: String,
}

/// Betaflight 飞控刷写传输方式
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum BfFlashMethod {
    /// 自动优先尝试 USB DFU (DfuSe)，若未发现 DFU 设备则回退到 STM32 串口 Bootloader (AN3155)
    Auto,
    /// STM32 / AT32 USB DFU 模式 (VID 0x0483/0x2E3C, PID 0xDF11)
    UsbDfu,
    /// STM32 USART 串口 Bootloader (AN3155, 8E1)
    SerialAn3155,
}

/// 飞控当前固件与硬件信息（通过 MSP v1 获取）
#[derive(Debug, Clone, Default)]
pub struct FcInfo {
    pub connected: bool,
    pub port_name: String,
    pub api_version: String,
    pub fc_variant: String,
    pub fc_version: String,
    pub board_id: String,
    pub target_name: String,
    pub build_info: String,
    pub uid: String,
    pub motor_count: u8,
}

/// Bluejay 电机转向枚举（对应 EEPROM 偏移 0x07）
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum MotorDirection {
    Normal = 1,
    Reversed = 2,
    Bidirectional = 3,
    BidirectionalReversed = 4,
}

impl MotorDirection {
    pub fn from_u8(v: u8) -> Self {
        match v {
            2 => Self::Reversed,
            3 => Self::Bidirectional,
            4 => Self::BidirectionalReversed,
            _ => Self::Normal,
        }
    }

    pub fn label(&self, zh: bool) -> &'static str {
        match (self, zh) {
            (Self::Normal, true) => "正向 (Normal)",
            (Self::Reversed, true) => "反向 (Reversed)",
            (Self::Bidirectional, true) => "双向正向 (3D Normal)",
            (Self::BidirectionalReversed, true) => "双向反向 (3D Rev)",
            (Self::Normal, false) => "Normal",
            (Self::Reversed, false) => "Reversed",
            (Self::Bidirectional, false) => "Bidirectional",
            (Self::BidirectionalReversed, false) => "Bidirectional Rev",
        }
    }
}

/// Bluejay 消磁补偿（对应 EEPROM 偏移 0x08）
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum DemagCompensation {
    Off = 1,
    Low = 2,
    High = 3,
}

impl DemagCompensation {
    pub fn from_u8(v: u8) -> Self {
        match v {
            1 => Self::Off,
            3 => Self::High,
            _ => Self::Low,
        }
    }

    pub fn label(&self, zh: bool) -> &'static str {
        match (self, zh) {
            (Self::Off, true) => "关闭 (Off)",
            (Self::Low, true) => "低 (Low - 推荐)",
            (Self::High, true) => "高 (High)",
            (Self::Off, false) => "Off",
            (Self::Low, false) => "Low",
            (Self::High, false) => "High",
        }
    }
}

/// Bluejay 电机进角（对应 EEPROM 偏移 0x09，1..5 对应传统 BLHeli_S 档位或 Bluejay 进角值）
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum MotorTiming {
    Low = 1,
    MediumLow = 2,
    Medium = 3,
    MediumHigh = 4,
    High = 5,
}

impl MotorTiming {
    pub fn from_u8(v: u8) -> Self {
        match v {
            1 => Self::Low,
            2 => Self::MediumLow,
            4 => Self::MediumHigh,
            5 => Self::High,
            _ => Self::Medium,
        }
    }

    pub fn label(&self, zh: bool) -> &'static str {
        match (self, zh) {
            (Self::Low, true) => "低 (0° / Low)",
            (Self::MediumLow, true) => "中低 (7.5° / Med-Low)",
            (Self::Medium, true) => "中 (15° / Medium)",
            (Self::MediumHigh, true) => "中高 (22.5° / Med-High 推荐)",
            (Self::High, true) => "高 (30° / High)",
            (Self::Low, false) => "Low (0 deg)",
            (Self::MediumLow, false) => "Medium-Low (7.5 deg)",
            (Self::Medium, false) => "Medium (15 deg)",
            (Self::MediumHigh, false) => "Medium-High (22.5 deg)",
            (Self::High, false) => "High (30 deg)",
        }
    }
}

/// Bluejay 开机音乐写入模式（对应 EEPROM 0x1A70..0x1AEF，共 128 字节）
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum BluejayMelodyMode {
    /// 保持电调现有开机音乐不变
    KeepExisting,
    /// 恢复 Bluejay 默认开机蜂鸣提示音
    DefaultBeep,
    /// 所有电调使用同一首自定义 RTTTL 旋律
    CustomShared,
    /// 每颗电调独立配置 RTTTL（支持四声部和弦开机音乐）
    CustomPerEsc,
}

impl Default for BluejayMelodyMode {
    fn default() -> Self {
        Self::KeepExisting
    }
}

impl BluejayMelodyMode {
    pub fn label(&self, zh: bool) -> &'static str {
        match (self, zh) {
            (Self::KeepExisting, true) => "保持电调现有音乐",
            (Self::DefaultBeep, true) => "恢复默认蜂鸣音",
            (Self::CustomShared, true) => "统一自定义旋律 (RTTTL)",
            (Self::CustomPerEsc, true) => "各电调独立旋律 (多声部和弦)",
            (Self::KeepExisting, false) => "Keep Existing",
            (Self::DefaultBeep, false) => "Default Beep",
            (Self::CustomShared, false) => "Custom Shared (RTTTL)",
            (Self::CustomPerEsc, false) => "Per-ESC Custom (Chord)",
        }
    }
}

/// Bluejay 自定义开机音乐配置（随 BluejayParams 一起序列化到 JSON）
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct BluejayMelodyConfig {
    pub mode: BluejayMelodyMode,
    /// 音符间停顿间隔 (EEPROM 0x1A71, 0..32，越大越有断奏感)
    pub gen_interval: u8,
    /// 统一自定义旋律 RTTTL 字符串
    pub shared_rtttl: String,
    /// 1~8 号电调独立 RTTTL 字符串（多声部和弦模式使用）
    pub per_esc_rtttl: [String; 8],
}

impl Default for BluejayMelodyConfig {
    fn default() -> Self {
        Self {
            mode: BluejayMelodyMode::KeepExisting,
            gen_interval: 4,
            shared_rtttl: "Bluejay:d=8,o=5,b=180:c,e,g,4c6".to_string(),
            per_esc_rtttl: [
                "Chord1:d=8,o=5,b=160:c,p,c,2c".to_string(),
                "Chord2:d=8,o=5,b=160:p,e,e,2e".to_string(),
                "Chord3:d=8,o=5,b=160:p,p,g,2g".to_string(),
                "Chord4:d=8,o=5,b=160:p,p,p,2c6".to_string(),
                String::new(),
                String::new(),
                String::new(),
                String::new(),
            ],
        }
    }
}

/// Bluejay 可调参数集合（支持 JSON 导入导出与一键载入）
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BluejayParams {
    /// 每颗电调独立转向（最多支持 8 轴）
    pub motor_directions: [MotorDirection; 8],
    /// 最小启动功率 (Bluejay 0.19+, 1000..1200 映射或 0..255，常用 1020..1150 -> 原始字节 0..255)
    pub startup_power_min: u8,
    /// 最大启动功率
    pub startup_power_max: u8,
    /// RPM 功率斜率 (0..13)
    pub rpm_power_slope: u8,
    /// PWM 抖动 (0..5)
    pub pwm_dithering: u8,
    /// 消磁补偿
    pub demag_compensation: DemagCompensation,
    /// 电机进角
    pub motor_timing: MotorTiming,
    /// 蜂鸣提示强度 (1..255)
    pub beep_strength: u8,
    /// 信标报警强度 (1..255)
    pub beacon_strength: u8,
    /// 信标延迟 (1=1m, 2=2m, 3=5m, 4=10m, 5=关闭)
    pub beacon_delay: u8,
    /// 温度保护 (0=关闭, 1..7 对应 80°C..140°C)
    pub temp_protection: u8,
    /// 低转速功率保护
    pub low_rpm_power_protect: bool,
    /// 停转刹车
    pub brake_on_stop: bool,
    /// 自定义开机音乐配置（与 JSON 配置一同导出/载入）
    #[serde(default)]
    pub melody: BluejayMelodyConfig,
}

impl Default for BluejayParams {
    fn default() -> Self {
        Self {
            motor_directions: [
                MotorDirection::Normal,
                MotorDirection::Reversed,
                MotorDirection::Reversed,
                MotorDirection::Normal,
                MotorDirection::Normal,
                MotorDirection::Normal,
                MotorDirection::Normal,
                MotorDirection::Normal,
            ],
            startup_power_min: 105, // ~1050 典型小机/5寸起转功率
            startup_power_max: 115, // ~1150 最大起转功率
            rpm_power_slope: 9,
            pwm_dithering: 3,
            demag_compensation: DemagCompensation::Low,
            motor_timing: MotorTiming::MediumHigh,
            beep_strength: 40,
            beacon_strength: 80,
            beacon_delay: 4, // 10 分钟
            temp_protection: 7, // 140°C
            low_rpm_power_protect: true,
            brake_on_stop: false,
            melody: BluejayMelodyConfig::default(),
        }
    }
}

/// 单颗电调的实时读取信息
#[derive(Debug, Clone, Default)]
pub struct EscInfo {
    pub index: u8,
    pub detected: bool,
    pub signature: u16,
    pub interface_mode: u8,
    pub main_rev: u8,
    pub sub_rev: u8,
    pub layout_rev: u8,
    pub layout_name: String,
    pub mcu_name: String,
    pub firmware_name: String,
    pub motor_direction: u8,
    pub startup_power_min: u8,
    pub startup_power_max: u8,
    pub demag: u8,
    pub timing: u8,
    pub temp_prot: u8,
    pub has_custom_melody: bool,
    pub raw_eeprom: Vec<u8>,
}

impl EscInfo {
    pub fn version_string(&self) -> String {
        if !self.detected {
            return "未检测到".to_string();
        }
        let prefix = if self.interface_mode == FOURWAY_MODE_ARM_BLB {
            if self.firmware_name.to_lowercase().contains("blheli") {
                "BLHeli_32"
            } else {
                "AM32"
            }
        } else if self.layout_rev == 33
            || self.layout_rev >= 200
            || self.firmware_name.to_lowercase().contains("bluejay")
        {
            "Bluejay"
        } else {
            "BLHeli_S"
        };
        format!("{} {}.{} (LayoutRev {})", prefix, self.main_rev, self.sub_rev, self.layout_rev)
    }
}

/// 一键全自动任务流水线步骤状态
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StepState {
    Pending,
    Skipped,
    Running,
    Done,
    Failed,
}

#[derive(Debug, Clone)]
pub struct PipelineStep {
    pub id: &'static str,
    pub title_zh: &'static str,
    pub title_en: &'static str,
    pub state: StepState,
    pub detail: String,
}

// ============================================================================
// 2. Intel HEX (.hex) 解析器 — 兼容 Betaflight 与 Bluejay 固件
// ============================================================================

#[derive(Debug, Clone)]
pub struct HexSegment {
    pub start_addr: u32,
    pub data: Vec<u8>,
}

#[derive(Debug, Clone)]
pub struct LoadedFirmware {
    pub path: PathBuf,
    pub file_name: String,
    pub segments: Vec<HexSegment>,
    pub total_bytes: usize,
    pub min_addr: u32,
    pub max_addr: u32,
    pub crc32: u32,
    /// 从 Bluejay 固件中尝试提取的布局标识（例如 "A-H-10" / "J-H-30"）
    pub detected_layout_hint: Option<String>,
    /// 从固件名推断的版本提示
    pub version_hint: String,
}

impl LoadedFirmware {
    /// 解析标准 Intel HEX 文件并验证每行校验和
    pub fn parse_hex_file(path: PathBuf) -> Result<Self> {
        let content = fs::read_to_string(&path)
            .map_err(|e| FlasherError(format!("无法读取固件文件 {:?}: {}", path, e)))?;

        let mut ext_linear_addr: u32 = 0;
        let mut ext_seg_addr: u32 = 0;
        let mut bytes_map: BTreeMap<u32, u8> = BTreeMap::new();
        let mut eof_seen = false;

        for (line_no, raw_line) in content.lines().enumerate() {
            let line = raw_line.trim();
            if line.is_empty() {
                continue;
            }
            if !line.starts_with(':') {
                return Err(FlasherError(format!(
                    "HEX 格式错误：第 {} 行缺少起始冒号 ':'",
                    line_no + 1
                )));
            }
            let hex_str = &line[1..];
            if hex_str.len() < 10 || hex_str.len() % 2 != 0 {
                return Err(FlasherError(format!(
                    "HEX 格式错误：第 {} 行长度非法",
                    line_no + 1
                )));
            }

            let mut bytes = Vec::with_capacity(hex_str.len() / 2);
            for i in (0..hex_str.len()).step_by(2) {
                let b = u8::from_str_radix(&hex_str[i..i + 2], 16).map_err(|_| {
                    FlasherError(format!("HEX 解析错误：第 {} 行包含非十六进制字符", line_no + 1))
                })?;
                bytes.push(b);
            }

            // 校验和检查：所有字节相加低 8 位必须为 0
            let sum: u8 = bytes.iter().fold(0u8, |acc, &b| acc.wrapping_add(b));
            if sum != 0 {
                return Err(FlasherError(format!(
                    "HEX 校验和失败：第 {} 行校验不通过 (sum=0x{:02X})",
                    line_no + 1,
                    sum
                )));
            }

            let byte_count = bytes[0] as usize;
            if bytes.len() != byte_count + 5 {
                return Err(FlasherError(format!(
                    "HEX 数据长度不匹配：第 {} 行声明 {} 字节",
                    line_no + 1,
                    byte_count
                )));
            }

            let addr_offset = ((bytes[1] as u32) << 8) | (bytes[2] as u32);
            let rec_type = bytes[3];
            let data = &bytes[4..4 + byte_count];

            match rec_type {
                0x00 => {
                    let base = ext_linear_addr.wrapping_add(ext_seg_addr);
                    for (i, &b) in data.iter().enumerate() {
                        bytes_map.insert(base.wrapping_add(addr_offset).wrapping_add(i as u32), b);
                    }
                }
                0x01 => {
                    eof_seen = true;
                    break;
                }
                0x02 => {
                    if data.len() == 2 {
                        ext_seg_addr = (((data[0] as u32) << 8) | (data[1] as u32)) << 4;
                    }
                }
                0x04 => {
                    if data.len() == 2 {
                        ext_linear_addr = (((data[0] as u32) << 8) | (data[1] as u32)) << 16;
                    }
                }
                0x03 | 0x05 => {
                    // Start Segment / Linear Address 记录，安全忽略
                }
                other => {
                    return Err(FlasherError(format!(
                        "不支持的 Intel HEX 记录类型 0x{:02X} (第 {} 行)",
                        other,
                        line_no + 1
                    )));
                }
            }
        }

        if bytes_map.is_empty() {
            return Err(FlasherError("HEX 文件不包含任何有效程序数据".into()));
        }
        if !eof_seen {
            // 某些简化工具生成的 HEX 可能省略 EOF，但仍给出提醒
        }

        // 将有序地址合并为连续内存段
        let mut segments: Vec<HexSegment> = Vec::new();
        let mut crc_state: u32 = 0xFFFF_FFFF;
        for (&addr, &b) in &bytes_map {
            crc_state = crc32_update(crc_state, b);
            if let Some(last) = segments.last_mut() {
                if last.start_addr + (last.data.len() as u32) == addr {
                    last.data.push(b);
                    continue;
                }
            }
            segments.push(HexSegment {
                start_addr: addr,
                data: vec![b],
            });
        }
        let crc32 = !crc_state;
        let min_addr = *bytes_map.keys().next().unwrap_or(&0);
        let max_addr = *bytes_map.keys().next_back().unwrap_or(&0);

        let file_name = path
            .file_name()
            .map(|s| s.to_string_lossy().to_string())
            .unwrap_or_else(|| "unknown.hex".to_string());

        // 尝试从 Bluejay 0x1A40 EEPROM 区域或文件名提取 Layout 提示 (如 A-H-10 / Q-H-25)
        let mut detected_layout_hint = None;
        if min_addr < 0x2000 {
            let mut layout_bytes = Vec::new();
            for offset in 0..16u32 {
                if let Some(&b) = bytes_map.get(&(0x1A40 + offset)) {
                    if b.is_ascii_graphic() || b == b' ' {
                        layout_bytes.push(b);
                    }
                }
            }
            let s = String::from_utf8_lossy(&layout_bytes).trim().to_string();
            if s.len() >= 4 && s.contains('-') {
                detected_layout_hint = Some(s);
            }
        }
        if detected_layout_hint.is_none() {
            // 从文件名中匹配类似 "A-H-10" / "Q-H-25" 的模式
            let upper = file_name.to_uppercase();
            for token in upper.split(|c: char| c == '_' || c == '.' || c == ' ') {
                let parts: Vec<&str> = token.split('-').collect();
                if parts.len() == 3
                    && parts[0].len() == 1
                    && parts[1].len() == 1
                    && parts[2].chars().all(|c| c.is_ascii_digit())
                {
                    detected_layout_hint = Some(token.to_string());
                    break;
                }
            }
        }

        let version_hint = file_name.trim_end_matches(".hex").trim_end_matches(".HEX").to_string();

        Ok(Self {
            path,
            file_name,
            segments,
            total_bytes: bytes_map.len(),
            min_addr,
            max_addr,
            crc32,
            detected_layout_hint,
            version_hint,
        })
    }

    /// 导出指定地址范围的扁平字节数组（未定义地址填充 0xFF）
    pub fn flatten_range(&self, start: u32, len: usize) -> Vec<u8> {
        let mut out = vec![0xFFu8; len];
        let end = start + len as u32;
        for seg in &self.segments {
            for (i, &b) in seg.data.iter().enumerate() {
                let addr = seg.start_addr + i as u32;
                if addr >= start && addr < end {
                    out[(addr - start) as usize] = b;
                }
            }
        }
        out
    }
}

fn crc32_update(mut crc: u32, byte: u8) -> u32 {
    crc ^= byte as u32;
    for _ in 0..8 {
        let mask = (crc & 1).wrapping_neg();
        crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
    }
    crc
}

// ============================================================================
// 3. Betaflight CLI `diff all` 参数文件解析器
// ============================================================================

#[derive(Debug, Clone)]
pub struct LoadedDiffAll {
    pub path: PathBuf,
    pub file_name: String,
    pub raw_text: String,
    pub commands: Vec<String>,
    pub source_header: Option<String>,
}

impl LoadedDiffAll {
    pub fn load_file(path: PathBuf) -> Result<Self> {
        let raw_text = fs::read_to_string(&path)
            .map_err(|e| FlasherError(format!("无法读取 diff all 文件 {:?}: {}", path, e)))?;
        let file_name = path
            .file_name()
            .map(|s| s.to_string_lossy().to_string())
            .unwrap_or_else(|| "diff_all.txt".to_string());

        Ok(Self::from_text(path, file_name, raw_text))
    }

    pub fn from_text(path: PathBuf, file_name: String, raw_text: String) -> Self {
        let mut commands = Vec::new();
        let mut source_header = None;

        for line in raw_text.lines() {
            let trimmed = line.trim();
            if trimmed.is_empty() {
                continue;
            }
            if trimmed.starts_with('#') {
                if source_header.is_none() && trimmed.to_lowercase().contains("betaflight") {
                    source_header = Some(trimmed.trim_start_matches('#').trim().to_string());
                }
                continue;
            }
            // 忽略 CLI 导出末尾自带的 save，由刷写流程统一控制最终保存
            if trimmed.eq_ignore_ascii_case("save") {
                continue;
            }
            commands.push(trimmed.to_string());
        }

        Self {
            path,
            file_name,
            raw_text,
            commands,
            source_header,
        }
    }
}

// ============================================================================
// 4. MSP v1 协议客户端 (Betaflight 飞控通信与 4-Way 透传入口)
// ============================================================================

const MSP_API_VERSION: u8 = 1;
const MSP_FC_VARIANT: u8 = 2;
const MSP_FC_VERSION: u8 = 3;
const MSP_BOARD_INFO: u8 = 4;
const MSP_BUILD_INFO: u8 = 5;
const MSP_REBOOT: u8 = 68;
const MSP_MOTOR_CONFIG: u8 = 131;
const MSP_UID: u8 = 160;
const MSP_SET_PASSTHROUGH: u8 = 245;

/// 解析 Betaflight `MSP_BUILD_INFO` 响应：
/// - `0..11`: 构建日期 (ASCII，如 `"Dec  8 2026"`)
/// - `11..19`: 构建时间 (ASCII，如 `"10:44:55"`)
/// - `19..26`: Git 短哈希 (ASCII，如 `"7434fc3"`)
/// - `26..`: 二进制编译选项 `uint16_t[]` (`sbufWriteBuildInfoFlags`)，不能直接当字符串显示
pub fn parse_msp_build_info(data: &[u8]) -> String {
    if data.len() >= 19 && data[0..19].iter().all(|&b| b.is_ascii_graphic() || b == b' ') {
        let date = String::from_utf8_lossy(&data[0..11]).trim().to_string();
        let time = String::from_utf8_lossy(&data[11..19]).trim().to_string();
        if data.len() >= 26 && data[19..26].iter().all(|&b| b.is_ascii_graphic()) {
            let rev = String::from_utf8_lossy(&data[19..26]).trim().to_string();
            return format!("{} {} ({})", date, time, rev);
        }
        return format!("{} {}", date, time).trim().to_string();
    }

    let ascii_prefix: Vec<u8> = data
        .iter()
        .copied()
        .take_while(|&b| b.is_ascii_graphic() || b == b' ')
        .collect();
    String::from_utf8_lossy(&ascii_prefix).trim().to_string()
}

pub struct MspClient<'a> {
    port: &'a mut dyn SerialPort,
}

const MSP_REBOOT_MODE_BOOTLOADER_ROM: u8 = 1;
const MSP_REBOOT_MODE_BOOTLOADER_FLASH: u8 = 4;

impl<'a> MspClient<'a> {
    pub fn new(port: &'a mut dyn SerialPort) -> Self {
        Self { port }
    }

    /// 构造并发送 MSP v1 请求帧: `$M<` + size + cmd + payload + xor_checksum
    pub fn send_request(&mut self, cmd: u8, payload: &[u8]) -> Result<()> {
        if payload.len() > 255 {
            return Err(FlasherError("MSP v1 载荷长度超出 255 字节".into()));
        }
        let size = payload.len() as u8;
        let mut frame = Vec::with_capacity(6 + payload.len());
        frame.extend_from_slice(b"$M<");
        frame.push(size);
        frame.push(cmd);
        frame.extend_from_slice(payload);

        let mut checksum = size ^ cmd;
        for &b in payload {
            checksum ^= b;
        }
        frame.push(checksum);

        self.port.write_all(&frame)?;
        self.port.flush()?;
        Ok(())
    }

    /// 接收并解析 MSP v1 响应帧 (`$M>` 或错误帧 `$M!`)
    pub fn read_response(&mut self, expected_cmd: u8, timeout: Duration) -> Result<Vec<u8>> {
        let start = Instant::now();
        let mut state = 0u8;
        let mut is_error = false;
        let mut size = 0u8;
        let mut cmd = 0u8;
        let mut payload = Vec::new();
        let mut calc_crc = 0u8;
        let mut byte_buf = [0u8; 1];

        while start.elapsed() < timeout {
            match self.port.read(&mut byte_buf) {
                Ok(1) => {
                    let b = byte_buf[0];
                    match state {
                        0 => {
                            if b == b'$' {
                                state = 1;
                            }
                        }
                        1 => {
                            if b == b'M' {
                                state = 2;
                            } else {
                                state = 0;
                            }
                        }
                        2 => {
                            if b == b'>' {
                                is_error = false;
                                state = 3;
                            } else if b == b'!' {
                                is_error = true;
                                state = 3;
                            } else {
                                state = 0;
                            }
                        }
                        3 => {
                            size = b;
                            calc_crc = b;
                            payload.clear();
                            payload.reserve(size as usize);
                            state = 4;
                        }
                        4 => {
                            cmd = b;
                            calc_crc ^= b;
                            state = if size == 0 { 6 } else { 5 };
                        }
                        5 => {
                            payload.push(b);
                            calc_crc ^= b;
                            if payload.len() == size as usize {
                                state = 6;
                            }
                        }
                        6 => {
                            if b == calc_crc {
                                if is_error {
                                    return Err(FlasherError(format!(
                                        "飞控拒绝了 MSP 命令 {} (错误响应 $M!)",
                                        cmd
                                    )));
                                }
                                if cmd == expected_cmd {
                                    return Ok(payload);
                                }
                            }
                            state = 0;
                        }
                        _ => state = 0,
                    }
                }
                Ok(_) => {}
                Err(ref e) if e.kind() == std::io::ErrorKind::TimedOut => continue,
                Err(e) => return Err(FlasherError::from(e)),
            }
        }

        Err(FlasherError(format!(
            "等待 MSP 命令 {} 响应超时 ({}ms)",
            expected_cmd,
            timeout.as_millis()
        )))
    }

    pub fn request(&mut self, cmd: u8, payload: &[u8]) -> Result<Vec<u8>> {
        let _ = self.port.clear(ClearBuffer::Input);
        self.send_request(cmd, payload)?;
        self.read_response(cmd, Duration::from_millis(800))
    }

    /// 读取完整飞控固件与硬件信息
    pub fn read_fc_info(&mut self, port_name: &str) -> Result<FcInfo> {
        let mut info = FcInfo {
            connected: true,
            port_name: port_name.to_string(),
            motor_count: 4,
            ..Default::default()
        };

        if let Ok(d) = self.request(MSP_API_VERSION, &[]) {
            if d.len() >= 3 {
                info.api_version = format!("{}.{} (proto {})", d[1], d[2], d[0]);
            }
        }
        if let Ok(d) = self.request(MSP_FC_VARIANT, &[]) {
            info.fc_variant = String::from_utf8_lossy(&d).trim().to_string();
        }
        if let Ok(d) = self.request(MSP_FC_VERSION, &[]) {
            if d.len() >= 3 {
                info.fc_version = format!("{}.{}.{}", d[0], d[1], d[2]);
            }
        }
        if let Ok(d) = self.request(MSP_BOARD_INFO, &[]) {
            if d.len() >= 4 {
                info.board_id = String::from_utf8_lossy(&d[0..4]).trim().to_string();
            }
            // Betaflight 4.x 在偏移 8 处提供目标名长度与 ASCII 目标名
            if d.len() >= 10 {
                let target_len = d[8] as usize;
                if d.len() >= 9 + target_len && target_len > 0 {
                    info.target_name = String::from_utf8_lossy(&d[9..9 + target_len])
                        .trim()
                        .to_string();
                }
            }
            if info.target_name.is_empty() {
                info.target_name = info.board_id.clone();
            }
        }
        if let Ok(d) = self.request(MSP_BUILD_INFO, &[]) {
            info.build_info = parse_msp_build_info(&d);
        }
        if let Ok(d) = self.request(MSP_UID, &[]) {
            info.uid = d.iter().map(|b| format!("{:02X}", b)).collect::<Vec<_>>().join("");
        }
        if let Ok(d) = self.request(MSP_MOTOR_CONFIG, &[]) {
            if d.len() >= 7 && d[6] > 0 && d[6] <= 8 {
                info.motor_count = d[6];
            }
        }

        if info.fc_variant.is_empty() && info.fc_version.is_empty() {
            return Err(FlasherError(
                "未能识别到 Betaflight MSP 响应，请检查串口选择或飞控是否处于 CLI/DFU 模式".into(),
            ));
        }

        Ok(info)
    }

    /// 请求飞控重启进入 ROM Bootloader (DFU 模式): MSP_REBOOT payload = [1] (MSP_REBOOT_BOOTLOADER_ROM)
    pub fn reboot_to_bootloader(&mut self) -> Result<()> {
        let _ = self.port.clear(ClearBuffer::Input);
        self.send_request(MSP_REBOOT, &[MSP_REBOOT_MODE_BOOTLOADER_ROM])?;

        match self.read_response(MSP_REBOOT, Duration::from_millis(450)) {
            Ok(_) => {
                // 留出极短时间让飞控完成 USB 响应发送并跳转至 Bootloader
                thread::sleep(Duration::from_millis(80));
                Ok(())
            }
            Err(e) if e.0.contains("$M!") => {
                // 若个别板卡仅支持 Flash Bootloader (mode=4)，尝试一次兼容回退；若仍拒绝则提示解锁/配置问题
                let _ = self.port.clear(ClearBuffer::Input);
                self.send_request(MSP_REBOOT, &[MSP_REBOOT_MODE_BOOTLOADER_FLASH])?;
                match self.read_response(MSP_REBOOT, Duration::from_millis(400)) {
                    Ok(_) => {
                        thread::sleep(Duration::from_millis(80));
                        Ok(())
                    }
                    Err(e2) => Err(FlasherError(format!(
                        "飞控拒绝进入 Bootloader（请确认未解锁/未处于武装状态）: {} / {}",
                        e.0, e2.0
                    ))),
                }
            }
            Err(_) => {
                // 若 MSP 超时（可能停留在 4-Way 透传或 CLI 模式），先尝试退出 4-Way 再重发 MSP_REBOOT [1]，否则尝试 CLI `bl`
                let exit_frame = [FOURWAY_LOCAL_ESC, CMD_INTERFACE_EXIT, 0x00, 0x00, 0x01, 0x00, 0x4D, 0x45];
                let _ = self.port.write_all(&exit_frame);
                let _ = self.port.flush();
                thread::sleep(Duration::from_millis(180));
                let _ = self.port.clear(ClearBuffer::Input);

                if self.send_request(MSP_REBOOT, &[MSP_REBOOT_MODE_BOOTLOADER_ROM]).is_ok() {
                    match self.read_response(MSP_REBOOT, Duration::from_millis(400)) {
                        Ok(_) => {
                            thread::sleep(Duration::from_millis(80));
                            return Ok(());
                        }
                        Err(e) if e.0.contains("$M!") => {
                            return Err(FlasherError(format!(
                                "飞控拒绝进入 Bootloader（请确认未解锁/未处于武装状态）: {}",
                                e.0
                            )));
                        }
                        Err(_) => {}
                    }
                }

                // 尝试 CLI `bl rom` / `bl` 命令（若飞控正处于 CLI 模式）
                let _ = self.port.write_all(b"#\r\n");
                let _ = self.port.flush();
                thread::sleep(Duration::from_millis(150));
                let _ = self.port.write_all(b"bl rom\r\n");
                let _ = self.port.flush();
                thread::sleep(Duration::from_millis(120));
                Ok(())
            }
        }
    }

    /// 进入 4-Way Interface 电调透传模式，返回飞控报告的电调数量
    pub fn enter_4way_passthrough(&mut self) -> Result<u8> {
        let resp = self.request(MSP_SET_PASSTHROUGH, &[])?;
        if resp.is_empty() {
            return Err(FlasherError("进入 4-Way 透传失败：飞控返回空响应".into()));
        }
        let esc_count = resp[0];
        if esc_count == 0 {
            return Err(FlasherError(
                "飞控报告 0 颗电调：请检查电机协议 (DShot) 配置及飞控电源".into(),
            ));
        }
        Ok(esc_count)
    }
}

// ============================================================================
// 5. Betaflight CLI 批处理引擎 (`diff all` 自动写入与校验)
// ============================================================================

pub fn apply_betaflight_diff_all(
    port: &mut dyn SerialPort,
    diff: &LoadedDiffAll,
    cancel: &Arc<AtomicBool>,
    log: &dyn Fn(LogLevel, String),
    progress: &dyn Fn(f32),
) -> Result<()> {
    let prev_timeout = port.timeout();
    let _ = port.set_timeout(Duration::from_millis(8));
    let res = apply_betaflight_diff_all_inner(port, diff, cancel, log, progress);
    let _ = port.set_timeout(prev_timeout);
    res
}

fn apply_betaflight_diff_all_inner(
    port: &mut dyn SerialPort,
    diff: &LoadedDiffAll,
    cancel: &Arc<AtomicBool>,
    log: &dyn Fn(LogLevel, String),
    progress: &dyn Fn(f32),
) -> Result<()> {
    let _ = port.clear(ClearBuffer::All);

    // 发送 '#' 进入 Betaflight CLI 模式（收到提示符 "# " 即继续，避免固定长延时）
    log(LogLevel::Info, "正在发送 '#' 进入 Betaflight CLI 模式...".into());
    port.write_all(b"#\r\n")?;
    port.flush()?;

    let banner = read_cli_until_prompt(port, Duration::from_millis(750), Duration::from_millis(120));
    if !banner.contains('#') && !banner.to_lowercase().contains("cli") {
        // 再尝试一次 '#'
        port.write_all(b"#\r\n")?;
        port.flush()?;
        let _ = read_cli_until_prompt(port, Duration::from_millis(600), Duration::from_millis(120));
    }

    let total = diff.commands.len().max(1);
    let mut error_count = 0usize;

    for (idx, cmd) in diff.commands.iter().enumerate() {
        if cancel.load(Ordering::Relaxed) {
            return Err(FlasherError("用户已取消 CLI 参数写入".into()));
        }

        let line = format!("{}\r\n", cmd);
        port.write_all(line.as_bytes())?;
        port.flush()?;

        // 等待飞控输出完成并以 CLI 提示符 "# " 结束（正常命令通常 1~5ms 即返回）
        let max_wait = if cmd.starts_with("defaults")
            || cmd.starts_with("batch")
            || cmd.starts_with("reset")
            || cmd.starts_with("resource")
        {
            Duration::from_millis(1200)
        } else {
            Duration::from_millis(250)
        };
        let echo = read_cli_until_prompt(port, max_wait, Duration::from_millis(18));

        if echo.contains("###ERROR") || echo.contains("Invalid") {
            error_count += 1;
            log(
                LogLevel::Warn,
                format!("CLI 命令警告 [{}]: {}", cmd, echo.trim().replace('\n', " | ")),
            );
        } else if idx % 25 == 0 || idx + 1 == total {
            log(
                LogLevel::Cli,
                format!("CLI ({}/{}): {}", idx + 1, total, cmd),
            );
        }

        progress((idx + 1) as f32 / total as f32);
    }

    // 下发 save 保存并触发飞控重启
    log(
        LogLevel::Info,
        format!(
            "全部 {} 条 CLI 参数已下发（警告 {} 条），正在发送 'save' 保存并重启飞控...",
            diff.commands.len(),
            error_count
        ),
    );
    port.write_all(b"save\r\n")?;
    port.flush()?;
    let _ = read_cli_until_prompt(port, Duration::from_millis(450), Duration::from_millis(80));
    Ok(())
}

fn cli_ends_with_prompt(buf: &[u8]) -> bool {
    buf.ends_with(b"\r\n# ")
        || buf.ends_with(b"\n# ")
        || buf.ends_with(b"\r# ")
        || buf == b"# "
}

fn read_cli_until_prompt(
    port: &mut dyn SerialPort,
    max_wait: Duration,
    idle_after_data: Duration,
) -> String {
    let start = Instant::now();
    let mut last_data = Instant::now();
    let mut got_any = false;
    let mut buf = [0u8; 512];
    let mut out = Vec::new();

    while start.elapsed() < max_wait {
        match port.read(&mut buf) {
            Ok(n) if n > 0 => {
                out.extend_from_slice(&buf[..n]);
                got_any = true;
                last_data = Instant::now();
                if cli_ends_with_prompt(&out) {
                    break;
                }
            }
            Ok(_) => {
                if got_any && last_data.elapsed() >= idle_after_data {
                    break;
                }
            }
            Err(ref e) if e.kind() == std::io::ErrorKind::TimedOut => {
                if got_any && last_data.elapsed() >= idle_after_data {
                    break;
                }
            }
            Err(_) => break,
        }
    }
    String::from_utf8_lossy(&out).to_string()
}

// ============================================================================
// 6. Betaflight 固件刷写器: (A) STM32/AT32 USB DFU (DfuSe)  (B) STM32 AN3155 串口
// ============================================================================

const DFU_VID_STM32: u16 = 0x0483;
const DFU_VID_AT32: u16 = 0x2E3C;
const DFU_PID_GENERIC: u16 = 0xDF11;

const DFU_DETACH: u8 = 0x00;
const DFU_DNLOAD: u8 = 0x01;
const DFU_UPLOAD: u8 = 0x02;
const DFU_GETSTATUS: u8 = 0x03;
const DFU_CLRSTATUS: u8 = 0x04;
const DFU_ABORT: u8 = 0x06;

/// 扫描当前系统是否存在 STM32 / AT32 USB DFU 设备
pub fn detect_dfu_device_info() -> Option<String> {
    let devices = rusb::devices().ok()?;
    for dev in devices.iter() {
        if let Ok(desc) = dev.device_descriptor() {
            let vid = desc.vendor_id();
            let pid = desc.product_id();
            if (vid == DFU_VID_STM32 || vid == DFU_VID_AT32) && pid == DFU_PID_GENERIC {
                let vendor = if vid == DFU_VID_STM32 { "STM32" } else { "AT32" };
                return Some(format!("{} DFU Bootloader ({:04X}:{:04X})", vendor, vid, pid));
            }
        }
    }
    None
}

/// DfuSe 扇区定义（解析自 USB DFU 接口字符串，例如 `@Internal Flash  /0x08000000/04*016Kg,01*064Kg,07*128Kg`）
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DfuSectorRun {
    pub start_address: u32,
    pub num_pages: u32,
    pub page_size: u32,
    pub writable: bool,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DfuMemoryRegion {
    pub name: String,
    pub start_address: u32,
    pub total_size: u32,
    pub alt_setting: u8,
    pub sectors: Vec<DfuSectorRun>,
}

/// 解析 DfuSe 内存布局字符串描述符
pub fn parse_dfuse_memory_descriptor(desc: &str, alt_setting: u8) -> Option<DfuMemoryRegion> {
    let cleaned: String = desc
        .chars()
        .filter(|c| c.is_ascii() && (*c as u8) >= 0x20 && (*c as u8) <= 0x7E)
        .collect();
    let parts: Vec<&str> = cleaned.split('/').collect();
    if parts.len() < 3 || !parts[0].trim().starts_with('@') {
        return None;
    }
    let name = parts[0].trim().trim_start_matches('@').trim().to_string();
    let addr_str = parts[1].trim();
    let start_address = if let Some(hex) = addr_str.strip_prefix("0x").or_else(|| addr_str.strip_prefix("0X")) {
        u32::from_str_radix(hex, 16).ok()?
    } else {
        addr_str.parse::<u32>().ok()?
    };

    let mut cur_addr = start_address;
    let mut total_size = 0u32;
    let mut sectors = Vec::new();

    for raw_run in parts[2].split(',') {
        let run = raw_run.trim();
        if run.is_empty() {
            continue;
        }
        let star_pos = run.find('*')?;
        let num_pages = run[..star_pos].trim().parse::<u32>().ok()?;
        let size_part = run[star_pos + 1..].trim();
        if size_part.len() < 2 {
            return None;
        }

        // 末尾属性字母 ('a'..'g'，bit2 表示可写)
        let attr_ch = size_part.chars().last()?;
        let attr_val = (attr_ch as i32) - ('`' as i32);
        let writable = (1..=7).contains(&attr_val) && (attr_val & 4) != 0;

        let without_attr = size_part[..size_part.len() - 1].trim();
        let (num_str, mult) = if let Some(s) = without_attr.strip_suffix('K').or_else(|| without_attr.strip_suffix('k')) {
            (s.trim(), 1024u32)
        } else if let Some(s) = without_attr.strip_suffix('M').or_else(|| without_attr.strip_suffix('m')) {
            // 与 Betaflight Configurator 一致，DfuSe 描述符中部分厂商误写 M 实际为 K
            (s.trim(), 1024u32)
        } else {
            (without_attr, 1u32)
        };
        let base_size = num_str.parse::<u32>().ok()?;
        let page_size = base_size.checked_mul(mult)?;
        if page_size == 0 || num_pages == 0 {
            return None;
        }

        sectors.push(DfuSectorRun {
            start_address: cur_addr,
            num_pages,
            page_size,
            writable,
        });
        let run_bytes = num_pages.checked_mul(page_size)?;
        cur_addr = cur_addr.checked_add(run_bytes)?;
        total_size = total_size.checked_add(run_bytes)?;
    }

    if sectors.is_empty() {
        return None;
    }

    Some(DfuMemoryRegion {
        name,
        start_address,
        total_size,
        alt_setting,
        sectors,
    })
}

/// STM32 / AT32 DfuSe 1.1a USB 刷写实现
pub fn flash_betaflight_usb_dfu(
    fw: &LoadedFirmware,
    cancel: &Arc<AtomicBool>,
    log: &dyn Fn(LogLevel, String),
    progress: &dyn Fn(f32),
) -> Result<()> {
    let devices = rusb::devices()?;
    let target_dev = devices
        .iter()
        .find(|d| {
            d.device_descriptor()
                .map(|desc| {
                    (desc.vendor_id() == DFU_VID_STM32 || desc.vendor_id() == DFU_VID_AT32)
                        && desc.product_id() == DFU_PID_GENERIC
                })
                .unwrap_or(false)
        })
        .ok_or_else(|| FlasherError("未找到 STM32/AT32 USB DFU 设备 (0483:DF11 / 2E3C:DF11)".into()))?;

    let handle = target_dev.open().map_err(|e| {
        #[cfg(target_os = "windows")]
        {
            FlasherError(format!(
                "无法打开 USB DFU 设备 ({})。在 Windows 上请使用 ImpulseRC Driver Fixer 或 Zadig 为 \"STM32 BOOTLOADER\" 安装 WinUSB 驱动。",
                e
            ))
        }
        #[cfg(not(target_os = "windows"))]
        {
            FlasherError::from(e)
        }
    })?;
    handle.claim_interface(0).map_err(|e| {
        #[cfg(target_os = "windows")]
        {
            FlasherError(format!(
                "无法占用 USB DFU 接口 ({})。请检查是否被其他地面站占用，或确认已安装 WinUSB 驱动。",
                e
            ))
        }
        #[cfg(not(target_os = "windows"))]
        {
            FlasherError::from(e)
        }
    })?;
    let _ = handle.set_alternate_setting(0, 0);

    // 解析 DFU 功能描述符的 wTransferSize 以及各 alternate setting 的 Flash 扇区布局
    let mut transfer_size: usize = 2048;
    let mut internal_flash: Option<DfuMemoryRegion> = None;
    if let Ok(cfg_desc) = target_dev.active_config_descriptor() {
        for iface in cfg_desc.interfaces() {
            if iface.number() != 0 {
                continue;
            }
            for desc in iface.descriptors() {
                let extra = desc.extra();
                let mut pos = 0usize;
                while pos + 2 <= extra.len() {
                    let b_len = extra[pos] as usize;
                    if b_len == 0 || pos + b_len > extra.len() {
                        break;
                    }
                    // DFU Functional Descriptor: bDescriptorType = 0x21, wTransferSize at offset 5..7
                    if extra[pos + 1] == 0x21 && b_len >= 7 {
                        let reported = u16::from_le_bytes([extra[pos + 5], extra[pos + 6]]) as usize;
                        if (64..=4096).contains(&reported) {
                            transfer_size = reported;
                        }
                    }
                    pos += b_len;
                }

                if let Some(str_idx) = desc.description_string_index() {
                    if let Ok(str_val) = handle.read_string_descriptor_ascii(str_idx) {
                        for sub in str_val.split('@').skip(1) {
                            let region_str = format!("@{}", sub);
                            if let Some(region) = parse_dfuse_memory_descriptor(&region_str, desc.setting_number()) {
                                let lower = region.name.to_ascii_lowercase();
                                if lower.contains("internal") && lower.contains("flash") {
                                    internal_flash = Some(region);
                                    break;
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    let ctrl_timeout = Duration::from_secs(15);
    let erase_timeout = Duration::from_secs(40);
    let req_out = rusb::request_type(
        rusb::Direction::Out,
        rusb::RequestType::Class,
        rusb::Recipient::Interface,
    );
    let req_in = rusb::request_type(
        rusb::Direction::In,
        rusb::RequestType::Class,
        rusb::Recipient::Interface,
    );

    let get_status = |h: &rusb::DeviceHandle<rusb::GlobalContext>, to: Duration| -> Result<(u8, u32, u8)> {
        let mut buf = [0u8; 6];
        h.read_control(req_in, DFU_GETSTATUS, 0, 0, &mut buf, to)?;
        let status = buf[0];
        let poll_ms = (buf[1] as u32) | ((buf[2] as u32) << 8) | ((buf[3] as u32) << 16);
        let state = buf[4];
        Ok((status, poll_ms, state))
    };

    let sleep_respecting_cancel = |ms: u32| -> Result<()> {
        let total = Duration::from_millis(ms as u64);
        let start = Instant::now();
        while start.elapsed() < total {
            if cancel.load(Ordering::Relaxed) {
                return Err(FlasherError("用户已取消 DFU 固件刷写".into()));
            }
            let rem = total - start.elapsed();
            thread::sleep(rem.min(Duration::from_millis(80)));
        }
        Ok(())
    };

    let clear_to_idle = |h: &rusb::DeviceHandle<rusb::GlobalContext>| -> Result<()> {
        for _ in 0..16 {
            let (status, poll_ms, state) = get_status(h, ctrl_timeout)?;
            if state == 2 && status == 0 {
                // dfuIDLE
                return Ok(());
            }
            if state == 10 {
                // dfuERROR
                h.write_control(req_out, DFU_CLRSTATUS, 0, 0, &[], ctrl_timeout)?;
            } else if state == 5 || state == 9 {
                // dfuDNLOAD_IDLE (5) / dfuUPLOAD_IDLE (9)
                h.write_control(req_out, DFU_ABORT, 0, 0, &[], ctrl_timeout)?;
            } else if state == 4 {
                // dfuDNBUSY：部分 H7 Bootloader 擦除后卡滞于 dfuDNBUSY，先 CLRSTATUS 解除
                h.write_control(req_out, DFU_CLRSTATUS, 0, 0, &[], ctrl_timeout)?;
            }
            sleep_respecting_cancel(poll_ms.clamp(10, 5000))?;
        }
        Ok(())
    };

    let wait_dnload_idle = |h: &rusb::DeviceHandle<rusb::GlobalContext>, is_erase: bool| -> Result<()> {
        let status_to = if is_erase { erase_timeout } else { ctrl_timeout };
        let start = Instant::now();
        for attempt in 0..200 {
            let (status, poll_ms, state) = get_status(h, status_to)?;
            if status != 0 {
                return Err(FlasherError(format!(
                    "DFU 传输状态错误: status={}, state={}",
                    status, state
                )));
            }
            if state == 5 || state == 2 {
                // dfuDNLOAD-IDLE (5) 或 dfuIDLE (2)
                return Ok(());
            }
            // DfuSe 规范：首次 GETSTATUS 返回 dfuDNBUSY (4) 并附带设备所需的完整 bwPollTimeout
            // 必须足额等待 poll_ms（不可截断到 500ms），否则擦除大扇区期间继续发控制包会超时
            let wait_ms = poll_ms.clamp(5, 35_000);
            sleep_respecting_cancel(wait_ms)?;

            // 若在擦除后已等待足额 bwPollTimeout（>= 2.5s 或多轮 >= 500ms）仍卡在 dfuDNBUSY（STM32H743 Rev.V 已知问题），尝试清状态恢复
            if is_erase && state == 4 && attempt >= 1 && (poll_ms >= 500 || start.elapsed() >= Duration::from_millis(2500)) {
                let _ = clear_to_idle(h);
                return Ok(());
            }
        }
        Err(FlasherError("等待 DFU 操作完成超时".into()))
    };

    clear_to_idle(&handle)?;

    // 1. 擦除 Flash：优先根据 DfuSe 描述符逐扇区/页擦除（避免 STM32F405 等大 Flash 芯片全局 Mass Erase 超时）
    if let Some(ref region) = internal_flash {
        if region.alt_setting != 0 {
            let _ = handle.set_alternate_setting(0, region.alt_setting);
            clear_to_idle(&handle)?;
        }

        let mut all_pages: Vec<(u32, u32)> = Vec::new();
        for sec in &region.sectors {
            for p in 0..sec.num_pages {
                let addr = sec.start_address + p * sec.page_size;
                all_pages.push((addr, sec.page_size));
            }
        }

        // 若总页数 <= 128（STM32 F3/F4/F7/H7/G4），逐扇区全擦；超大页数器件（如 AT32 1000+ 页）仅擦固件覆盖页与前 128KB 配置区
        let pages_to_erase: Vec<(u32, u32)> = if all_pages.len() <= 128 {
            all_pages
        } else {
            let config_end = region.start_address.saturating_add(0x20000);
            all_pages
                .into_iter()
                .filter(|&(p_start, p_size)| {
                    let p_end = p_start + p_size - 1;
                    p_start < config_end
                        || fw.segments.iter().any(|seg| {
                            let s_start = seg.start_addr;
                            let s_end = seg.start_addr + (seg.data.len() as u32).saturating_sub(1);
                            !seg.data.is_empty() && p_start <= s_end && p_end >= s_start
                        })
                })
                .collect()
        };

        log(
            LogLevel::Info,
            format!(
                "DFU: 已识别 {} ({} KB, wTransferSize={})，正在按扇区/页擦除 ({} 步)...",
                region.name,
                region.total_size / 1024,
                transfer_size,
                pages_to_erase.len()
            ),
        );

        let total_erase = pages_to_erase.len().max(1);
        for (idx, &(page_addr, _page_size)) in pages_to_erase.iter().enumerate() {
            if cancel.load(Ordering::Relaxed) {
                let _ = handle.write_control(req_out, DFU_ABORT, 0, 0, &[], ctrl_timeout);
                return Err(FlasherError("用户已取消 DFU 固件擦除".into()));
            }
            let cmd = [
                0x41,
                (page_addr & 0xFF) as u8,
                ((page_addr >> 8) & 0xFF) as u8,
                ((page_addr >> 16) & 0xFF) as u8,
                ((page_addr >> 24) & 0xFF) as u8,
            ];
            handle.write_control(req_out, DFU_DNLOAD, 0, 0, &cmd, erase_timeout)?;
            wait_dnload_idle(&handle, true)?;
            progress(0.02 + 0.16 * ((idx + 1) as f32 / total_erase as f32));
        }
        log(LogLevel::Success, "DFU: Flash 扇区擦除完成，开始写入 Betaflight 固件...".into());
    } else {
        log(LogLevel::Info, "DFU: 正在执行飞控全片 Flash 擦除 (Mass Erase)...".into());
        progress(0.05);
        handle.write_control(req_out, DFU_DNLOAD, 0, 0, &[0x41], erase_timeout)?;
        wait_dnload_idle(&handle, true)?;
        log(LogLevel::Success, "DFU: Flash 擦除完成，开始写入 Betaflight 固件...".into());
    }

    // 2. 按 wTransferSize 分块写入所有 HEX 段
    let total_bytes = fw.total_bytes.max(1);
    let mut written_bytes = 0usize;

    for seg in &fw.segments {
        let mut offset = 0usize;
        while offset < seg.data.len() {
            if cancel.load(Ordering::Relaxed) {
                let _ = handle.write_control(req_out, DFU_ABORT, 0, 0, &[], ctrl_timeout);
                return Err(FlasherError("用户已取消 DFU 固件刷写".into()));
            }

            let addr = seg.start_addr + offset as u32;
            let chunk_len = (seg.data.len() - offset).min(transfer_size);
            let chunk = &seg.data[offset..offset + chunk_len];

            // Set Address Pointer (0x21 + 4字节小端地址)
            let addr_cmd = [
                0x21,
                (addr & 0xFF) as u8,
                ((addr >> 8) & 0xFF) as u8,
                ((addr >> 16) & 0xFF) as u8,
                ((addr >> 24) & 0xFF) as u8,
            ];
            handle.write_control(req_out, DFU_DNLOAD, 0, 0, &addr_cmd, ctrl_timeout)?;
            wait_dnload_idle(&handle, false)?;

            // 发送数据块 (wValue = 2 表示偏移 0，因为上面刚设置了精确地址指针)
            handle.write_control(req_out, DFU_DNLOAD, 2, 0, chunk, ctrl_timeout)?;
            wait_dnload_idle(&handle, false)?;

            offset += chunk_len;
            written_bytes += chunk_len;
            progress(0.18 + 0.72 * (written_bytes as f32 / total_bytes as f32));
        }
    }

    // 3. 回读校验第一块起始向量表，确认写入有效
    log(LogLevel::Info, "DFU: 正在回读验证启动扇区数据...".into());
    clear_to_idle(&handle)?;
    if let Some(first_seg) = fw.segments.first() {
        let addr = first_seg.start_addr;
        let addr_cmd = [
            0x21,
            (addr & 0xFF) as u8,
            ((addr >> 8) & 0xFF) as u8,
            ((addr >> 16) & 0xFF) as u8,
            ((addr >> 24) & 0xFF) as u8,
        ];
        handle.write_control(req_out, DFU_DNLOAD, 0, 0, &addr_cmd, ctrl_timeout)?;
        wait_dnload_idle(&handle, false)?;
        clear_to_idle(&handle)?;

        let verify_len = first_seg.data.len().min(transfer_size).min(256);
        let mut read_buf = vec![0u8; verify_len];
        let _ = handle.read_control(req_in, DFU_UPLOAD, 2, 0, &mut read_buf, ctrl_timeout)?;
        if read_buf[..verify_len] != first_seg.data[..verify_len] {
            return Err(FlasherError("DFU 固件回读校验失败：写入数据不一致！".into()));
        }
    }
    progress(0.95);

    // 4. 退出 DFU 并跳转到应用程序入口 (0x08000000 或固件起始地址)
    log(LogLevel::Info, "DFU: 写入校验通过，正在退出 DFU 并重启飞控...".into());
    clear_to_idle(&handle)?;
    let start_addr = fw.min_addr;
    let addr_cmd = [
        0x21,
        (start_addr & 0xFF) as u8,
        ((start_addr >> 8) & 0xFF) as u8,
        ((start_addr >> 16) & 0xFF) as u8,
        ((start_addr >> 24) & 0xFF) as u8,
    ];
    let _ = handle.write_control(req_out, DFU_DNLOAD, 0, 0, &addr_cmd, ctrl_timeout);
    let _ = wait_dnload_idle(&handle, false);
    // 0 字节 DNLOAD + GETSTATUS 触发 Manifest/Leave
    let _ = handle.write_control(req_out, DFU_DNLOAD, 0, 0, &[], ctrl_timeout);
    let _ = get_status(&handle, ctrl_timeout);
    let _ = handle.write_control(req_out, DFU_DETACH, 0, 0, &[], Duration::from_millis(200));

    progress(1.0);
    Ok(())
}

/// STM32 USART 串口 Bootloader (AN3155) 刷写实现（适用于 USB-UART 桥接飞控）
pub fn flash_betaflight_serial_an3155(
    port_name: &str,
    baud_rate: u32,
    fw: &LoadedFirmware,
    cancel: &Arc<AtomicBool>,
    log: &dyn Fn(LogLevel, String),
    progress: &dyn Fn(f32),
) -> Result<()> {
    // STM32 USART Bootloader 强制使用 8E1 (偶校验)
    let mut port = serialport::new(port_name, baud_rate)
        .data_bits(DataBits::Eight)
        .parity(Parity::Even)
        .stop_bits(StopBits::One)
        .timeout(Duration::from_millis(1200))
        .open()?;

    const ACK: u8 = 0x79;
    const NACK: u8 = 0x1F;

    let wait_ack = |p: &mut dyn SerialPort, ctx: &str| -> Result<()> {
        let mut b = [0u8; 1];
        p.read_exact(&mut b)
            .map_err(|_| FlasherError(format!("AN3155 等待 ACK 超时 ({})", ctx)))?;
        if b[0] == ACK {
            Ok(())
        } else if b[0] == NACK {
            Err(FlasherError(format!("AN3155 收到 NACK 拒绝 ({})", ctx)))
        } else {
            Err(FlasherError(format!(
                "AN3155 收到意外字节 0x{:02X} ({})",
                b[0], ctx
            )))
        }
    };

    // 1. 发送 0x7F 同步波特率
    log(LogLevel::Info, format!("AN3155: 正在通过串口 {} (8E1) 同步 STM32 Bootloader...", port_name));
    let _ = port.clear(ClearBuffer::All);
    let mut synced = false;
    for _ in 0..5 {
        port.write_all(&[0x7F])?;
        port.flush()?;
        if wait_ack(port.as_mut(), "Sync 0x7F").is_ok() {
            synced = true;
            break;
        }
        thread::sleep(Duration::from_millis(150));
    }
    if !synced {
        return Err(FlasherError(
            "AN3155 串口同步失败：请确认飞控已进入 Bootloader 且通过 UART 连接".into(),
        ));
    }
    log(LogLevel::Success, "AN3155: 同步成功！".into());
    progress(0.08);

    // 2. Extended Erase (0x44, 0xBB) 全片擦除 (0xFF, 0xFF, checksum 0x00)
    log(LogLevel::Info, "AN3155: 正在执行全片擦除...".into());
    port.write_all(&[0x44, 0xBB])?;
    if wait_ack(port.as_mut(), "ExtErase Cmd").is_ok() {
        port.set_timeout(Duration::from_secs(15))?;
        port.write_all(&[0xFF, 0xFF, 0x00])?;
        wait_ack(port.as_mut(), "ExtErase Mass")?;
        port.set_timeout(Duration::from_millis(1500))?;
    } else {
        // 回退到旧版 Erase (0x43, 0xBC)
        port.write_all(&[0x43, 0xBC])?;
        wait_ack(port.as_mut(), "Erase Cmd")?;
        port.write_all(&[0xFF, 0x00])?;
        wait_ack(port.as_mut(), "Erase Mass")?;
    }
    log(LogLevel::Success, "AN3155: 擦除完成，开始分块写入...".into());

    // 3. 按最大 256 字节块写入 (Write Memory 0x31, 0xCE)
    let total_bytes = fw.total_bytes.max(1);
    let mut written = 0usize;

    for seg in &fw.segments {
        let mut offset = 0usize;
        while offset < seg.data.len() {
            if cancel.load(Ordering::Relaxed) {
                return Err(FlasherError("用户已取消串口 Bootloader 刷写".into()));
            }
            let addr = seg.start_addr + offset as u32;
            let chunk_len = (seg.data.len() - offset).min(256);
            let mut chunk = seg.data[offset..offset + chunk_len].to_vec();
            // AN3155 要求写入字节数为 4 字节对齐
            while chunk.len() % 4 != 0 {
                chunk.push(0xFF);
            }

            port.write_all(&[0x31, 0xCE])?;
            wait_ack(port.as_mut(), "WriteMem Cmd")?;

            let addr_bytes = addr.to_be_bytes();
            let addr_crc = addr_bytes[0] ^ addr_bytes[1] ^ addr_bytes[2] ^ addr_bytes[3];
            port.write_all(&[addr_bytes[0], addr_bytes[1], addr_bytes[2], addr_bytes[3], addr_crc])?;
            wait_ack(port.as_mut(), "WriteMem Addr")?;

            let n_minus_1 = (chunk.len() - 1) as u8;
            let mut data_crc = n_minus_1;
            for &b in &chunk {
                data_crc ^= b;
            }
            let mut packet = Vec::with_capacity(chunk.len() + 2);
            packet.push(n_minus_1);
            packet.extend_from_slice(&chunk);
            packet.push(data_crc);
            port.write_all(&packet)?;
            wait_ack(port.as_mut(), "WriteMem Data")?;

            offset += chunk_len;
            written += chunk_len;
            progress(0.12 + 0.83 * (written as f32 / total_bytes as f32));
        }
    }

    // 4. Go 命令 (0x21, 0xDE) 跳转到主程序
    log(LogLevel::Info, "AN3155: 写入完成，正在跳转到固件入口运行...".into());
    port.write_all(&[0x21, 0xDE])?;
    if wait_ack(port.as_mut(), "Go Cmd").is_ok() {
        let addr_bytes = fw.min_addr.to_be_bytes();
        let addr_crc = addr_bytes[0] ^ addr_bytes[1] ^ addr_bytes[2] ^ addr_bytes[3];
        let _ = port.write_all(&[addr_bytes[0], addr_bytes[1], addr_bytes[2], addr_bytes[3], addr_crc]);
    }
    progress(1.0);
    Ok(())
}

// ============================================================================
// 7. 4-Way Interface (4WIF) 协议与 Bluejay 电调刷写/参数管理器
// ============================================================================

const FOURWAY_LOCAL_ESC: u8 = 0x2F;
const FOURWAY_REMOTE_ESC: u8 = 0x2E;

const CMD_INTERFACE_TEST_ALIVE: u8 = 0x30;
const CMD_INTERFACE_EXIT: u8 = 0x34;
const CMD_DEVICE_RESET: u8 = 0x35;
const CMD_DEVICE_INIT_FLASH: u8 = 0x37;
const CMD_DEVICE_PAGE_ERASE: u8 = 0x39;
const CMD_DEVICE_READ: u8 = 0x3A;
const CMD_DEVICE_WRITE: u8 = 0x3B;

const FOURWAY_MODE_SILABS_C2: u8 = 0;
const FOURWAY_MODE_SILABS_BLB: u8 = 1;
const FOURWAY_MODE_ATMEL_BLB: u8 = 2;
const FOURWAY_MODE_ATMEL_SK: u8 = 3;
const FOURWAY_MODE_ARM_BLB: u8 = 4;

const ACK_OK: u8 = 0x00;
const ACK_I_UNKNOWN_ERROR: u8 = 0x01;
const ACK_I_INVALID_CMD: u8 = 0x02;
const ACK_I_INVALID_CRC: u8 = 0x03;
const ACK_I_VERIFY_ERROR: u8 = 0x04;
const ACK_D_INVALID_COMMAND: u8 = 0x05;
const ACK_D_COMMAND_FAILED: u8 = 0x06;
const ACK_D_UNKNOWN_ERROR: u8 = 0x07;
const ACK_I_INVALID_CHANNEL: u8 = 0x08;
const ACK_I_INVALID_PARAM: u8 = 0x09;
const ACK_D_GENERAL_ERROR: u8 = 0x0F;

fn describe_fourway_ack(ack: u8) -> &'static str {
    match ack {
        ACK_OK => "OK",
        ACK_I_UNKNOWN_ERROR => "未知接口错误",
        ACK_I_INVALID_CMD => "无效指令 (ACK_I_INVALID_CMD)",
        ACK_I_INVALID_CRC => "数据包 CRC 错误 (ACK_I_INVALID_CRC)",
        ACK_I_VERIFY_ERROR => "校验失败 (ACK_I_VERIFY_ERROR)",
        ACK_D_INVALID_COMMAND => "电调不支持该指令",
        ACK_D_COMMAND_FAILED => "电调执行指令失败",
        ACK_D_UNKNOWN_ERROR => "电调未知错误",
        ACK_I_INVALID_CHANNEL => "无效电机通道 (ACK_I_INVALID_CHANNEL)",
        ACK_I_INVALID_PARAM => "无效参数 (ACK_I_INVALID_PARAM)",
        ACK_D_GENERAL_ERROR => "设备未响应/未进入Bootloader (ACK_D_GENERAL_ERROR)",
        _ => "未知错误码",
    }
}

/// 根据 4-Way InitFlash 返回的 MCU 签名与接口模式推导 Flash/EEPROM 参数
#[derive(Debug, Clone, Copy)]
pub struct EscMcuSpec {
    pub name: &'static str,
    pub eeprom_offset: u16,
    pub eeprom_read_len: usize,
    pub page_size: usize,
    pub erase_page_multiplier: u8,
    pub bootloader_addr: u16,
    pub is_silabs: bool,
    pub is_arm: bool,
}

impl EscMcuSpec {
    pub fn from_init(sig: u16, mode: u8) -> Self {
        match mode {
            FOURWAY_MODE_SILABS_BLB | FOURWAY_MODE_SILABS_C2 => match sig {
                0xE8B5 => Self {
                    name: "EFM8BB51x",
                    eeprom_offset: 0x3000,
                    eeprom_read_len: 256,
                    page_size: 2048,
                    erase_page_multiplier: 4,
                    bootloader_addr: 0xF000,
                    is_silabs: true,
                    is_arm: false,
                },
                0xE8B1 => Self {
                    name: "EFM8BB10x",
                    eeprom_offset: 0x1A00,
                    eeprom_read_len: 256,
                    page_size: 512,
                    erase_page_multiplier: 1,
                    bootloader_addr: 0x1C00,
                    is_silabs: true,
                    is_arm: false,
                },
                _ => Self {
                    name: if sig == 0xE8B2 { "EFM8BB21x" } else { "SiLabs EFM8" },
                    eeprom_offset: 0x1A00,
                    eeprom_read_len: 256,
                    page_size: 512,
                    erase_page_multiplier: 1,
                    bootloader_addr: 0x1C00,
                    is_silabs: true,
                    is_arm: false,
                },
            },
            FOURWAY_MODE_ARM_BLB => match sig {
                0x3506 | 0x1F32 => Self {
                    name: if sig == 0x1F32 { "AT32F421" } else { "ARM64K" },
                    eeprom_offset: 0xF800,
                    eeprom_read_len: 176,
                    page_size: 1024,
                    erase_page_multiplier: 1,
                    bootloader_addr: 0x1000,
                    is_silabs: false,
                    is_arm: true,
                },
                _ => Self {
                    name: if sig == 0x1F06 { "STM32F051" } else { "ARM ESC" },
                    eeprom_offset: 0x7C00,
                    eeprom_read_len: 176,
                    page_size: 1024,
                    erase_page_multiplier: 1,
                    bootloader_addr: 0x1000,
                    is_silabs: false,
                    is_arm: true,
                },
            },
            FOURWAY_MODE_ATMEL_BLB | FOURWAY_MODE_ATMEL_SK => Self {
                name: "Atmel AVR",
                eeprom_offset: 0x0000,
                eeprom_read_len: 128,
                page_size: 128,
                erase_page_multiplier: 1,
                bootloader_addr: 0x1C00,
                is_silabs: false,
                is_arm: false,
            },
            _ => Self {
                name: "Unknown MCU",
                eeprom_offset: 0x1A00,
                eeprom_read_len: 256,
                page_size: 512,
                erase_page_multiplier: 1,
                bootloader_addr: 0x1C00,
                is_silabs: false,
                is_arm: false,
            },
        }
    }
}

/// CRC-16/XMODEM (poly 0x1021, init 0x0000)，4-Way Interface 标准校验算法
fn crc16_xmodem(data: &[u8]) -> u16 {
    let mut crc: u16 = 0x0000;
    for &byte in data {
        crc ^= (byte as u16) << 8;
        for _ in 0..8 {
            if (crc & 0x8000) != 0 {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
        }
    }
    crc
}

pub struct FourWayInterface<'a> {
    port: &'a mut dyn SerialPort,
}

impl<'a> FourWayInterface<'a> {
    pub fn new(port: &'a mut dyn SerialPort) -> Self {
        Self { port }
    }

    /// 发送 4-Way 指令并接收带 CRC16 校验的回复
    pub fn exchange(&mut self, cmd: u8, addr: u16, params: &[u8]) -> Result<Vec<u8>> {
        if params.len() > 256 {
            return Err(FlasherError("4-Way 数据包参数长度不能超过 256 字节".into()));
        }
        let param_len_byte: u8 = if params.len() == 256 {
            0
        } else {
            params.len() as u8
        };

        let mut frame = Vec::with_capacity(7 + params.len());
        frame.push(FOURWAY_LOCAL_ESC);
        frame.push(cmd);
        frame.push((addr >> 8) as u8);
        frame.push((addr & 0xFF) as u8);
        frame.push(param_len_byte);
        if params.is_empty() {
            // 4-Way 协议约定：空参数包固定带 1 个 0x00 字节 (param_len = 1)
            frame[4] = 1;
            frame.push(0x00);
        } else {
            frame.extend_from_slice(params);
        }

        let crc = crc16_xmodem(&frame);
        frame.push((crc >> 8) as u8);
        frame.push((crc & 0xFF) as u8);

        let _ = self.port.clear(ClearBuffer::Input);
        self.port.write_all(&frame)?;
        self.port.flush()?;

        // 接收响应头: [0x2E, cmd, addr_hi, addr_lo, param_len]
        let mut header = [0u8; 5];
        self.read_exact_timeout(&mut header, Duration::from_millis(1200))?;
        if header[0] != FOURWAY_REMOTE_ESC {
            return Err(FlasherError(format!(
                "4-Way 响应帧头非法: 0x{:02X} (期望 0x2E)",
                header[0]
            )));
        }
        if header[1] != cmd {
            return Err(FlasherError(format!(
                "4-Way 响应命令不匹配: 0x{:02X} (期望 0x{:02X})",
                header[1], cmd
            )));
        }

        let resp_param_len = if header[4] == 0 { 256usize } else { header[4] as usize };
        let mut body = vec![0u8; resp_param_len + 3]; // params + ack + crc_hi + crc_lo
        self.read_exact_timeout(&mut body, Duration::from_millis(1500))?;

        let mut full = Vec::with_capacity(5 + resp_param_len + 1);
        full.extend_from_slice(&header);
        full.extend_from_slice(&body[..resp_param_len + 1]);

        let expected_crc = crc16_xmodem(&full);
        let recv_crc = ((body[resp_param_len + 1] as u16) << 8) | (body[resp_param_len + 2] as u16);
        if expected_crc != recv_crc {
            return Err(FlasherError(format!(
                "4-Way CRC16 校验失败: 计算 0x{:04X}, 接收 0x{:04X}",
                expected_crc, recv_crc
            )));
        }

        let ack = body[resp_param_len];
        if ack != ACK_OK {
            return Err(FlasherError(format!(
                "4-Way 命令 0x{:02X} 返回错误 ACK=0x{:02X} ({})",
                cmd,
                ack,
                describe_fourway_ack(ack)
            )));
        }

        Ok(body[..resp_param_len].to_vec())
    }

    fn read_exact_timeout(&mut self, buf: &mut [u8], timeout: Duration) -> Result<()> {
        let start = Instant::now();
        let mut offset = 0usize;
        while offset < buf.len() {
            if start.elapsed() > timeout {
                return Err(FlasherError(format!(
                    "4-Way 读取超时 (已收 {}/{} 字节)",
                    offset,
                    buf.len()
                )));
            }
            match self.port.read(&mut buf[offset..]) {
                Ok(n) if n > 0 => offset += n,
                Ok(_) => {}
                Err(ref e) if e.kind() == std::io::ErrorKind::TimedOut => continue,
                Err(e) => return Err(FlasherError::from(e)),
            }
        }
        Ok(())
    }

    pub fn test_alive(&mut self) -> Result<()> {
        let _ = self.exchange(CMD_INTERFACE_TEST_ALIVE, 0, &[])?;
        Ok(())
    }

    /// 初始化与第 `esc_idx` (0-based) 颗电调的通信（带重试），返回 (signature, input_pin, interface_mode)
    pub fn init_esc_with_retry(
        &mut self,
        esc_idx: u8,
        attempts: usize,
        retry_delay: Duration,
    ) -> Result<(u16, u8, u8)> {
        let max_attempts = attempts.max(1);
        let mut last_err = FlasherError(format!("ESC {} 初始化失败", esc_idx + 1));
        for attempt in 0..max_attempts {
            if attempt > 0 {
                thread::sleep(retry_delay);
            }
            match self.exchange(CMD_DEVICE_INIT_FLASH, 0, &[esc_idx]) {
                Ok(resp) => {
                    if resp.len() < 4 {
                        last_err = FlasherError(format!("ESC {} 初始化响应过短", esc_idx + 1));
                        continue;
                    }
                    let sig = ((resp[1] as u16) << 8) | (resp[0] as u16);
                    let input_pin = resp[2];
                    let mode = resp[3];
                    return Ok((sig, input_pin, mode));
                }
                Err(e) => {
                    last_err = e;
                }
            }
        }
        Err(last_err)
    }

    /// 初始化与第 `esc_idx` (0-based) 颗电调的通信，返回 (signature, interface_mode)
    pub fn init_esc(&mut self, esc_idx: u8) -> Result<(u16, u8)> {
        let (sig, _input_pin, mode) =
            self.init_esc_with_retry(esc_idx, 5, Duration::from_millis(250))?;
        Ok((sig, mode))
    }

    /// 读取电调 Flash/EEPROM 数据（支持大于 256 字节自动分包并自动重试）
    pub fn read_flash(&mut self, start_addr: u16, total_len: usize) -> Result<Vec<u8>> {
        let mut out = Vec::with_capacity(total_len);
        let mut offset = 0usize;
        while offset < total_len {
            let chunk = (total_len - offset).min(128);
            let len_byte = if chunk == 256 { 0 } else { chunk as u8 };
            let mut last_err = None;
            let mut chunk_data = None;
            for attempt in 0..3 {
                if attempt > 0 {
                    thread::sleep(Duration::from_millis(80));
                }
                match self.exchange(CMD_DEVICE_READ, start_addr + offset as u16, &[len_byte]) {
                    Ok(data) => {
                        chunk_data = Some(data);
                        break;
                    }
                    Err(e) => last_err = Some(e),
                }
            }
            match chunk_data {
                Some(data) => out.extend_from_slice(&data),
                None => return Err(last_err.unwrap()),
            }
            offset += chunk;
        }
        Ok(out)
    }

    /// 擦除 SiLabs Flash 页（page_idx 始终按 512 字节单元寻址，严格校验不得触碰 Bootloader 区）
    pub fn page_erase_protected(&mut self, page_idx: u8, bootloader_addr: u16) -> Result<()> {
        let target_addr = (page_idx as u32) * 512;
        if target_addr >= bootloader_addr as u32 {
            return Err(FlasherError(format!(
                "安全拦截：禁止擦除电调 Bootloader 页 {} (地址 0x{:04X} >= 0x{:04X})！",
                page_idx, target_addr, bootloader_addr
            )));
        }
        let _ = self.exchange(CMD_DEVICE_PAGE_ERASE, (page_idx as u16) << 8, &[page_idx])?;
        Ok(())
    }

    /// 擦除 512 字节 Flash 页 (EFM8BB21/BB10 页索引: page_idx = addr / 512)
    pub fn page_erase(&mut self, page_idx: u8) -> Result<()> {
        self.page_erase_protected(page_idx, 0x1C00)
    }

    /// 写入电调 Flash 数据（自动按 128 字节分包，严禁触碰 Bootloader 区）
    pub fn write_flash_protected(
        &mut self,
        start_addr: u16,
        data: &[u8],
        bootloader_addr: u16,
    ) -> Result<()> {
        if (start_addr as usize) + data.len() > bootloader_addr as usize {
            return Err(FlasherError(format!(
                "安全拦截：写入地址 0x{:04X}+{} 超出安全区 (0x{:04X} 为 Bootloader 保护界限)！",
                start_addr,
                data.len(),
                bootloader_addr
            )));
        }
        let mut offset = 0usize;
        while offset < data.len() {
            let chunk_len = (data.len() - offset).min(128);
            let _ = self.exchange(
                CMD_DEVICE_WRITE,
                start_addr + offset as u16,
                &data[offset..offset + chunk_len],
            )?;
            offset += chunk_len;
        }
        Ok(())
    }

    /// 写入电调 Flash 数据（自动按 128 字节分包，严禁触碰 >= 0x1C00 Bootloader 区）
    pub fn write_flash(&mut self, start_addr: u16, data: &[u8]) -> Result<()> {
        self.write_flash_protected(start_addr, data, 0x1C00)
    }

    pub fn reset_esc(&mut self, esc_idx: u8) -> Result<()> {
        let _ = self.exchange(CMD_DEVICE_RESET, 0, &[esc_idx]);
        Ok(())
    }

    pub fn exit(&mut self) -> Result<()> {
        let _ = self.exchange(CMD_INTERFACE_EXIT, 0, &[]);
        Ok(())
    }
}

/// 编码后的 Bluejay 开机音乐二进制数据（对应 EEPROM 0x1A70..0x1AEF，共 128 字节）
#[derive(Debug, Clone)]
pub struct EncodedMelody {
    pub name: String,
    pub bpm: u32,
    pub note_count: usize,
    pub pair_count: usize,
    pub truncated: bool,
    pub bytes: [u8; 128],
}

/// 内置经典开机音乐预设
pub struct MelodyPreset {
    pub title_zh: &'static str,
    pub title_en: &'static str,
    pub is_chord: bool,
    pub shared: &'static str,
    pub chord: [&'static str; 4],
}

pub const MELODY_PRESETS: &[MelodyPreset] = &[
    MelodyPreset {
        title_zh: "Bluejay 经典",
        title_en: "Bluejay Classic",
        is_chord: false,
        shared: "Bluejay:d=8,o=5,b=180:c,e,g,4c6",
        chord: ["", "", "", ""],
    },
    MelodyPreset {
        title_zh: "超级玛丽",
        title_en: "Super Mario",
        is_chord: false,
        shared: "SuperMario:d=8,o=5,b=200:e6,e6,p,e6,p,c6,4e6,4g6,4p,4g",
        chord: ["", "", "", ""],
    },
    MelodyPreset {
        title_zh: "帝国进行曲",
        title_en: "Star Wars",
        is_chord: false,
        shared: "Imperial:d=4,o=5,b=112:g,g,g,8d#.,16a#,g,8d#.,16a#,2g",
        chord: ["", "", "", ""],
    },
    MelodyPreset {
        title_zh: "诺基亚铃声",
        title_en: "Nokia Tune",
        is_chord: false,
        shared: "Nokia:d=4,o=5,b=225:8e6,8d6,f#,g#,8c#6,8b,d,e,8b,8a,c#,e,2a",
        chord: ["", "", "", ""],
    },
    MelodyPreset {
        title_zh: "壮志凌云",
        title_en: "Top Gun",
        is_chord: false,
        shared: "TopGun:d=8,o=5,b=140:c,g,g,f#,e,f#,g,f#,e,d,2e",
        chord: ["", "", "", ""],
    },
    MelodyPreset {
        title_zh: "四声部和弦",
        title_en: "4-Voice Chord",
        is_chord: true,
        shared: "",
        chord: [
            "Voice1:d=8,o=5,b=160:c,e,g,2c6",
            "Voice2:d=8,o=5,b=160:p,c,e,2g",
            "Voice3:d=8,o=5,b=160:p,p,c,2e",
            "Voice4:d=8,o=4,b=160:p,p,p,2c5",
        ],
    },
];

/// 将标准 RTTTL 旋律字符串编码为 Bluejay 128 字节开机音乐区块 (`0x1A70..0x1AEF` / BB51 `0x3070..0x30EF`)
///
/// RTTTL 格式示例: `SuperMario:d=8,o=5,b=200:e6,e6,p,e6,p,c6,4e6,4g6`
/// - `d=` 默认音符时值 (1/2/4/8/16/32/64)
/// - `o=` 默认八度 (1..8)
/// - `b=` 节拍 BPM (1..65535)
/// - 音符支持 `c, c#, d, d#, e, f, f#, g, g#, a, a#, b/h, p(休止符)` 与多附点 `.`
pub fn encode_rtttl_to_bluejay(rtttl: &str, _gen_interval: u8) -> Result<EncodedMelody> {
    let trimmed = rtttl.trim();
    if trimmed.is_empty() {
        return Err(FlasherError("RTTTL 旋律不能为空".into()));
    }

    let parts: Vec<&str> = trimmed.split(':').collect();
    let (melody_name, def_part, notes_part_owned): (String, String, String) = if parts.len() == 1 {
        ("Custom".into(), String::new(), parts[0].to_string())
    } else if parts.len() == 2 {
        ("Custom".into(), parts[0].to_string(), parts[1].to_string())
    } else {
        let nm = parts[0].trim();
        (
            if nm.is_empty() { "Custom".into() } else { nm.into() },
            parts[1].to_string(),
            parts[2..].join(":"),
        )
    };

    let mut default_dur: u32 = 4;
    let mut default_oct: i32 = 6;
    let mut bpm: u32 = 63;

    for kv in def_part.split(',') {
        let item = kv.trim();
        if item.is_empty() {
            continue;
        }
        let mut split = item.splitn(2, '=');
        let key = split.next().unwrap_or("").trim().to_ascii_lowercase();
        let val = split.next().unwrap_or("").trim();
        match key.as_str() {
            "d" => {
                let d: u32 = val
                    .parse()
                    .map_err(|_| FlasherError(format!("RTTTL 默认时值非法: d={}", val)))?;
                if !matches!(d, 1 | 2 | 4 | 8 | 16 | 32 | 64) {
                    return Err(FlasherError(format!(
                        "RTTTL 默认时值仅支持 1/2/4/8/16/32/64，收到: {}",
                        d
                    )));
                }
                default_dur = d;
            }
            "o" => {
                let o: i32 = val
                    .parse()
                    .map_err(|_| FlasherError(format!("RTTTL 默认八度非法: o={}", val)))?;
                if !(1..=8).contains(&o) {
                    return Err(FlasherError(format!("RTTTL 八度范围需在 1..8 之间，收到: {}", o)));
                }
                default_oct = o;
            }
            "b" => {
                let b: u32 = val
                    .parse()
                    .map_err(|_| FlasherError(format!("RTTTL BPM 非法: b={}", val)))?;
                if !(1..=65535).contains(&b) {
                    return Err(FlasherError(format!("RTTTL BPM 范围需在 1..65535 之间，收到: {}", b)));
                }
                bpm = b;
            }
            other => {
                return Err(FlasherError(format!("RTTTL 未知头部参数: '{}'", other)));
            }
        }
    }

    // Bluejay EEPROM 旋律区块固定 128 字节：
    // [0..2] = bpm (big-endian u16), [2] = default_oct, [3] = default_dur
    // [4..128] = 最多 62 组 (Temp4: 脉冲数或休止毫秒数, Temp3: 音高脉宽或 0 表示休止)
    let mut bytes = [0x00u8; 128];
    bytes[0] = ((bpm >> 8) & 0xFF) as u8;
    bytes[1] = (bpm & 0xFF) as u8;
    bytes[2] = default_oct as u8;
    bytes[3] = default_dur as u8;

    let beat_every_ms = 60_000.0_f64 / bpm as f64;
    let mut note_count = 0usize;
    let mut pair_count = 0usize;
    let mut truncated = false;

    for (idx, raw_tok) in notes_part_owned.split(',').enumerate() {
        let tok = raw_tok.trim();
        if tok.is_empty() {
            continue;
        }
        let chars: Vec<char> = tok.chars().collect();
        let mut pos = 0usize;

        // 1. 可选前置时值数字
        let mut dur_val: u32 = 0;
        while pos < chars.len() && chars[pos].is_ascii_digit() {
            dur_val = dur_val * 10 + (chars[pos] as u32 - '0' as u32);
            pos += 1;
        }
        let dur = if dur_val == 0 { default_dur } else { dur_val };
        if !matches!(dur, 1 | 2 | 4 | 8 | 16 | 32 | 64) {
            return Err(FlasherError(format!(
                "第 {} 个音符 '{}' 时值非法 (需为 1/2/4/8/16/32/64)",
                idx + 1,
                tok
            )));
        }

        // 2. 音名或休止符 p
        if pos >= chars.len() {
            return Err(FlasherError(format!("第 {} 个音符 '{}' 缺少音名", idx + 1, tok)));
        }
        let letter = chars[pos].to_ascii_lowercase();
        pos += 1;

        let is_pause = letter == 'p';
        let mut semitone: i32 = match letter {
            'c' => 0,
            'd' => 2,
            'e' => 4,
            'f' => 5,
            'g' => 7,
            'a' => 9,
            'b' | 'h' => 11,
            'p' => 0,
            _ => {
                return Err(FlasherError(format!(
                    "第 {} 个音符 '{}' 包含未知音名 '{}'",
                    idx + 1,
                    tok,
                    letter
                )));
            }
        };

        // 3. 可选升号 (# 或 _)
        if pos < chars.len() && (chars[pos] == '#' || chars[pos] == '_') {
            if is_pause {
                return Err(FlasherError(format!("第 {} 个休止符 '{}' 不能带升号", idx + 1, tok)));
            }
            semitone += 1;
            pos += 1;
        }

        // 4. 可选八度数字与附点 '.'（兼容 16g#3. / 8d#.6 / 2d.. 等标准与常见变体写法）
        let mut oct = default_oct;
        let mut dot_count = 0usize;
        while pos < chars.len() {
            let ch = chars[pos];
            if ch == '.' {
                dot_count += 1;
            } else if ch.is_ascii_digit() {
                oct = (ch as i32) - ('0' as i32);
                if !(1..=8).contains(&oct) {
                    return Err(FlasherError(format!(
                        "第 {} 个音符 '{}' 八度越界 ({}，需在 1..8)",
                        idx + 1,
                        tok,
                        oct
                    )));
                }
            } else {
                return Err(FlasherError(format!(
                    "第 {} 个音符 '{}' 存在非法字符 '{}'",
                    idx + 1,
                    tok,
                    ch
                )));
            }
            pos += 1;
        }

        let dot_mult = match dot_count {
            0 => 1.0,
            1 => 1.5,
            2 => 1.75,
            3 => 1.875,
            _ => 1.9375,
        };
        let duration_ms = ((beat_every_ms * 4.0) / dur as f64) * dot_mult;

        if pair_count >= 62 {
            truncated = true;
            break;
        }

        if is_pause {
            let mut rem_ms = duration_ms.round().max(1.0) as u32;
            while rem_ms > 0 {
                if pair_count >= 62 {
                    truncated = true;
                    break;
                }
                let chunk = rem_ms.min(255) as u8;
                bytes[4 + pair_count * 2] = chunk;
                bytes[4 + pair_count * 2 + 1] = 0;
                pair_count += 1;
                rem_ms -= chunk as u32;
            }
        } else {
            // 与 bluejay-rtttl-parse 一致的频率与 Temp3 映射公式
            let semitones_from_c4 = (oct - 4) * 12 + semitone;
            let freq = 261.63_f64 * 2.0_f64.powf(semitones_from_c4 as f64 / 12.0);
            let temp3 = (1_000_000.0_f64 / (freq * 24.72) - 399.3_f64 / 24.72)
                .round()
                .clamp(1.0, 255.0) as u8;
            let pulses_needed = ((duration_ms * freq) / 1000.0).round().max(1.0) as u32;
            let mut rem_pulses = pulses_needed;
            while rem_pulses > 0 {
                if pair_count >= 62 {
                    truncated = true;
                    break;
                }
                let chunk = rem_pulses.min(255) as u8;
                bytes[4 + pair_count * 2] = chunk;
                bytes[4 + pair_count * 2 + 1] = temp3;
                pair_count += 1;
                rem_pulses -= chunk as u32;
            }
        }

        note_count += 1;
    }

    if note_count == 0 {
        return Err(FlasherError("RTTTL 中未解析到任何有效音符".into()));
    }

    Ok(EncodedMelody {
        name: melody_name,
        bpm,
        note_count,
        pair_count,
        truncated,
        bytes,
    })
}

/// 校验当前 Bluejay 开机音乐配置是否可合法编码
pub fn validate_melody_config(cfg: &BluejayMelodyConfig, esc_count: usize) -> Result<()> {
    match cfg.mode {
        BluejayMelodyMode::KeepExisting | BluejayMelodyMode::DefaultBeep => Ok(()),
        BluejayMelodyMode::CustomShared => {
            encode_rtttl_to_bluejay(&cfg.shared_rtttl, cfg.gen_interval)?;
            Ok(())
        }
        BluejayMelodyMode::CustomPerEsc => {
            let n = esc_count.clamp(1, 8);
            for i in 0..n {
                let s = cfg.per_esc_rtttl[i].trim();
                if !s.is_empty() {
                    encode_rtttl_to_bluejay(s, cfg.gen_interval)
                        .map_err(|e| FlasherError(format!("ESC {} 旋律语法错误: {}", i + 1, e)))?;
                }
            }
            Ok(())
        }
    }
}

/// 从 EEPROM (`0x1A00..0x1AFF` 或 BB51 `0x3000..0x30FF`) 解码 Bluejay/BLHeli_S 电调信息（含是否已写入自定义开机音乐检测）
pub fn decode_esc_eeprom(index: u8, sig: u16, mode: u8, eeprom: &[u8]) -> EscInfo {
    let read_ascii = |start: usize, end: usize| -> String {
        if eeprom.len() < end {
            return String::new();
        }
        let clean: Vec<u8> = eeprom[start..end]
            .iter()
            .copied()
            .take_while(|&b| b != 0x00 && b != 0xFF)
            .filter(|&b| b.is_ascii_graphic() || b == b' ')
            .collect();
        String::from_utf8_lossy(&clean).trim().to_string()
    };

    let get_or_default = |offset: usize, default_val: u8| -> u8 {
        match eeprom.get(offset).copied() {
            Some(v) if v != 0xFF => v,
            _ => default_val,
        }
    };

    let melody_hdr = *eeprom.get(0x70).unwrap_or(&0xFF);
    let melody_first_dur = *eeprom.get(0x74).unwrap_or(&0x00);
    let has_custom_melody =
        melody_hdr != 0xFF && melody_first_dur != 0x00 && melody_first_dur != 0xFF;

    EscInfo {
        index,
        detected: true,
        signature: sig,
        interface_mode: mode,
        main_rev: *eeprom.first().unwrap_or(&0),
        sub_rev: *eeprom.get(1).unwrap_or(&0),
        layout_rev: *eeprom.get(2).unwrap_or(&0),
        startup_power_min: get_or_default(0x04, 105),
        startup_power_max: get_or_default(0x07, 115),
        motor_direction: get_or_default(0x0B, 1),
        demag: get_or_default(0x1F, 2),
        timing: get_or_default(0x15, 3),
        temp_prot: get_or_default(0x23, 7),
        has_custom_melody,
        layout_name: read_ascii(0x40, 0x50),
        mcu_name: read_ascii(0x50, 0x60),
        firmware_name: read_ascii(0x60, 0x70),
        raw_eeprom: eeprom.to_vec(),
    }
}

/// 根据 MCU 规格解码 SiLabs (Bluejay/BLHeli_S) 或 ARM (AM32/BLHeli_32) 电调信息
pub fn decode_esc_by_spec(
    index: u8,
    sig: u16,
    input_pin: u8,
    mode: u8,
    spec: &EscMcuSpec,
    eeprom: &[u8],
) -> EscInfo {
    if spec.is_silabs {
        return decode_esc_eeprom(index, sig, mode, eeprom);
    }

    if spec.is_arm {
        let is_am32_pin = matches!(input_pin, 0x02 | 0x06 | 0x14);
        let raw_name: Vec<u8> = eeprom
            .get(0x05..0x11)
            .unwrap_or(&[])
            .iter()
            .copied()
            .take_while(|&b| b != 0x00 && b != 0xFF)
            .filter(|&b| b.is_ascii_graphic() || b == b' ')
            .collect();
        let am32_name = String::from_utf8_lossy(&raw_name).trim().to_string();

        if is_am32_pin && !am32_name.is_empty() {
            let melody_hdr = *eeprom.get(0x30).unwrap_or(&0xFF);
            return EscInfo {
                index,
                detected: true,
                signature: sig,
                interface_mode: mode,
                main_rev: *eeprom.get(0x03).unwrap_or(&0),
                sub_rev: *eeprom.get(0x04).unwrap_or(&0),
                layout_rev: *eeprom.get(0x01).unwrap_or(&0),
                startup_power_min: *eeprom.get(0x19).unwrap_or(&100),
                startup_power_max: *eeprom.get(0x19).unwrap_or(&100),
                motor_direction: if *eeprom.get(0x11).unwrap_or(&0) != 0 { 2 } else { 1 },
                demag: 2,
                timing: *eeprom.get(0x17).unwrap_or(&3),
                temp_prot: *eeprom.get(0x2B).unwrap_or(&7),
                has_custom_melody: melody_hdr != 0x00 && melody_hdr != 0xFF,
                layout_name: am32_name.clone(),
                mcu_name: spec.name.to_string(),
                firmware_name: format!("AM32 ({})", am32_name),
                raw_eeprom: eeprom.to_vec(),
            };
        }

        return EscInfo {
            index,
            detected: true,
            signature: sig,
            interface_mode: mode,
            main_rev: 32,
            sub_rev: 0,
            layout_rev: 0,
            startup_power_min: 105,
            startup_power_max: 115,
            motor_direction: 1,
            demag: 2,
            timing: 3,
            temp_prot: 7,
            has_custom_melody: false,
            layout_name: spec.name.to_string(),
            mcu_name: spec.name.to_string(),
            firmware_name: "BLHeli_32 / ARM".to_string(),
            raw_eeprom: eeprom.to_vec(),
        };
    }

    decode_esc_eeprom(index, sig, mode, eeprom)
}

/// 将用户配置的 BluejayParams（含自定义开机音乐）合并进指定电调的 512 字节 EEPROM 页 (`0x1A00..0x1BFF` / BB51 `0x3000..0x31FF`)
pub fn patch_bluejay_eeprom(
    existing_page: &[u8],
    esc_idx: usize,
    params: &BluejayParams,
) -> Result<Vec<u8>> {
    let mut page = if existing_page.len() >= 512 {
        existing_page[..512].to_vec()
    } else {
        let mut v = vec![0xFFu8; 512];
        for (i, &b) in existing_page.iter().enumerate() {
            if i < 512 {
                v[i] = b;
            }
        }
        v
    };

    // 按照 Bluejay / BLHeli_S EEPROM 内存映射更新参数（保留版本、Layout 0x40..0x4F、MCU 0x50..0x5F、Name 0x60..0x6F）
    page[0x04] = params.startup_power_min;
    page[0x06] = params.pwm_dithering.min(5);
    page[0x07] = params.startup_power_max;
    page[0x09] = params.rpm_power_slope.min(13);
    page[0x0B] = params.motor_directions[esc_idx.min(7)] as u8;
    // 保留/写入 BLHeli_S & Bluejay EEPROM 已初始化签名 0x55 0xAA
    page[0x0D] = 0x55;
    page[0x0E] = 0xAA;
    page[0x15] = params.motor_timing as u8;
    page[0x1B] = params.beep_strength.max(1);
    page[0x1C] = params.beacon_strength.max(1);
    page[0x1D] = params.beacon_delay.clamp(1, 5);
    page[0x1F] = params.demag_compensation as u8;
    page[0x23] = params.temp_protection.min(7);
    page[0x24] = if params.low_rpm_power_protect { 1 } else { 0 };
    page[0x27] = if params.brake_on_stop { 1 } else { 0 };

    // 合并自定义开机音乐区 (EEPROM +0x70..+0xEF，共 128 字节)
    match params.melody.mode {
        BluejayMelodyMode::KeepExisting => {}
        BluejayMelodyMode::DefaultBeep => {
            // 清零全部 128 字节开机音乐区，使 Bluejay 跳过自定义旋律恢复静音/默认状态
            for b in &mut page[0x70..0xF0] {
                *b = 0x00;
            }
        }
        BluejayMelodyMode::CustomShared => {
            let enc = encode_rtttl_to_bluejay(&params.melody.shared_rtttl, params.melody.gen_interval)?;
            page[0x70..0xF0].copy_from_slice(&enc.bytes);
        }
        BluejayMelodyMode::CustomPerEsc => {
            let rtttl = params.melody.per_esc_rtttl[esc_idx.min(7)].trim();
            if rtttl.is_empty() {
                for b in &mut page[0x70..0xF0] {
                    *b = 0x00;
                }
            } else {
                let enc = encode_rtttl_to_bluejay(rtttl, params.melody.gen_interval)?;
                page[0x70..0xF0].copy_from_slice(&enc.bytes);
            }
        }
    }

    Ok(page)
}

// ============================================================================
// 8. 后台工作线程指令与事件通信机制
// ============================================================================

#[derive(Debug, Clone)]
pub struct AutoFlashJob {
    pub port_name: String,
    pub baud_rate: u32,
    pub mock_mode: bool,
    pub bf_flash_method: BfFlashMethod,
    pub flash_bf_fw: bool,
    pub apply_bf_diff: bool,
    pub flash_esc_fw: bool,
    pub apply_esc_params: bool,
    pub enforce_esc_layout_check: bool,
    pub bf_fw: Option<LoadedFirmware>,
    pub bf_diff: Option<LoadedDiffAll>,
    pub esc_fw: Option<LoadedFirmware>,
    pub esc_params: BluejayParams,
}

pub enum WorkerEvent {
    Log(LogLevel, String),
    Progress(f32),
    StepUpdate(&'static str, StepState, String),
    FcInfoUpdated(FcInfo),
    EscListUpdated(Vec<EscInfo>),
    PortSwitched(String),
    Finished { ok: bool, summary: String },
}

/// 智能等待飞控重启后 USB 串口重新枚举出现
fn wait_for_serial_reconnect(
    preferred_port: &str,
    timeout: Duration,
    cancel: &Arc<AtomicBool>,
    log: &dyn Fn(LogLevel, String),
) -> Result<String> {
    log(
        LogLevel::Info,
        format!("正在等待飞控重启并重新枚举 USB 串口 (最多 {} 秒)...", timeout.as_secs()),
    );
    thread::sleep(Duration::from_millis(2200));
    let start = Instant::now();
    while start.elapsed() < timeout {
        if cancel.load(Ordering::Relaxed) {
            return Err(FlasherError("用户已取消等待飞控重连".into()));
        }
        if let Ok(ports) = serialport::available_ports() {
            // 优先匹配原串口名
            if ports.iter().any(|p| p.port_name == preferred_port) {
                thread::sleep(Duration::from_millis(600));
                return Ok(preferred_port.to_string());
            }
            // 次优先匹配已知飞控 USB VID (STM32 0x0483 / AT32 0x2E3C / CP210x 0x10C4 / CH340 0x1A86)
            for p in &ports {
                if let SerialPortType::UsbPort(info) = &p.port_type {
                    if matches!(info.vid, 0x0483 | 0x2E3C | 0x10C4 | 0x1A86 | 0x0403) {
                        thread::sleep(Duration::from_millis(600));
                        return Ok(p.port_name.clone());
                    }
                }
            }
        }
        thread::sleep(Duration::from_millis(400));
    }
    Err(FlasherError("等待飞控重启重连超时，请检查 USB 线缆连接".into()))
}

/// 扫描并读取当前飞控 + 全部电调版本信息（后台线程入口）
fn run_read_all_info(
    port_name: String,
    baud_rate: u32,
    mock_mode: bool,
    tx: Sender<WorkerEvent>,
    ctx: egui::Context,
) {
    let emit = |ev: WorkerEvent| {
        let _ = tx.send(ev);
        ctx.request_repaint();
    };

    if mock_mode {
        emit(WorkerEvent::Log(
            LogLevel::Info,
            "[模拟模式] 正在读取虚拟飞控与 4 颗 Bluejay 电调信息...".into(),
        ));
        thread::sleep(Duration::from_millis(450));
        let fc = FcInfo {
            connected: true,
            port_name: "MOCK-USB-VCP".into(),
            api_version: "1.46 (proto 0)".into(),
            fc_variant: "BTFL".into(),
            fc_version: "4.5.1".into(),
            board_id: "S7X2".into(),
            target_name: "SPEEDYBEEF7V3".into(),
            build_info: "Sep 14 2024 12:30:00 (abc1234)".into(),
            uid: "31003A001250485638343120".into(),
            motor_count: 4,
        };
        emit(WorkerEvent::FcInfoUpdated(fc));

        thread::sleep(Duration::from_millis(450));
        let mock_escs: Vec<EscInfo> = (0..4u8)
            .map(|i| EscInfo {
                index: i,
                detected: true,
                signature: 0xE8B2,
                interface_mode: FOURWAY_MODE_SILABS_BLB,
                main_rev: 0,
                sub_rev: 19,
                layout_rev: 33,
                layout_name: "J-H-30".into(),
                mcu_name: "#BLHELI#EFM8B21#".into(),
                firmware_name: "Bluejay 48kHz".into(),
                motor_direction: if i == 1 || i == 2 { 2 } else { 1 },
                startup_power_min: 105,
                startup_power_max: 115,
                demag: 2,
                timing: 4,
                temp_prot: 7,
                has_custom_melody: false,
                raw_eeprom: vec![0; 256],
            })
            .collect();
        emit(WorkerEvent::EscListUpdated(mock_escs));
        emit(WorkerEvent::Log(
            LogLevel::Success,
            "[模拟模式] 已成功读取飞控 (Betaflight 4.5.1) 及 4 颗电调 (Bluejay 0.19 / J-H-30)。".into(),
        ));
        emit(WorkerEvent::Finished {
            ok: true,
            summary: "设备版本信息读取完成（模拟模式）".into(),
        });
        return;
    }

    if port_name.is_empty() {
        emit(WorkerEvent::Finished {
            ok: false,
            summary: "未选择有效的 USB 串口".into(),
        });
        return;
    }

    emit(WorkerEvent::Log(
        LogLevel::Info,
        format!("正在打开串口 {} ({} bps) 读取飞控信息...", port_name, baud_rate),
    ));

    let mut port = match serialport::new(&port_name, baud_rate)
        .timeout(Duration::from_millis(600))
        .open()
    {
        Ok(p) => p,
        Err(e) => {
            emit(WorkerEvent::Log(LogLevel::Error, format!("打开串口失败: {}", e)));
            emit(WorkerEvent::Finished {
                ok: false,
                summary: format!("打开串口失败: {}", e),
            });
            return;
        }
    };

    // 1. 通过 MSP 读取飞控信息（若上次异常中断导致飞控停留在 4-Way 模式，先尝试退出透传再重读）
    let fc_info = {
        let first_attempt = {
            let mut msp = MspClient::new(port.as_mut());
            msp.read_fc_info(&port_name)
        };
        match first_attempt {
            Ok(info) => info,
            Err(first_err) => {
                emit(WorkerEvent::Log(
                    LogLevel::Warn,
                    "MSP 未响应，尝试退出残留的 4-Way 透传状态后重试...".into(),
                ));
                {
                    let mut fwif = FourWayInterface::new(port.as_mut());
                    let _ = fwif.exit();
                }
                thread::sleep(Duration::from_millis(250));
                let _ = port.clear(ClearBuffer::All);
                let mut msp = MspClient::new(port.as_mut());
                match msp.read_fc_info(&port_name) {
                    Ok(info) => info,
                    Err(_) => {
                        emit(WorkerEvent::Log(
                            LogLevel::Error,
                            format!("读取飞控信息失败: {}", first_err),
                        ));
                        emit(WorkerEvent::Finished {
                            ok: false,
                            summary: format!("读取飞控失败: {}", first_err),
                        });
                        return;
                    }
                }
            }
        }
    };

    emit(WorkerEvent::Log(
        LogLevel::Success,
        format!(
            "飞控已识别: {} {} | 目标板: {} | 电机数: {}",
            fc_info.fc_variant, fc_info.fc_version, fc_info.target_name, fc_info.motor_count
        ),
    ));
    emit(WorkerEvent::FcInfoUpdated(fc_info.clone()));

    // 2. 进入 4-Way 透传读取全部电调信息
    emit(WorkerEvent::Log(
        LogLevel::Info,
        "正在进入 MSP 4-Way 透传模式读取电调固件与参数（请确保电调已通电）...".into(),
    ));
    let esc_count = {
        let mut msp = MspClient::new(port.as_mut());
        match msp.enter_4way_passthrough() {
            Ok(n) => n,
            Err(e) => {
                emit(WorkerEvent::Log(LogLevel::Warn, format!("未能进入 4-Way 透传: {}", e)));
                emit(WorkerEvent::Finished {
                    ok: true,
                    summary: format!(
                        "已读取飞控 ({} {})，但电调未响应（请检查电池供电）",
                        fc_info.fc_variant, fc_info.fc_version
                    ),
                });
                return;
            }
        }
    };

    // 必须等待足够时间让电调完成 DShot 信号丢失检测、高电平判定 (~150ms) 及 Bootloader 启动提示音
    thread::sleep(Duration::from_millis(1200));
    let mut fwif = FourWayInterface::new(port.as_mut());

    let mut escs = Vec::new();
    for idx in 0..esc_count {
        match fwif.init_esc_with_retry(idx, 5, Duration::from_millis(250)) {
            Ok((sig, input_pin, mode)) => {
                let spec = EscMcuSpec::from_init(sig, mode);
                match fwif.read_flash(spec.eeprom_offset, spec.eeprom_read_len) {
                    Ok(eeprom) => {
                        let info = decode_esc_by_spec(idx, sig, input_pin, mode, &spec, &eeprom);
                        let melody_tag = if info.has_custom_melody { " | 🎵自定义音乐" } else { "" };
                        emit(WorkerEvent::Log(
                            LogLevel::Success,
                            format!(
                                "ESC {}: {} | MCU: {} (0x{:04X}) | Layout: {} | 名称: {}{}",
                                idx + 1,
                                info.version_string(),
                                spec.name,
                                sig,
                                info.layout_name,
                                info.firmware_name,
                                melody_tag
                            ),
                        ));
                        escs.push(info);
                    }
                    Err(e) => {
                        emit(WorkerEvent::Log(
                            LogLevel::Warn,
                            format!(
                                "ESC {} (MCU: {}, 0x{:04X}) 读取 EEPROM 0x{:04X} 失败: {}",
                                idx + 1,
                                spec.name,
                                sig,
                                spec.eeprom_offset,
                                e
                            ),
                        ));
                        escs.push(EscInfo {
                            index: idx,
                            detected: false,
                            signature: sig,
                            interface_mode: mode,
                            ..Default::default()
                        });
                    }
                }
            }
            Err(e) => {
                emit(WorkerEvent::Log(
                    LogLevel::Warn,
                    format!("ESC {} 未响应: {}", idx + 1, e),
                ));
                escs.push(EscInfo {
                    index: idx,
                    detected: false,
                    ..Default::default()
                });
            }
        }
    }

    let _ = fwif.exit();
    emit(WorkerEvent::EscListUpdated(escs.clone()));
    let ok_count = escs.iter().filter(|e| e.detected).count();
    if ok_count == 0 {
        emit(WorkerEvent::Log(
            LogLevel::Warn,
            "提示：全部电调未响应 (ACK=0x0F)。请确认：1) 动力电池已接入并听到电调开机音；2) 遥控器已关闭（防止接收机信号干扰）；3) 电机协议为 DShot/PWM/OneShot 且信号/地线连接正常。".into(),
        ));
    }
    emit(WorkerEvent::Finished {
        ok: true,
        summary: format!(
            "读取完成：飞控 {} {}，成功识别 {}/{} 颗电调",
            fc_info.fc_variant, fc_info.fc_version, ok_count, esc_count
        ),
    });
}

/// 一键全自动刷新与调参核心流水线（后台线程执行）
fn run_auto_flash_pipeline(
    job: AutoFlashJob,
    cancel: Arc<AtomicBool>,
    tx: Sender<WorkerEvent>,
    ctx: egui::Context,
) {
    let emit = |ev: WorkerEvent| {
        let _ = tx.send(ev);
        ctx.request_repaint();
    };
    let log = |lvl: LogLevel, msg: String| {
        let _ = tx.send(WorkerEvent::Log(lvl, msg));
        ctx.request_repaint();
    };
    let set_progress = |p: f32| {
        let _ = tx.send(WorkerEvent::Progress(p.clamp(0.0, 1.0)));
        ctx.request_repaint();
    };
    let set_step = |id: &'static str, st: StepState, detail: &str| {
        let _ = tx.send(WorkerEvent::StepUpdate(id, st, detail.to_string()));
        ctx.request_repaint();
    };

    // ------------------------------------------------------------------------
    // 分支 A：模拟演示模式（安全无硬件演练完整流水线）
    // ------------------------------------------------------------------------
    if job.mock_mode {
        log(LogLevel::Info, "[模拟模式] 启动一键全自动刷机调参流水线...".into());
        if job.apply_esc_params {
            if let Err(e) = validate_melody_config(&job.esc_params.melody, 4) {
                set_step("esc_params", StepState::Failed, &e.0);
                log(LogLevel::Error, format!("开机音乐 RTTTL 校验失败: {}", e));
                emit(WorkerEvent::Finished {
                    ok: false,
                    summary: format!("开机音乐配置错误: {}", e),
                });
                return;
            }
        }
        let esc_param_desc = match job.esc_params.melody.mode {
            BluejayMelodyMode::KeepExisting => "写入 4 颗 Bluejay 电调参数 (保持原有音乐)",
            BluejayMelodyMode::DefaultBeep => "写入 4 颗 Bluejay 电调参数 + 恢复默认开机音",
            BluejayMelodyMode::CustomShared => "写入 4 颗 Bluejay 电调参数 + 自定义统一开机音乐",
            BluejayMelodyMode::CustomPerEsc => "写入 4 颗 Bluejay 电调参数 + 四声部自定义开机音乐",
        };
        let steps: [(&'static str, bool, &str); 6] = [
            ("connect", true, "连接模拟飞控 (MOCK-USB-VCP)"),
            ("bf_fw", job.flash_bf_fw && job.bf_fw.is_some(), "刷写 Betaflight 固件 (DFU)"),
            ("bf_diff", job.apply_bf_diff && job.bf_diff.is_some(), "写入 CLI diff all 参数"),
            ("esc_fw", job.flash_esc_fw && job.esc_fw.is_some(), "4-Way 刷写 4 颗 Bluejay 固件"),
            ("esc_params", job.apply_esc_params, esc_param_desc),
            ("verify", true, "回读验证最新飞控与电调版本"),
        ];

        for (i, &(id, active, desc)) in steps.iter().enumerate() {
            if cancel.load(Ordering::Relaxed) {
                set_step(id, StepState::Failed, "已取消");
                emit(WorkerEvent::Finished {
                    ok: false,
                    summary: "任务已被用户取消".into(),
                });
                return;
            }
            if !active {
                set_step(id, StepState::Skipped, "未勾选或未载入文件");
                continue;
            }
            set_step(id, StepState::Running, desc);
            log(LogLevel::Info, format!("[模拟] 执行步骤: {}", desc));
            for tick in 0..10 {
                if cancel.load(Ordering::Relaxed) {
                    set_step(id, StepState::Failed, "已取消");
                    emit(WorkerEvent::Finished {
                        ok: false,
                        summary: "任务已被用户取消".into(),
                    });
                    return;
                }
                thread::sleep(Duration::from_millis(120));
                let overall = (i as f32 + (tick as f32 + 1.0) / 10.0) / steps.len() as f32;
                set_progress(overall);
            }
            set_step(id, StepState::Done, "完成");
            log(LogLevel::Success, format!("[模拟] {} — 成功", desc));
        }

        // 更新模拟回读后的最新固件信息
        let new_fc_ver = job
            .bf_fw
            .as_ref()
            .map(|f| f.version_hint.clone())
            .unwrap_or_else(|| "4.5.2".into());
        emit(WorkerEvent::FcInfoUpdated(FcInfo {
            connected: true,
            port_name: "MOCK-USB-VCP".into(),
            api_version: "1.46 (proto 0)".into(),
            fc_variant: "BTFL".into(),
            fc_version: new_fc_ver,
            board_id: "S7X2".into(),
            target_name: "SPEEDYBEEF7V3".into(),
            build_info: Local::now().format("%b %d %Y %H:%M:%S").to_string(),
            uid: "31003A001250485638343120".into(),
            motor_count: 4,
        }));
        let esc_name = job
            .esc_fw
            .as_ref()
            .map(|f| f.version_hint.clone())
            .unwrap_or_else(|| "Bluejay 48kHz".into());
        let escs: Vec<EscInfo> = (0..4u8)
            .map(|i| EscInfo {
                index: i,
                detected: true,
                signature: 0xE8B2,
                interface_mode: FOURWAY_MODE_SILABS_BLB,
                main_rev: 0,
                sub_rev: 21,
                layout_rev: 33,
                layout_name: "J-H-30".into(),
                mcu_name: "#BLHELI#EFM8B21#".into(),
                firmware_name: esc_name.clone(),
                motor_direction: job.esc_params.motor_directions[i as usize] as u8,
                startup_power_min: job.esc_params.startup_power_min,
                startup_power_max: job.esc_params.startup_power_max,
                demag: job.esc_params.demag_compensation as u8,
                timing: job.esc_params.motor_timing as u8,
                temp_prot: job.esc_params.temp_protection,
                has_custom_melody: if job.apply_esc_params {
                    match job.esc_params.melody.mode {
                        BluejayMelodyMode::CustomShared => true,
                        BluejayMelodyMode::CustomPerEsc => {
                            !job.esc_params.melody.per_esc_rtttl[i as usize].trim().is_empty()
                        }
                        BluejayMelodyMode::DefaultBeep => false,
                        BluejayMelodyMode::KeepExisting => false,
                    }
                } else {
                    false
                },
                raw_eeprom: vec![0; 256],
            })
            .collect();
        emit(WorkerEvent::EscListUpdated(escs));
        set_progress(1.0);
        emit(WorkerEvent::Finished {
            ok: true,
            summary: "[模拟模式] 全部刷机与调参步骤执行成功！".into(),
        });
        return;
    }

    // ------------------------------------------------------------------------
    // 分支 B：真实硬件全自动刷机调参流水线
    // ------------------------------------------------------------------------
    let mut active_port = job.port_name.clone();

    // === Step 1: 连接检查 ===
    set_step("connect", StepState::Running, "检测串口/DFU状态");
    set_progress(0.03);
    let already_dfu = detect_dfu_device_info().is_some();
    if active_port.is_empty() && !already_dfu {
        set_step("connect", StepState::Failed, "未检测到串口或 DFU 设备");
        emit(WorkerEvent::Finished {
            ok: false,
            summary: "请先选择有效的 USB 串口或将飞控接入 DFU 模式".into(),
        });
        return;
    }
    if already_dfu {
        log(LogLevel::Info, "检测到飞控已处于 USB DFU Bootloader 模式。".into());
    } else {
        log(LogLevel::Info, format!("使用串口 {} 执行全自动流程。", active_port));
    }
    set_step("connect", StepState::Done, "设备就绪");

    // === Step 2: 刷新 Betaflight 固件 ===
    if job.flash_bf_fw {
        if let Some(ref bf_fw) = job.bf_fw {
            set_step("bf_fw", StepState::Running, "正在进入 Bootloader 并刷写");
            let mut use_dfu = match job.bf_flash_method {
                BfFlashMethod::UsbDfu => true,
                BfFlashMethod::SerialAn3155 => false,
                BfFlashMethod::Auto => true,
            };

            // 若当前不在 DFU 模式且有串口，先通过 MSP 令飞控重启进入 Bootloader
            if !already_dfu && !active_port.is_empty() {
                log(
                    LogLevel::Info,
                    "正在通过 MSP_REBOOT (ROM Bootloader) 命令使飞控进入 Bootloader...".into(),
                );
                let reboot_res = match serialport::new(&active_port, job.baud_rate)
                    .timeout(Duration::from_millis(600))
                    .open()
                {
                    Ok(mut p) => {
                        let res = {
                            let mut msp = MspClient::new(p.as_mut());
                            msp.reboot_to_bootloader()
                        };
                        drop(p);
                        res
                    }
                    Err(e) => Err(FlasherError(format!("打开串口 {} 失败: {}", active_port, e))),
                };

                if let Err(e) = reboot_res {
                    log(LogLevel::Error, format!("请求进入 Bootloader 失败: {}", e));
                    set_step("bf_fw", StepState::Failed, &e.0);
                    emit(WorkerEvent::Finished {
                        ok: false,
                        summary: format!("进入 Bootloader 失败: {}", e),
                    });
                    return;
                }

                // 等待 USB DFU 设备枚举（最多 8 秒）
                if use_dfu {
                    log(LogLevel::Info, "等待 STM32/AT32 USB DFU 设备上线...".into());
                    thread::sleep(Duration::from_millis(250));
                    let wait_start = Instant::now();
                    let mut found_dfu = false;
                    while wait_start.elapsed() < Duration::from_secs(8) {
                        if cancel.load(Ordering::Relaxed) {
                            set_step("bf_fw", StepState::Failed, "已取消");
                            emit(WorkerEvent::Finished {
                                ok: false,
                                summary: "用户已取消等待 DFU 设备".into(),
                            });
                            return;
                        }
                        if let Some(dfu_info) = detect_dfu_device_info() {
                            log(LogLevel::Success, format!("已检测到 DFU 设备: {}", dfu_info));
                            found_dfu = true;
                            break;
                        }
                        thread::sleep(Duration::from_millis(250));
                    }
                    if !found_dfu && job.bf_flash_method == BfFlashMethod::Auto {
                        let port_still_present = serialport::available_ports()
                            .map(|ports| ports.iter().any(|p| p.port_name == active_port))
                            .unwrap_or(false);
                        if port_still_present {
                            log(
                                LogLevel::Warn,
                                format!(
                                    "未检测到 USB DFU 设备且串口 {} 仍在线，尝试 STM32 串口 Bootloader (AN3155)...",
                                    active_port
                                ),
                            );
                            use_dfu = false;
                        } else {
                            let msg = format!(
                                "串口 {} 已断开，但 8 秒内未枚举出 STM32/AT32 DFU 设备 (0483:DF11 / 2E3C:DF11)。请检查 USB 线缆或使用 ImpulseRC Driver Fixer 安装 WinUSB 驱动。",
                                active_port
                            );
                            log(LogLevel::Error, msg.clone());
                            set_step("bf_fw", StepState::Failed, "未检测到 DFU 设备");
                            emit(WorkerEvent::Finished {
                                ok: false,
                                summary: msg,
                            });
                            return;
                        }
                    }
                }
            }

            let flash_res = if use_dfu {
                flash_betaflight_usb_dfu(bf_fw, &cancel, &log, &|p| set_progress(0.05 + p * 0.30))
            } else {
                flash_betaflight_serial_an3155(
                    &active_port,
                    115200,
                    bf_fw,
                    &cancel,
                    &log,
                    &|p| set_progress(0.05 + p * 0.30),
                )
            };

            match flash_res {
                Ok(()) => {
                    log(LogLevel::Success, "Betaflight 飞控固件刷写完成！".into());
                    // 等待飞控重启重新枚举串口，以便执行后续 diff all 和电调刷写
                    if job.apply_bf_diff || job.flash_esc_fw || job.apply_esc_params {
                        match wait_for_serial_reconnect(&active_port, Duration::from_secs(15), &cancel, &log) {
                            Ok(new_port) => {
                                active_port = new_port.clone();
                                emit(WorkerEvent::PortSwitched(new_port.clone()));
                                log(LogLevel::Success, format!("飞控已重启并重新连接至 {}", new_port));
                            }
                            Err(e) => {
                                set_step("bf_fw", StepState::Failed, &e.0);
                                emit(WorkerEvent::Finished {
                                    ok: false,
                                    summary: format!("飞控固件已刷入，但重连超时: {}", e),
                                });
                                return;
                            }
                        }
                    }
                    set_step("bf_fw", StepState::Done, "刷写并重连成功");
                }
                Err(e) => {
                    set_step("bf_fw", StepState::Failed, &e.0);
                    log(LogLevel::Error, format!("Betaflight 固件刷写失败: {}", e));
                    emit(WorkerEvent::Finished {
                        ok: false,
                        summary: format!("Betaflight 固件刷写失败: {}", e),
                    });
                    return;
                }
            }
        } else {
            set_step("bf_fw", StepState::Skipped, "未载入 Betaflight 固件");
        }
    } else {
        set_step("bf_fw", StepState::Skipped, "未勾选");
    }

    // === Step 3: 写入 Betaflight CLI diff all 参数 ===
    if job.apply_bf_diff {
        if let Some(ref diff) = job.bf_diff {
            set_step("bf_diff", StepState::Running, "正在下发 CLI diff all");
            let open_res = serialport::new(&active_port, job.baud_rate)
                .timeout(Duration::from_millis(500))
                .open();
            let mut port = match open_res {
                Ok(p) => p,
                Err(e) => {
                    set_step("bf_diff", StepState::Failed, "串口打开失败");
                    emit(WorkerEvent::Finished {
                        ok: false,
                        summary: format!("无法打开串口 {} 写入 diff all: {}", active_port, e),
                    });
                    return;
                }
            };

            let diff_res = apply_betaflight_diff_all(
                port.as_mut(),
                diff,
                &cancel,
                &log,
                &|p| set_progress(0.35 + p * 0.20),
            );
            drop(port);

            match diff_res {
                Ok(()) => {
                    log(LogLevel::Success, "Betaflight diff all 参数写入并保存成功！".into());
                    match wait_for_serial_reconnect(&active_port, Duration::from_secs(12), &cancel, &log) {
                        Ok(new_port) => {
                            active_port = new_port.clone();
                            emit(WorkerEvent::PortSwitched(new_port));
                            set_step("bf_diff", StepState::Done, "已写入并重启");
                        }
                        Err(e) => {
                            set_step("bf_diff", StepState::Failed, &e.0);
                            emit(WorkerEvent::Finished {
                                ok: false,
                                summary: format!("diff all 已保存，但等待飞控重连失败: {}", e),
                            });
                            return;
                        }
                    }
                }
                Err(e) => {
                    set_step("bf_diff", StepState::Failed, &e.0);
                    log(LogLevel::Error, format!("写入 diff all 失败: {}", e));
                    emit(WorkerEvent::Finished {
                        ok: false,
                        summary: format!("写入 diff all 失败: {}", e),
                    });
                    return;
                }
            }
        } else {
            set_step("bf_diff", StepState::Skipped, "未载入 diff all 文件");
        }
    } else {
        set_step("bf_diff", StepState::Skipped, "未勾选");
    }

    // === Step 4 & Step 5: 4-Way 透传刷新 Bluejay 电调固件与参数 ===
    let need_esc_fw = job.flash_esc_fw && job.esc_fw.is_some();
    let need_esc_params = job.apply_esc_params;

    if need_esc_fw || need_esc_params {
        let mut port = match serialport::new(&active_port, job.baud_rate)
            .timeout(Duration::from_millis(800))
            .open()
        {
            Ok(p) => p,
            Err(e) => {
                if need_esc_fw {
                    set_step("esc_fw", StepState::Failed, "串口打开失败");
                }
                if need_esc_params {
                    set_step("esc_params", StepState::Failed, "串口打开失败");
                }
                emit(WorkerEvent::Finished {
                    ok: false,
                    summary: format!("无法打开串口进入 4-Way 透传: {}", e),
                });
                return;
            }
        };

        log(LogLevel::Info, "正在通过 MSP 进入 4-Way 电调透传模式...".into());
        let esc_count = {
            let mut msp = MspClient::new(port.as_mut());
            match msp.enter_4way_passthrough() {
                Ok(n) => n,
                Err(e) => {
                    if need_esc_fw {
                        set_step("esc_fw", StepState::Failed, &e.0);
                    }
                    if need_esc_params {
                        set_step("esc_params", StepState::Failed, &e.0);
                    }
                    emit(WorkerEvent::Finished {
                        ok: false,
                        summary: format!("进入 4-Way 透传失败: {}", e),
                    });
                    return;
                }
            }
        };

        thread::sleep(Duration::from_millis(1200));
        let mut fwif = FourWayInterface::new(port.as_mut());

        // Step 4: 刷新 Bluejay 固件
        if need_esc_fw {
            let esc_fw = job.esc_fw.as_ref().unwrap();
            set_step("esc_fw", StepState::Running, "正在逐颗擦写 Bluejay 固件");

            for idx in 0..esc_count {
                if cancel.load(Ordering::Relaxed) {
                    let _ = fwif.exit();
                    set_step("esc_fw", StepState::Failed, "已取消");
                    emit(WorkerEvent::Finished {
                        ok: false,
                        summary: "用户已取消电调固件刷写".into(),
                    });
                    return;
                }

                log(
                    LogLevel::Info,
                    format!("ESC {}/{}: 正在初始化并校验型号...", idx + 1, esc_count),
                );
                let (sig, _input_pin, mode) = match fwif.init_esc_with_retry(idx, 5, Duration::from_millis(250)) {
                    Ok(v) => v,
                    Err(e) => {
                        let _ = fwif.exit();
                        set_step("esc_fw", StepState::Failed, &e.0);
                        emit(WorkerEvent::Finished {
                            ok: false,
                            summary: format!("ESC {} 初始化失败: {}", idx + 1, e),
                        });
                        return;
                    }
                };
                let spec = EscMcuSpec::from_init(sig, mode);
                if !spec.is_silabs {
                    let _ = fwif.exit();
                    let err_msg = format!(
                        "安全拦截！ESC {} 为 {} (mode=0x{:02X})，不支持刷写 SiLabs Bluejay 8位固件。",
                        idx + 1,
                        spec.name,
                        mode
                    );
                    log(LogLevel::Error, err_msg.clone());
                    set_step("esc_fw", StepState::Failed, "非 SiLabs 电调拦截");
                    emit(WorkerEvent::Finished {
                        ok: false,
                        summary: err_msg,
                    });
                    return;
                }

                let app_len = spec.eeprom_offset as usize;
                let app_image = esc_fw.flatten_range(0x0000, app_len);

                // 先读取原 EEPROM，用于 Layout 防刷砖校验以及保留原参数
                let old_eeprom = match fwif.read_flash(spec.eeprom_offset, 512) {
                    Ok(v) => v,
                    Err(e) => {
                        let _ = fwif.exit();
                        set_step("esc_fw", StepState::Failed, &e.0);
                        emit(WorkerEvent::Finished {
                            ok: false,
                            summary: format!("ESC {} 读取原 EEPROM 失败: {}", idx + 1, e),
                        });
                        return;
                    }
                };
                let old_info = decode_esc_eeprom(idx, sig, mode, &old_eeprom[..256.min(old_eeprom.len())]);

                if job.enforce_esc_layout_check {
                    if let Some(ref hint) = esc_fw.detected_layout_hint {
                        if !old_info.layout_name.is_empty()
                            && !old_info.layout_name.eq_ignore_ascii_case(hint)
                        {
                            let _ = fwif.exit();
                            let err_msg = format!(
                                "安全拦截！ESC {} 当前 Layout 为 [{}]，但载入的固件为 [{}]。为防止电调烧毁，已中止刷写。",
                                idx + 1,
                                old_info.layout_name,
                                hint
                            );
                            log(LogLevel::Error, err_msg.clone());
                            set_step("esc_fw", StepState::Failed, "Layout 不匹配拦截");
                            emit(WorkerEvent::Finished {
                                ok: false,
                                summary: err_msg,
                            });
                            return;
                        }
                    }
                }

                // 逐页擦除应用区
                let app_pages = app_len / spec.page_size;
                log(
                    LogLevel::Info,
                    format!(
                        "ESC {}/{}: 正在擦除程序区 ({} 页, {}) 并写入 Bluejay 固件...",
                        idx + 1,
                        esc_count,
                        app_pages,
                        spec.name
                    ),
                );
                for page in 0..app_pages {
                    let erase_idx = (page as u8).saturating_mul(spec.erase_page_multiplier);
                    if let Err(e) = fwif.page_erase_protected(erase_idx, spec.bootloader_addr) {
                        let _ = fwif.exit();
                        set_step("esc_fw", StepState::Failed, &e.0);
                        emit(WorkerEvent::Finished {
                            ok: false,
                            summary: format!("ESC {} 擦除页 {} 失败: {}", idx + 1, erase_idx, e),
                        });
                        return;
                    }
                }

                if let Err(e) = fwif.write_flash_protected(0x0000, &app_image, spec.bootloader_addr) {
                    let _ = fwif.exit();
                    set_step("esc_fw", StepState::Failed, &e.0);
                    emit(WorkerEvent::Finished {
                        ok: false,
                        summary: format!("ESC {} 写入固件失败: {}", idx + 1, e),
                    });
                    return;
                }

                // 校验写入结果
                match fwif.read_flash(0x0000, 256) {
                    Ok(verify) if verify == app_image[..256] => {
                        log(
                            LogLevel::Success,
                            format!("ESC {}/{}: Bluejay 固件写入与首段校验通过！", idx + 1, esc_count),
                        );
                    }
                    _ => {
                        let _ = fwif.exit();
                        set_step("esc_fw", StepState::Failed, "回读校验失败");
                        emit(WorkerEvent::Finished {
                            ok: false,
                            summary: format!("ESC {} 固件回读校验不一致！", idx + 1),
                        });
                        return;
                    }
                }

                // 将新固件自带的 EEPROM 元数据（版本号、Layout、固件名）与原有设置合并写回 EEPROM 区
                let new_eeprom_default = esc_fw.flatten_range(spec.eeprom_offset as u32, 512);
                let mut merged_eeprom = old_eeprom.clone();
                if merged_eeprom.len() < 512 {
                    merged_eeprom.resize(512, 0xFF);
                }
                if new_eeprom_default[0] != 0xFF {
                    merged_eeprom[0..3].copy_from_slice(&new_eeprom_default[0..3]);
                }
                if new_eeprom_default[0x40] != 0xFF {
                    merged_eeprom[0x40..0x70].copy_from_slice(&new_eeprom_default[0x40..0x70]);
                }
                let eeprom_erase_page =
                    ((spec.eeprom_offset as usize / spec.page_size) as u8).saturating_mul(spec.erase_page_multiplier);
                if let Err(e) = fwif.page_erase_protected(eeprom_erase_page, spec.bootloader_addr) {
                    let _ = fwif.exit();
                    set_step("esc_fw", StepState::Failed, &e.0);
                    emit(WorkerEvent::Finished {
                        ok: false,
                        summary: format!("ESC {} 擦除 EEPROM 页失败: {}", idx + 1, e),
                    });
                    return;
                }
                if let Err(e) = fwif.write_flash_protected(spec.eeprom_offset, &merged_eeprom, spec.bootloader_addr) {
                    let _ = fwif.exit();
                    set_step("esc_fw", StepState::Failed, &e.0);
                    emit(WorkerEvent::Finished {
                        ok: false,
                        summary: format!("ESC {} 恢复 EEPROM 元数据失败: {}", idx + 1, e),
                    });
                    return;
                }
                let _ = fwif.reset_esc(idx);
                set_progress(0.55 + 0.25 * ((idx as f32 + 1.0) / esc_count as f32));
            }
            if need_esc_params {
                thread::sleep(Duration::from_millis(800));
            }
            set_step("esc_fw", StepState::Done, "全部电调固件刷写成功");
        } else {
            set_step("esc_fw", StepState::Skipped, "未勾选或未载入电调固件");
        }

        // Step 5: 写入 Bluejay 电调参数与开机音乐
        if need_esc_params {
            set_step("esc_params", StepState::Running, "正在写入 Bluejay 电调参数与音乐");
            if let Err(e) = validate_melody_config(&job.esc_params.melody, esc_count as usize) {
                let _ = fwif.exit();
                set_step("esc_params", StepState::Failed, "开机音乐语法错误");
                log(LogLevel::Error, format!("开机音乐校验失败: {}", e));
                emit(WorkerEvent::Finished {
                    ok: false,
                    summary: format!("开机音乐校验失败: {}", e),
                });
                return;
            }
            for idx in 0..esc_count {
                if cancel.load(Ordering::Relaxed) {
                    let _ = fwif.exit();
                    set_step("esc_params", StepState::Failed, "已取消");
                    emit(WorkerEvent::Finished {
                        ok: false,
                        summary: "用户已取消电调参数写入".into(),
                    });
                    return;
                }
                let (sig, _input_pin, mode) = match fwif.init_esc_with_retry(idx, 5, Duration::from_millis(250)) {
                    Ok(v) => v,
                    Err(e) => {
                        let _ = fwif.exit();
                        set_step("esc_params", StepState::Failed, &e.0);
                        emit(WorkerEvent::Finished {
                            ok: false,
                            summary: format!("ESC {} 初始化失败: {}", idx + 1, e),
                        });
                        return;
                    }
                };
                let spec = EscMcuSpec::from_init(sig, mode);
                if !spec.is_silabs {
                    let _ = fwif.exit();
                    let err_msg = format!(
                        "安全拦截！ESC {} 为 {} (mode=0x{:02X})，不支持写入 Bluejay EEPROM 参数。",
                        idx + 1,
                        spec.name,
                        mode
                    );
                    set_step("esc_params", StepState::Failed, "非 SiLabs 电调拦截");
                    emit(WorkerEvent::Finished {
                        ok: false,
                        summary: err_msg,
                    });
                    return;
                }
                let old_page = match fwif.read_flash(spec.eeprom_offset, 512) {
                    Ok(p) => p,
                    Err(e) => {
                        let _ = fwif.exit();
                        set_step("esc_params", StepState::Failed, &e.0);
                        emit(WorkerEvent::Finished {
                            ok: false,
                            summary: format!("ESC {} 读取 EEPROM 失败: {}", idx + 1, e),
                        });
                        return;
                    }
                };
                let patched = match patch_bluejay_eeprom(&old_page, idx as usize, &job.esc_params) {
                    Ok(p) => p,
                    Err(e) => {
                        let _ = fwif.exit();
                        set_step("esc_params", StepState::Failed, &e.0);
                        emit(WorkerEvent::Finished {
                            ok: false,
                            summary: format!("ESC {} 生成 EEPROM 参数失败: {}", idx + 1, e),
                        });
                        return;
                    }
                };

                let eeprom_erase_page =
                    ((spec.eeprom_offset as usize / spec.page_size) as u8).saturating_mul(spec.erase_page_multiplier);
                if let Err(e) = fwif.page_erase_protected(eeprom_erase_page, spec.bootloader_addr) {
                    let _ = fwif.exit();
                    set_step("esc_params", StepState::Failed, &e.0);
                    emit(WorkerEvent::Finished {
                        ok: false,
                        summary: format!("ESC {} 擦除 EEPROM 页失败: {}", idx + 1, e),
                    });
                    return;
                }
                if let Err(e) = fwif.write_flash_protected(spec.eeprom_offset, &patched, spec.bootloader_addr) {
                    let _ = fwif.exit();
                    set_step("esc_params", StepState::Failed, &e.0);
                    emit(WorkerEvent::Finished {
                        ok: false,
                        summary: format!("ESC {} 写入 EEPROM 参数失败: {}", idx + 1, e),
                    });
                    return;
                }
                let _ = fwif.reset_esc(idx);
                let melody_note = match job.esc_params.melody.mode {
                    BluejayMelodyMode::KeepExisting => "音乐: 保持原样",
                    BluejayMelodyMode::DefaultBeep => "音乐: 恢复默认",
                    BluejayMelodyMode::CustomShared => "音乐: 已写入统一旋律",
                    BluejayMelodyMode::CustomPerEsc => "音乐: 已写入独立声部",
                };
                log(
                    LogLevel::Success,
                    format!(
                        "ESC {}/{}: 参数已写入 (转向: {} | {})",
                        idx + 1,
                        esc_count,
                        job.esc_params.motor_directions[idx as usize].label(true),
                        melody_note
                    ),
                );
                set_progress(0.80 + 0.12 * ((idx as f32 + 1.0) / esc_count as f32));
            }
            set_step("esc_params", StepState::Done, "全部电调参数与音乐写入完成");
        } else {
            set_step("esc_params", StepState::Skipped, "未勾选");
        }

        let _ = fwif.exit();
        drop(port);
        thread::sleep(Duration::from_millis(800));
    } else {
        set_step("esc_fw", StepState::Skipped, "未勾选或未载入电调固件");
        set_step("esc_params", StepState::Skipped, "未勾选");
    }

    // === Step 6: 最终回读验证 ===
    set_step("verify", StepState::Running, "回读飞控与电调版本信息");
    if let Ok(mut port) = serialport::new(&active_port, job.baud_rate)
        .timeout(Duration::from_millis(700))
        .open()
    {
        let mut msp = MspClient::new(port.as_mut());
        if let Ok(fc_info) = msp.read_fc_info(&active_port) {
            emit(WorkerEvent::FcInfoUpdated(fc_info));
        }
        if let Ok(esc_count) = msp.enter_4way_passthrough() {
            thread::sleep(Duration::from_millis(1200));
            let mut fwif = FourWayInterface::new(port.as_mut());
            let mut escs = Vec::new();
            for idx in 0..esc_count {
                if let Ok((sig, input_pin, mode)) =
                    fwif.init_esc_with_retry(idx, 5, Duration::from_millis(250))
                {
                    let spec = EscMcuSpec::from_init(sig, mode);
                    if let Ok(ee) = fwif.read_flash(spec.eeprom_offset, spec.eeprom_read_len) {
                        escs.push(decode_esc_by_spec(idx, sig, input_pin, mode, &spec, &ee));
                    }
                }
            }
            let _ = fwif.exit();
            if !escs.is_empty() {
                emit(WorkerEvent::EscListUpdated(escs));
            }
        }
    }
    set_step("verify", StepState::Done, "信息已刷新");
    set_progress(1.0);
    emit(WorkerEvent::Finished {
        ok: true,
        summary: "一键全部刷新与调参流程圆满完成！".into(),
    });
}

// ============================================================================
// 9. 跨平台中文字体自动检测与加载 (Windows / macOS / Linux)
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
// 10. GUI 主应用结构与渲染实现 (eframe::App)
// ============================================================================

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ActiveTab {
    OneClick,
    Betaflight,
    Bluejay,
    Console,
}

struct SerialPortEntry {
    name: String,
    label: String,
}

pub struct FpvFlasherApp {
    // UI 偏好
    zh: bool,
    dark_mode: bool,
    active_tab: ActiveTab,

    // 连接与设备状态
    available_ports: Vec<SerialPortEntry>,
    selected_port: String,
    baud_rate: u32,
    dfu_status: Option<String>,
    mock_mode: bool,
    fc_info: FcInfo,
    esc_list: Vec<EscInfo>,

    // 载入的文件与配置
    bf_fw: Option<LoadedFirmware>,
    bf_diff: Option<LoadedDiffAll>,
    esc_fw: Option<LoadedFirmware>,
    esc_params: BluejayParams,
    esc_params_path: Option<PathBuf>,
    esc_params_file_name: Option<String>,
    bf_flash_method: BfFlashMethod,

    // 一键刷机勾选开关
    enable_bf_fw: bool,
    enable_bf_diff: bool,
    enable_esc_fw: bool,
    enable_esc_params: bool,
    enforce_esc_layout_check: bool,

    // 后台任务状态机
    is_busy: bool,
    progress: f32,
    status_banner: String,
    status_ok: Option<bool>,
    pipeline_steps: Vec<PipelineStep>,
    cancel_flag: Arc<AtomicBool>,
    event_rx: Option<Receiver<WorkerEvent>>,
    confirm_flash_modal: bool,

    // 日志控制台
    logs: Vec<LogEntry>,
    auto_scroll_logs: bool,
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

    fn default_pipeline_steps() -> Vec<PipelineStep> {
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

    fn apply_theme(ctx: &egui::Context, dark: bool) {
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
        ctx.set_visuals(visuals);
    }

    fn t<'a>(&self, zh_str: &'a str, en_str: &'a str) -> &'a str {
        if self.zh {
            zh_str
        } else {
            en_str
        }
    }

    fn push_log(&mut self, level: LogLevel, message: String) {
        self.logs.push(LogEntry {
            timestamp: Local::now().format("%H:%M:%S").to_string(),
            level,
            message,
        });
        if self.logs.len() > 1500 {
            self.logs.drain(0..300);
        }
    }

    fn refresh_ports(&mut self) {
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

    fn start_read_info(&mut self, ctx: &egui::Context) {
        if self.is_busy {
            return;
        }
        let (tx, rx) = mpsc::channel();
        self.event_rx = Some(rx);
        self.is_busy = true;
        self.progress = 0.0;
        self.status_ok = None;
        self.status_banner = self.t("正在读取飞控与电调版本信息...", "Reading FC & ESC info...").into();

        let port = self.selected_port.clone();
        let baud = self.baud_rate;
        let mock = self.mock_mode;
        let ctx_clone = ctx.clone();

        thread::spawn(move || {
            run_read_all_info(port, baud, mock, tx, ctx_clone);
        });
    }

    fn start_pipeline(&mut self, ctx: &egui::Context, job: AutoFlashJob) {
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
            .t("正在执行全自动刷新与调参，请勿断开 USB 或电池！", "Flashing in progress — DO NOT unplug!")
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
    fn pick_bf_firmware(&mut self) {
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

    fn pick_bf_diff(&mut self) {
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

    fn pick_esc_firmware(&mut self) {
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

    fn save_esc_params_json(&mut self) {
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

    fn load_esc_params_json(&mut self) {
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

    fn esc_melody_summary(&self) -> String {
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
                format!(
                    "{} ({}/{})",
                    self.t("🎵多声部旋律", "🎵Per-ESC"),
                    active,
                    n
                )
            }
        }
    }

    fn build_current_job(&self) -> AutoFlashJob {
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

    fn card_frame(&self) -> egui::Frame {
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

    // ========================================================================
    // UI 渲染子视图
    // ========================================================================

    fn render_top_bar(&mut self, ctx: &egui::Context) {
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

    fn render_sidebar(&mut self, ctx: &egui::Context) {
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

    fn render_bottom_status_bar(&mut self, ctx: &egui::Context) {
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
    fn render_hardware_info_cards(&mut self, ui: &mut egui::Ui) {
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

    /// 标签页 1：一键全自动刷机调参主面板
    fn render_one_click_tab(&mut self, ui: &mut egui::Ui, ctx: &egui::Context) {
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
                        if ui.add_enabled(!self.is_busy, egui::Button::new(self.t("载入 .hex", "Load .hex"))).clicked() {
                            self.pick_bf_firmware();
                        }
                    });
                });
                if let Some(ref fw) = self.bf_fw {
                    ui.label(
                        egui::RichText::new(format!("   ✓ {} ({:.1} KB)", fw.file_name, fw.total_bytes as f32 / 1024.0))
                            .small()
                            .color(egui::Color32::from_rgb(52, 211, 153)),
                    );
                } else {
                    ui.label(egui::RichText::new(self.t("   尚未载入 Betaflight 固件", "   No Betaflight .hex loaded")).small().weak());
                }
                ui.add_space(6.0);

                // 2. Betaflight diff all
                ui.horizontal(|ui| {
                    let bf_diff_label =
                        self.t("写入 Betaflight 参数 (diff all)", "Apply Betaflight diff all");
                    ui.checkbox(&mut self.enable_bf_diff, bf_diff_label);
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui.add_enabled(!self.is_busy, egui::Button::new(self.t("载入 diff", "Load diff"))).clicked() {
                            self.pick_bf_diff();
                        }
                    });
                });
                if let Some(ref diff) = self.bf_diff {
                    ui.label(
                        egui::RichText::new(format!("   ✓ {} ({} 条 CLI 指令)", diff.file_name, diff.commands.len()))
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

    /// 标签页 2：Betaflight 飞控独立管理与 `diff all` 编辑器
    fn render_betaflight_tab(&mut self, ui: &mut egui::Ui, ctx: &egui::Context) {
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
                if ui.add_enabled(!self.is_busy, egui::Button::new(self.t("📂 载入 Betaflight 固件 (.hex)", "📂 Load Betaflight .hex"))).clicked() {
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
                        .add_enabled(can_apply, egui::Button::new(self.t("📤 仅写入 diff all", "📤 Apply diff all Only")))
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

    /// 标签页 3：Bluejay 电调固件与参数精细调校面板
    fn render_bluejay_tab(&mut self, ui: &mut egui::Ui, ctx: &egui::Context) {
        // 顶部固件文件卡片
        self.card_frame().show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label(
                    egui::RichText::new(self.t("⚙ Bluejay 电调固件 (.hex)", "⚙ Bluejay ESC Firmware"))
                        .strong()
                        .size(15.0),
                );
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let can_flash = !self.is_busy && self.esc_fw.is_some();
                    if ui
                        .add_enabled(can_flash, egui::Button::new(self.t("⚡ 仅刷新电调固件", "⚡ Flash ESC FW Only")))
                        .clicked()
                    {
                        let mut job = self.build_current_job();
                        job.flash_bf_fw = false;
                        job.apply_bf_diff = false;
                        job.flash_esc_fw = true;
                        job.apply_esc_params = false;
                        self.start_pipeline(ctx, job);
                    }
                    if ui
                        .add_enabled(!self.is_busy, egui::Button::new(self.t("📂 载入 Bluejay .hex", "📂 Load Bluejay .hex")))
                        .clicked()
                    {
                        self.pick_esc_firmware();
                    }
                });
            });
            ui.separator();

            if let Some(ref fw) = self.esc_fw {
                ui.label(
                    egui::RichText::new(format!(
                        "已载入: {} | {} 字节 | Layout 提示: {} | Bootloader 保护界限: 0x1C00",
                        fw.file_name,
                        fw.total_bytes,
                        fw.detected_layout_hint.as_deref().unwrap_or("未识别")
                    ))
                    .color(egui::Color32::from_rgb(52, 211, 153)),
                );
            } else {
                ui.label(egui::RichText::new(self.t("尚未载入 Bluejay 电调固件", "No Bluejay firmware loaded")).weak());
            }
        });

        ui.add_space(12.0);

        // 下方 Bluejay 参数配置卡片
        self.card_frame().show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label(
                    egui::RichText::new(self.t("📝 Bluejay 电调参数配置 (EEPROM 0x1A00)", "📝 Bluejay ESC Parameters"))
                        .strong()
                        .size(15.0),
                );
                if let Some(ref fname) = self.esc_params_file_name {
                    ui.label(
                        egui::RichText::new(format!("📄 {}", fname))
                            .small()
                            .color(egui::Color32::from_rgb(52, 211, 153)),
                    );
                }
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui
                        .add_enabled(
                            !self.is_busy,
                            egui::Button::new(self.t("📤 仅写入参数与音乐", "📤 Write Params & Melody")),
                        )
                        .clicked()
                    {
                        let mut job = self.build_current_job();
                        job.flash_bf_fw = false;
                        job.apply_bf_diff = false;
                        job.flash_esc_fw = false;
                        job.apply_esc_params = true;
                        self.start_pipeline(ctx, job);
                    }
                    if ui.button(self.t("💾 导出配置 (.json)", "💾 Export JSON")).clicked() {
                        self.save_esc_params_json();
                    }
                    if ui
                        .add_enabled(
                            !self.is_busy,
                            egui::Button::new(self.t("📂 载入配置 (.json)", "📂 Load JSON")),
                        )
                        .clicked()
                    {
                        self.load_esc_params_json();
                    }
                });
            });
            ui.separator();

            // 1. 独立电机转向设置 (ESC 1~4)
            ui.label(egui::RichText::new(self.t("各电调独立电机转向 (Motor Direction):", "Per-ESC Motor Direction:")).strong());
            ui.add_space(4.0);
            let motor_n = self.esc_list.len().clamp(4, 8);
            egui::Grid::new("esc_dir_grid")
                .num_columns(4)
                .spacing([14.0, 8.0])
                .show(ui, |ui| {
                    for i in 0..motor_n {
                        ui.vertical(|ui| {
                            ui.label(egui::RichText::new(format!("ESC {}", i + 1)).strong());
                            egui::ComboBox::from_id_salt(format!("esc_dir_{}", i))
                                .width(155.0)
                                .selected_text(self.esc_params.motor_directions[i].label(self.zh))
                                .show_ui(ui, |ui| {
                                    for dir in [
                                        MotorDirection::Normal,
                                        MotorDirection::Reversed,
                                        MotorDirection::Bidirectional,
                                        MotorDirection::BidirectionalReversed,
                                    ] {
                                        ui.selectable_value(
                                            &mut self.esc_params.motor_directions[i],
                                            dir,
                                            dir.label(self.zh),
                                        );
                                    }
                                });
                        });
                        if (i + 1) % 4 == 0 {
                            ui.end_row();
                        }
                    }
                });

            ui.add_space(12.0);
            ui.separator();
            ui.add_space(6.0);

            // 2. 全局公共参数网格
            egui::Grid::new("esc_common_params_grid")
                .num_columns(4)
                .spacing([18.0, 10.0])
                .show(ui, |ui| {
                    ui.label(self.t("最小启动功率 (Min Startup):", "Startup Power Min:"));
                    ui.add(egui::Slider::new(&mut self.esc_params.startup_power_min, 1..=200));

                    ui.label(self.t("最大启动功率 (Max Startup):", "Startup Power Max:"));
                    ui.add(egui::Slider::new(&mut self.esc_params.startup_power_max, 1..=255));
                    ui.end_row();

                    ui.label(self.t("电机进角 (Motor Timing):", "Motor Timing:"));
                    egui::ComboBox::from_id_salt("esc_timing")
                        .width(175.0)
                        .selected_text(self.esc_params.motor_timing.label(self.zh))
                        .show_ui(ui, |ui| {
                            for t in [
                                MotorTiming::Low,
                                MotorTiming::MediumLow,
                                MotorTiming::Medium,
                                MotorTiming::MediumHigh,
                                MotorTiming::High,
                            ] {
                                ui.selectable_value(&mut self.esc_params.motor_timing, t, t.label(self.zh));
                            }
                        });

                    ui.label(self.t("消磁补偿 (Demag Comp):", "Demag Compensation:"));
                    egui::ComboBox::from_id_salt("esc_demag")
                        .width(155.0)
                        .selected_text(self.esc_params.demag_compensation.label(self.zh))
                        .show_ui(ui, |ui| {
                            for d in [
                                DemagCompensation::Off,
                                DemagCompensation::Low,
                                DemagCompensation::High,
                            ] {
                                ui.selectable_value(
                                    &mut self.esc_params.demag_compensation,
                                    d,
                                    d.label(self.zh),
                                );
                            }
                        });
                    ui.end_row();

                    ui.label(self.t("RPM 功率斜率 (0..13):", "RPM Power Slope:"));
                    ui.add(egui::Slider::new(&mut self.esc_params.rpm_power_slope, 0..=13));

                    ui.label(self.t("PWM 抖动 (Dithering 0..5):", "PWM Dithering:"));
                    ui.add(egui::Slider::new(&mut self.esc_params.pwm_dithering, 0..=5));
                    ui.end_row();

                    ui.label(self.t("蜂鸣提示强度 (Beep):", "Beep Strength:"));
                    ui.add(egui::Slider::new(&mut self.esc_params.beep_strength, 1..=255));

                    ui.label(self.t("信标报警强度 (Beacon):", "Beacon Strength:"));
                    ui.add(egui::Slider::new(&mut self.esc_params.beacon_strength, 1..=255));
                    ui.end_row();

                    ui.label(self.t("信标延迟 (1=1m..5=关):", "Beacon Delay:"));
                    ui.add(egui::Slider::new(&mut self.esc_params.beacon_delay, 1..=5));

                    ui.label(self.t("温度保护 (0=关,7=140°C):", "Temp Protection:"));
                    ui.add(egui::Slider::new(&mut self.esc_params.temp_protection, 0..=7));
                    ui.end_row();

                    let low_rpm_label = self.t("低转速功率保护", "Low RPM Power Protect");
                    ui.checkbox(&mut self.esc_params.low_rpm_power_protect, low_rpm_label);
                    let brake_label = self.t("停转刹车 (Brake on Stop)", "Brake on Stop");
                    ui.checkbox(&mut self.esc_params.brake_on_stop, brake_label);
                    ui.end_row();
                });
        });

        ui.add_space(12.0);

        // 自定义 Bluejay 开机音乐编辑器卡片 (EEPROM 0x1A70..0x1AEF)
        let zh = self.zh;
        let motor_n = self.esc_list.len().clamp(4, 8);
        self.card_frame().show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label(
                    egui::RichText::new(if zh {
                        "🎵 自定义 Bluejay 开机音乐编辑器 (RTTTL / EEPROM 0x1A70)"
                    } else {
                        "🎵 Custom Bluejay Startup Melody Editor (RTTTL / 0x1A70)"
                    })
                    .strong()
                    .size(15.0),
                );
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.label(
                        egui::RichText::new(if zh {
                            "随电调配置一同导出/载入 JSON"
                        } else {
                            "Saved & loaded with ESC JSON"
                        })
                        .small()
                        .weak(),
                    );
                });
            });
            ui.separator();

            // 1. 开机音乐模式选择
            ui.horizontal_wrapped(|ui| {
                ui.label(egui::RichText::new(if zh { "写入模式:" } else { "Mode:" }).strong());
                for mode in [
                    BluejayMelodyMode::KeepExisting,
                    BluejayMelodyMode::DefaultBeep,
                    BluejayMelodyMode::CustomShared,
                    BluejayMelodyMode::CustomPerEsc,
                ] {
                    ui.radio_value(&mut self.esc_params.melody.mode, mode, mode.label(zh));
                }
            });

            // 2. 预设快捷填充 + 音符断奏间隔
            if matches!(
                self.esc_params.melody.mode,
                BluejayMelodyMode::CustomShared | BluejayMelodyMode::CustomPerEsc
            ) {
                ui.add_space(6.0);
                ui.horizontal_wrapped(|ui| {
                    ui.label(if zh { "快速预设:" } else { "Presets:" });
                    for preset in MELODY_PRESETS {
                        let btn_text = if zh { preset.title_zh } else { preset.title_en };
                        if ui.small_button(btn_text).clicked() {
                            if preset.is_chord {
                                self.esc_params.melody.mode = BluejayMelodyMode::CustomPerEsc;
                                for i in 0..4 {
                                    self.esc_params.melody.per_esc_rtttl[i] =
                                        preset.chord[i].to_string();
                                }
                            } else {
                                self.esc_params.melody.mode = BluejayMelodyMode::CustomShared;
                                self.esc_params.melody.shared_rtttl = preset.shared.to_string();
                            }
                        }
                    }
                });

                ui.add_space(6.0);
                ui.horizontal(|ui| {
                    ui.label(if zh {
                        "音符断奏间隔 (Gen Interval 0..32):"
                    } else {
                        "Note Pause Interval (0..32):"
                    });
                    ui.add(egui::Slider::new(
                        &mut self.esc_params.melody.gen_interval,
                        0..=32,
                    ));
                });
                ui.add_space(6.0);
            }

            // 3. 模式专属编辑区与实时 RTTTL 解析校验
            match self.esc_params.melody.mode {
                BluejayMelodyMode::KeepExisting => {
                    ui.add_space(4.0);
                    ui.label(
                        egui::RichText::new(if zh {
                            "写入电调参数时将保留电调 EEPROM 0x1A70 中原有的开机音乐。"
                        } else {
                            "Existing startup melody in EEPROM 0x1A70 will be preserved."
                        })
                        .weak(),
                    );
                }
                BluejayMelodyMode::DefaultBeep => {
                    ui.add_space(4.0);
                    ui.label(
                        egui::RichText::new(if zh {
                            "写入电调参数时将清除自定义旋律，恢复 Bluejay 出厂默认启动蜂鸣音。"
                        } else {
                            "Custom melody will be cleared to restore Bluejay default startup beeps."
                        })
                        .color(egui::Color32::from_rgb(250, 204, 21)),
                    );
                }
                BluejayMelodyMode::CustomShared => {
                    ui.label(
                        egui::RichText::new(if zh {
                            "RTTTL 旋律代码（所有电调同步播放）："
                        } else {
                            "RTTTL Melody (shared across all ESCs):"
                        })
                        .strong(),
                    );
                    ui.add(
                        egui::TextEdit::multiline(&mut self.esc_params.melody.shared_rtttl)
                            .font(egui::TextStyle::Monospace)
                            .desired_width(f32::INFINITY)
                            .desired_rows(3),
                    );
                    ui.add_space(4.0);
                    match encode_rtttl_to_bluejay(
                        &self.esc_params.melody.shared_rtttl,
                        self.esc_params.melody.gen_interval,
                    ) {
                        Ok(enc) => {
                            let trunc_warn = if enc.truncated {
                                if zh {
                                    " ⚠ 超出 62 组脉冲上限，末尾已自动截断"
                                } else {
                                    " ⚠ Truncated to max 62 pulse pairs"
                                }
                            } else {
                                ""
                            };
                            ui.label(
                                egui::RichText::new(format!(
                                    "✔ 解析通过 | 名称: {} | BPM: {} | 音符: {} | 数据段: {}/62{}",
                                    enc.name, enc.bpm, enc.note_count, enc.pair_count, trunc_warn
                                ))
                                .small()
                                .color(egui::Color32::from_rgb(52, 211, 153)),
                            );
                            let preview_len = (4 + enc.pair_count * 2).min(32);
                            let hex_preview = enc.bytes[..preview_len]
                                .iter()
                                .map(|b| format!("{:02X}", b))
                                .collect::<Vec<_>>()
                                .join(" ");
                            egui::CollapsingHeader::new(if zh {
                                "查看 EEPROM 0x1A70 编码预览 (Hex)"
                            } else {
                                "Preview Encoded EEPROM 0x1A70 Bytes"
                            })
                            .show(ui, |ui| {
                                ui.label(
                                    egui::RichText::new(format!("0x1A70: {} ...", hex_preview))
                                        .monospace()
                                        .small()
                                        .weak(),
                                );
                            });
                        }
                        Err(e) => {
                            ui.label(
                                egui::RichText::new(format!("✖ {}", e))
                                    .small()
                                    .color(egui::Color32::from_rgb(248, 113, 113)),
                            );
                        }
                    }
                }
                BluejayMelodyMode::CustomPerEsc => {
                    ui.horizontal(|ui| {
                        ui.label(
                            egui::RichText::new(if zh {
                                "各电调独立 RTTTL（留空表示该电调使用默认启动音）："
                            } else {
                                "Per-ESC RTTTL (leave empty for default beep):"
                            })
                            .strong(),
                        );
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if ui
                                .small_button(if zh {
                                    "将 ESC 1 复制到全部"
                                } else {
                                    "Copy ESC 1 to All"
                                })
                                .clicked()
                            {
                                let first = self.esc_params.melody.per_esc_rtttl[0].clone();
                                for i in 1..motor_n {
                                    self.esc_params.melody.per_esc_rtttl[i] = first.clone();
                                }
                            }
                        });
                    });
                    ui.add_space(4.0);
                    let interval = self.esc_params.melody.gen_interval;
                    for i in 0..motor_n {
                        ui.horizontal(|ui| {
                            ui.label(
                                egui::RichText::new(format!("ESC {}:", i + 1))
                                    .strong()
                                    .monospace(),
                            );
                            ui.add(
                                egui::TextEdit::singleline(
                                    &mut self.esc_params.melody.per_esc_rtttl[i],
                                )
                                .font(egui::TextStyle::Monospace)
                                .desired_width(ui.available_width() - 180.0),
                            );
                            let s = self.esc_params.melody.per_esc_rtttl[i].trim();
                            if s.is_empty() {
                                ui.label(
                                    egui::RichText::new(if zh { "默认音" } else { "Default" })
                                        .small()
                                        .weak(),
                                );
                            } else {
                                match encode_rtttl_to_bluejay(s, interval) {
                                    Ok(enc) => {
                                        ui.label(
                                            egui::RichText::new(format!(
                                                "✔ {}音符/{}段 ({}bpm)",
                                                enc.note_count, enc.pair_count, enc.bpm
                                            ))
                                            .small()
                                            .color(egui::Color32::from_rgb(52, 211, 153)),
                                        );
                                    }
                                    Err(e) => {
                                        ui.label(
                                            egui::RichText::new("✖ 语法错误")
                                                .small()
                                                .color(egui::Color32::from_rgb(248, 113, 113)),
                                        )
                                        .on_hover_text(e.0);
                                    }
                                }
                            }
                        });
                        ui.add_space(3.0);
                    }
                }
            }

            ui.add_space(6.0);
            ui.label(
                egui::RichText::new(if zh {
                    "提示：标准 RTTTL 语法 `名称:d=默认时值,o=八度(1-8),b=BPM:音符序列`，例如 `8c,8e,8g,4c6`（p=休止符，#=升音，.=附点，最多 62 组脉冲数据）。"
                } else {
                    "Tip: Standard RTTTL `Name:d=dur,o=oct(1-8),b=bpm:notes`, e.g. `8c,8e,8g,4c6` (p=pause, #=sharp, .=dotted, max 62 pairs)."
                })
                .small()
                .weak(),
            );
        });
    }

    /// 标签页 4：完整通信日志终端
    fn render_console_tab(&mut self, ui: &mut egui::Ui) {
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

    fn log_color(level: LogLevel) -> egui::Color32 {
        match level {
            LogLevel::Info => egui::Color32::from_rgb(203, 213, 225),
            LogLevel::Success => egui::Color32::from_rgb(52, 211, 153),
            LogLevel::Warn => egui::Color32::from_rgb(251, 191, 36),
            LogLevel::Error => egui::Color32::from_rgb(248, 113, 113),
            LogLevel::Cli => egui::Color32::from_rgb(125, 211, 252),
        }
    }

    /// 刷机前内嵌安全确认弹窗（无外部系统弹窗阻塞）
    fn render_safety_confirm_modal(&mut self, ctx: &egui::Context) {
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

// ============================================================================
// 11. 程序主入口
// ============================================================================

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

#[cfg(test)]
mod tests {
    use super::*;
    use serialport::{DataBits, FlowControl, Parity, StopBits};
    use std::collections::VecDeque;
    use std::io::{self, Read, Write};
    use std::sync::{Arc, Mutex};

    struct MockFourWayPort {
        rx_queue: VecDeque<u8>,
        tx_log: Arc<Mutex<Vec<u8>>>,
        init_attempts_left_before_ok: usize,
        timeout: Duration,
    }

    impl MockFourWayPort {
        fn new(init_failures: usize) -> Self {
            Self {
                rx_queue: VecDeque::new(),
                tx_log: Arc::new(Mutex::new(Vec::new())),
                init_attempts_left_before_ok: init_failures,
                timeout: Duration::from_millis(200),
            }
        }

        fn push_fourway_reply(&mut self, cmd: u8, addr: u16, params: &[u8], ack: u8) {
            let mut resp = Vec::with_capacity(8 + params.len());
            resp.push(FOURWAY_REMOTE_ESC);
            resp.push(cmd);
            resp.push((addr >> 8) as u8);
            resp.push((addr & 0xFF) as u8);
            let p = if params.is_empty() { &[0x00][..] } else { params };
            resp.push(if p.len() == 256 { 0 } else { p.len() as u8 });
            resp.extend_from_slice(p);
            resp.push(ack);
            let crc = crc16_xmodem(&resp);
            resp.push((crc >> 8) as u8);
            resp.push((crc & 0xFF) as u8);
            self.rx_queue.extend(resp);
        }
    }

    impl Read for MockFourWayPort {
        fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
            if self.rx_queue.is_empty() {
                return Err(io::Error::new(io::ErrorKind::TimedOut, "no mock data"));
            }
            let n = buf.len().min(self.rx_queue.len());
            for item in buf.iter_mut().take(n) {
                *item = self.rx_queue.pop_front().unwrap();
            }
            Ok(n)
        }
    }

    impl Write for MockFourWayPort {
        fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
            self.tx_log.lock().unwrap().extend_from_slice(buf);
            if buf.len() >= 7 && buf[0] == FOURWAY_LOCAL_ESC {
                let cmd = buf[1];
                let addr = ((buf[2] as u16) << 8) | (buf[3] as u16);
                if cmd == CMD_DEVICE_INIT_FLASH {
                    if self.init_attempts_left_before_ok > 0 {
                        self.init_attempts_left_before_ok -= 1;
                        self.push_fourway_reply(cmd, addr, &[0, 0, 0, 0], ACK_D_GENERAL_ERROR);
                    } else {
                        self.push_fourway_reply(cmd, addr, &[0xB2, 0xE8, 0x05, FOURWAY_MODE_SILABS_BLB], ACK_OK);
                    }
                } else if cmd == CMD_INTERFACE_EXIT {
                    self.push_fourway_reply(cmd, addr, &[0x00], ACK_OK);
                }
            }
            Ok(buf.len())
        }

        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }

    impl SerialPort for MockFourWayPort {
        fn name(&self) -> Option<String> {
            Some("MOCK".to_string())
        }
        fn baud_rate(&self) -> serialport::Result<u32> {
            Ok(115200)
        }
        fn data_bits(&self) -> serialport::Result<DataBits> {
            Ok(DataBits::Eight)
        }
        fn flow_control(&self) -> serialport::Result<FlowControl> {
            Ok(FlowControl::None)
        }
        fn parity(&self) -> serialport::Result<Parity> {
            Ok(Parity::None)
        }
        fn stop_bits(&self) -> serialport::Result<StopBits> {
            Ok(StopBits::One)
        }
        fn timeout(&self) -> Duration {
            self.timeout
        }
        fn set_baud_rate(&mut self, _: u32) -> serialport::Result<()> {
            Ok(())
        }
        fn set_data_bits(&mut self, _: DataBits) -> serialport::Result<()> {
            Ok(())
        }
        fn set_flow_control(&mut self, _: FlowControl) -> serialport::Result<()> {
            Ok(())
        }
        fn set_parity(&mut self, _: Parity) -> serialport::Result<()> {
            Ok(())
        }
        fn set_stop_bits(&mut self, _: StopBits) -> serialport::Result<()> {
            Ok(())
        }
        fn set_timeout(&mut self, timeout: Duration) -> serialport::Result<()> {
            self.timeout = timeout;
            Ok(())
        }
        fn write_request_to_send(&mut self, _: bool) -> serialport::Result<()> {
            Ok(())
        }
        fn write_data_terminal_ready(&mut self, _: bool) -> serialport::Result<()> {
            Ok(())
        }
        fn read_clear_to_send(&mut self) -> serialport::Result<bool> {
            Ok(false)
        }
        fn read_data_set_ready(&mut self) -> serialport::Result<bool> {
            Ok(false)
        }
        fn read_ring_indicator(&mut self) -> serialport::Result<bool> {
            Ok(false)
        }
        fn read_carrier_detect(&mut self) -> serialport::Result<bool> {
            Ok(false)
        }
        fn bytes_to_read(&self) -> serialport::Result<u32> {
            Ok(self.rx_queue.len() as u32)
        }
        fn bytes_to_write(&self) -> serialport::Result<u32> {
            Ok(0)
        }
        fn clear(&self, _: ClearBuffer) -> serialport::Result<()> {
            Ok(())
        }
        fn try_clone(&self) -> serialport::Result<Box<dyn SerialPort>> {
            Err(serialport::Error::new(serialport::ErrorKind::Unknown, "not cloneable"))
        }
        fn set_break(&self) -> serialport::Result<()> {
            Ok(())
        }
        fn clear_break(&self) -> serialport::Result<()> {
            Ok(())
        }
    }

    #[test]
    fn init_esc_retries_after_ack_0x0f_and_succeeds() {
        let mut port = MockFourWayPort::new(2);
        let mut fwif = FourWayInterface::new(&mut port);
        let (sig, pin, mode) = fwif
            .init_esc_with_retry(0, 5, Duration::from_millis(1))
            .expect("should succeed after transient ACK=0x0F");
        assert_eq!(sig, 0xE8B2);
        assert_eq!(pin, 0x05);
        assert_eq!(mode, FOURWAY_MODE_SILABS_BLB);
    }

    #[test]
    fn mcu_spec_selects_correct_eeprom_offsets() {
        let bb21 = EscMcuSpec::from_init(0xE8B2, FOURWAY_MODE_SILABS_BLB);
        assert_eq!(bb21.eeprom_offset, 0x1A00);
        assert_eq!(bb21.page_size, 512);
        assert_eq!(bb21.erase_page_multiplier, 1);

        let bb51 = EscMcuSpec::from_init(0xE8B5, FOURWAY_MODE_SILABS_BLB);
        assert_eq!(bb51.eeprom_offset, 0x3000);
        assert_eq!(bb51.page_size, 2048);
        assert_eq!(bb51.erase_page_multiplier, 4);
        assert_eq!(bb51.bootloader_addr, 0xF000);

        let arm = EscMcuSpec::from_init(0x1F06, FOURWAY_MODE_ARM_BLB);
        assert_eq!(arm.eeprom_offset, 0x7C00);
        assert!(arm.is_arm);
    }

    #[test]
    fn decode_and_patch_bluejay_eeprom_use_correct_offsets() {
        let mut eeprom = vec![0xFFu8; 512];
        eeprom[0x00] = 0;
        eeprom[0x01] = 21;
        eeprom[0x02] = 208;
        eeprom[0x04] = 105;
        eeprom[0x06] = 3;
        eeprom[0x07] = 115;
        eeprom[0x09] = 9;
        eeprom[0x0B] = 2; // Reversed
        eeprom[0x0D] = 0x55;
        eeprom[0x0E] = 0xAA;
        eeprom[0x15] = 4; // MediumHigh timing
        eeprom[0x1F] = 3; // High demag
        eeprom[0x23] = 6; // Temp prot
        eeprom[0x40..0x46].copy_from_slice(b"J-H-30");
        eeprom[0x60..0x67].copy_from_slice(b"Bluejay");

        let info = decode_esc_eeprom(0, 0xE8B2, FOURWAY_MODE_SILABS_BLB, &eeprom);
        assert_eq!(info.motor_direction, 2);
        assert_eq!(info.startup_power_min, 105);
        assert_eq!(info.startup_power_max, 115);
        assert_eq!(info.timing, 4);
        assert_eq!(info.demag, 3);
        assert_eq!(info.temp_prot, 6);
        assert_eq!(info.layout_name, "J-H-30");
        assert!(info.version_string().contains("Bluejay 0.21"));

        let mut params = BluejayParams::default();
        params.motor_directions[0] = MotorDirection::Reversed;
        params.motor_timing = MotorTiming::High;
        params.demag_compensation = DemagCompensation::Off;
        let patched = patch_bluejay_eeprom(&eeprom, 0, &params).unwrap();
        assert_eq!(patched[0x0B], MotorDirection::Reversed as u8);
        assert_eq!(patched[0x0D], 0x55);
        assert_eq!(patched[0x0E], 0xAA);
        assert_eq!(patched[0x15], MotorTiming::High as u8);
        assert_eq!(patched[0x1F], DemagCompensation::Off as u8);
    }

    #[test]
    fn rtttl_accepts_high_bpm_and_low_default_octave() {
        let rtttl = "Melody:b=960,o=2,d=4:8c4,8g3,8c4,8e4,8g4,8c5,8g4,16g#3.,8c4,8d#4,8g#4,8d#4,8g#4,8c5,8d#5,8g#5,8d#5,8d4,8f4,8a#4,8f4,8a#4,8d5,8f5,8d5,8f5,8a#5,8f5";
        let enc = encode_rtttl_to_bluejay(rtttl, 4).expect("valid high-BPM RTTTL should parse");
        assert_eq!(enc.name, "Melody");
        assert_eq!(enc.bpm, 960);
        assert_eq!(enc.note_count, 28);
        assert_eq!(enc.pair_count, 28);
        assert!(!enc.truncated);
        // Header: [bpm_hi, bpm_lo, oct, dur]
        assert_eq!(&enc.bytes[0..4], &[0x03, 0xC0, 2, 4]);
        // First note 8c4: 261.63 Hz -> temp3=138, 31.25ms -> ~8 pulses
        assert_eq!(enc.bytes[4], 8);
        assert_eq!(enc.bytes[5], 138);
        // Eighth note 16g#3.: 207.65 Hz -> temp3=179, 23.4375ms -> ~5 pulses
        assert_eq!(enc.bytes[4 + 7 * 2], 5);
        assert_eq!(enc.bytes[4 + 7 * 2 + 1], 179);

        // Also test multi-dot and long pause splitting
        let edge = encode_rtttl_to_bluejay("Test:d=4,o=5,b=120:1p,4d#.6,8c..5", 0)
            .expect("dotted and long pause RTTTL should parse");
        assert_eq!(edge.note_count, 3);
        assert!(edge.pair_count >= 10);
    }

    #[test]
    fn msp_reboot_sends_rom_bootloader_mode_1() {
        struct MockMspRebootPort {
            rx: VecDeque<u8>,
            tx: Vec<u8>,
            reject_all: bool,
            timeout: Duration,
        }
        impl MockMspRebootPort {
            fn push_msp_reply(&mut self, ok: bool, cmd: u8, payload: &[u8]) {
                self.rx.push_back(b'$');
                self.rx.push_back(b'M');
                self.rx.push_back(if ok { b'>' } else { b'!' });
                let sz = payload.len() as u8;
                self.rx.push_back(sz);
                self.rx.push_back(cmd);
                let mut crc = sz ^ cmd;
                for &b in payload {
                    self.rx.push_back(b);
                    crc ^= b;
                }
                self.rx.push_back(crc);
            }
        }
        impl Read for MockMspRebootPort {
            fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
                if self.rx.is_empty() {
                    return Err(io::Error::new(io::ErrorKind::TimedOut, "empty"));
                }
                let n = buf.len().min(self.rx.len());
                for b in buf.iter_mut().take(n) {
                    *b = self.rx.pop_front().unwrap();
                }
                Ok(n)
            }
        }
        impl Write for MockMspRebootPort {
            fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
                self.tx.extend_from_slice(buf);
                if buf.len() >= 6 && &buf[0..3] == b"$M<" && buf[4] == MSP_REBOOT {
                    let mode = buf[5];
                    if self.reject_all {
                        self.push_msp_reply(false, MSP_REBOOT, &[]);
                    } else {
                        self.push_msp_reply(true, MSP_REBOOT, &[mode]);
                    }
                }
                Ok(buf.len())
            }
            fn flush(&mut self) -> io::Result<()> {
                Ok(())
            }
        }
        impl SerialPort for MockMspRebootPort {
            fn name(&self) -> Option<String> { Some("MOCK".into()) }
            fn baud_rate(&self) -> serialport::Result<u32> { Ok(115200) }
            fn data_bits(&self) -> serialport::Result<DataBits> { Ok(DataBits::Eight) }
            fn flow_control(&self) -> serialport::Result<FlowControl> { Ok(FlowControl::None) }
            fn parity(&self) -> serialport::Result<Parity> { Ok(Parity::None) }
            fn stop_bits(&self) -> serialport::Result<StopBits> { Ok(StopBits::One) }
            fn timeout(&self) -> Duration { self.timeout }
            fn set_baud_rate(&mut self, _: u32) -> serialport::Result<()> { Ok(()) }
            fn set_data_bits(&mut self, _: DataBits) -> serialport::Result<()> { Ok(()) }
            fn set_flow_control(&mut self, _: FlowControl) -> serialport::Result<()> { Ok(()) }
            fn set_parity(&mut self, _: Parity) -> serialport::Result<()> { Ok(()) }
            fn set_stop_bits(&mut self, _: StopBits) -> serialport::Result<()> { Ok(()) }
            fn set_timeout(&mut self, t: Duration) -> serialport::Result<()> { self.timeout = t; Ok(()) }
            fn write_request_to_send(&mut self, _: bool) -> serialport::Result<()> { Ok(()) }
            fn write_data_terminal_ready(&mut self, _: bool) -> serialport::Result<()> { Ok(()) }
            fn read_clear_to_send(&mut self) -> serialport::Result<bool> { Ok(false) }
            fn read_data_set_ready(&mut self) -> serialport::Result<bool> { Ok(false) }
            fn read_ring_indicator(&mut self) -> serialport::Result<bool> { Ok(false) }
            fn read_carrier_detect(&mut self) -> serialport::Result<bool> { Ok(false) }
            fn bytes_to_read(&self) -> serialport::Result<u32> { Ok(self.rx.len() as u32) }
            fn bytes_to_write(&self) -> serialport::Result<u32> { Ok(0) }
            fn clear(&self, _: ClearBuffer) -> serialport::Result<()> { Ok(()) }
            fn try_clone(&self) -> serialport::Result<Box<dyn SerialPort>> {
                Err(serialport::Error::new(serialport::ErrorKind::Unknown, "not cloneable"))
            }
            fn set_break(&self) -> serialport::Result<()> { Ok(()) }
            fn clear_break(&self) -> serialport::Result<()> { Ok(()) }
        }

        let mut ok_port = MockMspRebootPort {
            rx: VecDeque::new(),
            tx: Vec::new(),
            reject_all: false,
            timeout: Duration::from_millis(100),
        };
        {
            let mut msp = MspClient::new(&mut ok_port);
            msp.reboot_to_bootloader().expect("MSP_REBOOT(1) should succeed");
        }
        // Frame: $ M < size=1 cmd=68 payload=1 checksum=68
        assert_eq!(ok_port.tx, vec![b'$', b'M', b'<', 1, MSP_REBOOT, 1, 68]);

        let mut err_port = MockMspRebootPort {
            rx: VecDeque::new(),
            tx: Vec::new(),
            reject_all: true,
            timeout: Duration::from_millis(100),
        };
        let mut msp = MspClient::new(&mut err_port);
        assert!(msp.reboot_to_bootloader().is_err());
    }

    #[test]
    fn parse_dfuse_memory_descriptor_parses_f405_and_at32() {
        let f405 = parse_dfuse_memory_descriptor(
            "@Internal Flash  /0x08000000/04*016Kg,01*064Kg,07*128Kg",
            0,
        )
        .expect("STM32F405 DfuSe descriptor should parse");
        assert_eq!(f405.name, "Internal Flash");
        assert_eq!(f405.start_address, 0x0800_0000);
        assert_eq!(f405.total_size, 1024 * 1024);
        assert_eq!(f405.sectors.len(), 3);
        assert_eq!(f405.sectors[0].num_pages, 4);
        assert_eq!(f405.sectors[0].page_size, 16 * 1024);
        assert_eq!(f405.sectors[1].start_address, 0x0801_0000);
        assert_eq!(f405.sectors[1].page_size, 64 * 1024);
        assert_eq!(f405.sectors[2].start_address, 0x0802_0000);
        assert_eq!(f405.sectors[2].num_pages, 7);
        assert_eq!(f405.sectors[2].page_size, 128 * 1024);
        assert!(f405.sectors[2].writable);

        let at32 = parse_dfuse_memory_descriptor(
            "@Internal Flash   /0x08000000/08*04Ka,1000*04Kg",
            0,
        )
        .expect("AT32 DfuSe descriptor should parse");
        assert_eq!(at32.sectors.len(), 2);
        assert_eq!(at32.total_size, (8 + 1000) * 4096);
        assert!(!at32.sectors[0].writable);
        assert!(at32.sectors[1].writable);
    }

    #[test]
    fn apply_betaflight_diff_all_streams_quickly_via_cli_prompts() {
        struct MockCliPort {
            rx: VecDeque<u8>,
            tx_buf: Vec<u8>,
            sent_lines: Vec<String>,
            timeout: Duration,
        }
        impl Read for MockCliPort {
            fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
                if self.rx.is_empty() {
                    return Err(io::Error::new(io::ErrorKind::TimedOut, "empty"));
                }
                let n = buf.len().min(self.rx.len());
                for b in buf.iter_mut().take(n) {
                    *b = self.rx.pop_front().unwrap();
                }
                Ok(n)
            }
        }
        impl Write for MockCliPort {
            fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
                self.tx_buf.extend_from_slice(buf);
                while let Some(pos) = self.tx_buf.iter().position(|&b| b == b'\n') {
                    let line_bytes: Vec<u8> = self.tx_buf.drain(..=pos).collect();
                    let line = String::from_utf8_lossy(&line_bytes).trim().to_string();
                    self.sent_lines.push(line.clone());
                    if line == "#" {
                        self.rx.extend(b"\r\nEntering CLI Mode, type 'exit' to return, or 'help'\r\n# ");
                    } else if line == "save" {
                        self.rx.extend(b"save\r\nSaving\r\nRebooting");
                    } else if line == "set bad_cmd = 1" {
                        self.rx.extend(b"set bad_cmd = 1\r\n###ERROR IN set: INVALID NAME###\r\n# ");
                    } else {
                        self.rx.extend(format!("{}\r\n# ", line).as_bytes());
                    }
                }
                Ok(buf.len())
            }
            fn flush(&mut self) -> io::Result<()> {
                Ok(())
            }
        }
        impl SerialPort for MockCliPort {
            fn name(&self) -> Option<String> { Some("MOCK".into()) }
            fn baud_rate(&self) -> serialport::Result<u32> { Ok(115200) }
            fn data_bits(&self) -> serialport::Result<DataBits> { Ok(DataBits::Eight) }
            fn flow_control(&self) -> serialport::Result<FlowControl> { Ok(FlowControl::None) }
            fn parity(&self) -> serialport::Result<Parity> { Ok(Parity::None) }
            fn stop_bits(&self) -> serialport::Result<StopBits> { Ok(StopBits::One) }
            fn timeout(&self) -> Duration { self.timeout }
            fn set_baud_rate(&mut self, _: u32) -> serialport::Result<()> { Ok(()) }
            fn set_data_bits(&mut self, _: DataBits) -> serialport::Result<()> { Ok(()) }
            fn set_flow_control(&mut self, _: FlowControl) -> serialport::Result<()> { Ok(()) }
            fn set_parity(&mut self, _: Parity) -> serialport::Result<()> { Ok(()) }
            fn set_stop_bits(&mut self, _: StopBits) -> serialport::Result<()> { Ok(()) }
            fn set_timeout(&mut self, t: Duration) -> serialport::Result<()> { self.timeout = t; Ok(()) }
            fn write_request_to_send(&mut self, _: bool) -> serialport::Result<()> { Ok(()) }
            fn write_data_terminal_ready(&mut self, _: bool) -> serialport::Result<()> { Ok(()) }
            fn read_clear_to_send(&mut self) -> serialport::Result<bool> { Ok(false) }
            fn read_data_set_ready(&mut self) -> serialport::Result<bool> { Ok(false) }
            fn read_ring_indicator(&mut self) -> serialport::Result<bool> { Ok(false) }
            fn read_carrier_detect(&mut self) -> serialport::Result<bool> { Ok(false) }
            fn bytes_to_read(&self) -> serialport::Result<u32> { Ok(self.rx.len() as u32) }
            fn bytes_to_write(&self) -> serialport::Result<u32> { Ok(0) }
            fn clear(&self, _: ClearBuffer) -> serialport::Result<()> { Ok(()) }
            fn try_clone(&self) -> serialport::Result<Box<dyn SerialPort>> {
                Err(serialport::Error::new(serialport::ErrorKind::Unknown, "not cloneable"))
            }
            fn set_break(&self) -> serialport::Result<()> { Ok(()) }
            fn clear_break(&self) -> serialport::Result<()> { Ok(()) }
        }

        let mut cmds: Vec<String> = (0..158).map(|i| format!("set param_{} = {}", i, i)).collect();
        cmds.push("set bad_cmd = 1".into());
        let diff = LoadedDiffAll {
            path: PathBuf::from("diff.txt"),
            file_name: "diff.txt".into(),
            raw_text: String::new(),
            commands: cmds,
            source_header: None,
        };
        let mut port = MockCliPort {
            rx: VecDeque::new(),
            tx_buf: Vec::new(),
            sent_lines: Vec::new(),
            timeout: Duration::from_millis(500),
        };
        let cancel = Arc::new(AtomicBool::new(false));
        let logs = Arc::new(std::sync::Mutex::new(Vec::<(LogLevel, String)>::new()));
        let logs_c = Arc::clone(&logs);

        let started = Instant::now();
        apply_betaflight_diff_all(
            &mut port,
            &diff,
            &cancel,
            &move |lvl, msg| logs_c.lock().unwrap().push((lvl, msg)),
            &|_| {},
        )
        .expect("CLI diff apply should succeed");

        assert!(started.elapsed() < Duration::from_millis(1000));
        assert_eq!(port.timeout(), Duration::from_millis(500));
        assert_eq!(port.sent_lines.first().map(String::as_str), Some("#"));
        assert_eq!(port.sent_lines.last().map(String::as_str), Some("save"));
        assert_eq!(port.sent_lines.len(), 161); // '#' + 159 commands + 'save'
        let captured = logs.lock().unwrap();
        assert!(captured.iter().any(|(l, m)| *l == LogLevel::Warn && m.contains("set bad_cmd = 1")));
    }

    #[test]
    fn parse_msp_build_info_strips_trailing_binary_build_options() {
        let mut raw = Vec::from(&b"Dec  8 202610:44:557434fc3"[..]);
        raw.extend_from_slice(&[0x01, 0x10, 0x02, 0x10, 0x03, 0x10, 0x26, 0x40]);
        assert_eq!(parse_msp_build_info(&raw), "Dec  8 2026 10:44:55 (7434fc3)");

        let legacy = b"Sep 14 202412:30:00";
        assert_eq!(parse_msp_build_info(legacy), "Sep 14 2024 12:30:00");
    }
}