use serde::{Deserialize, Serialize};
use std::fmt;

use crate::firmware::{LoadedDiffAll, LoadedFirmware};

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

pub type Result<T> = std::result::Result<T, FlasherError>;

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
    #[allow(dead_code)]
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

/// Bluejay 电机转向枚举（对应 EEPROM 偏移 0x0B）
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

/// Bluejay 消磁补偿（对应 EEPROM 偏移 0x1F）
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

/// Bluejay 电机进角（对应 EEPROM 偏移 0x15，1..5 对应传统 BLHeli_S 档位或 Bluejay 进角值）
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
    /// 音符间停顿间隔（兼容旧 JSON 配置文件）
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
    /// 最小启动功率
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
            startup_power_min: 105,
            startup_power_max: 115,
            rpm_power_slope: 9,
            pwm_dithering: 3,
            demag_compensation: DemagCompensation::Low,
            motor_timing: MotorTiming::MediumHigh,
            beep_strength: 40,
            beacon_strength: 80,
            beacon_delay: 4,
            temp_protection: 7,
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
    #[allow(dead_code)]
    pub signature: u16,
    pub interface_mode: u8,
    pub main_rev: u8,
    pub sub_rev: u8,
    pub layout_rev: u8,
    pub layout_name: String,
    #[allow(dead_code)]
    pub mcu_name: String,
    pub firmware_name: String,
    pub motor_direction: u8,
    pub startup_power_min: u8,
    pub startup_power_max: u8,
    pub demag: u8,
    pub timing: u8,
    pub temp_prot: u8,
    pub has_custom_melody: bool,
    #[allow(dead_code)]
    pub raw_eeprom: Vec<u8>,
}

impl EscInfo {
    pub fn version_string(&self) -> String {
        if !self.detected {
            return "未检测到".to_string();
        }
        let prefix = if self.interface_mode == crate::fourway::FOURWAY_MODE_ARM_BLB {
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
        format!(
            "{} {}.{} (LayoutRev {})",
            prefix, self.main_rev, self.sub_rev, self.layout_rev
        )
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

/// 后台自动刷机任务配置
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

/// 后台工作线程发往 GUI 的事件
pub enum WorkerEvent {
    Log(LogLevel, String),
    Progress(f32),
    StepUpdate(&'static str, StepState, String),
    FcInfoUpdated(FcInfo),
    EscListUpdated(Vec<EscInfo>),
    PortSwitched(String),
    Finished { ok: bool, summary: String },
}
