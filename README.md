# FPV Studio Flasher

**跨平台 FPV 无人机 Betaflight 飞控 & Bluejay 电调一键刷机调参工具**  
**Cross-Platform One-Click Betaflight FC & Bluejay ESC Flasher / Configurator**

[简体中文](#简体中文) | [English](#english)

---

## 简体中文

### 简介

**FPV Studio Flasher** 是一款使用 Rust 编写的原生跨平台桌面工具（支持 Windows / macOS / Linux），基于 `eframe` / `egui` 构建，面向穿越机装机调试与批量维护场景，将 **Betaflight 飞控固件刷写、CLI `diff all` 写入、4-Way 透传刷新 Bluejay 电调固件、电调参数与 RTTTL 开机音乐配置** 整合为一条全自动流水线。

### 核心特性

- **飞控与电调一键体检**
  - 通过 **MSP v1** 读取飞控固件版本、目标板型号（Board Target）、构建时间（`MSP_BUILD_INFO`）、API 版本与 MCU UID。
  - 通过 **MSP 4-Way Passthrough (`0x2F`/`0x2E`)** 自动识别并读取全部电调的 MCU 型号、固件版本、Layout 标识、电机转向、基础参数及自定义开机音乐状态（支持 Bluejay / BLHeli_S / AM32 / BLHeli_32 信息读取）。
- **Betaflight 飞控刷写与参数写入**
  - 支持标准 Intel HEX（`.hex`）解析与 CRC32 校验。
  - **自动进入 Bootloader**：优先发送 `MSP_REBOOT`（ROM Bootloader），并自动枚举 **STM32 / AT32 USB DFU (DfuSe 1.1a)**；支持解析 DfuSe 扇区描述符按扇区/页擦除并按 `wTransferSize` 写入与回读校验；在未进入 DFU 时支持回退至 **STM32 USART Bootloader (AN3155, 8E1)**。
  - **高速 CLI `diff all` 写入**：采用提示符驱动（`# `）流式下发并自动忽略注释/空行及导出自带 `save`，支持在界面内直接预览和编辑后统一下发并保存重启。
- **Bluejay 电调固件与参数 / 开机音乐管理**
  - 支持 SiLabs EFM8（BB10 / BB21 / BB51）芯片识别与对应页大小 / EEPROM 地址映射。
  - **三重防刷砖保护**：严格校验擦写范围不触碰 Bootloader 保护区；支持开启 **Layout 强制匹配校验**；自动保留原 EEPROM 元数据与校准信息。
  - **Bluejay 参数与 JSON 配置管理**：支持各电机独立转向（正向 / 反向 / 双向）、起转功率、电机进角、消磁补偿、RPM 功率斜率、PWM 抖动、蜂鸣/信标强度、温度保护等参数调校，并支持完整配置导出/导入 `.json` 文件。
  - **自定义 RTTTL 开机音乐编辑器**：支持“保持现有 / 恢复默认 / 统一自定义旋律 / 各电调独立声部（四声部和弦）”，内置常用预设与实时 RTTTL 语法及 EEPROM 字节编码校验。
- **一键全自动流水线 & 模拟模式**
  - 按顺序自动完成：`设备检测 → 刷写 Betaflight 固件 → 等待重连并写入 diff all → 进入 4-Way 刷写 Bluejay 固件 → 写入电调参数与开机音乐 → 最终回读验证`。
  - 内置 **模拟演示模式（Mock Mode）**，无需连接真实无人机即可完整测试界面交互与自动化流水线。
  - 支持 **中文 / English** 实时切换与 **暗色 / 亮色** 主题切换，自动加载系统 CJK 字体。

### 平台环境与驱动说明

- **Rust 工具链**：需要 Rust `1.75+`（Edition 2021）。
- **Windows**：
  - 使用串口连接 Betaflight 飞控通常开箱即用。
  - 使用 **USB DFU** 刷写飞控固件前，请确保已通过 **ImpulseRC Driver Fixer** 或 **Zadig** 为 `STM32 BOOTLOADER`（或 `AT32 DFU`）安装 **WinUSB** 驱动。
- **Linux**：
  - 请将当前用户加入串口权限组（`dialout` 或 `uucp`）：
    ```bash
    sudo usermod -aG dialout $USER
    ```
  - 如使用 USB DFU（`0483:df11` / `2e3c:df11`），请配置对应的 `udev` 规则以允许非 root 用户访问 USB 设备。
- **macOS**：
  - 无需额外串口或 DFU 驱动，开箱即用。

### 构建与运行

```bash
# 克隆仓库后进入项目根目录
cargo build --release

# 直接运行（发布模式）
cargo run --release

# 运行全部单元测试
cargo test
```

编译后的可执行文件位于 `target/release/fpv_flasher`（Windows 为 `target\release\fpv_flasher.exe`）。

### 使用步骤

1. **安全确认**：操作前请务必 **卸下所有螺旋桨**！如需读取或刷写电调，请为无人机接通动力电池（建议串联防短路烟雾止损器），并保持遥控器关闭以免干扰信号。
2. 连接飞控 USB，点击顶部 **「刷新端口」** 选择对应串口（或直接让飞控处于 DFU 模式）。
3. 点击 **「🔍 读取飞控/电调版本」** 获取当前飞控与电调固件信息。
4. 在 **「⚡ 一键全自动刷机」** 页面按需载入并勾选任务：
   - Betaflight 固件（`.hex`）
   - Betaflight 参数（`diff all` `.txt/.cfg`）
   - Bluejay 电调固件（`.hex`）
   - Bluejay 参数与开机音乐配置（`.json` 或在 **「⚙ 电调 Bluejay」** 标签页中手动编辑）
5. 点击 **「🚀 一键自动完成全部刷新与调参」**，等待流水线执行完毕并自动完成最终回读验证。

### 项目结构

```text
├── Cargo.toml                 # Crate 配置与依赖 (eframe, egui, serialport, rusb, rfd, serde)
└── src/
    ├── main.rs                # 程序入口与模块声明
    ├── types.rs               # 错误类型、核心数据模型与后台事件定义
    ├── firmware.rs            # Intel HEX (.hex) 与 Betaflight diff all 文件解析器
    ├── msp.rs                 # Betaflight MSP v1 通信客户端与 Bootloader / 4-Way 入口
    ├── cli.rs                 # Betaflight CLI diff all 流式写入引擎
    ├── dfu.rs                 # STM32/AT32 USB DFU (DfuSe) 与 USART AN3155 刷写器
    ├── fourway.rs             # 4-Way Interface 协议、MCU 规格表与 Bluejay EEPROM 读写
    ├── melody.rs              # Bluejay RTTTL 开机音乐编码器与内置预设
    ├── worker.rs              # 后台读取与一键全自动刷机流水线
    └── app/
        ├── mod.rs             # GUI 主状态机、字体/主题配置与事件轮询
        ├── chrome.rs          # 顶部栏、侧边导航、状态栏、硬件信息卡片与安全确认弹窗
        ├── tab_one_click.rs   # 一键全自动刷机标签页
        ├── tab_betaflight.rs  # Betaflight 飞控独立管理与 diff all 编辑器
        ├── tab_bluejay.rs     # Bluejay 电调参数与 RTTTL 开机音乐编辑器
        └── tab_console.rs     # 串口 / DFU / 4-Way 通信日志终端
```

---

## English

### Overview

**FPV Studio Flasher** is a native cross-platform desktop application written in Rust (`eframe` / `egui`) for Windows, macOS, and Linux. Designed for FPV drone builders and batch bench setups, it unifies **Betaflight flight controller flashing, CLI `diff all` provisioning, MSP 4-Way passthrough Bluejay ESC flashing, and ESC parameter / RTTTL startup melody configuration** into one automated workflow.

### Key Features

- **Flight Controller & ESC Inspection**
  - Reads Betaflight firmware version, board target, build timestamp (`MSP_BUILD_INFO`), MSP API version, and MCU UID over **MSP v1**.
  - Enters **MSP 4-Way Passthrough (`0x2F`/`0x2E`)** to probe every connected ESC, decoding MCU signature, firmware version, layout name, motor direction, tuning parameters, and custom melody status (supports Bluejay, BLHeli_S, and readback for AM32 / BLHeli_32).
- **Betaflight Firmware Flashing & CLI `diff all`**
  - Parses standard Intel HEX (`.hex`) images with line-by-line checksum verification and CRC32 calculation.
  - **Automated Bootloader Entry**: Sends `MSP_REBOOT` (ROM Bootloader) and enumerates **STM32 / AT32 USB DFU (DfuSe 1.1a)** devices, parses DfuSe flash sector descriptors for per-sector/page erase, respects `wTransferSize`, and verifies the start vector table via readback. Falls back to **STM32 USART Bootloader (AN3155, 8E1)** when applicable.
  - **Prompt-Driven CLI `diff all` Streaming**: Streams commands by waiting on the Betaflight `# ` CLI prompt, strips comments/blank lines and trailing `save` statements, allows live preview/editing in the UI, and automatically saves & reboots at the end.
- **Bluejay ESC Flashing, Tuning & Startup Melodies**
  - Detects SiLabs EFM8 MCUs (`EFM8BB10`, `EFM8BB21`, `EFM8BB51`) with accurate page sizes and EEPROM offsets.
  - **Brick-Prevention Safeguards**: Enforces strict bootloader boundary protection, optional **ESC Layout mismatch blocking**, and preserves existing calibration/metadata across flashes.
  - **Full Bluejay Tuning & JSON Profiles**: Configure per-ESC motor direction (Normal / Reversed / Bidirectional), min/max startup power, motor timing, demag compensation, RPM power slope, PWM dithering, beep/beacon strength, temperature protection, and export/import complete profiles as `.json`.
  - **RTTTL Startup Melody Editor**: Supports Keep Existing, Restore Default Beep, Shared RTTTL, and Per-ESC RTTTL (for 4-voice polyphonic chord startup melodies), complete with built-in presets, live syntax validation, and hex byte preview.
- **One-Click Pipeline & Safe Mock Mode**
  - Executes sequentially: `Port/DFU Check → Flash Betaflight → Reconnect & Apply diff all → 4-Way Flash Bluejay → Write ESC Params & Melody → Final Readback Verification`.
  - Includes a built-in **Mock Mode** to preview the UI and full pipeline without physical hardware connected.
  - Instant **English / 中文** language switching and **Dark / Light** theme toggle with automatic system CJK font loading.

### Platform & Driver Notes

- **Toolchain**: Rust `1.75+` (Edition 2021).
- **Windows**:
  - Standard USB VCP serial ports work out of the box.
  - For **USB DFU** flashing, install the **WinUSB** driver for `STM32 BOOTLOADER` (or `AT32 DFU`) using **ImpulseRC Driver Fixer** or **Zadig**.
- **Linux**:
  - Add your user to the serial port group (`dialout` or `uucp`):
    ```bash
    sudo usermod -aG dialout $USER
    ```
  - Configure `udev` rules for STM32/AT32 DFU USB IDs (`0483:df11`, `2e3c:df11`) to allow non-root access.
- **macOS**:
  - Works out of the box with no additional drivers required.

### Build & Run

```bash
# Build release binary
cargo build --release

# Run release binary
cargo run --release

# Run unit tests
cargo test
```

The compiled executable is placed at `target/release/fpv_flasher` (`target\release\fpv_flasher.exe` on Windows).

### Quick Start

1. **Safety First**: Always **remove all propellers** before connecting or flashing! Connect a LiPo battery (preferably with a smoke stopper) when reading or flashing ESCs, and keep your radio transmitter turned off.
2. Connect the flight controller via USB and click **Refresh** in the top bar to select the serial port (or connect directly in DFU mode).
3. Click **🔍 Read FC & ESC** to inspect the current Betaflight and ESC versions.
4. In the **⚡ One-Click Auto** tab, load and enable the desired steps:
   - Betaflight firmware (`.hex`)
   - Betaflight CLI settings (`diff all` `.txt/.cfg`)
   - Bluejay ESC firmware (`.hex`)
   - Bluejay parameters & melody profile (`.json`, or edit directly in the **⚙ Bluejay ESC** tab)
5. Click **🚀 Start One-Click Auto Flash** and wait for the pipeline and final verification readback to complete.

### Project Structure

```text
├── Cargo.toml                 # Crate manifest & dependencies (eframe, egui, serialport, rusb, rfd, serde)
└── src/
    ├── main.rs                # Application entry point & module declarations
    ├── types.rs               # Error types, domain models, and worker events
    ├── firmware.rs            # Intel HEX (.hex) & Betaflight diff all file parsers
    ├── msp.rs                 # Betaflight MSP v1 client, bootloader reboot & 4-Way entry
    ├── cli.rs                 # Prompt-driven Betaflight CLI diff all streaming engine
    ├── dfu.rs                 # STM32/AT32 USB DFU (DfuSe) & USART AN3155 flashers
    ├── fourway.rs             # 4-Way Interface protocol, MCU specs & Bluejay EEPROM helpers
    ├── melody.rs              # Bluejay RTTTL startup melody encoder & presets
    ├── worker.rs              # Background inspection & one-click auto-flash pipeline
    └── app/
        ├── mod.rs             # GUI state, font/theme setup, and event polling
        ├── chrome.rs          # Top bar, sidebar, status bar, hardware info cards & safety modal
        ├── tab_one_click.rs   # One-Click Auto Flash tab
        ├── tab_betaflight.rs  # Betaflight firmware & diff all editor tab
        ├── tab_bluejay.rs     # Bluejay parameters & RTTTL melody editor tab
        └── tab_console.rs     # Serial / DFU / 4-Way communication log console tab
```
