use chrono::Local;
use eframe::egui;
use serialport::{ClearBuffer, SerialPortType};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::Sender;
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use crate::cli::apply_betaflight_diff_all;
use crate::dfu::{detect_dfu_device_info, flash_betaflight_serial_an3155, flash_betaflight_usb_dfu};
use crate::fourway::{
    decode_esc_by_spec, decode_esc_eeprom, patch_bluejay_eeprom, EscMcuSpec, FourWayInterface,
    FOURWAY_MODE_SILABS_BLB,
};
use crate::melody::validate_melody_config;
use crate::msp::MspClient;
use crate::types::{
    AutoFlashJob, BfFlashMethod, BluejayMelodyMode, EscInfo, FcInfo, FlasherError, LogLevel,
    Result, StepState, WorkerEvent,
};

// ============================================================================
// 后台工作线程指令与事件通信机制
// ============================================================================

/// 智能等待飞控重启后 USB 串口重新枚举出现
pub fn wait_for_serial_reconnect(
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
pub fn run_read_all_info(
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
pub fn run_auto_flash_pipeline(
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
                        BluejayMelodyMode::DefaultBeep | BluejayMelodyMode::KeepExisting => false,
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
                        match wait_for_serial_reconnect(
                            &active_port,
                            Duration::from_secs(15),
                            &cancel,
                            &log,
                        ) {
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
                let (sig, _input_pin, mode) =
                    match fwif.init_esc_with_retry(idx, 5, Duration::from_millis(250)) {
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
                let eeprom_erase_page = ((spec.eeprom_offset as usize / spec.page_size) as u8)
                    .saturating_mul(spec.erase_page_multiplier);
                if let Err(e) = fwif.page_erase_protected(eeprom_erase_page, spec.bootloader_addr) {
                    let _ = fwif.exit();
                    set_step("esc_fw", StepState::Failed, &e.0);
                    emit(WorkerEvent::Finished {
                        ok: false,
                        summary: format!("ESC {} 擦除 EEPROM 页失败: {}", idx + 1, e),
                    });
                    return;
                }
                if let Err(e) = fwif.write_flash_protected(
                    spec.eeprom_offset,
                    &merged_eeprom,
                    spec.bootloader_addr,
                ) {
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
                let (sig, _input_pin, mode) =
                    match fwif.init_esc_with_retry(idx, 5, Duration::from_millis(250)) {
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

                let eeprom_erase_page = ((spec.eeprom_offset as usize / spec.page_size) as u8)
                    .saturating_mul(spec.erase_page_multiplier);
                if let Err(e) = fwif.page_erase_protected(eeprom_erase_page, spec.bootloader_addr) {
                    let _ = fwif.exit();
                    set_step("esc_params", StepState::Failed, &e.0);
                    emit(WorkerEvent::Finished {
                        ok: false,
                        summary: format!("ESC {} 擦除 EEPROM 页失败: {}", idx + 1, e),
                    });
                    return;
                }
                if let Err(e) = fwif.write_flash_protected(
                    spec.eeprom_offset,
                    &patched,
                    spec.bootloader_addr,
                ) {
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
