use serialport::{ClearBuffer, DataBits, Parity, SerialPort, StopBits};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use crate::firmware::LoadedFirmware;
use crate::types::{FlasherError, LogLevel, Result};

// ============================================================================
// Betaflight 固件刷写器: (A) STM32/AT32 USB DFU (DfuSe)  (B) STM32 AN3155 串口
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
                            if let Some(region) =
                                parse_dfuse_memory_descriptor(&region_str, desc.setting_number())
                            {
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
            if is_erase
                && state == 4
                && attempt >= 1
                && (poll_ms >= 500 || start.elapsed() >= Duration::from_millis(2500))
            {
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
        log(
            LogLevel::Success,
            "DFU: Flash 扇区擦除完成，开始写入 Betaflight 固件...".into(),
        );
    } else {
        log(
            LogLevel::Info,
            "DFU: 正在执行飞控全片 Flash 擦除 (Mass Erase)...".into(),
        );
        progress(0.05);
        handle.write_control(req_out, DFU_DNLOAD, 0, 0, &[0x41], erase_timeout)?;
        wait_dnload_idle(&handle, true)?;
        log(
            LogLevel::Success,
            "DFU: Flash 擦除完成，开始写入 Betaflight 固件...".into(),
        );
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
    log(
        LogLevel::Info,
        "DFU: 写入校验通过，正在退出 DFU 并重启飞控...".into(),
    );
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
    log(
        LogLevel::Info,
        format!("AN3155: 正在通过串口 {} (8E1) 同步 STM32 Bootloader...", port_name),
    );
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_dfuse_memory_descriptor_parses_f405_and_at32() {
        let f405 = "@Internal Flash  /0x08000000/04*016Kg,01*064Kg,07*128Kg";
        let region = parse_dfuse_memory_descriptor(f405, 0).expect("STM32F405 descriptor should parse");
        assert_eq!(region.name, "Internal Flash");
        assert_eq!(region.start_address, 0x0800_0000);
        assert_eq!(region.total_size, 1024 * 1024);
        assert_eq!(region.sectors.len(), 3);
        assert_eq!(region.sectors[0].num_pages, 4);
        assert_eq!(region.sectors[0].page_size, 16 * 1024);
        assert_eq!(region.sectors[1].start_address, 0x0801_0000);
        assert_eq!(region.sectors[1].page_size, 64 * 1024);
        assert_eq!(region.sectors[2].start_address, 0x0802_0000);
        assert_eq!(region.sectors[2].num_pages, 7);
        assert_eq!(region.sectors[2].page_size, 128 * 1024);

        let at32 = "@Internal Flash   /0x08000000/512*2Kg";
        let at_region = parse_dfuse_memory_descriptor(at32, 0).expect("AT32 descriptor should parse");
        assert_eq!(at_region.total_size, 1024 * 1024);
        assert_eq!(at_region.sectors[0].num_pages, 512);
        assert_eq!(at_region.sectors[0].page_size, 2048);
    }
}
