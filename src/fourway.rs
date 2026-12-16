use serialport::{ClearBuffer, SerialPort};
use std::thread;
use std::time::{Duration, Instant};

use crate::melody::encode_rtttl_to_bluejay;
use crate::types::{BluejayMelodyMode, BluejayParams, EscInfo, FlasherError, Result};

// ============================================================================
// 4-Way Interface (4WIF) 协议与 Bluejay 电调刷写/参数管理器
// ============================================================================

pub const FOURWAY_LOCAL_ESC: u8 = 0x2F;
const FOURWAY_REMOTE_ESC: u8 = 0x2E;

#[allow(dead_code)]
const CMD_INTERFACE_TEST_ALIVE: u8 = 0x30;
pub const CMD_INTERFACE_EXIT: u8 = 0x34;
const CMD_DEVICE_RESET: u8 = 0x35;
const CMD_DEVICE_INIT_FLASH: u8 = 0x37;
const CMD_DEVICE_PAGE_ERASE: u8 = 0x39;
const CMD_DEVICE_READ: u8 = 0x3A;
const CMD_DEVICE_WRITE: u8 = 0x3B;

pub const FOURWAY_MODE_SILABS_C2: u8 = 0;
pub const FOURWAY_MODE_SILABS_BLB: u8 = 1;
pub const FOURWAY_MODE_ATMEL_BLB: u8 = 2;
pub const FOURWAY_MODE_ATMEL_SK: u8 = 3;
pub const FOURWAY_MODE_ARM_BLB: u8 = 4;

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

    #[allow(dead_code)]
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
    #[allow(dead_code)]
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
    #[allow(dead_code)]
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
    #[allow(dead_code)]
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::types::{DemagCompensation, MotorDirection, MotorTiming};
    use serialport::{DataBits, FlowControl, Parity, StopBits};
    use std::collections::VecDeque;
    use std::io::{self, Read, Write};

    struct MockFourWayPort {
        rx: VecDeque<u8>,
        init_failures_left: usize,
        timeout: Duration,
    }

    impl MockFourWayPort {
        fn new(init_failures: usize) -> Self {
            Self {
                rx: VecDeque::new(),
                init_failures_left: init_failures,
                timeout: Duration::from_millis(50),
            }
        }

        fn push_fourway_reply(&mut self, cmd: u8, addr: u16, params: &[u8], ack: u8) {
            let param_len_byte: u8 = if params.len() == 256 {
                0
            } else {
                params.len() as u8
            };
            let mut pkt = Vec::with_capacity(6 + params.len());
            pkt.push(FOURWAY_REMOTE_ESC);
            pkt.push(cmd);
            pkt.push((addr >> 8) as u8);
            pkt.push((addr & 0xFF) as u8);
            pkt.push(param_len_byte);
            pkt.extend_from_slice(params);
            pkt.push(ack);
            let crc = crc16_xmodem(&pkt);
            pkt.push((crc >> 8) as u8);
            pkt.push((crc & 0xFF) as u8);
            self.rx.extend(pkt);
        }
    }

    impl Read for MockFourWayPort {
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

    impl Write for MockFourWayPort {
        fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
            if buf.len() >= 7 && buf[0] == FOURWAY_LOCAL_ESC {
                let cmd = buf[1];
                let addr = ((buf[2] as u16) << 8) | (buf[3] as u16);
                match cmd {
                    CMD_DEVICE_INIT_FLASH => {
                        if self.init_failures_left > 0 {
                            self.init_failures_left -= 1;
                            self.push_fourway_reply(cmd, addr, &[0, 0, 0, 0], ACK_D_GENERAL_ERROR);
                        } else {
                            self.push_fourway_reply(cmd, addr, &[0xB2, 0xE8, 0x01, 0x01], ACK_OK);
                        }
                    }
                    _ => self.push_fourway_reply(cmd, addr, &[0x00], ACK_OK),
                }
            }
            Ok(buf.len())
        }

        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }

    impl SerialPort for MockFourWayPort {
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
        fn set_timeout(&mut self, timeout: Duration) -> serialport::Result<()> {
            self.timeout = timeout;
            Ok(())
        }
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

    #[test]
    fn init_esc_retries_after_ack_0x0f_and_succeeds() {
        let mut port = MockFourWayPort::new(2);
        let mut fwif = FourWayInterface::new(&mut port);
        let (sig, pin, mode) = fwif
            .init_esc_with_retry(0, 4, Duration::from_millis(1))
            .expect("should succeed after transient ACK=0x0F");
        assert_eq!(sig, 0xE8B2);
        assert_eq!(pin, 0x01);
        assert_eq!(mode, FOURWAY_MODE_SILABS_BLB);
    }

    #[test]
    fn mcu_spec_selects_correct_eeprom_offsets() {
        let bb21 = EscMcuSpec::from_init(0xE8B2, FOURWAY_MODE_SILABS_BLB);
        assert_eq!(bb21.eeprom_offset, 0x1A00);
        assert_eq!(bb21.bootloader_addr, 0x1C00);
        assert!(bb21.is_silabs);

        let bb51 = EscMcuSpec::from_init(0xE8B5, FOURWAY_MODE_SILABS_BLB);
        assert_eq!(bb51.eeprom_offset, 0x3000);
        assert_eq!(bb51.erase_page_multiplier, 4);
        assert_eq!(bb51.bootloader_addr, 0xF000);

        let arm = EscMcuSpec::from_init(0x1F32, FOURWAY_MODE_ARM_BLB);
        assert_eq!(arm.eeprom_offset, 0xF800);
        assert!(arm.is_arm);
        assert!(!arm.is_silabs);
    }

    #[test]
    fn decode_and_patch_bluejay_eeprom_use_correct_offsets() {
        let mut params = BluejayParams::default();
        params.motor_directions[0] = MotorDirection::BidirectionalReversed;
        params.startup_power_min = 104;
        params.startup_power_max = 118;
        params.pwm_dithering = 4;
        params.rpm_power_slope = 8;
        params.motor_timing = MotorTiming::High;
        params.demag_compensation = DemagCompensation::High;
        params.temp_protection = 6;
        params.brake_on_stop = true;

        let mut base = vec![0xFFu8; 512];
        base[0] = 0;
        base[1] = 21;
        base[2] = 33;
        base[0x40..0x46].copy_from_slice(b"J-H-30");
        base[0x60..0x67].copy_from_slice(b"Bluejay");

        let patched = patch_bluejay_eeprom(&base, 0, &params).unwrap();
        assert_eq!(patched[0x04], 104);
        assert_eq!(patched[0x06], 4);
        assert_eq!(patched[0x07], 118);
        assert_eq!(patched[0x09], 8);
        assert_eq!(patched[0x0B], 4);
        assert_eq!(patched[0x0D], 0x55);
        assert_eq!(patched[0x0E], 0xAA);
        assert_eq!(patched[0x15], 5);
        assert_eq!(patched[0x1F], 3);
        assert_eq!(patched[0x23], 6);
        assert_eq!(patched[0x27], 1);

        let info = decode_esc_eeprom(0, 0xE8B2, FOURWAY_MODE_SILABS_BLB, &patched[..256]);
        assert_eq!(info.startup_power_min, 104);
        assert_eq!(info.startup_power_max, 118);
        assert_eq!(info.motor_direction, 4);
        assert_eq!(info.timing, 5);
        assert_eq!(info.demag, 3);
        assert_eq!(info.temp_prot, 6);
        assert_eq!(info.layout_name, "J-H-30");
        assert!(!info.has_custom_melody);
    }
}
