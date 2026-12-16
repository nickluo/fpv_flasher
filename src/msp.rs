use serialport::{ClearBuffer, SerialPort};
use std::thread;
use std::time::{Duration, Instant};

use crate::fourway::{CMD_INTERFACE_EXIT, FOURWAY_LOCAL_ESC};
use crate::types::{FcInfo, FlasherError, Result};

// ============================================================================
// MSP v1 协议客户端 (Betaflight 飞控通信与 4-Way 透传入口)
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

const MSP_REBOOT_MODE_BOOTLOADER_ROM: u8 = 1;
const MSP_REBOOT_MODE_BOOTLOADER_FLASH: u8 = 4;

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
                thread::sleep(Duration::from_millis(80));
                Ok(())
            }
            Err(e) if e.0.contains("$M!") => {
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
                let exit_frame = [
                    FOURWAY_LOCAL_ESC,
                    CMD_INTERFACE_EXIT,
                    0x00,
                    0x00,
                    0x01,
                    0x00,
                    0x4D,
                    0x45,
                ];
                let _ = self.port.write_all(&exit_frame);
                let _ = self.port.flush();
                thread::sleep(Duration::from_millis(180));
                let _ = self.port.clear(ClearBuffer::Input);

                if self
                    .send_request(MSP_REBOOT, &[MSP_REBOOT_MODE_BOOTLOADER_ROM])
                    .is_ok()
                {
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

                // 尝试 CLI `bl rom` 命令（若飞控正处于 CLI 模式）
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

#[cfg(test)]
mod tests {
    use super::*;
    use serialport::{DataBits, FlowControl, Parity, StopBits};
    use std::collections::VecDeque;
    use std::io::{self, Read, Write};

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
    fn parse_msp_build_info_strips_trailing_binary_build_options() {
        let mut raw = Vec::from(&b"Dec  8 202610:44:557434fc3"[..]);
        raw.extend_from_slice(&[0x01, 0x10, 0x02, 0x10, 0x03, 0x10, 0x26, 0x40]);
        assert_eq!(parse_msp_build_info(&raw), "Dec  8 2026 10:44:55 (7434fc3)");

        let legacy = b"Sep 14 202412:30:00";
        assert_eq!(parse_msp_build_info(legacy), "Sep 14 2024 12:30:00");
    }
}
