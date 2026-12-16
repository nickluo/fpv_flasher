use serialport::{ClearBuffer, SerialPort};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use crate::firmware::LoadedDiffAll;
use crate::types::{FlasherError, LogLevel, Result};

// ============================================================================
// Betaflight CLI 批处理引擎 (`diff all` 自动写入与校验)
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

#[cfg(test)]
mod tests {
    use super::*;
    use serialport::{DataBits, FlowControl, Parity, StopBits};
    use std::collections::VecDeque;
    use std::io::{self, Read, Write};
    use std::path::PathBuf;
    use std::sync::Mutex;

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
        let logs = Arc::new(Mutex::new(Vec::<(LogLevel, String)>::new()));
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
        assert_eq!(port.sent_lines.len(), 161);
        let captured = logs.lock().unwrap();
        assert!(captured.iter().any(|(l, m)| *l == LogLevel::Warn && m.contains("set bad_cmd = 1")));
    }
}
