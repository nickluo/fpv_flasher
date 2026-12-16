use std::collections::BTreeMap;
use std::fs;
use std::path::PathBuf;

use crate::types::{FlasherError, Result};

// ============================================================================
// Intel HEX (.hex) 解析器 — 兼容 Betaflight 与 Bluejay 固件
// ============================================================================

#[derive(Debug, Clone)]
pub struct HexSegment {
    pub start_addr: u32,
    pub data: Vec<u8>,
}

#[derive(Debug, Clone)]
pub struct LoadedFirmware {
    #[allow(dead_code)]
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
        let _ = eof_seen;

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

        let version_hint = file_name
            .trim_end_matches(".hex")
            .trim_end_matches(".HEX")
            .to_string();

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
// Betaflight CLI `diff all` 参数文件解析器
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
