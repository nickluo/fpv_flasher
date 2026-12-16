use crate::types::{BluejayMelodyConfig, BluejayMelodyMode, FlasherError, Result};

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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rtttl_accepts_high_bpm_and_low_default_octave() {
        let rtttl = "Melody:b=960,o=2,d=4:8c4,8g3,8c4,8e4,8g4,8c5,8g4,16g#3.,8c4,8d#4,8g#4,8d#4,8g#4,8c5,8d#5,8g#5,8d#5,8d4,8f4,8a#4,8f4,8a#4,8d5,8f5,8d5,8f5,8a#5,8f5";
        let enc = encode_rtttl_to_bluejay(rtttl, 4).expect("valid high-BPM RTTTL should parse");
        assert_eq!(enc.name, "Melody");
        assert_eq!(enc.bpm, 960);
        assert_eq!(enc.note_count, 28);
        assert_eq!(enc.pair_count, 28);
        assert!(!enc.truncated);
        assert_eq!(&enc.bytes[0..4], &[0x03, 0xC0, 2, 4]);
        assert_eq!(enc.bytes[4], 8);
        assert_eq!(enc.bytes[5], 138);
        assert_eq!(enc.bytes[4 + 7 * 2], 5);
        assert_eq!(enc.bytes[4 + 7 * 2 + 1], 179);

        let edge = encode_rtttl_to_bluejay("Test:d=4,o=5,b=120:1p,4d#.6,8c..5", 0)
            .expect("dotted and long pause RTTTL should parse");
        assert_eq!(edge.note_count, 3);
        assert!(edge.pair_count >= 10);
    }
}
