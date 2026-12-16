use eframe::egui;

use crate::melody::{encode_rtttl_to_bluejay, MELODY_PRESETS};
use crate::types::{BluejayMelodyMode, DemagCompensation, MotorDirection, MotorTiming};

use super::FpvFlasherApp;

impl FpvFlasherApp {
    /// 标签页 3：Bluejay 电调固件与参数精细调校面板
    pub(super) fn render_bluejay_tab(&mut self, ui: &mut egui::Ui, ctx: &egui::Context) {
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
                ui.label(
                    egui::RichText::new(self.t("尚未载入 Bluejay 电调固件", "No Bluejay firmware loaded"))
                        .weak(),
                );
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
            ui.label(
                egui::RichText::new(self.t("各电调独立电机转向 (Motor Direction):", "Per-ESC Motor Direction:"))
                    .strong(),
            );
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
}
