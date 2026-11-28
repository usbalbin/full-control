//! Peripheral-inventory view, descriptor-driven. Reads `McuDescriptor`
//! and renders a grouped overview — works for any MCU whose descriptor
//! is populated. Used today as the H523 landing view; later slices can
//! promote it to a top-level tab on G474 too.

use eframe::egui;

use crate::mcu::{McuDescriptor, TimerKind};

pub fn show(ui: &mut egui::Ui, mcu: &McuDescriptor) {
    egui::ScrollArea::vertical().show(ui, |ui| {
        ui.heading(format!("{} — peripheral inventory", mcu.name));
        ui.separator();

        ui.columns(2, |cols| {
            render_analog(&mut cols[0], mcu);
            render_timers(&mut cols[0], mcu);
            render_comms(&mut cols[1], mcu);
            render_fabric(&mut cols[1], mcu);
        });
        render_comp_routing(ui, mcu);
        render_triggers(ui, mcu);
    });
}

/// Per-comparator and per-op-amp analog routing from the chip fabric: input pins,
/// DAC thresholds, HRTIM EEV/FLT destinations. Hidden when no fabric is modeled.
fn render_comp_routing(ui: &mut egui::Ui, mcu: &McuDescriptor) {
    let Some(fab) = mcu.fabric else { return };
    if mcu.comps.is_empty() {
        return;
    }
    let pins_of = |peri: &str, prefix: &str| -> String {
        let Some(p) = mcu.raw.peripherals.iter().find(|p| p.name == peri) else {
            return String::new();
        };
        let v: Vec<String> = p
            .pins
            .iter()
            .filter(|x| x.signal.starts_with(prefix))
            .map(|x| format!("{} ({})", x.pin, x.signal))
            .collect();
        v.join(", ")
    };
    let join = |v: Vec<String>| {
        if v.is_empty() {
            "—".to_string()
        } else {
            v.join(", ")
        }
    };
    ui.group(|ui| {
        ui.label(egui::RichText::new("Comparator routing").strong());
        egui::Grid::new("comp_routing")
            .striped(true)
            .show(ui, |ui| {
                for h in ["", "IN+ pins", "IN− pins", "IN+ / IN− internal", "→ HRTIM"] {
                    ui.label(egui::RichText::new(h).weak());
                }
                ui.end_row();
                for c in &mcu.comps {
                    let n = c.number;
                    let peri = format!("COMP{n}");
                    ui.label(&peri);
                    ui.label(pins_of(&peri, "INP"));
                    ui.label(pins_of(&peri, "INM"));
                    let mut internal: Vec<String> = fab
                        .opamps_for_comp(n)
                        .iter()
                        .map(|o| format!("+OPAMP{o}"))
                        .collect();
                    internal.extend(fab.dac_threshold_sources_for_comp(n).iter().map(
                        |&(d, ch)| {
                            let dac = mcu.dacs.iter().find(|x| x.number == d);
                            match dac {
                                Some(x) if x.channels > 1 => format!("−DAC{d}_CH{ch}"),
                                _ => format!("−DAC{d}"),
                            }
                        },
                    ));
                    ui.label(join(internal));
                    let mut out: Vec<String> = fab
                        .eevs_for_comp(n)
                        .iter()
                        .map(|e| format!("EEV{e}"))
                        .collect();
                    out.extend(fab.flts_for_comp(n).iter().map(|f| format!("FLT{f}")));
                    ui.label(join(out));
                    ui.end_row();
                }
            });
        for o in &mcu.opamps {
            let n = o.number;
            let mut dst: Vec<String> = fab
                .opamp_to_comp
                .iter()
                .filter(|&&(op, _)| op == n)
                .map(|&(_, c)| format!("COMP{c}"))
                .collect();
            dst.extend(
                fab.opamp_to_adc
                    .iter()
                    .filter(|&&(op, _, _)| op == n)
                    .map(|&(_, a, ch)| format!("ADC{a}_IN{ch}")),
            );
            if dst.is_empty() {
                continue;
            }
            let dac_in: Vec<String> = fab
                .dac_to_opamp
                .iter()
                .filter(|&&(_, op)| op == n)
                .map(|&(d, _)| format!(" (IN+ ← DAC{d})"))
                .collect();
            ui.label(format!("OPAMP{n}{} → {}", dac_in.concat(), dst.join(", ")));
        }
    });
}

/// What can start an ADC conversion / step the DAC — interpreted live from the
/// descriptor's raw trigger routing (data-driven, so it works for every extracted
/// family, not just G474). Hidden entirely when the part carries no trigger data.
fn render_triggers(ui: &mut egui::Ui, mcu: &McuDescriptor) {
    use crate::triggers::{routes, TriggerTarget};
    // Families whose metapac drops triggers (C5) supply them via the fabric,
    // extracted from CubeMX2; the rich families carry them in `raw` and add nothing.
    let supplement = mcu.fabric.map(|f| f.adc_dac_triggers).unwrap_or(&[]);
    let all = routes(mcu.raw, supplement);
    if all.is_empty() {
        return;
    }
    ui.group(|ui| {
        ui.label(egui::RichText::new("Trigger routing").strong());
        ui.label(
            egui::RichText::new(
                "Which event can start a conversion / step the DAC — hover a source for its exact events.",
            )
            .weak()
            .small(),
        );
        render_trigger_group(ui, "ADC conversion", &all, TriggerTarget::is_adc);
        render_trigger_group(ui, "DAC", &all, TriggerTarget::is_dac);
    });
}

fn render_trigger_group(
    ui: &mut egui::Ui,
    label: &str,
    all: &[crate::triggers::TriggerRoute],
    want: fn(crate::triggers::TriggerTarget) -> bool,
) {
    use std::collections::{BTreeMap, BTreeSet};
    let mut by_peri: BTreeMap<&str, BTreeSet<&str>> = BTreeMap::new();
    for r in all.iter().filter(|r| want(r.target)) {
        by_peri.entry(r.source_peripheral).or_default().insert(r.source);
    }
    if by_peri.is_empty() {
        return;
    }
    ui.horizontal_wrapped(|ui| {
        ui.label(egui::RichText::new(format!("  {label} ←")).weak());
        for (peri, events) in &by_peri {
            let detail = events.iter().copied().collect::<Vec<_>>().join("\n");
            ui.label(*peri).on_hover_text(detail);
        }
    });
}

fn render_analog(ui: &mut egui::Ui, mcu: &McuDescriptor) {
    ui.group(|ui| {
        ui.label(egui::RichText::new("Analog").strong());
        if mcu.adcs.is_empty() {
            ui.label("ADC: (none)");
        } else {
            let names: Vec<String> = mcu.adcs.iter().map(|a| format!("ADC{}", a.number)).collect();
            ui.label(format!("ADC: {}", names.join(", ")));
            // Fast-channel rule is uniform across instances on supported MCUs.
            if let Some(first) = mcu.adcs.first()
                && !first.fast_channels.is_empty() {
                    let chs: Vec<String> = first.fast_channels.iter().map(u8::to_string).collect();
                    ui.label(egui::RichText::new(format!("  fast channels: IN{}", chs.join(", IN"))).weak());
                }
        }
        if mcu.dacs.is_empty() {
            ui.label("DAC: (none)");
        } else {
            let names: Vec<String> = mcu.dacs.iter().map(|d| {
                let suffix = if d.fast { " (fast S&H)" } else { "" };
                format!("DAC{} ×{}{}", d.number, d.channels, suffix)
            }).collect();
            ui.label(format!("DAC: {}", names.join(", ")));
        }
        let comp_label = if mcu.comps.is_empty() {
            "COMP: (none)".to_string()
        } else {
            let names: Vec<String> = mcu.comps.iter().map(|c| format!("COMP{}", c.number)).collect();
            format!("COMP: {}", names.join(", "))
        };
        ui.label(comp_label);
        let op_label = if mcu.opamps.is_empty() {
            "OPAMP: (none)".to_string()
        } else {
            let names: Vec<String> = mcu.opamps.iter().map(|o| format!("OPAMP{}", o.number)).collect();
            format!("OPAMP: {}", names.join(", "))
        };
        ui.label(op_label);
    });
}

fn render_timers(ui: &mut egui::Ui, mcu: &McuDescriptor) {
    ui.group(|ui| {
        ui.label(egui::RichText::new("Timers").strong());
        for &kind in &[TimerKind::Advanced, TimerKind::General32, TimerKind::General16,
                       TimerKind::Basic, TimerKind::LowPower] {
            let group: Vec<&_> = mcu.timers.iter().filter(|t| t.kind == kind).collect();
            if group.is_empty() { continue; }
            let label = match kind {
                TimerKind::Advanced  => "Advanced",
                TimerKind::General32 => "GP 32-bit",
                TimerKind::General16 => "GP 16-bit",
                TimerKind::Basic     => "Basic",
                TimerKind::LowPower  => "Low-power",
            };
            let names: Vec<String> = group.iter().map(|t| match t.kind {
                TimerKind::LowPower => format!("LPTIM{}", t.number),
                _ => format!("TIM{}", t.number),
            }).collect();
            ui.label(format!("  {}: {}", label, names.join(", ")));
        }
    });
}

fn render_comms(ui: &mut egui::Ui, mcu: &McuDescriptor) {
    ui.group(|ui| {
        ui.label(egui::RichText::new("Communications").strong());
        let c = &mcu.comms;
        list(ui, "SPI",    &c.spi,    "SPI");
        list(ui, "I2C",    &c.i2c,    "I2C");
        list(ui, "I3C",    &c.i3c,    "I3C");
        list(ui, "USART",  &c.usart,  "USART");
        list(ui, "UART",   &c.uart,   "UART");
        list(ui, "LPUART", &c.lpuart, "LPUART");
        list(ui, "FDCAN",  &c.fdcan,  "FDCAN");
        list(ui, "UCPD",   &c.ucpd,   "UCPD");
        if c.has_usb { ui.label("  USB"); }
        match c.octospi {
            0 => {}
            1 => { ui.label("  OCTOSPI1"); }
            n => { ui.label(format!("  OCTOSPI ×{}", n)); }
        }
        if c.has_sdmmc { ui.label("  SDMMC1"); }
        if c.has_fmc { ui.label("  FMC"); }
        if c.has_hdmi_cec { ui.label("  HDMI-CEC"); }
    });
}

fn list(ui: &mut egui::Ui, label: &str, instances: &[u8], prefix: &str) {
    if instances.is_empty() { return; }
    let names: Vec<String> = instances.iter().map(|n| format!("{}{}", prefix, n)).collect();
    ui.label(format!("  {}: {}", label, names.join(", ")));
}

fn render_fabric(ui: &mut egui::Ui, mcu: &McuDescriptor) {
    ui.group(|ui| {
        ui.label(egui::RichText::new("Power fabric").strong());
        match mcu.hrtim {
            None => {
                ui.label("  HRTIM: (not present on this MCU)");
            }
            Some(h) => {
                ui.label(format!(
                    "  HRTIM: {} sub-timers, {} EEV, {} FLT, {} ADC triggers",
                    h.sub_timer_count, h.eev_count, h.flt_count, h.adc_trigger_count,
                ));
            }
        }
        if mcu.edges.is_empty() {
            ui.label("  Inter-peripheral routing: (none)");
        } else {
            let dac_to_comp = mcu.edges.iter()
                .filter(|e| matches!(e.kind, crate::mcu::EdgeKind::DacToComp))
                .count();
            ui.label(format!("  DAC→COMP analog routes: {}", dac_to_comp));
        }
    });
}

#[cfg(test)]
mod tests {
    use crate::mcu::Package;

    /// The inventory (incl. comparator routing) renders headless for every part.
    #[test]
    fn renders_every_compiled_part() {
        let ctx = eframe::egui::Context::default();
        for &pkg in Package::ALL {
            let _ = ctx.run(Default::default(), |ctx| {
                eframe::egui::CentralPanel::default()
                    .show(ctx, |ui| super::show(ui, pkg.descriptor()));
            });
        }
    }
}
