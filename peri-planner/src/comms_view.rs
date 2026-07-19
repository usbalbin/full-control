//! Comms tab: cards for SPI / I2C / USART / UART / LPUART / FDCAN / USB /
//! UCPD. Each card lists the signals this instance claims with a pin
//! dropdown per signal. Toggle checkboxes for optional signals (MISO, NSS,
//! SMBA, flow control, synchronous CK).

use eframe::egui;

use crate::g474::{CanId, I2cId, PeripheralKind, SpiId, UartId, UsartId};
use crate::pinout::{self, ChipVariant, Pin, Signal};
use crate::requirements::{Assignment, Design, RequirementSpec};

/// Editing actions returned from the view — the caller applies them
/// wrapped in `mutate()` so undo/redo records them.
pub enum CommsAction {
    SetSpec(usize, RequirementSpec),
    Remove(usize),
    SetPin(Signal, Pin),
    ClearPin(Signal),
}

pub fn show(
    ui: &mut egui::Ui,
    design: &Design,
    variant: ChipVariant,
    ledger: &crate::pin_ledger::PinLedger,
) -> Option<CommsAction> {
    let mut action: Option<CommsAction> = None;

    ui.horizontal(|ui| {
        ui.label(egui::RichText::new("Communication peripherals").strong());
        ui.label(egui::RichText::new("— add via the top palette; configure signals here").weak());
    });
    ui.separator();

    // Group the active requirements by peripheral kind so cards stack
    // tidily by family.
    let mut groups: Vec<(PeripheralKind, Vec<usize>)> = PeripheralKind::COMMS
        .iter()
        .map(|k| (*k, Vec::new()))
        .collect();
    for (i, spec) in design.requirements.iter().enumerate() {
        if let Some(kind) = comms_kind_of(spec)
            && let Some((_, list)) = groups.iter_mut().find(|(k, _)| *k == kind) {
                list.push(i);
            }
    }

    if groups.iter().all(|(_, list)| list.is_empty()) {
        ui.label(
            egui::RichText::new(
                "No comms peripherals yet. Add one from the top palette (SPI / I2C / USART / UART / FDCAN / USB / UCPD).",
            )
            .weak(),
        );
        return action;
    }

    egui::ScrollArea::vertical().show(ui, |ui| {
        for (kind, indices) in &groups {
            if indices.is_empty() { continue; }
            ui.collapsing(kind.label(), |ui| {
                ui.horizontal_wrapped(|ui| {
                    for &i in indices {
                        let card_w = 260.0;
                        ui.allocate_ui(egui::vec2(card_w, 0.0), |ui| {
                            ui.group(|ui| {
                                if let Some(a) = render_card(ui, design, variant, i, ledger) {
                                    action = Some(a);
                                }
                            });
                        });
                    }
                });
            });
        }
    });

    action
}

fn comms_kind_of(spec: &RequirementSpec) -> Option<PeripheralKind> {
    match spec {
        RequirementSpec::UseSpi { .. }    => Some(PeripheralKind::Spi),
        RequirementSpec::UseI2c { .. }    => Some(PeripheralKind::I2c),
        RequirementSpec::UseUsart { .. }  => Some(PeripheralKind::Usart),
        RequirementSpec::UseUart { .. }   => Some(PeripheralKind::Uart),
        RequirementSpec::UseLpuart { .. } => Some(PeripheralKind::Lpuart),
        RequirementSpec::UseCan { .. }    => Some(PeripheralKind::Can),
        RequirementSpec::UseUsb           => Some(PeripheralKind::Usb),
        RequirementSpec::UseUcpd { .. }   => Some(PeripheralKind::Ucpd),
        _ => None,
    }
}

fn render_card(
    ui: &mut egui::Ui,
    design: &Design,
    variant: ChipVariant,
    req_idx: usize,
    ledger: &crate::pin_ledger::PinLedger,
) -> Option<CommsAction> {
    let mut action: Option<CommsAction> = None;
    let spec = design.requirements[req_idx];
    ui.horizontal(|ui| {
        ui.label(egui::RichText::new(spec.name()).strong());
        if ui.small_button("✕").clicked() {
            action = Some(CommsAction::Remove(req_idx));
        }
    });

    // Spec-level controls: an instance picker (so EVERY instance the chip has is
    // reachable, not just the palette default) plus the optional-signal toggles.
    let mut new_spec: Option<RequirementSpec> = None;
    match spec {
        RequirementSpec::UseSpi { instance, needs_miso, needs_nss } => {
            let mut inst = instance;
            inst_combo(ui, req_idx, "SPI", SpiId::ALL, |x| x.number(), &mut inst);
            let mut m = needs_miso;
            let mut n = needs_nss;
            ui.checkbox(&mut m, "MISO");
            ui.checkbox(&mut n, "NSS");
            if inst != instance || (m, n) != (needs_miso, needs_nss) {
                new_spec = Some(RequirementSpec::UseSpi { instance: inst, needs_miso: m, needs_nss: n });
            }
        }
        RequirementSpec::UseI2c { instance, needs_smba } => {
            let mut inst = instance;
            inst_combo(ui, req_idx, "I2C", I2cId::ALL, |x| x.number(), &mut inst);
            let mut s = needs_smba;
            ui.checkbox(&mut s, "SMBA");
            if inst != instance || s != needs_smba {
                new_spec = Some(RequirementSpec::UseI2c { instance: inst, needs_smba: s });
            }
        }
        RequirementSpec::UseUsart { instance, flow_control, synchronous } => {
            let mut inst = instance;
            inst_combo(ui, req_idx, "USART", UsartId::ALL, |x| x.number(), &mut inst);
            let mut f = flow_control;
            let mut s = synchronous;
            ui.checkbox(&mut f, "CTS/RTS");
            ui.checkbox(&mut s, "CK (sync)");
            if inst != instance || (f, s) != (flow_control, synchronous) {
                new_spec = Some(RequirementSpec::UseUsart { instance: inst, flow_control: f, synchronous: s });
            }
        }
        RequirementSpec::UseUart { instance, flow_control } => {
            let mut inst = instance;
            inst_combo(ui, req_idx, "UART", UartId::ALL, |x| x.number(), &mut inst);
            let mut f = flow_control;
            ui.checkbox(&mut f, "CTS/RTS");
            if inst != instance || f != flow_control {
                new_spec = Some(RequirementSpec::UseUart { instance: inst, flow_control: f });
            }
        }
        RequirementSpec::UseLpuart { instance, flow_control } => {
            let mut f = flow_control;
            ui.checkbox(&mut f, "CTS/RTS");
            if f != flow_control {
                new_spec = Some(RequirementSpec::UseLpuart { instance, flow_control: f });
            }
        }
        RequirementSpec::UseCan { instance } => {
            let mut inst = instance;
            inst_combo(ui, req_idx, "FDCAN", CanId::ALL, |x| x.number(), &mut inst);
            if inst != instance {
                new_spec = Some(RequirementSpec::UseCan { instance: inst });
            }
        }
        _ => {}
    }
    if let Some(s) = new_spec {
        action = Some(CommsAction::SetSpec(req_idx, s));
    }

    // Per-signal pin-pickers for the signals this assignment actually claims.
    let signals: Vec<Signal> = signals_of(design.assignments.get(req_idx).and_then(|a| a.as_ref()));
    if signals.is_empty() {
        ui.label(egui::RichText::new("(not assigned)").weak());
        return action;
    }
    for sig in signals {
        if let Some(a) = render_pin_row(ui, design, variant, sig, ledger) {
            action = Some(a);
        }
    }
    action
}

/// Instance picker: a combo listing every instance of a peripheral kind (from its
/// typed `ALL`), so each is reachable — the palette only seeds one. Mutates `sel`.
fn inst_combo<T: Copy + PartialEq>(
    ui: &mut egui::Ui,
    req_idx: usize,
    prefix: &str,
    all: &[T],
    num: impl Fn(T) -> u8,
    sel: &mut T,
) {
    egui::ComboBox::from_id_salt((prefix, req_idx))
        .selected_text(format!("{prefix}{}", num(*sel)))
        .width(76.0)
        .show_ui(ui, |ui| {
            for &id in all {
                ui.selectable_value(sel, id, format!("{prefix}{}", num(id)));
            }
        });
}

fn signals_of(asn: Option<&Assignment>) -> Vec<Signal> {
    let Some(a) = asn else { return Vec::new(); };
    match a {
        Assignment::Spi { instance, needs_miso, needs_nss } => {
            let mut s = vec![Signal::SpiMosi(*instance), Signal::SpiSck(*instance)];
            if *needs_miso { s.push(Signal::SpiMiso(*instance)); }
            if *needs_nss  { s.push(Signal::SpiNss(*instance)); }
            s
        }
        Assignment::I2c { instance, needs_smba } => {
            let mut s = vec![Signal::I2cSda(*instance), Signal::I2cScl(*instance)];
            if *needs_smba { s.push(Signal::I2cSmba(*instance)); }
            s
        }
        Assignment::Usart { instance, flow_control, synchronous } => {
            let mut s = vec![Signal::UsartTx(*instance), Signal::UsartRx(*instance)];
            if *flow_control {
                s.push(Signal::UsartCts(*instance));
                s.push(Signal::UsartRts(*instance));
            }
            if *synchronous { s.push(Signal::UsartCk(*instance)); }
            s
        }
        Assignment::Uart { instance, flow_control } => {
            let mut s = vec![Signal::UartTx(*instance), Signal::UartRx(*instance)];
            if *flow_control {
                s.push(Signal::UartCts(*instance));
                s.push(Signal::UartRts(*instance));
            }
            s
        }
        Assignment::Lpuart { instance, flow_control } => {
            let mut s = vec![Signal::LpuartTx(*instance), Signal::LpuartRx(*instance)];
            if *flow_control {
                s.push(Signal::LpuartCts(*instance));
                s.push(Signal::LpuartRts(*instance));
            }
            s
        }
        Assignment::Can { instance } => {
            vec![Signal::CanTx(*instance), Signal::CanRx(*instance)]
        }
        Assignment::Usb => vec![Signal::UsbDp, Signal::UsbDm],
        Assignment::Ucpd { instance } => {
            vec![Signal::UcpdCc1(*instance), Signal::UcpdCc2(*instance)]
        }
        _ => Vec::new(),
    }
}

fn render_pin_row(
    ui: &mut egui::Ui,
    design: &Design,
    variant: ChipVariant,
    signal: Signal,
    ledger: &crate::pin_ledger::PinLedger,
) -> Option<CommsAction> {
    let mut action: Option<CommsAction> = None;
    let all_cands = pinout::pins_for(signal, variant);
    ui.horizontal(|ui| {
        ui.label(egui::RichText::new(format!("{:<14}", signal.name())).monospace());
        if all_cands.is_empty() {
            ui.colored_label(egui::Color32::from_rgb(220, 100, 100), "(no pin)");
            return;
        }
        if all_cands.len() == 1 {
            ui.label(all_cands[0].name());
            return;
        }
        let cands = design.pin_candidates(signal, variant);
        let current = design.pinned(signal);
        let label = current.map(|p| p.name()).unwrap_or_else(|| "(auto)".to_string());
        egui::ComboBox::from_id_salt(("comms-pin", signal))
            .width(110.0)
            .selected_text(label)
            .show_ui(ui, |ui| {
                if ui.selectable_label(current.is_none(), "(auto)").clicked() {
                    action = Some(CommsAction::ClearPin(signal));
                }
                for p in &all_cands {
                    // A pin the front-end planner committed (shared ledger) is off-limits
                    // here too; the own-design taken-set stays the `!cands` candidacy check.
                    let pid = crate::mcu_pinout::PinId { port: p.port, num: p.num };
                    let fe_owner = ledger
                        .owner_of(pid)
                        .filter(|o| o.source == crate::pin_ledger::Source::FrontEnd && Some(*p) != current)
                        .map(|o| o.label());
                    let taken_by_other =
                        fe_owner.is_some() || (!cands.contains(p) && Some(*p) != current);
                    let owner = fe_owner.or_else(|| {
                        taken_by_other
                            .then(|| design.occupant_of(*p))
                            .flatten()
                            .map(|o| format!("{}.{}", o.peripheral, o.role))
                    });
                    let label = match (&owner, taken_by_other) {
                        (Some(o), _) => format!("{} — used by {o}", p.name()),
                        (None, true) => format!("{} (taken)", p.name()),
                        (None, false) => p.name(),
                    };
                    if ui
                        .add_enabled(
                            !taken_by_other,
                            egui::Button::selectable(Some(*p) == current, label),
                        )
                        .clicked()
                    {
                        action = Some(CommsAction::SetPin(signal, *p));
                    }
                }
            });
    });
    action
}
