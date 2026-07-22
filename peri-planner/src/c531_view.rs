//! STM32C531 "Converter" tab: edit a list of timer-PWM converter legs.
//!
//! This is the C531 analogue of the G474 power-fabric/timers tabs, but built on
//! the parallel `C531Design` model rather than the HRTIM-shaped `Design`. Each
//! leg is one advanced-control timer (TIM1/TIM8) driving a PWM/half-bridge stage
//! with optional hardware over-current trip (COMP -> timer break) and ADC sense.
//!
//! Every cross-peripheral dropdown is driven by the chip *fabric*
//! (`ChipFabric::comps_for_tim_break` / `dac_threshold_sources_for_comp`): only
//! comparators that can physically reach the chosen timer's break input appear,
//! and only DAC channels that can set that comparator's threshold. The validator
//! (`C531Design::validate`) is the backstop — the problems panel surfaces any
//! combination the UI can't prevent (e.g. a leftover comp after a timer swap)
//! plus cross-leg resource conflicts.

use eframe::egui;

use crate::c531_design::{
    comp_from_num, comp_num, dac_from_inst_ch, C531Design, ConverterLeg, Ocp, OcpFold, OcpSense,
    Problem,
};
use crate::g474::{AdcInstance, CompId, DacId, TimId};
use crate::mcu::Package;

pub enum ConverterAction {
    AddLeg,
    RemoveLeg(usize),
    /// Replace leg `usize` wholesale with an edited copy (mirrors the
    /// timers-tab "rebuild the spec and diff" pattern).
    SetLeg(usize, ConverterLeg),
    /// Auto-allocate every leg's OCP route + ADC-sense channel to a conflict-free,
    /// fabric-valid assignment (the non-HRTIM solver).
    AutoAssign,
    /// Pin a converter GPIO signal to a specific pad (overrides auto-placement).
    LockPin(crate::pinout::Signal, crate::pinout::Pin),
    /// Revert a signal's pin to auto-placement.
    ClearPin(crate::pinout::Signal),
}

/// Descriptor timer-`number` -> `TimId`. Only the ids the model understands.
fn tim_from_num(n: u8) -> Option<TimId> {
    TimId::ALL.iter().copied().find(|t| t.number() == n)
}

/// Descriptor ADC-`number` -> the `AdcInstance` enum the model stores.
fn adc_from_num(n: u8) -> Option<AdcInstance> {
    AdcInstance::ALL.iter().copied().find(|a| a.number() == n)
}

pub fn show(
    ui: &mut egui::Ui,
    design: &C531Design,
    package: Package,
    status: Option<&str>,
    ledger: &crate::pin_ledger::PinLedger,
) -> Option<ConverterAction> {
    let mut action: Option<ConverterAction> = None;
    let descriptor = package.descriptor();

    ui.horizontal(|ui| {
        ui.label(egui::RichText::new(format!("{} — timer-PWM converter", descriptor.name)).strong());
        ui.label(
            egui::RichText::new("— advanced-timer legs with COMP→break hardware OCP").weak(),
        );
    });
    if let Some(msg) = status {
        ui.colored_label(egui::Color32::from_rgb(210, 180, 80), msg);
    }
    ui.separator();

    // Problems panel first, so the user sees realizability at a glance.
    let problems = design.validate(package);
    if problems.is_empty() {
        ui.colored_label(
            egui::Color32::from_rgb(100, 200, 120),
            if design.legs.is_empty() {
                "No legs yet — add one below."
            } else {
                "OK — every leg routes on this chip and no resources collide."
            },
        );
    } else {
        ui.colored_label(
            egui::Color32::from_rgb(220, 140, 80),
            format!("{} problem(s):", problems.len()),
        );
        for p in &problems {
            ui.label(format!("  • {}", describe_problem(p)));
        }
    }
    ui.separator();

    ui.horizontal(|ui| {
        if ui.button("+ Add leg").clicked() {
            action = Some(ConverterAction::AddLeg);
        }
        if ui
            .add_enabled(
                design.legs.iter().any(|l| l.ocp.is_some() || l.adc_sense.is_some()),
                egui::Button::new("Auto-assign"),
            )
            .on_hover_text(
                "Allocate every leg's over-current route (COMP→break + DAC threshold) \
                 and ADC-sense channel to a conflict-free, fabric-valid assignment",
            )
            .clicked()
        {
            action = Some(ConverterAction::AutoAssign);
        }
    });

    // Advanced-control timers actually present on this chip — the only timers
    // that carry complementary outputs, dead-time and break inputs.
    let advanced_tims: Vec<TimId> = descriptor
        .timers
        .iter()
        .filter(|t| t.kind == crate::mcu::TimerKind::Advanced)
        .filter_map(|t| tim_from_num(t.number))
        .collect();
    // ADC instances present, as typed ids, for the sense picker.
    let adcs: Vec<AdcInstance> = descriptor.adcs.iter().filter_map(|a| adc_from_num(a.number)).collect();

    egui::ScrollArea::vertical().show(ui, |ui| {
        ui.horizontal_wrapped(|ui| {
            for (i, leg) in design.legs.iter().enumerate() {
                ui.allocate_ui(egui::vec2(320.0, 0.0), |ui| {
                    ui.group(|ui| {
                        if let Some(a) = render_card(ui, package, design, i, leg, &advanced_tims, &adcs, ledger) {
                            action = Some(a);
                        }
                    });
                });
            }
        });
    });

    action
}

#[allow(clippy::too_many_arguments)]
fn render_card(
    ui: &mut egui::Ui,
    package: Package,
    design: &C531Design,
    idx: usize,
    leg: &ConverterLeg,
    advanced_tims: &[TimId],
    adcs: &[AdcInstance],
    ledger: &crate::pin_ledger::PinLedger,
) -> Option<ConverterAction> {
    let mut action: Option<ConverterAction> = None;
    let fabric = package.descriptor().fabric;
    // Working copy — widgets mutate this, and we diff against `leg` at the end.
    let mut new = leg.clone();

    ui.horizontal(|ui| {
        ui.label(egui::RichText::new(format!("Leg {} — TIM{}", idx + 1, leg.tim.number())).strong());
        if ui.small_button("✕").clicked() {
            action = Some(ConverterAction::RemoveLeg(idx));
        }
    });

    // Timer instance.
    egui::ComboBox::from_id_salt(("c531-tim", idx))
        .width(90.0)
        .selected_text(format!("TIM{}", new.tim.number()))
        .show_ui(ui, |ui| {
            for &t in advanced_tims {
                if ui.selectable_label(t == new.tim, format!("TIM{}", t.number())).clicked() {
                    new.tim = t;
                }
            }
        });

    // Channels + output flags.
    ui.horizontal(|ui| {
        for i in 0..4u8 {
            let mut v = new.channels_mask & (1 << i) != 0;
            if ui.checkbox(&mut v, format!("CH{}", i + 1)).clicked() {
                if v { new.channels_mask |= 1 << i; } else { new.channels_mask &= !(1 << i); }
            }
        }
    });
    ui.checkbox(&mut new.complementary, "Complementary (CHxN)");
    ui.checkbox(&mut new.dead_time, "Dead-time");
    ui.checkbox(&mut new.bkin, "External BKIN pin");

    // Hardware over-current trip: COMP folds the timer (break OR cycle-by-cycle
    // OCREF-clear), optional DAC threshold, optional OPAMP-amplified sense.
    let mut ocp_on = new.ocp.is_some();
    ui.separator();
    ui.checkbox(&mut ocp_on, "Hardware OCP (COMP fold)");
    if ocp_on {
        // Comparators that can fold this timer by EITHER path (break or OCREF-clear).
        let mut reachable_comps = comps_reaching_break(fabric, new.tim);
        if let Some(f) = fabric {
            for c in f.comps_for_tim_ocref_clear(new.tim.number()) {
                if let Some(cc) = comp_from_num(c)
                    && !reachable_comps.contains(&cc)
                {
                    reachable_comps.push(cc);
                }
            }
        }
        // Initialise a freshly-enabled OCP from the first routable comparator,
        // so the default is valid on this chip rather than an arbitrary COMP1.
        let mut ocp = new.ocp.clone().unwrap_or_else(|| Ocp {
            comp: reachable_comps.first().copied().unwrap_or(CompId::Comp1),
            fold: folds_for(fabric, new.tim, reachable_comps.first().copied().unwrap_or(CompId::Comp1))
                .first()
                .copied()
                .unwrap_or(OcpFold::Break(1)),
            threshold_dac: None,
            sense: OcpSense::Direct,
        });

        ui.horizontal(|ui| {
            ui.label("COMP");
            egui::ComboBox::from_id_salt(("c531-comp", idx))
                .width(90.0)
                .selected_text(format!("{}", ocp.comp))
                .show_ui(ui, |ui| {
                    for &c in &reachable_comps {
                        if ui.selectable_label(c == ocp.comp, format!("{c}")).clicked() {
                            ocp.comp = c;
                        }
                    }
                    if reachable_comps.is_empty() {
                        ui.label(egui::RichText::new("(no comparator reaches this timer)").weak());
                    }
                });

            // Fold path: latched break (BRK/BRK2) vs cycle-by-cycle OCREF-clear —
            // only the ones the chosen comparator + timer actually support.
            let folds = folds_for(fabric, new.tim, ocp.comp);
            ui.label("→");
            egui::ComboBox::from_id_salt(("c531-fold", idx))
                .width(120.0)
                .selected_text(fold_label(ocp.fold))
                .show_ui(ui, |ui| {
                    let offer: &[OcpFold] = if folds.is_empty() { &[OcpFold::Break(1)] } else { &folds };
                    for &f in offer {
                        if ui.selectable_label(f == ocp.fold, fold_label(f)).clicked() {
                            ocp.fold = f;
                        }
                    }
                })
                .response
                .on_hover_text(
                    "BRK = latched hard fault (folds all outputs until re-armed). \
                     OCREF-clear = cycle-by-cycle peak-current limit (auto-recovers next period).",
                );
        });

        // Current sense: a direct pin, or amplified through an OPAMP (PGA) whose
        // output is internally routed to this comparator.
        let opamps: Vec<crate::g474::OpampId> = fabric
            .map(|f| f.opamps_for_comp(comp_num(ocp.comp)))
            .unwrap_or_default()
            .into_iter()
            .filter_map(|n| crate::g474::OpampId::ALL.iter().copied().find(|o| o.number() == n))
            .collect();
        // Show the sense selector when there's an amplified option to pick OR a
        // stranded `ViaOpamp` to correct (e.g. after the comp changed to one no
        // op-amp feeds). We do NOT silently rewrite the stored sense — like the
        // fold / threshold selectors, an invalid choice is left visible and
        // flagged by validate(); the user resolves it here.
        if !opamps.is_empty() || ocp.sense != OcpSense::Direct {
            ui.horizontal(|ui| {
                ui.label("sense");
                egui::ComboBox::from_id_salt(("c531-sense", idx))
                    .width(140.0)
                    .selected_text(sense_label(ocp.sense))
                    .show_ui(ui, |ui| {
                        if ui.selectable_label(ocp.sense == OcpSense::Direct, "direct pin").clicked() {
                            ocp.sense = OcpSense::Direct;
                        }
                        for &op in &opamps {
                            let sel = ocp.sense == OcpSense::ViaOpamp(op);
                            if ui.selectable_label(sel, format!("OPAMP{} (PGA)", op.number())).clicked() {
                                ocp.sense = OcpSense::ViaOpamp(op);
                            }
                        }
                    })
                    .response
                    .on_hover_text(
                        "Amplify a small shunt / current-sense voltage in the OPAMP (as a PGA) \
                         and compare the amplified signal — the on-chip current-mode front end.",
                    );
            });
        }

        // DAC threshold for the comparator's inverting input.
        let dac_sources: Vec<DacId> = fabric
            .map(|f| f.dac_threshold_sources_for_comp(comp_num(ocp.comp)))
            .unwrap_or_default()
            .into_iter()
            .filter_map(|(inst, ch)| dac_from_inst_ch(inst, ch))
            .collect();
        ui.horizontal(|ui| {
            ui.label("threshold");
            egui::ComboBox::from_id_salt(("c531-dac", idx))
                .width(110.0)
                .selected_text(match ocp.threshold_dac {
                    Some(d) => format!("{d}"),
                    None => "(none)".to_string(),
                })
                .show_ui(ui, |ui| {
                    if ui.selectable_label(ocp.threshold_dac.is_none(), "(none)").clicked() {
                        ocp.threshold_dac = None;
                    }
                    for &d in &dac_sources {
                        if ui.selectable_label(ocp.threshold_dac == Some(d), format!("{d}")).clicked() {
                            ocp.threshold_dac = Some(d);
                        }
                    }
                    if dac_sources.is_empty() {
                        ui.label(egui::RichText::new("(no DAC threshold for this COMP)").weak());
                    }
                });
        });

        new.ocp = Some(ocp);
    } else {
        new.ocp = None;
    }

    // ADC sense.
    ui.separator();
    let mut sense_on = new.adc_sense.is_some();
    ui.checkbox(&mut sense_on, "ADC sense");
    if sense_on {
        let (mut adc, mut ch) = new.adc_sense.unwrap_or((
            adcs.first().copied().unwrap_or(AdcInstance::Adc1),
            1,
        ));
        ui.horizontal(|ui| {
            egui::ComboBox::from_id_salt(("c531-adc", idx))
                .width(70.0)
                .selected_text(format!("ADC{}", adc.number()))
                .show_ui(ui, |ui| {
                    for &a in adcs {
                        if ui.selectable_label(a == adc, format!("ADC{}", a.number())).clicked() {
                            adc = a;
                        }
                    }
                });
            ui.label("IN");
            ui.add(egui::DragValue::new(&mut ch).range(0..=23));
        });
        new.adc_sense = Some((adc, ch));
    } else {
        new.adc_sense = None;
    }

    // Pin selection for the leg's claimed GPIO signals: pick a specific pad or
    // leave it "auto" (the lowerer materializes the first free candidate).
    ui.separator();
    ui.label(egui::RichText::new("Pins:").weak());
    for (sig, pins) in leg.pin_candidates(package) {
        ui.horizontal(|ui| {
            ui.label(egui::RichText::new(format!("  {:<10}", sig.name())).monospace());
            if pins.is_empty() {
                ui.colored_label(egui::Color32::from_rgb(220, 100, 100), "(no pin)");
                return;
            }
            let locked = design.locked_pin(sig);
            let sel_text = locked.map(|p| p.name()).unwrap_or_else(|| "(auto)".to_string());
            egui::ComboBox::from_id_salt(("c531-pin", idx, sig.name()))
                .width(110.0)
                .selected_text(sel_text)
                .show_ui(ui, |ui| {
                    if ui.selectable_label(locked.is_none(), "(auto)").clicked() {
                        action = Some(ConverterAction::ClearPin(sig));
                    }
                    let me = crate::pinout::signal_to_owned(sig);
                    for p in &pins {
                        let pid = crate::mcu_pinout::PinId { port: p.port, num: p.num };
                        // A pad locked by a DIFFERENT C531 signal, OR committed by the
                        // front-end planner (shared ledger) — either makes it off-limits.
                        let own = design
                            .occupant_of(pid)
                            .filter(|o| me.as_ref() != Some(*o))
                            .map(|o| format!("{}.{}", o.peripheral, o.role));
                        let taken_by = own.or_else(|| {
                            ledger
                                .owner_of(pid)
                                .filter(|o| o.source == crate::pin_ledger::Source::FrontEnd)
                                .map(|o| o.label())
                        });
                        let label = match &taken_by {
                            Some(o) => format!("{} — used by {o}", p.name()),
                            None => p.name(),
                        };
                        // A pad owned by another signal is shown DISABLED (like the
                        // other pickers) so a click can't silently steal it.
                        let resp = ui.add_enabled(
                            taken_by.is_none(),
                            egui::Button::selectable(locked == Some(pid), label),
                        );
                        if resp.clicked() {
                            action = Some(ConverterAction::LockPin(sig, *p));
                        }
                    }
                });
        });
    }

    if new != *leg {
        action = Some(ConverterAction::SetLeg(idx, new));
    }
    action
}

/// Comparators that can drive *either* break input of `tim` on this chip.
fn comps_reaching_break(fabric: Option<&crate::mcu::ChipFabric>, tim: TimId) -> Vec<CompId> {
    let Some(fab) = fabric else { return Vec::new() };
    let mut nums: Vec<u8> = fab.comps_for_tim_break(tim.number(), 1);
    for n in fab.comps_for_tim_break(tim.number(), 2) {
        if !nums.contains(&n) {
            nums.push(n);
        }
    }
    nums.sort_unstable();
    nums.into_iter().filter_map(comp_from_num).collect()
}

/// Which fold paths `comp` can use on `tim`: latched break (BRK/BRK2) and/or the
/// cycle-by-cycle OCREF-clear. Breaks first (BRK preferred), OCREF-clear last.
fn folds_for(fabric: Option<&crate::mcu::ChipFabric>, tim: TimId, comp: CompId) -> Vec<OcpFold> {
    let Some(fab) = fabric else { return Vec::new() };
    let mut out = Vec::new();
    for b in [1u8, 2] {
        if fab.comps_for_tim_break(tim.number(), b).contains(&comp_num(comp)) {
            out.push(OcpFold::Break(b));
        }
    }
    if fab.comps_for_tim_ocref_clear(tim.number()).contains(&comp_num(comp)) {
        out.push(OcpFold::OcrefClear);
    }
    out
}

fn fold_label(f: OcpFold) -> String {
    match f {
        OcpFold::Break(1) => "BRK (latched)".to_string(),
        OcpFold::Break(2) => "BRK2 (latched)".to_string(),
        OcpFold::Break(n) => format!("BRK{n}"),
        OcpFold::OcrefClear => "OCREF-clr (cycle)".to_string(),
    }
}

fn sense_label(s: OcpSense) -> String {
    match s {
        OcpSense::Direct => "direct pin".to_string(),
        OcpSense::ViaOpamp(op) => format!("OPAMP{} (PGA)", op.number()),
    }
}

fn describe_problem(p: &Problem) -> String {
    match p {
        Problem::OcpUnroutable { leg, comp, tim, fold } => format!(
            "Leg {}: {} can't fold TIM{} via {} on this chip",
            leg + 1, comp, tim.number(), fold_label(*fold),
        ),
        Problem::ThresholdUnroutable { leg, dac, comp } => format!(
            "Leg {}: {} can't set {}'s threshold",
            leg + 1, dac, comp,
        ),
        Problem::SenseAmpUnroutable { leg, opamp, comp } => format!(
            "Leg {}: OPAMP{}'s output isn't routed to {} on this chip",
            leg + 1, opamp.number(), comp,
        ),
        Problem::TimerConflict { legs, tim } => format!(
            "Legs {} and {} both claim TIM{}",
            legs.0 + 1, legs.1 + 1, tim.number(),
        ),
        Problem::CompConflict { legs, comp } => format!(
            "Legs {} and {} both route OCP through {:?}",
            legs.0 + 1, legs.1 + 1, comp,
        ),
        Problem::DacConflict { legs, dac } => format!(
            "Legs {} and {} both use {:?} as threshold",
            legs.0 + 1, legs.1 + 1, dac,
        ),
        Problem::SenseAmpConflict { legs, opamp } => format!(
            "Legs {} and {} both amplify sense through OPAMP{}",
            legs.0 + 1, legs.1 + 1, opamp.number(),
        ),
        Problem::AdcConflict { legs, adc, channel } => format!(
            "Legs {} and {} both sense ADC{} IN{}",
            legs.0 + 1, legs.1 + 1, adc.number(), channel,
        ),
        Problem::SenseChannelUnavailable { leg, adc, channel } => format!(
            "Leg {} senses ADC{} IN{} — no input pin for that channel on this chip",
            leg + 1, adc.number(), channel,
        ),
    }
}
