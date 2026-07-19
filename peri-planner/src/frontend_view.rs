//! **Multi-channel front-end planner** view — the interactive front for
//! [`crate::frontend_plan`]. Answers "pick N single-ended input pins that keep
//! the most options open" for a data-logger / slow-scope front-end, and shows the
//! *hardware ceiling* so it's clear why not every channel can be a trigger + PGA.
//!
//! Editable planning: reserve pins the rest of the system needs (click a pin to
//! exclude it) and re-solve; change the channel count; and re-weight the
//! objective (favour triggers vs. programmable-gain pairs). All package-aware —
//! only pins bonded on the active footprint are eligible, minus reservations.

use std::collections::BTreeSet;

use eframe::egui::{self, Color32, RichText};

use crate::board::{BoardProfile, Connector, Severity};
use crate::frontend_plan::{
    bonded_pins, capabilities, plan, AdcRead, ChannelPlan, FrontEndPlan, PlanConfig, Tap, TapKind,
};
use crate::mcu_pinout::PinId;
use crate::mcu_raw::RawMcuData;
use crate::phys_pinout::PinoutRecord;

const WARN_COL: Color32 = Color32::from_rgb(220, 170, 70);
const BLOCK_COL: Color32 = Color32::from_rgb(220, 110, 90);
const APPLIED_COL: Color32 = Color32::from_rgb(120, 200, 140);

/// What the front-end view asks the app to commit to the shared design.
pub enum FrontEndAction {
    /// Publish these `(pin, peripheral, role)` channel allocations into the design.
    Apply(Vec<(PinId, String, String)>),
    /// Withdraw the front-end's allocations and return to live planning.
    Clear,
}

const PIN_COL: Color32 = Color32::from_rgb(220, 220, 230);
const ADC_COL: Color32 = Color32::from_rgb(90, 180, 220);
const OPAMP_COL: Color32 = Color32::from_rgb(120, 200, 140);
const COMP_COL: Color32 = Color32::from_rgb(200, 140, 205);
const FLAG_COL: Color32 = Color32::from_rgb(210, 180, 80);
const DIM: Color32 = Color32::from_rgb(150, 150, 160);

/// The (memoized) balanced/triggers/pga weight presets, so the active one can be
/// highlighted and applied without storing separate weight state.
const BALANCED: (i32, i32, i32, i32) = (100, 25, 30, 8);
const FAVOR_TRIGGERS: (i32, i32, i32, i32) = (70, 15, 60, 8);
const FAVOR_PGA: (i32, i32, i32, i32) = (150, 45, 15, 8);

fn weights(cfg: &PlanConfig) -> (i32, i32, i32, i32) {
    (cfg.w_pga_pair, cfg.w_pga_single, cfg.w_trigger, cfg.w_cross_adc)
}
fn set_weights(cfg: &mut PlanConfig, w: (i32, i32, i32, i32)) {
    (cfg.w_pga_pair, cfg.w_pga_single, cfg.w_trigger, cfg.w_cross_adc) = w;
}

// Cheap, copyable part of the memo key (everything except the reservation set,
// which is compared by value without cloning on a hit).
type MemoKey = (usize, usize, PlanConfig, usize, Connector);

/// The **persisted, per-project** front-end config: the solver knobs, the user's
/// pin reservations, and the chosen dev board. Lives on `Project` (not the app),
/// so it neither leaks between projects nor is lost on reload. The board is stored
/// by name and re-resolved to a `&'static BoardProfile` at use.
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
pub struct FrontEndConfig {
    pub cfg: PlanConfig,
    /// Pins reserved for the rest of the system — removed before solving.
    pub exclude: BTreeSet<PinId>,
    /// Chosen dev-board overlay by name (restricts pins + seeds reservations).
    pub board_name: Option<String>,
    pub connector: Connector,
}

impl FrontEndConfig {
    /// Resolve the chosen board name to its static profile (None = bare chip).
    pub fn board(&self) -> Option<&'static BoardProfile> {
        self.board_name.as_deref().and_then(crate::board::by_name)
    }
}

/// Ephemeral, app-global solve cache: a per-input memo of the solved plan
/// (re-solves only when an input changes). Not persisted, and self-invalidating
/// across projects — a different `FrontEndConfig` simply misses and re-solves.
#[derive(Default)]
pub struct FrontEndState {
    key: Option<MemoKey>,
    /// The reservation / allocation sets that produced the cached `plan`, kept
    /// alongside `key` so a memo hit is a by-value compare with no per-frame clone.
    key_exclude: BTreeSet<PinId>,
    key_allocated: BTreeSet<PinId>,
    plan: FrontEndPlan,
}

impl FrontEndState {
    /// Re-solve iff any input changed. `allocated` = pins the rest of the active
    /// design already commits (from the unified PinPlan) — the planner treats them
    /// as off-limits, exactly like a user reservation.
    fn ensure(
        &mut self,
        raw: &'static RawMcuData,
        footprint: Option<&'static PinoutRecord>,
        allocated: &BTreeSet<PinId>,
        cfg: &FrontEndConfig,
        board: Option<&'static BoardProfile>,
    ) {
        let fp = footprint.map(|r| r as *const PinoutRecord as usize).unwrap_or(0);
        let board_ptr = board.map_or(0, |b| b as *const BoardProfile as usize);
        let key: MemoKey = (raw as *const RawMcuData as usize, fp, cfg.cfg, board_ptr, cfg.connector);
        // Cheap tuple compare + by-value set compares (no allocation on a hit).
        if self.key == Some(key) && self.key_exclude == cfg.exclude && self.key_allocated == *allocated {
            return;
        }
        let bonded: BTreeSet<PinId> = match footprint {
            Some(r) => bonded_pins(r),
            None => capabilities(raw, None).into_iter().map(|c| c.pin).collect(),
        };
        let base = match board {
            Some(b) => b.usable_pins(cfg.connector, &bonded),
            None => bonded,
        };
        // Off-limits = user reservations ∪ pins already allocated elsewhere.
        let eff: BTreeSet<PinId> =
            base.iter().filter(|p| !cfg.exclude.contains(p) && !allocated.contains(p)).copied().collect();
        self.plan = plan(raw, Some(&eff), cfg.cfg);
        self.key = Some(key);
        self.key_exclude = cfg.exclude.clone(); // clone only on a miss
        self.key_allocated = allocated.clone();
    }
}

pub fn show(
    ui: &mut egui::Ui,
    raw: &'static RawMcuData,
    footprint: Option<&'static PinoutRecord>,
    cfg: &mut FrontEndConfig,
    cache: &mut FrontEndState,
    ledger: &crate::pin_ledger::PinLedger,
    applied: &[(PinId, String, String)],
) -> Option<FrontEndAction> {
    ui.horizontal(|ui| {
        ui.label(RichText::new(format!("{} — multi-channel front-end planner", raw.name)).strong());
        ui.label(RichText::new("(single-ended logging channels)").weak());
    });

    // Applied (committed) state: the plan is published into the shared design and
    // frozen. Show what was committed + a Clear to return to live planning.
    if !applied.is_empty() {
        return show_applied(ui, applied);
    }

    // Pins the REST of the design owns — everything in the shared ledger except the
    // front-end's own frozen channels (it must plan around others, not itself).
    let allocated: Vec<(PinId, String, &'static str)> = ledger.reserved_for_frontend();
    ui.label(
        RichText::new(
            "Picks N single-ended input pins (in differential pairs) to keep the most options open: as many as possible also a COMP trigger or an OPAMP programmable-gain stage, pairs on distinct opamps and read on different ADCs (simultaneous sampling).",
        )
        .weak()
        .small(),
    );

    // ---- Board overlay: plan a shield against a dev board's exposed/free pins. --
    // Resolve the persisted board choice once; the selector below keeps this local
    // in step with any change so the rest of the frame is consistent.
    let mut board = cfg.board();
    let boards = crate::board::boards_for(raw.name);
    if !boards.is_empty() {
        ui.horizontal(|ui| {
            ui.label("Board:");
            let cur = board.map_or("(bare chip)", |b| b.name);
            egui::ComboBox::from_id_salt("fe_board").selected_text(cur).show_ui(ui, |ui| {
                if ui.selectable_label(board.is_none(), "(bare chip)").clicked() && board.is_some() {
                    // Drop only THIS board's seeded reservations; keep the user's
                    // own manual reservations.
                    if let Some(old) = board {
                        cfg.exclude.retain(|p| !old.reserved_pins().contains(p));
                    }
                    cfg.board_name = None;
                    board = None;
                }
                for b in &boards {
                    let sel = board.map(|x| x.name) == Some(b.name);
                    if ui.selectable_label(sel, b.name).clicked() && !sel {
                        // Swap board reservations as a delta so user picks survive.
                        if let Some(old) = board {
                            cfg.exclude.retain(|p| !old.reserved_pins().contains(p));
                        }
                        cfg.exclude.extend(b.reserved_pins());
                        cfg.board_name = Some(b.name.to_string());
                        board = Some(b);
                    }
                }
            });
            if let Some(b) = board {
                ui.separator();
                ui.label("Connector:");
                // Offer the Arduino scope only when the board's Arduino map is known.
                let has_arduino = !b.arduino_pins().is_empty();
                if !has_arduino && cfg.connector == Connector::Arduino {
                    cfg.connector = Connector::Morpho;
                }
                ui.selectable_value(&mut cfg.connector, Connector::Morpho, Connector::Morpho.label());
                if has_arduino {
                    ui.selectable_value(&mut cfg.connector, Connector::Arduino, Connector::Arduino.label());
                } else {
                    ui.label(RichText::new("(Arduino map not yet added)").weak().small());
                }
            }
        });
        if board.is_some() {
            ui.label(
                RichText::new("Shield mode: only board-exposed pins are used; board-used pins (LED, button, VCP, SWD…) start reserved — free any below to reuse it (with the noted caveat).")
                    .weak()
                    .small(),
            );
        }
    }
    ui.separator();

    // ---- Controls: channel count + objective emphasis. ----
    ui.horizontal(|ui| {
        ui.label("Channels:");
        ui.add(egui::Slider::new(&mut cfg.cfg.channels, 2..=32).step_by(2.0));
        ui.label(RichText::new(format!("= {} pairs", cfg.cfg.channels / 2)).weak());
        ui.separator();
        ui.label("Priority:");
        let cur = weights(&cfg.cfg);
        if ui.selectable_label(cur == BALANCED, "Balanced").clicked() {
            set_weights(&mut cfg.cfg, BALANCED);
        }
        if ui.selectable_label(cur == FAVOR_TRIGGERS, "Favor triggers").clicked() {
            set_weights(&mut cfg.cfg, FAVOR_TRIGGERS);
        }
        if ui.selectable_label(cur == FAVOR_PGA, "Favor PGA").clicked() {
            set_weights(&mut cfg.cfg, FAVOR_PGA);
        }
    });
    // Advanced objectives — all opt-in (default 0/off), so they're folded away to
    // keep the two primary knobs above uncluttered. The header summarises what's on.
    let adv_on = cfg.cfg.zero_cross_target > 0 || cfg.cfg.adc_diff_target > 0 || cfg.cfg.tap_budget > 0;
    let adv_header = if adv_on {
        format!(
            "▸ Advanced — {} zero-cross · {} ADC hw-diff · {} tap pins",
            cfg.cfg.zero_cross_target, cfg.cfg.adc_diff_target, cfg.cfg.tap_budget
        )
    } else {
        "▸ Advanced (zero-cross · ADC hw-diff · capability taps)".to_string()
    };
    egui::CollapsingHeader::new(adv_header).default_open(adv_on).show(ui, |ui| {
        // Zero-cross: carve N pairs with a straddling comparator (COMP+ on one end,
        // external COMP− on the other → fires on the differential crossing).
        ui.horizontal(|ui| {
            let max_zc = cfg.cfg.channels / 2;
            if cfg.cfg.zero_cross_target > max_zc {
                cfg.cfg.zero_cross_target = max_zc;
            }
            ui.label("Zero-cross pairs:")
                .on_hover_text("Pairs to give a comparator straddling both ends (COMP+ / external COMP−) for differential zero-cross detection. Spends a comparator per pair and forces the pair onto a specific pin combo.");
            ui.add(egui::Slider::new(&mut cfg.cfg.zero_cross_target, 0..=max_zc));
            ui.separator();
            // Zero-cross and ADC-diff both carve whole pairs, so together they can't
            // exceed the pair budget — clamp ADC-diff to what zero-cross leaves.
            let max_diff = max_zc.saturating_sub(cfg.cfg.zero_cross_target);
            if cfg.cfg.adc_diff_target > max_diff {
                cfg.cfg.adc_diff_target = max_diff;
            }
            ui.label("ADC hw-diff pairs:")
                .on_hover_text("Pairs placed on an ADC IN/INN combo so DIFSEL differential mode is available: one zero-skew conversion reading (+ − −), toggleable with single-ended at runtime. Same ADC, so mutually exclusive with cross-ADC simultaneous sampling on that pair. Shares the pair budget with zero-cross.");
            ui.add(egui::Slider::new(&mut cfg.cfg.adc_diff_target, 0..=max_diff));
        });
        // Capability taps: route a signal to extra pins for capabilities its
        // primary pin lacks (zero-cross on any pair, a trigger/PGA, or a redundant ADC).
        ui.horizontal(|ui| {
            ui.label("Extra pins for taps:")
                .on_hover_text("Route a signal to additional bonded pins (all high-Z analog inputs — paralleling on the PCB is fine) to gain capabilities its primary pin lacks: zero-cross on any pair (incl. full-PGA), a trigger, an opamp PGA (dual-range), or a redundant simultaneous ADC read. Costs one extra pin each.");
            ui.add(egui::Slider::new(&mut cfg.cfg.tap_budget, 0..=16));
        });
    });

    // Reserved-pin chips. When a board is active, a reserved pin carries its
    // board function + electrical caveat (and is colour-coded by severity).
    if !cfg.exclude.is_empty() {
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new("Reserved (click to free):").weak().small());
            let mut free: Option<PinId> = None;
            for p in &cfg.exclude {
                let (col, hover) = board
                    .and_then(|b| b.find(*p))
                    .and_then(|bp| bp.reserved)
                    .map(|r| {
                        let c = match r.severity {
                            Severity::Block => BLOCK_COL,
                            Severity::Warn => WARN_COL,
                        };
                        (c, format!("{}: {}", r.function, r.caveat))
                    })
                    .unwrap_or((DIM, "reserved for the rest of the system".into()));
                if ui.small_button(RichText::new(p.name()).color(col)).on_hover_text(hover).clicked() {
                    free = Some(*p);
                }
            }
            if let Some(p) = free {
                cfg.exclude.remove(&p);
            }
            if ui.small_button("clear all").clicked() {
                cfg.exclude.clear();
            }
        });
    }

    // Pins already committed by the rest of the design (comms/timers/fabric/…) —
    // the planner respects them; shown read-only so it's clear WHY they're gone.
    let allocated_set: BTreeSet<PinId> = allocated.iter().map(|(p, _, _)| *p).collect();
    if !allocated.is_empty() {
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new("Used elsewhere (respected):").weak().small());
            for (p, owner, where_free) in &allocated {
                ui.label(RichText::new(p.name()).color(DIM).small())
                    .on_hover_text(format!("allocated to {owner} — free it in the {where_free} to use it here"));
            }
        });
    }

    // Solve (memoized) and take a cheap copy (small: ≤ channels/2 pairs) so the
    // borrow is released for the interactive exclude-clicks below.
    cache.ensure(raw, footprint, &allocated_set, cfg, board);
    let p = cache.plan.clone();
    let cel = &p.ceiling;
    let mut action: Option<FrontEndAction> = None;

    ui.separator();
    // ---- Ceiling + achieved summary. ----
    ui.horizontal_wrapped(|ui| {
        ui.label(RichText::new("Ceiling:").strong());
        ui.label(format!(
            "{} bonded analog pins · {} comparators · {} opamps · ≤{} full-PGA pairs · ≤{} triggers",
            cel.adc_pins, cel.comps, cel.opamps, cel.max_pga_pairs, cel.max_triggers
        ));
    });
    ui.horizontal_wrapped(|ui| {
        ui.label(RichText::new("Achieved:").strong().color(OPAMP_COL))
            .on_hover_text(format!(
                "Objective score {} — the weighted sum the Priority presets maximize. Only meaningful when comparing two plans on the SAME chip; the counts to the right are what matter.",
                p.score
            ));
        let xadc = p.pairs.iter().filter(|x| x.cross_adc).count();
        let zc = p.zero_cross_pairs();
        ui.label(format!(
            "{} full-PGA pairs · {} PGA channels · {} triggers · {} zero-cross · {} ADC-diff · {}/{} simultaneous-sample · {} tap pins",
            p.full_pga_pairs(),
            p.pga_channels(),
            p.triggers(),
            zc,
            p.adc_diff_pairs(),
            xadc,
            p.pairs.len(),
            p.tap_pins(),
        ));
    });
    // Apply: publish the plan into the shared design (see FrontEndAction).
    let applied_now = p.applied();
    ui.horizontal(|ui| {
        if ui
            .button(RichText::new(format!("✓ Apply plan to design ({} pins)", applied_now.len())).strong())
            .on_hover_text("Commit these channel→pin allocations into the shared design: they persist, appear in the package/pin-map and export, and every other view respects them. Freezes the planner until you Clear.")
            .clicked()
        {
            action = Some(FrontEndAction::Apply(applied_now.clone()));
        }
    });
    for n in &p.notes {
        ui.label(RichText::new(format!("• {n}")).color(DIM).small());
    }
    if p.unplaced_channels > 0 {
        ui.label(
            RichText::new(format!("⚠ {} channel(s) unplaced — reserve fewer pins or choose a larger package.", p.unplaced_channels))
                .color(FLAG_COL),
        );
    }
    ui.separator();
    ui.label(RichText::new("Each row is a differential pair. Use ⊘ next to a pin to reserve it for something else (removed from the plan, then re-solved).").weak().small());

    // ---- Pair table. Collect a click into a local, apply after the loop. ----
    let mut reserve: Option<PinId> = None;
    egui::ScrollArea::vertical().show(ui, |ui| {
        egui::Grid::new("frontend_pairs").striped(true).num_columns(4).show(ui, |ui| {
            ui.label(RichText::new("Pair").strong());
            ui.label(RichText::new("+ end").strong());
            ui.label(RichText::new("− end").strong());
            ui.label(RichText::new("pair").strong());
            ui.end_row();

            for pair in &p.pairs {
                ui.label(format!("{}", pair.index));
                if channel_cell(ui, &pair.pos, board) {
                    reserve = Some(pair.pos.pin);
                }
                if pair.pos.pin == pair.neg.pin {
                    ui.label(RichText::new("(unpaired)").color(DIM).italics());
                } else if channel_cell(ui, &pair.neg, board) {
                    reserve = Some(pair.neg.pin);
                }
                ui.horizontal(|ui| {
                    if pair.full_pga {
                        ui.label(RichText::new("FULL-PGA").color(OPAMP_COL).small());
                    }
                    if let Some(zc) = pair.zero_cross {
                        ui.label(RichText::new(format!("↕ 0-cross {zc}")).color(COMP_COL).small())
                            .on_hover_text("A comparator straddles the pair (COMP+ on one end, external COMP− on the other) → fires on the differential zero-crossing.");
                    }
                    if let Some((adc, ch)) = pair.adc_diff {
                        ui.label(RichText::new(format!("⧉ hw-diff {adc}.{ch}")).color(ADC_COL).small())
                            .on_hover_text("The two ends are an IN/INN combo on one ADC → DIFSEL=1 reads (+ − −) in one zero-skew conversion; toggle to single-ended at runtime.");
                    }
                    if pair.cross_adc {
                        ui.label(RichText::new("⇉ sim").color(ADC_COL).small())
                            .on_hover_text("The pair can be sampled simultaneously — its two ends are readable on different ADCs (natively, or via a redundant-ADC tap on one end) → good CMRR when the difference is taken.");
                    }
                });
                ui.end_row();
            }
        });
    });
    if let Some(p) = reserve {
        cfg.exclude.insert(p);
    }
    action
}

/// The frozen "applied" state: the plan is committed into the shared design.
/// Lists the committed channel allocations and offers Clear to resume planning.
fn show_applied(ui: &mut egui::Ui, applied: &[(PinId, String, String)]) -> Option<FrontEndAction> {
    let mut action = None;
    ui.horizontal(|ui| {
        ui.label(RichText::new(format!("✓ Applied to design — {} pins committed", applied.len())).color(APPLIED_COL).strong());
        if ui.button("Clear (resume planning)").on_hover_text("Withdraw the front-end's allocations from the design and return to live planning.").clicked() {
            action = Some(FrontEndAction::Clear);
        }
    });
    ui.label(
        RichText::new("These channels are now first-class allocations: visible in the package/pin-map, respected by the other views, and included in Export / Gen-firmware.")
            .weak()
            .small(),
    );
    ui.separator();
    egui::ScrollArea::vertical().show(ui, |ui| {
        egui::Grid::new("fe_applied").striped(true).num_columns(2).show(ui, |ui| {
            ui.label(RichText::new("Pin").strong());
            ui.label(RichText::new("Allocated to").strong());
            ui.end_row();
            for (pin, peripheral, role) in applied {
                ui.label(RichText::new(pin.name()).color(PIN_COL).strong());
                ui.label(RichText::new(format!("{peripheral}.{role}")).color(ADC_COL).small());
                ui.end_row();
            }
        });
    });
    action
}

/// Render one channel as a row of chips; returns true if the user asked to
/// reserve its pin (via the explicit ⊘ affordance — the pin label itself is
/// non-destructive). `board`, when set, adds the pin's Arduino label and a caveat
/// warning if the pin is one the board normally uses.
fn channel_cell(ui: &mut egui::Ui, c: &ChannelPlan, board: Option<&'static BoardProfile>) -> bool {
    let mut reserve = false;
    ui.horizontal(|ui| {
        // The pin name is a plain, non-destructive label — clicking it does nothing
        // surprising. Reserving is an explicit, discrete action (the ⊘ button).
        ui.label(RichText::new(c.pin.name()).color(PIN_COL).strong())
            .on_hover_text("Assigned input pin — use ⊘ to reserve it for something else and re-solve");
        if ui
            .add(egui::Button::new(RichText::new("⊘").color(DIM)).small().frame(false))
            .on_hover_text("Reserve this pin for something else and re-solve")
            .clicked()
        {
            reserve = true;
        }
        if let Some(bp) = board.and_then(|b| b.find(c.pin)) {
            if let Some(lbl) = bp.arduino {
                ui.label(RichText::new(lbl).color(DIM).small());
            }
            if let Some(r) = bp.reserved {
                let col = match r.severity {
                    Severity::Block => BLOCK_COL,
                    Severity::Warn => WARN_COL,
                };
                ui.label(RichText::new("⚠").color(col).small())
                    .on_hover_text(format!("{}: {}", r.function, r.caveat));
            }
        }
        let (adc, ch) = (c.read.adc(), c.read.ch());
        let read = match c.read {
            AdcRead::Direct { .. } => format!("{adc}.{ch}"),
            AdcRead::ViaOpamp { .. } => format!("→{adc}.{ch}"),
        };
        ui.label(RichText::new(read).color(ADC_COL).small());
        if let Some(op) = c.opamp {
            ui.label(RichText::new(format!("PGA {op}")).color(OPAMP_COL).small());
        }
        if let Some(cp) = c.comp {
            ui.label(RichText::new(format!("trig {cp}")).color(COMP_COL).small());
        }
        for t in &c.taps {
            let (txt, col) = tap_chip(t);
            ui.label(RichText::new(txt).color(col).small())
                .on_hover_text("This signal is also wired to this extra pin for the capability shown.");
        }
    });
    reserve
}

/// A compact chip for one capability tap (an extra pin the signal is routed to).
fn tap_chip(t: &Tap) -> (String, Color32) {
    let p = t.pin.name();
    match t.kind {
        TapKind::Trigger(c) => (format!("+{p} trig {c}"), COMP_COL),
        TapKind::ZeroCrossInp(c) => (format!("+{p} 0×⁺ {c}"), COMP_COL),
        TapKind::ZeroCrossInm(c) => (format!("+{p} 0×⁻ {c}"), COMP_COL),
        TapKind::Pga(o) => (format!("+{p} PGA {o}"), OPAMP_COL),
        TapKind::RedundantAdc => {
            let r = t.read.map(|r| format!("{}.{}", r.adc(), r.ch())).unwrap_or_default();
            (format!("+{p} adc {r}"), ADC_COL)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn config_resolves_board_by_name_and_survives_serde() {
        let mut cfg = FrontEndConfig::default();
        assert!(cfg.board().is_none(), "default is a bare chip");
        cfg.board_name = Some("NUCLEO-G474RE".to_string());
        cfg.exclude.insert(PinId { port: 'A', num: 5 });
        cfg.cfg.channels = 8;
        cfg.connector = Connector::Arduino;
        assert_eq!(cfg.board().map(|b| b.name), Some("NUCLEO-G474RE"));

        // Round-trips through the persisted form (what a saved project stores).
        let json = serde_json::to_string(&cfg).unwrap();
        let back: FrontEndConfig = serde_json::from_str(&json).unwrap();
        assert_eq!(back.board().map(|b| b.name), Some("NUCLEO-G474RE"));
        assert_eq!(back.cfg.channels, 8);
        assert_eq!(back.connector, Connector::Arduino);
        assert!(back.exclude.contains(&PinId { port: 'A', num: 5 }));

        // A stale/unknown board name resolves to bare chip, not a panic.
        cfg.board_name = Some("NUCLEO-GONE".to_string());
        assert!(cfg.board().is_none());
    }
}
