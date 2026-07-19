//! Generic **interactive pin-map planner** — the "deep planner" for every family
//! that uses the generic [`H523Design`] pin-lock model (H523 / C5A3 and any
//! arbitrary any-STM32 part). Click a declared peripheral role, then click a pin
//! on the real footprint to place it; conflicts are resolved by the generic
//! [`crate::mcu_pinout`] engine — no `picker.rs`, no typed `Signal`, so it works
//! for ANY MCU straight from the descriptor + the lineup pinout asset.
//!
//! This is the family-agnostic counterpart of the G474-only typed pin picker: it
//! deliberately does NOT do the G474 picker's cascade/swap (that is HRTIM-fabric
//! specific). Placement here is the simple, universal case — a role goes on a
//! free-or-own candidate pin.

use std::collections::HashMap;

use eframe::egui::{self, Color32, Stroke};

use crate::h523_design::H523Design;
use crate::mcu_pinout::{af_rows, pins_for, PinId, SignalId};
use crate::mcu_raw::RawMcuData;
use crate::package_view::{Action, PinPaint};
use crate::phys_pinout::PinoutRecord;
use crate::pinout::Pin;

const LOCKED_FILL: Color32 = Color32::from_rgb(70, 150, 95);
const PICK_BORDER: Color32 = Color32::from_rgb(240, 240, 240);
const GREEN: Color32 = Color32::from_rgb(110, 200, 130);
const YELLOW: Color32 = Color32::from_rgb(210, 180, 80);
const DIM: Color32 = Color32::from_gray(150);
// Impact colours for the picked role's reachable pins (mirrors the G474 picker):
// green = place directly, amber = cascade (moves the occupant), red = blocked.
const DIRECT_FILL: Color32 = Color32::from_rgb(70, 160, 100);
const CASCADE_FILL: Color32 = Color32::from_rgb(200, 160, 60);
const BLOCKED_FILL: Color32 = Color32::from_rgb(180, 80, 80);

fn as_pin(p: PinId) -> Pin {
    Pin::new(p.port, p.num)
}

/// The `&'static` SignalId for a (peripheral, role) pair, found in the descriptor
/// (the generic pin fns key on `&'static str`; a clicked role is owned Strings).
fn static_sig(raw: &'static RawMcuData, peripheral: &str, role: &str) -> Option<SignalId> {
    af_rows(raw)
        .map(|r| r.signal)
        .find(|s| s.peripheral == peripheral && s.role == role)
}

/// One deferred edit produced during rendering (egui renders the immutable
/// design, we apply after — same idiom as `peripherals_view`).
enum Edit {
    Pick(String, String),
    Unpick,
    /// Place `(peripheral, role)` per the classified `impact` (Direct or Cascade
    /// — a Cascade also relocates the displaced occupant).
    Move { peripheral: String, role: String, target: PinId, impact: crate::cascade::MoveImpact },
    Unlock(String, String),
}

pub fn show(
    ui: &mut egui::Ui,
    raw: &'static RawMcuData,
    footprint: Option<&'static PinoutRecord>,
    design: &mut H523Design,
    picked: &mut Option<(String, String)>,
    ledger: &crate::pin_ledger::PinLedger,
) {
    let problems = design.validate(raw);
    ui.horizontal(|ui| {
        ui.label(egui::RichText::new(format!("{} — pin map", raw.name)).strong());
        ui.label(
            egui::RichText::new("click a role, then a highlighted pin to place it")
                .weak()
                .small(),
        );
        if !design.declared_signals().is_empty() {
            if problems.is_empty() {
                ui.colored_label(GREEN, "✓ all placed");
            } else {
                let detail = problems
                    .iter()
                    .map(|p| match p {
                        crate::h523_design::H523Problem::Unplaced { peripheral, role } => {
                            format!("{peripheral}.{role}: unplaced")
                        }
                        crate::h523_design::H523Problem::Unreachable { peripheral, role } => {
                            format!("{peripheral}.{role}: no pin on this chip")
                        }
                    })
                    .collect::<Vec<_>>()
                    .join("\n");
                ui.colored_label(YELLOW, format!("⚠ {} to resolve", problems.len()))
                    .on_hover_text(detail);
            }
        }
        if let Some(b) = crate::board::boards_for(raw.name).first() {
            ui.separator();
            ui.label(
                egui::RichText::new(format!("{} headers overlaid", b.name))
                    .color(YELLOW)
                    .small(),
            )
            .on_hover_text("Arduino pins are labelled; board-reserved pins (LED, button, VCP, SWD…) are outlined — hover any pin for its board function.");
        }
    });
    ui.separator();

    // Owned snapshots so the design is free to mutate after the click.
    let roles: Vec<(String, String)> = design
        .declared_signals()
        .into_iter()
        .map(|(p, r)| (p.to_string(), r.to_string()))
        .collect();
    // A pick that isn't a declared role on THIS chip (e.g. left over from another
    // chip before the pick was cleared) must never place — drop it.
    if picked.as_ref().is_some_and(|pk| !roles.contains(pk)) {
        *picked = None;
    }
    let taken: HashMap<PinId, (String, String)> = design
        .taken_pins()
        .into_iter()
        .map(|(pin, (p, r))| (pin, (p.to_string(), r.to_string())))
        .collect();

    // Impact-aware picker: for the picked role, classify EVERY reachable pin as
    // Direct / Cascade / Blocked (via the generic `cascade` engine — which folds
    // in this design's locks AND the shared ledger). This is the marquee upgrade
    // for the descriptor-driven families: placing a role can now *displace* an
    // occupant that has a free alternative, not just land on a free pin.
    let impacts: HashMap<PinId, crate::cascade::MoveImpact> = picked
        .as_ref()
        .and_then(|(p, r)| static_sig(raw, p, r).map(|s| (p.clone(), r.clone(), s)))
        .map(|(p, r, sig)| {
            pins_for(raw, sig)
                .into_iter()
                .map(|pid| (pid, crate::cascade::classify_move(raw, design, ledger, (&p, &r), pid)))
                .collect()
        })
        .unwrap_or_default();
    let picked_pin = picked
        .as_ref()
        .and_then(|(p, r)| design.locked_pin(p, r));

    let mut edit: Option<Edit> = None;

    egui::SidePanel::left("pin_map_roles")
        .resizable(false)
        .exact_width(230.0)
        .show_inside(ui, |ui| {
            if roles.is_empty() {
                ui.label(
                    egui::RichText::new(
                        "No peripherals declared yet. Add them in the Peripherals tab, then place their pins here.",
                    )
                    .weak(),
                );
                return;
            }
            ui.label(egui::RichText::new("Roles").strong());
            egui::ScrollArea::vertical().show(ui, |ui| {
                for (p, r) in &roles {
                    let is_picked = picked.as_ref() == Some(&(p.clone(), r.clone()));
                    let placed = design.locked_pin(p, r);
                    ui.horizontal(|ui| {
                        let label = egui::RichText::new(format!("{p}.{r}"));
                        let label = if is_picked { label.strong().color(GREEN) } else { label };
                        if ui.selectable_label(is_picked, label).clicked() {
                            edit = Some(if is_picked {
                                Edit::Unpick
                            } else {
                                Edit::Pick(p.clone(), r.clone())
                            });
                        }
                        match placed {
                            Some(pin) => {
                                ui.label(egui::RichText::new(pin.name()).color(GREEN).small());
                                if ui.small_button("✕").on_hover_text("unplace").clicked() {
                                    edit = Some(Edit::Unlock(p.clone(), r.clone()));
                                }
                            }
                            None => {
                                ui.label(egui::RichText::new("—").color(DIM).small());
                            }
                        }
                    });
                }
            });
        });

    // Package + click handling.
    let Some(record) = footprint else {
        ui.label(
            egui::RichText::new("(no package drawing available for this footprint — use the Peripherals tab)")
                .weak(),
        );
        apply(design, picked, edit);
        return;
    };

    if let Some((pp, pr)) = picked.clone() {
        ui.label(
            egui::RichText::new(format!(
                "Placing {pp}.{pr} — green = place · amber = place & move the occupant · red = blocked (✕ or another role to cancel)"
            ))
            .color(GREEN),
        );
    }

    let mut paints: HashMap<Pin, PinPaint> = HashMap::new();
    for (pid, (p, r)) in &taken {
        paints.insert(
            as_pin(*pid),
            PinPaint {
                fill: LOCKED_FILL,
                border: (Some(*pid) == picked_pin).then(|| Stroke::new(2.0, PICK_BORDER)),
                sublabel: Some(r.clone()),
                tooltip: Some(format!("{p}.{r} (click to pick up)")),
                interactive: true,
            },
        );
    }
    // Impact overlay for the picked role: colour every reachable pin by the
    // consequence of placing here (overrides the plain-green occupied paint above,
    // e.g. an occupied pin that CAN be cascaded turns amber).
    for (pid, impact) in &impacts {
        use crate::cascade::MoveImpact;
        let (fill, sub, tip, interactive) = match impact {
            MoveImpact::Direct => (DIRECT_FILL, "•", "place here".to_string(), true),
            MoveImpact::Cascade { evict, to } => (
                CASCADE_FILL,
                "↔",
                format!("place here — moves {}.{} to {}", evict.0, evict.1, to.name()),
                true,
            ),
            MoveImpact::Blocked { occupant } => (
                BLOCKED_FILL,
                "✕",
                format!(
                    "blocked — {}.{} holds this pin with no free alternative (click to pick it up instead)",
                    occupant.0, occupant.1
                ),
                // Interactive so the click still reaches the handler: it can't place
                // here, but it picks up the blocking occupant to move it out of the way.
                true,
            ),
            MoveImpact::Unreachable => continue,
        };
        paints.insert(
            as_pin(*pid),
            PinPaint {
                fill,
                border: (Some(*pid) == picked_pin).then(|| Stroke::new(2.0, PICK_BORDER)),
                sublabel: Some(sub.into()),
                tooltip: Some(tip),
                interactive,
            },
        );
    }

    // Shared-ledger overlay: mark pins committed by other sources (sibling
    // peripherals / the front-end planner's Applied channels) so the drawing shows
    // every taken pin, not just this design's own locks.
    crate::package_view::overlay_allocations(&mut paints, ledger);
    // Nucleo header overlay: label each board pin with its Arduino name and flag
    // the board-reserved ones (informational — see package_view).
    crate::package_view::overlay_board_headers(&mut paints, raw.name);

    if edit.is_none() {
        match crate::package_view::show_record(ui, record, &paints, &[]) {
            Some(Action::Click(clicked)) => {
                use crate::cascade::MoveImpact;
                let pid = PinId { port: clicked.port, num: clicked.num };
                edit = Some(match picked.clone() {
                    // A role is picked → act on the clicked pin's classified impact.
                    Some((p, r)) => match impacts.get(&pid) {
                        // Direct or Cascade → perform the (possibly-cascading) move.
                        Some(imp @ (MoveImpact::Direct | MoveImpact::Cascade { .. })) => {
                            Edit::Move { peripheral: p, role: r, target: pid, impact: imp.clone() }
                        }
                        // Blocked / unreachable → if the pin holds a role, pick it
                        // up (to move it out of the way); otherwise cancel.
                        _ => match taken.get(&pid) {
                            Some((tp, tr)) => Edit::Pick(tp.clone(), tr.clone()),
                            None => Edit::Unpick,
                        },
                    },
                    // No role picked → clicking a locked pin picks up its role.
                    None => match taken.get(&pid) {
                        Some((tp, tr)) => Edit::Pick(tp.clone(), tr.clone()),
                        None => return,
                    },
                });
            }
            Some(Action::ClickEmpty) => edit = Some(Edit::Unpick),
            None => {}
        }
    } else {
        // A role-list edit already fired this frame; still draw the package.
        let _ = crate::package_view::show_record(ui, record, &paints, &[]);
    }

    apply(design, picked, edit);
}

fn apply(design: &mut H523Design, picked: &mut Option<(String, String)>, edit: Option<Edit>) {
    match edit {
        Some(Edit::Pick(p, r)) => *picked = Some((p, r)),
        Some(Edit::Unpick) => *picked = None,
        Some(Edit::Move { peripheral, role, target, impact }) => {
            crate::cascade::apply_move(design, (&peripheral, &role), target, &impact);
            *picked = None;
        }
        Some(Edit::Unlock(p, r)) => {
            design.unlock(&p, &r);
            if picked.as_ref() == Some(&(p, r)) {
                *picked = None;
            }
        }
        None => {}
    }
}

