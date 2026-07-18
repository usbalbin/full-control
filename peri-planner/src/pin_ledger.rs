//! The shared **PinLedger** — one read-side answer to "who owns pin X?", built
//! once per frame from the unified [`PinPlan`](crate::pin_plan::PinPlan) and
//! consulted by every view.
//!
//! The tool has four *disjoint* allocation models (the G474 typed
//! `Design::pin_assignments`, the generic `H523Design` locks, the `C531Design`
//! converter legs, and the front-end planner's applied channels). They are
//! genuinely different to *write* — a G474 pin move cascades HRTIM fabric, an
//! H5 lock is a flat claim, a C5 leg carries an OCP/sense pair, the front-end
//! runs a solver — so this ledger does **not** try to unify writes. What every
//! view *did* need, and kept re-deriving with ad-hoc `Vec<(PinId, String)>`
//! slices, is the **read** side: a single map of `pin → owner` so a view can
//! grey out a taken pin and tell the user *which surface* to go free it in.
//!
//! All four models already lower into one [`PinPlan`] for codegen; this ledger
//! is simply that plan, indexed by pin, with the owning peripheral classified
//! back to a [`Source`] (planning tab). Build it via [`PinLedger::from_plan`].

use std::collections::{BTreeMap, BTreeSet};

use crate::mcu_pinout::{OwnedSignal, PinId};
use crate::pin_plan::{PinOrigin, PinPlan};

/// Which planning surface owns a pin — so a view can point the user at where to
/// free it. Classified from the owning peripheral (plus the fact that a pin came
/// from the front-end planner's frozen output).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    /// A frozen front-end channel — free it in the Front-end tab (Clear).
    FrontEnd,
    /// A comms peripheral pin — SPI/I2C/USART/UART/LPUART/FDCAN/USB/UCPD.
    Comms,
    /// A general-purpose / advanced-control timer output pin.
    Timers,
    /// The power fabric — HRTIM (G4) or the C5 converter legs.
    Fabric,
    /// A live analog role (ADC/DAC/COMP/OPAMP) not from the front-end planner.
    Analog,
    /// Anything else (a generic declared role on a non-G474 family).
    Other,
}

impl Source {
    /// Classify from a peripheral instance name (`"USART2"`, `"HRTIM1"`, …).
    fn from_peripheral(p: &str) -> Source {
        // Order matters only where prefixes nest: HRTIM before TIM, and the
        // async-serial trio (LPUART/UART/USART) are all Comms so order is moot.
        if p.starts_with("SPI")
            || p.starts_with("I2C")
            || p.starts_with("USART")
            || p.starts_with("UART")
            || p.starts_with("LPUART")
            || p.starts_with("FDCAN")
            || p.starts_with("CAN")
            || p.starts_with("USB")
            || p.starts_with("UCPD")
        {
            Source::Comms
        } else if p.starts_with("HRTIM") {
            Source::Fabric
        } else if p.starts_with("TIM") {
            Source::Timers
        } else if p.starts_with("ADC")
            || p.starts_with("DAC")
            || p.starts_with("COMP")
            || p.starts_with("OPAMP")
        {
            Source::Analog
        } else {
            Source::Other
        }
    }

    /// A short, user-facing hint: the tab to go free this pin in.
    pub fn where_to_free(self) -> &'static str {
        match self {
            Source::FrontEnd => "Front-end tab (Clear)",
            Source::Comms => "Comms tab",
            Source::Timers => "Timers tab",
            Source::Fabric => "Power fabric tab",
            Source::Analog => "its analog view",
            Source::Other => "the view that placed it",
        }
    }
}

/// Who owns one pin.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Owner {
    /// The durable `(peripheral, role)` identity, e.g. `("USART2","TX")`.
    pub signal: OwnedSignal,
    /// Which planning surface it belongs to.
    pub source: Source,
    /// How firm the pin choice is — used to break a rare cross-source double-book
    /// (a front-end Apply that races a family solver pin): Locked/Forced win.
    pub origin: PinOrigin,
}

impl Owner {
    /// `"USART2.TX"` — the compact owner label used in tooltips / picker rows.
    pub fn label(&self) -> String {
        format!("{}.{}", self.signal.peripheral, self.signal.role)
    }
}

/// The frame's pin-ownership map: `pin → owner`, built from the unified plan.
#[derive(Clone, Debug, Default)]
pub struct PinLedger {
    owners: BTreeMap<PinId, Owner>,
}

impl PinLedger {
    /// Build from a lowered [`PinPlan`]. `frontend_pins` are the pins the
    /// front-end planner committed (from `Project::frontend_applied`); they are
    /// already folded into `plan`, but knowing which they are lets the ledger tag
    /// them [`Source::FrontEnd`] rather than the generic analog class.
    pub fn from_plan(plan: &PinPlan, frontend_pins: &BTreeSet<PinId>) -> Self {
        let mut owners: BTreeMap<PinId, Owner> = BTreeMap::new();
        for pl in &plan.placements {
            let Some(pin) = pl.pin else { continue };
            let source = if frontend_pins.contains(&pin) {
                Source::FrontEnd
            } else {
                Source::from_peripheral(&pl.signal.peripheral)
            };
            let cand = Owner { signal: pl.signal.clone(), source, origin: pl.origin };
            // A valid design has one owner per pin, but the PinPlan is a bag and
            // `fold_frontend_applied` appends without a collision check, so a rare
            // cross-source double-book is possible. Resolve by firmness: a
            // Locked/Forced pin outranks a Solver pick; on a tie the first (the
            // plan is (peripheral,role)-sorted → deterministic) stays.
            match owners.get(&pin) {
                Some(existing) if origin_rank(existing.origin) >= origin_rank(cand.origin) => {}
                _ => {
                    owners.insert(pin, cand);
                }
            }
        }
        Self { owners }
    }

    /// Who owns `pin`, if anyone.
    pub fn owner_of(&self, pin: PinId) -> Option<&Owner> {
        self.owners.get(&pin)
    }

    /// Is `pin` unclaimed?
    pub fn is_free(&self, pin: PinId) -> bool {
        !self.owners.contains_key(&pin)
    }

    /// Self-exclusion: free *for the signal `me`* — unclaimed, or claimed by `me`
    /// itself (a signal's own lock is never a conflict with itself). This folds
    /// every picker's bespoke `Some(*p) != current` / `occupant == me` dance into
    /// one authoritative check.
    pub fn is_free_for(&self, pin: PinId, me: &OwnedSignal) -> bool {
        match self.owners.get(&pin) {
            None => true,
            Some(o) => &o.signal == me,
        }
    }

    /// The owner of `pin` iff it is someone OTHER than `me` — the pin's foreign
    /// occupant, for naming it in a picker ("used by SPI1.MOSI").
    pub fn foreign_owner(&self, pin: PinId, me: &OwnedSignal) -> Option<&Owner> {
        self.owners.get(&pin).filter(|o| &o.signal != me)
    }

    /// Is `pin` claimed by anyone?
    pub fn contains(&self, pin: PinId) -> bool {
        self.owners.contains_key(&pin)
    }

    /// Is this ledger empty (a fresh design)?
    pub fn is_empty(&self) -> bool {
        self.owners.is_empty()
    }

    /// Every `(pin, owner)`, pin-sorted.
    pub fn iter(&self) -> impl Iterator<Item = (&PinId, &Owner)> {
        self.owners.iter()
    }

    /// The set of all owned pins — the exclusion set a candidate picker subtracts.
    pub fn pins(&self) -> BTreeSet<PinId> {
        self.owners.keys().copied().collect()
    }

    /// The pins owned by any surface OTHER than the front-end planner — what the
    /// front-end must plan around (it must not treat its own frozen channels as
    /// reservations while re-solving). Returned as `(pin, owner-label)` for the
    /// planner's "used elsewhere" display.
    pub fn reserved_for_frontend(&self) -> Vec<(PinId, String)> {
        self.owners
            .iter()
            .filter(|(_, o)| o.source != Source::FrontEnd)
            .map(|(p, o)| (*p, o.label()))
            .collect()
    }
}

/// Firmness rank for double-book resolution: a user/forced pin beats a
/// solver-picked one.
fn origin_rank(o: PinOrigin) -> u8 {
    match o {
        PinOrigin::Forced | PinOrigin::Locked => 2,
        PinOrigin::Solver => 0,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pin_plan::{Placement, PinOrigin, PinPlan, Target};

    fn placement(peripheral: &str, role: &str, pin: Option<PinId>) -> Placement {
        Placement {
            signal: OwnedSignal { peripheral: peripheral.into(), role: role.into() },
            pin,
            origin: PinOrigin::Locked,
            af: None,
            role_kind: crate::pin_plan::RoleKind::default(),
            irqs: Vec::new(),
            package_pin: None,
            net: None,
        }
    }

    fn plan_with(pls: Vec<Placement>) -> PinPlan {
        let mut p = PinPlan::empty(Target { package: "G474R".into(), family: "G4".into() });
        p.placements = pls;
        p
    }

    #[test]
    fn classifies_owners_by_peripheral_and_frontend_set() {
        let pa9 = PinId { port: 'A', num: 9 };
        let pb6 = PinId { port: 'B', num: 6 };
        let pa1 = PinId { port: 'A', num: 1 };
        let pa8 = PinId { port: 'A', num: 8 };
        let plan = plan_with(vec![
            placement("USART1", "TX", Some(pa9)),
            placement("TIM4", "CH1", Some(pb6)),
            placement("ADC1", "IN1", Some(pa1)), // front-end committed
            placement("HRTIM1", "CHA1", Some(pa8)),
            placement("USART2", "RX", None), // declared-but-unplaced → not in ledger
        ]);
        let fe: BTreeSet<PinId> = [pa1].into_iter().collect();
        let led = PinLedger::from_plan(&plan, &fe);

        assert_eq!(led.owner_of(pa9).unwrap().source, Source::Comms);
        assert_eq!(led.owner_of(pb6).unwrap().source, Source::Timers);
        assert_eq!(led.owner_of(pa8).unwrap().source, Source::Fabric);
        // The ADC pin is in the front-end set → FrontEnd, not the generic Analog.
        assert_eq!(led.owner_of(pa1).unwrap().source, Source::FrontEnd);
        assert_eq!(led.owner_of(pa1).unwrap().label(), "ADC1.IN1");
        // Unplaced role owns no pin.
        assert!(led.is_free(PinId { port: 'Z', num: 0 }));
        assert_eq!(led.iter().count(), 4);
    }

    #[test]
    fn reserved_for_frontend_excludes_frontend_owned_pins() {
        let pa9 = PinId { port: 'A', num: 9 };
        let pa1 = PinId { port: 'A', num: 1 };
        let plan = plan_with(vec![
            placement("USART1", "TX", Some(pa9)),
            placement("OPAMP1", "VINP", Some(pa1)),
        ]);
        let fe: BTreeSet<PinId> = [pa1].into_iter().collect();
        let led = PinLedger::from_plan(&plan, &fe);
        let reserved = led.reserved_for_frontend();
        // The front-end must see the comms pin but NOT its own opamp pin.
        assert!(reserved.iter().any(|(p, _)| *p == pa9));
        assert!(!reserved.iter().any(|(p, _)| *p == pa1));
    }

    #[test]
    fn is_free_for_treats_own_lock_as_free() {
        let pa9 = PinId { port: 'A', num: 9 };
        let usart1 = OwnedSignal { peripheral: "USART1".into(), role: "TX".into() };
        let spi1 = OwnedSignal { peripheral: "SPI1".into(), role: "MOSI".into() };
        let led = PinLedger::from_plan(
            &plan_with(vec![placement("USART1", "TX", Some(pa9))]),
            &BTreeSet::new(),
        );
        assert!(led.is_free_for(pa9, &usart1), "own lock is free for me");
        assert!(!led.is_free_for(pa9, &spi1), "another's lock is not free for me");
        assert!(led.foreign_owner(pa9, &usart1).is_none());
        assert_eq!(led.foreign_owner(pa9, &spi1).unwrap().signal, usart1);
    }

    #[test]
    fn double_book_resolves_by_origin_firmness() {
        let pa1 = PinId { port: 'A', num: 1 };
        // Same pin claimed by a Solver family pin AND a Locked front-end apply.
        let mut solver = placement("ADC1", "IN2", Some(pa1));
        solver.origin = PinOrigin::Solver;
        let mut locked = placement("OPAMP1", "VINP", Some(pa1));
        locked.origin = PinOrigin::Locked;
        // Locked wins regardless of plan order.
        let a = PinLedger::from_plan(&plan_with(vec![solver.clone(), locked.clone()]), &BTreeSet::new());
        let b = PinLedger::from_plan(&plan_with(vec![locked, solver]), &BTreeSet::new());
        assert_eq!(a.owner_of(pa1).unwrap().signal.peripheral, "OPAMP1");
        assert_eq!(b.owner_of(pa1).unwrap().signal.peripheral, "OPAMP1");
    }

    #[test]
    fn timer_and_hrtim_do_not_collide_in_classification() {
        assert_eq!(Source::from_peripheral("TIM1"), Source::Timers);
        assert_eq!(Source::from_peripheral("HRTIM1"), Source::Fabric);
        assert_eq!(Source::from_peripheral("LPUART1"), Source::Comms);
        assert_eq!(Source::from_peripheral("FDCAN2"), Source::Comms);
        assert_eq!(Source::from_peripheral("OPAMP3"), Source::Analog);
        assert_eq!(Source::from_peripheral("SAI1"), Source::Other);
    }
}
