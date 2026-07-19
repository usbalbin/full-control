//! Generic **impact-aware pin relocation** for the descriptor-driven families
//! (H523 / C5A3 / any arbitrary STM32), on the generic `(peripheral, role)` +
//! [`H523Design`] lock model — no typed G474 `Signal`, no HRTIM/ADC specifics.
//!
//! It mirrors the marquee behaviour of the G474 typed picker — classify every
//! reachable pin as **Direct / Cascade / Blocked** so placing a role can
//! *displace* an occupant that has a free alternative — but for ANY MCU, from
//! descriptor data alone. This is the piece the generic `pin_map_view` lacked:
//! it previously offered only *free* pins, never a swap.
//!
//! Scope: single-level cascade (place R on P, move P's occupant Q to a free
//! alternative). Multi-level relocation chains are a future extension; single
//! level already covers the common "these two want the same pad" case.

use crate::h523_design::H523Design;
use crate::mcu_pinout::{af_rows, pins_for, OwnedSignal, PinId, SignalId};
use crate::mcu_raw::RawMcuData;
use crate::pin_ledger::PinLedger;

/// The consequence of placing the picked `(peripheral, role)` onto a target pin.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum MoveImpact {
    /// The target is free (or already the picked role's own pin) — place directly.
    Direct,
    /// The target is held by `evict`, which can relocate to the free pin `to`;
    /// placing here moves it there first.
    Cascade { evict: (String, String), to: PinId },
    /// The target is held by `occupant` and it has no free alternative — placing
    /// here would collide.
    Blocked { occupant: (String, String) },
    /// The picked role can't reach this pin at all (not one of its candidates).
    Unreachable,
}

/// Resolve a `(peripheral, role)` to the descriptor's `&'static` [`SignalId`].
fn sig_id(raw: &'static RawMcuData, peripheral: &str, role: &str) -> Option<SignalId> {
    af_rows(raw).map(|r| r.signal).find(|s| s.peripheral == peripheral && s.role == role)
}

fn owned(peripheral: &str, role: &str) -> OwnedSignal {
    OwnedSignal { peripheral: peripheral.to_string(), role: role.to_string() }
}

/// The first pin `occupant` could relocate to: reachable by it, not the pin we're
/// vacating it from (`exclude`), free of any other design lock, and not claimed
/// by a cross-source owner (front-end) in the shared ledger.
fn first_free_alt(
    raw: &'static RawMcuData,
    design: &H523Design,
    ledger: &PinLedger,
    occupant: (&str, &str),
    exclude: PinId,
) -> Option<PinId> {
    let sig = sig_id(raw, occupant.0, occupant.1)?;
    let occ_owned = owned(occupant.0, occupant.1);
    pins_for(raw, sig).into_iter().find(|&p| {
        p != exclude
            && design.occupant_of(p).is_none()
            && ledger.is_free_for(p, &occ_owned)
    })
}

/// Classify placing `picked = (peripheral, role)` onto `target`.
pub fn classify_move(
    raw: &'static RawMcuData,
    design: &H523Design,
    ledger: &PinLedger,
    picked: (&str, &str),
    target: PinId,
) -> MoveImpact {
    let Some(psig) = sig_id(raw, picked.0, picked.1) else {
        return MoveImpact::Unreachable;
    };
    if !pins_for(raw, psig).contains(&target) {
        return MoveImpact::Unreachable;
    }
    // Already the picked role's own pin → a no-op direct.
    if design.locked_pin(picked.0, picked.1) == Some(target) {
        return MoveImpact::Direct;
    }
    // A sibling design lock on the target → try to relocate it (cascade).
    if let Some(occ) = design.occupant_of(target).filter(|o| *o != picked) {
        let occ = (occ.0.to_string(), occ.1.to_string());
        return match first_free_alt(raw, design, ledger, (&occ.0, &occ.1), target) {
            Some(to) => MoveImpact::Cascade { evict: occ, to },
            None => MoveImpact::Blocked { occupant: occ },
        };
    }
    // No design lock here: the pin is Direct unless a cross-source owner
    // (front-end) holds it in the shared ledger — which we can't cascade.
    let me = owned(picked.0, picked.1);
    if ledger.is_free_for(target, &me) {
        MoveImpact::Direct
    } else {
        let occupant = ledger
            .owner_of(target)
            .map(|o| (o.signal.peripheral.clone(), o.signal.role.clone()))
            .unwrap_or_default();
        MoveImpact::Blocked { occupant }
    }
}

/// Apply a classified move: for a Cascade, relocate the occupant first (so the
/// target frees up), then place the picked role. `H523Design::lock` evicts any
/// prior lock on the same signal or pin, so the two-step is safe.
pub fn apply_move(design: &mut H523Design, picked: (&str, &str), target: PinId, impact: &MoveImpact) {
    match impact {
        MoveImpact::Direct => design.lock(picked.0, picked.1, target),
        MoveImpact::Cascade { evict, to } => {
            design.lock(&evict.0, &evict.1, *to);
            design.lock(picked.0, picked.1, target);
        }
        MoveImpact::Blocked { .. } | MoveImpact::Unreachable => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mcu_pinout::signals_on;

    fn raw() -> &'static RawMcuData {
        crate::mcu::Package::H523R.raw()
    }
    fn empty_ledger() -> PinLedger {
        PinLedger::default()
    }

    /// Discover a real conflict fixture on this chip: a pin `shared` reachable by
    /// two signals from DIFFERENT peripherals, where the second (`evictee`) has an
    /// alternative candidate pin so it can relocate. Returns `(placer, evictee,
    /// shared)`. Avoids hardcoding a fragile pin.
    fn discover(raw: &'static RawMcuData) -> (SignalId, SignalId, PinId) {
        let mut pins: Vec<PinId> = af_rows(raw).map(|r| r.pin).collect();
        pins.sort_unstable_by_key(|p| (p.port, p.num));
        pins.dedup();
        for p in pins {
            let sigs: Vec<SignalId> = signals_on(raw, p).into_iter().map(|r| r.signal).collect();
            for a in &sigs {
                for b in &sigs {
                    if a.peripheral != b.peripheral && pins_for(raw, *b).len() >= 2 {
                        return (*a, *b, p);
                    }
                }
            }
        }
        panic!("no conflict fixture found on this chip");
    }

    #[test]
    fn direct_on_a_free_pin() {
        let raw = raw();
        let d = H523Design::new();
        let (placer, _, shared) = discover(raw);
        assert_eq!(
            classify_move(raw, &d, &empty_ledger(), (placer.peripheral, placer.role), shared),
            MoveImpact::Direct
        );
    }

    #[test]
    fn cascade_when_occupant_has_a_free_alternative() {
        let raw = raw();
        let (placer, evictee, shared) = discover(raw);
        let mut d = H523Design::new();
        d.lock(evictee.peripheral, evictee.role, shared);
        match classify_move(raw, &d, &empty_ledger(), (placer.peripheral, placer.role), shared) {
            MoveImpact::Cascade { evict, to } => {
                assert_eq!(evict, (evictee.peripheral.to_string(), evictee.role.to_string()));
                assert_ne!(to, shared);
                let imp = MoveImpact::Cascade { evict, to };
                apply_move(&mut d, (placer.peripheral, placer.role), shared, &imp);
                assert_eq!(d.locked_pin(placer.peripheral, placer.role), Some(shared));
                assert_eq!(d.locked_pin(evictee.peripheral, evictee.role), Some(to));
            }
            other => panic!("expected Cascade, got {other:?}"),
        }
    }

    #[test]
    fn blocked_when_occupant_is_pinned_everywhere_else() {
        let raw = raw();
        let (placer, evictee, shared) = discover(raw);
        let mut d = H523Design::new();
        d.lock(evictee.peripheral, evictee.role, shared);
        // Occupy every OTHER candidate pin of the evictee with a distinct fake
        // lock, so it has no free alternative.
        for (i, p) in pins_for(raw, evictee).into_iter().enumerate() {
            if p != shared {
                d.lock("FAKEPERIPH", &format!("BLK{i}"), p);
            }
        }
        match classify_move(raw, &d, &empty_ledger(), (placer.peripheral, placer.role), shared) {
            MoveImpact::Blocked { occupant } => {
                assert_eq!(occupant, (evictee.peripheral.to_string(), evictee.role.to_string()));
            }
            other => panic!("expected Blocked, got {other:?}"),
        }
    }

    #[test]
    fn unreachable_when_pin_is_not_a_candidate() {
        let raw = raw();
        let d = H523Design::new();
        let (placer, _, _) = discover(raw);
        let bogus = PinId { port: 'Z', num: 99 };
        assert_eq!(
            classify_move(raw, &d, &empty_ledger(), (placer.peripheral, placer.role), bogus),
            MoveImpact::Unreachable
        );
    }
}
