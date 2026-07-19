//! Data-driven interpretation of the descriptor's raw trigger routing.
//!
//! Every extracted part carries a `&[RawTrigger]` of verbatim metapac strings
//! (`RawTrigger { signal: "ADC_EXT_TRG9", source: "TIM1_TRGO" }`) describing
//! which timer / HRTIM / LPTIM / EXTI event can start an ADC conversion or step
//! a DAC. Until now this ~per-chip data had zero readers; this module turns it
//! into structured, family-generic [`TriggerRoute`]s — so "what can trigger my
//! ADC/DAC" works for G474, H523, and any future extracted family with no new
//! per-chip code. (C5 metapac carries no triggers; its converter fabric stays on
//! the hand-cited `fabric_data_c5` path.)
//!
//! It is a pure interpretation of `RawMcuData.triggers` — no hand tables.

use crate::mcu_raw::RawMcuData;

/// What a trigger drives.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum TriggerTarget {
    /// `ADC_EXT_TRG*` — a regular-conversion external trigger slot.
    AdcRegular,
    /// `ADC_JEXT_TRG*` — an injected-conversion external trigger slot.
    AdcInjected,
    /// `DAC_CHX_TRG*` — the DAC's conversion/sample trigger.
    Dac,
    /// `DAC_INC_CHX_TRG*` — the DAC sawtooth-generator increment ("step").
    DacStep,
    /// Anything else the extractor carried (BKIN, etc.).
    Other,
}

impl TriggerTarget {
    pub fn label(self) -> &'static str {
        match self {
            TriggerTarget::AdcRegular => "ADC (regular)",
            TriggerTarget::AdcInjected => "ADC (injected)",
            TriggerTarget::Dac => "DAC",
            TriggerTarget::DacStep => "DAC step (sawtooth)",
            TriggerTarget::Other => "other",
        }
    }
    /// Is this an ADC-conversion trigger (regular or injected)?
    pub fn is_adc(self) -> bool {
        matches!(self, TriggerTarget::AdcRegular | TriggerTarget::AdcInjected)
    }
    /// Is this a DAC trigger (conversion or sawtooth step)?
    pub fn is_dac(self) -> bool {
        matches!(self, TriggerTarget::Dac | TriggerTarget::DacStep)
    }
}

/// One interpreted trigger route: a `source` event drives a `target` slot.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct TriggerRoute {
    pub target: TriggerTarget,
    /// The trigger slot index, e.g. `9` from `ADC_EXT_TRG9`. `None` when the
    /// signal name carries no number.
    pub slot: Option<u8>,
    /// The source event, verbatim — `"TIM1_TRGO"`, `"HRTIM_ADC_TRG2"`,
    /// `"HRTIM_DAC_RESET_TRG1"`, `"LPTIM1_TRGO"`, `"EXTI9_TRG"`.
    pub source: &'static str,
    /// The source's peripheral instance, for grouping — `"TIM1"`, `"HRTIM"`,
    /// `"LPTIM1"`, `"EXTI9"`, `"COMP1"`.
    pub source_peripheral: &'static str,
}

/// The trailing decimal run of `s` (e.g. `"ADC_EXT_TRG12"` → `Some(12)`).
fn trailing_number(s: &str) -> Option<u8> {
    let digits: String = s.chars().rev().take_while(|c| c.is_ascii_digit()).collect();
    if digits.is_empty() {
        return None;
    }
    digits.chars().rev().collect::<String>().parse().ok()
}

/// Classify a trigger `signal` name into its target + slot.
fn classify_signal(signal: &str) -> (TriggerTarget, Option<u8>) {
    // Order matters: `DAC_INC_CHX` must be tested before `DAC_CHX`, and the
    // injected `ADC_JEXT` before checking the shared `TRG` tail.
    let target = if signal.starts_with("ADC_EXT_TRG") {
        TriggerTarget::AdcRegular
    } else if signal.starts_with("ADC_JEXT_TRG") {
        TriggerTarget::AdcInjected
    } else if signal.starts_with("DAC_INC_CHX_TRG") {
        TriggerTarget::DacStep
    } else if signal.starts_with("DAC_CHX_TRG") {
        TriggerTarget::Dac
    } else {
        TriggerTarget::Other
    };
    (target, trailing_number(signal))
}

/// The peripheral instance a `source` event belongs to, for grouping.
/// `"TIM3_CC4"` → `"TIM3"`, `"HRTIM_ADC_TRG2"` → `"HRTIM"`, `"LPTIMOUT"` →
/// `"LPTIM"`, `"EXTI9_TRG"` → `"EXTI9"`, `"COMP1"` → `"COMP1"`.
fn source_peripheral(source: &'static str) -> &'static str {
    // Everything up to the first '_' is the instance for the underscore-delimited
    // forms; the one bare exception on G4 is "LPTIMOUT".
    match source.split_once('_') {
        Some((head, _)) => head,
        None if source.starts_with("LPTIM") => "LPTIM",
        None => source,
    }
}

/// Interpret every trigger on this part into a structured route. Triggers come
/// from two sources, both `(signal, source)` verbatim: the per-peripheral metapac
/// `RawTrigger` data (the consuming mux input's peripheral owns them — ADC owns
/// `ADC_EXT_TRG*`, DAC owns `DAC_CHX_TRG*`), PLUS a `supplement` for families
/// whose metapac drops triggers (C5 — from `ChipFabric.adc_dac_triggers`,
/// extracted from CubeMX2). One family or the other populates them, never both.
pub fn routes(
    raw: &'static RawMcuData,
    supplement: &[(&'static str, &'static str)],
) -> Vec<TriggerRoute> {
    let from_raw = raw.peripherals.iter().flat_map(|p| p.triggers.iter()).map(|t| (t.signal, t.source));
    from_raw
        .chain(supplement.iter().copied())
        .map(|(signal, source)| {
            let (target, slot) = classify_signal(signal);
            TriggerRoute { target, slot, source, source_peripheral: source_peripheral(source) }
        })
        .collect()
}

/// The distinct source events that can trigger an ADC conversion (regular or
/// injected), sorted by peripheral then event — the "what can start my ADC"
/// answer for a converter designer.
pub fn adc_trigger_sources(
    raw: &'static RawMcuData,
    supplement: &[(&'static str, &'static str)],
) -> Vec<&'static str> {
    distinct_sources(raw, supplement, TriggerTarget::is_adc)
}

/// The distinct source events that can trigger the DAC (conversion or sawtooth
/// step) — includes the HRTIM `reset`/`step` PCM-threshold paths on G4.
pub fn dac_trigger_sources(
    raw: &'static RawMcuData,
    supplement: &[(&'static str, &'static str)],
) -> Vec<&'static str> {
    distinct_sources(raw, supplement, TriggerTarget::is_dac)
}

fn distinct_sources(
    raw: &'static RawMcuData,
    supplement: &[(&'static str, &'static str)],
    want: fn(TriggerTarget) -> bool,
) -> Vec<&'static str> {
    let mut v: Vec<&'static str> = routes(raw, supplement)
        .into_iter()
        .filter(|r| want(r.target))
        .map(|r| r.source)
        .collect();
    v.sort_unstable_by(|a, b| {
        (source_peripheral(a), *a).cmp(&(source_peripheral(b), *b))
    });
    v.dedup();
    v
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn classifies_and_parses_g474_triggers() {
        assert_eq!(classify_signal("ADC_EXT_TRG9"), (TriggerTarget::AdcRegular, Some(9)));
        assert_eq!(classify_signal("ADC_JEXT_TRG0"), (TriggerTarget::AdcInjected, Some(0)));
        assert_eq!(classify_signal("DAC_CHX_TRG10"), (TriggerTarget::Dac, Some(10)));
        // DAC_INC must NOT be mistaken for DAC_CHX.
        assert_eq!(classify_signal("DAC_INC_CHX_TRG10"), (TriggerTarget::DacStep, Some(10)));
    }

    #[test]
    fn parses_source_peripheral() {
        assert_eq!(source_peripheral("TIM3_CC4"), "TIM3");
        assert_eq!(source_peripheral("HRTIM_ADC_TRG2"), "HRTIM");
        assert_eq!(source_peripheral("HRTIM_DAC_RESET_TRG1"), "HRTIM");
        assert_eq!(source_peripheral("LPTIM1_TRGO"), "LPTIM1");
        assert_eq!(source_peripheral("LPTIMOUT"), "LPTIM");
        assert_eq!(source_peripheral("EXTI9_TRG"), "EXTI9");
        assert_eq!(source_peripheral("COMP1"), "COMP1");
    }

    #[test]
    fn g474_has_the_expected_adc_and_dac_trigger_data() {
        let raw = crate::mcu::Package::G474R.raw();
        let all = routes(raw, &[]);
        assert!(!all.is_empty(), "G474 carries trigger data");

        // The CLAUDE.md fabric fact: HRTIM DAC reset/step drive the DAC.
        assert!(all.iter().any(|r| r.target == TriggerTarget::Dac
            && r.source == "HRTIM_DAC_RESET_TRG1"));
        assert!(all.iter().any(|r| r.target == TriggerTarget::DacStep
            && r.source == "HRTIM_DAC_STEP_TRG2"));

        // ADC can be triggered by HRTIM ADC triggers and by TIMx.
        let adc = adc_trigger_sources(raw, &[]);
        assert!(adc.iter().any(|s| s.starts_with("HRTIM_ADC_TRG")));
        assert!(adc.contains(&"TIM1_TRGO"));
        // Sorted + deduped.
        assert!(adc.windows(2).all(|w| w[0] != w[1]));
    }

    #[test]
    fn c531_triggers_come_from_the_cubemx2_supplement() {
        // C5 metapac carries ZERO triggers; the whole point is that the ChipFabric
        // supplement (extracted from CubeMX2) lights the view up anyway.
        let raw = crate::mcu::Package::C531R.raw();
        let sup = crate::fabric_data_c5::C5_ADC_DAC_TRIGGERS;
        // Nothing from metapac alone…
        assert!(routes(raw, &[]).is_empty(), "C5 metapac has no triggers");
        // …but the supplement supplies TIM/LPTIM->ADC and ->DAC routing.
        let adc = adc_trigger_sources(raw, sup);
        assert!(adc.contains(&"TIM1_TRGO"), "C531 ADC trigger from TIM1");
        assert!(adc.iter().any(|s| s.starts_with("LPTIM1")), "C531 ADC trigger from LPTIM1");
        let dac = dac_trigger_sources(raw, sup);
        assert!(dac.contains(&"TIM6_TRGO"), "C531 DAC trigger from TIM6");
    }

    #[test]
    fn h523_trigger_data_is_present_and_generic() {
        // The point of the module: non-G474 families light up with NO new code.
        let raw = crate::mcu::Package::H523R.raw();
        let dac = dac_trigger_sources(raw, &[]);
        assert!(dac.contains(&"TIM1_TRGO"), "H523 DAC trigger from TIM1");
        assert!(dac.iter().any(|s| s.starts_with("LPTIM")), "H523 DAC trigger from LPTIM");
    }
}
