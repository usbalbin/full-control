// STM32C5 analog fabric. The authoritative source is ST's CubeMX2 die
// descriptor in stm32-data: `sources/cubeprogdb2/stm32c5/Descriptors/
// peripherals/D44F_peripherals.json` (C531 die 44F). C5 is the first family on
// CubeMX2, so it is absent from the classic `cubedb` "modes" XML the G4 tables
// are generated from, and metapac still carries 0 interconnect `triggers` for
// C531 — hence these tables, while transcribed here, are now backed by a
// machine-readable source and could be generated (see plan: gen_fabric_c5).
//
// IMPORTANT: D44F is a *die* descriptor shared by C531/C532/C542 — a SUPERSET of
// any one part. Routes through peripheral instances a given part does not
// populate must be dropped by intersecting with that part's actual peripheral
// set (chip JSON / metapac). The DAC->COMP table below is the canonical example.
// Guarded by golden tests in mcu.rs (`c5_support`).

/// DAC -> comparator inverting input, as `(dac_instance, dac_channel,
/// comp_instance)`. From the CubeMX2 `analogInterconnections` COMP input mux:
/// `COMP1_inst <- DAC1_inst/DACINT` and `COMP2_inst <- DAC2_inst/DACINT`.
///
/// C531 populates only DAC1 (no DAC2 — verified against the C531 chip JSON, SVD
/// and CMSIS header), so the die-level `COMP2 <- DAC2` route does NOT exist on
/// this part: **COMP2 has no internal DAC threshold on C531** (its inverting
/// input can only take the VBG scaler taps or an external pin). The C5 DACs
/// expose a single internal `DACINT` node, not a CH1/CH2 mux, so the
/// `dac_channel` field is a planner-convention placeholder (canonical `1`).
pub static C5_DAC_TO_COMP: &[(u8, u8, u8)] = &[
    (1, 1, 1), // DAC1 (single DACINT) -> COMP1 inverting input
    // (COMP2 <- DAC2 exists on die 44F but DAC2 is absent on C531 — omitted.)
];

/// Comparator output -> advanced-timer break input, as `(comp_instance,
/// tim_instance, break_input)` where `break_input` is 1 (BRK) or 2 (BRK2). This
/// is the hardware over-current path of a timer-PWM converter: a comparator trip
/// folds the PWM outputs at the silicon level, independent of firmware.
///
/// From RM0522 section 31.3.2 (TIM1/TIM8 internal signals): the break
/// comparator multiplexers route `tim_brk_cmp1 <- comp1_out`,
/// `tim_brk_cmp2 <- comp2_out` into BRK, and `tim_brk2_cmp1 <- comp1_out`,
/// `tim_brk2_cmp2 <- comp2_out` into BRK2. The table is shared by the two
/// advanced-control timers TIM1 and TIM8, so each takes COMP1 and COMP2 on both
/// break inputs.
pub static C5_COMP_TO_TIM_BREAK: &[(u8, u8, u8)] = &[
    (1, 1, 1), (2, 1, 1), // TIM1 BRK  <- COMP1, COMP2
    (1, 1, 2), (2, 1, 2), // TIM1 BRK2 <- COMP1, COMP2
    (1, 8, 1), (2, 8, 1), // TIM8 BRK  <- COMP1, COMP2
    (1, 8, 2), (2, 8, 2), // TIM8 BRK2 <- COMP1, COMP2
];

/// TIM / LPTIM / EXTI events that can trigger an ADC conversion or the DAC, as
/// `(trigger-signal, source-event)` — the SAME verbatim shape as the metapac
/// `RawTrigger` the rich families carry, so `crate::triggers` interprets it
/// identically. C5 metapac carries ZERO triggers (it is the first CubeMX2 family,
/// absent from the classic cubedb this data would otherwise come from), so this
/// is the ONLY source of C5 trigger routing.
///
/// Extracted + normalized from the CubeMX2 `D44F_peripherals.json` ADC1 (regular
/// & injected `external input trigger`) and DAC1 (`input trigger`) interconnect
/// lists (software-trigger dropped; `EXT_IT[n]`→`EXTIn` and stray-space quirks
/// cleaned). Verified: every source timer (TIM1/2/6/7/8/12/15, LPTIM1) is present
/// on C531, so no superset-die intersection is needed here.
pub static C5_ADC_DAC_TRIGGERS: &[(&str, &str)] = &[
    ("ADC_EXT_TRG", "EXTI11"),
    ("ADC_EXT_TRG", "LPTIM1_OC1"),
    ("ADC_EXT_TRG", "TIM15_TRGO"),
    ("ADC_EXT_TRG", "TIM1_OC1"),
    ("ADC_EXT_TRG", "TIM1_OC2"),
    ("ADC_EXT_TRG", "TIM1_OC3"),
    ("ADC_EXT_TRG", "TIM1_TRGO"),
    ("ADC_EXT_TRG", "TIM1_TRGO2"),
    ("ADC_EXT_TRG", "TIM2_OC2"),
    ("ADC_EXT_TRG", "TIM2_TRGO"),
    ("ADC_EXT_TRG", "TIM6_TRGO"),
    ("ADC_EXT_TRG", "TIM8_TRGO"),
    ("ADC_EXT_TRG", "TIM8_TRGO2"),
    ("ADC_JEXT_TRG", "EXTI15"),
    ("ADC_JEXT_TRG", "LPTIM1_OC1"),
    ("ADC_JEXT_TRG", "TIM12_TRGO"),
    ("ADC_JEXT_TRG", "TIM15_TRGO"),
    ("ADC_JEXT_TRG", "TIM1_OC4"),
    ("ADC_JEXT_TRG", "TIM1_TRGO"),
    ("ADC_JEXT_TRG", "TIM1_TRGO2"),
    ("ADC_JEXT_TRG", "TIM2_OC1"),
    ("ADC_JEXT_TRG", "TIM2_TRGO"),
    ("ADC_JEXT_TRG", "TIM7_TRGO"),
    ("ADC_JEXT_TRG", "TIM8_OC4"),
    ("ADC_JEXT_TRG", "TIM8_TRGO"),
    ("ADC_JEXT_TRG", "TIM8_TRGO2"),
    ("DAC_CHX_TRG", "EXTI9"),
    ("DAC_CHX_TRG", "LPTIM1_OC1"),
    ("DAC_CHX_TRG", "TIM12_TRGO"),
    ("DAC_CHX_TRG", "TIM15_TRGO"),
    ("DAC_CHX_TRG", "TIM1_TRGO"),
    ("DAC_CHX_TRG", "TIM2_TRGO"),
    ("DAC_CHX_TRG", "TIM6_TRGO"),
    ("DAC_CHX_TRG", "TIM7_TRGO"),
    ("DAC_CHX_TRG", "TIM8_TRGO"),
];

/// Comparator output -> advanced-timer OCREF-clear, as `(comp_instance,
/// tim_instance)`. This is the CYCLE-BY-CYCLE current-limit path (peak-current
/// mode): a comparator trip clears the timer's output reference for the rest of
/// the current PWM period, then auto-recovers next cycle — distinct from the
/// latched `comp_to_tim_break` hard fault. From the CubeMX2 D44F TIM1/TIM8
/// `clear signal input trigger <- comp1_out / comp2_out` interconnect edges.
/// (The GP timers TIM2/TIM15 also expose it, but the converter model only builds
/// advanced-timer legs, so it is scoped to TIM1/TIM8 like `comp_to_tim_break`.)
pub static C5_COMP_TO_TIM_OCREF_CLEAR: &[(u8, u8)] = &[
    (1, 1), (2, 1), // TIM1 OCREF-clear <- COMP1, COMP2
    (1, 8), (2, 8), // TIM8 OCREF-clear <- COMP1, COMP2
];

/// OPAMP output -> comparator input, as `(opamp_instance, comp_instance)`: the
/// op-amp (configured as a PGA) amplifies a small shunt / current-sense voltage
/// and its output is routed INTERNALLY to a comparator input — no pin — so the
/// amplified signal can be compared against a DAC-set current limit entirely on
/// silicon. From the CubeMX2 D44F `analogInterconnections` OPAMP output
/// `OPAMP1_INT -> COMP2_inst`. C531 has exactly this one internal route.
pub static C5_OPAMP_TO_COMP: &[(u8, u8)] = &[
    (1, 2), // OPAMP1 (PGA current-sense) -> COMP2 input
];
