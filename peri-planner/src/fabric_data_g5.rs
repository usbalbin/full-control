// STM32G5 (die 44A: G55x/G56x) analog + HRTIM fabric, transcribed from RM0514.
// Every table below was cross-checked against the CubeMX2 die descriptor
// (stm32-data `sources/cubeprogdb2/stm32g5/.../D44A_peripherals.json`).
// G5 differs from G4: 8 COMP, single-channel DACs 1/2/5..10, 16 HRTIM
// external-event inputs, 8 fault inputs. Golden tests in `mcu.rs` (`g5_support`).

/// DAC -> comparator inverting input, `(dac, channel, comp)`. RM0514 Table 262.
/// Every G5 DAC is single-channel, so `channel` is always 1.
#[rustfmt::skip]
pub static G5_DAC_TO_COMP: &[(u8, u8, u8)] = &[
    (1, 1, 1), (8, 1, 1),              // COMP1 <- DAC1, DAC8
    (2, 1, 2), (9, 1, 2),              // COMP2 <- DAC2, DAC9
    (9, 1, 3), (1, 1, 3),              // COMP3 <- DAC9, DAC1
    (10, 1, 4), (1, 1, 4),             // COMP4 <- DAC10, DAC1
    (5, 1, 5), (2, 1, 5), (10, 1, 5),  // COMP5 <- DAC5, DAC2, DAC10
    (6, 1, 6), (8, 1, 6),              // COMP6 <- DAC6, DAC8
    (7, 1, 7), (6, 1, 7),              // COMP7 <- DAC7, DAC6
    (8, 1, 8), (5, 1, 8),              // COMP8 <- DAC8, DAC5
];

/// Comparator output -> HRTIM external-event input `hrtim_eevN` (N = 1..16),
/// `(comp, N)`. RM0514 Table 411. Timers see these through the 10 event
/// channels EEVA..EEVJ, each selecting one or two inputs (Table 429).
#[rustfmt::skip]
pub static G5_COMP_TO_EEV: &[(u8, u8)] = &[
    (1, 4), (1, 6), (1, 15),
    (2, 1), (2, 6),
    (3, 5), (3, 8), (3, 16),
    (4, 2), (4, 7), (4, 9),
    (5, 4), (5, 9), (5, 13),
    (6, 3), (6, 8),
    (7, 5), (7, 7), (7, 10), (7, 11),
    (8, 9), (8, 12), (8, 14),
];

/// Comparator output -> HRTIM fault input (FLTxSRC = 01), `(comp, flt)`.
/// RM0514 Table 416. Every comparator reaches exactly one of the 8 faults.
#[rustfmt::skip]
pub static G5_COMP_TO_FLT: &[(u8, u8)] = &[
    (2, 1), (4, 2), (6, 3), (1, 4), (3, 5), (5, 6), (7, 7), (8, 8),
];

/// HRTIM crossbar source -> ADC trigger 1..4, as in `fabric_data::G4_*`.
/// RM0514 §40.5 HRTIM_ADC1R..ADC4R bit descriptions. `EevN` is the register's
/// "external event N" (N = 1..10).
#[rustfmt::skip]
pub static G5_CROSSBAR_TO_ADC_TRIGGER: &[(&str, &[u8])] = &[
    ("Eev1", &[1, 3]), ("Eev2", &[1, 3]), ("Eev3", &[1, 3]), ("Eev4", &[1, 3]), ("Eev5", &[1, 3]),
    ("Eev6", &[2, 4]), ("Eev7", &[2, 4]), ("Eev8", &[2, 4]), ("Eev9", &[2, 4]), ("Eev10", &[2, 4]),
    ("Mcr1", &[1, 2, 3, 4]), ("Mcr2", &[1, 2, 3, 4]), ("Mcr3", &[1, 2, 3, 4]),
    ("Mcr4", &[1, 2, 3, 4]), ("Mper", &[1, 2, 3, 4]),
    ("TimACr2", &[2, 4]), ("TimACr3", &[1, 3]), ("TimACr4", &[1, 2, 3, 4]),
    ("TimACrPer", &[1, 2, 3, 4]), ("TimACrRst", &[1, 3]),
    ("TimBCr2", &[2, 4]), ("TimBCr3", &[1, 3]), ("TimBCr4", &[1, 2, 3, 4]),
    ("TimBCrPer", &[1, 2, 3, 4]), ("TimBCrRst", &[1, 3]),
    ("TimCCr2", &[2, 4]), ("TimCCr3", &[1, 3]), ("TimCCr4", &[1, 2, 3, 4]),
    ("TimCCrPer", &[1, 2, 3, 4]), ("TimCCrRst", &[2, 4]),
    ("TimDCr2", &[2, 4]), ("TimDCr3", &[1, 3]), ("TimDCr4", &[1, 2, 3, 4]),
    ("TimDCrPer", &[1, 2, 3, 4]), ("TimDCrRst", &[2, 4]),
    ("TimECr2", &[2, 4]), ("TimECr3", &[1, 2, 3, 4]), ("TimECr4", &[1, 2, 3, 4]),
    ("TimECrPer", &[1, 3]), ("TimECrRst", &[2, 4]),
    ("TimFCr2", &[1, 2, 3, 4]), ("TimFCr3", &[1, 2, 3, 4]), ("TimFCr4", &[1, 2, 3, 4]),
    ("TimFCrPer", &[1, 2, 3, 4]), ("TimFCrRst", &[1, 3]),
];

/// OPAMP output -> comparator non-inverting input (INPSEL = 10), `(opamp, comp)`.
/// RM0514 Table 261 / Table 267.
pub static G5_OPAMP_TO_COMP: &[(u8, u8)] = &[(1, 1), (1, 2), (2, 3), (2, 4), (3, 5), (3, 6)];

/// OPAMP output -> internal ADC channel, `(opamp, adc, vinp)`. RM0514 Table 226 / Table 267.
pub static G5_OPAMP_TO_ADC: &[(u8, u8, u8)] = &[
    (1, 1, 13),
    (1, 3, 19),
    (2, 1, 19),
    (2, 2, 16),
    (3, 2, 19),
    (3, 3, 13),
];

/// DAC -> OPAMP non-inverting input (opamp_dac_in), `(dac, opamp)`. RM0514 Table 267.
pub static G5_DAC_TO_OPAMP: &[(u8, u8)] = &[(5, 1), (6, 3)];

/// TIM/HRTIM/LPTIM/PLAY/EXTI -> ADC/DAC triggers in `RawTrigger` shape (the G5
/// chip JSON carries none). Union over ADC1/2/3 and all DACs; `X / Y`
/// option-register alternatives are both listed. RM0514 Table 226 (ADC) and
/// Table 250 (DAC).
#[rustfmt::skip]
pub static G5_ADC_DAC_TRIGGERS: &[(&str, &str)] = &[
    ("ADC_EXT_TRG", "EXTI11"), ("ADC_EXT_TRG", "EXTI2"), ("ADC_EXT_TRG", "HRTIM_ADC_TRG1"),
    ("ADC_EXT_TRG", "HRTIM_ADC_TRG10"), ("ADC_EXT_TRG", "HRTIM_ADC_TRG2"),
    ("ADC_EXT_TRG", "HRTIM_ADC_TRG3"), ("ADC_EXT_TRG", "HRTIM_ADC_TRG4"),
    ("ADC_EXT_TRG", "HRTIM_ADC_TRG5"), ("ADC_EXT_TRG", "HRTIM_ADC_TRG6"),
    ("ADC_EXT_TRG", "HRTIM_ADC_TRG7"), ("ADC_EXT_TRG", "HRTIM_ADC_TRG8"),
    ("ADC_EXT_TRG", "HRTIM_ADC_TRG9"), ("ADC_EXT_TRG", "LPTIM1_CH1"),
    ("ADC_EXT_TRG", "PLAY1_OUT11"), ("ADC_EXT_TRG", "PLAY1_OUT12"), ("ADC_EXT_TRG", "TIM15_TRGO"),
    ("ADC_EXT_TRG", "TIM1_OC1"), ("ADC_EXT_TRG", "TIM1_OC2"), ("ADC_EXT_TRG", "TIM1_OC3"),
    ("ADC_EXT_TRG", "TIM1_TRGO"), ("ADC_EXT_TRG", "TIM1_TRGO2"), ("ADC_EXT_TRG", "TIM20_OC1"),
    ("ADC_EXT_TRG", "TIM20_OC2"), ("ADC_EXT_TRG", "TIM20_TRGO"), ("ADC_EXT_TRG", "TIM20_TRGO2"),
    ("ADC_EXT_TRG", "TIM26_TRGO"), ("ADC_EXT_TRG", "TIM2_OC1"), ("ADC_EXT_TRG", "TIM2_OC2"),
    ("ADC_EXT_TRG", "TIM2_OC3"), ("ADC_EXT_TRG", "TIM2_TRGO"), ("ADC_EXT_TRG", "TIM3_OC1"),
    ("ADC_EXT_TRG", "TIM3_OC2"), ("ADC_EXT_TRG", "TIM3_OC4"), ("ADC_EXT_TRG", "TIM3_TRGO"),
    ("ADC_EXT_TRG", "TIM4_OC1"), ("ADC_EXT_TRG", "TIM4_OC4"), ("ADC_EXT_TRG", "TIM4_TRGO"),
    ("ADC_EXT_TRG", "TIM6_TRGO"), ("ADC_EXT_TRG", "TIM8_OC1"), ("ADC_EXT_TRG", "TIM8_TRGO"),
    ("ADC_EXT_TRG", "TIM8_TRGO2"), ("ADC_EXT_TRG", "TIM9_TRGO"),
    ("ADC_JEXT_TRG", "EXTI15"), ("ADC_JEXT_TRG", "EXTI3"), ("ADC_JEXT_TRG", "HRTIM_ADC_TRG1"),
    ("ADC_JEXT_TRG", "HRTIM_ADC_TRG10"), ("ADC_JEXT_TRG", "HRTIM_ADC_TRG2"),
    ("ADC_JEXT_TRG", "HRTIM_ADC_TRG3"), ("ADC_JEXT_TRG", "HRTIM_ADC_TRG4"),
    ("ADC_JEXT_TRG", "HRTIM_ADC_TRG5"), ("ADC_JEXT_TRG", "HRTIM_ADC_TRG6"),
    ("ADC_JEXT_TRG", "HRTIM_ADC_TRG7"), ("ADC_JEXT_TRG", "HRTIM_ADC_TRG8"),
    ("ADC_JEXT_TRG", "HRTIM_ADC_TRG9"), ("ADC_JEXT_TRG", "LPTIM1_CH2"),
    ("ADC_JEXT_TRG", "PLAY1_OUT13"), ("ADC_JEXT_TRG", "PLAY1_OUT14"),
    ("ADC_JEXT_TRG", "TIM12_TRGO"), ("ADC_JEXT_TRG", "TIM15_TRGO"), ("ADC_JEXT_TRG", "TIM16_OC1"),
    ("ADC_JEXT_TRG", "TIM17_OC1"), ("ADC_JEXT_TRG", "TIM1_OC3"), ("ADC_JEXT_TRG", "TIM1_OC4"),
    ("ADC_JEXT_TRG", "TIM1_TRGO"), ("ADC_JEXT_TRG", "TIM1_TRGO2"), ("ADC_JEXT_TRG", "TIM20_OC2"),
    ("ADC_JEXT_TRG", "TIM20_TRGO"), ("ADC_JEXT_TRG", "TIM20_TRGO2"), ("ADC_JEXT_TRG", "TIM27_TRGO"),
    ("ADC_JEXT_TRG", "TIM2_OC1"), ("ADC_JEXT_TRG", "TIM2_TRGO"), ("ADC_JEXT_TRG", "TIM3_OC1"),
    ("ADC_JEXT_TRG", "TIM3_OC3"), ("ADC_JEXT_TRG", "TIM3_OC4"), ("ADC_JEXT_TRG", "TIM3_TRGO"),
    ("ADC_JEXT_TRG", "TIM4_OC3"), ("ADC_JEXT_TRG", "TIM4_TRGO"), ("ADC_JEXT_TRG", "TIM7_TRGO"),
    ("ADC_JEXT_TRG", "TIM8_OC2"), ("ADC_JEXT_TRG", "TIM8_OC4"), ("ADC_JEXT_TRG", "TIM8_TRGO"),
    ("ADC_JEXT_TRG", "TIM8_TRGO2"),
    ("DAC_CHX_TRG", "EXTI9"), ("DAC_CHX_TRG", "HRTIM_DAC_RESET_TRG1"),
    ("DAC_CHX_TRG", "HRTIM_DAC_RESET_TRG2"), ("DAC_CHX_TRG", "HRTIM_DAC_RESET_TRG3"),
    ("DAC_CHX_TRG", "HRTIM_DAC_RESET_TRG4"), ("DAC_CHX_TRG", "HRTIM_DAC_RESET_TRG5"),
    ("DAC_CHX_TRG", "HRTIM_DAC_RESET_TRG6"), ("DAC_CHX_TRG", "HRTIM_DAC_TRG1"),
    ("DAC_CHX_TRG", "HRTIM_DAC_TRG2"), ("DAC_CHX_TRG", "HRTIM_DAC_TRG3"),
    ("DAC_CHX_TRG", "LPTIM1_CH1"), ("DAC_CHX_TRG", "PLAY1_OUT0"), ("DAC_CHX_TRG", "PLAY1_OUT1"),
    ("DAC_CHX_TRG", "PLAY1_OUT2"), ("DAC_CHX_TRG", "PLAY1_OUT3"), ("DAC_CHX_TRG", "PLAY1_OUT4"),
    ("DAC_CHX_TRG", "PLAY1_OUT5"), ("DAC_CHX_TRG", "PLAY1_OUT6"), ("DAC_CHX_TRG", "PLAY1_OUT7"),
    ("DAC_CHX_TRG", "TIM12_TRGO"), ("DAC_CHX_TRG", "TIM15_TRGO"), ("DAC_CHX_TRG", "TIM1_TRGO"),
    ("DAC_CHX_TRG", "TIM20_TRGO"), ("DAC_CHX_TRG", "TIM26_TRGO"), ("DAC_CHX_TRG", "TIM27_TRGO"),
    ("DAC_CHX_TRG", "TIM6_TRGO"), ("DAC_CHX_TRG", "TIM7_TRGO"), ("DAC_CHX_TRG", "TIM8_TRGO"),
    ("DAC_CHX_TRG", "TIM9_TRGO"),
    ("DAC_INC_CHX_TRG", "EXTI10"), ("DAC_INC_CHX_TRG", "HRTIM_DAC_STEP_TRG1"),
    ("DAC_INC_CHX_TRG", "HRTIM_DAC_STEP_TRG2"), ("DAC_INC_CHX_TRG", "HRTIM_DAC_STEP_TRG3"),
    ("DAC_INC_CHX_TRG", "HRTIM_DAC_STEP_TRG4"), ("DAC_INC_CHX_TRG", "HRTIM_DAC_STEP_TRG5"),
    ("DAC_INC_CHX_TRG", "HRTIM_DAC_STEP_TRG6"), ("DAC_INC_CHX_TRG", "LPTIM1_CH1"),
    ("DAC_INC_CHX_TRG", "PLAY1_OUT10"), ("DAC_INC_CHX_TRG", "PLAY1_OUT11"),
    ("DAC_INC_CHX_TRG", "PLAY1_OUT12"), ("DAC_INC_CHX_TRG", "PLAY1_OUT13"),
    ("DAC_INC_CHX_TRG", "PLAY1_OUT14"), ("DAC_INC_CHX_TRG", "PLAY1_OUT15"),
    ("DAC_INC_CHX_TRG", "PLAY1_OUT8"), ("DAC_INC_CHX_TRG", "PLAY1_OUT9"),
    ("DAC_INC_CHX_TRG", "TIM12_TRGO"), ("DAC_INC_CHX_TRG", "TIM15_TRGO"),
    ("DAC_INC_CHX_TRG", "TIM1_TRGO"), ("DAC_INC_CHX_TRG", "TIM1_TRGO2"),
    ("DAC_INC_CHX_TRG", "TIM20_TRGO"), ("DAC_INC_CHX_TRG", "TIM20_TRGO2"),
    ("DAC_INC_CHX_TRG", "TIM26_TRGO"), ("DAC_INC_CHX_TRG", "TIM27_TRGO"),
    ("DAC_INC_CHX_TRG", "TIM2_TRGO"), ("DAC_INC_CHX_TRG", "TIM3_TRGO"),
    ("DAC_INC_CHX_TRG", "TIM4_TRGO"), ("DAC_INC_CHX_TRG", "TIM5_TRGO"),
    ("DAC_INC_CHX_TRG", "TIM6_TRGO"), ("DAC_INC_CHX_TRG", "TIM7_TRGO"),
    ("DAC_INC_CHX_TRG", "TIM8_TRGO"), ("DAC_INC_CHX_TRG", "TIM8_TRGO2"),
    ("DAC_INC_CHX_TRG", "TIM9_TRGO"),
];
