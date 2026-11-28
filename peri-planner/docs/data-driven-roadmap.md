# peri-planner — Data-Driven Generalization Roadmap

Goal: lift the deep planner (analog/HRTIM fabric solver, impact-aware pin picker,
typed Comms/Timers cards) from **G474-only** to **any STM32**, driven by data not
hand-coded arms.

Produced by a 6-analyst code-grounded review (2026-07-19). Every load-bearing
claim below was verified against current source. **Scope decision (agreed with
user): do Tier 1 + mechanical Tier 2 as one sweep; STOP before the data-gated /
XL / non-priority Tier 3 — pick those up à la carte only if the H7/F3 sources are
ever fetched and those families matter.**

## Progress (2026-07-19)

- **T1.4 DONE** (commit `53183c4`) — `src/triggers.rs` interprets the per-peripheral
  `RawTrigger` data into structured routes; surfaced in the Inventory view; lights
  up for every extracted family (H523 verified). Dead `ChipFabric.tim_to_*_trigger`
  fields removed.
- **T1.2 DONE** (commit `9734aa9`) — `src/cascade.rs` generic Direct/Cascade/Blocked
  engine; `pin_map_view` now impact-aware for H5/C5/any-STM32 (was free-pin-only).
  Delivered on the generic `SignalId`+`H523Design` model — **NOT** via the risky
  T1.1 Signal-bridge deletion.
- **T1.1 REASSESSED → deprioritised.** With T1.2 built on the generic model, deleting
  the typed `Signal` enum buys ~nothing functional (it's the G474 picker's natural
  carrier; the generic families already bypass it). Matches the earlier
  well-reasoned conclusion. It's now pure ~246-ref cleanup — do only if the enum's
  removal is wanted for its own sake.
- **STM32G564 added** (R/M/V): generic planner + `fabric_data_g5` (RM0514-cited
  HRTIM/COMP/DAC/OPAMP/trigger tables). It is the 2nd HRTIM fabric with data, so
  T3.2 now has a payoff; the deep (typed) planner is still G474-only.
- **Remaining agreed scope:** non-G4 half of **T1.3** (generic Comms/Timers cards)
  + mechanical **Tier 2** (T2.1 fast_channels, T2.2 DMA-from-legs, T2.3 FDCAN/I3C
  demands, T2.6 interrupts→bind_interrupts, T2.7 COMP→TIM-via-fabric). T2.6 needs an
  extractor re-run; T2.7 is G4-data-gated (RM). None are keystones.

## The honest ceiling (read this first)

The limit is **data availability, not effort.**

- **True top-tier** (full DAC→COMP→EEV/FLT fabric solver + impact picker) is
  achievable for exactly **G4 (done), H7, F3** — HRTIM exists nowhere else in
  ST's line, and H7/F3 analog-fabric data lives behind **per-IP-version cubedb/RM
  PDF parsers that must be hand-built** (COMP→EEV is *verified absent* from the H7
  CubeMX modes XML).
- **Everything else** tops out at a strong tier: **generic planner + full trigger
  routing + (where COMP exists) timer-PWM / OCP analog** (the C531 pattern).
- Sobering for the priority families: **H523 has zero COMP**; **C5 metapac carries
  zero triggers**. Their realistic top is the generic planner + hand-cited
  timer-PWM — already largely built.

The pin/AF/role/DMA/interrupt/trigger substrate *is* present for all ~1600 parts,
so the **picker, comms/timers cards, codegen, and trigger planning generalize
almost fully** (Tier 1 + 2). The deep analog fabric is source-fragmented and
does not.

## Dependency graph — two keystones

1. **Signal-enum → `SignalId` refactor** (`pinout.rs:78-514`). The prerequisite
   gating every deep view (picker, comms/timers, fabric, `requirements.rs`
   solver), all funnelling through the closed G474-sized `Signal` enum via
   `signal_to_metapac`/`metapac_to_signal` (`pinout.rs:202,335`). The generic
   replacement (`mcu_pinout.rs`, `SignalId = {peripheral:&str, role:&str}`)
   **already exists, is proven byte-equivalent for G474, and already resolves
   C531** (equivalence tests `pinout.rs:658/680/736`). Demolition of a
   proven-redundant layer, not a leap. Splits into:
   - **Track A — pin/UI**: kill the bridge, re-key Design's locks off `SignalId`
     → picker + comms/timers fall to nearly any family *cheaply* (data 100%
     present).
   - **Track B — solver**: `requirements.rs` (2792 lines, `Resource`/`Assignment`
     /`normalize`) is a deep coupling gated on G4-only fabric data. Structural
     unblock only; a *G4/H7 ceiling* problem, not effort.
2. **Activate the dead `RawTrigger` data** (independent, no refactor dependency).
   ~2500 committed-but-unread lines already carry TIM/HRTIM/COMP→ADC/DAC trigger
   routing for **G474 and H523**. `tim_to_adc_trigger`/`tim_to_dac_trigger` are
   `&[]` today (`mcu.rs:305-307`); only writer is `desc_asset.rs:88 triggers:&[]`.

## Tier 1 — keystones & highest leverage (do all)

| ID | What | Effort | Data source | Unlocks | Depends |
|----|------|--------|-------------|---------|---------|
| **T1.4** | String-parse `raw.triggers` → `ChipFabric.tim_to_{adc,dac}_trigger` | M | metapac (already extracted: 429 rows/chip G474, 8 H523; **C5=0**, stays hand-cited) | Data-driven TIM/HRTIM→ADC/DAC trigger view, G4+H523+any future family | none |
| **T1.1** | Delete `signal_to_metapac`/`metapac_to_signal`; re-key `Design` locks off `SignalId` (`requirements.rs:283-409,1519,1774-1872,2284`) | M | metapac `RawPin.signal` (all ~1600 parts) | Prereq for T1.2/T1.3; removes ~430 hand arms | none |
| **T1.3** | Comms/Timers cards over `peripherals_with_pins(raw)` not `SpiId::ALL`/`TimId::ALL`; channel count from `TimerInstance.channels`, adv/gp from `classify_timer` (`mcu.rs:571-594`); promote `select.rs::kind_options` to `pub` | M | metapac (fully present all families) | H523/C5A3/C531/any get structured per-instance cards | non-G4 half: none; retire G4 view: T1.1 |
| **T1.2** | Extract the cascade engine (`find_relocation_chain`/`compute_alt_pin_move`/Direct-Semantic-Cascade-Blocked, `picker.rs:315-556`) into a `SignalId`-keyed module; keep AdcConversion/HRTIM branches behind `descriptor.hrtim.is_some()` | L | derivable (`pins_for`/`signals_on`/locks) | **Marquee win**: impact-aware cascade/swap for H5/C5/any part | T1.1 |

**First moves (parallel, no cross-dependency): T1.4 + T1.1 + non-G4 T1.3.**
Then T1.2. Ordering: T1.2 needs T1.1.

## Tier 2 — broad, bounded wins (do the mechanical ones)

- **T2.1 (S)** read `fast_channels` from `descriptor.adcs[]` not `g474::is_fast_adc_channel` (`g474.rs:391`). *Mechanism* now; per-family *values* = datasheet transcription (user's hand-work).
- **T2.2 (S)** DMA count from `descriptor.dma_routes(peri).len()` not `dma_channels_per_instance` (`select.rs:105-111`).
- **T2.3 (S)** add FDCAN + I3C `DEMAND_KINDS` (`select.rs:633`) — FDCAN half-wired already.
- **T2.7 (M)** route COMP→TIM pickers through `ChipFabric` (`timers_view.rs:160-204` offers unreachable comparators today — correctness fix; C531 already filters).
- **T2.4 (M)** carry DMA channel **names** into the asset (`desc_asset.rs:93 chans:&[]`) — schema+generator change; names verified present all families (base-index differs → must carry verbatim). Prereq for lineup-wide named codegen DMA.
- **T2.5 (M)** emit comms tx/rx DMA in codegen (`pin_plan.rs:346-377` ADC-only). Needs T2.4 for asset path.
- **T2.6 (L)** extract interrupts → `bind_interrupts!` (`Placement.irqs` always `Vec::new()`); `core.interrupts` (101 on G474) + per-peripheral IRQs verified available and discarded. Biggest remaining codegen hand-fill.
- **T2.8 (L)** boards from CubeMX `db/mcu/boards/*.xml` — **source not in checkout; must fetch.** Lower priority, gates nothing.

## Tier 3 — deep / last-mile (à la carte only, mostly data-gated)

- **T3.1** unify solvers onto `constraint.rs`. **C531 feasible now** (`rec_ocp`→`constraint::Requirement`, ~120 lines removed, no refactor dep). G4 = XL (needs T3.2).
- **T3.2 (XL)** `Resource`/`Assignment`/`RequirementSpec` → opaque tokens; `consumed()` (`requirements.rs:871-963`) is already a token generator. The true "any HRTIM chip gets deep planning" enabler — but gated on T1.1 + a 2nd fabric family's data. **Don't build before its payoff has data.**
- **T3.3 (L+M)** make `ChipFabric` the single fabric API (add `eevs_for_comp`/`flts_for_comp`, drop the `g474.rs` LazyLock veneer); move `ADC_TRIGGER_TO_ADC` (`g474.rs:513`) into `fabric_data` first (S).
- **T3.4 (L, per-IP-version)** H7 fabric. Crossbar→ADC-trigger IS in the H7 XML (generatable); **COMP→EEV is NOT (0 hits) → needs an RM0468 PDF parser.** cubedb not in checkout.
- **T3.5 (M each)** DAC→COMP + COMP→break for H5/H7/U5 from cubedb COMP modes (H5 verified present). **But helps H562/H563, NOT the priority H523 (zero COMP).**
- **T3.6** generic dual-ADC pairing / PCM-solver / `fabric_view` parameterization — de-risking work, low standalone value until a 2nd HRTIM fabric exists.

## Why not "just do all of it"

1. ROI cliff at Tier 3 — payoff concentrated on H7/F3/analog-rich-H5, none of them priority families.
2. Data not in checkout (T2.8, T3.4, T3.5) — must fetch sources + hand-build per-IP-version RM parsers; intersects the "author stm32-data by hand" policy.
3. Parts are datasheet transcription (T2.1 values, COMP→break RM) — user's hand-work, not code.
4. T3.2 is XL and only pays off once a 2nd fabric family has data (itself gated). Speculative.
