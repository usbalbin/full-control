//! Emits a `src/mcu_data/<chip>.rs` straight from stm32-data chip JSON, for
//! families the pinned metapac does not carry (STM32G5). Same output schema as
//! `extract.rs`.
//!
//!   cargo run --bin extract-json --features extract-json -- \
//!       <stm32-data>/build/data/chips/STM32G564VE.json src/mcu_data/g564v.rs \
//!       [--package LQFP100] [--cubemx2-pinout <dfp>/Descriptors/pinout/<file>.json]
//!
//! Pins are filtered to the GPIOs bonded in the chosen footprint (the chip JSON
//! lists the union over all footprints of the ordering code). With a CubeMX2
//! pinout, AF numbers stm32-data dropped are filled in from it.

#[path = "json_dma.rs"]
#[allow(dead_code)]
mod json_dma;

use serde_json::Value;
use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;

/// Register blocks stm32-data leaves empty. TIM26/TIM27: RM0514 chapter 43 (basic timers).
const BLOCK_FIXUPS: &[(&str, &str, &str)] = &[
    ("STM32G5", "TIM26", "TIM_BASIC"),
    ("STM32G5", "TIM27", "TIM_BASIC"),
];

/// "PA13(JTMS/SWDIO)" / "PC14-OSC32_IN(OSC32_IN)" -> "PA13" / "PC14".
fn pad_gpio(pad: &str) -> &str {
    let end = pad.find(['(', '-']).unwrap_or(pad.len());
    &pad[..end]
}

fn main() {
    let mut args = std::env::args().skip(1);
    let (Some(json_path), Some(out_path)) = (args.next(), args.next()) else {
        eprintln!(
            "usage: extract-json <chip.json> <out.rs> [--package NAME] [--cubemx2-pinout FILE]"
        );
        std::process::exit(2);
    };
    let mut package: Option<String> = None;
    let mut cubemx2: Option<String> = None;
    while let Some(a) = args.next() {
        match a.as_str() {
            "--package" => package = args.next(),
            "--cubemx2-pinout" => cubemx2 = args.next(),
            other => panic!("unknown arg {other}"),
        }
    }

    let v: Value = serde_json::from_str(&std::fs::read_to_string(&json_path).unwrap()).unwrap();
    let name = v["name"].as_str().unwrap();
    let family = v["family"].as_str().unwrap();

    let pkgs = v["packages"].as_array().unwrap();
    let pkg = match &package {
        Some(p) => pkgs
            .iter()
            .find(|x| x["package"] == p.as_str())
            .expect("package not in chip JSON"),
        None => &pkgs[0],
    };
    let pkg_name = pkg["package"].as_str().unwrap();
    let bonded: BTreeSet<&str> = pkg["pins"]
        .as_array()
        .unwrap()
        .iter()
        .flat_map(|p| {
            p["signals"]
                .as_array()
                .unwrap()
                .iter()
                .filter_map(|s| s.as_str())
        })
        .collect();

    // (pin, instance, signal) -> AF from CubeMX2 "alternate" signals.
    let mut cmx_af: BTreeMap<(String, String, String), u8> = BTreeMap::new();
    if let Some(path) = &cubemx2 {
        let c: Value = serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap();
        assert_eq!(
            c["characteristics"]["package_name"], pkg_name,
            "CubeMX2 pinout is for another package"
        );
        for s in c["signals"].as_array().unwrap() {
            let f = &s["function"];
            if f["type"] != "alternate" {
                continue;
            }
            let (Some(inst), Some(full), Some(pad), Some(id)) = (
                s["instance"].as_str(),
                s["name"].as_str(),
                s["die_pad"].as_str(),
                f["id"].as_str(),
            ) else {
                continue;
            };
            let sig = full
                .strip_prefix(inst)
                .and_then(|r| r.strip_prefix('_'))
                .unwrap_or(full);
            // CubeMX2 "I2S2_SDI" is stm32-data "I2S_SDI".
            let sig = match sig.strip_prefix("I2S") {
                Some(r) => format!("I2S{}", r.trim_start_matches(|c: char| c.is_ascii_digit())),
                None => sig.to_string(),
            };
            let af: u8 = id.trim_start_matches("AF").parse().unwrap();
            cmx_af.insert((pad_gpio(pad).to_string(), inst.to_string(), sig), af);
        }
    }

    let dma = json_dma::extract(&v);
    let core = &v["cores"][0];
    let mut body = String::new();
    let (mut n_peri, mut n_pins, mut n_filled, mut n_trg, mut n_legs) = (0, 0, 0, 0, 0);
    let mut notes: Vec<String> = Vec::new();
    for p in core["peripherals"].as_array().unwrap() {
        n_peri += 1;
        let pname = p["name"].as_str().unwrap();
        let block = p["registers"]["block"].as_str().or_else(|| {
            BLOCK_FIXUPS
                .iter()
                .find(|(f, n, _)| family.starts_with(f) && *n == pname)
                .map(|f| f.2)
        });
        let block = block.map_or("None".to_string(), |b| format!("Some({b:?})"));
        let address = p["address"].as_u64().unwrap_or(0);
        writeln!(body, "        RawPeripheral {{ name: {pname:?}, address: 0x{address:08x}, block: {block}, pins: &[").unwrap();
        for pin in p["pins"].as_array().into_iter().flatten() {
            let gpio = pin["pin"].as_str().unwrap();
            if !bonded.contains(gpio) {
                continue;
            }
            let signal = pin["signal"].as_str().unwrap();
            let mut af = pin["af"].as_u64().map(|a| a as u8);
            let key = (gpio.to_string(), pname.to_string(), signal.to_string());
            match (af, cmx_af.get(&key)) {
                (None, Some(&c)) => {
                    af = Some(c);
                    n_filled += 1;
                }
                (Some(a), Some(&c)) if a != c => notes.push(format!(
                    "AF mismatch {gpio} {pname}_{signal}: {a} vs CubeMX2 {c}"
                )),
                _ => {}
            }
            n_pins += 1;
            let af = af.map_or("None".to_string(), |a| format!("Some({a})"));
            writeln!(
                body,
                "            RawPin {{ pin: {gpio:?}, signal: {signal:?}, af: {af} }},"
            )
            .unwrap();
        }
        writeln!(body, "        ], triggers: &[").unwrap();
        for t in p["triggers"].as_array().into_iter().flatten() {
            n_trg += 1;
            writeln!(
                body,
                "            RawTrigger {{ signal: {:?}, source: {:?} }},",
                t["signal"].as_str().unwrap(),
                t["source"].as_str().unwrap()
            )
            .unwrap();
        }
        writeln!(body, "        ], dma: &[").unwrap();
        if let Some(by_signal) = dma.legs.get(pname) {
            for (signal, pools) in by_signal.iter().filter(|(_, p)| !p.is_empty()) {
                n_legs += 1;
                let list: Vec<String> = pools.iter().map(|c| format!("{c:?}")).collect();
                writeln!(
                    body,
                    "            RawDmaLeg {{ signal: {signal:?}, pools: &[{}] }},",
                    list.join(", ")
                )
                .unwrap();
            }
        }
        writeln!(body, "        ] }},").unwrap();
    }
    // CubeMX2 alternate functions on bonded pins that stm32-data lacks entirely.
    let have: BTreeSet<(String, String, String)> = core["peripherals"]
        .as_array()
        .unwrap()
        .iter()
        .flat_map(|p| {
            let pn = p["name"].as_str().unwrap().to_string();
            p["pins"].as_array().into_iter().flatten().map(move |x| {
                (
                    x["pin"].as_str().unwrap().to_string(),
                    pn.clone(),
                    x["signal"].as_str().unwrap().to_string(),
                )
            })
        })
        .collect();
    for k in cmx_af.keys().filter(|k| !have.contains(*k)) {
        notes.push(format!(
            "CubeMX2-only: {} {}_{} AF{}",
            k.0, k.1, k.2, cmx_af[k]
        ));
    }

    let mut imports = vec!["RawMcuData", "RawPeripheral", "RawPin"];
    if n_trg > 0 {
        imports.push("RawTrigger");
    }
    if n_legs > 0 {
        imports.push("RawDmaLeg");
    }
    if !dma.pools.is_empty() {
        imports.push("DmaPoolDef");
    }
    let mut out = String::new();
    writeln!(
        out,
        "// GENERATED by `cargo run --bin extract-json` — do not edit by hand."
    )
    .unwrap();
    writeln!(
        out,
        "// Source: stm32-data chip JSON {name} ({family}), {pkg_name} bonded pins{}.\n",
        if cubemx2.is_some() {
            "; missing AFs from the CubeMX2 pinout"
        } else {
            ""
        }
    )
    .unwrap();
    writeln!(out, "use crate::mcu_raw::{{{}}};\n", imports.join(", ")).unwrap();
    writeln!(out, "pub static RAW: RawMcuData = RawMcuData {{").unwrap();
    writeln!(
        out,
        "    name: {name:?},\n    family: {family:?},\n    peripherals: &["
    )
    .unwrap();
    out.push_str(&body);
    writeln!(out, "    ],\n    dma_pools: &[").unwrap();
    for (pool, chans) in &dma.pools {
        let names: Vec<String> = chans.iter().map(|c| format!("{c:?}")).collect();
        writeln!(
            out,
            "        DmaPoolDef {{ name: {pool:?}, channels: {}, chans: &[{}] }},",
            chans.len(),
            names.join(", ")
        )
        .unwrap();
    }
    writeln!(out, "    ],\n}};").unwrap();
    std::fs::write(&out_path, out).unwrap();

    for n in &notes {
        eprintln!("note: {n}");
    }
    println!(
        "wrote {out_path} ({n_peri} peripherals, {n_pins} pins on {pkg_name}, {n_filled} AFs filled, {n_trg} triggers, {n_legs} dma legs, {} pools)",
        dma.pools.len()
    );
}
