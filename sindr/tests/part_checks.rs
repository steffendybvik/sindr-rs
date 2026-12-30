//! Placed parts keep their checks and their wiring: no limit or rating goes
//! missing on the way to a report, and a pin is its pin whatever the
//! circuit's nets are called.

#![cfg(feature = "library")]

use sindr::design::{Block, Instance, Limit, Part, Ratings};
use sindr::element::{Resistor, VoltageSource};
use sindr::library::Library;
use sindr::variation::{ratings_over, Corners, MonteCarloConfig, Parameter, Sampling, Tolerance};
use sindr::Variant;
use sindr::{
    check_ratings, solve_op, solve_transient, Circuit, CircuitElement, RatingKind, RatingStatus,
    RatingsReport, TransientConfig, Waveform,
};

fn supply(node: &str, ground: &str, volts: f64) -> CircuitElement {
    VoltageSource::dc("V1", [node, ground], volts).into()
}

fn resistor(id: &str, a: &str, b: &str, ohms: f64) -> CircuitElement {
    CircuitElement::Resistor(Resistor {
        id: id.into(),
        nodes: [a.into(), b.into()],
        resistance: ohms,
    })
}

fn library(text: &str) -> Library {
    let mut lib = Library::new();
    lib.load_str(text).unwrap();
    lib
}

/// 2 kΩ from A to B as two resistors, each with its own rating.
fn two(header: &str) -> String {
    format!(
        r#"
format = "0.1"
[part]
name = "P"
pins = ["A", "B"]
{header}
[[body]]
type = "resistor"
id = "R1"
nodes = ["A", "m"]
resistance = 1000.0
[[body]]
type = "resistor"
id = "R2"
nodes = ["m", "B"]
resistance = 1000.0
[parts.R1]
ratings = {{ power = 1.0 }}
[parts.R2]
ratings = {{ power = 1.0 }}
"#
    )
}

/// 1 kΩ from A to B as one resistor.
fn one(pins: &str, header: &str, rest: &str) -> String {
    format!(
        r#"
format = "0.1"
[part]
name = "P"
pins = {pins}
{header}
[[body]]
type = "resistor"
id = "R"
nodes = ["A", "B"]
resistance = 1000.0
{rest}
"#
    )
}

const AB: &str = r#"["A", "B"]"#;

/// `text`'s part as `U1` across `volts`.
fn across(volts: f64, text: &str) -> Circuit {
    let mut c = Circuit::new("gnd", vec![supply("in", "gnd", volts)]);
    c.place(&library(text), Instance::new("U1", "P", ["in", "gnd"]))
        .unwrap();
    c
}

fn report(c: &Circuit) -> RatingsReport {
    check_ratings(c, &solve_op(c).unwrap()).unwrap()
}

/// The status of `part`'s check of `kind`, measured on `on`.
fn status(r: &RatingsReport, part: &str, kind: RatingKind, on: Option<&str>) -> RatingStatus {
    let found: Vec<_> = r
        .checks
        .iter()
        .filter(|c| c.part == part && c.rating == kind && c.on.as_deref() == on)
        .collect();
    assert_eq!(found.len(), 1, "{part} {kind:?} {on:?} in {r:#?}");
    found[0].status
}

#[test]
fn ratings_over_checks_every_pin_limit() {
    // Two voltage limits on one part, only the second passed, and a lowest.
    let mut c = across(
        10.0,
        &two(r#"limits = [
            { kind = "voltage", pins = ["A", "B"], max = 20.0 },
            { kind = "voltage", pins = ["B", "A"], min = -9.95 },
            { kind = "current", pin = "A", max = 0.1 },
        ]"#),
    );
    let tolerance = || vec![Tolerance::uniform("V1", Parameter::Voltage, 0.01)];
    for sampling in [
        Sampling::MonteCarlo(MonteCarloConfig::new(tolerance(), 3)),
        Sampling::Corners {
            tolerances: tolerance(),
            which: Corners::All,
        },
    ] {
        let spread = ratings_over(&c, &sampling, solve_op).unwrap();
        assert!(!spread.is_safe());
        let of = |on: &str| {
            let mut found = spread.checks.iter().filter(|k| k.on.as_deref() == Some(on));
            (found.next().unwrap(), found.next())
        };
        let (high, again) = of("A-B");
        assert_eq!((high.status, again), (RatingStatus::Within, None));
        assert_eq!(of("A").0.status, RatingStatus::Within);
        let (low, _) = of("B-A min");
        assert_eq!(low.status, RatingStatus::Exceeded);
        assert_eq!(low.limit, Some(-9.95));
    }
    // The worst of a lowest-value limit is the lowest over the runs.
    let corners = Sampling::Corners {
        tolerances: tolerance(),
        which: Corners::All,
    };
    let low = |c: &Circuit| {
        let spread = ratings_over(c, &corners, solve_op).unwrap();
        let k = spread
            .checks
            .iter()
            .find(|k| k.on.as_deref() == Some("B-A min"));
        k.unwrap().worst.unwrap()
    };
    assert!((low(&c) + 10.1).abs() < 1e-9);
    c.components[0] = supply("in", "gnd", -10.0);
    assert!((low(&c) - 9.9).abs() < 1e-9);
}

#[test]
fn a_flattened_design_never_passes_for_want_of_its_pins() {
    let c = across(
        10.0,
        &two(r#"limits = [
            { kind = "voltage", pins = ["A", "B"], max = 1.0 },
            { kind = "current", pin = "A", max = 0.001 },
            { kind = "power", max = 0.01 },
        ]"#),
    );
    let whole = report(&c);
    let flat = report(&c.flatten().unwrap());
    let volts = (RatingKind::Voltage, Some("A-B"));
    assert_eq!(
        status(&whole, "U1", volts.0, volts.1),
        RatingStatus::Exceeded
    );
    // Which nets A and B were on is lost; the source and the elements aren't.
    assert_eq!(
        status(&flat, "U1", volts.0, volts.1),
        RatingStatus::Unverified
    );
    for r in [&whole, &flat] {
        let current = status(r, "U1", RatingKind::Current, Some("A"));
        assert_eq!(current, RatingStatus::Exceeded);
        let power = status(r, "U1", RatingKind::Power, Some("part"));
        assert_eq!(power, RatingStatus::Exceeded);
    }
}

#[test]
fn a_part_without_a_primary_has_its_own_ratings_checked() {
    let r = report(&across(
        10.0,
        &two(r#"ratings = { power = 0.01, tj_max = 400.0, vds = 5.0 }
limits = [{ kind = "voltage", pins = ["A", "B"], max = 20.0 }]"#),
    ));
    // 10 V across 2 kΩ is 50 mW. With no thermal path there's no junction
    // temperature, and no one element `vds` could be about.
    let power = r.for_part("U1").find(|c| c.rating == RatingKind::Power);
    assert!((power.unwrap().worst.unwrap() - 0.05).abs() < 1e-9);
    let s = |kind| status(&r, "U1", kind, None);
    assert_eq!(s(RatingKind::Power), RatingStatus::Exceeded);
    assert_eq!(s(RatingKind::Tj), RatingStatus::Unverified);
    assert_eq!(s(RatingKind::Vds), RatingStatus::Unverified);
}

#[test]
fn a_current_limit_with_a_min_is_signed() {
    let file = |limit: &str| one(AB, &format!("ratings = {{ power = 2.0 }}\n{limit}"), "");
    let both = file(r#"limits = [{ kind = "current", pin = "A", min = -0.02, max = 0.04 }]"#);
    let at = |volts: f64| {
        let r = report(&across(volts, &both));
        let s = |on| status(&r, "U1", RatingKind::Current, Some(on));
        (s("A min"), s("A"))
    };
    use RatingStatus::{Exceeded, Within};
    assert_eq!(at(-30.0), (Exceeded, Within));
    assert_eq!(at(-10.0), (Within, Within));
    assert_eq!(at(30.0), (Within, Within));
    assert_eq!(at(50.0), (Within, Exceeded));
    // With only a max it is the size, either way.
    let size = file(r#"limits = [{ kind = "current", pin = "A", max = 0.02 }]"#);
    for volts in [-30.0, 30.0] {
        let r = report(&across(volts, &size));
        assert_eq!(status(&r, "U1", RatingKind::Current, Some("A")), Exceeded);
    }
}

#[test]
fn a_one_element_part_that_needs_no_rating_is_still_unverified() {
    let text = r#"
format = "0.1"
[part]
name = "P"
pins = ["INP", "INN", "OUT"]
[[body]]
type = "op_amp"
id = "X"
nodes = ["INP", "INN", "OUT"]
"#;
    let mut c = Circuit::new(
        "gnd",
        vec![supply("in", "gnd", 1.0), resistor("RL", "o", "gnd", 1e3)],
    );
    c.parts.insert(
        "RL".into(),
        Part {
            ratings: Ratings {
                power: Some(1.0),
                ..Ratings::default()
            },
            ..Part::default()
        },
    );
    c.place(&library(text), Instance::new("U1", "P", ["in", "o", "o"]))
        .unwrap();
    let r = report(&c);
    assert_eq!(
        status(&r, "U1", RatingKind::Power, None),
        RatingStatus::Unverified
    );
    assert!(!r.is_safe());
}

#[test]
fn a_pin_named_like_ground_is_the_pin() {
    let text = |limits: &str| one(r#"["A", "GND"]"#, limits, "").replace("\"B\"", "\"GND\"");
    for limits in [
        "",
        r#"limits = [{ kind = "current", pin = "GND", max = 1.0 }]"#,
    ] {
        let mut c = Circuit::new(
            "GND",
            vec![
                supply("in", "GND", 10.0),
                resistor("RS", "vsub", "GND", 1e3),
            ],
        );
        c.place(
            &library(&text(limits)),
            Instance::new("U1", "P", ["in", "vsub"]),
        )
        .unwrap();
        // Two 1 kΩ in series: the part's GND sits at 5 V, not shorted.
        let op = solve_op(&c).unwrap();
        assert!((op.voltage("vsub").unwrap() - 5.0).abs() < 1e-9);
        // And on ground itself it still solves.
        c.components.pop();
        c.instances[0] = Instance::new("U1", "P", ["in", "GND"]);
        let op = solve_op(&c).unwrap();
        assert!((op.component("U1").unwrap().power - 0.1).abs() < 1e-9);
    }
}

#[test]
fn a_plain_blocks_port_named_like_ground_is_ground_as_in_spice() {
    let mut c = Circuit::new(
        "0",
        vec![supply("in", "0", 10.0), resistor("RS", "sub", "0", 1e3)],
    );
    c.blocks.insert(
        "B".into(),
        Block {
            ports: vec!["a".into(), "0".into()],
            body: Variant {
                components: vec![resistor("R", "a", "0", 1e3)],
                ..Variant::default()
            },
            ..Block::default()
        },
    );
    c.instances.push(Instance::new("X1", "B", ["in", "sub"]));
    // A limit given for the instance from outside can't be sensed there.
    c.parts.insert(
        "X1".into(),
        Part {
            limits: vec![Limit::current("0", 1.0), Limit::current("a", 0.001)],
            ..Part::default()
        },
    );
    assert_eq!(
        c.flatten().unwrap().components.last().unwrap().nodes()[1],
        "0"
    );
    let r = {
        c.components.pop();
        c.instances[0] = Instance::new("X1", "B", ["in", "0"]);
        report(&c)
    };
    let s = |pin| status(&r, "X1", RatingKind::Current, Some(pin));
    assert_eq!(s("0"), RatingStatus::Unverified);
    assert_eq!(s("a"), RatingStatus::Exceeded);
}

#[test]
fn a_limit_on_a_pin_the_variant_leaves_open_reads_no_current() {
    let pins = r#"["A", "B", "EN"]"#;
    let limit = r#"limits = [{ kind = "current", pin = "EN", max = 0.01 }]"#;
    let part = one(pins, limit, "");
    let mut lib = library(&part);
    // A module with its own limit on a pin only the part's open pin is on.
    lib.load_str(
        r#"
format = "0.1"
[module]
name = "M"
pins = ["A", "B", "EN"]
limits = [{ kind = "current", pin = "EN", max = 0.01 }, { kind = "voltage", pins = ["EN", "B"], max = 5.0 }]
[[instances]]
id = "U1"
block = "P"
nodes = ["A", "B", "EN"]
[[body]]
type = "behavioural"
id = "B1"
nodes = ["A", "B"]
output = "current"
expr = "v(EN) * 0"
[[body]]
type = "vcvs"
id = "E1"
nodes = ["e", "B"]
control_nodes = ["EN", "B"]
gain = 0.5
[[body]]
type = "resistor"
id = "RE"
nodes = ["e", "B"]
resistance = 1000.0
"#,
    )
    .unwrap();
    for (block, path) in [("P", "X1"), ("M", "X1.U1")] {
        let mut c = Circuit::new("gnd", vec![supply("in", "gnd", 10.0)]);
        c.place(&lib, Instance::new("X1", block, ["in", "gnd", "in"]))
            .unwrap();
        let r = report(&c);
        let en = r.for_part(path).find(|k| k.on.as_deref() == Some("EN"));
        assert_eq!(en.unwrap().worst, Some(0.0));
        assert_eq!(en.unwrap().status, RatingStatus::Within);
        if block == "M" {
            let volts = status(&r, "X1", RatingKind::Voltage, Some("EN-B"));
            assert_eq!(volts, RatingStatus::Exceeded);
            // What only reads the open pin still reads the net it is on.
            let e = solve_op(&c).unwrap().voltage("X1.e").unwrap();
            assert!((e - 5.0).abs() < 1e-9);
        }
    }
}

#[test]
fn energy_a_capacitor_stores_is_not_heat() {
    let mut source = VoltageSource::dc("V1", ["in", "gnd"], 0.0);
    source.waveform = Some(Waveform::Sine {
        offset: 0.0,
        amplitude: 10.0,
        frequency: 1000.0,
        phase: 0.0,
    });
    let mut c = Circuit::new("gnd", vec![source.into()]);
    let text = r#"
format = "0.1"
[module]
name = "P"
pins = ["A", "B"]
ratings = { tj_max = 400.0 }
thermal = { rth_ja = 50.0 }
limits = [{ kind = "power", max = 0.5 }]
[[body]]
type = "capacitor"
id = "C"
nodes = ["A", "B"]
capacitance = 1e-5
[[body]]
type = "resistor"
id = "R"
nodes = ["A", "B"]
resistance = 1e3
"#;
    c.place(&library(text), Instance::new("U1", "P", ["in", "gnd"]))
        .unwrap();
    let run = solve_transient(&c, &TransientConfig::new(3e-3, 1e-5)).unwrap();
    let r = check_ratings(&c, &run).unwrap();
    let worst = |kind| {
        let mut own = r.for_part("U1").filter(|k| k.rating == kind);
        own.next().unwrap().worst.unwrap()
    };
    // Only the resistor's: 10 V peak across 1 kΩ is 0.1 W, 5 K above ambient.
    assert!((worst(RatingKind::Power) - 0.1).abs() < 1e-4);
    assert!((worst(RatingKind::Tj) - 305.15).abs() < 5e-3);
}

#[test]
fn the_headers_primary_holds_for_its_variants() {
    let variants = r#"primary = "R1"
ratings = { voltage = 1.0 }
[variants.a]
[[variants.a.body]]
type = "resistor"
id = "R1"
nodes = ["A", "m"]
resistance = 1000.0
[[variants.a.body]]
type = "resistor"
id = "R2"
nodes = ["m", "B"]
resistance = 1000.0
[variants.b]
[[variants.b.body]]
type = "resistor"
id = "R1"
nodes = ["A", "B"]
resistance = 1000.0
"#;
    let text = format!("format = \"0.1\"\n[part]\nname = \"P\"\npins = {AB}\n{variants}");
    for variant in ["a", "b"] {
        let mut c = Circuit::new("gnd", vec![supply("in", "gnd", 10.0)]);
        c.place(
            &library(&text),
            Instance::new("U1", "P", ["in", "gnd"]).with_variant(variant),
        )
        .unwrap();
        let r = report(&c);
        let volts = status(&r, "U1", RatingKind::Voltage, None);
        assert_eq!(volts, RatingStatus::Exceeded, "{variant}");
    }
}

#[test]
fn data_for_the_primary_element_is_the_parts_own() {
    let rest = r#"[parts.R]
reference = "R7"
fields = { tolerance = "1%" }
ratings = { power = 0.01, voltage = 50.0 }
thermal = { rth_ja = 100.0 }
limits = [{ kind = "voltage", pins = ["A", "B"], max = 5.0 }]
pins = [{ name = "A", numbers = ["1"] }]"#;
    // The tighter rating holds, whichever side it is on.
    let c = across(
        10.0,
        &one(AB, "ratings = { power = 1.0, voltage = 20.0 }", rest),
    );
    let part = c.flatten().unwrap().parts["U1"].clone();
    assert_eq!(part.ratings.power, Some(0.01));
    assert_eq!(part.ratings.voltage, Some(20.0));
    assert_eq!(part.value.as_deref(), Some("P"));
    assert_eq!(part.reference.as_deref(), Some("R7"));
    assert_eq!(part.fields["tolerance"], "1%");
    assert_eq!(part.pins.len(), 1);
    let numbered = one(r#"[{ name = "A", numbers = ["7"] }, "B"]"#, "", rest);
    let own = across(10.0, &numbered).flatten().unwrap();
    assert_eq!(own.parts["U1"].pins["A"].numbers, ["7"]);
    let op = solve_op(&c).unwrap();
    assert!((op.junction_temperatures["U1"] - 310.15).abs() < 1e-6);
    let r = check_ratings(&c, &op).unwrap();
    use RatingStatus::{Exceeded, Within};
    assert_eq!(status(&r, "U1", RatingKind::Power, None), Exceeded);
    assert_eq!(status(&r, "U1", RatingKind::Voltage, None), Within);
    assert_eq!(status(&r, "U1", RatingKind::Voltage, Some("A-B")), Exceeded);
}

#[test]
fn limits_a_module_sets_on_a_part_inside_it_are_checked() {
    let mut lib = library(&two(""));
    lib.load_str(
        r#"
format = "0.1"
[module]
name = "M"
pins = ["A", "B"]
[[instances]]
id = "U1"
block = "P"
nodes = ["A", "B"]
[parts.U1]
limits = [{ kind = "voltage", pins = ["A", "B"], max = 1.0 }, { kind = "current", pins = ["A"], max = 0.001 }]
"#,
    )
    .unwrap();
    let mut c = Circuit::new("gnd", vec![supply("in", "gnd", 10.0)]);
    c.place(&lib, Instance::new("M1", "M", ["in", "gnd"]))
        .unwrap();
    let r = report(&c);
    let s = |kind, on| status(&r, "M1.U1", kind, Some(on));
    assert_eq!(s(RatingKind::Voltage, "A-B"), RatingStatus::Exceeded);
    assert_eq!(s(RatingKind::Current, "A"), RatingStatus::Exceeded);
}

#[test]
fn data_from_outside_adds_to_a_parts_own() {
    let limits = r#"ratings = { power = 0.01 }
limits = [{ kind = "current", pin = "A", max = 0.001 }]"#;
    let mut lib = library(&two(limits));
    lib.load_str(
        r#"
format = "0.1"
[module]
name = "M"
pins = ["A", "B"]
[[instances]]
id = "U1"
block = "P"
nodes = ["A", "B"]
[parts.U1]
reference = "U12"
"#,
    )
    .unwrap();
    let mut c = Circuit::new("gnd", vec![supply("in", "gnd", 10.0)]);
    c.place(&lib, Instance::new("M1", "M", ["in", "gnd"]))
        .unwrap();
    use RatingStatus::{Exceeded, Within};
    let r = report(&c);
    assert_eq!(
        status(&r, "M1.U1", RatingKind::Current, Some("A")),
        Exceeded
    );
    assert_eq!(status(&r, "M1.U1", RatingKind::Power, None), Exceeded);
    let flat = c.flatten().unwrap();
    assert_eq!(flat.parts["M1.U1"].reference.as_deref(), Some("U12"));
    // What the user gives for the same rating or pins wins, looser or not.
    c.parts.insert(
        "M1.U1".into(),
        Part {
            ratings: Ratings {
                power: Some(1.0),
                ..Ratings::default()
            },
            limits: vec![Limit::current("A", 0.1)],
            ..Part::default()
        },
    );
    let r = report(&c);
    assert_eq!(status(&r, "M1.U1", RatingKind::Current, Some("A")), Within);
    assert_eq!(status(&r, "M1.U1", RatingKind::Power, None), Within);
}

#[test]
fn a_digital_pins_port_is_checked_once() {
    let pin = r#"{ "type": "digital_pin", "id": "U1.PA0", "nodes": ["pad", "vdd", "gnd"],
        "mode": "push_pull", "level": true, "port": "U1" }"#;
    let mut c = Circuit::new(
        "gnd",
        vec![
            supply("vdd", "gnd", 3.3),
            serde_json::from_str(pin).unwrap(),
            resistor("RL", "pad", "gnd", 1e3),
        ],
    );
    c.parts.insert(
        "U1".into(),
        Part {
            ratings: Ratings {
                current: Some(0.2),
                ..Ratings::default()
            },
            ..Part::default()
        },
    );
    let r = report(&c);
    assert_eq!(
        status(&r, "U1", RatingKind::Current, None),
        RatingStatus::Within
    );
}

#[test]
fn ratings_over_gives_the_failing_run_once() {
    // At most 0 V, and the same limit given for the primary as well.
    let limit = r#"limits = [{ kind = "voltage", pins = ["A", "B"], max = 0.0 }]"#;
    let mut c = across(-2.0, &one(AB, limit, &format!("[parts.R]\n{limit}")));
    c.components
        .push(VoltageSource::dc("V2", ["b", "gnd"], 3.0).into());
    c.instances[0] = Instance::new("U1", "P", ["in", "b"]);
    c.components[0] = supply("in", "gnd", 1.0);
    // V2 at 0.3 V then 5.7 V: A to B is 0.7 V, then -4.7 V.
    let corners = Sampling::Corners {
        tolerances: vec![Tolerance::uniform("V2", Parameter::Voltage, 0.9)],
        which: Corners::All,
    };
    let spread = ratings_over(&c, &corners, solve_op).unwrap();
    let on: Vec<_> = spread.checks.iter().filter(|k| k.on.is_some()).collect();
    assert_eq!(on.len(), 1);
    assert_eq!((on[0].run, on[0].exceeded_runs), (Some(0), 1));
    assert!((on[0].worst.unwrap() - 0.7).abs() < 1e-9);
}

#[test]
fn keys_for_others_are_ignored_in_nested_tables() {
    let text = |key: &str| {
        format!(
            r#"
format = "0.1"
[module]
name = "M"
pins = [{{ name = "A", numbers = ["1"], {key} }}, "B"]
limits = [{{ kind = "power", max = 1.0, {key} }}]
[params]
r = {{ default = 1e3, {key} }}
[variants.a]
provenance = {{ source = "fitted", {key} }}
[[variants.a.instances]]
id = "U1"
block = "P"
nodes = ["A", "B"]
{key}
[variants.v]
subckt = {{ file = "m.lib", name = "M", pins = ["A", "B"], {key} }}
[parts.U1]
limits = [{{ kind = "power", max = 1.0, {key} }}]
"#
        )
    };
    let load = |text: &str| Library::new().load_str(text).map_err(|e| e.to_string());
    load(&text(r#"x-note = "q""#)).unwrap();
    // Any other is a typo, with the line it is on.
    let e = load(&text(r#"label = "q""#)).unwrap_err();
    assert!(e.contains("label") && e.contains("line"), "{e}");
    // What is ignored changes nothing else.
    let lib = library(&text(r#"x-note = "q""#));
    let m = lib.get("M").unwrap();
    assert_eq!(m.params["r"].default, sindr::ParamValue::Number(1e3));
    assert_eq!(m.part.as_ref().unwrap().limits.len(), 1);
}

#[cfg(feature = "spice")]
mod spice {
    use super::*;
    use sindr::library::LibraryError;
    use sindr::spice::to_netlist;

    #[test]
    fn a_block_left_without_instances_exports() {
        let mut c = across(10.0, &one(AB, "", ""));
        c.instances.clear();
        c.components.push(resistor("RX", "in", "gnd", 1e3));
        assert!(c.flatten().unwrap().blocks.is_empty());
        let deck = to_netlist(&c, "t").unwrap();
        assert!(
            deck.contains("RX in 0 1000") && !deck.contains(".subckt"),
            "{deck}"
        );
    }

    #[test]
    fn a_pin_named_like_ground_exports_as_the_pin() {
        // A part with no primary, so only its pin's name asks for this.
        let text = two("").replace("\"B\"", "\"GND\"");
        let mut c = Circuit::new(
            "GND",
            vec![supply("in", "GND", 10.0), resistor("RS", "sub", "GND", 2e3)],
        );
        c.place(&library(&text), Instance::new("U1", "P", ["in", "sub"]))
            .unwrap();
        let deck = to_netlist(&c, "t").unwrap();
        assert!(deck.contains("U1.R2 U1.m sub 1000"), "{deck}");
    }

    const VENDOR: &str = r#"
[variants.vendor]
subckt = { file = "m.lib", name = "X", pins = ["A", "B"] }
"#;

    /// One native variant and a vendor's.
    fn with_vendor(primary: &str) -> String {
        format!(
            "format = \"0.1\"\n[part]\nname = \"P\"\npins = {AB}\ndefault_variant = \"own\"\n\
             [variants.own]\n{primary}\n[[variants.own.body]]\ntype = \"resistor\"\nid = \"R\"\n\
             nodes = [\"A\", \"B\"]\nresistance = 1000.0\n{VENDOR}"
        )
    }

    fn found(text: &str) -> Library {
        library(text).with_model_resolver(|_| Some(".subckt X a b\nR1 a b 2k\n.ends\n".into()))
    }

    #[test]
    fn a_vendor_model_needs_no_primary() {
        let text = with_vendor("primary = \"R\"");
        for lib in [library(&text), found(&text)] {
            let mut c = Circuit::new("gnd", vec![supply("in", "gnd", 10.0)]);
            c.place(&lib, Instance::new("U1", "P", ["in", "gnd"]))
                .unwrap();
            let op = solve_op(&c).unwrap();
            assert!((op.component("U1").unwrap().power - 0.1).abs() < 1e-9);
        }
    }

    #[test]
    fn finding_a_vendor_model_between_placements_is_no_conflict() {
        let text = with_vendor("");
        let own = |id: &str| Instance::new(id, "P", ["in", "gnd"]);
        let vendor = |id: &str| own(id).with_variant("vendor");
        let mut c = Circuit::new("gnd", vec![supply("in", "gnd", 10.0)]);
        c.place(&library(&text), own("U1")).unwrap();
        // Not found yet, so picking it is an error, and nothing changes.
        let before = c.clone();
        let missing = c.place(&library(&text), vendor("U2"));
        assert!(matches!(missing, Err(LibraryError::Model { .. })));
        assert_eq!(c, before);
        // Found, then gone again: the circuit keeps what it read.
        c.place(&found(&text), vendor("U2")).unwrap();
        c.place(&library(&text), vendor("U3")).unwrap();
        let op = solve_op(&c).unwrap();
        assert!((op.current("V1").unwrap().abs() - 0.02).abs() < 1e-9);
        // A model that changed is a different part once it is picked; one
        // not picked isn't read.
        let other = library(&text)
            .with_model_resolver(|_| Some(".subckt X a b\nR1 a b 3k\n.ends\n".into()));
        c.place(&other, own("U4")).unwrap();
        let conflict = c.place(&other, vendor("U5"));
        assert!(matches!(conflict, Err(LibraryError::Conflict(_))));
    }

    #[test]
    fn a_vendor_models_ground_is_the_circuits_whatever_the_pins_are_called() {
        let text = r#"
format = "0.1"
[part]
name = "P"
pins = ["IN", "OUT", "GND"]
[variants.vendor]
subckt = { file = "m.lib", name = "REG", pins = ["IN", "OUT", "~"] }
"#;
        let model = ".subckt REG in out com\nE1 x 0 in 0 0.5\nB1 y 0 V=v(x)+v(0)\nR1 y out 1k\n\
                     R2 x 0 1k\nR3 com 0 1k\n.ends\n";
        for ground in ["0", "gnd", "GND"] {
            let lib = library(text).with_model_resolver(move |_| Some(model.into()));
            let mut c = Circuit::new(
                ground,
                vec![
                    supply("in", ground, 10.0),
                    resistor("RL", "out", ground, 1e3),
                    resistor("RS", "sub", ground, 1e3),
                    resistor("RT", "sub", "in", 1e3),
                ],
            );
            c.place(&lib, Instance::new("U1", "P", ["in", "out", "sub"]))
                .unwrap();
            // Through JSON too: the body's ground is in its expressions.
            let c: Circuit = serde_json::from_str(&serde_json::to_string(&c).unwrap()).unwrap();
            let op = solve_op(&c).unwrap();
            let v = &op.node_voltages;
            assert!(
                (op.voltage("out").unwrap() - 2.5).abs() < 1e-6,
                "{ground} {v:?}"
            );
            assert!((op.voltage("sub").unwrap() - 5.0).abs() < 1e-6, "{ground}");
        }
    }
}

#[test]
fn a_part_pin_is_one_of_the_block_s_ports() {
    let mut c = across(10.0, &one(AB, "", ""));
    let block = c.blocks.get_mut("P").unwrap();
    block
        .part
        .get_or_insert_with(Part::default)
        .pins
        .insert("C".into(), sindr::Pin::default());
    assert_eq!(
        c.flatten().unwrap_err(),
        sindr::DesignError::UnknownPin {
            block: "P".into(),
            pin: "C".into()
        }
    );
}

#[test]
fn a_parts_table_lists_its_pins_as_the_header_does() {
    let pins = |list: &str| one(AB, "", &format!("[parts.R]\npins = {list}"));
    let own = across(10.0, &pins(r#"["1", { name = "2", numbers = ["9"] }]"#))
        .flatten()
        .unwrap();
    assert_eq!(own.parts["U1"].pins["2"].numbers, ["9"]);
    for (list, why) in [
        (r#"["1", "1"]"#, "twice"),
        (r#"[{ numbers = ["1"] }]"#, "no name"),
        ("[1]", "isn't a name"),
    ] {
        let err = Library::new().load_str(&pins(list)).unwrap_err();
        assert!(err.to_string().contains(why), "{list}: {err}");
    }
}

#[test]
fn a_parts_table_may_say_its_kind() {
    for kind in ["component", "module"] {
        let text = one(AB, "", &format!("[parts.R]\nkind = \"{kind}\""));
        Library::new()
            .load_str(&text)
            .unwrap_or_else(|e| panic!("{kind}: {e}"));
    }
}
