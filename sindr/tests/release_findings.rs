//! Design data that must not go missing, nets that must not join, and a
//! run that must end.

#![cfg(all(feature = "library", feature = "spice"))]

use sindr::Variant;
use std::sync::mpsc;
use std::time::Duration;

use sindr::design::{Block, DesignError, Instance, Part, Ratings};
use sindr::element::{Resistor, VoltageSource};
use sindr::library::{Library, LibraryError};
use sindr::spice::{parse_str, to_netlist};
use sindr::{
    check_ratings, solve_op, solve_transient, Circuit, CircuitElement, RatingStatus,
    TransientConfig,
};

fn resistor(id: &str, a: &str, b: &str, ohms: f64) -> CircuitElement {
    CircuitElement::Resistor(Resistor {
        id: id.into(),
        nodes: [a.into(), b.into()],
        resistance: ohms,
    })
}

/// 10 V from `in` to `gnd`.
fn circuit() -> Circuit {
    let supply = VoltageSource::dc("V1", ["in", "gnd"], 10.0).into();
    Circuit::new("gnd", vec![supply])
}

fn library(text: &str) -> Library {
    let mut lib = Library::new();
    lib.load_str(text).unwrap();
    lib
}

fn power(watts: f64) -> Ratings {
    Ratings {
        power: Some(watts),
        ..Ratings::default()
    }
}

/// The status of every check on `part`.
fn statuses(c: &Circuit, part: &str) -> Vec<RatingStatus> {
    let report = check_ratings(c, &solve_op(c).unwrap()).unwrap();
    let of_part = report.checks.iter().filter(|k| k.part == part);
    of_part.map(|k| k.status).collect()
}

/// A Schmitt trigger with no capacitance switches at an instant, so Newton
/// fails down to the shortest step, also on one that lands on a breakpoint.
#[test]
fn a_run_that_cannot_converge_on_a_landing_step_ends() {
    for delay in 1..10 {
        let deck = format!(
            "schmitt\n.model n npn(is=1e-14 bf=100)\nVCC vcc 0 12\n\
             VIN in 0 PULSE(0 6 {delay}m 1n 1n 4m 20m)\nRB in b1 1k\nRC1 vcc c1 4.7k\n\
             RC2 vcc c2 1k\nR1 c1 b2 10k\nR2 b2 0 10k\nRE e 0 470\nQ1 c1 b1 e n\n\
             Q2 c2 b2 e n\n.end\n"
        );
        let circuit = parse_str(&deck).unwrap().circuit;
        let (done, ended) = mpsc::channel();
        std::thread::spawn(move || {
            // An error is an answer too.
            let _ = solve_transient(&circuit, &TransientConfig::new(10e-3, 1e-3));
            let _ = done.send(());
        });
        let ended = ended.recv_timeout(Duration::from_secs(20));
        assert!(ended.is_ok(), "still running with a delay of {delay} ms");
    }
}

#[test]
fn naming_an_element_keeps_the_ratings_its_block_gives_it() {
    let mut c = circuit();
    let mut block = Block {
        ports: vec!["a".into()],
        body: Variant {
            components: vec![resistor("R", "a", "gnd", 100.0)],
            ..Variant::default()
        },
        ..Block::default()
    };
    let rated = Part {
        ratings: power(0.1),
        ..Part::default()
    };
    block.body.parts.insert("R".into(), rated);
    c.blocks.insert("b".into(), block);
    c.instances.push(Instance::new("X1", "b", ["in"]));
    let named = Part {
        reference: Some("R7".into()),
        ..Part::default()
    };
    c.parts.insert("X1.R".into(), named);
    assert_eq!(statuses(&c, "X1.R"), [RatingStatus::Exceeded]);
    let flat = c.flatten().unwrap();
    assert_eq!(flat.parts["X1.R"].reference.as_deref(), Some("R7"));
    // A rating given from outside still wins.
    c.parts.get_mut("X1.R").unwrap().ratings = power(5.0);
    assert_eq!(statuses(&c, "X1.R"), [RatingStatus::Within]);
}

#[test]
fn part_data_at_the_top_of_a_file_is_for_every_variant() {
    let body = |v: &str, ohms: f64| {
        format!(
            "[[variants.{v}.body]]\ntype = \"resistor\"\nid = \"R1\"\nnodes = [\"A\", \"m\"]\n\
             resistance = {ohms}\n[[variants.{v}.body]]\ntype = \"resistor\"\nid = \"R2\"\n\
             nodes = [\"m\", \"B\"]\nresistance = 1.0\n"
        )
    };
    let lib = library(&format!(
        "format = \"0.1\"\n[module]\nname = \"M\"\npins = [\"A\", \"B\"]\n\
         [parts.R1]\nratings = {{ power = 0.1 }}\n{}{}\
         [variants.three.parts.R1]\nreference = \"R9\"\n{}",
        body("one", 100.0),
        body("two", 120.0),
        body("three", 130.0)
    ));
    for variant in ["one", "two", "three"] {
        let mut c = circuit();
        let m = Instance::new("M1", "M", ["in", "gnd"]).with_variant(variant);
        c.place(&lib, m).unwrap();
        let found = statuses(&c, "M1.R1");
        assert_eq!(found, [RatingStatus::Exceeded], "variant {variant}");
    }
}

/// Parts `PA` and `PB`, each a vendor model in a file of its own.
fn vendor(pa: &'static str, pb: &'static str) -> Library {
    let mut lib = Library::new();
    for name in ["PA", "PB"] {
        lib.load_str(&format!(
            "format = \"0.1\"\n[part]\nname = \"{name}\"\npins = [\"A\", \"B\"]\n\
             [variants.v]\nsubckt = {{ file = \"{name}\", name = \"X\", pins = [\"A\", \"B\"] }}\n"
        ))
        .unwrap();
    }
    lib.with_model_resolver(move |file| Some(if file == "PA" { pa } else { pb }.into()))
}

#[test]
fn a_vendor_models_global_never_joins_another_parts_own_net() {
    let lib = vendor(
        ".subckt X a b\nR1 a vdd 1k\nR2 vdd b 1k\n.ends\n",
        ".global vdd\n.subckt X a b\nR1 a vdd 1k\nR2 vdd b 1k\n.ends\n",
    );
    let a = |id: &str| Instance::new(id, "PA", ["in", "gnd"]);
    let b = |id: &str| Instance::new(id, "PB", ["in", "gnd"]);
    let mut c = circuit();
    c.place(&lib, a("U1")).unwrap();
    let before = c.clone();
    let e = c.place(&lib, b("U2")).unwrap_err();
    assert!(matches!(e, LibraryError::Model { .. }), "{e}");
    assert!(e.to_string().contains("vdd"), "{e}");
    assert_eq!(c, before);
    // The other way round each keeps its own, however often it's placed.
    let mut c = circuit();
    for i in [b("U1"), a("U2"), b("U3"), a("U4")] {
        c.place(&lib, i).unwrap();
    }
    assert_eq!(c.globals, ["vdd"]);
    let op = solve_op(&c).unwrap();
    assert!((op.current("V1").unwrap().abs() - 0.02).abs() < 1e-9);

    // Both in one module, read in the same call.
    let mut lib = lib;
    lib.load_str(
        "format = \"0.1\"\n[module]\nname = \"M\"\npins = [\"A\", \"B\"]\n\
         [[instances]]\nid = \"U1\"\nblock = \"PA\"\nnodes = [\"A\", \"B\"]\n\
         [[instances]]\nid = \"U2\"\nblock = \"PB\"\nnodes = [\"A\", \"B\"]\n",
    )
    .unwrap();
    let mut c = circuit();
    let e = c.place(&lib, Instance::new("M1", "M", ["in", "gnd"]));
    assert!(matches!(e, Err(LibraryError::Model { .. })), "{e:?}");
}

#[test]
fn placing_a_vendor_model_says_what_was_left_out_of_it() {
    let lib = vendor(
        ".subckt X a b\nR1 a b 1k\nZ1 a b b foo\n.ends\nR9 q 0 1k\n",
        ".subckt X a b\nR1 a b 1k\n.ends\n",
    );
    let mut c = circuit();
    let left_out = c
        .place(&lib, Instance::new("U1", "PA", ["in", "gnd"]))
        .unwrap();
    assert_eq!(left_out.len(), 2, "{left_out:?}");
    assert!(left_out.iter().all(|w| w.component == "U1"));
    assert!(left_out.iter().any(|w| w.message.contains("outside any")));
    let whole = c.place(&lib, Instance::new("U2", "PB", ["in", "gnd"]));
    assert_eq!(whole, Ok(vec![]));
}

#[test]
fn a_deck_leaves_out_what_is_not_fitted() {
    let mut c = circuit();
    let body = vec![
        resistor("R1", "a", "gnd", 1e3),
        resistor("R2", "a", "gnd", 10.0),
    ];
    let mut block = Block {
        ports: vec!["a".into()],
        body: Variant {
            components: body,
            ..Variant::default()
        },
        ..Block::default()
    };
    block.body.when.insert("R2".into(), "0".into());
    c.blocks.insert("b".into(), block);
    c.instances.push(Instance::new("X1", "b", ["in"]));
    let deck = to_netlist(&c, "t").unwrap();
    // And the parser reads the dotted name it writes instead.
    let read = parse_str(&deck).unwrap().circuit;
    let op = solve_op(&read).unwrap();
    assert!(
        (op.current("v1").unwrap().abs() - 0.01).abs() < 1e-9,
        "{deck}"
    );
}

#[test]
fn every_card_takes_the_names_a_deck_is_written_with() {
    let deck = "t\nVX1.~A in 0 DC 10\nRX1.R1 in 0 1k\nFX1.F1 0 o VX1.~A 2\nRL o 0 1k\n\
                LX1.L1 p 0 1m\nLX1.L2 q 0 1m\nKX1.K LX1.L1 LX1.L2 0.9\nRP p 0 1\nRQ q 0 1\n\
                .dc VX1.~A 0 5 1\n.tf i(VX1.~A) VX1.~A\n.noise v(o) VX1.~A dec 1 1 10\n.end\n";
    let read = parse_str(deck).unwrap();
    assert!(read.circuit.components.iter().any(|e| e.id() == "rx1.r1"));
}

#[test]
fn a_drain_current_rating_can_follow_a_parameter() {
    let text = r#"
format = "0.1"
[part]
name = "Q"
pins = ["D", "G", "S"]
ratings = { id = "{imax}", vds = 60 }
[params]
imax = { default = 2.0 }
[[body]]
type = "mosfet"
id = "M"
kind = "nmos"
nodes = ["D", "G", "S"]
"#;
    let mut c = circuit();
    let q = Instance::new("Q1", "Q", ["in", "in", "gnd"]).with_param("imax", 3.0);
    c.place(&library(text), q).unwrap();
    assert_eq!(c.flatten().unwrap().parts["Q1"].ratings.id, Some(3.0));
}

#[test]
fn an_instance_in_json_binds_by_name_alone() {
    let json = r#"{ "id": "R1", "block": "R", "nets": { "1": "a", "2": "b" } }"#;
    let read: Instance = serde_json::from_str(json).unwrap();
    assert_eq!(read.nets["2"], "b");
    assert!(read.nodes.is_empty());
}

#[test]
fn nesting_with_no_elements_has_a_size_too() {
    // 2^40 placements of nothing.
    let mut c = Circuit::new("gnd", vec![]);
    for k in 0..40 {
        let child = |id| Instance::new(id, format!("b{}", k + 1), Vec::<String>::new());
        let block = Block {
            body: Variant {
                instances: vec![child("X1"), child("X2")],
                ..Variant::default()
            },
            ..Block::default()
        };
        c.blocks.insert(format!("b{k}"), block);
    }
    c.blocks.insert("b40".into(), Block::default());
    c.instances
        .push(Instance::new("X", "b0", Vec::<String>::new()));
    assert!(matches!(c.flatten(), Err(DesignError::TooLarge)));
}
