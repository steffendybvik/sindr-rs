//! Block parameters, bindings, pins and limits through the Rust API: the
//! refusals and builders the part files in `library.rs` don't reach.

use std::collections::BTreeMap;

use sindr::design::{
    Binding, Block, BlockParam, Instance, Limit, LimitKind, ParamValue, Part, PartBinding, Pin,
    PinKind, Ratings, Thermal,
};
use sindr::element::{Resistor, VoltageSource};
use sindr::{check_ratings, solve_op, Circuit, CircuitElement, DesignError};

fn resistor(id: &str, a: &str, b: &str) -> CircuitElement {
    CircuitElement::Resistor(Resistor {
        id: id.into(),
        nodes: [a.into(), b.into()],
        resistance: 1e3,
    })
}

/// A one-resistor block `B` with `params`, placed once as `X1` with `set`.
fn placed(
    params: BTreeMap<String, BlockParam>,
    set: &[(&str, ParamValue)],
    tweak: impl FnOnce(&mut Block),
) -> Circuit {
    let mut block = Block {
        ports: vec!["A".into(), "B".into()],
        components: vec![resistor("R", "A", "B")],
        params,
        ..Block::default()
    };
    tweak(&mut block);
    let mut c = Circuit::new("0", vec![resistor("RL", "out", "0")]);
    c.blocks.insert("B".into(), block);
    let mut x = Instance::new("X1", "B", ["out", "0"]);
    for (name, value) in set {
        x.params.insert((*name).into(), value.clone());
    }
    c.instances.push(x);
    c
}

fn params(list: &[(&str, BlockParam)]) -> BTreeMap<String, BlockParam> {
    list.iter().map(|(n, p)| ((*n).into(), p.clone())).collect()
}

#[cfg(feature = "serde")]
fn resistance(c: &Circuit, id: &str) -> f64 {
    let flat = c.flatten().unwrap();
    match flat.components.iter().find(|e| e.id() == id) {
        Some(CircuitElement::Resistor(r)) => r.resistance,
        other => panic!("no resistor {id}: {other:?}"),
    }
}

fn expr(s: &str) -> ParamValue {
    ParamValue::Expr(s.into())
}

#[test]
fn builders_make_the_declarations_they_say() {
    let n = BlockParam::new(2.0).with_range(1.0, 3.0).with_fixed();
    assert_eq!(n.default, ParamValue::Number(2.0));
    assert_eq!((n.min, n.max, n.fixed), (Some(1.0), Some(3.0), true));
    assert_eq!(BlockParam::flag(true).default, ParamValue::Bool(true));
    let c = BlockParam::choice("a", ["a", "b"]);
    assert_eq!(c.default, expr("a"));
    assert_eq!(c.choices, ["a", "b"]);
    let p = Pin::new("VOUT", ["2", "4"], PinKind::Passive);
    assert_eq!((p.name.as_str(), p.numbers.len()), ("VOUT", 2));
}

#[test]
#[cfg(feature = "serde")] // binding into an element field goes through serde
fn choices_and_flags_drive_bindings_and_presence() {
    let decl = params(&[
        ("size", BlockParam::choice("small", ["small", "big"])),
        ("fit", BlockParam::flag(true)),
        ("k", BlockParam::new(1.0)),
    ]);
    let tweak = |b: &mut Block| {
        b.components.push(resistor("R2", "A", "B"));
        b.derived.insert("r".into(), "{k * 2k}".into());
        b.derived.insert("label".into(), "size".into());
        b.bindings.push(Binding::new("R", "resistance", "r"));
        b.when.insert("R2".into(), "fit".into());
    };
    let c = placed(decl.clone(), &[], tweak);
    assert_eq!(resistance(&c, "X1.R"), 2e3);
    assert_eq!(c.flatten().unwrap().components.len(), 3);

    // A flag as a number, an expression or a bool; a choice by name.
    for off in [
        ParamValue::Number(0.0),
        expr("1 - 1"),
        ParamValue::Bool(false),
    ] {
        let c = placed(
            decl.clone(),
            &[("fit", off), ("size", expr("big")), ("k", expr("3"))],
            tweak,
        );
        assert_eq!(c.flatten().unwrap().components.len(), 2);
        assert_eq!(resistance(&c, "X1.R"), 6e3);
    }
}

#[test]
fn bad_instance_values_are_refused() {
    let decl = params(&[
        ("size", BlockParam::choice("small", ["small", "big"])),
        ("fit", BlockParam::flag(true)),
        ("k", BlockParam::new(1.0).with_range(0.0, 10.0)),
    ]);
    let refused =
        |set: &[(&str, ParamValue)]| placed(decl.clone(), set, |_| {}).flatten().unwrap_err();
    for set in [
        vec![("size", expr("huge"))],
        vec![("size", ParamValue::Number(1.0))],
        vec![("fit", ParamValue::Number(2.0))],
        vec![("fit", expr("nope +"))],
        vec![("k", ParamValue::Bool(true))],
        vec![("k", ParamValue::Number(f64::INFINITY))],
        vec![
            ("k", ParamValue::Number(1.0)),
            ("K", ParamValue::Number(2.0)),
        ],
    ] {
        assert!(
            matches!(refused(&set), DesignError::ParamValue { .. }),
            "{set:?}"
        );
    }
    assert!(matches!(
        refused(&[("k", ParamValue::Number(11.0))]),
        DesignError::ParamOutOfRange { .. }
    ));
}

#[test]
fn bad_declarations_are_refused() {
    let bad = |decl: BTreeMap<String, BlockParam>, tweak: fn(&mut Block)| {
        placed(decl, &[], tweak).flatten().unwrap_err()
    };
    let mut no_choices = BlockParam::choice("a", ["a"]);
    no_choices.choices.clear();
    let ranged = BlockParam::choice("a", ["a"]).with_range(0.0, 1.0);
    let stray = BlockParam::choice("c", ["a", "b"]);
    for decl in [no_choices, ranged, stray] {
        assert!(matches!(
            bad(params(&[("p", decl)]), |_| {}),
            DesignError::BadParam { .. }
        ));
    }
    for name in ["1st", "pi", "k"] {
        let e = placed(params(&[("k", BlockParam::new(1.0))]), &[], |b| {
            b.derived.insert(name.into(), "1".into());
        })
        .flatten()
        .unwrap_err();
        assert!(matches!(e, DesignError::BadParam { .. }), "{name}: {e}");
    }
    // Derived values that never resolve.
    let e = bad(params(&[]), |b| {
        b.derived.insert("a".into(), "b + 1".into());
        b.derived.insert("b".into(), "a + 1".into());
    });
    assert!(matches!(e, DesignError::ParamValue { .. }), "{e}");
}

#[test]
fn bad_bindings_and_conditions_are_refused() {
    let k = || params(&[("k", BlockParam::new(1.0))]);
    let tweaks: [fn(&mut Block); 7] = [
        // `waveform` is empty on a DC source: setting inside it makes a
        // table the source then refuses.
        |b| {
            b.components
                .push(VoltageSource::dc("V", ["A", "B"], 1.0).into());
            b.bindings.push(Binding::new("V", "waveform.x", "k"));
        },
        |b| b.bindings.push(Binding::new("RX", "resistance", "k")),
        |b| b.bindings.push(Binding::new("R", "id", "k")),
        |b| b.bindings.push(Binding::new("R", "resistance.x", "k")),
        |b| {
            b.when
                .insert("R".into(), "nope +".into())
                .map(drop)
                .unwrap_or(())
        },
        |b| {
            b.part = Some(Part::default());
            b.part_bindings.push(PartBinding::new("value", "nope +"));
        },
        |b| {
            b.part = Some(Part::default());
            b.part_bindings.push(PartBinding::new("ratings", "k"));
        },
    ];
    for (i, tweak) in tweaks.into_iter().enumerate() {
        let e = placed(k(), &[], tweak).flatten().unwrap_err();
        assert!(matches!(e, DesignError::Binding { .. }), "{i}: {e}");
    }
}

#[test]
#[cfg(feature = "serde")]
fn a_zero_value_binds_as_plain_zero() {
    let c = placed(params(&[("k", BlockParam::new(0.0))]), &[], |b| {
        b.part = Some(Part::default());
        b.part_bindings.push(PartBinding::new("value", "k"));
    });
    let flat = c.flatten().unwrap();
    assert_eq!(flat.parts["X1"].value.as_deref(), Some("0"));
}

#[test]
fn an_instance_inside_is_left_out_when_its_condition_is_zero() {
    let mut c = Circuit::new("0", vec![resistor("RL", "out", "0")]);
    c.blocks.insert(
        "leaf".into(),
        Block {
            ports: vec!["A".into()],
            components: vec![resistor("R", "A", "0")],
            ..Block::default()
        },
    );
    c.blocks.insert(
        "B".into(),
        Block {
            ports: vec!["A".into()],
            params: params(&[("fit", BlockParam::flag(false))]),
            instances: vec![Instance::new("X2", "leaf", ["A"])],
            when: [("X2".to_string(), "fit".to_string())].into(),
            ..Block::default()
        },
    );
    c.instances.push(Instance::new("X1", "B", ["out"]));
    assert_eq!(c.flatten().unwrap().components.len(), 1);
}

#[test]
fn a_choice_passes_down_from_its_parent() {
    let size = || BlockParam::choice("small", ["small", "big"]);
    let mut c = Circuit::new("0", vec![resistor("RL", "out", "0")]);
    c.blocks.insert(
        "leaf".into(),
        Block {
            ports: vec!["A".into()],
            components: vec![resistor("R", "A", "0")],
            params: params(&[("size", size())]),
            ..Block::default()
        },
    );
    let mut child = Instance::new("X2", "leaf", ["A"]);
    child.params.insert("size".into(), expr("size"));
    c.blocks.insert(
        "B".into(),
        Block {
            ports: vec!["A".into()],
            params: params(&[("size", size())]),
            instances: vec![child],
            ..Block::default()
        },
    );
    let mut x1 = Instance::new("X1", "B", ["out"]);
    x1.params.insert("size".into(), expr("big"));
    c.instances.push(x1.clone());
    c.flatten().unwrap();
    x1.params.insert("size".into(), expr("huge"));
    c.instances[0] = x1;
    assert!(matches!(
        c.flatten().unwrap_err(),
        DesignError::ParamValue { .. }
    ));
}

#[test]
fn bad_limits_name_their_kind() {
    for (kind, pins) in [
        (LimitKind::Voltage, vec!["A"]),
        (LimitKind::Current, vec!["A", "B"]),
        (LimitKind::Power, vec!["A"]),
        (LimitKind::Current, vec!["C"]),
    ] {
        let mut limit = Limit::power(1.0);
        limit.kind = kind;
        limit.pins = pins.into_iter().map(Into::into).collect();
        let c = placed(params(&[]), &[], move |b| {
            b.part = Some(Part {
                limits: vec![limit],
                ..Part::default()
            });
        });
        let e = c.flatten().unwrap_err();
        assert!(matches!(e, DesignError::BadLimit { .. }), "{e}");
    }
}

#[test]
fn two_current_limits_on_one_pin_share_a_sense_source() {
    let c = placed(params(&[]), &[], |b| {
        b.part = Some(Part {
            limits: vec![
                Limit::current("A", 1.0),
                Limit::current("A", 2.0).with_min(-2.0),
            ],
            ..Part::default()
        });
    });
    let flat = c.flatten().unwrap();
    let sense = flat
        .components
        .iter()
        .filter(|e| matches!(e, CircuitElement::VoltageSource(_)))
        .count();
    assert_eq!(sense, 1);
}

#[test]
fn a_heated_part_of_two_elements_checks_its_junction() {
    let mut c = Circuit::new(
        "0",
        vec![CircuitElement::VoltageSource(VoltageSource::dc(
            "V1",
            ["in", "0"],
            5.0,
        ))],
    );
    c.blocks.insert(
        "HOT".into(),
        Block {
            ports: vec!["A".into(), "B".into()],
            components: vec![resistor("R1", "A", "m"), resistor("R2", "m", "B")],
            part: Some(Part {
                ratings: Ratings {
                    tj_max: Some(398.15),
                    ..Ratings::default()
                },
                thermal: Some(Thermal {
                    rth_ja: Some(50.0),
                    ..Thermal::default()
                }),
                ..Part::default()
            }),
            ..Block::default()
        },
    );
    c.instances.push(Instance::new("U1", "HOT", ["in", "0"]));
    let op = solve_op(&c).unwrap();
    let r = check_ratings(&c, &op).unwrap();
    let tj = r
        .checks
        .iter()
        .find(|k| k.part == "U1" && k.rating == sindr::RatingKind::Tj)
        .unwrap_or_else(|| panic!("{:#?}", r.checks));
    assert_eq!(tj.status, sindr::RatingStatus::Within);
}

/// `X1`, a 1 kΩ block across a 10 V supply, with the user's own part data
/// for it in `parts`.
fn overridden(part: Part) -> Circuit {
    let mut c = placed(params(&[]), &[], |b| b.part = Some(Part::default()));
    c.components = vec![CircuitElement::VoltageSource(VoltageSource::dc(
        "V1",
        ["out", "0"],
        10.0,
    ))];
    c.parts.insert("X1".into(), part);
    c
}

#[test]
fn the_users_own_part_has_its_limits_checked() {
    let bad = Part {
        limits: vec![Limit::voltage("A", "NOPE", 6.0)],
        ..Part::default()
    };
    let e = overridden(bad).flatten().unwrap_err();
    assert!(matches!(e, DesignError::BadLimit { .. }), "{e}");
}

#[test]
fn a_parent_modules_part_data_is_the_one_checked() {
    // `Y` is a module holding `X1`, with its own `[parts.X1]` carrying a
    // bad limit: that's the part checked, and the error names the instance.
    let mut c = overridden(Part::default());
    c.parts.clear();
    let x1 = c.instances.remove(0);
    c.blocks.insert(
        "M".into(),
        Block {
            ports: vec!["out".into()],
            instances: vec![x1],
            parts: [(
                "X1".to_string(),
                Part {
                    limits: vec![Limit::voltage("A", "NOPE", 6.0)],
                    ..Part::default()
                },
            )]
            .into(),
            ..Block::default()
        },
    );
    c.instances.push(Instance::new("Y", "M", ["out"]));
    let e = c.flatten().unwrap_err();
    assert!(
        matches!(&e, DesignError::BadLimit { block, .. } if block == "Y.X1"),
        "{e}"
    );
}

#[test]
fn the_users_own_current_limit_is_measured() {
    let c = overridden(Part {
        limits: vec![Limit::current("A", 1e-3)],
        ..Part::default()
    });
    let op = solve_op(&c).unwrap();
    let r = check_ratings(&c, &op).unwrap();
    let i = r
        .checks
        .iter()
        .find(|k| k.part == "X1" && k.rating == sindr::RatingKind::Current)
        .unwrap_or_else(|| panic!("{:#?}", r.checks));
    assert_eq!(i.status, sindr::RatingStatus::Exceeded, "{i:?}");
    assert!((i.worst.unwrap() - 10e-3).abs() < 1e-9, "{i:?}");
}

#[test]
fn power_a_part_passes_on_doesnt_heat_it() {
    // Inside: a 5 V source driving 1 kΩ. The source delivers what the
    // resistor dissipates, so nothing enters the pins and nothing heats.
    let mut c = Circuit::new("0", vec![resistor("RL", "a", "0")]);
    c.blocks.insert(
        "SELF".into(),
        Block {
            ports: vec!["A".into()],
            components: vec![
                VoltageSource::dc("V", ["A", "0"], 5.0).into(),
                resistor("R", "A", "0"),
            ],
            part: Some(Part {
                thermal: Some(Thermal {
                    rth_ja: Some(50.0),
                    ..Thermal::default()
                }),
                ..Part::default()
            }),
            ..Block::default()
        },
    );
    c.instances.push(Instance::new("U1", "SELF", ["a"]));
    c.components[0] = CircuitElement::Resistor(Resistor {
        id: "RL".into(),
        nodes: ["a".into(), "0".into()],
        resistance: 1e12,
    });
    let op = solve_op(&c).unwrap();
    let rise = op.junction_temperatures["U1"] - 300.15;
    assert!(rise.abs() < 1e-6, "{rise} K");
}
