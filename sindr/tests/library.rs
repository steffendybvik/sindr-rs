//! Parts and modules from files, placed with parameters and simulated:
//! the made-up parts in `tests/parts/`.

#![cfg(feature = "library")]

use sindr::design::Instance;
use sindr::element::{Resistor, VoltageSource};
use sindr::library::{Library, LibraryError};
use sindr::Variant;
use sindr::{check_ratings, solve_op, Circuit, CircuitElement, DesignError, SimError};

fn library() -> Library {
    let mut lib = Library::new();
    let names = lib
        .load_dir(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/parts"))
        .unwrap();
    assert_eq!(names.len(), 6, "{names:?}");
    lib
}

fn supply(id: &str, node: &str, volts: f64) -> CircuitElement {
    VoltageSource::dc(id, [node, "gnd"], volts).into()
}

fn resistor(id: &str, a: &str, b: &str, ohms: f64) -> CircuitElement {
    CircuitElement::Resistor(Resistor {
        id: id.into(),
        nodes: [a.into(), b.into()],
        resistance: ohms,
    })
}

fn design_error(e: SimError) -> DesignError {
    match e {
        SimError::Design(d) => d,
        other => panic!("not a design error: {other}"),
    }
}

#[test]
fn a_divider_of_two_placed_resistors() {
    let lib = library();
    let mut c = Circuit::new("gnd", vec![supply("V1", "in", 5.0)]);
    c.place(
        &lib,
        Instance::new("R1", "R-0603", ["in", "mid"]).with_param("r", 30e3),
    )
    .unwrap();
    c.place(&lib, Instance::new("R2", "R-0603", ["mid", "gnd"])) // default 10k
        .unwrap();
    let op = solve_op(&c).unwrap();
    assert!((op.voltage("mid").unwrap() - 1.25).abs() < 1e-9);
    // A one-element part keeps the instance's name, and its part data sits
    // under it.
    assert!((op.current("R1").unwrap().abs() - 5.0 / 40e3).abs() < 1e-12);
    let flat = c.flatten().unwrap();
    assert_eq!(flat.parts["R1"].ratings.power, Some(0.1));
    assert_eq!(flat.parts["R1"].value.as_deref(), Some("R-0603"));
}

/// The fitted diode on 3.3 V through 220 Ω, against Shockley solved by
/// bisection with the file's IS and N at 27 °C.
#[test]
fn the_fitted_diode_matches_its_equation() {
    let lib = library();
    let mut c = Circuit::new("gnd", vec![supply("V1", "in", 3.3)]);
    c.place(
        &lib,
        Instance::new("R1", "R-0603", ["in", "a"]).with_param("r", 220.0),
    )
    .unwrap();
    c.place(&lib, Instance::new("D1", "D-SS-100V", ["a", "gnd"]))
        .unwrap();
    // Without the part's thermal path, so the junction stays at 27 °C.
    let mut cool = c.clone();
    cool.blocks
        .get_mut("D-SS-100V")
        .unwrap()
        .part
        .as_mut()
        .unwrap()
        .thermal = None;
    let vd = solve_op(&cool).unwrap().voltage("a").unwrap();

    let (is, n) = (6.309599640407818e-10, 1.6790869326441138);
    let vt = 1.380649e-23 * 300.15 / 1.602176634e-19;
    let f = |v: f64| (3.3 - v) / 220.0 - is * ((v / (n * vt)).exp() - 1.0);
    let (mut lo, mut hi) = (0.0, 3.3);
    for _ in 0..200 {
        let mid = 0.5 * (lo + hi);
        if f(mid) > 0.0 {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    assert!((vd - lo).abs() < 1e-6, "sindr {vd} V, equation {lo} V");
    // Between the datasheet's 1 mA and 10 mA points: 0.62 V and 0.72 V.
    assert!(
        vd > 0.72 && vd < 0.80,
        "{vd} V at {} mA",
        (3.3 - vd) / 220.0 * 1e3
    );

    // With it (Rθja 312 K/W from the file), the junction warms by P·Rθ and
    // its forward voltage drops.
    let op = solve_op(&c).unwrap();
    let hot = op.voltage("a").unwrap();
    let power = op.component("D1").unwrap().power;
    let tj = op.junction_temperatures["D1"];
    assert!(
        (tj - (300.15 + power * 312.0)).abs() < 1e-3,
        "Tj {tj} K at {power} W"
    );
    assert!(hot < vd - 2e-3, "hot {hot} V, cool {vd} V");

    // The ideal model on the same instance is a different diode.
    let mut ideal = c.clone();
    ideal.instances[1].variant = Some("ideal".into());
    let vi = solve_op(&ideal).unwrap().voltage("a").unwrap();
    // IS 1e-14, N 1: Vt·ln(I/IS) ≈ 0.719 V at 11.7 mA before heating,
    // a few mV under the fitted part at the same current.
    assert!(vi < hot - 5e-3 && vi > 0.70, "ideal {vi} V, fitted {hot} V");
}

#[test]
fn ratings_come_from_the_part_file() {
    let lib = library();
    let mut c = Circuit::new("gnd", vec![supply("V1", "in", 3.3)]);
    // 10 Ω: about 0.25 A, past the diode's 0.2 A forward rating.
    c.place(
        &lib,
        Instance::new("R1", "R-0603", ["in", "a"]).with_param("r", 10.0),
    )
    .unwrap();
    c.place(&lib, Instance::new("D1", "D-SS-100V", ["a", "gnd"]))
        .unwrap();
    let op = solve_op(&c).unwrap();
    let report = check_ratings(&c, &op).unwrap();
    let over: Vec<_> = report.exceeded().iter().map(|r| r.part.clone()).collect();
    assert!(over.contains(&"D1".to_string()), "{over:?}");
    // 0.25 A through 10 Ω is 0.6 W, past the resistor's 0.1 W.
    assert!(over.contains(&"R1".to_string()), "{over:?}");
}

#[test]
fn a_module_with_a_parameter_and_two_variants() {
    let lib = library();
    let kind = |name: &str| lib.get(name).unwrap().part.as_ref().unwrap().kind;
    assert_eq!(kind("LDO-ADJ-BOARD"), sindr::PartKind::Module);
    assert_eq!(kind("D-SS-100V"), sindr::PartKind::Component);
    let build = |variant: Option<&str>, vout: f64| {
        let mut c = Circuit::new(
            "gnd",
            vec![
                supply("V1", "vin", 9.0),
                resistor("RL", "out", "gnd", 100.0),
            ],
        );
        let mut x =
            Instance::new("X1", "LDO-ADJ-BOARD", ["vin", "out", "gnd"]).with_param("vout", vout);
        x.variant = variant.map(Into::into);
        c.place(&lib, x).unwrap();
        c
    };
    let ideal = solve_op(&build(None, 5.0)).unwrap();
    assert!((ideal.voltage("out").unwrap() - 5.0).abs() < 1e-3);

    // The real board: the feedback divider follows vout, per instance.
    let real = build(Some("real"), 5.0);
    let flat = real.flatten().unwrap();
    let r_bot = flat
        .components
        .iter()
        .find_map(|c| match c {
            CircuitElement::Resistor(r) if r.id == "X1.R_BOT" => Some(r.resistance),
            _ => None,
        })
        .unwrap();
    assert!((r_bot - 10e3 / 3.0).abs() < 1e-9, "{r_bot}");
    assert_eq!(flat.parts["X1.C_OUT"].ratings.voltage, Some(25.0));
    let op = solve_op(&real).unwrap();
    assert!((op.voltage("out").unwrap() - 5.0).abs() < 1e-3);
}

#[test]
fn bad_parameters_are_refused_by_name() {
    let lib = library();
    let place = |x: Instance| {
        let mut c = Circuit::new(
            "gnd",
            vec![supply("V1", "vin", 9.0), resistor("RL", "out", "gnd", 1e3)],
        );
        c.place(&lib, x).unwrap();
        design_error(solve_op(&c).unwrap_err())
    };
    let ldo = || Instance::new("X1", "LDO-ADJ-BOARD", ["vin", "out", "gnd"]);
    assert!(matches!(
        place(ldo().with_param("vout", 20.0)),
        DesignError::ParamOutOfRange { ref param, .. } if param == "vout"
    ));
    assert!(matches!(
        place(ldo().with_param("iload_max", 2.0)),
        DesignError::FixedParam { ref param, .. } if param == "iload_max"
    ));
    assert!(matches!(
        place(ldo().with_param("vuot", 5.0)),
        DesignError::UnknownParam { ref param, .. } if param == "vuot"
    ));
    assert!(matches!(
        place(ldo().with_param_expr("vout", "v(out)")),
        DesignError::ParamValue { .. }
    ));
}

#[test]
fn a_module_inside_a_module_takes_its_parent_parameter() {
    let lib = library();
    let mut c = Circuit::new("gnd", vec![supply("USB", "vbus", 5.0)]);
    c.place(
        &lib,
        Instance::new(
            "BOARD",
            "MCU-DEVBOARD",
            ["vbus", "vdd", "gnd", "led", "in1"],
        )
        .with_param("vdd", 3.0),
    )
    .unwrap();
    c.components.push(resistor("RLED", "led", "gnd", 1e3));
    c.components.push(resistor("RIN", "in1", "gnd", 100e3));
    let op = solve_op(&c).unwrap();
    // vdd = 3.0 went down into the board's LDO as vout.
    assert!((op.voltage("vdd").unwrap() - 3.0).abs() < 1e-3);
    // GPIO0 drives high into 1 kΩ: close to the rail, below it.
    let led = op.voltage("led").unwrap();
    assert!(led > 2.5 && led < 3.0, "{led}");
}

#[test]
fn files_with_mistakes_are_refused() {
    let mut lib = Library::new();
    let typo = "format = \"0.1\"\n[part]\nname = \"X\"\npins = [\"1\"]\nfootprnt = \"0603\"\n";
    assert!(
        matches!(lib.load_str(typo), Err(LibraryError::Invalid { ref reason, .. }) if reason.contains("footprnt"))
    );
    let future = "format = \"2.0\"\n[part]\nname = \"X\"\npins = [\"1\"]\n";
    assert!(matches!(lib.load_str(future), Err(LibraryError::Format(_))));
    let unknown_param = "format = \"0.1\"\n[part]\nname = \"X\"\npins = [\"1\", \"2\"]\n\
        [[body]]\ntype = \"resistor\"\nid = \"R\"\nnodes = [\"1\", \"2\"]\nresistance = \"{rr}\"\n";
    assert!(matches!(
        lib.load_str(unknown_param),
        Err(LibraryError::Invalid { .. })
    ));
    let mut c = Circuit::new("gnd", vec![]);
    assert!(matches!(
        c.place(&lib, Instance::new("U1", "NOPE", ["a"])),
        Err(LibraryError::Unknown(_))
    ));
}

#[test]
fn a_placed_circuit_round_trips_through_json() {
    let lib = library();
    let mut c = Circuit::new("gnd", vec![supply("V1", "in", 3.3)]);
    c.place(
        &lib,
        Instance::new("R1", "R-0603", ["in", "a"]).with_param("r", 220.0),
    )
    .unwrap();
    c.place(&lib, Instance::new("D1", "D-SS-100V", ["a", "gnd"]))
        .unwrap();
    let json = serde_json::to_string(&c).unwrap();
    let back: Circuit = serde_json::from_str(&json).unwrap();
    assert_eq!(back, c);
    assert_eq!(
        solve_op(&back).unwrap().voltage("a"),
        solve_op(&c).unwrap().voltage("a")
    );
}

// ---- Regressions from the review of the prototype.

fn one_resistor(extra: &str) -> String {
    format!(
        "format = \"0.1\"\n[part]\nname = \"P\"\npins = [\"1\", \"2\"]\n\
         [params]\nr = {{ default = 1e3 }}\n\
         [[body]]\ntype = \"resistor\"\nid = \"R\"\nnodes = [\"1\", \"2\"]\nresistance = \"{{r}}\"\n{extra}"
    )
}

#[test]
fn a_dotted_key_is_an_error_not_a_panic() {
    let mut lib = Library::new();
    let text = one_resistor("\"a.b\" = \"{1}\"\n");
    assert!(lib.load_str(&text).is_err());
}

#[test]
fn a_misspelt_element_field_is_refused() {
    let mut lib = Library::new();
    let text = one_resistor("resistence = 5\n");
    let err = lib.load_str(&text).unwrap_err().to_string();
    assert!(err.contains("resistence"), "{err}");
    // x- keys are kept for other tools.
    assert!(lib
        .load_str(&one_resistor("x-note = \"hand-placed\"\n"))
        .is_ok());
}

/// A one-resistor part with `header` added to its `[part]` table.
fn with_header(header: &str) -> String {
    one_resistor("").replace(
        "pins = [\"1\", \"2\"]\n",
        &format!("pins = [\"1\", \"2\"]\n{header}\n"),
    )
}

#[test]
fn a_misspelt_rating_thermal_or_part_key_is_refused() {
    for (text, key) in [
        (with_header("ratings = { powr = 0.1 }"), "powr"),
        (with_header("thermal = { rth_ja = 50, rthja = 1 }"), "rthja"),
        (one_resistor("[parts.R]\nfootprnt = \"0603\"\n"), "footprnt"),
    ] {
        let err = Library::new().load_str(&text).unwrap_err().to_string();
        assert!(err.contains(key), "{err}");
    }
    assert!(Library::new()
        .load_str(&with_header("ratings = { power = 0.1 }"))
        .is_ok());
}

#[test]
fn a_number_that_isnt_finite_is_refused() {
    for text in [
        with_header("ratings = { power = nan }"),
        with_header("thermal = { rth_ja = inf }"),
        one_resistor("").replace("default = 1e3", "default = 1e3, max = -inf"),
    ] {
        let err = Library::new().load_str(&text).unwrap_err().to_string();
        assert!(err.contains("finite"), "{err}");
    }
}

#[test]
fn a_binding_on_a_field_the_element_lacks_is_refused() {
    use sindr::design::{Binding, Block};
    let mut c = Circuit::new("0", vec![supply("V1", "a", 1.0)]);
    c.blocks.insert(
        "B".into(),
        Block {
            ports: vec!["p".into()],
            body: Variant {
                components: vec![resistor("R", "p", "0", 1.0)],
                bindings: vec![Binding::new("R", "resistence", "5")],
                ..Variant::default()
            },
            ..Block::default()
        },
    );
    c.instances.push(Instance::new("X1", "B", ["a"]));
    assert!(matches!(
        c.flatten(),
        Err(DesignError::Binding { ref field, .. }) if field == "resistence"
    ));
}

#[test]
fn spice_export_carries_each_instances_values() {
    let lib = library();
    let mut c = Circuit::new("gnd", vec![supply("V1", "in", 5.0)]);
    c.place(
        &lib,
        Instance::new("R1", "R-0603", ["in", "mid"]).with_param("r", 220.0),
    )
    .unwrap();
    c.place(&lib, Instance::new("R2", "R-0603", ["mid", "gnd"]))
        .unwrap();
    let deck = sindr::spice::to_netlist(&c, "t").unwrap();
    assert!(deck.contains("R1 in mid 220"), "{deck}");
    assert!(deck.contains("R2 mid 0 10000"), "{deck}");
    // And it reads back to the same answer.
    let back = sindr::spice::parse_str(&deck).unwrap().circuit;
    let v = |c: &Circuit| solve_op(c).unwrap().voltage("mid").unwrap();
    assert!((v(&back) - v(&c)).abs() < 1e-12);
}

#[test]
fn bad_parameter_declarations_are_refused() {
    let mut lib = Library::new();
    for (decl, why) in [
        ("r = { default = 0, min = 1 }", "default outside its range"),
        ("r = { default = 1, min = 2, max = 1 }", "min above max"),
        ("r = { default = nan }", "not finite"),
        ("r = { default = 1, min = nan }", "NaN bound"),
        ("pi = { default = 1 }", "reserved"),
        ("\"r-top\" = { default = 1 }", "isn't a name"),
        ("r = { default = 1, finall = true }", "unknown key"),
    ] {
        let text = format!(
            "format = \"0.1\"\n[part]\nname = \"P\"\npins = [\"1\", \"2\"]\n[params]\n{decl}\n\
             [[body]]\ntype = \"resistor\"\nid = \"R\"\nnodes = [\"1\", \"2\"]\nresistance = 1\n"
        );
        assert!(lib.load_str(&text).is_err(), "{why}: {decl}");
    }
    let twice = "format = \"0.1\"\n[part]\nname = \"P\"\npins = [\"1\"]\n[params]\nR = { default = 1 }\nr = { default = 2 }\n";
    assert!(lib.load_str(twice).is_err(), "case-only duplicates");
    // An expression with no finite value at the defaults.
    let text = "format = \"0.1\"\n[part]\nname = \"P\"\npins = [\"1\", \"2\"]\n\
        [[body]]\ntype = \"resistor\"\nid = \"R\"\nnodes = [\"1\", \"2\"]\nresistance = \"{1/0}\"\n";
    assert!(lib.load_str(text).is_err());
}

#[test]
fn placing_over_a_different_block_of_the_same_name_is_refused() {
    use sindr::design::Block;
    let lib = library();
    let mut c = Circuit::new("gnd", vec![]);
    c.blocks.insert("R-0603".into(), Block::default());
    let before = c.clone();
    assert!(matches!(
        c.place(&lib, Instance::new("R1", "R-0603", ["a", "gnd"])),
        Err(LibraryError::Conflict(_))
    ));
    assert_eq!(c, before, "nothing placed");
    // The same block again is fine.
    let mut c = Circuit::new("gnd", vec![]);
    c.place(&lib, Instance::new("R1", "R-0603", ["a", "gnd"]))
        .unwrap();
    c.place(&lib, Instance::new("R2", "R-0603", ["a", "gnd"]))
        .unwrap();
}

#[test]
fn a_users_own_part_data_wins_over_the_blocks() {
    let lib = library();
    let mut c = Circuit::new("gnd", vec![supply("V1", "a", 1.0)]);
    c.place(&lib, Instance::new("R1", "R-0603", ["a", "gnd"]))
        .unwrap();
    c.parts.insert(
        "R1".into(),
        sindr::Part {
            footprint: Some("Resistor_SMD:R_0805_2012Metric".into()),
            ..Default::default()
        },
    );
    let flat = c.flatten().unwrap();
    assert_eq!(
        flat.parts["R1"].footprint.as_deref(),
        Some("Resistor_SMD:R_0805_2012Metric")
    );
}

#[test]
fn a_module_keeps_its_names_whatever_variant_is_picked() {
    let lib = library();
    let ids = |variant: &str| {
        let mut c = Circuit::new("gnd", vec![supply("V1", "vin", 9.0)]);
        c.place(
            &lib,
            Instance::new("X1", "LDO-ADJ-BOARD", ["vin", "out", "gnd"]).with_variant(variant),
        )
        .unwrap();
        c.flatten()
            .unwrap()
            .components
            .iter()
            .map(|e| e.id().to_string())
            .collect::<Vec<_>>()
    };
    assert!(
        ids("ideal").contains(&"X1.U1".to_string()),
        "{:?}",
        ids("ideal")
    );
    assert!(ids("real").contains(&"X1.U1".to_string()));
}

#[test]
fn deep_and_huge_designs_are_errors_not_crashes() {
    use sindr::design::Block;
    // A chain of 100 distinct blocks, each placing the next.
    let mut c = Circuit::new("0", vec![supply("V1", "a", 1.0)]);
    for k in 0..100 {
        let inner = if k == 99 {
            Block {
                ports: vec!["p".into()],
                body: Variant {
                    components: vec![resistor("R", "p", "0", 1.0)],
                    ..Variant::default()
                },
                ..Block::default()
            }
        } else {
            Block {
                ports: vec!["p".into()],
                body: Variant {
                    instances: vec![Instance::new("X", format!("B{}", k + 1), ["p"])],
                    ..Variant::default()
                },
                ..Block::default()
            }
        };
        c.blocks.insert(format!("B{k}"), inner);
    }
    c.instances.push(Instance::new("X0", "B0", ["a"]));
    assert!(matches!(c.flatten(), Err(DesignError::TooDeep { .. })));

    // Eight levels of ten instances each: 10^8 resistors.
    let mut c = Circuit::new("0", vec![supply("V1", "a", 1.0)]);
    for k in 0..8 {
        let child = if k == 7 {
            Block {
                ports: vec!["p".into()],
                body: Variant {
                    components: vec![resistor("R", "p", "0", 1.0)],
                    ..Variant::default()
                },
                ..Block::default()
            }
        } else {
            Block {
                ports: vec!["p".into()],
                body: Variant {
                    instances: (0..10)
                        .map(|i| Instance::new(format!("X{i}"), format!("L{}", k + 1), ["p"]))
                        .collect(),
                    ..Variant::default()
                },
                ..Block::default()
            }
        };
        c.blocks.insert(format!("L{k}"), child);
    }
    c.instances.push(Instance::new("X", "L0", ["a"]));
    assert!(matches!(c.flatten(), Err(DesignError::TooLarge)));
}

#[test]
fn instance_parameters_take_json_numbers() {
    let json = r#"{"id": "R1", "block": "R-0603", "nodes": ["a", "b"], "params": {"r": 220, "q": "{r * 2}"}}"#;
    let i: Instance = serde_json::from_str(json).unwrap();
    assert_eq!(i.params["r"], sindr::ParamValue::Number(220.0));
    assert_eq!(i.params["q"], sindr::ParamValue::Expr("{r * 2}".into()));
}

#[test]
fn provenance_survives_placing_and_json() {
    let lib = library();
    let p = lib.provenance("D-SS-100V", "fitted").unwrap();
    assert_eq!(p.source, sindr::ModelSource::Fitted);
    assert_eq!(p.verified, sindr::Verification::Golden);
    let mut c = Circuit::new("gnd", vec![]);
    c.place(&lib, Instance::new("D1", "D-SS-100V", ["a", "gnd"]))
        .unwrap();
    let back: Circuit = serde_json::from_str(&serde_json::to_string(&c).unwrap()).unwrap();
    let block = &back.blocks["D-SS-100V"];
    assert_eq!(
        block.variant("fitted").unwrap().provenance.as_ref(),
        Some(p)
    );
}

#[test]
fn only_this_format_version_loads() {
    let mut lib = Library::new();
    for other in ["0.2", "1.0", "0.1.0", "one"] {
        // Another version's file may have another shape: the version is
        // what is wrong with it.
        let text = format!("format = \"{other}\"\n[from_the_future]\nq = 1\n");
        assert_eq!(
            lib.load_str(&text),
            Err(LibraryError::Format(other.to_string()))
        );
    }
    let none = one_resistor("").replace("format = \"0.1\"\n", "");
    let err = lib.load_str(&none).unwrap_err().to_string();
    assert!(err.contains("format"), "{err}");
}

#[cfg(unix)]
#[test]
fn load_dir_doesnt_loop_on_a_symlink_back_up() {
    let dir = std::env::temp_dir().join(format!("sindr-lib-loop-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::write(dir.join("p.toml"), one_resistor("")).unwrap();
    std::os::unix::fs::symlink(&dir, dir.join("loop")).unwrap();
    let mut lib = Library::new();
    assert_eq!(lib.load_dir(&dir).unwrap(), vec!["P".to_string()]);
    std::fs::remove_dir_all(&dir).unwrap();
}

// ---- Pins.

#[test]
fn a_tab_is_a_second_number_on_its_pin_and_instances_bind_by_name() {
    let lib = library();
    let part = lib.get("LDO-3V3-SOT223").unwrap().part.as_ref().unwrap();
    let vout = &part.pins["VOUT"];
    assert_eq!(vout.numbers, ["2", "4"]);
    assert_eq!(vout.kind, sindr::PinKind::PowerOut);
    // By name, in any order: what an editor has.
    let mut c = Circuit::new(
        "gnd",
        vec![
            supply("V1", "vbus", 5.0),
            resistor("RL", "3v3", "gnd", 33.0),
        ],
    );
    c.place(
        &lib,
        Instance::named(
            "U1",
            "LDO-3V3-SOT223",
            [("VOUT", "3v3"), ("VIN", "vbus"), ("GND", "gnd")],
        ),
    )
    .unwrap();
    let op = solve_op(&c).unwrap();
    assert!((op.voltage("3v3").unwrap() - 3.3).abs() < 1e-3);
    // Names only (`pins = ["A", "K"]`) are ports, not physical pins.
    assert!(lib
        .get("D-SS-100V")
        .unwrap()
        .part
        .as_ref()
        .unwrap()
        .pins
        .is_empty());
}

#[test]
fn binding_by_name_is_checked() {
    let lib = library();
    let place = |x: Instance| {
        let mut c = Circuit::new("gnd", vec![supply("V1", "vbus", 5.0)]);
        c.place(&lib, x).unwrap();
        design_error(solve_op(&c).unwrap_err())
    };
    let ldo = "LDO-3V3-SOT223";
    assert!(matches!(
        place(Instance::named("U1", ldo, [("VIN", "vbus"), ("GND", "gnd")])),
        DesignError::PinBinding { ref reason, .. } if reason.contains("VOUT") && reason.contains('~')
    ));
    assert!(matches!(
        place(Instance::named("U1", ldo, [("VIN", "vbus"), ("VOUT", "o"), ("GND", "gnd"), ("TAB", "o")])),
        DesignError::PinBinding { ref reason, .. } if reason.contains("TAB")
    ));
    let mut both = Instance::named("U1", ldo, [("VIN", "vbus"), ("VOUT", "o"), ("GND", "gnd")]);
    both.nodes = vec!["vbus".into(), "o".into(), "gnd".into()];
    assert!(matches!(place(both), DesignError::PinBinding { .. }));
}

#[test]
fn a_pin_keeps_its_type_without_a_number() {
    let mut lib = Library::new();
    lib.load_str(&one_resistor("").replace(
        r#"pins = ["1", "2"]"#,
        r#"pins = [{ name = "1", type = "power_in" }, "2"]"#,
    ))
    .unwrap();
    let pins = &lib.get("P").unwrap().part.as_ref().unwrap().pins;
    assert_eq!(pins.len(), 2);
    assert_eq!(pins["1"].kind, sindr::PinKind::PowerIn);
    assert_eq!(pins["2"].kind, sindr::PinKind::Passive);
}

/// A board with a spare GPIO: nothing outside is on the open pin, and what
/// drives it inside still solves.
#[test]
fn a_boards_spare_pin_is_left_open() {
    let lib = library();
    let mut c = Circuit::new(
        "gnd",
        vec![
            supply("V1", "vbus", 5.0),
            resistor("RL", "vdd", "gnd", 100.0),
            resistor("RLED", "led", "gnd", 1e3),
        ],
    );
    c.place(
        &lib,
        Instance::named(
            "U1",
            "MCU-DEVBOARD",
            [
                ("VBUS", "vbus"),
                ("VDD", "vdd"),
                ("GND", "gnd"),
                ("GPIO0", "~"),
                ("GPIO1", "led"),
            ],
        ),
    )
    .unwrap();
    let op = solve_op(&c).unwrap();
    assert!((op.voltage("vdd").unwrap() - 3.3).abs() < 1e-3);
    // GPIO0 drives high into nothing: the rail.
    assert!((op.voltage("U1.GPIO0").unwrap() - 3.3).abs() < 1e-3);
    // The leakage that holds the pin isn't a part to rate.
    let report = check_ratings(&c, &op).unwrap();
    assert!(report.checks.iter().all(|k| !k.part.contains('~')));
}

/// `[part]` P with a resistor from A to B, `pins` and `limits` as given.
fn a_to_b(pins: &str, limits: &str) -> String {
    format!(
        "format = \"0.1\"\n[part]\nname = \"P\"\npins = {pins}\nlimits = [{limits}]\n\
         [[body]]\ntype = \"resistor\"\nid = \"R\"\nnodes = [\"A\", \"B\"]\nresistance = 1e3\n"
    )
}

#[test]
fn an_open_pin_floats_to_what_its_part_puts_on_it() {
    let sensed = r#"{ kind = "current", pin = "B", max = 1 }"#;
    for limits in ["", sensed] {
        let mut lib = Library::new();
        lib.load_str(&a_to_b(r#"["A", "B"]"#, limits)).unwrap();
        let mut c = Circuit::new("gnd", vec![supply("V1", "a", 5.0)]);
        c.place(&lib, Instance::named("R1", "P", [("A", "a"), ("B", "~")]))
            .unwrap();
        let op = solve_op(&c).unwrap();
        // 5 V through 1 kΩ into the pin's 1 GΩ leakage.
        assert!((op.voltage("R1.B").unwrap() - 5.0).abs() < 1e-5);
        // Two open pins of a name are two nets.
        c.place(&lib, Instance::named("R2", "P", [("A", "gnd"), ("B", "~")]))
            .unwrap();
        let op = solve_op(&c).unwrap();
        assert!((op.voltage("R1.B").unwrap() - 5.0).abs() < 1e-5);
        assert!(op.voltage("R2.B").unwrap().abs() < 1e-6);
    }
}

#[test]
fn a_no_connect_pin_may_be_left_out() {
    let pins = r#"["A", "B", { name = "NC", numbers = ["3"], type = "no_connect" }]"#;
    let mut lib = Library::new();
    lib.load_str(&a_to_b(pins, "")).unwrap();
    let mut c = Circuit::new("gnd", vec![supply("V1", "a", 5.0)]);
    c.place(&lib, Instance::named("R1", "P", [("A", "a"), ("B", "gnd")]))
        .unwrap();
    let op = solve_op(&c).unwrap();
    assert!((op.current("R1").unwrap().abs() - 5e-3).abs() < 1e-9);
    // Nothing is on it, so it adds nothing to the circuit.
    assert_eq!(c.flatten().unwrap().components.len(), 2);
}

/// P with one element between A and B, placed as `U1` on 5 V.
fn one_element(element: &str, pins: &str, limits: &str, nets: &[(&str, &str)]) -> Circuit {
    let mut lib = Library::new();
    lib.load_str(&format!(
        "format = \"0.1\"\n[part]\nname = \"P\"\npins = {pins}\nlimits = [{limits}]\n\
         [[body]]\nid = \"E\"\nnodes = [\"A\", \"B\"]\n{element}\n"
    ))
    .unwrap();
    let mut c = Circuit::new(
        "gnd",
        vec![supply("V1", "a", 5.0), resistor("RL", "a", "gnd", 1e3)],
    );
    c.place(&lib, Instance::named("U1", "P", nets.iter().copied()))
        .unwrap();
    c
}

const R1K: &str = "type = \"resistor\"\nresistance = 1e3";
const C1U: &str = "type = \"capacitor\"\ncapacitance = 1e-6";

#[test]
fn an_open_pin_sets_no_time_constant_and_makes_no_noise() {
    let span = |b: &str| {
        let mut c = one_element(R1K, r#"["A", "B"]"#, "", &[("A", "a"), ("B", b)]);
        c.components.push(resistor("RC", "a", "out", 1e3));
        c.components
            .push(CircuitElement::Capacitor(sindr::element::Capacitor {
                id: "C1".into(),
                nodes: ["out".into(), "gnd".into()],
                capacitance: 1e-6,
            }));
        let noise =
            sindr::solve_noise(&c, &sindr::NoiseConfig::new("out", "V1", 10.0, 1e3, 3)).unwrap();
        assert!(noise
            .sources
            .iter()
            .all(|g| !format!("{g:?}").contains("~B")));
        // The span it picks for itself.
        let r = sindr::solve_circuit(&c).unwrap();
        r.transient.unwrap().timesteps.last().unwrap().time
    };
    assert_eq!(span("~"), span("gnd"));
}

#[test]
fn an_open_pin_behind_a_capacitor_is_at_ground() {
    let c = one_element(C1U, r#"["A", "B"]"#, "", &[("A", "a"), ("B", "~")]);
    let v = solve_op(&c).unwrap().voltage("U1.B").unwrap();
    assert!(v.abs() < 0.01, "{v}");
}

#[test]
fn a_capacitor_between_two_open_pins_solves_in_a_transient() {
    let c = one_element(C1U, r#"["A", "B"]"#, "", &[("A", "~"), ("B", "~")]);
    let r = sindr::solve_transient(&c, &sindr::TransientConfig::new(1e-4, 1e-6)).unwrap();
    let last = r.transient.unwrap().timesteps.pop().unwrap();
    assert!(last.node_voltages["U1.A"].abs() < 1e-6);
}

#[test]
fn a_limit_on_an_open_pin_nothing_is_on_is_checked_at_ground() {
    let c = one_element(
        R1K,
        r#"["A", "B", "EN"]"#,
        r#"{ kind = "voltage", pins = ["EN", "B"], max = 10 }, { kind = "power", max = 1 }"#,
        &[("A", "a"), ("B", "gnd"), ("EN", "~")],
    );
    let report = check_ratings(&c, &solve_op(&c).unwrap()).unwrap();
    let en = report
        .checks
        .iter()
        .find(|k| k.on.as_deref() == Some("EN-B"))
        .unwrap();
    assert_eq!(en.worst, Some(0.0));
    assert_eq!(en.status, sindr::RatingStatus::Within);
}

#[test]
fn pins_left_open_by_position_are_not_joined() {
    let mut lib = Library::new();
    lib.load_str(&a_to_b(r#"["A", "B"]"#, "")).unwrap();
    let mut c = Circuit::new("gnd", vec![supply("V1", "a", 3.0)]);
    c.place(&lib, Instance::new("R1", "P", ["a", "~"])).unwrap();
    c.place(&lib, Instance::new("R2", "P", ["gnd", "~"]))
        .unwrap();
    let i = |c: &Circuit, id: &str| solve_op(c).unwrap().current(id).unwrap().abs();
    assert!(i(&c, "R1") < 1e-8);
    #[cfg(feature = "spice")]
    {
        let deck = sindr::spice::to_netlist(&c, "t").unwrap();
        let back = sindr::spice::parse_str(&deck).unwrap().circuit;
        assert!(i(&back, "v1") < 1e-8, "{deck}");
    }
}

#[test]
fn a_part_of_only_no_connect_pins_places_with_none() {
    let mut lib = Library::new();
    lib.load_str(
        "format = \"0.1\"\n[part]\nname = \"HOLE\"\n\
         pins = [{ name = \"1\", numbers = [\"1\"], type = \"no_connect\" }]\n",
    )
    .unwrap();
    let mut c = Circuit::new(
        "gnd",
        vec![supply("V1", "a", 5.0), resistor("R1", "a", "gnd", 1e3)],
    );
    c.place(
        &lib,
        Instance::named("H1", "HOLE", Vec::<(&str, &str)>::new()),
    )
    .unwrap();
    assert!((solve_op(&c).unwrap().voltage("a").unwrap() - 5.0).abs() < 1e-9);
}

/// A part whose only use of pin S is to read it, as an IC's input does.
#[test]
fn an_open_pin_that_is_only_read_is_at_ground() {
    let reads = [
        "type = \"vcvs\"\nid = \"E\"\nnodes = [\"O\", \"0\"]\ncontrol_nodes = [\"S\", \"0\"]\ngain = 2\n",
        "type = \"behavioural\"\nid = \"E\"\nnodes = [\"O\", \"0\"]\noutput = \"voltage\"\nexpr = \"2*v(S)+1\"\n",
    ];
    for (body, want) in reads.into_iter().zip([0.0, 1.0]) {
        let mut lib = Library::new();
        lib.load_str(&format!(
            "format = \"0.1\"\n[part]\nname = \"P\"\npins = [\"S\", \"O\"]\n[[body]]\n{body}"
        ))
        .unwrap();
        let mut c = Circuit::new("gnd", vec![resistor("RL", "o", "gnd", 1e3)]);
        c.place(&lib, Instance::named("U1", "P", [("S", "~"), ("O", "o")]))
            .unwrap();
        let op = solve_op(&c).unwrap();
        assert!((op.voltage("o").unwrap() - want).abs() < 1e-9, "{body}");
    }
}

#[test]
fn zero_in_a_part_is_the_circuits_ground() {
    let mut lib = Library::new();
    lib.load_str(
        &a_to_b(r#"["A"]"#, "").replace("nodes = [\"A\", \"B\"]", "nodes = [\"A\", \"0\"]"),
    )
    .unwrap();
    lib.load_str(
        "format = \"0.1\"\n[module]\nname = \"M\"\npins = [\"X\"]\n\
         [[body]]\ntype = \"resistor\"\nid = \"R\"\nnodes = [\"X\", \"mid\"]\nresistance = 1e3\n\
         [[body]]\ntype = \"resistor\"\nid = \"R2\"\nnodes = [\"mid\", \"0\"]\nresistance = 1e3\n\
         [[instances]]\nid = \"U1\"\nblock = \"P\"\nnodes = [\"mid\"]\n",
    )
    .unwrap();
    for ground in ["0", "gnd", "GND"] {
        let mut c = Circuit::new(
            ground,
            vec![VoltageSource::dc("V1", ["in", ground], 3.0).into()],
        );
        c.place(&lib, Instance::new("M1", "M", ["in"])).unwrap();
        // 1 kΩ over 1 kΩ ‖ 1 kΩ.
        let op = solve_op(&c).unwrap();
        assert!(
            (op.voltage("M1.mid").unwrap() - 1.0).abs() < 1e-9,
            "{ground}"
        );
        #[cfg(feature = "spice")]
        {
            let deck = sindr::spice::to_netlist(&c, "t").unwrap();
            let back = sindr::spice::parse_str(&deck).unwrap().circuit;
            let i = solve_op(&back).unwrap().current("v1").unwrap();
            assert!((i.abs() - 2e-3).abs() < 1e-9, "{ground}: {deck}");
        }
    }
}

#[test]
fn pin_numbers_and_names_must_be_unique() {
    let mut lib = Library::new();
    let file = |pins: &str| {
        format!(
            "format = \"0.1\"\n[part]\nname = \"P\"\npins = {pins}\n\
             [[body]]\ntype = \"resistor\"\nid = \"R\"\nnodes = [\"A\", \"B\"]\nresistance = 1\n"
        )
    };
    let ok = file(r#"[{ name = "A", numbers = ["1"] }, { name = "B", numbers = ["2", "3"] }]"#);
    assert!(lib.load_str(&ok).is_ok());
    let twice = file(r#"[{ name = "A", numbers = ["1"] }, { name = "B", numbers = ["1"] }]"#);
    assert!(lib.load_str(&twice).is_err());
    let same = file(r#"[{ name = "A", numbers = ["1"] }, { name = "A", numbers = ["2"] }]"#);
    assert!(lib.load_str(&same).is_err());
    let bad_type = file(r#"[{ name = "A", type = "powerin" }, "B"]"#);
    assert!(lib.load_str(&bad_type).is_err());
}

#[test]
fn named_bindings_round_trip_and_export() {
    let lib = library();
    let mut c = Circuit::new(
        "gnd",
        vec![
            supply("V1", "vbus", 5.0),
            resistor("RL", "3v3", "gnd", 33.0),
        ],
    );
    c.place(
        &lib,
        Instance::named(
            "U1",
            "LDO-3V3-SOT223",
            [("VIN", "vbus"), ("VOUT", "3v3"), ("GND", "gnd")],
        ),
    )
    .unwrap();
    let back: Circuit = serde_json::from_str(&serde_json::to_string(&c).unwrap()).unwrap();
    assert_eq!(back, c);
    // A regulator has no SPICE primitive, so export a resistor bound by name.
    let mut r = Circuit::new("gnd", vec![supply("V1", "a", 5.0)]);
    r.place(
        &lib,
        Instance::named("R1", "R-0603", [("2", "b"), ("1", "a")]).with_param("r", 1e3),
    )
    .unwrap();
    r.place(
        &lib,
        Instance::named("R2", "R-0603", [("1", "b"), ("2", "gnd")]).with_param("r", 4e3),
    )
    .unwrap();
    let deck = sindr::spice::to_netlist(&r, "t").unwrap();
    let parsed = sindr::spice::parse_str(&deck).unwrap().circuit;
    assert!(
        (solve_op(&parsed).unwrap().voltage("b").unwrap() - 4.0).abs() < 1e-9,
        "{deck}"
    );
}

// ---- Naming.

#[test]
fn the_primary_takes_the_instance_id_in_every_variant() {
    let lib = library();
    let ids = |variant: &str| {
        let mut c = Circuit::new("gnd", vec![supply("V1", "d", 5.0), supply("VG", "g", 5.0)]);
        c.place(
            &lib,
            Instance::new("Q1", "NMOS-60V", ["gnd", "g", "d"]).with_variant(variant),
        )
        .unwrap();
        let flat = c.flatten().unwrap();
        let ids: Vec<String> = flat.components.iter().map(|e| e.id().to_string()).collect();
        (
            ids,
            flat.parts.contains_key("Q1"),
            solve_op(&c).unwrap().current("Q1"),
        )
    };
    let (fitted, part, i_fitted) = ids("fitted");
    assert!(
        fitted.contains(&"Q1".into()) && fitted.contains(&"Q1.BD".into()),
        "{fitted:?}"
    );
    assert!(part, "the part data sits on the channel");
    let (channel, _, i_channel) = ids("channel_only");
    assert!(channel.contains(&"Q1".into()) && !channel.contains(&"Q1.BD".into()));
    // Results read the same id whichever model is picked.
    assert!(i_fitted.is_some() && i_channel.is_some());
}

#[test]
fn one_element_parts_get_their_primary_without_saying_so() {
    let lib = library();
    assert_eq!(
        lib.get("R-0603").unwrap().body.primary.as_deref(),
        Some("R")
    );
    let d = lib.get("D-SS-100V").unwrap();
    assert!(d.body.primary.is_some() && d.variants.values().all(|v| v.primary.is_some()));
    // Modules don't.
    assert!(lib.get("LDO-ADJ-BOARD").unwrap().body.primary.is_none());
}

#[test]
fn primaries_must_agree_and_exist() {
    use sindr::design::{Block, Variant};
    let r = |id: &str| resistor(id, "p", "0", 1.0);
    let place = |block: Block| {
        let mut c = Circuit::new("0", vec![supply("V1", "a", 1.0)]);
        c.blocks.insert("B".into(), block);
        c.instances.push(Instance::new("X1", "B", ["a"]));
        c.flatten()
    };
    let other = Variant {
        components: vec![r("R")],
        ..Variant::default()
    };
    let mut block = Block {
        ports: vec!["p".into()],
        body: Variant {
            components: vec![r("R")],
            primary: Some("R".into()),
            ..Variant::default()
        },
        ..Block::default()
    };
    block.variants.insert("other".into(), other.clone());
    assert!(matches!(
        place(block.clone()),
        Err(DesignError::Primary { .. })
    ));
    block.body.primary = Some("NOPE".into());
    assert!(matches!(place(block), Err(DesignError::Primary { .. })));
}

#[test]
fn a_sibling_reading_the_primarys_current_follows_its_name() {
    use sindr::design::Block;
    use sindr::element::Cccs;
    // A current mirror of the primary: a CCCS copying the sense source.
    let mut c = Circuit::new(
        "gnd",
        vec![supply("V1", "a", 1.0), resistor("RL", "out", "gnd", 1.0)],
    );
    c.blocks.insert(
        "B".into(),
        Block {
            ports: vec!["p".into(), "o".into()],
            body: Variant {
                components: vec![
                    VoltageSource::dc("S", ["p", "m"], 0.0).into(),
                    resistor("R", "m", "gnd", 1e3),
                    CircuitElement::Cccs(Cccs {
                        id: "F".into(),
                        nodes: ["gnd".into(), "o".into()],
                        control_source: "S".into(),
                        alpha: 2.0,
                    }),
                ],
                primary: Some("S".into()),
                ..Variant::default()
            },
            ..Block::default()
        },
    );
    c.instances.push(Instance::new("X1", "B", ["a", "out"]));
    let op = solve_op(&c).unwrap();
    // 1 mA through the sense source, doubled into 1 Ω.
    assert!(
        (op.voltage("out").unwrap().abs() - 2e-3).abs() < 1e-9,
        "{:?}",
        op.voltage("out")
    );
}

// ---- Ratings and thermal on any part.

fn ldo(vin: f64, load: f64) -> Circuit {
    let mut c = Circuit::new(
        "gnd",
        vec![supply("V1", "vin", vin), resistor("RL", "out", "gnd", load)],
    );
    c.place(
        &library(),
        Instance::named(
            "U1",
            "LDO-3V3-SOT223",
            [("VIN", "vin"), ("VOUT", "out"), ("GND", "gnd")],
        ),
    )
    .unwrap();
    c
}

fn check<'a>(
    report: &'a sindr::RatingsReport,
    kind: sindr::RatingKind,
    on: &str,
) -> &'a sindr::RatingCheck {
    report
        .checks
        .iter()
        .find(|c| c.part == "U1" && c.rating == kind && c.on.as_deref().unwrap_or("") == on)
        .unwrap_or_else(|| panic!("no {kind:?} on {on:?}: {:#?}", report.checks))
}

#[test]
fn pin_limits_are_checked_on_a_part_of_any_shape() {
    use sindr::{RatingKind, RatingStatus};
    // 5 V in, 33 Ω: 100 mA, 0.17 W in the regulator. All within.
    let c = ldo(5.0, 33.0);
    let op = solve_op(&c).unwrap();
    let r = check_ratings(&c, &op).unwrap();
    assert_eq!(
        check(&r, RatingKind::Voltage, "VIN-GND").status,
        RatingStatus::Within
    );
    let i = check(&r, RatingKind::Current, "VOUT");
    assert_eq!(i.status, RatingStatus::Within);
    assert!((i.worst.unwrap() - 0.1).abs() < 2e-3, "{i:?}");
    assert_eq!(
        check(&r, RatingKind::Power, "part").status,
        RatingStatus::Within
    );
    // The limits stand in for the regulator's own needed ratings: nothing
    // unverified beside them.
    let u1: Vec<_> = r
        .unverified()
        .into_iter()
        .filter(|c| c.part == "U1")
        .collect();
    assert!(u1.is_empty(), "{u1:#?}");

    // 20 V in, 2 Ω: over the input rating, and the output current limits
    // at 1.1 A, over the 1 A pin rating.
    let c = ldo(20.0, 2.0);
    let op = solve_op(&c).unwrap();
    let r = check_ratings(&c, &op).unwrap();
    assert_eq!(
        check(&r, RatingKind::Voltage, "VIN-GND").status,
        RatingStatus::Exceeded
    );
    assert_eq!(
        check(&r, RatingKind::Current, "VOUT").status,
        RatingStatus::Exceeded
    );
    assert_eq!(
        check(&r, RatingKind::Power, "part").status,
        RatingStatus::Exceeded
    );
}

#[test]
fn the_sense_source_doesnt_change_the_answer() {
    use sindr::design::Block;
    let mut lib = library();
    let mut plain = lib.get("LDO-3V3-SOT223").unwrap().clone();
    plain.part.as_mut().unwrap().limits.clear();
    let _ = &mut lib;
    let with = ldo(5.0, 33.0);
    let mut without = with.clone();
    without
        .blocks
        .insert("LDO-3V3-SOT223".into(), Block { ..plain });
    let v = |c: &Circuit| solve_op(c).unwrap().voltage("out").unwrap();
    assert!((v(&with) - v(&without)).abs() < 1e-12);
}

#[test]
fn a_lowest_value_limit_is_checked_as_one() {
    use sindr::design::{Block, Limit, Part};
    use sindr::{RatingKind, RatingStatus};
    let input = |volts: f64| {
        let mut c = Circuit::new("gnd", vec![supply("V1", "in", volts)]);
        c.blocks.insert(
            "IN".into(),
            Block {
                ports: vec!["IN".into(), "GND".into()],
                body: Variant {
                    components: vec![resistor("R", "IN", "GND", 10e3)],
                    ..Variant::default()
                },
                part: Some(Part {
                    limits: vec![Limit::voltage("IN", "GND", 5.0).with_min(-0.3)],
                    ..Part::default()
                }),
                ..Block::default()
            },
        );
        c.instances.push(Instance::new("U1", "IN", ["in", "gnd"]));
        let op = solve_op(&c).unwrap();
        check_ratings(&c, &op).unwrap()
    };
    let r = input(-1.0);
    let low = check(&r, RatingKind::Voltage, "IN-GND min");
    assert_eq!(low.status, RatingStatus::Exceeded);
    assert_eq!(low.limit, Some(-0.3));
    assert!((low.worst.unwrap() + 1.0).abs() < 1e-9);
    assert_eq!(
        check(&r, RatingKind::Voltage, "IN-GND").status,
        RatingStatus::Within
    );
    assert_eq!(
        check(&input(1.0), RatingKind::Voltage, "IN-GND min").status,
        RatingStatus::Within
    );
}

#[test]
fn a_part_with_nothing_to_check_says_so() {
    use sindr::{RatingKind, RatingStatus};
    let lib = library();
    let mut c = Circuit::new(
        "gnd",
        vec![
            supply("V1", "vin", 9.0),
            resistor("RL", "out", "gnd", 100.0),
        ],
    );
    c.place(
        &lib,
        Instance::new("X1", "LDO-ADJ-BOARD", ["vin", "out", "gnd"]),
    )
    .unwrap();
    let op = solve_op(&c).unwrap();
    let r = check_ratings(&c, &op).unwrap();
    let x1: Vec<_> = r.checks.iter().filter(|c| c.part == "X1").collect();
    assert_eq!(x1.len(), 1, "{x1:#?}");
    assert_eq!(x1[0].status, RatingStatus::Unverified);
    assert_eq!(x1[0].rating, RatingKind::Power);
}

#[test]
fn one_thermal_node_heats_a_whole_part() {
    use sindr::{RatingKind, RatingStatus};
    // 5 V in, 33 Ω: the regulator dissipates (5 − 3.3)·0.1 plus its 5 mA
    // quiescent, through 90 K/W.
    let c = ldo(5.0, 33.0);
    let op = solve_op(&c).unwrap();
    let tj = op.junction_temperatures["U1"];
    let power: f64 = op
        .component_results
        .iter()
        .filter(|r| r.id == "U1" || r.id.starts_with("U1."))
        .map(|r| r.power.max(0.0))
        .sum();
    assert!(power > 0.15 && power < 0.25, "{power} W");
    assert!(
        (tj - (300.15 + 90.0 * power)).abs() < 1e-6,
        "Tj {tj} K at {power} W"
    );
    let r = check_ratings(&c, &op).unwrap();
    let t = check(&r, RatingKind::Tj, "");
    assert_eq!(t.status, RatingStatus::Within);
    assert_eq!(t.limit, Some(398.15));
}

#[test]
fn bad_limits_are_refused() {
    let mut lib = Library::new();
    let file = |limits: &str| {
        format!(
            "format = \"0.1\"\n[part]\nname = \"P\"\npins = [\"A\", \"B\"]\nlimits = [{limits}]\n\
             [[body]]\ntype = \"resistor\"\nid = \"R\"\nnodes = [\"A\", \"B\"]\nresistance = 1\n"
        )
    };
    assert!(lib
        .load_str(&file(r#"{ kind = "voltage", pins = ["A", "B"], max = 5 }"#))
        .is_ok());
    for bad in [
        r#"{ kind = "voltage", pin = "A", max = 5 }"#,
        r#"{ kind = "current", pin = "C", max = 1 }"#,
        r#"{ kind = "power" }"#,
        r#"{ kind = "voltage", pins = ["A", "B"], min = 2, max = 1 }"#,
        r#"{ kind = "heat", max = 1 }"#,
    ] {
        assert!(lib.load_str(&file(bad)).is_err(), "{bad}");
    }
}

// ---- Parameters beyond numbers.

fn board() -> Library {
    let mut lib = library();
    lib.load_str(
        r#"
format = "0.1"
[part]
name = "LED-BOARD"
pins = ["IN", "GND"]
value = "{r_led}"
ratings = { power = "{0.25 * n}" }

[params]
colour = { default = "red", choices = ["red", "green"] }
fitted = { default = true }
n = { default = 1, min = 1, max = 4 }

[derived]
r_led = "{r_base * n}"
r_base = "{220}"

[[body]]
type = "resistor"
id = "R"
nodes = ["IN", "A"]
resistance = "{r_led}"
[[body]]
type = "led"
id = "D"
nodes = ["A", "GND"]
color = "{colour}"
[[body]]
type = "resistor"
id = "RB"
nodes = ["IN", "GND"]
resistance = 1e3
when = "{fitted}"
"#,
    )
    .unwrap();
    lib
}

fn led_board(x: Instance) -> (Circuit, sindr::SimulationResult) {
    let mut c = Circuit::new("gnd", vec![supply("V1", "in", 5.0)]);
    c.place(&board(), x).unwrap();
    let op = solve_op(&c).unwrap();
    (c, op)
}

#[test]
fn a_choice_sets_a_string_field_and_a_flag_fits_a_part() {
    let b = || Instance::new("X1", "LED-BOARD", ["in", "gnd"]);
    let (c, _) = led_board(b());
    let flat = c.flatten().unwrap();
    let ids: Vec<_> = flat.components.iter().map(|e| e.id().to_string()).collect();
    assert!(ids.contains(&"X1.RB".into()), "fitted by default: {ids:?}");
    let colour = |flat: &Circuit| {
        flat.components.iter().find_map(|e| match e {
            CircuitElement::Led(l) => Some(l.color.clone()),
            _ => None,
        })
    };
    assert_eq!(colour(&flat).as_deref(), Some("red"));

    let (c, _) = led_board(
        b().with_param_expr("colour", "green")
            .with_param_expr("fitted", "0"),
    );
    let flat = c.flatten().unwrap();
    assert_eq!(colour(&flat).as_deref(), Some("green"));
    assert!(
        !flat.components.iter().any(|e| e.id() == "X1.RB"),
        "left off"
    );
    // Not one of the choices.
    let mut c = Circuit::new("gnd", vec![supply("V1", "in", 5.0)]);
    c.place(&board(), b().with_param_expr("colour", "blue"))
        .unwrap();
    assert!(matches!(c.flatten(), Err(DesignError::ParamValue { .. })));
}

#[test]
fn derived_values_and_part_data_follow_the_parameters() {
    let (c, op) = led_board(Instance::new("X1", "LED-BOARD", ["in", "gnd"]).with_param("n", 3.0));
    let flat = c.flatten().unwrap();
    let r = flat
        .components
        .iter()
        .find_map(|e| match e {
            CircuitElement::Resistor(r) if r.id == "X1.R" => Some(r.resistance),
            _ => None,
        })
        .unwrap();
    assert_eq!(r, 660.0, "r_led = r_base * n, derived in either order");
    let part = &flat.parts["X1"];
    assert_eq!(part.value.as_deref(), Some("660"));
    assert_eq!(part.ratings.power, Some(0.75));
    let _ = op;
}

#[test]
fn bad_kinds_are_refused() {
    let mut lib = Library::new();
    let file = |params: &str| {
        format!(
            "format = \"0.1\"\n[part]\nname = \"P\"\npins = [\"A\", \"B\"]\n[params]\n{params}\n\
             [[body]]\ntype = \"resistor\"\nid = \"R\"\nnodes = [\"A\", \"B\"]\nresistance = 1\n"
        )
    };
    for bad in [
        r#"c = { default = "blue", choices = ["red"] }"#,
        r#"c = { default = "red" }"#,
        r#"f = { default = true, min = 0 }"#,
        r#"n = { default = 1, choices = ["a"] }"#,
    ] {
        assert!(lib.load_str(&file(bad)).is_err(), "{bad}");
    }
    let circular = "format = \"0.1\"\n[part]\nname = \"P\"\npins = [\"A\"]\n[derived]\na = \"{b}\"\nb = \"{a}\"\n";
    assert!(lib.load_str(circular).is_err());
}

const TWO_PIN: &str = r#"
format = "0.1"
[part]
name = "RP"
pins = ["1", "2"]
[params]
r = { default = 1000.0 }
[[body]]
type = "resistor"
id = "R"
nodes = ["1", "2"]
resistance = "{r}"
"#;

#[test]
fn nets_wired_by_pin_name_are_the_circuit_s() {
    let mut lib = Library::new();
    lib.load_str(TWO_PIN).unwrap();
    let mut c = Circuit::new("gnd", vec![supply("V1", "in", 1.0)]);
    c.place(
        &lib,
        Instance::named("R1", "RP", [("1", "in"), ("2", "mid")]),
    )
    .unwrap();
    c.place(
        &lib,
        Instance::named("R2", "RP", [("1", "mid"), ("2", "~")]),
    )
    .unwrap();
    c.place(
        &lib,
        Instance::named("R3", "RP", [("1", "mid"), ("2", "gnd")]),
    )
    .unwrap();
    assert_eq!(c.nets(), ["gnd", "in", "mid"], "an open pin is no net");
    assert!(c.node_id("mid").is_ok());
    assert!(c.node_id("~").is_err());
    let op = solve_op(&c).unwrap();
    assert!((op.voltage("mid").unwrap() - 0.5).abs() < 1e-6);
    #[cfg(feature = "spice")]
    {
        let deck = sindr::spice::to_netlist(&c, "t").unwrap();
        let back = sindr::spice::parse_str(&deck).unwrap();
        let again = solve_op(&back.circuit).unwrap();
        assert!((again.voltage("mid").unwrap() - 0.5).abs() < 1e-6, "{deck}");
    }
}

#[test]
fn a_module_places_an_instance_only_when_its_condition_holds() {
    let mut lib = Library::new();
    lib.load_str(TWO_PIN).unwrap();
    lib.load_str(
        r#"
format = "0.1"
[module]
name = "PAIR"
pins = ["A", "B"]
[params]
both = { default = true }
[[instances]]
id = "R1"
block = "RP"
nodes = ["A", "B"]
[[instances]]
id = "R2"
block = "RP"
nodes = ["A", "B"]
when = "{both}"
"#,
    )
    .unwrap();
    let current = |x: Instance| {
        let mut c = Circuit::new("gnd", vec![supply("V1", "in", 1.0)]);
        c.place(&lib, x).unwrap();
        -solve_op(&c).unwrap().current("V1").unwrap()
    };
    let pair = || Instance::new("X1", "PAIR", ["in", "gnd"]);
    assert!((current(pair()) - 2e-3).abs() < 1e-9);
    assert!((current(pair().with_param_expr("both", "0")) - 1e-3).abs() < 1e-9);
}

#[test]
fn a_string_starting_with_a_brace_is_written_twice() {
    let mut lib = Library::new();
    lib.load_str(
        r#"
format = "0.1"
[part]
name = "BR"
pins = ["1", "2"]
[[body]]
type = "resistor"
id = "{{R}"
nodes = ["1", "2"]
resistance = 1000.0
"#,
    )
    .unwrap();
    let body = &lib.get("BR").unwrap().body.components;
    assert_eq!(body[0].id(), "{R}");
    assert!(lib.get("BR").unwrap().body.bindings.is_empty());
}

#[cfg(feature = "spice")]
#[test]
fn a_subckt_net_named_like_an_open_pin_is_a_net() {
    let deck =
        "t\nV1 out 0 1\nX1 ~ out 0 sub\n.subckt sub a b c\nR1 a b 1k\nR2 a c 1k\n.ends\n.end\n";
    let c = sindr::spice::parse_str(deck).unwrap().circuit;
    assert!(c.nets().contains(&"~"), "{:?}", c.nets());
    assert!(c.node_id("~").is_ok());
    assert!((solve_op(&c).unwrap().voltage("~").unwrap() - 0.5).abs() < 1e-6);
}
