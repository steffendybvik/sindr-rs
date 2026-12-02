//! Parts and modules from files, placed with parameters and simulated:
//! the made-up parts in `tests/parts/`.

#![cfg(feature = "library")]

use sindr::design::Instance;
use sindr::element::{Resistor, VoltageSource};
use sindr::library::{Library, LibraryError};
use sindr::{check_ratings, solve_op, Circuit, CircuitElement, DesignError, SimError};

fn library() -> Library {
    let mut lib = Library::new();
    let names = lib
        .load_dir(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/parts"))
        .unwrap();
    assert_eq!(names.len(), 4, "{names:?}");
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
        DesignError::Param { ref what, .. } if what == "vout"
    ));
    assert!(matches!(
        place(ldo().with_param("iload_max", 2.0)),
        DesignError::FinalParam { ref param, .. } if param == "iload_max"
    ));
    assert!(matches!(
        place(ldo().with_param("vuot", 5.0)),
        DesignError::UnknownParam { ref param, .. } if param == "vuot"
    ));
    assert!(matches!(
        place(ldo().with_param_expr("vout", "v(out)")),
        DesignError::Param { .. }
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
    let typo = "format = \"1.0\"\n[part]\nname = \"X\"\npins = [\"1\"]\nfootprnt = \"0603\"\n";
    assert!(matches!(lib.load_str(typo), Err(LibraryError::Syntax(_))));
    let future = "format = \"2.0\"\n[part]\nname = \"X\"\npins = [\"1\"]\n";
    assert!(matches!(lib.load_str(future), Err(LibraryError::Format(_))));
    let unknown_param = "format = \"1.0\"\n[part]\nname = \"X\"\npins = [\"1\", \"2\"]\n\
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
