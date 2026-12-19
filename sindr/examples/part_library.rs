//! Parts from files: describe a part and a module in TOML, place them with
//! parameters, solve, and check them against their own limits.
//!
//! The files are inline here; `Library::load_dir` reads a directory of them.
//!
//! Run with: `cargo run --example part_library`

use sindr::design::Instance;
use sindr::element::{Resistor, VoltageSource};
use sindr::library::Library;
use sindr::{check_ratings, solve_op, Circuit, CircuitElement};

/// A resistor whose value an instance sets.
const RESISTOR: &str = r#"
format = "0.1"

[part]
name = "R-0603"
pins = ["1", "2"]
ratings = { power = 0.1 }

[params]
r = { default = 10e3, min = 1e-3, unit = "ohm" }

[[body]]
type = "resistor"
id = "R"
nodes = ["1", "2"]
resistance = "{r}"
"#;

/// A 3.3 V regulator board: the regulator, and a bleeder from the part above.
const BOARD: &str = r#"
format = "0.1"

[module]
name = "LDO-BOARD"
pins = ["VIN", "VOUT", "GND"]
thermal = { rth_ja = 90 }
ratings = { tj_max = 398.15 }
limits = [
  { kind = "voltage", pins = ["VIN", "GND"], max = 15 },
  { kind = "current", pin = "VOUT", max = 1.0 },
]

[params]
vout = { default = 3.3, min = 1.8, max = 5, unit = "V" }

[[body]]
type = "voltage_regulator"
id = "U1"
nodes = ["VIN", "VOUT", "GND"]
voltage = "{vout}"
model = { dropout = 1.1, quiescent_current = 5e-3, current_limit = 1.5 }

[[instances]]
id = "R1"
block = "R-0603"
nodes = ["VOUT", "GND"]
params = { r = "{vout / 1e-3}" }
"#;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut library = Library::new();
    library.load_str(RESISTOR)?;
    library.load_str(BOARD)?;

    // 12 V in, 10 Ω on the output.
    let mut circuit = Circuit::new(
        "0",
        vec![
            VoltageSource::dc("V1", ["vin", "0"], 12.0).into(),
            CircuitElement::Resistor(Resistor {
                id: "RL".into(),
                nodes: ["out".into(), "0".into()],
                resistance: 10.0,
            }),
        ],
    );
    let board = Instance::named(
        "X1",
        "LDO-BOARD",
        [("VIN", "vin"), ("VOUT", "out"), ("GND", "0")],
    )
    .with_param("vout", 5.0);
    circuit.place(&library, board)?;

    let result = solve_op(&circuit)?;
    println!("out = {:.2} V", result.voltage("out").unwrap_or(f64::NAN));

    // 7 V across the regulator at 0.5 A is 3.6 W: far too hot at 90 K/W.
    let report = check_ratings(&circuit, &result)?;
    for check in report.for_part("X1") {
        println!(
            "X1 {:?} {}: {:.2} {} of {:.2}: {:?}",
            check.rating,
            check.on.as_deref().unwrap_or("junction"),
            check.worst.unwrap_or(f64::NAN),
            check.rating.unit(),
            check.limit.unwrap_or(f64::NAN),
            check.status,
        );
    }
    assert!(!report.is_safe());
    Ok(())
}
