//! Every element type read from JSON with only the fields that define it
//! solves: everything else falls back to sindr's documented defaults, so an
//! embedder doesn't invent its own.
#![cfg(feature = "serde")]

use serde_json::{json, Value};
use sindr::element::{DcMotorParams, Mosfet};
use sindr::{solve_op, Circuit, CircuitElement, CrystalParams, FerriteBeadParams};
use sindr_devices::battery::BatteryParams;
use sindr_devices::mosfet::{MosfetKind, MosfetParams};

/// The element under test, with only its defining fields. Its terminals are
/// on `a` (driven at 5 V by `V0`), `b`, `c` and `d` (each 10 kΩ to ground
/// when used).
fn minimal() -> Vec<Value> {
    let two = json!(["a", "b"]);
    let three = json!(["a", "b", "c"]);
    vec![
        json!({"type": "resistor", "id": "X", "nodes": two, "resistance": 1e3}),
        json!({"type": "voltage_source", "id": "X", "nodes": ["b", "0"], "voltage": 1.0}),
        json!({"type": "current_source", "id": "X", "nodes": two, "current": 1e-4}),
        json!({"type": "switch", "id": "X", "nodes": two}),
        json!({"type": "capacitor", "id": "X", "nodes": two, "capacitance": 1e-6}),
        json!({"type": "battery", "id": "X", "nodes": ["b", "0"],
               "params": BatteryParams::cr2032()}),
        json!({"type": "inductor", "id": "X", "nodes": two, "inductance": 1e-3}),
        json!({"type": "diode", "id": "X", "nodes": two}),
        json!({"type": "led", "id": "X", "nodes": two}),
        json!({"type": "bjt", "id": "X", "nodes": three, "kind": "npn"}),
        json!({"type": "mosfet", "id": "X", "nodes": three, "kind": "nmos"}),
        json!({"type": "mosfet", "id": "X", "nodes": three, "kind": "pmos"}),
        json!({"type": "jfet", "id": "X", "nodes": three, "kind": "nchannel"}),
        json!({"type": "vcvs", "id": "X", "nodes": ["b", "0"], "control_nodes": ["a", "0"],
               "gain": 0.5}),
        json!({"type": "vccs", "id": "X", "nodes": ["b", "0"], "control_nodes": ["a", "0"],
               "gm": 1e-4}),
        json!({"type": "ccvs", "id": "X", "nodes": ["b", "0"], "control_source": "V0",
               "rm": 10.0}),
        json!({"type": "cccs", "id": "X", "nodes": ["b", "0"], "control_source": "V0",
               "alpha": 0.5}),
        json!({"type": "pushbutton", "id": "X", "nodes": two}),
        json!({"type": "relay", "id": "X", "nodes": ["a", "0", "b", "c"]}),
        json!({"type": "photoresistor", "id": "X", "nodes": two}),
        json!({"type": "potentiometer", "id": "X", "nodes": three, "resistance": 1e4}),
        json!({"type": "zener_diode", "id": "X", "nodes": ["b", "a"]}),
        json!({"type": "op_amp", "id": "X", "nodes": three}),
        json!({"type": "comparator", "id": "X", "nodes": three}),
        json!({"type": "schottky_diode", "id": "X", "nodes": two}),
        json!({"type": "thermistor", "id": "X", "nodes": two}),
        json!({"type": "photodiode", "id": "X", "nodes": ["b", "a"]}),
        json!({"type": "varactor", "id": "X", "nodes": ["b", "a"]}),
        json!({"type": "igbt", "id": "X", "nodes": three}),
        json!({"type": "transformer", "id": "X", "nodes": ["a", "b", "c", "0"],
               "l1": 1e-3, "l2": 1e-3}),
        json!({"type": "fuse", "id": "X", "nodes": two}),
        json!({"type": "voltage_regulator", "id": "X", "nodes": ["a", "b", "0"],
               "voltage": 3.3}),
        json!({"type": "switching_regulator", "id": "X", "nodes": ["a", "b", "0"],
               "voltage": 3.3}),
        json!({"type": "switch_spdt", "id": "X", "nodes": three}),
        json!({"type": "crystal", "id": "X", "nodes": two,
               "params": CrystalParams::from_datasheet(16e6, 40.0, 5e-12)}),
        json!({"type": "ferrite_bead", "id": "X", "nodes": two,
               "params": FerriteBeadParams::from_datasheet(600.0, 0.1)}),
        json!({"type": "behavioural", "id": "X", "nodes": ["b", "0"], "output": "voltage",
               "expr": "v(a)/2"}),
        json!({"type": "digital_pin", "id": "X", "nodes": ["b", "a", "0"]}),
        json!({"type": "dc_motor", "id": "X", "nodes": two,
               "params": DcMotorParams::new(5.0, 0.01)}),
        json!({"type": "logic_gate", "id": "X", "kind": "not", "nodes": ["b", "c", "a", "0"]}),
    ]
}

#[test]
fn every_element_solves_from_its_defining_fields_alone() {
    let elements = minimal();
    // Every variant of `CircuitElement` is here (the PMOS twice).
    assert_eq!(elements.len(), 40);
    for element in elements {
        let tag = element["type"].as_str().unwrap().to_owned();
        // A pull-down on each of `b`, `c`, `d` the element uses.
        let mut components = vec![
            json!({"type": "voltage_source", "id": "V0", "nodes": ["a", "0"], "voltage": 5.0}),
            json!({"type": "resistor", "id": "RA", "nodes": ["a", "0"], "resistance": 1e4}),
        ];
        let used: Vec<&str> = ["nodes", "control_nodes"]
            .iter()
            .filter_map(|k| element[*k].as_array())
            .flatten()
            .filter_map(Value::as_str)
            .collect();
        for node in ["b", "c", "d"] {
            if used.contains(&node) {
                components.push(json!({"type": "resistor", "id": format!("R{node}"),
                                       "nodes": [node, "0"], "resistance": 1e4}));
            }
        }
        components.push(element);
        let circuit = json!({"ground_node": "0", "components": components});
        let circuit: Circuit =
            serde_json::from_value(circuit).unwrap_or_else(|e| panic!("{tag}: {e}"));
        let op = solve_op(&circuit).unwrap_or_else(|e| panic!("{tag}: {e}"));
        assert!(
            op.node_voltages.values().all(|v| v.is_finite()),
            "{tag}: {:?}",
            op.node_voltages
        );
    }
}

/// A PMOS left to its defaults is an enhancement device: off with its gate
/// at its source. It used to get the NMOS set, a depletion PMOS that
/// conducted there.
#[test]
fn a_pmos_without_params_is_off_at_zero_gate_drive() {
    let circuit: Circuit = serde_json::from_value(json!({
        "ground_node": "0",
        "components": [
            {"type": "voltage_source", "id": "VS", "nodes": ["s", "0"], "voltage": 5.0},
            {"type": "voltage_source", "id": "VG", "nodes": ["g", "0"], "voltage": 5.0},
            {"type": "resistor", "id": "RD", "nodes": ["d", "0"], "resistance": 1e3},
            {"type": "mosfet", "id": "M1", "nodes": ["g", "d", "s"], "kind": "pmos"},
        ],
    }))
    .unwrap();
    let CircuitElement::Mosfet(m) = &circuit.components[3] else {
        unreachable!()
    };
    assert!(m.params.vto < 0.0, "vto {}", m.params.vto);
    // The same part `Mosfet::new` builds in Rust.
    let built = Mosfet::new("M1", ["g".into(), "d".into(), "s".into()], MosfetKind::Pmos);
    assert_eq!(*m, built);
    assert_eq!(built.params, MosfetParams::default_pmos());
    let op = solve_op(&circuit).unwrap();
    assert!(
        op.node_voltages["d"] < 1e-3,
        "v(d) = {}",
        op.node_voltages["d"]
    );
}
