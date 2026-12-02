//! An [`OpSession`] re-solve gives a cold solve's answer, whether the
//! wiring stayed (a warm re-solve) or changed (a cold one).

use sindr::element::{Diode, Resistor, VoltageSource};
use sindr::{
    solve_op, Circuit, CircuitElement, OpSession, SimError, SimulationResult, SolverOptions,
};

/// Largest node-voltage difference, after checking both have the same nodes.
fn max_diff(a: &SimulationResult, b: &SimulationResult) -> f64 {
    assert_eq!(a.node_voltages.len(), b.node_voltages.len());
    a.node_voltages
        .iter()
        .map(|(n, v)| (v - b.node_voltages[n]).abs())
        .fold(0.0, f64::max)
}

/// Each resistor in `circuit` scaled by `k`.
#[cfg(feature = "examples")]
fn scale_resistors(circuit: &mut Circuit, k: f64) -> usize {
    let mut n = 0;
    for c in &mut circuit.components {
        if let CircuitElement::Resistor(r) = c {
            r.resistance *= k;
            n += 1;
        }
    }
    n
}

#[cfg(feature = "examples")]
#[test]
fn every_example_re_solves_to_its_cold_answer() {
    let mut warm = 0;
    for example in sindr::get_examples() {
        let mut circuit = example.circuit;
        let mut op = OpSession::new();
        let Ok(first) = op.solve(&circuit) else {
            assert!(solve_op(&circuit).is_err(), "{}: cold solves", example.id);
            continue;
        };
        assert!(max_diff(&first, &solve_op(&circuit).unwrap()) == 0.0);
        if scale_resistors(&mut circuit, 1.3) == 0 {
            continue;
        }
        let cold = solve_op(&circuit).unwrap();
        let again = op.solve(&circuit).unwrap();
        let d = max_diff(&again, &cold);
        assert!(d < 1e-6, "{}: {d:e} V off", example.id);
        assert_eq!(again.component_results.len(), cold.component_results.len());
        warm += 1;
    }
    assert!(warm >= 10, "only {warm} examples re-solved");
}

fn diode_ladder(stages: usize) -> Circuit {
    let mut components = vec![CircuitElement::VoltageSource(VoltageSource {
        id: "V1".into(),
        nodes: ["n0".into(), "0".into()],
        voltage: 5.0,
        waveform: None,
    })];
    for i in 1..=stages {
        components.push(CircuitElement::Resistor(Resistor {
            id: format!("R{i}"),
            nodes: [format!("n{}", i - 1).into(), format!("n{i}").into()],
            resistance: 1e3,
        }));
        components.push(CircuitElement::Diode(Diode {
            id: format!("D{i}"),
            nodes: [format!("n{i}").into(), "0".into()],
            temperature: 300.15,
            model: None,
        }));
    }
    Circuit::new("0", components)
}

#[test]
fn a_rewired_circuit_is_solved_cold() {
    let mut op = OpSession::new();
    op.solve(&diode_ladder(5)).unwrap();
    // A stage more: new nodes, so the old node map can't be used.
    let longer = diode_ladder(6);
    let r = op.solve(&longer).unwrap();
    assert!(r.voltage("n6").is_some());
    assert_eq!(max_diff(&r, &solve_op(&longer).unwrap()), 0.0);
    // Same parts, a diode moved to another node.
    let mut moved = longer.clone();
    if let CircuitElement::Diode(d) = &mut moved.components[2] {
        d.nodes[0] = "n2".into();
    }
    let r = op.solve(&moved).unwrap();
    assert_eq!(max_diff(&r, &solve_op(&moved).unwrap()), 0.0);
}

#[test]
fn a_bad_value_is_still_refused_and_the_next_solve_recovers() {
    let mut circuit = diode_ladder(3);
    let mut op = OpSession::new();
    op.solve(&circuit).unwrap();
    if let CircuitElement::Resistor(r) = &mut circuit.components[1] {
        r.resistance = -1.0;
    }
    assert!(matches!(
        op.solve(&circuit),
        Err(SimError::InvalidComponent { .. })
    ));
    if let CircuitElement::Resistor(r) = &mut circuit.components[1] {
        r.resistance = 2e3;
    }
    let r = op.solve(&circuit).unwrap();
    assert!(max_diff(&r, &solve_op(&circuit).unwrap()) < 1e-9);
}

#[test]
fn a_floating_node_is_still_refused_after_a_good_solve() {
    let mut op = OpSession::new();
    op.solve(&diode_ladder(3)).unwrap();
    let mut circuit = diode_ladder(3);
    circuit.components.pop();
    assert!(matches!(op.solve(&circuit), Err(SimError::FloatingNode(_))));
}

#[test]
fn options_are_checked_and_used() {
    let mut bad = SolverOptions::default();
    bad.reltol = 0.0;
    assert!(matches!(
        OpSession::with_options(bad),
        Err(SimError::InvalidConfig { .. })
    ));
    let circuit = diode_ladder(3);
    let seeded = SolverOptions::default().with_nodeset([("n1".to_string(), 0.7)].into());
    let cold = sindr::Solver::new(seeded.clone()).op(&circuit).unwrap();
    let mut op = OpSession::with_options(seeded).unwrap();
    assert_eq!(max_diff(&op.solve(&circuit).unwrap(), &cold), 0.0);
}
