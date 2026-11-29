//! Timestep control: steps land on waveform breakpoints, shrink where the
//! local truncation error demands, and grow on smooth stretches.

use sindr::element::{Capacitor, CurrentSource, FerriteBead, Resistor, VoltageSource};
use sindr::{
    solve_transient, Circuit, CircuitElement, SimError, Solver, SolverOptions, TransientConfig,
    TransientData, Waveform,
};

/// 0 → 1 V pulse at 10 µs with 1 ns edges, 40 µs wide, into RC with τ = 1 µs.
const DELAY: f64 = 10e-6;
const EDGE: f64 = 1e-9;
const WIDTH: f64 = 40e-6;
const TAU: f64 = 1e-6;

fn pulse_rc() -> Circuit {
    Circuit {
        ground_node: "0".into(),
        components: vec![
            CircuitElement::VoltageSource(VoltageSource {
                id: "V1".into(),
                nodes: ["in".into(), "0".into()],
                voltage: 0.0,
                waveform: Some(Waveform::Pulse {
                    v1: 0.0,
                    v2: 1.0,
                    delay: DELAY,
                    rise_time: EDGE,
                    fall_time: EDGE,
                    pulse_width: WIDTH,
                    period: 1.0,
                }),
            }),
            CircuitElement::Resistor(Resistor {
                id: "R1".into(),
                nodes: ["in".into(), "out".into()],
                resistance: 1e3,
            }),
            CircuitElement::Capacitor(Capacitor {
                id: "C1".into(),
                nodes: ["out".into(), "0".into()],
                capacitance: TAU / 1e3,
            }),
        ],
        ..Default::default()
    }
}

/// The RC output, treating each 1 ns edge as an ideal step at its midpoint
/// (an error of about edge/2τ = 5e-4).
fn exact(t: f64) -> f64 {
    let rise = DELAY + EDGE / 2.0;
    let fall = DELAY + EDGE + WIDTH + EDGE / 2.0;
    if t < rise {
        0.0
    } else if t < fall {
        1.0 - (-(t - rise) / TAU).exp()
    } else {
        (1.0 - (-(fall - rise) / TAU).exp()) * (-(t - fall) / TAU).exp()
    }
}

fn run(config: &TransientConfig) -> TransientData {
    solve_transient(&pulse_rc(), config)
        .unwrap()
        .transient
        .unwrap()
}

fn has_snapshot_at(tran: &TransientData, t: f64) -> bool {
    tran.timesteps
        .iter()
        .any(|s| (s.time - t).abs() <= 1e-12 * t)
}

/// A 100 µs run with output every 10 µs: the 1 ns edges fall between grid
/// points, yet the stepper lands on all four corners of the pulse, follows
/// the RC response to within the tolerance, and does it in a small fraction
/// of the steps a fixed step fine enough for the edges would take.
#[test]
fn pulse_edges_land_on_breakpoints_and_are_resolved() {
    let tran = run(&TransientConfig::new(100e-6, 10e-6));

    for corner in [
        DELAY,
        DELAY + EDGE,
        DELAY + EDGE + WIDTH,
        DELAY + 2.0 * EDGE + WIDTH,
    ] {
        assert!(has_snapshot_at(&tran, corner), "no snapshot at {corner}");
    }
    for s in &tran.timesteps {
        let (got, want) = (s.node_voltages["out"], exact(s.time));
        assert!((got - want).abs() < 1e-2, "t = {}: {got} vs {want}", s.time);
    }

    // The shortest step taken is the 1 ns edge; a fixed step that short
    // would need 1e5 steps for the run.
    let shortest = tran
        .timesteps
        .windows(2)
        .map(|w| w[1].time - w[0].time)
        .fold(f64::MAX, f64::min);
    assert!(shortest <= EDGE * (1.0 + 1e-6), "shortest step {shortest}");
    let stats = tran.stats;
    assert_eq!(stats.accepted_steps, tran.timesteps.len());
    assert!(
        stats.accepted_steps < 1_000,
        "{} steps (fixed at the edge would be {})",
        stats.accepted_steps,
        (100e-6 / EDGE) as usize
    );
}

/// The step grows back after an edge: most of the flat stretch after the
/// response has settled is covered by the longest step allowed.
#[test]
fn step_grows_on_smooth_stretches() {
    let tran = run(&TransientConfig::new(100e-6, 10e-6));
    let long_steps = tran
        .timesteps
        .windows(2)
        .filter(|w| w[0].time > 70e-6 && w[1].time - w[0].time > 5e-6)
        .count();
    assert!(long_steps >= 2, "{long_steps} long steps after 70 µs");
}

/// With a step too coarse for the response, the error control rejects
/// steps and shortens them, and counts the rejections.
#[test]
fn lte_rejections_are_counted() {
    let tran = run(&TransientConfig::new(100e-6, 10e-6));
    assert!(tran.stats.lte_rejections > 0, "{:?}", tran.stats);
    assert_eq!(tran.stats.newton_rejections, 0);
}

/// Fixed-step runs still land on breakpoints, so the edges aren't skipped,
/// but take every other step at `tstep`.
#[test]
fn fixed_step_runs_land_on_breakpoints() {
    let tran = run(&TransientConfig::new(100e-6, 10e-6).with_fixed_step());
    for corner in [
        DELAY,
        DELAY + EDGE,
        DELAY + EDGE + WIDTH,
        DELAY + 2.0 * EDGE + WIDTH,
    ] {
        assert!(has_snapshot_at(&tran, corner), "no snapshot at {corner}");
    }
    assert_eq!(tran.stats.lte_rejections, 0);
}

/// 1 A driven into a ferrite bead whose far end is open: no DC path to
/// ground, so the driven node ramps without limit and no step follows it.
/// The run stops with `TimestepTooSmall` instead of taking millions of
/// steps of 0.1 ps (it took 43 million, three minutes, for 4 µs).
#[test]
fn a_node_that_ramps_without_limit_stops_with_timestep_too_small() {
    let circuit = sindr::Circuit::new(
        "0",
        vec![
            sindr::CircuitElement::CurrentSource(CurrentSource {
                id: "I1".into(),
                nodes: ["0".into(), "a".into()],
                current: 1.0,
                waveform: None,
            }),
            sindr::CircuitElement::FerriteBead(FerriteBead {
                id: "FB1".into(),
                nodes: ["a".into(), "open".into()],
                params: sindr::FerriteBeadParams::from_datasheet(1e3, 0.1),
            }),
        ],
    );
    let started = std::time::Instant::now();
    let err = sindr::solve_transient(&circuit, &sindr::TransientConfig::new(4e-6, 1e-7))
        .expect_err("can't be followed");
    assert!(
        matches!(err, sindr::SimError::TimestepTooSmall { time, step } if time < 4e-6 && step < 1e-10),
        "{err:?}"
    );
    assert!(
        started.elapsed().as_secs() < 30,
        "took {:?}",
        started.elapsed()
    );
}

/// 137 MHz into RC with τ = 1 ns.
fn fast_rc() -> Circuit {
    Circuit {
        ground_node: "0".into(),
        components: vec![
            CircuitElement::VoltageSource(VoltageSource {
                id: "V1".into(),
                nodes: ["in".into(), "0".into()],
                voltage: 0.0,
                waveform: Some(Waveform::Sine {
                    amplitude: 1.0,
                    frequency: 137e6,
                    offset: 0.0,
                    phase: 0.0,
                }),
            }),
            CircuitElement::Resistor(Resistor {
                id: "R1".into(),
                nodes: ["in".into(), "out".into()],
                resistance: 1e3,
            }),
            CircuitElement::Capacitor(Capacitor {
                id: "C1".into(),
                nodes: ["out".into(), "0".into()],
                capacitance: 1e-12,
            }),
        ],
        ..Default::default()
    }
}

/// [`fast_rc`] written out only every 1 µs. Following the sine takes steps
/// four decades below `tstep` for the whole run, every one accepted: a fast
/// circuit with a coarse `tstep`, not a stuck one.
#[test]
fn a_fast_circuit_with_a_coarse_tstep_runs_to_the_end() {
    let tran = solve_transient(&fast_rc(), &TransientConfig::new(3e-6, 1e-6))
        .expect("runs")
        .transient
        .unwrap();
    let last = tran.timesteps.last().expect("steps");
    assert!((last.time - 3e-6).abs() < 1e-12, "{}", last.time);
    assert!(
        tran.stats.accepted_steps > 10_000,
        "{}",
        tran.stats.accepted_steps
    );
}

/// The same run with a budget of 2 000 steps: its step settles well above
/// the floor, so only the budget stops it, short of `tstop`.
#[test]
fn a_run_whose_step_settles_above_the_floor_stops_at_the_step_budget() {
    let mut options = SolverOptions::default();
    options.max_transient_steps = 2_000;
    let err = Solver::new(options)
        .transient(&fast_rc(), &TransientConfig::new(3e-6, 1e-6))
        .unwrap_err();
    let SimError::TimestepTooSmall { time, step } = err else {
        panic!("{err}")
    };
    assert!(time < 3e-6, "{time}");
    // Above ten times the floor (1e-6 · tstep).
    assert!(step > 1e-11, "{step}");
}

/// The steps after a corner are checked like any other. A 1 ms delay in a
/// 1 ms output grid puts the edge a long way from the last step, so a
/// restart's first steps (backward Euler, then one with too few points for
/// an error estimate) used to go unchecked: 0.909 V at 10 µs past the edge,
/// where the RC is at 0.99996, then a 2× step that overshot to 1.07.
#[test]
fn steps_after_a_restart_are_checked() {
    let delay = 1e-3;
    let mut circuit = pulse_rc();
    let CircuitElement::VoltageSource(v1) = &mut circuit.components[0] else {
        unreachable!()
    };
    v1.waveform = Some(Waveform::Pulse {
        v1: 0.0,
        v2: 1.0,
        delay,
        rise_time: EDGE,
        fall_time: EDGE,
        pulse_width: 1.0,
        period: 2.0,
    });
    let tran = solve_transient(&circuit, &TransientConfig::new(3e-3, 1e-3))
        .unwrap()
        .transient
        .unwrap();
    let rise = delay + EDGE / 2.0;
    for s in &tran.timesteps {
        let want = if s.time < rise {
            0.0
        } else {
            1.0 - (-(s.time - rise) / TAU).exp()
        };
        let got = s.node_voltages["out"];
        assert!((got - want).abs() < 1e-2, "t = {}: {got} vs {want}", s.time);
    }
}

/// The same after a session changes a source: the step that follows is
/// checked, so 1 µs (one τ) later the RC is at 1 − 1/e, not backward
/// Euler's 0.5 from one unchecked step.
#[test]
fn steps_after_set_source_are_checked() {
    use sindr::TransientSession;
    let mut circuit = pulse_rc();
    let CircuitElement::VoltageSource(v1) = &mut circuit.components[0] else {
        unreachable!()
    };
    v1.waveform = None;
    let mut sim = TransientSession::new(&circuit, &TransientConfig::new(1e-3, 1e-4)).unwrap();
    sim.advance_to(1e-4).unwrap();
    sim.set_source("V1", 1.0).unwrap();
    sim.advance_to(1e-4 + TAU).unwrap();
    let got = sim.voltage("out").unwrap();
    let want = 1.0 - (-1.0f64).exp();
    assert!((got - want).abs() < 1e-2, "{got} vs {want}");
}
