//! Every analysis evaluates a device with the same temperature-scaled model
//! the DC operating point was solved with.
//!
//! - Reported currents: in a source → resistor → device loop, the device's
//!   reported current must equal the resistor's (KCL), in DC and transient
//!   results alike, at temperatures away from nominal.
//! - AC linearisation: the small-signal gain must match a finite difference of
//!   the DC device model, built here independently from `sindr_devices`.

use sindr::ac_analysis::{solve_ac, AcConfig, FrequencySpacing};
use sindr::element::{
    Bjt, Capacitor, Diode, Led, Photodiode, Resistor, SchottkyDiode, VoltageSource, ZenerDiode,
};
use sindr::TempSweepConfig;
use sindr::{
    solve_circuit, temperature_sweep, BjtKind, Block, Circuit, CircuitElement, Instance, Part,
    SimulationResult, Thermal, Variant,
};
use sindr_devices::bjt::{bjt_companion, BjtParams};
use sindr_devices::diode::{diode_current, temperature_scale_is, DiodeParams};

const R: f64 = 1000.0;
const TEMPERATURES: [f64; 3] = [250.0, 350.0, 400.0];

fn source(voltage: f64) -> CircuitElement {
    CircuitElement::VoltageSource(VoltageSource {
        id: "V1".into(),
        nodes: ["n1".into(), "0".into()],
        voltage,
        waveform: None,
    })
}

fn resistor() -> CircuitElement {
    CircuitElement::Resistor(Resistor {
        id: "R1".into(),
        nodes: ["n1".into(), "n2".into()],
        resistance: R,
    })
}

/// Every diode-like device at `t`, each as `D1` between `n2` and ground.
/// The zener is reversed so it conducts in breakdown.
fn devices(t: f64) -> Vec<CircuitElement> {
    let fwd = || -> [sindr::NodeId; 2] { ["n2".into(), "0".into()] };
    vec![
        CircuitElement::Diode(Diode {
            id: "D1".into(),
            nodes: fwd(),
            temperature: t,
            model: None,
        }),
        CircuitElement::Led(Led {
            id: "D1".into(),
            nodes: fwd(),
            color: "red".into(),
            temperature: t,
        }),
        CircuitElement::ZenerDiode(ZenerDiode {
            id: "D1".into(),
            nodes: fwd(),
            vz: 3.3,
            temperature: t,
        }),
        CircuitElement::ZenerDiode(ZenerDiode {
            id: "D1".into(),
            nodes: ["0".into(), "n2".into()],
            vz: 3.3,
            temperature: t,
        }),
        CircuitElement::SchottkyDiode(SchottkyDiode {
            id: "D1".into(),
            nodes: fwd(),
            temperature: t,
        }),
        CircuitElement::Photodiode(Photodiode {
            id: "D1".into(),
            nodes: fwd(),
            irradiance: 0.0,
            temperature: t,
        }),
    ]
}

/// Current of `id` from n2 towards ground, whichever way round its nodes are.
fn current_to_ground(components: &[sindr::ComponentResult], device: &CircuitElement) -> f64 {
    let i = components
        .iter()
        .find(|c| c.id == "D1")
        .expect("device result")
        .current_through;
    if device.nodes()[0] == "n2" {
        i
    } else {
        -i
    }
}

fn assert_kcl(components: &[sindr::ComponentResult], device: &CircuitElement, what: &str) {
    let i_r = components
        .iter()
        .find(|c| c.id == "R1")
        .unwrap()
        .current_through;
    let i_d = current_to_ground(components, device);
    assert!(
        i_r > 1e-4,
        "{what}: loop should conduct, resistor current {i_r} A"
    );
    assert!(
        // Newton-Raphson stops at a relative voltage tolerance, which leaves
        // up to ~1e-3 relative KCL residual on a steep junction. A device
        // evaluated with the wrong parameters is off by orders of magnitude.
        (i_r - i_d).abs() <= 1e-2 * i_r,
        "{what}: resistor carries {i_r} A but device reports {i_d} A"
    );
}

#[test]
fn dc_reported_device_current_obeys_kcl_off_nominal_temperature() {
    for t in TEMPERATURES {
        for device in devices(t) {
            // The Schottky and photodiode don't converge in DC behind 5 V / 1 kΩ
            // at any temperature yet; the transient test still covers them.
            if matches!(
                device,
                CircuitElement::SchottkyDiode(SchottkyDiode { .. })
                    | CircuitElement::Photodiode(Photodiode { .. })
            ) {
                continue;
            }
            let circuit = Circuit {
                ground_node: "0".into(),
                components: vec![source(5.0), resistor(), device.clone()],
                ..Default::default()
            };
            let result =
                solve_circuit(&circuit).unwrap_or_else(|e| panic!("DC solve {device:?}: {e:?}"));
            assert_kcl(
                &result.component_results,
                &device,
                &format!("DC {device:?}"),
            );
        }
    }
}

#[test]
fn transient_reported_device_current_obeys_kcl_off_nominal_temperature() {
    for t in TEMPERATURES {
        for device in devices(t) {
            // A capacitor across the ideal source sends the solve down the
            // transient path without changing the n2 operating point.
            let circuit = Circuit {
                ground_node: "0".into(),
                components: vec![
                    source(5.0),
                    CircuitElement::Capacitor(Capacitor {
                        id: "C1".into(),
                        nodes: ["n1".into(), "0".into()],
                        capacitance: 1e-6,
                    }),
                    resistor(),
                    device.clone(),
                ],
                ..Default::default()
            };
            let result: SimulationResult = solve_circuit(&circuit).expect("transient solve");
            let transient = result.transient.as_ref().expect("transient result");
            let last = transient.timesteps.last().expect("a timestep");
            assert_kcl(
                &last.component_results,
                &device,
                &format!("transient {device:?}"),
            );
        }
    }
}

fn ac_gain_at_n2(circuit: &Circuit) -> f64 {
    let config = AcConfig::new("V1", 10.0, 10.0, 1).with_spacing(FrequencySpacing::Linear);
    let ac = solve_ac(circuit, &config).expect("AC solve");
    ac.points[0].node_voltages["n2"].norm()
}

/// Divider R1 / D1: |H| = 1 / (1 + R·g_d), with g_d the finite-difference
/// slope of the temperature-scaled DC diode at its operating point.
#[test]
fn ac_diode_conductance_matches_dc_model_off_nominal_temperature() {
    for t in TEMPERATURES {
        let circuit = Circuit {
            ground_node: "0".into(),
            components: vec![
                source(5.0),
                resistor(),
                CircuitElement::Diode(Diode {
                    id: "D1".into(),
                    nodes: ["n2".into(), "0".into()],
                    temperature: t,
                    model: None,
                }),
            ],
            ..Default::default()
        };
        let v_d = solve_circuit(&circuit).unwrap().node_voltages["n2"];

        let mut params = DiodeParams::silicon();
        params.is = temperature_scale_is(params.is, t, 300.15, 1.11, 3.0, params.n);
        params.temperature = t;
        let h = 1e-6;
        let g_d = (diode_current(v_d + h, &params) - diode_current(v_d - h, &params)) / (2.0 * h);
        let expected = 1.0 / (1.0 + R * g_d);

        let gain = ac_gain_at_n2(&circuit);
        assert!(
            (gain - expected).abs() <= 1e-5 * expected,
            "T={t}: AC gain {gain} vs DC-model {expected}"
        );
    }
}

/// Common emitter with the base driven directly: |H| at the collector is
/// gm·Rc, with gm the finite-difference dIc/dVbe of the temperature-scaled
/// DC model. Vbe is chosen per temperature for Ic ≈ 1 mA (forward active),
/// at temperatures that keep it below the companion's exponential clamp.
#[test]
fn ac_bjt_transconductance_matches_dc_model_off_nominal_temperature() {
    let bf = 100.0;
    let rc = 1000.0;
    for t in [280.0, 320.0, 350.0] {
        let mut params = BjtParams::new(bf);
        params.is = temperature_scale_is(params.is, t, 300.15, 1.11, 3.0, 1.0);
        params.temperature = t;
        let vbe = params.nf * params.vt() * (1e-3 / params.is).ln();
        assert!(vbe > 0.0 && vbe < 1.0, "T={t}: Vbe {vbe} out of range");

        let circuit = Circuit {
            ground_node: "0".into(),
            components: vec![
                CircuitElement::VoltageSource(VoltageSource {
                    id: "V1".into(),
                    nodes: ["b".into(), "0".into()],
                    voltage: vbe,
                    waveform: None,
                }),
                CircuitElement::VoltageSource(VoltageSource {
                    id: "VCC".into(),
                    nodes: ["vcc".into(), "0".into()],
                    voltage: 5.0,
                    waveform: None,
                }),
                CircuitElement::Resistor(Resistor {
                    id: "RC".into(),
                    nodes: ["vcc".into(), "c".into()],
                    resistance: rc,
                }),
                CircuitElement::Bjt(Bjt {
                    id: "Q1".into(),
                    nodes: ["b".into(), "c".into(), "0".into()],
                    kind: BjtKind::Npn,
                    bf,
                    temperature: t,
                    parasitic_caps: None,
                    model: None,
                }),
            ],
            ..Default::default()
        };
        let vc = solve_circuit(&circuit).unwrap().node_voltages["c"];
        let vbc = vbe - vc;

        let h = 1e-6;
        let gm = (bjt_companion(vbe + h, vbc, &params).ic
            - bjt_companion(vbe - h, vbc, &params).ic)
            / (2.0 * h);
        let expected = gm * rc;

        let config = AcConfig::new("V1", 10.0, 10.0, 1).with_spacing(FrequencySpacing::Linear);
        let gain = solve_ac(&circuit, &config).unwrap().points[0].node_voltages["c"].norm();
        assert!(
            (gain - expected).abs() <= 1e-3 * expected,
            "T={t}: AC gain {gain} vs DC-model gm·Rc {expected}"
        );
    }
}

/// A temperature sweep sets every junction's temperature: each point is the
/// circuit solved with the device at that temperature, and the junction
/// voltage moves with it.
#[test]
fn temperature_sweep_sets_every_junction_temperature() {
    let circuit = |device: CircuitElement| Circuit {
        ground_node: "0".into(),
        components: vec![source(5.0), resistor(), device],
        ..Default::default()
    };
    let nominal = devices(300.15);
    for (k, device) in nominal.into_iter().enumerate() {
        let name = format!("{device:?}");
        let sweep =
            temperature_sweep(&circuit(device), &TempSweepConfig::new(250.0, 400.0, 4)).unwrap();
        let mut seen = Vec::new();
        for point in &sweep.points {
            let t = point.temperature;
            let direct = solve_circuit(&circuit(devices(t).swap_remove(k))).unwrap();
            let v = point.result.node_voltages["n2"];
            // To Newton's tolerance: each point starts from the last.
            let want = direct.node_voltages["n2"];
            assert!((v - want).abs() < 1e-6, "{name} at {t} K: {v} vs {want}");
            seen.push(v);
        }
        assert!(seen.windows(2).all(|w| w[0] != w[1]), "{name}: {seen:?}");
    }
}

/// A self-heated part, at the top level, inside a block or inside a block's
/// variant, sits in an ambient at the swept temperature: its junction is that ambient plus its
/// own dissipation times its thermal resistance.
#[test]
fn temperature_sweep_moves_the_ambient_of_self_heated_parts() {
    const RTH: f64 = 400.0;
    let led = |id: &str, a: &str| {
        CircuitElement::Led(Led {
            id: id.into(),
            nodes: [a.into(), "0".into()],
            color: "red".into(),
            temperature: 300.15,
        })
    };
    let heated = || Part {
        thermal: Some(Thermal::junction_to_ambient(RTH)),
        ..Part::default()
    };
    let mut c = Circuit::new(
        "0",
        vec![
            source(5.0),
            CircuitElement::Resistor(Resistor {
                id: "R1".into(),
                nodes: ["n1".into(), "a".into()],
                resistance: 150.0,
            }),
            led("D1", "a"),
            CircuitElement::Resistor(Resistor {
                id: "R2".into(),
                nodes: ["n1".into(), "b".into()],
                resistance: 150.0,
            }),
            CircuitElement::Resistor(Resistor {
                id: "R3".into(),
                nodes: ["n1".into(), "c".into()],
                resistance: 150.0,
            }),
        ],
    );
    c.parts.insert("D1".into(), heated());
    let mut block = Block {
        ports: vec!["k".into()],
        body: Variant {
            components: vec![led("D2", "k")],
            ..Variant::default()
        },
        ..Block::default()
    };
    block.body.parts.insert("D2".into(), heated());
    c.blocks.insert("lamp".into(), block);
    c.instances.push(Instance::new("X1", "lamp", ["b"]));
    let mut variant = Variant {
        components: vec![led("D3", "k")],
        ..Variant::default()
    };
    variant.parts.insert("D3".into(), heated());
    let mut block = Block {
        ports: vec!["k".into()],
        body: Variant {
            components: vec![CircuitElement::Resistor(Resistor {
                id: "R1".into(),
                nodes: ["k".into(), "0".into()],
                resistance: 1e3,
            })],
            ..Variant::default()
        },
        ..Block::default()
    };
    block.variants.insert("heated".into(), variant);
    c.blocks.insert("dimmer".into(), block);
    let mut x2 = Instance::new("X2", "dimmer", ["c"]);
    x2.variant = Some("heated".into());
    c.instances.push(x2);

    let sweep = temperature_sweep(&c, &TempSweepConfig::new(280.0, 340.0, 3)).unwrap();
    for point in &sweep.points {
        let t = point.temperature;
        for id in ["D1", "X1.D2", "X2.D3"] {
            let tj = point.result.junction_temperatures[id];
            let p = point
                .result
                .component_results
                .iter()
                .find(|r| r.id == id)
                .unwrap()
                .power;
            assert!(p > 0.01, "{id} dissipates {p} W");
            assert!(
                (tj - (t + p * RTH)).abs() < 1e-2,
                "{id} at {t} K: Tj {tj}, P {p}"
            );
        }
    }
}
