//! Checks every element must pass, so a new one can't quietly miss a piece.
//!
//! [`expected`] says, for each element kind, what it should have: a SPICE
//! primitive, noise sources, nonlinear stamps, ratings. Its match has no
//! wildcard, so a new element doesn't compile until it is filled in, and the
//! tests below then hold every element to its row.

use crate::circuit::*;
use crate::element::*;
use crate::handle::NodeId;
use sindr_devices::bjt::BjtKind;
use sindr_devices::jfet::JfetKind;
use sindr_devices::mosfet::{MosfetKind, MosfetParams};

/// One of every element, with nets `<id>.0`, `<id>.1`, …, so a test can
/// tell which field an accessor reached.
pub(crate) fn every_element() -> Vec<CircuitElement> {
    fn n<const N: usize>(id: &str) -> [NodeId; N] {
        std::array::from_fn(|k| format!("{id}.{k}").into())
    }
    vec![
        CircuitElement::Resistor(Resistor {
            id: "R".into(),
            nodes: n("R"),
            resistance: 1.0,
        }),
        CircuitElement::VoltageSource(VoltageSource {
            id: "V".into(),
            nodes: n("V"),
            voltage: 1.0,
            waveform: None,
        }),
        CircuitElement::CurrentSource(CurrentSource {
            id: "I".into(),
            nodes: n("I"),
            current: 1.0,
            waveform: None,
        }),
        CircuitElement::Switch(Switch {
            id: "S".into(),
            nodes: n("S"),
            closed: true,
        }),
        CircuitElement::Capacitor(Capacitor {
            id: "C".into(),
            nodes: n("C"),
            capacitance: 1.0,
        }),
        CircuitElement::Battery(Battery {
            id: "B".into(),
            nodes: n("B"),
            params: sindr_devices::battery::BatteryParams::constant(3.0, 1.0, 0.1),
            state_of_charge: 1.0,
        }),
        CircuitElement::Inductor(Inductor {
            id: "L".into(),
            nodes: n("L"),
            inductance: 1.0,
            saturation: None,
        }),
        CircuitElement::Diode(Diode {
            id: "D".into(),
            nodes: n("D"),
            temperature: 300.15,
            model: None,
        }),
        CircuitElement::Led(Led {
            id: "LED".into(),
            nodes: n("LED"),
            color: "red".into(),
            temperature: 300.15,
        }),
        CircuitElement::Bjt(Bjt {
            id: "Q".into(),
            nodes: n("Q"),
            kind: BjtKind::Npn,
            bf: 100.0,
            temperature: 300.15,
            parasitic_caps: None,
            model: None,
        }),
        CircuitElement::Mosfet(Mosfet {
            id: "M".into(),
            nodes: n("M"),
            kind: MosfetKind::Nmos,
            params: MosfetParams::default_nmos(),
            parasitic_caps: None,
            body_diode: None,
        }),
        CircuitElement::Jfet(Jfet {
            id: "J".into(),
            nodes: n("J"),
            kind: JfetKind::NChannel,
            idss: 1e-3,
            vp: -2.0,
            parasitic_caps: None,
        }),
        CircuitElement::Vcvs(Vcvs {
            id: "E".into(),
            nodes: n("E"),
            control_nodes: ["E.c0".into(), "E.c1".into()],
            gain: 1.0,
        }),
        CircuitElement::Vccs(Vccs {
            id: "G".into(),
            nodes: n("G"),
            control_nodes: ["G.c0".into(), "G.c1".into()],
            gm: 1.0,
        }),
        CircuitElement::Ccvs(Ccvs {
            id: "H".into(),
            nodes: n("H"),
            control_source: "V".into(),
            rm: 1.0,
        }),
        CircuitElement::Cccs(Cccs {
            id: "F".into(),
            nodes: n("F"),
            control_source: "V".into(),
            alpha: 1.0,
        }),
        CircuitElement::Pushbutton(Pushbutton {
            id: "PB".into(),
            nodes: n("PB"),
            closed: false,
        }),
        CircuitElement::Relay(Relay {
            id: "K".into(),
            nodes: n("K"),
            coil_resistance: 500.0,
            pickup_voltage: 3.0,
            inductance: 0.0,
        }),
        CircuitElement::Photoresistor(Photoresistor {
            id: "LDR".into(),
            nodes: n("LDR"),
            light_level: 0.5,
        }),
        CircuitElement::Potentiometer(Potentiometer {
            id: "POT".into(),
            nodes: n("POT"),
            resistance: 1e3,
            position: 0.5,
        }),
        CircuitElement::ZenerDiode(ZenerDiode {
            id: "DZ".into(),
            nodes: n("DZ"),
            vz: 5.1,
            temperature: 300.15,
        }),
        CircuitElement::OpAmp(OpAmp {
            id: "U".into(),
            nodes: n("U"),
            v_pos: 15.0,
            v_neg: -15.0,
            model: None,
        }),
        CircuitElement::Comparator(Comparator {
            id: "CMP".into(),
            nodes: n("CMP"),
            v_pos: 5.0,
            v_neg: 0.0,
        }),
        CircuitElement::SchottkyDiode(SchottkyDiode {
            id: "DS".into(),
            nodes: n("DS"),
            temperature: 300.15,
        }),
        CircuitElement::Thermistor(Thermistor {
            id: "TH".into(),
            nodes: n("TH"),
            temperature: 298.15,
        }),
        CircuitElement::Photodiode(Photodiode {
            id: "PD".into(),
            nodes: n("PD"),
            irradiance: 1.0,
            temperature: 300.15,
        }),
        CircuitElement::Varactor(Varactor {
            id: "CV".into(),
            nodes: n("CV"),
            params: sindr_devices::varactor::VaractorParams::default(),
        }),
        CircuitElement::Igbt(Igbt {
            id: "Z".into(),
            nodes: n("Z"),
            params: sindr_devices::igbt::IgbtParams::default(),
        }),
        CircuitElement::Transformer(Transformer {
            id: "T".into(),
            nodes: n("T"),
            l1: 1.0,
            l2: 1.0,
            k: 0.99,
            saturation: None,
        }),
        CircuitElement::Fuse(Fuse {
            id: "FU".into(),
            nodes: n("FU"),
            rating: 1.0,
            blown: false,
        }),
        CircuitElement::VoltageRegulator(VoltageRegulator {
            id: "REG".into(),
            nodes: n("REG"),
            voltage: 5.0,
            model: None,
        }),
        CircuitElement::SwitchingRegulator(SwitchingRegulator {
            id: "SMPS".into(),
            nodes: n("SMPS"),
            topology: Default::default(),
            voltage: 5.0,
            model: Default::default(),
        }),
        CircuitElement::SwitchSpdt(SwitchSpdt {
            id: "SW".into(),
            nodes: n("SW"),
            position: SpdtPosition::default(),
        }),
        CircuitElement::Crystal(Crystal {
            id: "X".into(),
            nodes: n("X"),
            params: CrystalParams::from_datasheet(32768.0, 35e3, 1.5e-12),
        }),
        CircuitElement::FerriteBead(FerriteBead {
            id: "FB".into(),
            nodes: n("FB"),
            params: FerriteBeadParams::from_datasheet(600.0, 0.1),
        }),
        CircuitElement::DigitalPin(DigitalPin {
            id: "PIN".into(),
            nodes: n("PIN"),
            mode: crate::element::PinMode::PushPull,
            level: true,
            pull: crate::element::Pull::Up,
            port: Some("PORTB".into()),
            model: crate::element::PinModel::default(),
        }),
        CircuitElement::DcMotor(DcMotor {
            id: "M".into(),
            nodes: n("M"),
            params: crate::element::DcMotorParams::new(2.0, 0.02),
        }),
        CircuitElement::LogicGate(LogicGate::new(
            "G",
            crate::element::GateKind::Nand,
            ["G.0".into(), "G.1".into()],
            ["G.2".into(), "G.3".into(), "G.4".into()],
        )),
        CircuitElement::Behavioural(Behavioural {
            id: "B".into(),
            nodes: n("B"),
            output: BehaviouralOutput::Voltage,
            expr: crate::expression::Expression::parse("1").unwrap(),
        }),
    ]
}

/// What one element kind should have. A `No` carries why it hasn't, so a
/// gap reads as a decision, not an oversight.
struct Expect {
    /// Writes as a SPICE3 primitive, or why it can't.
    #[cfg_attr(not(feature = "spice"), allow(dead_code))]
    spice: Result<(), &'static str>,
    noise: Noise,
    /// Stamps a Newton companion (`Device::is_nonlinear`).
    nonlinear: bool,
    /// Lists ratings it is always checked against (`Device::needed_ratings`).
    ratings: bool,
}

enum Noise {
    /// Has generators at any operating point.
    Yes,
    /// Has generators only at a solved bias (`tests/noise.rs` covers it).
    AtBias,
    /// Makes none, and why.
    No(&'static str),
}

const NOISELESS: Noise = Noise::No("ideal: no physical noise source");

fn x(spice: Result<(), &'static str>, noise: Noise, nonlinear: bool, ratings: bool) -> Expect {
    Expect {
        spice,
        noise,
        nonlinear,
        ratings,
    }
}

/// One row per element kind. No wildcard: a new element is filled in here
/// before it compiles.
fn expected(element: &CircuitElement) -> Expect {
    use CircuitElement as E;
    use Noise::{AtBias, No, Yes};
    let ok = Ok(());
    match element {
        E::Resistor(_) => x(ok, Yes, false, true),
        E::VoltageSource(_) | E::CurrentSource(_) => x(ok, NOISELESS, false, false),
        E::Vcvs(_) | E::Vccs(_) | E::Ccvs(_) | E::Cccs(_) => x(ok, NOISELESS, false, false),
        E::Capacitor(_) | E::Inductor(_) => x(ok, NOISELESS, false, true),
        E::Transformer(_) => x(ok, NOISELESS, false, false),
        E::Switch(_) | E::Pushbutton(_) | E::SwitchSpdt(_) => x(
            ok,
            No("gap: no thermal noise from the switch resistance"),
            false,
            false,
        ),
        E::Fuse(_) => x(
            ok,
            No("gap: no thermal noise from its resistance"),
            false,
            false,
        ),
        E::Battery(_) => x(
            Err("state of charge has no SPICE3 primitive"),
            No("gap: no thermal noise from its series resistance"),
            false,
            false,
        ),
        E::Diode(_) | E::Led(_) | E::SchottkyDiode(_) => x(ok, Yes, true, true),
        E::ZenerDiode(_) => x(
            Err("gap: breakdown clamp isn't SPICE's BV/IBV (SIN-250)"),
            No("gap: no shot noise"),
            true,
            true,
        ),
        E::Photodiode(_) => x(
            Err("light-driven current has no SPICE3 primitive"),
            Yes,
            true,
            true,
        ),
        E::Varactor(_) => x(
            Err("a SPICE diode with junction capacitance also conducts"),
            No("gap: no shot noise from its leakage"),
            true,
            true,
        ),
        E::Bjt(_) => x(ok, AtBias, true, true),
        E::Mosfet(_) | E::Jfet(_) => x(ok, Yes, true, true),
        E::Igbt(_) => x(
            Err("SPICE3 has no IGBT"),
            No("gap: no channel or shot noise"),
            true,
            true,
        ),
        E::Relay(_) => x(
            Err("a voltage-operated contact has no SPICE3 primitive"),
            No("gap: no thermal noise from coil or contact"),
            true,
            false,
        ),
        E::Photoresistor(_) | E::Thermistor(_) => x(ok, Yes, false, true),
        E::Potentiometer(_) => x(ok, Yes, false, true),
        E::OpAmp(_) => x(
            Err("saturating macromodel"),
            No("gap: no input noise model"),
            false,
            false,
        ),
        E::Comparator(_) => x(
            Err("saturating macromodel"),
            No("gap: no input noise model"),
            true,
            false,
        ),
        E::VoltageRegulator(_) => x(
            Err("regulator macromodel"),
            No("gap: no output noise model"),
            true,
            true,
        ),
        E::SwitchingRegulator(_) => x(
            Err("averaged model"),
            No("gap: no ripple or output noise model"),
            true,
            true,
        ),
        E::Crystal(_) | E::FerriteBead(_) | E::DcMotor(_) => x(ok, Yes, false, true),
        E::DigitalPin(_) => x(ok, Yes, false, true),
        E::LogicGate(_) => x(ok, Yes, false, false),
        E::Behavioural(_) => x(ok, NOISELESS, true, false),
    }
}

#[cfg(feature = "spice")]
/// `element` alone, with the source a CCVS or CCCS reads its current from.
fn circuit_of(element: &CircuitElement) -> Circuit {
    let mut components = vec![element.clone()];
    if matches!(element, CircuitElement::Ccvs(_) | CircuitElement::Cccs(_)) {
        components.push(CircuitElement::VoltageSource(VoltageSource {
            id: "V".into(),
            nodes: ["V.0".into(), "V.1".into()],
            voltage: 0.0,
            waveform: None,
        }));
    }
    Circuit::new("0", components)
}

#[test]
fn every_kind_has_a_sample() {
    let mut kinds: Vec<_> = every_element().iter().map(CircuitElement::kind).collect();
    kinds.sort_unstable();
    let mut all = CircuitElement::KINDS.to_vec();
    all.sort_unstable();
    assert_eq!(kinds, all, "every_element() has one of each kind");
}

#[test]
fn every_element_matches_its_row() {
    let mut failures = Vec::new();
    for element in every_element() {
        let kind = element.kind();
        let want = expected(&element);
        let device = element.device();
        #[cfg(feature = "spice")]
        match (
            crate::spice::export::to_netlist(&circuit_of(&element), "conformance"),
            want.spice,
        ) {
            (Ok(deck), Ok(())) => {
                if let Err(e) = crate::spice::parse_str(&deck) {
                    failures.push(format!("{kind}: its SPICE doesn't parse back: {e}\n{deck}"));
                }
            }
            (Err(e), Ok(())) => failures.push(format!("{kind}: SPICE export fails: {e}")),
            (Ok(_), Err(why)) => failures.push(format!(
                "{kind}: exports to SPICE now; drop \"{why}\" from its row"
            )),
            (Err(_), Err(_)) => {}
        }

        let lowered = crate::composite::lower(&element)
            .unwrap()
            .unwrap_or_else(|| vec![element.clone()]);
        let lowered = Circuit::new("0", lowered);
        let node_map = crate::node_map::NodeMap::from_circuit(&lowered);
        let dc = crate::results::SimulationResult::default();
        let sources = crate::noise::generator_count(&lowered, &node_map, &dc);
        match want.noise {
            Noise::Yes if sources == 0 => failures.push(format!("{kind}: no noise generators")),
            Noise::No(why) if sources > 0 => failures.push(format!(
                "{kind}: makes noise now; drop \"{why}\" from its row"
            )),
            _ => {}
        }

        if device.is_nonlinear() != want.nonlinear {
            failures.push(format!(
                "{kind}: is_nonlinear() is {}",
                device.is_nonlinear()
            ));
        }
        if device.needed_ratings().is_empty() == want.ratings {
            failures.push(format!(
                "{kind}: needed_ratings() is {:?}",
                device.needed_ratings()
            ));
        }
    }
    assert!(failures.is_empty(), "{}", failures.join("\n"));
}

#[cfg(feature = "serde")]
#[test]
fn every_element_round_trips_through_json() {
    for element in every_element() {
        let json = serde_json::to_string(&element).unwrap();
        let back: CircuitElement = serde_json::from_str(&json)
            .unwrap_or_else(|e| panic!("{}: {e}\n{json}", element.kind()));
        assert_eq!(back, element, "{json}");
    }
}
