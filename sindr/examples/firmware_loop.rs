//! Firmware co-simulating with a circuit through a `TransientSession`.
//!
//! A plain-Rust control loop regulates a 12 V → 3.3 V buck converter: once
//! per 20 kHz PWM period it reads the output (its ADC), runs a PI step, and
//! drives the high-side switch for the new duty with `set_param`. Then the
//! switch sticks on, and `run_until` stops the run where the output crosses
//! the over-voltage trip, as a comparator interrupt would, so the handler
//! can shut the input off.
//!
//! At 1 A through 47 µH the inductor current reaches zero each period
//! (discontinuous mode), so the loop settles near a duty of 0.27, below
//! the continuous-mode (Vout + Vf) / (Vin + Vf) of about 0.32. The ADC
//! samples at the start of each period, so it doesn't see the ~180 mV
//! ripple within it.

use sindr::element::{Capacitor, Diode, Inductor, Resistor, Switch, VoltageSource};
use sindr::{Circuit, CircuitElement, Edge, Event, Param, TransientConfig, TransientSession};

const VIN: f64 = 12.0;
const TARGET: f64 = 3.3;
const PWM_PERIOD: f64 = 50e-6;
const OVER_VOLTAGE: f64 = 3.8;

fn buck() -> Circuit {
    Circuit::new(
        "0",
        vec![
            CircuitElement::VoltageSource(VoltageSource {
                id: "VIN".into(),
                nodes: ["vin".into(), "0".into()],
                voltage: VIN,
                waveform: None,
            }),
            // The high-side switch the firmware's PWM drives.
            CircuitElement::Switch(Switch {
                id: "S1".into(),
                nodes: ["vin".into(), "sw".into()],
                closed: false,
            }),
            // Freewheel diode: carries the inductor current while S1 is open.
            CircuitElement::Diode(Diode {
                id: "D1".into(),
                nodes: ["0".into(), "sw".into()],
                temperature: 300.15,
                model: None,
            }),
            CircuitElement::Inductor(Inductor {
                id: "L1".into(),
                nodes: ["sw".into(), "out".into()],
                inductance: 47e-6,
                saturation: None,
            }),
            CircuitElement::Capacitor(Capacitor {
                id: "C1".into(),
                nodes: ["out".into(), "0".into()],
                capacitance: 100e-6,
            }),
            // A 1 A load at 3.3 V.
            CircuitElement::Resistor(Resistor {
                id: "RLOAD".into(),
                nodes: ["out".into(), "0".into()],
                resistance: 3.3,
            }),
        ],
    )
}

/// The firmware's PI controller, run once per PWM period.
struct Pi {
    kp: f64,
    ki: f64,
    integral: f64,
}

impl Pi {
    fn duty(&mut self, measured: f64) -> f64 {
        let error = TARGET - measured;
        self.integral = (self.integral + self.ki * error).clamp(0.0, 0.9);
        (self.kp * error + self.integral).clamp(0.0, 0.9)
    }
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let config = TransientConfig::new(12e-3, 1e-6);
    let mut sim = TransientSession::new(&buck(), &config)?;
    // The loop reads node voltages directly, so nothing needs the steps kept.
    sim.keep_steps(false);

    let mut pi = Pi {
        kp: 0.01,
        ki: 0.004,
        integral: 0.0,
    };
    let ticks = 200; // 10 ms of regulation
    let mut settled = Vec::new();

    println!("=== Firmware PI loop regulating a 12 V buck to {TARGET} V ===");
    println!("time(ms)\tADC(V)\tduty");
    for tick in 0..ticks {
        let t = tick as f64 * PWM_PERIOD;
        let adc = sim.voltage("out").ok_or("no node `out`")?;
        let duty = pi.duty(adc);
        if tick % 20 == 0 {
            println!("{:.2}\t\t{adc:.3}\t{duty:.3}", t * 1e3);
        }
        if tick >= ticks - 40 {
            settled.push(adc);
        }

        // One PWM period: on for duty·T, off for the rest.
        if duty > 0.0 {
            sim.set_param("S1", Param::Closed(true))?;
            sim.advance_to(t + duty * PWM_PERIOD)?;
        }
        sim.set_param("S1", Param::Closed(false))?;
        sim.advance_to(t + PWM_PERIOD)?;
    }

    let mean = settled.iter().sum::<f64>() / settled.len() as f64;
    let (lo, hi) = settled
        .iter()
        .fold((f64::MAX, f64::MIN), |(lo, hi), &v| (lo.min(v), hi.max(v)));
    println!("regulated: ADC mean {mean:.3} V, {lo:.3}..{hi:.3} V over the last 2 ms");

    // A fault: the switch sticks on and the loop no longer runs. The
    // over-voltage comparator's interrupt is the event the session stops at.
    let fault = sim.time();
    sim.set_param("S1", Param::Closed(true))?;
    let trip = Event::crosses("out", OVER_VOLTAGE, Edge::Rising);
    let hit = sim
        .run_until(config.tstop, &[trip])?
        .ok_or("the over-voltage trip never fired")?;
    // The interrupt handler: cut the input.
    sim.set_source("VIN", 0.0)?;
    println!(
        "switch stuck on at {:.2} ms; over-voltage trip at {:.3} ms ({:.3} V), input cut",
        fault * 1e3,
        hit.time * 1e3,
        sim.voltage("out").unwrap_or(f64::NAN),
    );
    sim.advance_to(hit.time + 1e-3)?;
    let after = sim.voltage("out").ok_or("no node `out`")?;
    println!("1 ms later: {after:.3} V");

    // Doubles as a test: exit nonzero if the loop didn't regulate or the
    // trip didn't stop the run.
    assert!(
        (mean - TARGET).abs() < 0.05 && hi - lo < 0.1,
        "loop didn't regulate: mean {mean} V, {lo}..{hi} V"
    );
    assert!(
        hit.time - fault < 200e-6,
        "trip fired {} µs after the fault",
        (hit.time - fault) * 1e6
    );
    assert!(
        after < 1.0,
        "output still {after} V after the input was cut"
    );
    Ok(())
}
