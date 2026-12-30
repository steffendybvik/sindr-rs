//! Absolute-maximum ratings checks: did any part go past its datasheet
//! limits?
//!
//! [`check_ratings`] compares a [`SimulationResult`] against the
//! [`Ratings`] on each component's [`Part`](crate::Part) (looked up by
//! component id in [`Circuit::parts`]). It looks at the DC operating point,
//! or at every step of a transient, since peaks (inrush, inductive
//! kickback, start-up) are what kill parts. For each part and rating it
//! reports the worst value, when it happened, the limit and the margin left,
//! and in a transient when the value first went over the limit and for how
//! long in all ([`RatingCheck::first_exceeded`], [`RatingCheck::exceeded_for`]).
//!
//! Each component kind has ratings it needs, which are checked whether set
//! or not. A needed rating that isn't set comes back
//! [`RatingStatus::Unverified`], never as a pass:
//!
//! | Component | Needs |
//! |---|---|
//! | resistor, potentiometer, thermistor, photoresistor | `power` |
//! | capacitor | `voltage` |
//! | inductor | `current` |
//! | diode, Schottky, LED, photodiode | `reverse_voltage`, `forward_current`, `power` |
//! | Zener | `power` |
//! | varactor | `reverse_voltage` |
//! | BJT | `vce`, `vcb`, `veb`, `ic`, `power` |
//! | MOSFET, JFET | `vds`, `vgs`, `id`, `power` |
//! | IGBT | `vce`, `vgs` (gate–emitter), `ic`, `power` |
//! | voltage regulator | `voltage` (input, from its ground pin), `current` (output), `power` |
//! | digital pin | `current` (into or out of the pin) |
//! | digital pin's port | `current`: the larger of what its pins source and what they sink |
//!
//! A digital pin's [`port`](crate::element::DigitalPin::port) is checked
//! as a part of its own: the `current` on the [`Part`](crate::Part) named
//! for the port limits the sum over its pins, as a datasheet limits the
//! current a port sources and sinks.
//!
//! A part placed from a block (a part or module file, see
//! [`library`](crate::library)) is checked whatever variant it picked:
//! its ratings against its primary element (the one carrying the
//! instance's id), its [`limits`](crate::Part::limits) against its pins (a
//! voltage between two pins, the current into one, read through a 0 V
//! sense source named `X1.~PIN`, or the whole part's dissipation), with
//! [`RatingCheck::on`] naming the pins. A pin limit stands in for the
//! primary's own unset rating of the same kind. A part with no primary has
//! its `power` checked on its whole dissipation and its `tj_max` on its
//! junction; its other ratings name no element, so they are unverified. A
//! placed part whose data gives nothing to check is reported once,
//! unverified. Dissipation leaves out ideal capacitors, inductors and
//! transformers, which store energy and give it back. A part's dissipation,
//! for its power limit and its self-heating, is the power entering its
//! pins: what a source inside the part passes on to a load inside it isn't
//! counted, as a vendor macromodel's controlled sources need. A part that
//! holds a real energy source, such as a battery, reads low.
//!
//! Check the design itself, not [`Circuit::flatten`]'s copy of it: the flat
//! circuit doesn't say which nets a part's pins are on, so a voltage limit
//! there is unverified.
//!
//! A part with [`Thermal`](crate::Thermal) data also needs `tj_max`, checked
//! against the junction temperature self-heating reports. Without thermal
//! data there is no junction temperature, so a `tj_max` is unverified.
//!
//! Any other rating a part sets is checked as well. `power`, `voltage` and
//! `current` work on every component, measured on the port its
//! [`ComponentResult`] reports (Vce and Ic for a BJT). A rating the
//! component has no way to measure, such as `vds` on a resistor, is
//! unverified. Transistor power is `|V·I|` on that port, so a BJT's base
//! dissipation is left out.
//!
//! ```
//! use sindr::{check_ratings, solve_circuit, Circuit, CircuitElement, Part, Ratings};
//! use sindr::element::{Resistor, VoltageSource};
//!
//! let mut circuit = Circuit::new(
//!     "0",
//!     vec![
//!         CircuitElement::VoltageSource(VoltageSource { id: "V1".into(), nodes: ["in".into(), "0".into()], voltage: 12.0, waveform: None }),
//!         CircuitElement::Resistor(Resistor { id: "R1".into(), nodes: ["in".into(), "0".into()], resistance: 100.0 }),
//!     ],
//! );
//! // A 1/8 W resistor across 12 V dissipates 1.44 W.
//! circuit.parts.insert(
//!     "R1".into(),
//!     Part { ratings: Ratings { power: Some(0.125), ..Ratings::default() }, ..Part::default() },
//! );
//!
//! let result = solve_circuit(&circuit).unwrap();
//! let report = check_ratings(&circuit, &result).unwrap();
//! let r1 = &report.exceeded()[0];
//! assert_eq!(r1.part, "R1");
//! assert!((r1.worst.unwrap() - 1.44).abs() < 1e-9);
//! assert!(!report.is_safe());
//! ```
//!

use std::collections::{HashMap, HashSet};

use crate::circuit::{Circuit, CircuitElement};
use crate::design::{LimitKind, Placed, Ratings};
use crate::element::DigitalPin;
use crate::error::SimError;
use crate::handle::NodeId;
use crate::results::{ComponentResult, SimulationResult};

/// One absolute-maximum rating. Each is a magnitude; see [`Ratings`] for
/// what it measures.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schemars", derive(schemars::JsonSchema))]
#[cfg_attr(feature = "serde", serde(rename_all = "snake_case"))]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum RatingKind {
    /// Power dissipation (W).
    Power,
    /// Voltage across the part (V).
    Voltage,
    /// Current through the part (A).
    Current,
    /// Reverse voltage (V): a diode's, or a polarised capacitor's.
    ReverseVoltage,
    /// Diode forward current (A).
    ForwardCurrent,
    /// Collector–emitter voltage (V).
    Vce,
    /// Collector–base voltage (V).
    Vcb,
    /// Emitter–base voltage (V).
    Veb,
    /// Collector current (A).
    Ic,
    /// Drain–source voltage (V).
    Vds,
    /// Gate–source (or IGBT gate–emitter) voltage (V).
    Vgs,
    /// Drain current (A).
    Id,
    /// Junction temperature (K), from self-heating.
    Tj,
}

impl RatingKind {
    const ALL: [RatingKind; 13] = [
        RatingKind::Power,
        RatingKind::Voltage,
        RatingKind::Current,
        RatingKind::ReverseVoltage,
        RatingKind::ForwardCurrent,
        RatingKind::Vce,
        RatingKind::Vcb,
        RatingKind::Veb,
        RatingKind::Ic,
        RatingKind::Vds,
        RatingKind::Vgs,
        RatingKind::Id,
        RatingKind::Tj,
    ];

    /// The limit `ratings` sets for this kind, if any.
    pub fn limit(self, ratings: &Ratings) -> Option<f64> {
        match self {
            RatingKind::Power => ratings.power,
            RatingKind::Voltage => ratings.voltage,
            RatingKind::Current => ratings.current,
            RatingKind::ReverseVoltage => ratings.reverse_voltage,
            RatingKind::ForwardCurrent => ratings.forward_current,
            RatingKind::Vce => ratings.vce,
            RatingKind::Vcb => ratings.vcb,
            RatingKind::Veb => ratings.veb,
            RatingKind::Ic => ratings.ic,
            RatingKind::Vds => ratings.vds,
            RatingKind::Vgs => ratings.vgs,
            RatingKind::Id => ratings.id,
            RatingKind::Tj => ratings.tj_max,
        }
    }

    /// SI unit symbol: `"W"`, `"V"`, `"A"` or `"K"`.
    pub fn unit(self) -> &'static str {
        match self {
            RatingKind::Power => "W",
            RatingKind::Voltage
            | RatingKind::ReverseVoltage
            | RatingKind::Vce
            | RatingKind::Vcb
            | RatingKind::Veb
            | RatingKind::Vds
            | RatingKind::Vgs => "V",
            RatingKind::Current | RatingKind::ForwardCurrent | RatingKind::Ic | RatingKind::Id => {
                "A"
            }
            RatingKind::Tj => "K",
        }
    }
}

/// How a part did against one rating.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schemars", derive(schemars::JsonSchema))]
#[cfg_attr(feature = "serde", serde(rename_all = "snake_case"))]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum RatingStatus {
    /// The worst value stayed at or under the limit.
    Within,
    /// The worst value went over the limit.
    Exceeded,
    /// Can't tell: the rating isn't set, or sindr can't measure it on this
    /// component.
    Unverified,
}

/// One part checked against one rating.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schemars", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct RatingCheck {
    /// Component id, flattened (`X1.Q1`).
    pub part: String,
    /// Which rating.
    pub rating: RatingKind,
    /// The limit, in the rating's unit. `None` when the part doesn't set it.
    pub limit: Option<f64>,
    /// The worst (largest) value the part saw, in the rating's unit. `None`
    /// when sindr can't measure it on this component.
    pub worst: Option<f64>,
    /// When the worst value happened (s). `None` for a DC operating point.
    pub time: Option<f64>,
    /// When the value first went over the limit (s), interpolated between
    /// timesteps. `None` for a DC operating point, or when it never did.
    #[cfg_attr(feature = "serde", serde(default))]
    pub first_exceeded: Option<f64>,
    /// How long the value was over the limit in all (s), interpolated
    /// between timesteps: a part over its rating only while a capacitor
    /// charges reports that window. `None` for a DC operating point, or
    /// when the part has no limit or can't be measured.
    #[cfg_attr(feature = "serde", serde(default))]
    pub exceeded_for: Option<f64>,
    /// Margin left, as a percentage of the limit: `100·(limit − worst)/limit`.
    /// Negative when exceeded; `None` when unverified.
    pub margin_percent: Option<f64>,
    /// Within, exceeded or unverified.
    pub status: RatingStatus,
    /// For a part's [`Limit`](crate::design::Limit): the pins it was
    /// measured on (`"VCC-GND"`, `"OUT1"`), and `min` for a lowest-value
    /// limit, whose `limit` and `worst` are then the lowest allowed and seen.
    /// `None` for an element's own rating.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Option::is_none")
    )]
    pub on: Option<String>,
}

/// Every rating checked on every part, in circuit order.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schemars", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, Default, PartialEq)]
#[non_exhaustive]
pub struct RatingsReport {
    /// One entry per part and rating.
    pub checks: Vec<RatingCheck>,
}

impl RatingsReport {
    /// Checks whose worst value went over the limit.
    pub fn exceeded(&self) -> Vec<&RatingCheck> {
        self.with_status(RatingStatus::Exceeded)
    }

    /// Checks that couldn't be verified.
    pub fn unverified(&self) -> Vec<&RatingCheck> {
        self.with_status(RatingStatus::Unverified)
    }

    /// `true` only when every check is within its limit: nothing exceeded
    /// and nothing unverified.
    pub fn is_safe(&self) -> bool {
        self.checks.iter().all(|c| c.status == RatingStatus::Within)
    }

    /// The checks for one part.
    pub fn for_part<'a>(&'a self, part: &'a str) -> impl Iterator<Item = &'a RatingCheck> + 'a {
        self.checks.iter().filter(move |c| c.part == part)
    }

    fn with_status(&self, status: RatingStatus) -> Vec<&RatingCheck> {
        self.checks.iter().filter(|c| c.status == status).collect()
    }
}

/// The value of `kind` on `element` at one instant, or `None` when it
/// can't be measured on this component.
fn measure(
    element: &CircuitElement,
    kind: RatingKind,
    port: Option<&ComponentResult>,
    sample: &Sample<'_>,
) -> Option<f64> {
    let value = match kind {
        RatingKind::Tj => crate::thermal::junction_of(sample.junction_temperatures, element.id())?,
        RatingKind::Power => port?.power.max(0.0),
        _ => element.device().rating(
            kind,
            &RatingProbe {
                nodes: element.nodes(),
                voltages: sample.voltages,
                port,
            },
        )?,
    };
    value.is_finite().then_some(value)
}

/// One element at one instant, for [`Device::rating`]: its port result
/// and the node voltages its terminals sit at.
///
/// [`Device::rating`]: crate::element::Device::rating
pub(crate) struct RatingProbe<'a> {
    nodes: &'a [NodeId],
    voltages: &'a HashMap<String, f64>,
    port: Option<&'a ComponentResult>,
}

impl RatingProbe<'_> {
    /// The element's port result: the voltage across it, the current
    /// through it and its power. `None` when the solve gave none.
    pub(crate) fn port(&self) -> Option<&ComponentResult> {
        self.port
    }

    /// `|V(nodes[a]) − V(nodes[b])|`.
    pub(crate) fn between(&self, a: usize, b: usize) -> Option<f64> {
        let v = |i: usize| self.voltages.get(self.nodes.get(i)?.as_str()).copied();
        Some((v(a)? - v(b)?).abs())
    }

    /// What every element's port gives: its voltage rating against the
    /// magnitude of the voltage across it, its current rating against the
    /// current through it. `None` for any other kind.
    pub(crate) fn port_rating(&self, kind: RatingKind) -> Option<f64> {
        match kind {
            RatingKind::Voltage => Some(self.port?.voltage_across.abs()),
            RatingKind::Current => Some(self.port?.current_through.abs()),
            _ => None,
        }
    }

    /// A junction's ratings: reverse voltage and forward current from its
    /// port, `nodes[0]` the anode. Others as [`port_rating`](Self::port_rating).
    pub(crate) fn junction_rating(&self, kind: RatingKind) -> Option<f64> {
        match kind {
            RatingKind::ReverseVoltage => Some((-self.port?.voltage_across).max(0.0)),
            RatingKind::ForwardCurrent => Some(self.port?.current_through.max(0.0)),
            _ => self.port_rating(kind),
        }
    }
}

/// One instant: when (`None` for DC), node voltages, per-component results.
struct Sample<'a> {
    time: Option<f64>,
    voltages: &'a HashMap<String, f64>,
    ports: HashMap<&'a str, &'a ComponentResult>,
    junction_temperatures: &'a HashMap<String, f64>,
}

impl<'a> Sample<'a> {
    fn new(
        time: Option<f64>,
        voltages: &'a HashMap<String, f64>,
        results: &'a [ComponentResult],
        junction_temperatures: &'a HashMap<String, f64>,
    ) -> Self {
        Self {
            time,
            voltages,
            ports: results.iter().map(|r| (r.id.as_str(), r)).collect(),
            junction_temperatures,
        }
    }
}

/// Check every component of `circuit` against the [`Ratings`] on its
/// [`Part`](crate::Part), using `result` from any solve of that circuit.
///
/// With a transient in `result`, every timestep is checked (the first is
/// the starting operating point); otherwise the DC operating point is. See
/// the [module docs](self) for which ratings each component needs.
///
/// # Errors
///
/// [`SimError::Design`] when the circuit's hierarchy can't be flattened.
pub fn check_ratings(
    circuit: &Circuit,
    result: &SimulationResult,
) -> Result<RatingsReport, SimError> {
    let (flat, placed) = circuit.flattened_placed()?;
    Ok(check_flat(&flat, &placed, result))
}

/// [`check_ratings`] on a flat circuit, with the parts `placed` in the
/// design it came from.
pub(crate) fn check_flat(
    flat: &Circuit,
    placed: &[Placed],
    result: &SimulationResult,
) -> RatingsReport {
    let samples: Vec<Sample<'_>> = match &result.transient {
        Some(tran) => tran
            .timesteps
            .iter()
            .map(|s| {
                Sample::new(
                    Some(s.time),
                    &s.node_voltages,
                    &s.component_results,
                    &s.junction_temperatures,
                )
            })
            .collect(),
        None => vec![Sample::new(
            None,
            &result.node_voltages,
            &result.component_results,
            &result.junction_temperatures,
        )],
    };

    let none = Ratings::default();
    let mut checks = Vec::new();
    // Rated parts that are an element's own, with nothing else to check.
    let mut own = 0;
    for element in &flat.components {
        let id = element.id();
        let part = flat.parts.get(id);
        own += usize::from(part.is_some_and(|p| p.is_rated() && p.limits.is_empty()));
        let ratings = part.map_or(&none, |p| &p.ratings);
        let heated = part.is_some_and(|p| p.thermal.is_some());
        let needs = element.device().needed_ratings();
        for kind in RatingKind::ALL {
            let limit = kind.limit(ratings);
            let needed = needs.contains(&kind) || (kind == RatingKind::Tj && heated);
            if limit.is_none() && !needed {
                continue;
            }
            // A part's pin limits stand in for its primary element's own
            // ratings of the same kind: no unverified check beside them.
            if limit.is_none() && covered(placed, id, kind) {
                continue;
            }
            let values = samples.iter().filter_map(|sample| {
                let port = sample.ports.get(id).copied();
                measure(element, kind, port, sample).map(|v| (sample.time, v))
            });
            checks.push(judge(id, kind, limit, &Track::of(values, limit)));
        }
    }
    checks.extend(port_checks(flat, &samples));
    let others = flat.parts.values().filter(|p| p.is_rated()).count() > own;
    let unplaced = if others {
        unplaced(flat, placed)
    } else {
        Vec::new()
    };
    let placed: Vec<&Placed> = placed.iter().chain(&unplaced).collect();
    if !placed.is_empty() {
        placed_checks(flat, &placed, &samples, &mut checks);
    }
    RatingsReport { checks }
}

/// Parts with limits or ratings in an already flat circuit that aren't an
/// element's own. Which nets their pins were on is lost, so a voltage limit
/// on them can't be verified, and mustn't go missing.
fn unplaced(flat: &Circuit, placed: &[Placed]) -> Vec<Placed> {
    let known: HashSet<&str> = placed.iter().map(|p| p.path.as_str()).collect();
    let ids: HashSet<&str> = flat.components.iter().map(CircuitElement::id).collect();
    // A digital pin's port has its own check, in `port_checks`.
    let is_port = |path: &str| {
        flat.components
            .iter()
            .any(|e| matches!(e, CircuitElement::DigitalPin(p) if p.port.as_deref() == Some(path)))
    };
    flat.parts
        .iter()
        .filter(|(path, part)| part.is_rated() && !known.contains(path.as_str()))
        .filter(|(path, part)| {
            let has_element = ids.contains(path.as_str());
            !(part.limits.is_empty() && (has_element || is_port(path)))
                && ids.iter().any(|id| is_in(id, path))
        })
        .map(|(path, part)| {
            let sense = part
                .limits
                .iter()
                .filter(|l| l.kind == LimitKind::Current)
                .filter_map(|l| {
                    let pin = l.pins.first()?;
                    let id = format!("{path}.~{pin}");
                    ids.contains(id.as_str()).then(|| (pin.clone(), Some(id)))
                })
                .collect();
            Placed {
                path: path.clone(),
                part: part.clone(),
                nets: HashMap::new(),
                sense,
            }
        })
        .collect()
}

/// Whether the element `id` is the part at `path`, or inside it.
fn is_in(id: &str, path: &str) -> bool {
    id.strip_prefix(path)
        .is_some_and(|rest| rest.is_empty() || rest.starts_with('.'))
}

/// Each digital-pin port's current: the larger of the sums its pins source
/// and sink, against the `current` on the part named for the port.
fn port_checks(flat: &Circuit, samples: &[Sample<'_>]) -> Vec<RatingCheck> {
    let mut ports: std::collections::BTreeMap<&str, Vec<&str>> = Default::default();
    for element in &flat.components {
        if let CircuitElement::DigitalPin(DigitalPin {
            id,
            port: Some(port),
            ..
        }) = element
        {
            ports.entry(port).or_default().push(id);
        }
    }
    ports
        .into_iter()
        .map(|(port, pins)| {
            let limit = flat.parts.get(port).and_then(|p| p.ratings.current);
            let values = samples.iter().filter_map(|sample| {
                let (mut sourced, mut sunk) = (0.0, 0.0);
                for pin in &pins {
                    if let Some(r) = sample.ports.get(pin) {
                        // Into the pin is positive.
                        sunk += r.current_through.max(0.0);
                        sourced += (-r.current_through).max(0.0);
                    }
                }
                let value = f64::max(sourced, sunk);
                value.is_finite().then_some((sample.time, value))
            });
            judge(port, RatingKind::Current, limit, &Track::of(values, limit))
        })
        .collect()
}

/// Whether a part placed at `id` has a pin limit of `kind`'s sort.
fn covered(placed: &[Placed], id: &str, kind: RatingKind) -> bool {
    placed.iter().filter(|p| p.path == id).any(|p| {
        p.part.limits.iter().any(|l| {
            matches!(
                (l.kind, kind),
                (LimitKind::Voltage, RatingKind::Voltage)
                    | (LimitKind::Current, RatingKind::Current)
                    | (LimitKind::Power, RatingKind::Power)
            )
        })
    })
}

/// Adds each placed part's own checks to its elements': its pin limits, its
/// ratings when no element carries its id, and an unverified check for a
/// part whose data gives nothing to check, so a part is never silently
/// left out.
fn placed_checks(
    flat: &Circuit,
    placed: &[&Placed],
    samples: &[Sample<'_>],
    checks: &mut Vec<RatingCheck>,
) {
    let checked: HashSet<String> = checks.iter().map(|c| c.part.clone()).collect();
    for p in placed {
        let before = checks.len();
        // A part whose primary carries its id is checked as that element.
        let has_element = flat.components.iter().any(|e| e.id() == p.path);
        let members: Vec<&str> = flat
            .components
            .iter()
            .filter(|e| is_in(e.id(), &p.path) && !crate::thermal::stores_energy(e))
            .map(CircuitElement::id)
            .filter(|id| !p.sense.values().flatten().any(|s| s == id))
            .collect();
        // Signed, so what an internal source passes on isn't counted.
        let dissipation = |sample: &Sample<'_>| -> f64 {
            members
                .iter()
                .filter_map(|id| sample.ports.get(id).map(|r| r.power))
                .sum()
        };
        let volts = |sample: &Sample<'_>, net: &str| -> Option<f64> {
            match sample.voltages.get(net) {
                Some(&v) => Some(v),
                None if net == flat.ground_node => Some(0.0),
                None => None,
            }
        };
        for limit in &p.part.limits {
            let (rating, on) = match limit.kind {
                LimitKind::Voltage => (RatingKind::Voltage, limit.pins.join("-")),
                LimitKind::Current => (RatingKind::Current, limit.pins.join("-")),
                LimitKind::Power => (RatingKind::Power, "part".to_string()),
            };
            let value = |sample: &Sample<'_>| -> Option<f64> {
                match limit.kind {
                    LimitKind::Voltage => {
                        let at = |i: usize| volts(sample, p.nets.get(limit.pins.get(i)?)?);
                        Some(at(0)? - at(1)?)
                    }
                    LimitKind::Current => {
                        // Into the pin is positive. An open pin has no source.
                        let i = match p.sense.get(limit.pins.first()?)? {
                            Some(sense) => sample.ports.get(sense.as_str())?.current_through,
                            None => 0.0,
                        };
                        Some(if limit.min.is_some() { i } else { i.abs() })
                    }
                    LimitKind::Power => Some(dissipation(sample)),
                }
            };
            let label = |suffix: &str| {
                let text = format!("{on}{suffix}");
                (!text.is_empty()).then_some(text)
            };
            if limit.max.is_some() || limit.min.is_none() {
                let values = samples
                    .iter()
                    .filter_map(|s| value(s).filter(|v| v.is_finite()).map(|v| (s.time, v)));
                let mut check = judge(&p.path, rating, limit.max, &Track::of(values, limit.max));
                check.on = label("");
                checks.push(check);
            }
            if let Some(min) = limit.min {
                // The lowest value, checked as the highest of its negative.
                let values = samples
                    .iter()
                    .filter_map(|s| value(s).filter(|v| v.is_finite()).map(|v| (s.time, -v)));
                let mut check = judge(&p.path, rating, Some(-min), &Track::of(values, Some(-min)));
                check.limit = Some(min);
                check.worst = check.worst.map(|w| -w);
                check.margin_percent = None;
                check.on = label(" min");
                checks.push(check);
            }
        }
        let heated = p.part.thermal.is_some();
        for kind in RatingKind::ALL.into_iter().filter(|_| !has_element) {
            let limit = kind.limit(&p.part.ratings);
            if limit.is_none() && !(heated && kind == RatingKind::Tj) {
                continue;
            }
            // Its power and junction are the whole part's. Any other rating
            // needs the one element it is about.
            let values = samples.iter().filter_map(|s| {
                let value = match kind {
                    RatingKind::Tj => crate::thermal::junction_of(s.junction_temperatures, &p.path),
                    RatingKind::Power => Some(dissipation(s)),
                    _ => None,
                };
                value.filter(|v| v.is_finite()).map(|v| (s.time, v))
            });
            checks.push(judge(&p.path, kind, limit, &Track::of(values, limit)));
        }
        if checks.len() == before && !checked.contains(&p.path) {
            checks.push(judge(&p.path, RatingKind::Power, None, &Track::default()));
        }
    }
}

/// A rating's value over the samples: its worst, and when and for how long
/// it was over the limit.
#[derive(Default)]
struct Track {
    worst: Option<(f64, Option<f64>)>,
    first_exceeded: Option<f64>,
    exceeded_for: Option<f64>,
}

impl Track {
    /// `values` are `(time, value)` in time order; `time` is `None` for DC.
    fn of(values: impl Iterator<Item = (Option<f64>, f64)>, limit: Option<f64>) -> Track {
        let mut track = Track::default();
        let mut last: Option<(f64, f64)> = None;
        for (time, value) in values {
            if track.worst.is_none_or(|(w, _)| value > w) {
                track.worst = Some((value, time));
            }
            let (Some(t), Some(limit)) = (time, limit) else {
                continue;
            };
            let over = track.exceeded_for.get_or_insert(0.0);
            match last {
                // The value moves linearly between steps: the part of the
                // step above the limit, and where it crosses into it.
                Some((t0, v0)) => {
                    let (a, b) = (v0 - limit, value - limit);
                    let entered = if a > 0.0 && b > 0.0 {
                        *over += t - t0;
                        None
                    } else if a > 0.0 || b > 0.0 {
                        let cross = t0 + (t - t0) * a / (a - b);
                        *over += if b > 0.0 { t - cross } else { cross - t0 };
                        (b > 0.0).then_some(cross)
                    } else {
                        None
                    };
                    if track.first_exceeded.is_none() {
                        track.first_exceeded = entered.or((a > 0.0).then_some(t0));
                    }
                }
                None if value > limit => track.first_exceeded = Some(t),
                None => {}
            }
            last = Some((t, value));
        }
        track
    }
}

fn judge(part: &str, rating: RatingKind, limit: Option<f64>, track: &Track) -> RatingCheck {
    let worst = track.worst;
    let (status, margin_percent) = match (limit, worst) {
        (Some(limit), Some((value, _))) if limit > 0.0 => {
            let status = if value > limit {
                RatingStatus::Exceeded
            } else {
                RatingStatus::Within
            };
            (status, Some(100.0 * (limit - value) / limit))
        }
        // A zero rating can't be divided by; anything above it is over.
        (Some(limit), Some((value, _))) if value > limit => (RatingStatus::Exceeded, None),
        (Some(_), Some(_)) => (RatingStatus::Within, None),
        _ => (RatingStatus::Unverified, None),
    };
    RatingCheck {
        part: part.to_string(),
        rating,
        limit,
        worst: worst.map(|(w, _)| w),
        time: worst.and_then(|(_, t)| t),
        first_exceeded: track.first_exceeded,
        exceeded_for: track.exceeded_for,
        margin_percent,
        status,
        on: None,
    }
}
