//! Self-heating: junction temperature from dissipated power, fed back into
//! the devices.
//!
//! A component whose [`Part`](crate::Part) has [`Thermal`] data runs at
//! `T = ambient + P·Rθ` at DC. The operating point is iterated until power
//! and temperature agree. In a transient each such part carries a thermal RC
//! state, `Cθ·dT/dt = P − (T − ambient)/Rθ`, advanced after every accepted
//! step (backward Euler), and the next step solves at the new temperature.
//!
//! Diodes, LEDs, Zeners, Schottkys, photodiodes, BJTs and thermistors take
//! the temperature back (IS(T) and kT/q, or the thermistor's resistance).
//! Other parts (resistors, MOSFETs, IGBTs, …) have no temperature in their
//! model, so their junction temperature is reported but changes nothing.

use crate::element::{Bjt, Diode, Led, Photodiode, SchottkyDiode, Thermistor, ZenerDiode};
use std::collections::HashMap;

use crate::circuit::{Circuit, CircuitElement};
use crate::design::Thermal;
use crate::error::SimError;
use crate::results::{ComponentResult, SimulationResult};

/// A junction that gets this hot while the solve is still looking for a
/// balance has run away: silicon models mean nothing past ~600 K, and a
/// real part is long gone.
pub(crate) const RUNAWAY_KELVIN: f64 = 1000.0;

/// DC balance: temperatures agree with their power to this (K).
const TOLERANCE_KELVIN: f64 = 1e-3;

/// DC balance iterations before giving up. Negative feedback is damped to
/// a secant step and settles in a handful; positive feedback converges
/// geometrically at its loop gain below 1. Still moving after this many
/// means a gain at or above 1 that never reaches the runaway limit, which
/// is reported as runaway too.
const MAX_ITERATIONS: usize = 1000;

/// One heated part: the elements it heats (one, or every element of a
/// placed part or module), under the part's id.
struct Entry {
    indices: Vec<usize>,
    /// The ones whose power is heat: all but what [`stores_energy`].
    members: Vec<String>,
    id: String,
    rth: f64,
    cth: Option<f64>,
    ambient: f64,
    feeds_back: bool,
}

/// The heated parts of a flat circuit.
pub(crate) struct Heated {
    entries: Vec<Entry>,
}

/// The junction temperature `element_id` runs at: its nearest heated
/// part's (`X1.U1.Q2` takes `X1`'s), as [`Heated::from_circuit`] groups it.
pub(crate) fn junction_of(temps: &HashMap<String, f64>, element_id: &str) -> Option<f64> {
    std::iter::successors(Some(element_id), |id| id.rfind('.').map(|dot| &id[..dot]))
        .find_map(|id| temps.get(id).copied())
}

pub(crate) fn temperature_mut(element: &mut CircuitElement) -> Option<&mut f64> {
    match element {
        CircuitElement::Diode(Diode { temperature, .. })
        | CircuitElement::Led(Led { temperature, .. })
        | CircuitElement::ZenerDiode(ZenerDiode { temperature, .. })
        | CircuitElement::SchottkyDiode(SchottkyDiode { temperature, .. })
        | CircuitElement::Photodiode(Photodiode { temperature, .. })
        | CircuitElement::Bjt(Bjt { temperature, .. })
        | CircuitElement::Thermistor(Thermistor { temperature, .. }) => Some(temperature),
        _ => None,
    }
}

/// Whether `element` is ideal storage: the power into it comes back out, so
/// none of it is heat.
pub(crate) fn stores_energy(element: &CircuitElement) -> bool {
    matches!(
        element,
        CircuitElement::Capacitor(_)
            | CircuitElement::Inductor(_)
            | CircuitElement::Varactor(_)
            | CircuitElement::Transformer(_)
    )
}

fn positive(id: &str, what: &str, value: f64) -> Result<f64, SimError> {
    if value.is_finite() && value > 0.0 {
        Ok(value)
    } else {
        Err(SimError::component(
            id,
            format!("thermal {what} must be positive and finite (got {value})"),
        ))
    }
}

impl Heated {
    /// The heated parts of flat `circuit`, or `None` when there are none.
    /// A part with thermal data heats the element with its id and every
    /// element under it (`X1`, `X1.BD`, `X1.U1.Q2`) as one junction, which
    /// takes their summed dissipation; an element under two such parts
    /// belongs to the nearer one.
    pub(crate) fn from_circuit(circuit: &Circuit) -> Result<Option<Self>, SimError> {
        let heated: Vec<(&str, &Thermal)> = circuit
            .parts
            .iter()
            .filter_map(|(id, p)| p.thermal.as_ref().map(|t| (id.as_str(), t)))
            .collect();
        if heated.is_empty() {
            return Ok(None);
        }
        let mut groups: std::collections::BTreeMap<&str, Vec<usize>> = Default::default();
        for (index, element) in circuit.components.iter().enumerate() {
            let id = element.id();
            let owner = heated
                .iter()
                .filter(|(key, _)| {
                    id.strip_prefix(key)
                        .is_some_and(|rest| rest.is_empty() || rest.starts_with('.'))
                })
                .max_by_key(|(key, _)| key.len());
            if let Some((key, _)) = owner {
                groups.entry(key).or_default().push(index);
            }
        }
        let mut entries = Vec::new();
        for (key, thermal) in heated {
            let Some(indices) = groups.remove(key) else {
                continue;
            };
            entries.push(Self::entry(indices, key, thermal, circuit)?);
        }
        entries.sort_by_key(|e| e.indices[0]);
        Ok((!entries.is_empty()).then_some(Self { entries }))
    }

    fn entry(
        indices: Vec<usize>,
        id: &str,
        thermal: &Thermal,
        circuit: &Circuit,
    ) -> Result<Entry, SimError> {
        let members: Vec<String> = indices
            .iter()
            .map(|&i| &circuit.components[i])
            .filter(|e| !stores_energy(e))
            .map(|e| e.id().to_string())
            .collect();
        let feeds_back = indices
            .iter()
            .any(|&i| temperature_mut(&mut circuit.components[i].clone()).is_some());
        let rth = thermal
            .resistance()
            .ok_or_else(|| SimError::component(id, "thermal needs rth_ja, or rth_jc and rth_ca"))?;
        Ok(Entry {
            indices,
            members,
            id: id.to_string(),
            rth: positive(id, "resistance", rth)?,
            cth: thermal
                .cth
                .map(|c| positive(id, "capacitance cth", c))
                .transpose()?,
            ambient: positive(id, "ambient", thermal.ambient)?,
            feeds_back,
        })
    }

    /// Every heated part at its ambient: the state at switch-on.
    pub(crate) fn ambient(&self) -> Vec<f64> {
        self.entries.iter().map(|e| e.ambient).collect()
    }

    /// Set each heated device's temperature in `circuit`, which must be the
    /// flat circuit this was built from (or a clone of it).
    pub(crate) fn apply(&self, circuit: &mut Circuit, temps: &[f64]) {
        for (entry, &t) in self.entries.iter().zip(temps) {
            for &index in &entry.indices {
                if let Some(temperature) =
                    circuit.components.get_mut(index).and_then(temperature_mut)
                {
                    *temperature = t;
                }
            }
        }
    }

    /// Power each heated part dissipates (W); a part delivering power
    /// doesn't cool below ambient.
    pub(crate) fn powers(&self, results: &[ComponentResult]) -> Vec<f64> {
        let by_id: HashMap<&str, f64> = results.iter().map(|r| (r.id.as_str(), r.power)).collect();
        self.entries
            .iter()
            .map(|e| {
                e.members
                    .iter()
                    .filter_map(|m| by_id.get(m.as_str()).copied())
                    .filter(|p| p.is_finite())
                    // Signed, so power an internal source passes on to the
                    // load isn't counted as heat: the total is what enters
                    // the part's pins, as the power limit reads it.
                    .sum::<f64>()
                    .max(0.0)
            })
            .collect()
    }

    /// Steady-state temperatures for `powers`: `ambient + P·Rθ`.
    pub(crate) fn steady(&self, powers: &[f64]) -> Vec<f64> {
        self.entries
            .iter()
            .zip(powers)
            .map(|(e, p)| e.ambient + p * e.rth)
            .collect()
    }

    /// Temperatures after `dt` seconds at `powers`, from `temps`. Backward
    /// Euler on the thermal RC, which is stable for any step; a part with
    /// no `cth` jumps straight to its steady temperature.
    pub(crate) fn advance(&self, temps: &[f64], powers: &[f64], dt: f64) -> Vec<f64> {
        self.entries
            .iter()
            .zip(temps.iter().zip(powers))
            .map(|(e, (&t, &p))| match e.cth {
                Some(c) => {
                    let a = dt / c;
                    (t + a * (p + e.ambient / e.rth)) / (1.0 + a / e.rth)
                }
                None => e.ambient + p * e.rth,
            })
            .collect()
    }

    /// `ThermalRunaway` for the hottest device past [`RUNAWAY_KELVIN`]
    /// whose temperature feeds back, if any.
    pub(crate) fn check_runaway(&self, temps: &[f64]) -> Result<(), SimError> {
        match self.hottest(temps) {
            Some((id, t)) if t > RUNAWAY_KELVIN => Err(SimError::ThermalRunaway {
                part: id.to_string(),
                temperature: t,
            }),
            _ => Ok(()),
        }
    }

    /// `ThermalRunaway` for a part with feedback that sits at
    /// [`RUNAWAY_KELVIN`] (where [`relax`](Self::relax) holds it) and whose
    /// power there still asks for a hotter junction: no balance below the
    /// limit. Reports the temperature it asked for.
    fn check_runaway_at_limit(&self, temps: &[f64], wanted: &[f64]) -> Result<(), SimError> {
        let runaway = self
            .entries
            .iter()
            .zip(temps.iter().zip(wanted))
            .filter(|(e, (&t, &w))| e.feeds_back && t >= RUNAWAY_KELVIN && (w > t || w.is_nan()))
            .map(|(e, (_, &w))| (e.id.as_str(), if w.is_finite() { w } else { f64::MAX }))
            .max_by(|a, b| a.1.total_cmp(&b.1));
        match runaway {
            Some((id, t)) => Err(SimError::ThermalRunaway {
                part: id.to_string(),
                temperature: t,
            }),
            None => Ok(()),
        }
    }

    /// One DC balance step from `temps` toward `wanted`, the temperatures
    /// their power asks for. A part whose loop gain `k` is negative steps
    /// `(wanted − T)/(1 − k)`, a fraction of the way, which lands on the
    /// balance when the gain is constant; otherwise it takes the full step.
    /// A part with feedback is capped at [`RUNAWAY_KELVIN`], past which its
    /// device model means nothing.
    fn relax(&self, temps: &[f64], wanted: &[f64], gains: &[f64]) -> Vec<f64> {
        self.entries
            .iter()
            .zip(temps.iter().zip(wanted.iter().zip(gains)))
            .map(|(e, (&t, (&w, &k)))| {
                let damping = if k < 0.0 { 1.0 / (1.0 - k) } else { 1.0 };
                let next = t + damping * (w - t);
                // A NaN (a solve that blew up) is held at the limit too.
                if e.feeds_back && (next > RUNAWAY_KELVIN || next.is_nan()) {
                    RUNAWAY_KELVIN
                } else {
                    next
                }
            })
            .collect()
    }

    fn hottest<'a>(&'a self, temps: &[f64]) -> Option<(&'a str, f64)> {
        self.entries
            .iter()
            .zip(temps)
            .filter(|(e, _)| e.feeds_back)
            .map(|(e, &t)| (e.id.as_str(), if t.is_finite() { t } else { f64::MAX }))
            .max_by(|a, b| a.1.total_cmp(&b.1))
    }

    /// Junction temperature per heated part, by id.
    pub(crate) fn report(&self, temps: &[f64]) -> HashMap<String, f64> {
        self.entries
            .iter()
            .zip(temps)
            .map(|(e, &t)| (e.id.clone(), t))
            .collect()
    }
}

/// DC operating point with self-heating: solve, heat each part by its
/// power, solve again at the new temperatures, until they agree.
///
/// Each heated part's balance is `g(T) = F(T) − T = 0`, where
/// `F(T) = ambient + P(T)·Rθ` is the temperature its power at `T` asks
/// for. The plain update `T ← F(T)` only settles when the loop gain
/// `k = dF/dT` lies in (−1, 1). Negative feedback stronger than −1 (a
/// heated NTC fed from a current source, whose power falls as it warms)
/// overshoots further on every pass, so each part instead steps
/// `T ← T + g/(1 − k)`: a secant step on `g`, with `k` estimated from the
/// last two passes. That is Newton's method on `g` per part, with the
/// other parts' coupling through the circuit taken as it stands.
///
/// The step is only ever shortened (`k < 0`); with positive feedback the
/// plain update is kept, so a part whose power keeps climbing still climbs
/// at the pace it always did and a stable one settles where it did before.
/// A part with feedback is held at [`RUNAWAY_KELVIN`]; still asking to be
/// hotter there is a genuine runaway.
///
/// `solve` is the plain DC solve of a flat circuit.
pub(crate) fn solve_dc(
    circuit: &Circuit,
    heated: &Heated,
    mut solve: impl FnMut(&Circuit) -> Result<SimulationResult, SimError>,
) -> Result<SimulationResult, SimError> {
    let mut work = circuit.clone();
    let mut temps = heated.ambient();
    // The previous pass's temperatures and the F they gave, for the secant
    // estimate of each part's loop gain.
    let mut previous: Option<(Vec<f64>, Vec<f64>)> = None;
    let mut gains = vec![0.0; temps.len()];
    for _ in 0..MAX_ITERATIONS {
        heated.apply(&mut work, &temps);
        let mut result = solve(&work)?;
        let wanted = heated.steady(&heated.powers(&result.component_results));
        let moved = wanted
            .iter()
            .zip(&temps)
            .map(|(a, b)| (a - b).abs())
            .fold(0.0, f64::max);
        if moved < TOLERANCE_KELVIN {
            result.junction_temperatures = heated.report(&wanted);
            return Ok(result);
        }
        heated.check_runaway_at_limit(&temps, &wanted)?;

        if let Some((last_temps, last_wanted)) = &previous {
            for (i, gain) in gains.iter_mut().enumerate() {
                let dt = temps[i] - last_temps[i];
                // Too small a move gives no slope; keep the last estimate.
                if dt.abs() > 1e-9 {
                    *gain = (wanted[i] - last_wanted[i]) / dt;
                }
            }
        }
        let next = heated.relax(&temps, &wanted, &gains);
        previous = Some((temps, wanted));
        temps = next;
    }
    let (part, temperature) = heated
        .hottest(&temps)
        .map_or((String::new(), f64::NAN), |(id, t)| (id.to_string(), t));
    Err(SimError::ThermalRunaway { part, temperature })
}
