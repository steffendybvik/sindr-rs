//! Monte Carlo and corner analysis: how a circuit's measurements spread
//! when its parts vary within their tolerances.
//!
//! A [`Tolerance`] says how one parameter of one component varies: by how
//! much, and with which [`Distribution`]. [`monte_carlo`] draws every
//! tolerance at random for each of its runs; [`corners`] sets each at its
//! low or high end, every combination or a chosen list. Both wrap any
//! analysis, as a closure from a [`Circuit`] to a result, and take each
//! [`Measurement`] on every run. A run that fails (a convergence failure,
//! say) is recorded, not fatal.
//!
//! On top of the runs: [`VariationResult::check_specs`] judges each
//! [`Spec`] on every run (yield, and the run nearest or furthest past a
//! limit), and [`ratings_over`] checks every part's
//! [`Ratings`](crate::Ratings) on every run, reporting each at its worst
//! with the run, tolerance values and time behind it.
//!
//! The draws come from a seeded generator, and each run's from its own
//! index, so a run repeats exactly from its seed whether runs go one after
//! another or, with the `parallel` feature, across threads.
//!
//! ```
//! use sindr::measure::{Measure, Measurement, Signal, Stat};
//! use sindr::variation::{monte_carlo, MonteCarloConfig, Parameter, Tolerance};
//! use sindr::{solve_op, Circuit, CircuitElement};
//! use sindr::element::{Resistor, VoltageSource};
//!
//! let r = |id: &str, a: &str, b: &str| CircuitElement::Resistor(Resistor {
//!     id: id.into(),
//!     nodes: [a.into(), b.into()],
//!     resistance: 10e3,
//! });
//! let divider = Circuit::new(
//!     "0",
//!     vec![
//!         CircuitElement::VoltageSource(VoltageSource {
//!             id: "v1".into(),
//!             nodes: ["in".into(), "0".into()],
//!             voltage: 10.0,
//!             waveform: None,
//!         }),
//!         r("r1", "in", "out"),
//!         r("r2", "out", "0"),
//!     ],
//! );
//! // Every resistor ±1 %, 3σ Gaussian.
//! let tolerances = Tolerance::on_every(&divider, Parameter::Resistance, 0.01);
//! let config = MonteCarloConfig::new(tolerances, 200).with_seed(7);
//! let vout = Measurement::new("vout", Measure::stat(Signal::v("out"), Stat::Avg));
//! let result = monte_carlo(&divider, &config, &[vout], solve_op)?;
//! let stats = result.stats("vout").unwrap();
//! assert!((stats.mean - 5.0).abs() < 0.01);
//! assert!(stats.min > 4.9 && stats.max < 5.1);
//! # Ok::<(), sindr::SimError>(())
//! ```
//!

use std::collections::HashMap;

use crate::design::Placed;
use crate::element::{Capacitor, CurrentSource, Inductor, Resistor, VoltageSource};
use crate::measure::{Measurable, Measurement, Spec, SpecStatus};
use crate::ratings::{check_flat, RatingKind, RatingStatus};
use crate::{Circuit, CircuitElement, ConfigKind, SimError, SimulationResult};

/// Which parameter of a component a [`Tolerance`] varies.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schemars", derive(schemars::JsonSchema))]
#[cfg_attr(feature = "serde", serde(rename_all = "snake_case"))]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum Parameter {
    /// A resistor's resistance (Ω).
    Resistance,
    /// A capacitor's capacitance (F).
    Capacitance,
    /// An inductor's inductance (H).
    Inductance,
    /// A voltage source's DC voltage (V).
    Voltage,
    /// A current source's DC current (A).
    Current,
}

impl Parameter {
    /// The parameter on `element`, if it has it.
    fn get(self, element: &CircuitElement) -> Option<f64> {
        match (self, element) {
            (Parameter::Resistance, CircuitElement::Resistor(Resistor { resistance, .. })) => {
                Some(*resistance)
            }
            (Parameter::Capacitance, CircuitElement::Capacitor(Capacitor { capacitance, .. })) => {
                Some(*capacitance)
            }
            (Parameter::Inductance, CircuitElement::Inductor(Inductor { inductance, .. })) => {
                Some(*inductance)
            }
            (Parameter::Voltage, CircuitElement::VoltageSource(VoltageSource { voltage, .. })) => {
                Some(*voltage)
            }
            (Parameter::Current, CircuitElement::CurrentSource(CurrentSource { current, .. })) => {
                Some(*current)
            }
            _ => None,
        }
    }

    fn set(self, element: &mut CircuitElement, value: f64) {
        match (self, element) {
            (Parameter::Resistance, CircuitElement::Resistor(Resistor { resistance, .. })) => {
                *resistance = value;
            }
            (Parameter::Capacitance, CircuitElement::Capacitor(Capacitor { capacitance, .. })) => {
                *capacitance = value;
            }
            (Parameter::Inductance, CircuitElement::Inductor(Inductor { inductance, .. })) => {
                *inductance = value;
            }
            (Parameter::Voltage, CircuitElement::VoltageSource(VoltageSource { voltage, .. })) => {
                *voltage = value;
            }
            (Parameter::Current, CircuitElement::CurrentSource(CurrentSource { current, .. })) => {
                *current = value;
            }
            _ => {}
        }
    }
}

/// How a [`Tolerance`]'s parameter is drawn in [`monte_carlo`].
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schemars", derive(schemars::JsonSchema))]
#[cfg_attr(feature = "serde", serde(rename_all = "snake_case"))]
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub enum Distribution {
    /// Evenly across `nominal·(1 ± relative)`.
    Uniform,
    /// Normal about the nominal, with the band `relative` at `sigmas`
    /// standard deviations: a 1 % part at 3σ has σ = 0.33 %. Unclipped, so
    /// a draw falls outside the band about 0.27 % of the time at 3σ. A draw
    /// that would take the value to zero or past it (a deviation of −100 %
    /// or less, possible for a wide band at few sigmas) is redrawn; every
    /// other draw stands.
    Gaussian {
        /// Standard deviations the band spans, above 0.
        sigmas: f64,
    },
}

/// How one parameter of one component varies.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schemars", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct Tolerance {
    /// The component's id, flattened (`x1.r3` inside an instance).
    pub component: String,
    /// Which of its parameters.
    pub parameter: Parameter,
    /// The band as a fraction of the nominal value, in `[0, 1)`: 0.05
    /// for 5 %.
    pub relative: f64,
    /// How [`monte_carlo`] draws within it.
    pub distribution: Distribution,
}

impl Tolerance {
    /// `parameter` of `component` within `relative`, Gaussian at 3σ, as
    /// a part's tolerance is usually specified.
    pub fn new(component: impl Into<String>, parameter: Parameter, relative: f64) -> Self {
        Self {
            component: component.into(),
            parameter,
            relative,
            distribution: Distribution::Gaussian { sigmas: 3.0 },
        }
    }

    /// The same, drawn uniformly across the band.
    pub fn uniform(component: impl Into<String>, parameter: Parameter, relative: f64) -> Self {
        Self::new(component, parameter, relative).with_distribution(Distribution::Uniform)
    }

    /// With `distribution` in place of the default.
    pub fn with_distribution(mut self, distribution: Distribution) -> Self {
        self.distribution = distribution;
        self
    }

    /// A tolerance of `relative` on `parameter` of every component of
    /// `circuit` that has it, hierarchy included, each independent.
    pub fn on_every(circuit: &Circuit, parameter: Parameter, relative: f64) -> Vec<Tolerance> {
        let flat = circuit.flattened();
        let components = match &flat {
            Ok(flat) => &flat.components,
            Err(_) => &circuit.components,
        };
        components
            .iter()
            .filter(|c| parameter.get(c).is_some())
            .map(|c| Tolerance::new(c.id(), parameter, relative))
            .collect()
    }
}

/// Configuration of a [`monte_carlo`] analysis.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schemars", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct MonteCarloConfig {
    /// What varies.
    pub tolerances: Vec<Tolerance>,
    /// Number of runs, at least 1.
    pub runs: usize,
    /// Seed of the draws: the same seed gives the same runs.
    pub seed: u64,
}

impl MonteCarloConfig {
    /// `runs` runs over `tolerances`, with seed 0.
    pub fn new(tolerances: Vec<Tolerance>, runs: usize) -> Self {
        Self {
            tolerances,
            runs,
            seed: 0,
        }
    }

    /// With `seed` in place of 0.
    pub fn with_seed(mut self, seed: u64) -> Self {
        self.seed = seed;
        self
    }
}

/// Where a [`Tolerance`] sits in one corner of a [`corners`] analysis.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schemars", derive(schemars::JsonSchema))]
#[cfg_attr(feature = "serde", serde(rename_all = "snake_case"))]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Corner {
    /// `nominal·(1 − relative)`.
    Low,
    /// The nominal value.
    Nominal,
    /// `nominal·(1 + relative)`.
    High,
}

/// Which corners a [`corners`] analysis runs.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schemars", derive(schemars::JsonSchema))]
#[cfg_attr(feature = "serde", serde(rename_all = "snake_case"))]
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub enum Corners {
    /// Every low/high combination: 2ⁿ runs for n tolerances, at most
    /// [`MAX_CORNER_TOLERANCES`] of them.
    All,
    /// These corners, each a [`Corner`] per tolerance in order.
    List(Vec<Vec<Corner>>),
}

/// Most tolerances [`Corners::All`] takes: 2¹⁶ = 65 536 runs.
pub const MAX_CORNER_TOLERANCES: usize = 16;

/// One run of a [`monte_carlo`] or [`corners`] analysis.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schemars", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct VariationRun {
    /// Each tolerance's parameter value in this run, in order.
    pub values: Vec<f64>,
    /// Each measurement, in order, or why it couldn't be taken: the
    /// analysis failing gives every measurement its error.
    pub measurements: Vec<Result<f64, String>>,
}

/// One measurement's spread over the runs it could be taken on.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schemars", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct MeasurementStats {
    /// The measurement's name.
    pub name: String,
    /// Mean over the measured runs.
    pub mean: f64,
    /// Sample standard deviation (n − 1); 0 for one run.
    pub std_dev: f64,
    /// Smallest value.
    pub min: f64,
    /// Largest value.
    pub max: f64,
    /// Runs it was taken on.
    pub measured: usize,
    /// Runs it couldn't be taken on.
    pub failed: usize,
}

/// Result of a [`monte_carlo`] or [`corners`] analysis.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schemars", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct VariationResult {
    /// The tolerances, in the order each run's `values` follow.
    pub tolerances: Vec<Tolerance>,
    /// Every run, in order.
    pub runs: Vec<VariationRun>,
    /// One entry per measurement, in order. NaN statistics when no run
    /// could take it.
    pub stats: Vec<MeasurementStats>,
}

impl VariationResult {
    /// The statistics of the measurement called `name`.
    pub fn stats(&self, name: &str) -> Option<&MeasurementStats> {
        self.stats.iter().find(|s| s.name == name)
    }

    /// The fraction of runs whose measurement `name` lies in
    /// `[min, max]`; a run that couldn't take it fails. `None` for an
    /// unknown name.
    pub fn yield_within(&self, name: &str, min: f64, max: f64) -> Option<f64> {
        let pass = self.passing(name, min, max)?;
        Some(pass as f64 / self.runs.len() as f64)
    }

    /// The 95 % confidence interval `(low, high)` of
    /// [`yield_within`](Self::yield_within), a Wilson score interval: 99
    /// passes of 100 runs give (0.946, 0.998), 99 000 of 100 000 give
    /// (0.9894, 0.9906). `None` for an unknown name.
    pub fn yield_interval(&self, name: &str, min: f64, max: f64) -> Option<(f64, f64)> {
        let pass = self.passing(name, min, max)?;
        Some(wilson_95(pass, self.runs.len()))
    }

    /// Runs whose measurement `name` lies in `[min, max]`.
    fn passing(&self, name: &str, min: f64, max: f64) -> Option<usize> {
        let k = self.stats.iter().position(|s| s.name == name)?;
        Some(
            self.runs
                .iter()
                .filter(|run| matches!(run.measurements[k], Ok(v) if (min..=max).contains(&v)))
                .count(),
        )
    }

    /// Each of `specs` judged on every run, by the measurement of the same
    /// name: how many runs pass, fail or couldn't be measured, the yield,
    /// and the run that came nearest a limit or went furthest past one.
    /// A spec whose measurement this result didn't take is all unmeasured.
    pub fn check_specs(&self, specs: &[Spec]) -> Vec<SpecSpread> {
        specs
            .iter()
            .map(|spec| {
                let name = &spec.measurement.name;
                let k = self.stats.iter().position(|s| s.name == *name);
                let mut spread = SpecSpread {
                    name: name.clone(),
                    passed: 0,
                    failed: 0,
                    unmeasured: 0,
                    yield_fraction: 0.0,
                    worst: None,
                };
                for (index, run) in self.runs.iter().enumerate() {
                    let Some(Ok(value)) = k.map(|k| &run.measurements[k]) else {
                        spread.unmeasured += 1;
                        continue;
                    };
                    let (margin, status) = spec_margin(spec, *value);
                    match status {
                        SpecStatus::Pass => spread.passed += 1,
                        _ => spread.failed += 1,
                    }
                    let nearer = spread.worst.as_ref().is_none_or(|w| {
                        margin.unwrap_or(f64::INFINITY) < w.margin.unwrap_or(f64::INFINITY)
                    });
                    if nearer {
                        spread.worst = Some(WorstRun {
                            run: index,
                            value: *value,
                            margin,
                            values: run.values.clone(),
                        });
                    }
                }
                spread.yield_fraction = spread.passed as f64 / self.runs.len().max(1) as f64;
                spread
            })
            .collect()
    }
}

/// The 95 % Wilson score interval of `passed` successes in `runs`. Unlike
/// p ± z·√(p(1−p)/n) it stays inside [0, 1] and has width at 0 and at
/// `runs` passes. `(0, 1)` for no runs: nothing is known.
fn wilson_95(passed: usize, runs: usize) -> (f64, f64) {
    // Two-sided 95 % quantile of the standard normal.
    const Z: f64 = 1.959_963_984_540_054;
    if runs == 0 {
        return (0.0, 1.0);
    }
    let n = runs as f64;
    let p = passed as f64 / n;
    let z2 = Z * Z;
    let scale = 1.0 + z2 / n;
    let centre = (p + z2 / (2.0 * n)) / scale;
    let half = Z / scale * (p * (1.0 - p) / n + z2 / (4.0 * n * n)).sqrt();
    ((centre - half).max(0.0), (centre + half).min(1.0))
}

/// A spec's signed margin to its nearer limit (negative outside), as
/// [`Spec::check`] gives it, and whether the value passes.
fn spec_margin(spec: &Spec, value: f64) -> (Option<f64>, SpecStatus) {
    let below = spec.min.map(|m| value - m);
    let above = spec.max.map(|m| m - value);
    let margin = match (below, above) {
        (Some(a), Some(b)) => Some(a.min(b)),
        (a, b) => a.or(b),
    };
    let status = if margin.is_none_or(|m| m >= 0.0) {
        SpecStatus::Pass
    } else {
        SpecStatus::Fail
    };
    (margin, status)
}

/// One run picked out of a variation analysis: which, and the condition
/// behind it.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schemars", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct WorstRun {
    /// Index into the runs.
    pub run: usize,
    /// The value it gave.
    pub value: f64,
    /// Signed margin to the nearer limit, in the value's unit: negative is
    /// outside. `None` for a spec with no limits.
    pub margin: Option<f64>,
    /// Each tolerance's parameter value in that run: the condition.
    pub values: Vec<f64>,
}

/// One spec over the runs of a variation analysis.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schemars", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct SpecSpread {
    /// The spec's name (its measurement's).
    pub name: String,
    /// Runs within the limits.
    pub passed: usize,
    /// Runs outside them.
    pub failed: usize,
    /// Runs the measurement couldn't be taken on.
    pub unmeasured: usize,
    /// `passed` over every run, unmeasured ones counting as failures.
    pub yield_fraction: f64,
    /// The run nearest a limit, or furthest past one. `None` when no run
    /// was measured.
    pub worst: Option<WorstRun>,
}

impl SpecSpread {
    /// The 95 % confidence interval `(low, high)` of
    /// [`yield_fraction`](Self::yield_fraction), a Wilson score interval:
    /// how far the true yield may sit from it with this many runs.
    pub fn yield_interval(&self) -> (f64, f64) {
        wilson_95(self.passed, self.passed + self.failed + self.unmeasured)
    }
}

/// Which runs a [`ratings_over`] analysis makes.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schemars", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub enum Sampling {
    /// Random draws, as [`monte_carlo`].
    MonteCarlo(MonteCarloConfig),
    /// Band ends, as [`corners`].
    Corners {
        /// What varies.
        tolerances: Vec<Tolerance>,
        /// Which corners.
        which: Corners,
    },
}

/// One part's rating at its worst over the runs of [`ratings_over`].
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schemars", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct WorstRating {
    /// Component id, flattened.
    pub part: String,
    /// Which rating.
    pub rating: RatingKind,
    /// For a part's pin limit, what it was measured on, as
    /// [`RatingCheck::on`](crate::RatingCheck::on).
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Option::is_none")
    )]
    pub on: Option<String>,
    /// The limit; `None` when the part doesn't set it.
    pub limit: Option<f64>,
    /// The worst value over every run; `None` when sindr can't measure it.
    pub worst: Option<f64>,
    /// Margin left at the worst run, as a percentage of the limit
    /// (negative when exceeded); `None` when unverified.
    pub margin_percent: Option<f64>,
    /// Exceeded if any run exceeded it, unverified if it can't be checked,
    /// otherwise within.
    pub status: RatingStatus,
    /// The run with the worst value. `None` when no run gave one.
    pub run: Option<usize>,
    /// Each tolerance's parameter value in that run.
    pub values: Vec<f64>,
    /// When the worst value happened in that run (s); `None` for DC.
    pub time: Option<f64>,
    /// Runs in which it was exceeded.
    pub exceeded_runs: usize,
}

/// Result of [`ratings_over`].
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schemars", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct RatingsSpread {
    /// The tolerances, in the order each `values` follows.
    pub tolerances: Vec<Tolerance>,
    /// Number of runs made.
    pub runs: usize,
    /// Runs whose analysis failed, with why. Their ratings are unknown.
    pub failed_runs: Vec<(usize, String)>,
    /// Each part and rating at its worst, in circuit order.
    pub checks: Vec<WorstRating>,
}

impl RatingsSpread {
    /// Ratings exceeded in at least one run.
    pub fn exceeded(&self) -> Vec<&WorstRating> {
        self.checks
            .iter()
            .filter(|c| c.status == RatingStatus::Exceeded)
            .collect()
    }

    /// `true` only when every run solved and every rating stayed within
    /// its limit in all of them: nothing exceeded, nothing unverified.
    pub fn is_safe(&self) -> bool {
        self.failed_runs.is_empty() && self.checks.iter().all(|c| c.status == RatingStatus::Within)
    }

    /// The part and rating with the least margin left, or the most
    /// exceeded.
    pub fn tightest(&self) -> Option<&WorstRating> {
        self.checks
            .iter()
            .filter(|c| c.margin_percent.is_some())
            .min_by(|a, b| {
                a.margin_percent
                    .partial_cmp(&b.margin_percent)
                    .unwrap_or(std::cmp::Ordering::Equal)
            })
    }
}

/// Runs `analysis` `config.runs` times, each with every tolerance drawn
/// afresh, and takes `measurements` on each result.
///
/// # Errors
///
/// [`SimError::UnknownComponent`] for a tolerance on a component that
/// isn't there, and [`SimError::InvalidConfig`] for one on a component
/// that doesn't have its parameter, a relative band outside
/// `[0, 1)`, a Gaussian whose `sigmas` isn't above 0, or no runs. A run
/// that fails isn't an error: see [`VariationRun::measurements`].
pub fn monte_carlo<R, F>(
    circuit: &Circuit,
    config: &MonteCarloConfig,
    measurements: &[Measurement],
    analysis: F,
) -> Result<VariationResult, SimError>
where
    R: Measurable,
    F: Fn(&Circuit) -> Result<R, SimError> + Sync,
{
    let base = Base::new(circuit, &config.tolerances)?;
    let plan = monte_carlo_plan(config)?;
    let runs = run_all(plan.len(), |k| base.run(&plan[k], measurements, &analysis));
    Ok(finish(config.tolerances.clone(), runs, measurements))
}

/// Each run's deviation of each tolerance, as fractions of its nominal.
fn monte_carlo_plan(config: &MonteCarloConfig) -> Result<Vec<Vec<f64>>, SimError> {
    if config.runs == 0 {
        return Err(SimError::config(
            ConfigKind::Variation,
            "Monte Carlo needs at least one run",
        ));
    }
    Ok((0..config.runs)
        .map(|k| {
            let mut rng = SplitMix64::for_run(config.seed, k as u64);
            config
                .tolerances
                .iter()
                .map(|t| match t.distribution {
                    Distribution::Uniform => t.relative * (2.0 * rng.unit() - 1.0),
                    // A draw at or past −100 % would zero or flip the part, failing the
                    // run for the draw's sake, not the circuit's. Bounded for a tiny
                    // `sigmas`, where half the draws land there; then the nominal.
                    Distribution::Gaussian { sigmas } => (0..64)
                        .map(|_| t.relative / sigmas * rng.normal())
                        .find(|&d| d > -1.0)
                        .unwrap_or(0.0),
                })
                .collect()
        })
        .collect())
}

/// Runs `analysis` with each tolerance at the low or high end of its band
/// (or nominal), for every combination or the listed ones, and takes
/// `measurements` on each result. A tolerance's distribution doesn't
/// matter here.
///
/// # Errors
///
/// As [`monte_carlo`], and for more than [`MAX_CORNER_TOLERANCES`]
/// tolerances with [`Corners::All`], or a listed corner whose length isn't
/// the number of tolerances.
pub fn corners<R, F>(
    circuit: &Circuit,
    tolerances: &[Tolerance],
    which: &Corners,
    measurements: &[Measurement],
    analysis: F,
) -> Result<VariationResult, SimError>
where
    R: Measurable,
    F: Fn(&Circuit) -> Result<R, SimError> + Sync,
{
    let base = Base::new(circuit, tolerances)?;
    let plan = corner_plan(tolerances, which)?;
    let runs = run_all(plan.len(), |k| base.run(&plan[k], measurements, &analysis));
    Ok(finish(tolerances.to_vec(), runs, measurements))
}

/// Each corner's deviation of each tolerance.
fn corner_plan(tolerances: &[Tolerance], which: &Corners) -> Result<Vec<Vec<f64>>, SimError> {
    let n = tolerances.len();
    let list: Vec<Vec<Corner>> = match which {
        Corners::All => {
            if n > MAX_CORNER_TOLERANCES {
                return Err(SimError::config(
                    ConfigKind::Variation,
                    format!(
                        "every corner of {n} tolerances is 2^{n} runs; list the corners, or \
                         take at most {MAX_CORNER_TOLERANCES}"
                    ),
                ));
            }
            (0..1usize << n)
                .map(|bits| {
                    (0..n)
                        .map(|k| {
                            if bits >> k & 1 == 1 {
                                Corner::High
                            } else {
                                Corner::Low
                            }
                        })
                        .collect()
                })
                .collect()
        }
        Corners::List(list) => {
            if let Some(bad) = list.iter().find(|c| c.len() != n) {
                return Err(SimError::config(
                    ConfigKind::Variation,
                    format!("a corner names {} tolerances, not {n}", bad.len()),
                ));
            }
            list.clone()
        }
    };
    Ok(list
        .iter()
        .map(|corner| {
            corner
                .iter()
                .zip(tolerances)
                .map(|(c, t)| match c {
                    Corner::Low => -t.relative,
                    Corner::Nominal => 0.0,
                    Corner::High => t.relative,
                })
                .collect()
        })
        .collect())
}

/// Runs `analysis` over `sampling`'s runs and checks every part against
/// its [`Ratings`](crate::Ratings) in each, as
/// [`check_ratings`](crate::check_ratings): each
/// part and rating at its worst over all of them, with the run, the
/// tolerance values and (for a transient) the time behind it.
///
/// # Errors
///
/// As [`monte_carlo`] or [`corners`] for a bad sampling. A run whose
/// analysis fails isn't an error: see [`RatingsSpread::failed_runs`].
pub fn ratings_over<F>(
    circuit: &Circuit,
    sampling: &Sampling,
    analysis: F,
) -> Result<RatingsSpread, SimError>
where
    F: Fn(&Circuit) -> Result<SimulationResult, SimError> + Sync,
{
    let (tolerances, plan) = match sampling {
        Sampling::MonteCarlo(config) => (&config.tolerances, monte_carlo_plan(config)?),
        Sampling::Corners { tolerances, which } => (tolerances, corner_plan(tolerances, which)?),
    };
    let base = Base::new(circuit, tolerances)?;
    let reports = run_all(plan.len(), |k| {
        let (circuit, values) = base.apply(&plan[k]);
        let report = analysis(&circuit)
            .map(|result| check_flat(&circuit, &base.placed, &result))
            .map_err(|e| e.to_string());
        (values, report)
    });

    let mut failed_runs = Vec::new();
    let mut checks: Vec<WorstRating> = Vec::new();
    // Each part's ratings and where they sit in `checks`.
    let mut slots: HashMap<String, Vec<usize>> = HashMap::new();
    for (index, (values, report)) in reports.into_iter().enumerate() {
        let report = match report {
            Ok(report) => report,
            Err(e) => {
                failed_runs.push((index, e));
                continue;
            }
        };
        for check in report.checks {
            let found = slots.get(check.part.as_str()).and_then(|ratings| {
                ratings.iter().copied().find(|&slot| {
                    let c: &WorstRating = &checks[slot];
                    c.rating == check.rating && c.on == check.on && c.limit == check.limit
                })
            });
            let slot = match found {
                Some(slot) => slot,
                None => {
                    slots
                        .entry(check.part.clone())
                        .or_default()
                        .push(checks.len());
                    checks.push(WorstRating {
                        part: check.part.clone(),
                        rating: check.rating,
                        on: check.on.clone(),
                        limit: check.limit,
                        worst: None,
                        margin_percent: None,
                        status: RatingStatus::Unverified,
                        run: None,
                        values: Vec::new(),
                        time: None,
                        exceeded_runs: 0,
                    });
                    checks.len() - 1
                }
            };
            let entry = &mut checks[slot];
            if check.status == RatingStatus::Exceeded {
                entry.exceeded_runs += 1;
            }
            let Some(worst) = check.worst else {
                continue;
            };
            let worse = match (check.margin_percent, entry.margin_percent) {
                (Some(new), Some(old)) => new < old,
                // For a lowest-value limit the lowest is the worst.
                _ if check.on.as_deref().is_some_and(|on| on.ends_with(" min")) => {
                    entry.worst.is_none_or(|old| worst < old)
                }
                // Other pin limits are signed too: the highest is.
                _ if check.on.is_some() => entry.worst.is_none_or(|old| worst > old),
                _ => entry.worst.is_none_or(|old| worst.abs() > old.abs()),
            };
            if worse {
                entry.worst = Some(worst);
                entry.margin_percent = check.margin_percent;
                entry.run = Some(index);
                entry.values.clone_from(&values);
                entry.time = check.time;
            }
        }
    }
    for entry in &mut checks {
        entry.status = if entry.exceeded_runs > 0 {
            RatingStatus::Exceeded
        } else if entry.limit.is_some() && entry.worst.is_some() {
            RatingStatus::Within
        } else {
            RatingStatus::Unverified
        };
    }
    Ok(RatingsSpread {
        tolerances: tolerances.clone(),
        runs: plan.len(),
        failed_runs,
        checks,
    })
}

/// The flattened circuit and where each tolerance's component sits in it.
struct Base {
    circuit: Circuit,
    /// The placed parts, whose pin limits flattening would lose.
    placed: Vec<Placed>,
    targets: Vec<(usize, Parameter, f64)>,
}

impl Base {
    fn new(circuit: &Circuit, tolerances: &[Tolerance]) -> Result<Base, SimError> {
        let (circuit, placed) = circuit.flattened_placed()?;
        let circuit = circuit.into_owned();
        let mut targets = Vec::with_capacity(tolerances.len());
        for t in tolerances {
            if !(t.relative.is_finite() && (0.0..1.0).contains(&t.relative)) {
                return Err(SimError::config(
                    ConfigKind::Variation,
                    format!(
                        "`{}`: tolerance {} must be in [0, 1)",
                        t.component, t.relative
                    ),
                ));
            }
            if let Distribution::Gaussian { sigmas } = t.distribution {
                if !(sigmas.is_finite() && sigmas > 0.0) {
                    return Err(SimError::config(
                        ConfigKind::Variation,
                        format!(
                            "`{}`: a Gaussian tolerance needs sigmas above 0, not {sigmas}",
                            t.component
                        ),
                    ));
                }
            }
            let index = circuit
                .components
                .iter()
                .position(|c| c.id() == t.component)
                .ok_or_else(|| SimError::UnknownComponent(t.component.to_string()))?;
            let nominal = t.parameter.get(&circuit.components[index]).ok_or_else(|| {
                SimError::config(
                    ConfigKind::Variation,
                    format!("`{}` has no {:?} to vary", t.component, t.parameter),
                )
            })?;
            targets.push((index, t.parameter, nominal));
        }
        Ok(Base {
            circuit,
            placed,
            targets,
        })
    }

    /// The circuit with each tolerance's parameter at
    /// `nominal·(1 + deviation)`, and those values.
    fn apply(&self, deviations: &[f64]) -> (Circuit, Vec<f64>) {
        let mut circuit = self.circuit.clone();
        let values: Vec<f64> = self
            .targets
            .iter()
            .zip(deviations)
            .map(|(&(index, parameter, nominal), d)| {
                let value = nominal * (1.0 + d);
                parameter.set(&mut circuit.components[index], value);
                value
            })
            .collect();
        (circuit, values)
    }

    /// One run at `deviations`, measured.
    fn run<R: Measurable>(
        &self,
        deviations: &[f64],
        measurements: &[Measurement],
        analysis: &(impl Fn(&Circuit) -> Result<R, SimError> + Sync),
    ) -> VariationRun {
        let (circuit, values) = self.apply(deviations);
        let measurements = match analysis(&circuit) {
            Ok(result) => measurements
                .iter()
                .map(|m| m.on(&result).map_err(|e| e.to_string()))
                .collect(),
            Err(e) => vec![Err(e.to_string()); measurements.len()],
        };
        VariationRun {
            values,
            measurements,
        }
    }
}

/// `run(k)` for each `k` in `0..n`, in order: one thread per core with
/// the `parallel` feature, otherwise one after another.
fn run_all<T: Send>(n: usize, run: impl Fn(usize) -> T + Sync) -> Vec<T> {
    #[cfg(feature = "parallel")]
    {
        let threads = std::thread::available_parallelism()
            .map_or(1, std::num::NonZeroUsize::get)
            .min(n);
        if threads > 1 {
            let chunk = n.div_ceil(threads);
            let run = &run;
            return std::thread::scope(|scope| {
                let handles: Vec<_> = (0..threads)
                    .map(|t| {
                        scope.spawn(move || {
                            (t * chunk..((t + 1) * chunk).min(n))
                                .map(run)
                                .collect::<Vec<_>>()
                        })
                    })
                    .collect();
                handles
                    .into_iter()
                    .flat_map(|h| h.join().unwrap_or_else(|p| std::panic::resume_unwind(p)))
                    .collect()
            });
        }
    }
    (0..n).map(run).collect()
}

fn finish(
    tolerances: Vec<Tolerance>,
    runs: Vec<VariationRun>,
    measurements: &[Measurement],
) -> VariationResult {
    let stats = measurements
        .iter()
        .enumerate()
        .map(|(k, m)| {
            let values: Vec<f64> = runs
                .iter()
                .filter_map(|r| r.measurements[k].as_ref().ok().copied())
                .collect();
            let n = values.len();
            let mean = values.iter().sum::<f64>() / n as f64;
            let variance = if n > 1 {
                values.iter().map(|v| (v - mean).powi(2)).sum::<f64>() / (n - 1) as f64
            } else if n == 1 {
                0.0
            } else {
                f64::NAN
            };
            let fold =
                |f: fn(f64, f64) -> f64| values.iter().copied().reduce(f).unwrap_or(f64::NAN);
            MeasurementStats {
                name: m.name.clone(),
                mean,
                std_dev: variance.sqrt(),
                min: fold(f64::min),
                max: fold(f64::max),
                measured: n,
                failed: runs.len() - n,
            }
        })
        .collect();
    VariationResult {
        tolerances,
        runs,
        stats,
    }
}

/// SplitMix64: small, fast, and good enough for tolerance draws. Each run
/// gets its own stream from `(seed, run)`, so the draws don't depend on
/// which thread runs it or in what order.
struct SplitMix64(u64);

impl SplitMix64 {
    fn for_run(seed: u64, run: u64) -> Self {
        let mut mix = SplitMix64(seed ^ run.wrapping_mul(0xD1B5_4A32_D192_ED03));
        // Decorrelate neighbouring seeds before the first draw.
        mix.next();
        mix
    }

    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    /// Uniform in `[0, 1)`, from the top 53 bits.
    fn unit(&mut self) -> f64 {
        (self.next() >> 11) as f64 * (1.0 / (1u64 << 53) as f64)
    }

    /// Standard normal, by Box–Muller.
    fn normal(&mut self) -> f64 {
        // 1 − unit() is in (0, 1], so its log is finite.
        let r = (-2.0 * (1.0 - self.unit()).ln()).sqrt();
        r * (std::f64::consts::TAU * self.unit()).cos()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn draws_are_uniform_and_normal() {
        let mut rng = SplitMix64::for_run(42, 0);
        let n = 200_000;
        let u: Vec<f64> = (0..n).map(|_| rng.unit()).collect();
        assert!(u.iter().all(|x| (0.0..1.0).contains(x)));
        let mean = u.iter().sum::<f64>() / n as f64;
        assert!((mean - 0.5).abs() < 0.005, "{mean}");
        let z: Vec<f64> = (0..n).map(|_| rng.normal()).collect();
        let mean = z.iter().sum::<f64>() / n as f64;
        let var = z.iter().map(|x| (x - mean).powi(2)).sum::<f64>() / n as f64;
        assert!(
            mean.abs() < 0.01 && (var - 1.0).abs() < 0.01,
            "{mean} {var}"
        );
        // About 0.27 % beyond 3σ.
        let tail = z.iter().filter(|x| x.abs() > 3.0).count() as f64 / n as f64;
        assert!((tail - 0.0027).abs() < 0.001, "{tail}");
    }

    /// Threads change who runs each index, not what it draws or where it
    /// lands.
    #[test]
    fn run_all_keeps_order_and_draws() {
        let run = |k: usize| VariationRun {
            values: vec![SplitMix64::for_run(7, k as u64).unit()],
            measurements: vec![Ok(k as f64)],
        };
        let all = run_all(1001, run);
        let serial: Vec<_> = (0..1001).map(run).collect();
        assert_eq!(all, serial);
    }

    #[test]
    fn wilson_matches_hand_values() {
        let close = |(lo, hi): (f64, f64), (a, b): (f64, f64)| {
            assert!(
                (lo - a).abs() < 1e-12 && (hi - b).abs() < 1e-12,
                "{lo} {hi}"
            );
        };
        // p̃ = (k + z²/2)/(n + z²), half-width z·√(k(n−k)/n + z²/4)/(n + z²).
        close(
            wilson_95(99, 100),
            (0.945_513_803_821_294_6, 0.998_232_567_935_859_3),
        );
        close(
            wilson_95(99_000, 100_000),
            (0.989_364_213_963_054, 0.990_598_141_186_614_8),
        );
        // 0/n and n/n: z²/(n + z²) and n/(n + z²).
        close(wilson_95(0, 10), (0.0, 0.277_532_799_862_889_2));
        close(wilson_95(10, 10), (0.722_467_200_137_110_7, 1.0));
        assert_eq!(wilson_95(0, 0), (0.0, 1.0));
    }

    #[test]
    fn spec_spread_interval_counts_every_run() {
        let spread = SpecSpread {
            name: "v".into(),
            passed: 99,
            failed: 0,
            unmeasured: 1,
            yield_fraction: 0.99,
            worst: None,
        };
        assert_eq!(spread.yield_interval(), wilson_95(99, 100));
    }

    fn gaussian_plan(relative: f64, sigmas: f64, runs: usize) -> Vec<f64> {
        let t = Tolerance::new("r1", Parameter::Resistance, relative)
            .with_distribution(Distribution::Gaussian { sigmas });
        let config = MonteCarloConfig::new(vec![t], runs).with_seed(3);
        let plan = monte_carlo_plan(&config).unwrap();
        plan.into_iter().map(|run| run[0]).collect()
    }

    /// The draw before redrawing existed.
    fn unbounded_draw(relative: f64, sigmas: f64, run: usize) -> f64 {
        relative / sigmas * SplitMix64::for_run(3, run as u64).normal()
    }

    #[test]
    fn gaussian_redraws_only_non_positive_values() {
        // ±50 % at 1σ: about 2.3 % of plain draws reach −100 %.
        let plan = gaussian_plan(0.5, 1.0, 5000);
        assert!(plan.iter().all(|&d| d > -1.0));
        let mut redrawn = 0;
        for (k, &d) in plan.iter().enumerate() {
            let before = unbounded_draw(0.5, 1.0, k);
            if before > -1.0 {
                assert_eq!(d, before);
            } else {
                redrawn += 1;
            }
        }
        assert!(redrawn > 50, "{redrawn}");
    }

    #[test]
    fn gaussian_at_3_sigma_draws_as_before() {
        let plan = gaussian_plan(0.05, 3.0, 5000);
        for (k, &d) in plan.iter().enumerate() {
            assert_eq!(d, unbounded_draw(0.05, 3.0, k));
        }
    }

    #[test]
    fn gaussian_redraw_gives_up_at_the_nominal() {
        // σ of 0.9·10³⁰⁰: half the draws land past −100 %.
        let plan = gaussian_plan(0.9, 1e-300, 2000);
        assert!(plan.iter().all(|&d| d > -1.0));
    }

    #[test]
    fn streams_repeat_by_seed_and_run_and_differ_otherwise() {
        let first = |seed, run| SplitMix64::for_run(seed, run).next();
        assert_eq!(first(1, 5), first(1, 5));
        assert_ne!(first(1, 5), first(1, 6));
        assert_ne!(first(1, 5), first(2, 5));
    }
}
