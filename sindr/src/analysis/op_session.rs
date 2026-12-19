//! Operating points re-solved after a value change.
//!
//! A live editor sends the whole circuit again each time the user drags a
//! potentiometer or retypes a resistor. An [`OpSession`] remembers the last
//! circuit's wiring and answer: when the next one has the same parts on the
//! same nodes, it checks only the values, keeps the node map, and starts
//! Newton–Raphson from the last answer. A changed wiring (a part added,
//! removed or moved) is solved cold, as [`solve_op`](crate::solve_op).
//!
//! The matrix's sparsity pattern and symbolic LU are already kept between
//! solves on a thread with the same pattern, session or not.
//!
//! ```
//! use sindr::{Circuit, CircuitElement, OpSession};
//! use sindr::element::{Diode, Resistor, VoltageSource};
//!
//! let mut circuit = Circuit::new("0", vec![
//!     CircuitElement::VoltageSource(VoltageSource {
//!         id: "V1".into(), nodes: ["in".into(), "0".into()], voltage: 5.0, waveform: None,
//!     }),
//!     CircuitElement::Resistor(Resistor {
//!         id: "R1".into(), nodes: ["in".into(), "a".into()], resistance: 1e3,
//!     }),
//!     CircuitElement::Diode(Diode {
//!         id: "D1".into(), nodes: ["a".into(), "0".into()], temperature: 300.15, model: None,
//!     }),
//! ]);
//! let mut op = OpSession::new();
//! let before = op.solve(&circuit)?.voltage("a").unwrap();
//!
//! // The user turns R1 up: same wiring, so a warm re-solve.
//! if let CircuitElement::Resistor(r) = &mut circuit.components[1] {
//!     r.resistance = 10e3;
//! }
//! let after = op.solve(&circuit)?.voltage("a").unwrap();
//! assert!(after < before);
//! assert!((after - sindr::solve_op(&circuit)?.voltage("a").unwrap()).abs() < 1e-9);
//! # Ok::<(), sindr::SimError>(())
//! ```

use std::collections::HashMap;
use std::mem::Discriminant;

use crate::circuit::{Circuit, CircuitElement};
use crate::error::SimError;
use crate::node_map::NodeMap;
use crate::results::SimulationResult;
use crate::solver::SolverOptions;
use crate::validation::{validate_topology, validate_values};

/// Operating points of one circuit as its values change: each
/// [`solve`](Self::solve) after the first reuses what the last one set up,
/// when the wiring is the same.
///
/// The answer is [`solve_op`](crate::solve_op)'s, to within the solver's
/// tolerances. A circuit with more than one operating point (a latch, a
/// Schmitt trigger) stays on the one it was on, as a DC sweep does, where a
/// cold solve may land on another.
#[derive(Debug, Default)]
pub struct OpSession {
    options: SolverOptions,
    last: Option<Last>,
}

/// What the last solve leaves the next one.
#[derive(Debug)]
struct Last {
    wiring: Wiring,
    node_map: NodeMap,
    /// Node voltages before composite parts were folded back, the start
    /// guess for the next solve.
    voltages: HashMap<String, f64>,
}

/// A DC circuit's ground and, for each element, its kind, id, every node
/// it touches and its branch count: what the node map, validation's
/// topology checks and the matrix size depend on.
type Wiring = (
    String,
    Vec<(Discriminant<CircuitElement>, String, Vec<String>, usize)>,
);

fn wiring(dc: &Circuit) -> Wiring {
    (
        dc.ground_node.clone(),
        dc.components
            .iter()
            .map(|c| {
                (
                    std::mem::discriminant(c),
                    c.id().to_string(),
                    c.all_nodes().iter().map(|n| n.to_string()).collect(),
                    c.branch_slots(),
                )
            })
            .collect(),
    )
}

impl OpSession {
    /// A session with the default [`SolverOptions`].
    pub fn new() -> Self {
        Self::default()
    }

    /// A session solving with `options`. Their nodeset seeds the first
    /// solve and every one after a wiring change.
    ///
    /// # Errors
    ///
    /// As [`SolverOptions::validate`].
    pub fn with_options(options: SolverOptions) -> Result<Self, SimError> {
        options.validate()?;
        Ok(Self {
            options,
            last: None,
        })
    }

    /// The operating point of `circuit`, as [`solve_op`](crate::solve_op).
    ///
    /// # Errors
    ///
    /// As [`solve_op`](crate::solve_op). A warm start that fails is tried
    /// again cold before an error is returned. After an error the next
    /// solve is cold.
    pub fn solve(&mut self, circuit: &Circuit) -> Result<SimulationResult, SimError> {
        let last = self.last.take();
        let flat = crate::solver_circuit(circuit)?;
        let dc = crate::dc_equivalent(&flat);
        let wiring = wiring(&dc);
        let (node_map, mut result) = match last.filter(|l| l.wiring == wiring) {
            Some(last) => {
                validate_values(&flat)?;
                let warm = SolverOptions {
                    nodeset: last.voltages,
                    ..self.options.clone()
                };
                let result = match solve(&dc, &last.node_map, &warm) {
                    Ok(result) => result,
                    Err(_) => solve(&dc, &last.node_map, &self.options)?,
                };
                (last.node_map, result)
            }
            None => {
                validate_topology(&flat)?;
                validate_values(&flat)?;
                let node_map = NodeMap::from_circuit(&dc);
                let result = solve(&dc, &node_map, &self.options)?;
                (node_map, result)
            }
        };
        self.last = Some(Last {
            wiring,
            node_map,
            voltages: result.node_voltages.clone(),
        });
        crate::strip_secondary_windings(&mut result);
        crate::composite::fold(circuit, &mut result);
        Ok(result)
    }
}

/// The heated DC solution of `dc` on `node_map`, as
/// [`solve_dc_operating_point`](crate::solve_dc_operating_point) without
/// its validation.
fn solve(
    dc: &Circuit,
    node_map: &NodeMap,
    opts: &SolverOptions,
) -> Result<SimulationResult, SimError> {
    crate::solve_dc_heated(dc, |dc| crate::solve_dc_circuit_on(dc, node_map, opts))
}
