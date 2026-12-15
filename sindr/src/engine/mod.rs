//! The solver's internals: matrix assembly and solve, Newton–Raphson,
//! device stamping, time integration and the transient loop. Nothing here
//! is public API; `lib.rs` brings each module back in at the crate root
//! (`crate::mna`, `crate::transient`, …).

pub(crate) mod battery_state;
pub(crate) mod csv;
pub(crate) mod device_params;
pub(crate) mod integration;
// Public only through the unstable `internals` feature's re-export.
#[cfg(test)]
pub(crate) mod conformance_tests;
pub mod mna;
pub(crate) mod newton_raphson;
pub(crate) mod node_map;
pub(crate) mod op_amp;
pub(crate) mod stamp;
#[cfg(test)]
mod stamp_jacobian_tests;
pub(crate) mod thermal;
pub(crate) mod transient;
