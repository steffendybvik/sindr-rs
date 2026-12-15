//! The analyses and what reads their results. Each module is re-exported at
//! the crate root, so its public path stays `sindr::<module>`.

pub mod ac_analysis;
pub mod dc_sweep;
pub mod fourier;
pub mod loop_gain;
pub mod measure;
pub mod noise;
pub mod op_session;
pub mod pole_zero;
pub mod sensitivity;
pub mod session;
pub mod solver;
pub mod temp_sweep;
pub mod transfer_function;
pub mod variation;
