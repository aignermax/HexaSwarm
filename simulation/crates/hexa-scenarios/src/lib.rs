//! HexaSwarm scenario runner (composition root of the simulation).
//!
//! Each scenario builds a simulated world, gives every module its own instance of the real
//! module software (`hexa-node::ModuleSoftware`) behind its own `SimHal`, runs it, measures from
//! simulation truth and checks acceptance criteria. Results are labelled "simulated".

pub mod catalog;
pub mod common;
pub mod debug;
pub mod driver;
pub mod metrics;
pub mod overlay;
pub mod params;
pub mod runner;
pub mod sampling;
pub mod setup;

pub use runner::{RunOptions, RunResult, Session, run};

/// Builds a scenario by id ("S01") with the repository parameters.
pub fn build(id: &str, p: &params::Parameters, seed: u64) -> Option<setup::Setup> {
    catalog::all().into_iter().find(|(k, _)| k.eq_ignore_ascii_case(id)).map(|(_, b)| b(p, seed))
}
