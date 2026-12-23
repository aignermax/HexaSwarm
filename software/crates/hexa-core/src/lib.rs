//! HexaSwarm domain core.
//!
//! Pure, deterministic logic shared by the flight software, the simulation and the browser app:
//! the hex lattice, module parameters, the docking state machine, the structural graph, the road
//! layout, the wheel-load model, departure eligibility and formation planning.
//! No I/O, clocks or threads live here (enforced by `tools/arch_guard.mjs`).

pub mod authority;
pub mod docking;
pub mod eligibility;
pub mod formation;
pub mod graph;
pub mod hex;
pub mod ids;
pub mod load;
pub mod params;
pub mod road;

pub use hex::{Axial, Face};
pub use ids::{ModuleId, Term};
