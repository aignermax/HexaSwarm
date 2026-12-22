//! HexaSwarm physics simulation.
//!
//! Each module is an independent rigid body lifted only by its simulated rotors; docks are
//! compliant 6-DoF springs created by the cone/latch model; the vehicle loads the decks through
//! its wheel contact forces. Module software runs outside this crate and talks to it only through
//! [`hal::SimHal`] (an implementation of `hexa_hal::ModuleHal`). Deterministic for a given seed.

pub mod aero;
pub mod config;
pub mod convert;
pub mod dock;
pub mod faults;
pub mod hal;
pub mod module;
pub mod network;
pub mod recording;
pub mod sensors;
pub mod vehicle;
pub mod world;
mod world_io;

pub use config::SimConfig;
pub use faults::Fault;
pub use hal::SimHal;
pub use world::SimWorld;

#[cfg(test)]
pub(crate) mod tests;
