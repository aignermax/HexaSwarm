//! Distributed swarm software of one HexaSwarm module (REQ-SW-002..008).
//!
//! Every module runs its own [`SwarmAgent`]. Agents share nothing but radio frames. Global
//! formation planning is done by an elected coordinator; local stabilisation, docking and the
//! final safety check before a departure stay on each module (hybrid architecture). A successful
//! election is never taken as proof of physical safety: departures are re-checked locally against
//! the structural graph, and a module never releases a neighbour that has not announced departure.

pub mod agent;
pub mod coordinator;
pub mod election;
pub mod view;

pub use agent::{OwnStatus, SwarmAgent, SwarmConfig, SwarmOutputs};
