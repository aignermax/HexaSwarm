//! Controller of one HexaSwarm module above the flight controller: executes the task the swarm
//! assigned (join, hold, recycle, exchange, emergency), plans paths around the formation and
//! runs a docking state machine per face. Low-level stabilisation stays in the flight
//! controller (PX4 on hardware, `hexa-flight` in simulation) behind `hexa-hal`.

pub mod controller;
pub mod faces;
pub mod insertion;
pub mod path;
pub mod platform;

pub use controller::{Directive, DroneConfig, DroneController, DroneReport, Stage};
