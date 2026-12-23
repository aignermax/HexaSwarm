//! `ModuleHal` for the HX-500 companion computer (Raspberry Pi CM5) talking MAVLink v2 to PX4
//! on the Pixhawk 6C Mini (ADR-0002).
//!
//! | Module | Responsibility | I/O |
//! |---|---|---|
//! | [`frames`] | ENU/FLU (HAL) ↔ NED/FRD (PX4) for vectors, attitudes and yaw | none |
//! | [`mavlink`] | v2 framing, CRC, streaming parser, ten message types | none |
//! | [`link`] | [`link::Px4Link`]: telemetry, offboard handshake, setpoints, parameters, failsafe | none |
//! | [`hal`] | [`hal::Px4Hal`]: moves bytes between ports, codec and link | through port traits only |
//!
//! Nothing here has run against PX4 yet: codec and frames are checked against pymavlink and
//! geometry, the link against a fake PX4 in `tests/loopback.rs`. See `README.md`.

pub mod frames;
pub mod hal;
pub mod link;
pub mod mavlink;

pub use hal::{Ports, Px4Hal};
pub use link::{LinkConfig, LinkStatus, Px4Link};
