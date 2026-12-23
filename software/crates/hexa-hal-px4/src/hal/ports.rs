//! I/O ports of [`super::Px4Hal`]. Each is a small trait; the real implementations (serial or
//! UDP to PX4, GPIO/I²C dock sensors, camera/UWB, mesh radio, monotonic clock) live at the
//! composition root. In-memory versions are in [`super::fakes`].

use hexa_core::Face;
use hexa_core::docking::LatchCommand;
use hexa_hal::{DockFaceRaw, Micros, PowerMode, RelativeObservation};

/// Byte stream to PX4 (UART on the module, UDP to SITL).
pub trait ByteLink {
    /// Copy received bytes into `buf` without blocking; returns how many (0 = nothing waiting).
    fn read(&mut self, buf: &mut [u8]) -> usize;
    /// Queue bytes for sending. Best effort: a full or broken link drops them.
    fn write(&mut self, bytes: &[u8]);
}

/// Dock face sensors and latch actuators.
pub trait DockSensors {
    fn dock(&self, face: Face) -> DockFaceRaw;
    fn command_latch(&mut self, face: Face, cmd: LatchCommand);
}

/// Fiducial camera and UWB ranging: relative observations of neighbouring dock faces.
pub trait RelativeSensing {
    fn observations(&self) -> Vec<RelativeObservation>;
    /// `PowerMode::Low` switches these peripherals off.
    fn set_power_mode(&mut self, mode: PowerMode);
}

/// Swarm mesh radio.
pub trait SwarmRadio {
    fn send(&mut self, frame: &[u8]);
    fn recv(&mut self) -> Option<Vec<u8>>;
}

/// Monotonic companion clock, microseconds since boot.
pub trait Clock {
    fn now_us(&self) -> Micros;
}
