//! Hardware abstraction layer (REQ-SW-001).
//!
//! The module's companion software sees the world only through [`ModuleHal`]. Three
//! implementations exist or are planned:
//!
//! | Implementation | Where | Backed by |
//! |---|---|---|
//! | `hexa-sim::SimHal` | SIL, browser app | physics simulation with sensor noise, latency, quantisation |
//! | `hexa-node` lock-step UDP client | SIL with one OS process per module, HIL | simulation server over UDP |
//! | `hexa-hal-px4::Px4Hal` | Raspberry Pi CM5 on the module | PX4 over MAVLink v2 (offboard setpoints, telemetry, PARAM_SET); dock sensors, relative sensing and mesh radio through port traits. Tested against pymavlink vectors and a fake PX4 only, never against PX4 |
//!
//! Conventions: world frame ENU (x east, y north, z up), body frame FLU with the axes of
//! `engineering/cad` (z up, face 0 normal along +x). SI units. Time in microseconds since boot.

use hexa_core::docking::LatchCommand;
use hexa_core::{Face, ModuleId};
use nalgebra::{UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};

pub type Micros = u64;

/// Fused navigation solution (on hardware: PX4 EKF2 `vehicle_local_position` + attitude).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct NavState {
    pub t_us: Micros,
    pub position: Vector3<f64>,
    pub velocity: Vector3<f64>,
    /// Body-to-world rotation.
    pub attitude: UnitQuaternion<f64>,
    /// Body rates (rad/s).
    pub angular_rate: Vector3<f64>,
    pub valid: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct ImuSample {
    pub t_us: Micros,
    /// Specific force in the body frame (m/s²).
    pub accel: Vector3<f64>,
    pub gyro: Vector3<f64>,
}

/// A neighbouring module's dock face seen by the fiducial camera / UWB from one of our faces.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct RelativeObservation {
    pub face: Face,
    pub partner: ModuleId,
    pub partner_face: Face,
    /// Partner face centre minus our face centre, in our body frame (m).
    pub offset: Vector3<f64>,
    /// Yaw of the partner relative to perfect alignment (rad).
    pub yaw_error: f64,
    /// Tilt of the partner relative to us (rad).
    pub tilt_error: f64,
}

/// Raw dock face sensors: end-stop switch, latch Hall sensor, load cell.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct DockFaceRaw {
    pub seated: bool,
    pub latch_closed: bool,
    /// Force transmitted through the dock, body frame (N).
    pub force: Vector3<f64>,
    pub moment: Vector3<f64>,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct BatteryTelemetry {
    pub voltage: f64,
    pub current: f64,
    /// Energy left in the pack, including the reserve (J).
    pub energy_remaining: f64,
    /// Usable energy above the reserve as a fraction of usable energy, 0..1.
    pub energy_fraction: f64,
    pub temperature: f64,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct MotorTelemetry {
    /// Thrust estimate per rotor from ESC telemetry (N).
    pub thrust: [f64; 6],
    /// Rotor flagged as failed by the ESC or by thrust-vs-command monitoring.
    pub failed: [bool; 6],
}

/// Command to the flight controller.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum FlightCommand {
    /// Disarmed, motors stopped.
    Disarm,
    /// Track a position (offboard position setpoint with feed-forward terms).
    Position {
        position: Vector3<f64>,
        velocity: Vector3<f64>,
        accel: Vector3<f64>,
        yaw: f64,
        /// Extra vertical thrust expected from carried load (N).
        thrust_ff: f64,
    },
    /// Descend vertically at the given rate, holding the horizontal position.
    Land { descent_rate: f64 },
}

/// Plant the flight controller's attitude loops are tuned for. On PX4 (`hexa-hal-px4`) this maps to a parameter
/// set (the rate-loop gains MC_ROLLRATE_K, MC_PITCHRATE_K, MC_YAWRATE_K scaled by `inertia_scale`;
/// names *assumed*), written over MAVLink PARAM_SET when the module docks or undocks.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct FlightProfile {
    /// Effective inertia about body x, y, z as a multiple of the free module's inertia: the
    /// module's share of the structure it is docked in.
    pub inertia_scale: Vector3<f64>,
    /// Multiple of the free module's vertical position and velocity gains (MPC_Z_P, MPC_Z_VEL_P_ACC
    /// on PX4). A docked deck turns every height error into a tilt, and a tilt of a rigid deck
    /// is a sideways acceleration of the whole structure (a = g·tan θ), so docked modules hold
    /// their height stiffer than a free one needs to.
    pub vertical_gain_scale: f64,
    /// Hold the attitude level and push sideways with the canted rotors, instead of tilting
    /// (ADR-0009). A docked module cannot tilt without tilting the whole deck, so docked
    /// modules use this. On PX4 this needs a fully actuated allocation (rotor axes in
    /// CA_ROTORn_AX/AY/AZ) and a lateral thrust setpoint; *assumed*, not yet tried on PX4.
    pub lateral_thrust: bool,
}

impl FlightProfile {
    pub const FREE: Self = Self { inertia_scale: Vector3::new(1.0, 1.0, 1.0), vertical_gain_scale: 1.0, lateral_thrust: false };
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum PowerMode {
    Normal,
    /// Non-flight peripherals off (camera, UWB) to save energy while landed.
    Low,
}

pub trait ModuleHal {
    fn id(&self) -> ModuleId;
    fn now_us(&self) -> Micros;
    fn nav(&self) -> NavState;
    fn imu(&self) -> ImuSample;
    fn relative(&self) -> Vec<RelativeObservation>;
    fn dock(&self, face: Face) -> DockFaceRaw;
    fn battery(&self) -> BatteryTelemetry;
    fn motors(&self) -> MotorTelemetry;

    fn command_flight(&mut self, cmd: FlightCommand);
    fn command_latch(&mut self, face: Face, cmd: LatchCommand);
    fn set_power_mode(&mut self, mode: PowerMode);
    fn set_flight_profile(&mut self, profile: FlightProfile);

    /// Broadcast one frame on the swarm radio. Best effort: frames may be lost or delayed.
    fn send(&mut self, frame: &[u8]);
    /// Next received frame, if any.
    fn recv(&mut self) -> Option<Vec<u8>>;
}
