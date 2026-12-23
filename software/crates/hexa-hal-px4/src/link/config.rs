//! Configuration of the PX4 link. Every default is *assumed* unless stated otherwise; none has
//! been checked against a running PX4.

use hexa_core::params::ModuleParams;
use hexa_hal::Micros;

/// PX4 parameter names the link writes, and the values a free module uses.
///
/// Names are from the PX4 parameter reference as remembered (*assumed*, to be checked against
/// the firmware version flown: `MPC_Z_VEL_P_ACC` was `MPC_Z_VEL_P` before PX4 1.11).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BaseGains {
    /// Overall rate-controller gain per axis (`MC_ROLLRATE_K`, `MC_PITCHRATE_K`, `MC_YAWRATE_K`).
    /// PX4 multiplies P, I and D of the rate loop by K, so scaling K by the inertia scale keeps
    /// the closed-loop rate bandwidth of a module that carries part of a larger structure.
    pub rate_k: [f64; 3],
    /// Vertical position gain `MPC_Z_P` (1/s).
    pub z_p: f64,
    /// Vertical velocity gain `MPC_Z_VEL_P_ACC` ((m/s²)/(m/s)).
    pub z_vel_p: f64,
}

impl BaseGains {
    pub const RATE_K: [&'static str; 3] = ["MC_ROLLRATE_K", "MC_PITCHRATE_K", "MC_YAWRATE_K"];
    pub const Z_P: &'static str = "MPC_Z_P";
    pub const Z_VEL_P: &'static str = "MPC_Z_VEL_P_ACC";
    /// Descent speed of PX4's land mode (m/s), written from `FlightCommand::Land`.
    pub const LAND_SPEED: &'static str = "MPC_LAND_SPEED";
}

impl Default for BaseGains {
    /// PX4 defaults as remembered (*assumed*); the HX-500 airframe needs its own tuning.
    fn default() -> Self {
        Self { rate_k: [1.0, 1.0, 1.0], z_p: 1.0, z_vel_p: 4.0 }
    }
}

/// The fully actuated lateral path (ADR-0009): level attitude plus a body thrust vector.
/// *Assumed, untested on PX4.* Off by default.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LateralConfig {
    /// Send SET_ATTITUDE_TARGET with `thrust_body` while `FlightProfile::lateral_thrust` is set.
    /// When false, a lateral-thrust profile still flies on position setpoints (PX4 tilts).
    pub enabled: bool,
    /// Position and velocity gains of the companion-side force law (1/s², 1/s).
    pub kp: f64,
    pub kd: f64,
    /// Largest horizontal force the canted rotors can make while level (N). ADR-0009 gives
    /// 2.62 N for the HX-500 at 3.52 kg (*calculated*).
    pub authority: f64,
}

impl Default for LateralConfig {
    fn default() -> Self {
        Self { enabled: false, kp: 4.0, kd: 3.0, authority: 2.62 }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LinkConfig {
    /// PX4's system and component id.
    pub target_system: u8,
    pub target_component: u8,
    /// Companion heartbeat period. PX4 treats the onboard link as lost after a few seconds.
    pub heartbeat_period: Micros,
    /// Offboard setpoint period. PX4 needs at least 2 Hz and leaves offboard after `COM_OF_LOSS_T` (default 1 s) without one; 20 Hz here.
    pub setpoint_period: Micros,
    /// Setpoints streamed before the offboard switch is requested (PX4 refuses the switch
    /// without a live setpoint stream).
    pub prestream_setpoints: u32,
    /// Retry period of mode, arm, land and disarm requests until the heartbeat confirms them.
    pub command_retry: Micros,
    /// Failsafe: `NavState.valid` is false when attitude or position is older than this.
    pub stream_timeout: Micros,
    /// Failsafe: PX4 counts as gone when its heartbeat is older than this.
    pub heartbeat_timeout: Micros,
    pub mass: f64,
    pub gravity: f64,
    pub thrust_max_total: f64,
    /// Energy of a full pack (J), used with PX4's state of charge.
    pub pack_energy: f64,
    pub reserve_fraction: f64,
    /// Per-rotor thrust model from ESC rpm: T = thrust_max · (rpm / rpm_at_thrust_max)².
    pub rotor_thrust_max: f64,
    /// *Assumed* placeholder until the propulsion test stand measures it.
    pub rpm_at_thrust_max: f64,
    /// An armed rotor slower than this is flagged as failed.
    pub failed_rpm: f64,
    pub gains: BaseGains,
    pub lateral: LateralConfig,
}

impl LinkConfig {
    /// Defaults with mass, thrust and battery taken from the module parameters.
    pub fn for_module(p: &ModuleParams) -> Self {
        Self {
            target_system: 1,
            target_component: 1,
            heartbeat_period: 1_000_000,
            setpoint_period: 50_000,
            prestream_setpoints: 10,
            command_retry: 500_000,
            stream_timeout: 300_000,
            heartbeat_timeout: 2_000_000,
            mass: p.mass,
            gravity: p.gravity,
            thrust_max_total: p.thrust_max_total(),
            pack_energy: p.battery.usable_energy_j,
            reserve_fraction: p.battery.reserve_fraction,
            rotor_thrust_max: p.rotor.thrust_max,
            rpm_at_thrust_max: 24_000.0,
            failed_rpm: 300.0,
            gains: BaseGains::default(),
            lateral: LateralConfig::default(),
        }
    }
}
