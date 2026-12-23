//! Outgoing messages built from HAL commands. Pure functions: HAL frames in, PX4 frames out.

use hexa_hal::{Micros, NavState};
use nalgebra::{UnitQuaternion, Vector3};

use super::config::LinkConfig;
use super::telemetry::PX4_MAIN_MODE_OFFBOARD;
use crate::frames::{attitude_enu_to_ned, enu_to_ned, flu_to_frd, yaw_enu_to_ned};
use crate::mavlink::consts::*;
use crate::mavlink::{CommandLong, Heartbeat, Message, SetAttitudeTarget, SetPositionTargetLocalNed};

/// POSITION_TARGET_TYPEMASK bit 11: ignore yaw rate. Position, velocity, acceleration and yaw
/// are all used.
pub const POSITION_TYPE_MASK: u16 = 1 << 11;
/// ATTITUDE_TARGET_TYPEMASK bits 0-2: ignore body roll, pitch and yaw rate; bit 5
/// (THRUST_BODY_SET, 32): use the 3D `thrust_body` vector instead of the scalar thrust. Bit 5
/// is from upstream common.xml and PX4's receiver as remembered (*assumed*, see README).
pub const ATTITUDE_TYPE_MASK: u8 = 0b10_0111;
/// `param2` of MAV_CMD_COMPONENT_ARM_DISARM that forces a disarm in flight. Not used: a
/// `FlightCommand::Disarm` in the air is refused by PX4 rather than dropping the module.
pub const FORCE_DISARM_MAGIC: f32 = 21196.0;

/// A position setpoint in world ENU with feed-forward terms.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PositionTarget {
    pub position: Vector3<f64>,
    pub velocity: Vector3<f64>,
    pub accel: Vector3<f64>,
    pub yaw: f64,
    /// Extra vertical thrust for carried load (N).
    pub thrust_ff: f64,
}

fn f32s(v: &Vector3<f64>) -> [f32; 3] {
    [v.x as f32, v.y as f32, v.z as f32]
}

fn time_boot_ms(now: Micros) -> u32 {
    (now / 1000) as u32
}

pub fn companion_heartbeat() -> Message {
    Message::Heartbeat(Heartbeat {
        custom_mode: 0,
        mav_type: MAV_TYPE_ONBOARD_CONTROLLER,
        autopilot: MAV_AUTOPILOT_INVALID,
        base_mode: 0,
        system_status: MAV_STATE_ACTIVE,
        mavlink_version: MAVLINK_VERSION,
    })
}

/// SET_POSITION_TARGET_LOCAL_NED. PX4 has no load feed-forward input, so `thrust_ff` is added
/// to the acceleration feed-forward as `thrust_ff / mass` upwards (*assumed* equivalent: PX4
/// adds the acceleration feed-forward to its position-loop output before the thrust mapping).
pub fn position_target(t: &PositionTarget, now: Micros, cfg: &LinkConfig) -> Message {
    let accel = t.accel + Vector3::z() * (t.thrust_ff / cfg.mass);
    Message::SetPositionTargetLocalNed(SetPositionTargetLocalNed {
        time_boot_ms: time_boot_ms(now),
        position: f32s(&enu_to_ned(&t.position)),
        velocity: f32s(&enu_to_ned(&t.velocity)),
        accel: f32s(&enu_to_ned(&accel)),
        yaw: yaw_enu_to_ned(t.yaw) as f32,
        yaw_rate: 0.0,
        type_mask: POSITION_TYPE_MASK,
        target_system: cfg.target_system,
        target_component: cfg.target_component,
        coordinate_frame: MAV_FRAME_LOCAL_NED,
    })
}

/// World force (ENU, N) the companion asks for on the fully actuated path: a PD law on position
/// and velocity plus gravity and load, with the horizontal part capped at the lateral authority.
pub fn lateral_force(t: &PositionTarget, nav: &NavState, cfg: &LinkConfig) -> Vector3<f64> {
    let l = &cfg.lateral;
    let a = t.accel + (t.position - nav.position) * l.kp + (t.velocity - nav.velocity) * l.kd;
    let mut f = a * cfg.mass + Vector3::z() * (cfg.mass * cfg.gravity + t.thrust_ff);
    let h = f.xy().norm();
    if h > l.authority {
        let s = l.authority / h;
        f.x *= s;
        f.y *= s;
    }
    f
}

/// SET_ATTITUDE_TARGET for the fully actuated path (ADR-0009): a level attitude at the target
/// yaw and the force as a body thrust vector normalised by the module's maximum thrust.
/// *Assumed, untested on PX4*: it needs an airframe with canted-rotor axes in
/// `CA_ROTORn_AX/AY/AZ` and a PX4 build that reads `thrust_body` in offboard attitude mode.
pub fn lateral_attitude_target(t: &PositionTarget, nav: &NavState, now: Micros, cfg: &LinkConfig) -> Message {
    let level = UnitQuaternion::from_euler_angles(0.0, 0.0, t.yaw);
    let force_body_flu = level.inverse() * lateral_force(t, nav, cfg);
    let thrust_frd = flu_to_frd(&(force_body_flu / cfg.thrust_max_total)).map(|c| c.clamp(-1.0, 1.0));
    let q = attitude_enu_to_ned(&level);
    Message::SetAttitudeTarget(SetAttitudeTarget {
        time_boot_ms: time_boot_ms(now),
        q: [q.w as f32, q.i as f32, q.j as f32, q.k as f32],
        body_rates: [0.0; 3],
        thrust: thrust_frd.norm().min(1.0) as f32,
        target_system: cfg.target_system,
        target_component: cfg.target_component,
        type_mask: ATTITUDE_TYPE_MASK,
        thrust_body: f32s(&thrust_frd),
    })
}

fn command(cfg: &LinkConfig, command: u16, params: [f32; 7]) -> Message {
    Message::CommandLong(CommandLong {
        params,
        command,
        target_system: cfg.target_system,
        target_component: cfg.target_component,
        confirmation: 0,
    })
}

/// MAV_CMD_DO_SET_MODE to PX4 offboard: base mode "custom mode enabled", main mode 6.
pub fn set_mode_offboard(cfg: &LinkConfig) -> Message {
    let params = [f32::from(MAV_MODE_FLAG_CUSTOM_MODE_ENABLED), f32::from(PX4_MAIN_MODE_OFFBOARD), 0.0, 0.0, 0.0, 0.0, 0.0];
    command(cfg, MAV_CMD_DO_SET_MODE, params)
}

/// MAV_CMD_COMPONENT_ARM_DISARM, never forced.
pub fn arm(cfg: &LinkConfig, armed: bool) -> Message {
    command(cfg, MAV_CMD_COMPONENT_ARM_DISARM, [if armed { 1.0 } else { 0.0 }, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
}

/// MAV_CMD_NAV_LAND at the current position (NaN yaw, latitude, longitude, altitude).
pub fn land(cfg: &LinkConfig) -> Message {
    command(cfg, MAV_CMD_NAV_LAND, [0.0, 0.0, 0.0, f32::NAN, f32::NAN, f32::NAN, f32::NAN])
}
