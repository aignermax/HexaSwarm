//! `FlightProfile` → PX4 parameter writes.
//!
//! | HAL field | PX4 parameter | mapping |
//! |---|---|---|
//! | `inertia_scale.x/y/z` | `MC_ROLLRATE_K`, `MC_PITCHRATE_K`, `MC_YAWRATE_K` | base K × scale |
//! | `vertical_gain_scale` | `MPC_Z_P`, `MPC_Z_VEL_P_ACC` | base gain × scale |
//! | `lateral_thrust` | none | selects the setpoint type (`setpoints::lateral_attitude_target`) |
//!
//! Parameter names are *assumed* (PX4 reference as remembered). The attitude gains
//! (`MC_ROLL_P`, `MC_YAW_P`, …) are not scaled: they set the attitude bandwidth in rad/s per
//! rad, which does not depend on inertia once the rate loop is scaled.
//! The load feed-forward has no parameter either; it travels with each position setpoint.

use hexa_hal::FlightProfile;

use super::config::{BaseGains, LinkConfig};
use crate::mavlink::{Message, ParamSet};

/// (name, value) pairs a profile sets.
pub fn profile_params(p: &FlightProfile, g: &BaseGains) -> Vec<(&'static str, f64)> {
    let mut out: Vec<(&'static str, f64)> =
        BaseGains::RATE_K.iter().zip(g.rate_k.iter().zip(p.inertia_scale.iter())).map(|(n, (k, s))| (*n, k * s)).collect();
    out.push((BaseGains::Z_P, g.z_p * p.vertical_gain_scale));
    out.push((BaseGains::Z_VEL_P, g.z_vel_p * p.vertical_gain_scale));
    out
}

pub fn param_set(cfg: &LinkConfig, name: &str, value: f64) -> Message {
    Message::ParamSet(ParamSet::real32(cfg.target_system, cfg.target_component, name, value as f32))
}

/// PARAM_SET messages for a profile.
pub fn profile_messages(p: &FlightProfile, cfg: &LinkConfig) -> Vec<Message> {
    profile_params(p, &cfg.gains).into_iter().map(|(n, v)| param_set(cfg, n, v)).collect()
}
