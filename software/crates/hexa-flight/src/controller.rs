//! Cascaded multirotor controller, structured like PX4's `mc_pos_control` → `mc_att_control`
//! → `mc_rate_control` → control allocation.

use hexa_core::params::ModuleParams;
use hexa_hal::{FlightCommand, FlightProfile, NavState};
use nalgebra::{Matrix3, Rotation3, UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};

use crate::allocation::{Allocation, Allocator, Wrench};

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Gains {
    pub pos_p: Vector3<f64>,
    pub vel_p: Vector3<f64>,
    pub vel_i: Vector3<f64>,
    pub vel_i_limit: f64,
    pub att_p: Vector3<f64>,
    pub rate_p: Vector3<f64>,
    pub rate_i: Vector3<f64>,
    pub rate_d: Vector3<f64>,
    pub max_tilt: f64,
    pub max_speed_xy: f64,
    pub max_speed_z: f64,
    pub max_accel: f64,
}

impl Default for Gains {
    /// Gains for a single HX-500 module; chosen for ≈ 2 Hz position and ≈ 6 Hz attitude bandwidth,
    /// well below the 4 Hz motor lag pole (τ = 0.04 s) only on the outer loops.
    fn default() -> Self {
        Self {
            pos_p: Vector3::new(1.4, 1.4, 1.8),
            vel_p: Vector3::new(2.8, 2.8, 4.0),
            vel_i: Vector3::new(0.8, 0.8, 2.0),
            vel_i_limit: 4.0,
            att_p: Vector3::new(7.0, 7.0, 3.0),
            rate_p: Vector3::new(14.0, 14.0, 6.0),
            rate_i: Vector3::new(4.0, 4.0, 1.0),
            rate_d: Vector3::new(0.25, 0.25, 0.0),
            max_tilt: 30f64.to_radians(),
            max_speed_xy: 3.0,
            max_speed_z: 1.5,
            max_accel: 6.0,
        }
    }
}

#[derive(Clone, Debug)]
pub struct FlightController {
    gains: Gains,
    mass: f64,
    gravity: f64,
    inertia: Matrix3<f64>,
    /// Inertia the attitude loops act on: the module's own, or its share of a docked structure.
    effective_inertia: Matrix3<f64>,
    /// Upper vertical integrator limit (m/s²): the thrust the module can spare for an unknown
    /// load while keeping 30 % of its thrust for attitude control. Downwards the ordinary
    /// `vel_i_limit` applies: an unloaded module never needs to cancel much of its own lift.
    vel_i_limit_z: f64,
    allocator: Allocator,
    vel_int: Vector3<f64>,
    rate_int: Vector3<f64>,
    prev_rate_err: Vector3<f64>,
    land_hold: Option<Vector3<f64>>,
    /// Multiple of the vertical position and velocity gains (docked modules hold height stiffer).
    vertical_gain_scale: f64,
    /// Stay level and push sideways with the canted rotors (`FlightProfile::lateral_thrust`).
    lateral_thrust: bool,
    /// Sideways force the rotors can hold level in every direction at hover (N); 0 without cant.
    lateral_max: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FlightOutput {
    pub allocation: Allocation,
    pub attitude_setpoint: UnitQuaternion<f64>,
    pub collective: f64,
}

impl FlightController {
    pub fn new(p: &ModuleParams, gains: Gains) -> Self {
        Self {
            gains,
            mass: p.mass,
            gravity: p.gravity,
            inertia: p.inertia,
            effective_inertia: p.inertia,
            vel_i_limit_z: (p.spare_thrust(0.3) / p.mass).max(0.0),
            allocator: Allocator::new(p),
            lateral_thrust: false,
            lateral_max: Allocator::new(p).lateral_authority(p.mass * p.gravity),
            vel_int: Vector3::zeros(),
            rate_int: Vector3::zeros(),
            prev_rate_err: Vector3::zeros(),
            land_hold: None,
            vertical_gain_scale: 1.0,
        }
    }

    pub fn set_failed_rotors(&mut self, failed: [bool; 6]) {
        if failed == self.allocator.failed() {
            return;
        }
        self.allocator.set_failed(failed);
        // Five rotors cannot push sideways level: the module goes back to tilting (ADR-0009).
        self.lateral_max = self.allocator.lateral_authority(self.mass * self.gravity);
    }

    /// Schedules the attitude loops for a plant `scale` times the module's own inertia.
    pub fn set_inertia_scale(&mut self, scale: Vector3<f64>) {
        self.effective_inertia = Matrix3::from_diagonal(&scale) * self.inertia;
    }

    pub fn set_vertical_gain_scale(&mut self, scale: f64) {
        self.vertical_gain_scale = scale;
    }

    /// Applies a gain schedule. Leaving a structure (back to `FlightProfile::FREE`) clears the
    /// horizontal velocity integrator: while docked it has wound up against the structure's
    /// offset from the module's slot, and a free module would fly that offset back into its
    /// neighbours.
    pub fn set_profile(&mut self, p: &FlightProfile) {
        let was_free = self.vertical_gain_scale == FlightProfile::FREE.vertical_gain_scale
            && self.effective_inertia == self.inertia
            && !self.lateral_thrust;
        let leaving = *p == FlightProfile::FREE && !was_free;
        if leaving {
            self.vel_int.x = 0.0;
            self.vel_int.y = 0.0;
        }
        self.set_inertia_scale(p.inertia_scale);
        self.set_vertical_gain_scale(p.vertical_gain_scale);
        self.lateral_thrust = p.lateral_thrust;
    }

    /// Sideways force (N) the module can hold level in every direction at hover.
    pub fn lateral_authority(&self) -> f64 {
        self.lateral_max
    }

    pub fn reset(&mut self) {
        self.vel_int = Vector3::zeros();
        self.rate_int = Vector3::zeros();
        self.prev_rate_err = Vector3::zeros();
        self.land_hold = None;
    }

    pub fn update(&mut self, cmd: &FlightCommand, nav: &NavState, dt: f64) -> FlightOutput {
        let g = &self.gains;
        let (pos_sp, vel_ff, acc_ff, yaw, thrust_ff, mode_land) = match *cmd {
            FlightCommand::Disarm => {
                self.reset();
                return FlightOutput {
                    allocation: self.allocator.allocate(Wrench::vertical(0.0, Vector3::zeros())),
                    attitude_setpoint: nav.attitude,
                    collective: 0.0,
                };
            }
            FlightCommand::Position { position, velocity, accel, yaw, thrust_ff } => {
                self.land_hold = None;
                (position, velocity, accel, yaw, thrust_ff, None)
            }
            FlightCommand::Land { descent_rate } => {
                let hold = *self.land_hold.get_or_insert(nav.position);
                let yaw = nav.attitude.euler_angles().2;
                (hold, Vector3::zeros(), Vector3::zeros(), yaw, 0.0, Some(descent_rate))
            }
        };

        let mut gains = *g;
        gains.pos_p.z *= self.vertical_gain_scale;
        gains.vel_p.z *= self.vertical_gain_scale;
        let g = &gains;

        // Position → velocity setpoint.
        let mut vel_sp = g.pos_p.component_mul(&(pos_sp - nav.position)) + vel_ff;
        if let Some(rate) = mode_land {
            vel_sp.z = -rate.abs();
        }
        let xy = vel_sp.xy();
        if xy.norm() > g.max_speed_xy {
            let s = g.max_speed_xy / xy.norm();
            vel_sp.x *= s;
            vel_sp.y *= s;
        }
        vel_sp.z = vel_sp.z.clamp(-g.max_speed_z, g.max_speed_z);

        // Velocity → acceleration setpoint (PI with anti-windup clamp).
        let vel_err = vel_sp - nav.velocity;
        self.vel_int += g.vel_i.component_mul(&vel_err) * dt;
        let lateral = self.lateral_thrust && self.lateral_max > 0.0;
        // Pushing level, the integrator may only wind up to what the rotors can push.
        let lim_xy = if lateral { g.vel_i_limit.min(self.lateral_max / self.mass) } else { g.vel_i_limit };
        let up = self.vel_i_limit_z;
        self.vel_int =
            Vector3::new(self.vel_int.x.clamp(-lim_xy, lim_xy), self.vel_int.y.clamp(-lim_xy, lim_xy), self.vel_int.z.clamp(-lim_xy, up));
        let mut acc_sp = g.vel_p.component_mul(&vel_err) + self.vel_int + acc_ff;
        let h = acc_sp.xy();
        if h.norm() > g.max_accel {
            let s = g.max_accel / h.norm();
            acc_sp.x *= s;
            acc_sp.y *= s;
        }

        // Thrust vector. Canted rotors push sideways up to `lateral_max` while level. A docked
        // module (`lateral`) does nothing else; a free one tilts for the rest. That keeps small
        // corrections, such as the last centimetres of a docking approach, free of attitude lag.
        let mut f = (acc_sp + Vector3::new(0.0, 0.0, self.gravity)) * self.mass + Vector3::new(0.0, 0.0, thrust_ff);
        f.z = f.z.max(0.1 * self.mass * self.gravity);
        let max_h = if lateral { self.lateral_max } else { f.z * g.max_tilt.tan() + self.lateral_max };
        if f.xy().norm() > max_h {
            let s = max_h / f.xy().norm();
            f.x *= s;
            f.y *= s;
        }
        let h = f.xy();
        let push = if h.norm() > self.lateral_max { h * (self.lateral_max / h.norm()) } else { h };
        let tilt = f - Vector3::new(push.x, push.y, 0.0);
        let att_sp = attitude_from_thrust(&tilt, yaw);
        let force_body = if self.lateral_max > 0.0 {
            let mut fb = nav.attitude.inverse() * f;
            fb.z = fb.z.max(0.0);
            fb
        } else {
            Vector3::new(0.0, 0.0, f.dot(&(nav.attitude * Vector3::z())).max(0.0))
        };
        let collective = force_body.z;

        // Attitude → rate setpoint (quaternion error, body frame).
        let q_err = nav.attitude.inverse() * att_sp;
        let sign = if q_err.w >= 0.0 { 1.0 } else { -1.0 };
        let rate_sp = g.att_p.component_mul(&(q_err.imag() * 2.0 * sign));

        // Rate → torque (PID + gyroscopic compensation).
        let rate_err = rate_sp - nav.angular_rate;
        self.rate_int += g.rate_i.component_mul(&rate_err) * dt;
        self.rate_int = self.rate_int.map(|v| v.clamp(-3.0, 3.0));
        let d = (rate_err - self.prev_rate_err) / dt.max(1e-6);
        self.prev_rate_err = rate_err;
        let alpha = g.rate_p.component_mul(&rate_err) + self.rate_int + g.rate_d.component_mul(&d);
        let w = nav.angular_rate;
        let torque = self.effective_inertia * alpha + w.cross(&(self.inertia * w));

        let allocation = self.allocator.allocate(Wrench::new(force_body, torque));
        FlightOutput { allocation, attitude_setpoint: att_sp, collective }
    }
}

/// Attitude whose body z axis points along `f` with heading `yaw`.
pub fn attitude_from_thrust(f: &Vector3<f64>, yaw: f64) -> UnitQuaternion<f64> {
    let z = f.normalize();
    let x_c = Vector3::new(yaw.cos(), yaw.sin(), 0.0);
    let y = z.cross(&x_c).normalize();
    let x = y.cross(&z);
    UnitQuaternion::from_rotation_matrix(&Rotation3::from_matrix_unchecked(Matrix3::from_columns(&[x, y, z])))
}
