//! Aerodynamic environment of the modules (low fidelity, documented assumptions):
//!
//! * Body drag `F = ½ ρ C_d A |v_rel| v_rel` with side area (height × width) for horizontal and
//!   plan area for vertical relative wind.
//! * Wind = mean + first-order Gauss–Markov gusts.
//! * Ground effect, Cheeseman–Bennett: `T_IGE / T_OGE = 1 / (1 − (R / 4z)²)`, capped at 1.25.
//! * Downwash of a module above: fully developed wake velocity `w = 2 v_i`, `v_i = √(T / 2ρA)`,
//!   spread linearly with distance below; acts as drag on the module below and reduces its
//!   rotor thrust by `(1 − w / (2 v_i,own))` clipped to ≥ 0.4 (axial descent-like inflow).
//!   This is a screening model; CFD is listed as future work in the aerodynamics report.

use nalgebra::Vector3;
use rand_chacha::ChaCha8Rng;
use rand_distr::{Distribution, Normal};

use crate::config::EnvironmentConfig;

#[derive(Clone, Debug)]
pub struct Wind {
    gust: Vector3<f64>,
}

impl Wind {
    pub fn new() -> Self {
        Self { gust: Vector3::zeros() }
    }

    pub fn step(&mut self, env: &EnvironmentConfig, dt: f64, rng: &mut ChaCha8Rng) -> Vector3<f64> {
        if env.gust_sigma > 0.0 {
            let a = dt / env.gust_time_constant;
            let s = env.gust_sigma * (2.0 * a).sqrt();
            let n = Normal::new(0.0, s).expect("positive sigma");
            let draw = Vector3::new(n.sample(rng), n.sample(rng), 0.3 * n.sample(rng));
            self.gust += -self.gust * a + draw;
        }
        env.wind + self.gust
    }
}

impl Default for Wind {
    fn default() -> Self {
        Self::new()
    }
}

/// Drag force on a module body from relative air velocity `v_rel = v_air − v_body`.
pub fn body_drag(env: &EnvironmentConfig, v_rel: Vector3<f64>, flat_to_flat: f64, height: f64) -> Vector3<f64> {
    let side = flat_to_flat * height;
    let plan = 3f64.sqrt() / 2.0 * flat_to_flat * flat_to_flat;
    let h = Vector3::new(v_rel.x, v_rel.y, 0.0);
    let v = Vector3::new(0.0, 0.0, v_rel.z);
    let q = 0.5 * env.air_density * env.module_drag_coefficient;
    h * (q * side * h.norm()) + v * (q * plan * v.norm())
}

/// Cheeseman–Bennett thrust ratio for rotor radius `r` at height `z` above ground.
pub fn ground_effect(r: f64, z: f64) -> f64 {
    if z <= r / 4.0 {
        return 1.25;
    }
    (1.0 / (1.0 - (r / (4.0 * z)).powi(2))).min(1.25)
}

/// Induced velocity at the disk for total thrust `t` over total disk area `area`.
pub fn induced_velocity(t: f64, area: f64, rho: f64) -> f64 {
    (t.max(0.0) / (2.0 * rho * area)).sqrt()
}

/// Wake velocity of a module above at horizontal offset `dh` and vertical drop `dz` (> 0 below).
pub fn wake_velocity(v_i: f64, wake_radius: f64, dh: f64, dz: f64) -> f64 {
    if dz <= 0.05 || dz > 6.0 {
        return 0.0;
    }
    let spread = wake_radius * (1.0 + 0.1 * dz);
    if dh > spread {
        return 0.0;
    }
    2.0 * v_i * (wake_radius / spread).powi(2)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ground_effect_limits() {
        assert!((ground_effect(0.076, 10.0) - 1.0).abs() < 1e-3);
        assert!(ground_effect(0.076, 0.05) > 1.1);
    }

    #[test]
    fn drag_opposes_motion_and_scales_with_square() {
        let env = EnvironmentConfig::default();
        let f1 = body_drag(&env, Vector3::new(-2.0, 0.0, 0.0), 0.5, 0.085);
        let f2 = body_drag(&env, Vector3::new(-4.0, 0.0, 0.0), 0.5, 0.085);
        assert!(f1.x < 0.0);
        assert!((f2.x / f1.x - 4.0).abs() < 1e-9);
    }

    #[test]
    fn wake_only_below_and_within_spread() {
        assert_eq!(wake_velocity(8.0, 0.29, 0.0, -0.5), 0.0);
        assert!(wake_velocity(8.0, 0.29, 0.1, 0.5) > 10.0);
        assert_eq!(wake_velocity(8.0, 0.29, 1.0, 0.5), 0.0);
    }
}
