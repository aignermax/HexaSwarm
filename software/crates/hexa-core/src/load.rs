//! Vehicle wheel-load model: where the wheels stand and how much each carries.

use std::collections::{BTreeMap, BTreeSet};

use nalgebra::Vector3;
use serde::{Deserialize, Serialize};

use crate::hex::Axial;
use crate::road::RoadFrame;

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct VehicleParams {
    pub mass: f64,
    pub wheelbase: f64,
    pub track: f64,
    pub cg_height: f64,
    /// Longitudinal distance from the rear axle to the centre of gravity (m).
    pub cg_from_rear: f64,
}

/// Vehicle state as broadcast by its transponder (or estimated by the swarm).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct VehicleState {
    /// Centre of gravity projected to deck level, world frame (m).
    pub position: Vector3<f64>,
    pub yaw: f64,
    /// Forward speed (m/s).
    pub speed: f64,
    /// Longitudinal acceleration (m/s²), positive forward.
    pub accel: f64,
    /// Yaw rate (rad/s).
    pub yaw_rate: f64,
}

impl VehicleState {
    /// State `dt` seconds later at constant speed and yaw rate (dead reckoning).
    pub fn predict(&self, dt: f64) -> Self {
        let mid_yaw = self.yaw + self.yaw_rate * dt / 2.0;
        let d = self.speed * dt;
        Self { position: self.position + Vector3::new(mid_yaw.cos(), mid_yaw.sin(), 0.0) * d, yaw: self.yaw + self.yaw_rate * dt, ..*self }
    }
}

/// Wheel order: front-left, front-right, rear-left, rear-right.
pub const WHEELS: [&str; 4] = ["FL", "FR", "RL", "RR"];

impl VehicleParams {
    /// Wheel contact points in the world for a vehicle state.
    pub fn wheel_positions(&self, s: &VehicleState) -> [Vector3<f64>; 4] {
        let (sn, cs) = s.yaw.sin_cos();
        let fwd = Vector3::new(cs, sn, 0.0);
        let left = Vector3::new(-sn, cs, 0.0);
        let a = self.wheelbase - self.cg_from_rear; // CG to front axle
        let b = self.cg_from_rear;
        let h = self.track / 2.0;
        [s.position + fwd * a + left * h, s.position + fwd * a - left * h, s.position - fwd * b + left * h, s.position - fwd * b - left * h]
    }

    /// Quasi-static wheel loads (N) including longitudinal and lateral load transfer.
    pub fn wheel_loads(&self, s: &VehicleState, g: f64) -> [f64; 4] {
        let w = self.mass * g;
        let l = self.wheelbase;
        let a = l - self.cg_from_rear;
        let b = self.cg_from_rear;
        let long = self.mass * s.accel * self.cg_height / l;
        let front = w * b / l - long;
        let rear = w * a / l + long;
        let lat_accel = s.speed * s.yaw_rate; // centripetal, positive = turning left
        let lat = self.mass * lat_accel * self.cg_height / self.track; // moves load to the right
        let split = |axle: f64, share: f64| ((axle / 2.0 - lat * share).max(0.0), (axle / 2.0 + lat * share).max(0.0));
        let (fl, fr) = split(front, b / l);
        let (rl, rr) = split(rear, a / l);
        [fl, fr, rl, rr]
    }

    /// Wheel load summed per lattice cell.
    pub fn loads_by_cell(&self, s: &VehicleState, frame: &RoadFrame, g: f64) -> BTreeMap<Axial, f64> {
        let mut out = BTreeMap::new();
        for (p, f) in self.wheel_positions(s).iter().zip(self.wheel_loads(s, g)) {
            *out.entry(frame.cell_at(p)).or_insert(0.0) += f;
        }
        out
    }

    /// Cells a wheel touches now or within `horizon` seconds at the current speed and yaw rate,
    /// including any cell within `margin` metres of a wheel path point.
    pub fn wheel_cells(&self, s: &VehicleState, frame: &RoadFrame, horizon: f64, margin: f64) -> BTreeSet<Axial> {
        let mut out = BTreeSet::new();
        let steps = 20;
        for k in 0..=steps {
            let t = horizon * f64::from(k) / f64::from(steps);
            let yaw = s.yaw + s.yaw_rate * t;
            let mid_yaw = s.yaw + s.yaw_rate * t / 2.0;
            // Signed: a reversing vehicle looks ahead behind it.
            let dist = s.speed * t;
            let pos = s.position + Vector3::new(mid_yaw.cos(), mid_yaw.sin(), 0.0) * dist;
            let st = VehicleState { position: pos, yaw, ..*s };
            for p in self.wheel_positions(&st) {
                for (dx, dy) in [(0.0, 0.0), (margin, 0.0), (-margin, 0.0), (0.0, margin), (0.0, -margin)] {
                    out.insert(frame.cell_at(&(p + Vector3::new(dx, dy, 0.0))));
                }
            }
        }
        out
    }
}

/// How long (s) a vehicle state is dead-reckoned before the load share starts to fade.
pub const DEAD_RECKON: f64 = 3.0;
/// Time constant (s) with which a load share nobody can confirm fades out.
pub const LOAD_FADE: f64 = 1.5;
/// Age (s) up to which a share broadcast by the coordinator is used.
pub const SHARE_FRESH: f64 = 0.5;

/// What a module knows about the wheel load on it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum LoadEvidence {
    /// A vehicle state `age` s old: the module's share at that state dead-reckoned to now.
    Vehicle {
        age: f64,
        predicted: f64,
    },
    /// No vehicle state of its own; the coordinator's share, `age` s old.
    Coordinator {
        age: f64,
        share: f64,
    },
    None,
}

/// Feed-forward thrust (N) for the wheel load a module carries, and whether it is confirmed
/// (`true`) or only the fading `last` value (`last_age` s old).
///
/// While dead-reckoning, the vehicle is assumed to keep its speed and yaw rate. After
/// `DEAD_RECKON` nothing confirms the load any more and the last value fades out for good: a
/// coordinator share alone cannot revive it, since it rests on the same stale state.
///
/// Known gap: a vehicle that brakes on a module whose radio is dead is predicted to drive on,
/// so that module drops its share and relies on its height integrator. Keeping the share
/// instead ("fail toward carrying") was measured in S14 and is worse: the silent module lifts a
/// deck the wheel has already left by 9 cm, saturates its rotors and tips the vehicle off. Only
/// a measured face load can tell the two cases apart (issue #4).
pub fn feed_forward(evidence: LoadEvidence, last: f64, last_age: f64) -> (f64, bool) {
    match evidence {
        LoadEvidence::Vehicle { age, predicted } if age <= DEAD_RECKON => (predicted, true),
        LoadEvidence::Coordinator { age, share } if age <= SHARE_FRESH => (share, true),
        _ => (last * (-last_age / LOAD_FADE).exp(), false),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn car() -> VehicleParams {
        VehicleParams { mass: 2.5, wheelbase: 0.26, track: 0.2, cg_height: 0.06, cg_from_rear: 0.13 }
    }

    fn at(x: f64) -> VehicleState {
        VehicleState { position: Vector3::new(x, 0.2, 0.0), yaw: 0.0, speed: 0.0, accel: 0.0, yaw_rate: 0.0 }
    }

    #[test]
    fn a_dead_reckoned_vehicle_moves_the_load_on() {
        // The prediction has moved the car one module on: this module no longer carries.
        let (ff, ok) = feed_forward(LoadEvidence::Vehicle { age: 2.0, predicted: 0.0 }, 12.0, 0.0);
        assert_eq!((ff, ok), (0.0, true));
    }

    #[test]
    fn silence_beyond_dead_reckoning_fades_even_with_coordinator_shares() {
        let stale = LoadEvidence::Vehicle { age: DEAD_RECKON + 0.1, predicted: 12.0 };
        let (ff, ok) = feed_forward(stale, 12.0, 1.5);
        assert!(!ok && (ff - 12.0 * (-1.0f64).exp()).abs() < 1e-12);
        // Later still, it keeps decaying.
        let (later, _) = feed_forward(stale, 12.0, 6.0);
        assert!(later < 0.3);
    }

    #[test]
    fn a_module_without_its_own_vehicle_state_uses_a_fresh_coordinator_share() {
        assert_eq!(feed_forward(LoadEvidence::Coordinator { age: 0.2, share: 5.0 }, 0.0, 9.0), (5.0, true));
        let (ff, ok) = feed_forward(LoadEvidence::Coordinator { age: 0.8, share: 5.0 }, 5.0, 0.0);
        assert_eq!((ff, ok), (5.0, false));
    }

    #[test]
    fn prediction_follows_speed_and_turn() {
        let straight = VehicleState { speed: 0.3, ..at(1.0) }.predict(2.0);
        assert!((straight.position.x - 1.6).abs() < 1e-12 && (straight.position.y - 0.2).abs() < 1e-12);
        let turning = VehicleState { speed: 1.0, yaw_rate: 0.5, ..at(0.0) }.predict(1.0);
        assert!((turning.yaw - 0.5).abs() < 1e-12);
        assert!(turning.position.y > 0.2, "turns left for a positive yaw rate");
    }

    #[test]
    fn static_loads_sum_to_weight_and_are_symmetric() {
        let l = car().wheel_loads(&at(0.0), 9.81);
        assert!((l.iter().sum::<f64>() - 2.5 * 9.81).abs() < 1e-9);
        assert!((l[0] - l[3]).abs() < 1e-12);
    }

    #[test]
    fn braking_moves_load_forward_turning_left_moves_it_right() {
        let c = car();
        let brake = c.wheel_loads(&VehicleState { accel: -3.0, ..at(0.0) }, 9.81);
        assert!(brake[0] + brake[1] > brake[2] + brake[3]);
        assert!((brake.iter().sum::<f64>() - 2.5 * 9.81).abs() < 1e-9);
        let turn = c.wheel_loads(&VehicleState { speed: 1.5, yaw_rate: 1.0, ..at(0.0) }, 9.81);
        assert!(turn[1] > turn[0] && turn[3] > turn[2]);
    }

    #[test]
    fn loads_land_on_the_cells_under_the_wheels() {
        let frame = RoadFrame { origin: Vector3::zeros(), yaw: 0.0, pitch: 0.504 };
        let by_cell = car().loads_by_cell(&at(1.0), &frame, 9.81);
        assert!((by_cell.values().sum::<f64>() - 2.5 * 9.81).abs() < 1e-9);
        let horizon = car().wheel_cells(&VehicleState { speed: 1.0, ..at(1.0) }, &frame, 1.0, 0.05);
        assert!(by_cell.keys().all(|c| horizon.contains(c)));
        assert!(horizon.iter().any(|c| c.to_xy(0.504).0 > 1.6), "looks ahead along the path");
    }
}
