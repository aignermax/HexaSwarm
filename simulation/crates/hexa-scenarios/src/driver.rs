//! The vehicle's own driver assistance: cruise along the road centreline (pure pursuit) and
//! brake on demand. It is part of the vehicle, not of the swarm.

use hexa_core::load::VehicleState;
use hexa_core::road::{RoadFrame, RoadLayout};
use hexa_sim::vehicle::DriverInput;
use nalgebra::Vector2;

/// Vehicle geometry the driver steers with.
#[derive(Clone, Copy, Debug, Default)]
pub struct Steering {
    pub wheelbase: f64,
    pub max_steer: f64,
}

/// The movement authority the vehicle last received from the structure (see
/// `hexa_core::authority`). The vehicle stops when it could not stop before the granted station
/// any more, and when the grant is older than `STALE`: no word from the structure means no road.
#[derive(Clone, Copy, Debug, Default)]
pub struct Authority {
    granted: Option<(f64, f64)>,
}

impl Authority {
    /// Grant older than this (s) no longer counts.
    pub const STALE: f64 = 1.0;
    /// Braking deceleration the vehicle plans with (m/s², assumed for the RC car on the deck).
    pub const BRAKING: f64 = 1.0;
    /// Distance kept to the end of the authority (m).
    pub const MARGIN: f64 = 0.08;

    pub fn grant(&mut self, station: f64, now: f64) {
        self.granted = Some((station, now));
    }

    /// May the vehicle keep driving with its front axle at `front` (m of road) at `speed`?
    pub fn may_proceed(&self, now: f64, front: f64, speed: f64) -> bool {
        self.granted.is_some_and(|(station, at)| {
            let stopping = speed.max(0.0).powi(2) / (2.0 * Self::BRAKING);
            now - at <= Self::STALE && front + stopping + Self::MARGIN < station
        })
    }
}

#[derive(Clone, Debug, Default)]
pub struct Cruise {
    integral: f64,
}

impl Cruise {
    pub fn control(
        &mut self,
        s: &VehicleState,
        layout: &RoadLayout,
        frame: &RoadFrame,
        target_speed: f64,
        steering: Steering,
        dt: f64,
    ) -> DriverInput {
        let local = frame.world_to_local(&s.position);
        let station = layout.station_of(local);
        let lookahead = 0.35 + 0.3 * s.speed.abs();
        let (goal, _) = layout.point_at(station + lookahead);
        let heading_local = s.yaw - frame.yaw;
        let to_goal = goal - local;
        let alpha = to_goal.y.atan2(to_goal.x) - heading_local;
        let steer = (2.0 * steering.wheelbase * alpha.sin()).atan2(to_goal.norm().max(0.05));
        let err = target_speed - s.speed;
        self.integral = (self.integral + err * dt).clamp(-1.0, 1.0);
        let u = 0.8 * err + 0.6 * self.integral;
        let (throttle, brake) = if u >= 0.0 { (u.min(1.0), 0.0) } else { (0.0, (-u).min(1.0)) };
        DriverInput { throttle, brake, steer: (steer / steering.max_steer).clamp(-1.0, 1.0) }
    }
}

/// Unit direction of the road at the vehicle (lattice plane), for diagnostics.
pub fn road_direction(layout: &RoadLayout, frame: &RoadFrame, s: &VehicleState) -> Vector2<f64> {
    let local = frame.world_to_local(&s.position);
    layout.point_at(layout.station_of(local)).1
}

#[cfg(test)]
mod authority_tests {
    use super::Authority;

    #[test]
    fn without_a_grant_the_vehicle_stays() {
        assert!(!Authority::default().may_proceed(0.0, 0.0, 0.0));
    }

    #[test]
    fn the_vehicle_stops_where_it_can_still_stop_before_the_granted_station() {
        let mut a = Authority::default();
        a.grant(2.0, 10.0);
        assert!(a.may_proceed(10.1, 1.0, 0.3));
        // 0.3 m/s needs 0.045 m to stop, plus the 0.08 m margin.
        assert!(a.may_proceed(10.1, 1.87, 0.3));
        assert!(!a.may_proceed(10.1, 1.88, 0.3));
        assert!(!a.may_proceed(10.1, 1.93, 0.0));
    }

    #[test]
    fn a_stale_grant_stops_the_vehicle() {
        let mut a = Authority::default();
        a.grant(5.0, 10.0);
        assert!(a.may_proceed(11.0, 1.0, 0.1));
        assert!(!a.may_proceed(11.01, 1.0, 0.1));
    }
}
