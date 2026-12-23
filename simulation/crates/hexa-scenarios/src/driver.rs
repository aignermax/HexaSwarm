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
