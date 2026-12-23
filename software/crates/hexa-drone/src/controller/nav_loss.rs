//! What the module does while its navigation solution is invalid (`NavState::valid` false: no
//! fresh attitude or position from the flight controller, or the flight controller is silent).
//!
//! - It makes no new decision: no stage change and no latch command, so a docked module stays
//!   latched and nothing is released on stale data.
//! - It repeats the last flight command (position target, without velocity and acceleration
//!   feed-forward), so the flight controller keeps its setpoint.
//! - A free module reports itself unhealthy, so the swarm stops assigning it tasks. A docked one
//!   (engaged on any face) does not: that would send it on an exchange after a short glitch.
//! - A free-flying module whose navigation stays invalid for `NAV_LOSS_LAND_S` lands slowly and
//!   stays committed to that landing (stage Descend, phase Failed) when navigation returns. A
//!   docked one keeps holding: the structure carries it, and landing out of a deck would tear
//!   it. PX4's own position-loss failsafe may still act, depending on its configuration.
//!
//! The thresholds are *assumed*; on PX4 the flight controller's own failsafes act as well.

use hexa_core::formation::Phase;
use hexa_hal::{FlightCommand, ModuleHal};
use nalgebra::Vector3;

use super::{Directive, DroneController, DroneReport, Stage};

/// How long a free-flying module waits for its navigation to come back before landing (s).
pub const NAV_LOSS_LAND_S: f64 = 2.0;
/// Descent rate of that landing (m/s): slow, because the module cannot see where it goes.
pub const NAV_LOSS_DESCENT: f64 = 0.3;

#[derive(Clone, Debug, Default)]
pub struct NavGuard {
    /// Time the navigation has been invalid without a break (s).
    pub invalid_for: f64,
    pub last_cmd: Option<FlightCommand>,
    pub last_report: Option<DroneReport>,
}

impl DroneController {
    /// One companion cycle: with valid navigation the full controller, otherwise the guard above.
    pub fn step(&mut self, hal: &mut impl ModuleHal, d: &Directive, dt: f64) -> DroneReport {
        let nav = hal.nav();
        if nav.valid {
            self.nav_guard.invalid_for = 0.0;
            let r = self.step_with_nav(hal, d, dt);
            self.nav_guard.last_report = Some(r);
            return r;
        }
        self.nav_guard.invalid_for += dt;
        let airborne = !matches!(self.stage, Stage::Landed);
        // Mechanically mated on any face (Capture, latched, Unload, Fault...): hold, never land.
        let engaged = self.faces.any_engaged();
        let cmd = if airborne && !engaged && self.nav_guard.invalid_for > NAV_LOSS_LAND_S {
            // Commit to the landing: once navigation returns, Descend goes on landing instead of
            // resuming the old task (which would ask PX4 to take off again).
            if self.stage != Stage::Descend {
                self.phase = Phase::Failed;
                self.set_stage(Stage::Descend);
            }
            FlightCommand::Land { descent_rate: NAV_LOSS_DESCENT }
        } else {
            match self.nav_guard.last_cmd {
                // Hold the last target; stale velocity and acceleration feed-forward is dropped.
                Some(FlightCommand::Position { position, yaw, thrust_ff, .. }) => {
                    FlightCommand::Position { position, velocity: Vector3::zeros(), accel: Vector3::zeros(), yaw, thrust_ff }
                }
                Some(c) => c,
                None => FlightCommand::Disarm,
            }
        };
        hal.command_flight(cmd);
        let battery = hal.battery();
        let mut r = self.nav_guard.last_report.unwrap_or(DroneReport {
            faces: self.faces.reports(),
            task: self.task,
            phase: self.phase,
            stage: self.stage,
            healthy: false,
            rotor_faults: 0,
            energy: battery.energy_fraction,
            position: nav.position,
            velocity: nav.velocity,
            yaw: 0.0,
        });
        // A free module that cannot see is out of the swarm's plans. A docked one is not: an
        // unhealthy report would make the planner send it on an exchange as soon as it can see
        // again (and free its slot for a spare), for what may be a short estimator glitch.
        if !engaged {
            r.healthy = false;
        }
        r.stage = self.stage;
        r.phase = self.phase;
        r.energy = battery.energy_fraction;
        r
    }

    /// Time the navigation solution has been invalid without a break (s).
    pub fn nav_invalid_for(&self) -> f64 {
        self.nav_guard.invalid_for
    }
}
