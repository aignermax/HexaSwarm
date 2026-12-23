//! Quantities measured during a run; acceptance criteria are written against these.

use std::collections::BTreeMap;

use serde::Serialize;

#[derive(Clone, Debug, Default, Serialize)]
pub struct Metrics {
    pub sim_time: f64,
    pub wall_time: f64,
    pub real_time_factor: f64,
    /// Max |force| through any latched dock (N) and max |moment| (N·m).
    pub max_link_force: f64,
    pub max_link_moment: f64,
    pub links_broken: usize,
    /// Largest number of latched dock links seen at once.
    pub max_latched_links: usize,
    pub latched_links_end: usize,
    /// Over modules holding a slot with a load-bearing dock: max tilt (rad), max height error (m).
    pub max_platform_tilt: f64,
    pub max_height_error: f64,
    /// Modules in Hold/Docked at the end, and in a load-bearing dock.
    pub docked_modules_end: usize,
    pub completed_joins: usize,
    pub completed_recycles: usize,
    pub completed_exchanges: usize,
    pub crashed_modules: usize,
    pub min_energy: f64,
    pub max_coordinators_same_term: usize,
    /// Time from the first coordinator loss to a new coordinator known to a majority (s).
    pub failover_time: Option<f64>,
    pub first_coordinator_time: Option<f64>,
    pub coordinator_changes: usize,
    pub emergency_time: Option<f64>,
    pub vehicle_start_x: f64,
    pub vehicle_end_x: f64,
    pub vehicle_max_speed: f64,
    pub vehicle_min_z: f64,
    /// Seconds during which a wheel stood on something other than a load-bearing module while on the road.
    pub unsupported_wheel_time: f64,
    /// Wheel-seconds with a wheel off the ground (summed over wheels / 4).
    pub wheel_airborne_time: f64,
    pub max_wheel_load: f64,
    pub max_saturation: f64,
    pub network_loss_rate: f64,
    pub notes: Vec<String>,
    /// Scenario-specific values.
    pub values: BTreeMap<String, f64>,
}

impl Metrics {
    pub fn value(&self, key: &str) -> f64 {
        self.values.get(key).copied().unwrap_or(f64::NAN)
    }
}
