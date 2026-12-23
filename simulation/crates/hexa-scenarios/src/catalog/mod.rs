//! The scenario catalogue, numbered as in documentation/requirements. Each scenario states
//! which requirements it verifies. S21 (full-scale passenger-vehicle load) is a calculated
//! investigation (documentation/feasibility.md), not a simulation: the simulator models the
//! demonstrator only.

mod endurance;
mod faults;
mod structure;
mod vehicle;

pub use endurance::*;
pub use faults::*;
pub use structure::*;
pub use vehicle::*;

use crate::params::Parameters;
use crate::setup::Setup;

pub type Builder = fn(&Parameters, u64) -> Setup;

pub fn all() -> Vec<(&'static str, Builder)> {
    vec![
        ("S01", s01_single_module_join),
        ("S02", s02_capture_in_crosswind),
        ("S03", s03_assembly_from_ground),
        ("S04", s04_platform_hold),
        ("S05", s05_static_payload),
        ("S06", s06_vehicle_crosses_platform),
        ("S07", s07_fast_crossing),
        ("S08", s08_dynamic_load_redistribution),
        ("S09", s09_recycling_road),
        ("S10", s10_accelerate_and_brake),
        ("S11", s11_vehicle_turning),
        ("S12", s12_crossing_in_crosswind),
        ("S13", s13_network_impairment),
        ("S14", s14_module_radio_loss),
        ("S15", s15_coordinator_failover),
        ("S16", s16_rotor_failure_under_load),
        ("S17", s17_dock_failure_under_load),
        ("S18", s18_reduced_battery),
        ("S19", s19_depleted_module_exchange),
        ("S20", s20_controlled_emergency),
    ]
}
