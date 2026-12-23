//! The scenario catalogue, numbered as in documentation/requirements (S01–S21 planned; the
//! ones listed in `all()` exist). Each scenario states which requirements it verifies.

mod faults;
mod structure;
mod vehicle;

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
        ("S09", s09_recycling_road),
        ("S13", s13_network_impairment),
        ("S14", s14_module_radio_loss),
        ("S15", s15_coordinator_failover),
        ("S16", s16_rotor_failure_under_load),
        ("S17", s17_dock_failure_under_load),
    ]
}
