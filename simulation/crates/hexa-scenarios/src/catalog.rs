//! The scenario catalogue (S01–S21). Each scenario states which requirements it verifies.

use hexa_core::formation::Task;
use hexa_core::Axial;

use crate::common::*;
use crate::params::Parameters;
use crate::setup::{ModuleSpawn, Setup};

pub type Builder = fn(&Parameters, u64) -> Setup;

pub fn all() -> Vec<(&'static str, Builder)> {
    vec![
        ("S01", s01_single_module_join),
        ("S02", s02_platform_hold),
        ("S03", s03_assembly_from_ground),
    ]
}

pub fn s01_single_module_join(p: &Parameters, seed: u64) -> Setup {
    let mut s = base("S01", "Single module take-off and slot hold", "One module takes off from its pad, flies to the first road slot and holds it.", p, seed);
    s.modules.push(ModuleSpawn { id: 0, home: pad(0), energy: 1.0, task: Task::Join { slot: Axial::ORIGIN }, in_slot: false });
    s.duration = 20.0;
    s.stop_when_passed = true;
    s.expect(no_crash())
        .expect(crit("slot reached and held", "REQ-SW-001", |m| (m.completed_joins == 1, format!("{} joins", m.completed_joins))))
        .expect(crit("position error at slot < 5 cm", "REQ-SYS-003", |m| {
            let e = m.value("final_slot_error");
            (e < 0.05, format!("{e:.3} m"))
        }))
}

pub fn s02_platform_hold(p: &Parameters, seed: u64) -> Setup {
    let mut s = base("S02", "Pre-assembled platform holds", "Eight modules start docked as a two-row road; they latch, elect a coordinator and hold the platform level.", p, seed);
    let cells = road_cells(&s, 0.0, 2.0);
    s = with_platform(s, &cells, 0, 1.0);
    s.duration = 15.0;
    let n = cells.len();
    s.expect(no_crash())
        .expect(no_broken_links())
        .expect(single_coordinator())
        .expect(crit("coordinator within 2 s", "REQ-SW-004", |m| {
            let t = m.first_coordinator_time.unwrap_or(f64::INFINITY);
            (t < 2.0, format!("{t:.2} s"))
        }))
        .expect(crit("all modules docked load-bearing", "REQ-DOCK-002", move |m| (m.docked_modules_end == n, format!("{}/{n}", m.docked_modules_end))))
        .expect(crit("platform tilt < 3°", "REQ-SYS-003", |m| (m.max_platform_tilt.to_degrees() < 3.0, format!("{:.2}°", m.max_platform_tilt.to_degrees()))))
}

pub fn s03_assembly_from_ground(p: &Parameters, seed: u64) -> Setup {
    let mut s = base("S03", "Autonomous assembly from the ground", "Six modules start on their pads with no tasks; the elected coordinator assigns slots and they build the initial road section one by one.", p, seed);
    for k in 0..6 {
        s.modules.push(ModuleSpawn { id: k as u16, home: pad(k), energy: 1.0, task: Task::Standby, in_slot: false });
    }
    s.planner.initial_length = 1.5;
    s.duration = 120.0;
    s.stop_when_passed = true;
    s.expect(no_crash())
        .expect(no_broken_links())
        .expect(single_coordinator())
        .expect(crit("six modules docked", "REQ-SW-001, REQ-DOCK-001", |m| (m.docked_modules_end >= 6, format!("{}/6", m.docked_modules_end))))
}
