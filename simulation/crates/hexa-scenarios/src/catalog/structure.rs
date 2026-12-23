//! Building and holding the structure without a vehicle (S01–S05).

use hexa_core::Axial;
use hexa_core::formation::Task;

use crate::common::*;
use crate::params::Parameters;
use crate::setup::{Event, ModuleSpawn, Setup};

pub fn s01_single_module_join(p: &Parameters, seed: u64) -> Setup {
    let mut s = base(
        "S01",
        "Single module take-off and slot hold",
        "One module takes off from its pad, flies to the first road slot and holds it.",
        p,
        seed,
    );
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

/// S02: a module joins a lone docked neighbour in a steady crosswind with gusts. The run reports
/// the misalignment the cone actually captured; it does not force the 12 mm / 5° extremes.
pub fn s02_capture_in_crosswind(p: &Parameters, seed: u64) -> Setup {
    let mut s = base(
        "S02",
        "Docking capture in a gusty crosswind",
        "Module 0 holds slot (0,0). Module 1 takes off and docks to it in a 2 m/s crosswind with 0.8 m/s gusts; the misalignment at first cone contact is measured.",
        p,
        seed,
    );
    s.modules.push(ModuleSpawn { id: 0, home: pad(0), energy: 1.0, task: Task::Hold { slot: Axial::ORIGIN }, in_slot: true });
    s.modules.push(ModuleSpawn { id: 1, home: pad(1), energy: 1.0, task: Task::Join { slot: Axial::new(1, 0) }, in_slot: false });
    s.duration = 60.0;
    s.stop_when_passed = true;
    let s = s.at(0.0, Event::Fault(hexa_sim::faults::Fault::Wind { velocity: nalgebra::Vector3::new(0.0, 2.0, 0.0), gust_sigma: 0.8 }));
    s.expect(no_crash())
        .expect(crit("captured misalignment within the cone's range", "REQ-DOCK-001", |m| {
            let (lat, ang) = (m.value("capture_lateral_max_mm"), m.value("capture_angle_max_deg"));
            (lat <= 12.0 && ang <= 5.0, format!("{lat:.1} mm, {ang:.2}° at first contact"))
        }))
        .expect(no_broken_links())
        .expect(crit("join completed", "REQ-DOCK-001", |m| (m.completed_joins >= 1, format!("{} joins", m.completed_joins))))
        .expect(crit("both modules docked", "REQ-DOCK-001", |m| (m.docked_modules_end == 2, format!("{}/2", m.docked_modules_end))))
}

pub fn s03_assembly_from_ground(p: &Parameters, seed: u64) -> Setup {
    let mut s = base(
        "S03",
        "Autonomous assembly from the ground",
        "Six modules start on their pads with no tasks; the elected coordinator assigns slots and they build the initial road section one by one. The road runs at 30° to the world axes, so modules must fly the road's heading.",
        p,
        seed,
    );
    s.frame.yaw = 30f64.to_radians();
    for k in 0..6 {
        s.modules.push(ModuleSpawn { id: k as u16, home: pad(k), energy: 1.0, task: Task::Standby, in_slot: false });
    }
    s.planner.initial_length = 1.5;
    s.duration = 120.0;
    s.stop_when_passed = true;
    s.expect(no_crash()).expect(no_broken_links()).expect(single_coordinator()).expect(crit(
        "six modules docked",
        "REQ-SW-001, REQ-DOCK-001",
        |m| (m.docked_modules_end >= 6, format!("{}/6", m.docked_modules_end)),
    ))
}

pub fn s04_platform_hold(p: &Parameters, seed: u64) -> Setup {
    let mut s = base(
        "S04",
        "Pre-assembled platform holds",
        "Eight modules start docked as a two-row road; they latch, elect a coordinator and hold the platform level.",
        p,
        seed,
    );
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
        .expect(crit("all modules docked load-bearing", "REQ-DOCK-002", move |m| {
            (m.docked_modules_end == n, format!("{}/{n}", m.docked_modules_end))
        }))
        .expect(tilt_within_limit())
}

/// S05: an unannounced static payload, first on a module halfway along the platform, then on
/// its last module.
///
/// The vehicle's own load is fed forward from its transponder; a load nobody announced is only
/// felt through height error, and the per-module height integrators are slow. Measured
/// capability (seeds 1–3): 0.5 kg holds within REQ-SYS-003; 1.0 kg sags 0.18 m and tilts 8.6°.
/// Closing that gap needs load sensing in the dock faces (issue #4).
pub fn s05_static_payload(p: &Parameters, seed: u64) -> Setup {
    let mut s = base(
        "S05",
        "Unannounced static payload midway and at the end",
        "An 8-module, two-row platform carries a 0.5 kg block dropped on a module halfway along it, then a second one on its last module. Nobody tells the swarm about them.",
        p,
        seed,
    );
    let cells = road_cells(&s, 0.0, 2.0);
    s = with_platform(s, &cells, 0, 1.0);
    s.duration = 20.0;
    let mass = UNANNOUNCED_PAYLOAD;
    let s = s.at(4.0, Event::Payload { slot: cells[3], mass }).at(10.0, Event::Payload { slot: cells[cells.len() - 1], mass });
    s.expect(no_crash()).expect(no_broken_links()).expect(links_within_limits(p.module.dock.force_limit)).expect(level_within_limits())
}

/// Largest unannounced payload (kg) per module the platform holds level today.
pub const UNANNOUNCED_PAYLOAD: f64 = 0.5;
