//! Building blocks shared by the scenario catalogue.

use hexa_core::formation::{PlannerConfig, Task};
use hexa_core::road::{RoadFrame, RoadLayout};
use hexa_core::Axial;
use hexa_sim::vehicle::{SimVehicle, VehicleSimParams};
use hexa_sim::SimConfig;
use nalgebra::Vector3;

use crate::metrics::Metrics;
use crate::params::Parameters;
use crate::setup::{Criterion, ModuleSpawn, Setup};

/// Height of the module centre plane above ground when forming the road (m).
pub const ROAD_ALTITUDE: f64 = 0.6;
pub const ROAD_LENGTH: f64 = 6.0;

pub fn base(id: &str, title: &str, description: &str, p: &Parameters, seed: u64) -> Setup {
    let pitch = p.module.geometry.pitch();
    let frame = RoadFrame { origin: Vector3::new(0.0, 0.0, ROAD_ALTITUDE), yaw: 0.0, pitch };
    Setup {
        id: id.into(),
        title: title.into(),
        description: description.into(),
        sim: SimConfig { seed, ..SimConfig::default() },
        module: p.module.clone(),
        layout: RoadLayout::straight(ROAD_LENGTH, pitch),
        frame,
        planner: PlannerConfig::default(),
        modules: Vec::new(),
        vehicle: None,
        statics: Vec::new(),
        duration: 30.0,
        events: Vec::new(),
        criteria: Vec::new(),
        stop_when_passed: false,
    }
}

/// Cells of the road whose station lies in [from, to), lowest station first.
pub fn road_cells(s: &Setup, from: f64, to: f64) -> Vec<Axial> {
    let mut cells: Vec<Axial> = s
        .layout
        .sections
        .iter()
        .flat_map(|sec| sec.cells.iter().copied())
        .filter(|c| {
            let st = s.layout.station_of_cell(*c);
            st >= from && st < to
        })
        .collect();
    cells.sort_by(|a, b| s.layout.station_of_cell(*a).total_cmp(&s.layout.station_of_cell(*b)).then(a.cmp(b)));
    cells
}

/// Landing pads in a row beside the road (y < 0), spaced 0.7 m.
pub fn pad(k: usize) -> Vector3<f64> {
    Vector3::new(-0.6 + 0.7 * k as f64, -1.6, 0.0)
}

/// Pre-assembled platform on `cells` plus `spares` modules on pads.
pub fn with_platform(mut s: Setup, cells: &[Axial], spares: usize, energy: f64) -> Setup {
    let mut id = 0u16;
    for (k, c) in cells.iter().enumerate() {
        s.modules.push(ModuleSpawn { id, home: pad(k), energy, task: Task::Hold { slot: *c }, in_slot: true });
        id += 1;
    }
    for k in 0..spares {
        s.modules.push(ModuleSpawn { id, home: pad(cells.len() + k), energy, task: Task::Standby, in_slot: false });
        id += 1;
    }
    s
}

/// Abutment at the start of the road whose top is level with the deck, and the vehicle on it.
pub fn with_vehicle(mut s: Setup, p: &Parameters) -> Setup {
    let deck = ROAD_ALTITUDE + p.module.geometry.body_height / 2.0;
    let half = Vector3::new(0.6, 0.35, deck / 2.0);
    let (y0, _) = s.layout.point_at(0.0);
    let start_x = -p.module.geometry.flat_to_flat / 2.0 - p.module.geometry.dock_gap - half.x - 0.004;
    s.statics.push((Vector3::new(start_x, y0.y, deck / 2.0), half));
    let vp = VehicleSimParams::rc_car(p.vehicle);
    let cg = Vector3::new(start_x - 0.05, y0.y, SimVehicle::spawn_height(&vp, deck));
    s.vehicle = Some((vp, cg, 0.0));
    s
}

pub fn crit(name: &str, req: &str, f: impl Fn(&Metrics) -> (bool, String) + 'static) -> Criterion {
    Criterion::new(name, req, f)
}

pub fn no_crash() -> Criterion {
    crit("no module crashed", "REQ-SAFE-001", |m| (m.crashed_modules == 0, format!("{} crashed", m.crashed_modules)))
}

pub fn no_broken_links() -> Criterion {
    crit("no dock link broke", "REQ-DOCK-003", |m| (m.links_broken == 0, format!("{} broken", m.links_broken)))
}

pub fn single_coordinator() -> Criterion {
    crit("never two coordinators in one term", "REQ-SW-004", |m| {
        (m.max_coordinators_same_term <= 1, format!("max {} per term", m.max_coordinators_same_term))
    })
}

pub fn links_within_limits(force: f64) -> Criterion {
    crit("dock loads within limit", "REQ-DOCK-004", move |m| {
        (m.max_link_force <= force, format!("max link force {:.1} N (limit {force:.0} N), moment {:.2} N·m", m.max_link_force, m.max_link_moment))
    })
}
