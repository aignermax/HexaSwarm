//! Building blocks shared by the scenario catalogue.

use hexa_core::Axial;
use hexa_core::formation::{PlannerConfig, Task};
use hexa_core::road::{RoadFrame, RoadLayout};
use hexa_sim::SimConfig;
use hexa_sim::vehicle::{SimVehicle, VehicleSimParams};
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
        wheel_plates: Vec::new(),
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

/// Gap that lets the first row recycle (m). A module docked on two faces 60° apart leaves along
/// their bisector, which points at the abutment for the first row; it needs about probe length /
/// cos 30° ≈ 23 mm of room to pull its probes out. The wheels roll over the gap on a lip.
pub const RECYCLING_CLEARANCE: f64 = 0.04;
/// Thickness of the plate that bridges the gap for the wheels (m).
pub const LIP_THICKNESS: f64 = 0.004;
/// How far the bridging plate reaches onto the first modules (m).
pub const LIP_OVERLAP: f64 = 0.08;

/// Abutment at the start of the road, its top level with the deck, with the vehicle on it.
/// The two lattice rows are offset by half a pitch, so the abutment is stepped: each half ends
/// `clearance` before the first module of its row. A clearance wider than the dock gap gets a
/// wheel-only lip over it.
///
/// A static platform keeps the dock gap: the abutment is then also the backstop of a deck that
/// a vehicle pushes back while it rolls on. A floating deck has almost no horizontal stiffness
/// (its height loops keep it level, and a level deck cannot push sideways), so a crawling
/// vehicle shoves it by up to 0.2 m (simulated, S06 at 0.02 m/s); behind a 40 mm gap that
/// opens a hole for the wheels.
pub fn with_vehicle(mut s: Setup, p: &Parameters, clearance: f64) -> Setup {
    let g = &p.module.geometry;
    let deck = ROAD_ALTITUDE + g.body_height / 2.0;
    let (c, _) = s.layout.point_at(0.0);
    let pitch = g.pitch();
    let back = -1.4;
    // Row r = 0 starts at x = 0, row r = 1 at x = pitch / 2. The step sits just above the top
    // vertex of the first row-0 module so it never overlaps that module's slanted edges.
    let step_y = g.flat_to_flat / 3f64.sqrt() + g.dock_gap;
    for (y0, y1, first_x) in [(c.y - 0.45, step_y, 0.0), (step_y, c.y + 0.45, pitch / 2.0)] {
        let end = first_x - g.flat_to_flat / 2.0 - clearance;
        let half = Vector3::new((end - back) / 2.0, (y1 - y0) / 2.0, deck / 2.0);
        s.statics.push((Vector3::new((end + back) / 2.0, (y0 + y1) / 2.0, deck / 2.0), half));
        // Bridging plate over the gap for the wheels. On the demonstrator it is a flap (like a
        // ferry ramp's lip) hinged at the abutment and resting on the first modules; it carries
        // the wheels but never holds a module, so it is a wheel-only plate here, flush with the
        // nominal deck, reaching LIP_OVERLAP onto the modules for the deck's surge.
        if clearance > g.dock_gap {
            let (lip0, lip1) = (end - 0.01, end + clearance + LIP_OVERLAP);
            let lip = Vector3::new((lip1 - lip0) / 2.0, (y1 - y0) / 2.0, LIP_THICKNESS / 2.0);
            s.wheel_plates.push((Vector3::new((lip0 + lip1) / 2.0, (y0 + y1) / 2.0, deck - LIP_THICKNESS / 2.0), lip));
        }
    }
    let vp = VehicleSimParams::rc_car(p.vehicle);
    let cg = Vector3::new(-0.6, c.y, SimVehicle::spawn_height(&vp, deck));
    s.vehicle = Some((vp, cg, 0.0));
    s
}

/// Vehicle must have crossed onto the road and every wheel always stood on a load-bearing module
/// or the abutment.
pub fn wheels_supported() -> Criterion {
    crit("wheels always on load-bearing modules", "REQ-SYS-002, REQ-SAFE-002", |m| {
        (m.unsupported_wheel_time < 0.05, format!("{:.2} s unsupported", m.unsupported_wheel_time))
    })
}

pub fn vehicle_travelled(min: f64) -> Criterion {
    crit("vehicle travelled along the road", "REQ-SYS-001", move |m| {
        let d = m.vehicle_end_x - m.vehicle_start_x;
        (d >= min, format!("{d:.2} m (needed {min:.2} m)"))
    })
}

pub fn vehicle_not_fallen() -> Criterion {
    crit("vehicle never dropped below the deck", "REQ-SAFE-002", |m| {
        let deck = ROAD_ALTITUDE;
        (m.vehicle_min_z > deck, format!("min CG height {:.3} m", m.vehicle_min_z))
    })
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
        (
            m.max_link_force <= force,
            format!("max link force {:.1} N (limit {force:.0} N), moment {:.2} N·m", m.max_link_force, m.max_link_moment),
        )
    })
}

pub fn tilt_within_limit() -> Criterion {
    crit("platform tilt ≤ 5° (demonstrator limit)", "REQ-SYS-003", |m| {
        (m.max_platform_tilt.to_degrees() <= 5.0, format!("{:.2}°", m.max_platform_tilt.to_degrees()))
    })
}

/// REQ-SYS-003 in full: tilt ≤ 5° and deck height error ≤ 0.10 m.
pub fn level_within_limits() -> Criterion {
    crit("platform level: tilt ≤ 5°, height error ≤ 0.10 m", "REQ-SYS-003", |m| {
        let tilt = m.max_platform_tilt.to_degrees();
        (tilt <= 5.0 && m.max_height_error <= 0.10, format!("{tilt:.2}°, {:.3} m", m.max_height_error))
    })
}

pub fn recycles_completed(min: usize) -> Criterion {
    crit("modules recycled from behind to ahead of the vehicle", "REQ-SYS-002", move |m| {
        (m.completed_recycles >= min, format!("{} completed (needed {min})", m.completed_recycles))
    })
}
