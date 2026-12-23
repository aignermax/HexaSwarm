use super::*;
use crate::graph::fixtures::docked_platform;
use crate::params::fixtures;
use nalgebra::Vector3;

const PITCH: f64 = 0.504;

fn frame() -> RoadFrame {
    RoadFrame { origin: Vector3::new(0.0, 0.0, 3.0), yaw: 0.0, pitch: PITCH }
}

fn status(task: Task) -> ModuleStatus {
    ModuleStatus { task, phase: Phase::InProgress, energy: 0.8, healthy: true }
}

fn car() -> VehicleParams {
    VehicleParams { mass: 2.5, wheelbase: 0.26, track: 0.2, cg_height: 0.06, cg_from_rear: 0.13 }
}

fn car_at(x: f64) -> VehicleState {
    let y = PITCH * 3f64.sqrt() / 4.0;
    VehicleState { position: Vector3::new(x, y, 3.0), yaw: 0.0, speed: 0.5, accel: 0.0, yaw_rate: 0.0 }
}

/// Modules holding the given cells, docked to each other.
fn holding(cells: &[Axial]) -> (StructureGraph, BTreeMap<ModuleId, ModuleStatus>) {
    let g = docked_platform(cells);
    let st = cells.iter().enumerate().map(|(i, c)| (ModuleId(i as u16), status(Task::Hold { slot: *c }))).collect();
    (g, st)
}

fn run(
    g: &StructureGraph,
    layout: &RoadLayout,
    modules: &BTreeMap<ModuleId, ModuleStatus>,
    vehicle: Option<(VehicleParams, VehicleState)>,
) -> Plan {
    let p = fixtures::module();
    plan(&PlannerInput { graph: g, layout, frame: &frame(), vehicle, modules, module_params: &p, config: PlannerConfig::default() })
}

#[test]
fn empty_swarm_seeds_at_the_road_start() {
    let layout = RoadLayout::straight(6.0, PITCH);
    let modules: BTreeMap<_, _> = (0..4).map(|i| (ModuleId(i), status(Task::Standby))).collect();
    let plan = run(&StructureGraph::new(), &layout, &modules, None);
    let joins: Vec<_> = plan.tasks.values().filter(|t| matches!(t, Task::Join { .. })).collect();
    assert_eq!(joins.len(), 1);
    let Task::Join { slot } = joins[0] else { unreachable!() };
    assert!(layout.station_of_cell(*slot) < PITCH);
}

#[test]
fn joins_grow_the_structure_from_occupied_cells() {
    let layout = RoadLayout::straight(6.0, PITCH);
    let (g, mut modules) = holding(&[Axial::new(0, 0)]);
    modules.insert(ModuleId(9), status(Task::Standby));
    let plan = run(&g, &layout, &modules, None);
    let Task::Join { slot } = plan.tasks[&ModuleId(9)] else { panic!("spare should join") };
    assert_eq!(slot.distance(Axial::new(0, 0)), 1);
}

#[test]
fn completed_moves_become_holds() {
    let layout = RoadLayout::straight(6.0, PITCH);
    let mut modules = BTreeMap::new();
    let s = Axial::new(1, 0);
    modules.insert(ModuleId(0), ModuleStatus { phase: Phase::Complete, ..status(Task::Join { slot: s }) });
    let plan = run(&docked_platform(&[s]), &layout, &modules, None);
    assert_eq!(plan.tasks[&ModuleId(0)], Task::Hold { slot: s });
}

#[test]
fn vehicle_progress_recycles_the_rearmost_module_to_the_front() {
    let layout = RoadLayout::straight(12.0, PITCH);
    let cells: Vec<Axial> = layout.sections_between(0.0, 3.0).flat_map(|s| s.cells.clone()).collect();
    let (g, modules) = holding(&cells);
    let plan = run(&g, &layout, &modules, Some((car(), car_at(1.8))));
    let recycles: Vec<_> = plan.tasks.iter().filter(|(_, t)| matches!(t, Task::Recycle { .. })).collect();
    assert_eq!(recycles.len(), 1, "one move at a time; notes: {:?}", plan.notes);
    let (_, Task::Recycle { from, to }) = recycles[0] else { unreachable!() };
    assert!(layout.station_of_cell(*from) < 0.6, "rearmost leaves");
    assert!(layout.station_of_cell(*to) > 3.0, "re-docks ahead");
    assert!(plan.desired.contains(to));
}

#[test]
fn module_under_the_wheels_is_never_recycled() {
    let layout = RoadLayout::straight(12.0, PITCH);
    let cells: Vec<Axial> = layout.sections_between(0.0, 3.0).flat_map(|s| s.cells.clone()).collect();
    let (g, modules) = holding(&cells);
    let v = car_at(1.8);
    let wheel_cells = car().wheel_cells(&v, &frame(), 1.5, 0.05);
    let plan = run(&g, &layout, &modules, Some((car(), v)));
    for (m, t) in &plan.tasks {
        if let Task::Recycle { from, .. } = t {
            assert!(!wheel_cells.contains(from), "{m} under wheel");
        }
    }
}

#[test]
fn depleted_module_goes_out_and_a_spare_fills_in() {
    let layout = RoadLayout::straight(6.0, PITCH);
    let cells: Vec<Axial> = layout.sections_between(0.0, 2.0).flat_map(|s| s.cells.clone()).collect();
    let (g, mut modules) = holding(&cells);
    // The front module: an interior one is trapped between neighbours on opposite faces.
    let front = cells.iter().enumerate().max_by(|a, b| layout.station_of_cell(*a.1).total_cmp(&layout.station_of_cell(*b.1))).unwrap().0;
    let low = ModuleId(front as u16);
    modules.get_mut(&low).unwrap().energy = 0.05;
    modules.insert(ModuleId(50), status(Task::Standby));
    let p1 = run(&g, &layout, &modules, None);
    assert!(matches!(p1.tasks[&low], Task::Exchange { .. }));
    assert_eq!(p1.tasks[&ModuleId(50)], Task::Standby, "only one move at a time");

    // After the exchange completes the spare is sent into the freed slot.
    let mut g2 = g.clone();
    g2.remove_module(low);
    let mut m2 = modules.clone();
    m2.insert(low, ModuleStatus { task: p1.tasks[&low], phase: Phase::Complete, energy: 0.05, healthy: true });
    let p2 = run(&g2, &layout, &m2, None);
    assert_eq!(p2.tasks[&low], Task::Standby);
    assert_eq!(p2.tasks[&ModuleId(50)], Task::Join { slot: cells[front] });
}

#[test]
fn emergency_propagates_to_everyone() {
    let layout = RoadLayout::straight(6.0, PITCH);
    let (g, mut modules) = holding(&[Axial::new(0, 0), Axial::new(1, 0)]);
    modules.get_mut(&ModuleId(1)).unwrap().task = Task::Emergency;
    let plan = run(&g, &layout, &modules, None);
    assert!(plan.tasks.values().all(|t| *t == Task::Emergency));
}

#[test]
fn failed_departure_while_latched_keeps_the_slot() {
    let layout = RoadLayout::straight(6.0, PITCH);
    let cells = [Axial::new(0, 0), Axial::new(1, 0), Axial::new(0, 1)];
    let (g, mut modules) = holding(&cells);
    let from = cells[1];
    modules.insert(ModuleId(1), ModuleStatus { phase: Phase::Failed, ..status(Task::Recycle { from, to: Axial::new(4, 0) }) });
    modules.insert(ModuleId(9), status(Task::Standby));
    let plan = run(&g, &layout, &modules, None);
    assert_eq!(plan.tasks[&ModuleId(1)], Task::Hold { slot: from });
    assert_ne!(plan.tasks[&ModuleId(9)], Task::Join { slot: from }, "an occupied slot must not be handed out");
}

#[test]
fn failed_docking_while_latched_at_the_destination_keeps_the_destination() {
    use crate::docking::DockState;
    use crate::graph::FaceReport;
    let layout = RoadLayout::straight(6.0, PITCH);
    let cells = [Axial::new(0, 0), Axial::new(1, 0), Axial::new(2, 0), Axial::new(3, 0)];
    let (mut g, mut modules) = holding(&cells);
    // Module 9 left (0,1) to dock at (4,0) and caught on the probe of the module at (3,0).
    let (from, to) = (Axial::new(0, 1), Axial::new(4, 0));
    g.set_slot(ModuleId(9), Some(to));
    let toward = to.neighbors().find(|(_, n)| *n == cells[3]).unwrap().0;
    g.report_face(ModuleId(9), toward, FaceReport { partner: Some(ModuleId(3)), state: DockState::Lock });
    modules.insert(ModuleId(9), ModuleStatus { phase: Phase::Failed, ..status(Task::Recycle { from, to }) });
    let plan = run(&g, &layout, &modules, None);
    assert_eq!(plan.tasks[&ModuleId(9)], Task::Hold { slot: to });
}

#[test]
fn failed_join_of_a_free_module_returns_to_standby() {
    let layout = RoadLayout::straight(6.0, PITCH);
    let (g, mut modules) = holding(&[Axial::new(0, 0)]);
    modules.insert(ModuleId(9), ModuleStatus { phase: Phase::Failed, ..status(Task::Join { slot: Axial::new(1, 0) }) });
    let plan = run(&g, &layout, &modules, None);
    assert!(!matches!(plan.tasks[&ModuleId(9)], Task::Hold { .. }));
}

#[test]
fn a_low_module_in_the_road_waits_for_a_spare_before_it_leaves() {
    let layout = RoadLayout::straight(6.0, PITCH);
    let (g, mut modules) = holding(&[Axial::new(0, 0), Axial::new(1, 0), Axial::new(0, 1)]);
    modules.get_mut(&ModuleId(1)).unwrap().energy = 0.1;
    let plan = run(&g, &layout, &modules, None);
    assert_eq!(plan.tasks[&ModuleId(1)], Task::Hold { slot: Axial::new(1, 0) }, "{:?}", plan.notes);
    // The window has open slots: a single spare fills a hole, it does not cover the exchange.
    let holes = plan.desired.len() - 3;
    assert!(holes > 0);
    modules.insert(ModuleId(100), status(Task::Standby));
    let plan = run(&g, &layout, &modules, None);
    assert_eq!(plan.tasks[&ModuleId(1)], Task::Hold { slot: Axial::new(1, 0) }, "{:?}", plan.notes);
    // With one spare more than there are holes the exchange goes ahead.
    for k in 0..holes {
        modules.insert(ModuleId(101 + k as u16), status(Task::Standby));
    }
    let plan = run(&g, &layout, &modules, None);
    assert_eq!(plan.tasks[&ModuleId(1)], Task::Exchange { from: Axial::new(1, 0) }, "{:?}", plan.notes);
}

#[test]
fn an_empty_module_leaves_even_without_a_spare() {
    let layout = RoadLayout::straight(6.0, PITCH);
    let (g, mut modules) = holding(&[Axial::new(0, 0), Axial::new(1, 0), Axial::new(0, 1)]);
    let m = modules.get_mut(&ModuleId(1)).unwrap();
    m.energy = 0.0;
    m.healthy = false;
    let plan = run(&g, &layout, &modules, None);
    assert_eq!(plan.tasks[&ModuleId(1)], Task::Exchange { from: Axial::new(1, 0) }, "{:?}", plan.notes);
}

#[test]
fn a_module_between_two_neighbours_is_not_sent_out() {
    let layout = RoadLayout::straight(6.0, PITCH);
    let cells: Vec<Axial> = layout.sections_between(0.0, 2.0).flat_map(|s| s.cells.clone()).collect();
    let (g, mut modules) = holding(&cells);
    let mid = ModuleId(3);
    let st = modules.get_mut(&mid).unwrap();
    st.energy = 0.0;
    st.healthy = false;
    modules.insert(ModuleId(50), status(Task::Standby));
    let plan = run(&g, &layout, &modules, None);
    assert!(matches!(plan.tasks[&mid], Task::Hold { .. }), "{:?}", plan.notes);
    assert!(plan.notes.iter().any(|n| n.contains("Trapped")), "{:?}", plan.notes);
}
