//! What a module knows about the swarm from heartbeats: peers, the structural graph, and the
//! questions the drone controller asks (who is releasing me, may I depart).

use std::collections::{BTreeMap, BTreeSet};

use hexa_core::docking::DockState;
use hexa_core::eligibility::{DepartureContext, Ineligible, check_departure};
use hexa_core::formation::{PlannerConfig, Task};
use hexa_core::graph::{CommLink, FaceReport, StructureGraph};
use hexa_core::load::{VehicleParams, VehicleState};
use hexa_core::params::ModuleParams;
use hexa_core::road::RoadFrame;
use hexa_core::{Axial, Face, ModuleId};
use hexa_hal::Micros;
use hexa_proto::Heartbeat;

#[derive(Clone, Debug)]
pub struct Peer {
    pub last_heard: Micros,
    pub heartbeat: Heartbeat,
}

/// Slot a module physically occupies according to its reported task and dock states.
pub fn occupied_slot(task: &Task, faces: &[FaceReport; 6]) -> Option<Axial> {
    let engaged = faces.iter().any(|f| f.state.is_engaged());
    let bearing = faces.iter().any(|f| f.state.is_load_bearing());
    match *task {
        Task::Hold { slot } => Some(slot),
        Task::Recycle { from, .. } | Task::Exchange { from } if engaged => Some(from),
        Task::Join { slot } | Task::Recycle { to: slot, .. } if bearing => Some(slot),
        // Partly caught while joining: the slot is physically taken.
        Task::Join { slot } if engaged => Some(slot),
        _ => None,
    }
}

/// Builds the structural graph from the latest heartbeats (and our own status).
pub fn build_graph(
    me: ModuleId,
    own_task: &Task,
    own_faces: &[FaceReport; 6],
    peers: &BTreeMap<ModuleId, Peer>,
    now: Micros,
    timeout: Micros,
) -> StructureGraph {
    let mut g = StructureGraph::new();
    let mut add = |id: ModuleId, task: &Task, faces: &[FaceReport; 6]| {
        g.set_slot(id, occupied_slot(task, faces));
        for f in Face::ALL {
            g.report_face(id, f, faces[f.index() as usize]);
        }
    };
    add(me, own_task, own_faces);
    for (id, p) in peers {
        add(*id, &p.heartbeat.task, &p.heartbeat.faces);
    }
    for (id, p) in peers {
        let age = now.saturating_sub(p.last_heard) as f64 * 1e-6;
        if now.saturating_sub(p.last_heard) <= timeout {
            g.set_comm(me, *id, Some(CommLink { quality: 1.0, age }));
        }
    }
    g
}

/// Neighbours that announce departure and are unloading/unlocking the face that touches us.
pub fn releasing_neighbors(me: ModuleId, peers: &BTreeMap<ModuleId, Peer>) -> BTreeSet<ModuleId> {
    peers
        .iter()
        .filter(|(_, p)| p.heartbeat.task.is_departing())
        .filter(|(_, p)| {
            p.heartbeat
                .faces
                .iter()
                .any(|f| f.partner == Some(me) && matches!(f.state, DockState::Unload | DockState::Unlock | DockState::Depart))
        })
        .map(|(id, _)| *id)
        .collect()
}

pub struct DepartureCheck<'a> {
    pub now: Micros,
    pub member_timeout: Micros,
    pub graph: &'a StructureGraph,
    pub peers: &'a BTreeMap<ModuleId, Peer>,
    pub vehicle: Option<(VehicleParams, VehicleState)>,
    pub frame: &'a RoadFrame,
    pub module: &'a ModuleParams,
    pub planner: &'a PlannerConfig,
}

/// Local re-check of departure eligibility (the departing module's own view).
pub fn may_depart(me: ModuleId, c: &DepartureCheck) -> Result<(), Ineligible> {
    let (wheels, payload) = match &c.vehicle {
        Some((vp, vs)) => (vp.wheel_cells(vs, c.frame, c.planner.wheel_horizon, 0.05), vp.mass * c.module.gravity),
        None => (BTreeSet::new(), 0.0),
    };
    // Silent modules are still in the structure (neighbours report the locks), but nobody
    // knows whether they still lift: they count as contributing nothing, like departing ones.
    let departing: BTreeSet<ModuleId> = c
        .peers
        .iter()
        .filter(|(_, p)| p.heartbeat.task.is_departing() || c.now.saturating_sub(p.last_heard) > c.member_timeout)
        .map(|(id, _)| *id)
        .collect();
    check_departure(
        me,
        &DepartureContext {
            graph: c.graph,
            wheel_cells: &wheels,
            payload_weight: payload,
            module: c.module,
            departing: &departing,
            thrust_reserve: c.planner.thrust_reserve,
            load_margin: c.planner.load_margin,
            min_wheel_links: c.planner.min_wheel_links,
            max_concurrent: c.planner.max_concurrent_moves,
        },
    )
}
