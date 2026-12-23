//! What a module knows about the swarm from heartbeats: peers, the structural graph, and the
//! questions the drone controller asks (who is releasing me, may I depart).

use std::collections::{BTreeMap, BTreeSet};

use hexa_core::docking::DockState;
use hexa_core::eligibility::{DepartureContext, Ineligible, check_departure};
use hexa_core::formation::{Phase, PlannerConfig, Task};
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
            // A module backing out of a failed docking wants no probe of ours to catch it on a
            // face that has not latched. A failed module whose face is latched stays in the
            // structure (a departure re-check failed) and keeps that link.
            let aborting = p.heartbeat.phase == Phase::Failed;
            p.heartbeat.faces.iter().any(|f| {
                f.partner == Some(me)
                    && (matches!(f.state, DockState::Unload | DockState::Unlock | DockState::Depart) || (aborting && !f.state.is_latched()))
            })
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

#[cfg(test)]
mod tests {
    use hexa_core::Term;
    use hexa_proto::Role;
    use nalgebra::Vector3;

    use super::*;

    fn recycling(phase: Phase, toward_me: DockState) -> BTreeMap<ModuleId, Peer> {
        let mut faces = [FaceReport { partner: None, state: DockState::Free }; 6];
        faces[3] = FaceReport { partner: Some(ModuleId(1)), state: toward_me };
        let heartbeat = Heartbeat {
            term: Term(1),
            role: Role::Follower,
            coordinator: Some(ModuleId(0)),
            task: Task::Recycle { from: Axial::new(0, 0), to: Axial::new(6, 0) },
            phase,
            position: Vector3::zeros(),
            velocity: Vector3::zeros(),
            yaw: 0.0,
            energy: 0.9,
            healthy: true,
            rotor_faults: 0,
            faces,
            heard: Vec::new(),
        };
        [(ModuleId(2), Peer { last_heard: 0, heartbeat })].into()
    }

    #[test]
    fn a_neighbour_backing_out_of_a_failed_docking_is_released_even_unlatched() {
        // Our probe sits in its receptacle, its own face never latched: without the abort our
        // spring-forward bolt would catch it on the way out.
        assert!(releasing_neighbors(ModuleId(1), &recycling(Phase::Failed, DockState::Capture)).contains(&ModuleId(2)));
        assert!(releasing_neighbors(ModuleId(1), &recycling(Phase::InProgress, DockState::Capture)).is_empty());
        assert!(releasing_neighbors(ModuleId(1), &recycling(Phase::InProgress, DockState::Unlock)).contains(&ModuleId(2)));
    }

    #[test]
    fn a_failed_module_still_latched_keeps_its_links() {
        // Its departure re-check failed: the planner keeps it in the structure.
        for state in [DockState::LoadBearing, DockState::Lock, DockState::Verify] {
            assert!(releasing_neighbors(ModuleId(1), &recycling(Phase::Failed, state)).is_empty(), "{state:?}");
        }
    }
}
