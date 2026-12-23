//! Coordinator duties: plan the formation, hand out tasks, share the payload load, detect
//! conditions that require a controlled emergency.

use std::collections::{BTreeMap, BTreeSet};

use hexa_core::formation::{ModuleStatus, Phase, PlannerConfig, PlannerInput, Task, plan};
use hexa_core::graph::StructureGraph;
use hexa_core::load::{VehicleParams, VehicleState};
use hexa_core::params::ModuleParams;
use hexa_core::road::{RoadFrame, RoadLayout};
use hexa_core::{ModuleId, Term};
use hexa_hal::Micros;
use hexa_proto::{EmergencyReason, Message};

use crate::view::Peer;

/// How long an assignment overrides the module's reported task before we trust the report again.
const ASSIGN_GRACE: Micros = 1_500_000;

#[derive(Clone, Debug, Default)]
pub struct CoordinatorState {
    pub plan_seq: u32,
    /// Last task sent per module and when.
    assigned: BTreeMap<ModuleId, (Task, Micros)>,
    pub notes: Vec<String>,
}

pub struct CoordinatorInput<'a> {
    pub term: Term,
    pub now: Micros,
    pub member_timeout: Micros,
    pub own: (ModuleId, ModuleStatus),
    pub peers: &'a BTreeMap<ModuleId, Peer>,
    pub graph: &'a StructureGraph,
    pub layout: &'a RoadLayout,
    pub frame: &'a RoadFrame,
    /// Vehicle as last known. When `vehicle_stale`, the state is older than the freshness
    /// limit: it is still used for load and emergency checks, but no module may be sent away.
    pub vehicle: Option<(VehicleParams, VehicleState)>,
    pub vehicle_stale: bool,
    /// Age of that state (µs), relayed with it.
    pub vehicle_age: u64,
    pub module: &'a ModuleParams,
    pub planner: PlannerConfig,
}

impl CoordinatorState {
    pub fn step(&mut self, c: &CoordinatorInput) -> Vec<Message> {
        let mut statuses: BTreeMap<ModuleId, ModuleStatus> = BTreeMap::new();
        let mut unreachable = BTreeSet::new();
        statuses.insert(c.own.0, c.own.1);
        for (id, p) in c.peers {
            let hb = &p.heartbeat;
            let mut st = ModuleStatus { task: hb.task, phase: hb.phase, energy: f64::from(hb.energy), healthy: hb.healthy };
            if let Some((t, at)) = self.assigned.get(id)
                && *t != hb.task
                && c.now.saturating_sub(*at) < ASSIGN_GRACE
            {
                st = ModuleStatus { task: *t, phase: Phase::InProgress, ..st };
            }
            if c.now.saturating_sub(p.last_heard) > c.member_timeout {
                unreachable.insert(*id);
                // Silent modules keep doing what they did (local autonomy): never re-plan them.
                st.healthy = true;
                st.phase = Phase::InProgress;
            }
            statuses.insert(*id, st);
        }

        let p = plan(&PlannerInput {
            graph: c.graph,
            layout: c.layout,
            frame: c.frame,
            vehicle: c.vehicle,
            modules: &statuses,
            module_params: c.module,
            config: c.planner,
        });
        self.notes = p.notes.clone();
        self.plan_seq = self.plan_seq.wrapping_add(1);

        let relayed = if c.vehicle_stale { None } else { c.vehicle.map(|v| (v.1, c.vehicle_age.min(u64::from(u32::MAX)) as u32)) };
        let mut out = vec![Message::Coordinator { term: c.term, plan_seq: self.plan_seq, frame: *c.frame, vehicle: relayed }];
        for (id, task) in &p.tasks {
            if unreachable.contains(id) {
                continue;
            }
            let reported = if *id == c.own.0 { c.own.1.task } else { c.peers.get(id).map(|p| p.heartbeat.task).unwrap_or(Task::Standby) };
            if c.vehicle_stale && task.is_departing() && !reported.is_departing() {
                self.notes.push(format!("{id}: departure held back, vehicle state stale"));
                continue;
            }
            if *task != reported {
                let resend = self.assigned.get(id).is_none_or(|(t, at)| t != task || c.now.saturating_sub(*at) > 300_000);
                if resend {
                    self.assigned.insert(*id, (*task, c.now));
                    out.push(Message::Assign { term: c.term, plan_seq: self.plan_seq, module: *id, task: *task });
                }
            } else {
                self.assigned.remove(id);
            }
        }
        // A stale state gives no shares: modules then dead-reckon on their own and fade out.
        if let Some((vp, vs)) = c.vehicle.filter(|_| !c.vehicle_stale) {
            let loads = load_shares(&vp, &vs, c.graph, c.frame, c.module, &c.planner);
            out.push(Message::LoadShare { term: c.term, loads: loads.into_iter().map(|(m, f)| (m, f as f32)).collect() });
        }
        if let Some(reason) = emergency_check(c) {
            out.push(Message::Emergency { term: c.term, reason });
        }
        out
    }
}

/// Feed-forward thrust per module: wheel load on the module under the wheel up to its spare
/// thrust, the rest spread over its load-bearing neighbours. Every module evaluates this on its
/// own view; the coordinator also broadcasts it for modules that do not hear the vehicle.
pub fn load_shares(
    vp: &VehicleParams,
    vs: &VehicleState,
    graph: &StructureGraph,
    frame: &RoadFrame,
    module: &ModuleParams,
    planner: &PlannerConfig,
) -> BTreeMap<ModuleId, f64> {
    let spare = module.spare_thrust(planner.thrust_reserve).max(0.0);
    let mut out: BTreeMap<ModuleId, f64> = BTreeMap::new();
    for (cell, load) in vp.loads_by_cell(vs, frame, module.gravity) {
        let Some(m) = graph.module_at(cell) else { continue };
        let own = load.min(spare);
        *out.entry(m).or_default() += own;
        let rest = load - own;
        let n = graph.load_bearing_neighbors(m);
        if rest > 0.0 && !n.is_empty() {
            for (_, nb) in &n {
                *out.entry(*nb).or_default() += rest / n.len() as f64;
            }
        }
    }
    out
}

/// Conditions that make continued operation unsafe while the vehicle is on the structure.
fn emergency_check(c: &CoordinatorInput) -> Option<EmergencyReason> {
    let (vp, vs) = c.vehicle?;
    let cells: Vec<_> = vp.loads_by_cell(&vs, c.frame, c.module.gravity).into_keys().filter(|cell| c.layout.contains(*cell)).collect();
    if cells.is_empty() {
        return None;
    }
    let holders: Vec<ModuleId> = cells.iter().filter_map(|cell| c.graph.module_at(*cell)).collect();
    if holders.len() < cells.len() {
        return Some(EmergencyReason::StructureBroken);
    }
    let comp = c.graph.load_bearing_component(holders[0], None);
    if holders.iter().any(|h| !comp.contains(h)) {
        return Some(EmergencyReason::StructureBroken);
    }
    let spare = comp.len() as f64 * c.module.spare_thrust(0.0);
    if spare < vp.mass * c.module.gravity {
        return Some(EmergencyReason::ThrustMarginLost);
    }
    None
}

#[cfg(test)]
mod tests {
    use hexa_core::docking::DockState;
    use hexa_core::graph::FaceReport;
    use hexa_core::graph::fixtures::docked_platform;
    use hexa_core::params::fixtures;
    use hexa_core::{Axial, Face};
    use hexa_proto::{Heartbeat, Role};
    use nalgebra::Vector3;

    use super::*;

    const PITCH: f64 = 0.504;

    /// A 3 m platform with the car parked 1.8 m along it: the planner wants to recycle the
    /// rearmost module to the front.
    fn recycle_situation(vehicle_stale: bool) -> Vec<Message> {
        let layout = RoadLayout::straight(12.0, PITCH);
        let frame = RoadFrame { origin: Vector3::new(0.0, 0.0, 3.0), yaw: 0.0, pitch: PITCH };
        let cells: Vec<Axial> = layout.sections_between(0.0, 3.0).flat_map(|s| s.cells.clone()).collect();
        let graph = docked_platform(&cells);
        let module = fixtures::module();
        let peers: BTreeMap<ModuleId, Peer> = cells
            .iter()
            .enumerate()
            .skip(1)
            .map(|(i, c)| {
                let id = ModuleId(i as u16);
                let faces = Face::ALL.map(|f| graph.face(id, f).unwrap_or(FaceReport { partner: None, state: DockState::Free }));
                let heartbeat = Heartbeat {
                    term: Term(1),
                    role: Role::Follower,
                    coordinator: Some(ModuleId(0)),
                    task: Task::Hold { slot: *c },
                    phase: Phase::InProgress,
                    position: Vector3::zeros(),
                    velocity: Vector3::zeros(),
                    yaw: 0.0,
                    energy: 0.9,
                    healthy: true,
                    rotor_faults: 0,
                    faces,
                    heard: Vec::new(),
                };
                (id, Peer { last_heard: 1_000_000, heartbeat })
            })
            .collect();
        let car = VehicleParams { mass: 2.5, wheelbase: 0.26, track: 0.2, cg_height: 0.06, cg_from_rear: 0.13 };
        let at =
            VehicleState { position: Vector3::new(1.8, PITCH * 3f64.sqrt() / 4.0, 3.0), yaw: 0.0, speed: 0.5, accel: 0.0, yaw_rate: 0.0 };
        let own = ModuleStatus { task: Task::Hold { slot: cells[0] }, phase: Phase::InProgress, energy: 0.9, healthy: true };
        CoordinatorState::default().step(&CoordinatorInput {
            term: Term(1),
            now: 1_000_000,
            member_timeout: 600_000,
            own: (ModuleId(0), own),
            peers: &peers,
            graph: &graph,
            layout: &layout,
            frame: &frame,
            vehicle: Some((car, at)),
            vehicle_stale,
            vehicle_age: if vehicle_stale { 2_000_000 } else { 50_000 },
            module: &module,
            planner: PlannerConfig::default(),
        })
    }

    #[test]
    fn stale_vehicle_state_sends_no_load_shares_and_no_relay() {
        let msgs = recycle_situation(true);
        assert!(!msgs.iter().any(|m| matches!(m, Message::LoadShare { .. })));
        assert!(msgs.iter().any(|m| matches!(m, Message::Coordinator { vehicle: None, .. })));
        let fresh = recycle_situation(false);
        assert!(fresh.iter().any(|m| matches!(m, Message::LoadShare { .. })));
        assert!(fresh.iter().any(|m| matches!(m, Message::Coordinator { vehicle: Some((_, 50_000)), .. })));
    }

    fn departures(msgs: &[Message]) -> usize {
        msgs.iter().filter(|m| matches!(m, Message::Assign { task, .. } if task.is_departing())).count()
    }

    #[test]
    fn current_vehicle_state_allows_recycling() {
        assert_eq!(departures(&recycle_situation(false)), 1);
    }

    #[test]
    fn stale_vehicle_state_sends_no_module_away() {
        let msgs = recycle_situation(true);
        assert_eq!(departures(&msgs), 0);
        assert!(msgs.iter().any(|m| matches!(m, Message::Coordinator { vehicle: None, .. })), "a stale state is not relayed");
    }
}
