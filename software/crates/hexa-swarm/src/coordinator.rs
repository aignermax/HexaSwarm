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
    pub vehicle: Option<(VehicleParams, VehicleState)>,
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

        let mut out =
            vec![Message::Coordinator { term: c.term, plan_seq: self.plan_seq, frame: *c.frame, vehicle: c.vehicle.map(|v| v.1) }];
        for (id, task) in &p.tasks {
            if unreachable.contains(id) {
                continue;
            }
            let reported = if *id == c.own.0 { c.own.1.task } else { c.peers.get(id).map(|p| p.heartbeat.task).unwrap_or(Task::Standby) };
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
        if let Some(loads) = load_shares(c) {
            out.push(Message::LoadShare { term: c.term, loads });
        }
        if let Some(reason) = emergency_check(c) {
            out.push(Message::Emergency { term: c.term, reason });
        }
        out
    }
}

/// Feed-forward thrust per module: wheel load on the module under the wheel up to its spare
/// thrust, the rest spread over its load-bearing neighbours.
fn load_shares(c: &CoordinatorInput) -> Option<Vec<(ModuleId, f32)>> {
    let (vp, vs) = c.vehicle?;
    let spare = c.module.spare_thrust(c.planner.thrust_reserve).max(0.0);
    let mut out: BTreeMap<ModuleId, f64> = BTreeMap::new();
    for (cell, load) in vp.loads_by_cell(&vs, c.frame, c.module.gravity) {
        let Some(m) = c.graph.module_at(cell) else { continue };
        let own = load.min(spare);
        *out.entry(m).or_default() += own;
        let rest = load - own;
        let n = c.graph.load_bearing_neighbors(m);
        if rest > 0.0 && !n.is_empty() {
            for (_, nb) in &n {
                *out.entry(*nb).or_default() += rest / n.len() as f64;
            }
        }
    }
    Some(out.into_iter().map(|(m, f)| (m, f as f32)).collect())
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
