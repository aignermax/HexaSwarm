//! Formation planning: which slots must be occupied, which module goes where.
//!
//! Pure function of the coordinator's view. Keeps a window of road sections occupied around the
//! vehicle, recycles modules from behind the window to missing slots ahead, sends depleted or
//! faulty modules out for exchange and brings spares in. Every departure passes
//! [`crate::eligibility::check_departure`].

use std::collections::{BTreeMap, BTreeSet};

use serde::{Deserialize, Serialize};

use crate::eligibility::{DepartureContext, check_departure};
use crate::graph::StructureGraph;
use crate::hex::Axial;
use crate::ids::ModuleId;
use crate::load::{VehicleParams, VehicleState};
use crate::params::ModuleParams;
use crate::road::{RoadFrame, RoadLayout};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Task {
    /// Not part of the structure: wait at the standby station (charged spare, or landed).
    Standby,
    /// Fly from standby into an empty slot and dock.
    Join { slot: Axial },
    /// Stay in this slot, docked to all present neighbours.
    Hold { slot: Axial },
    /// Undock from `from`, fly round the formation and dock into `to`.
    Recycle { from: Axial, to: Axial },
    /// Undock and return to the standby station to recharge or be serviced.
    Exchange { from: Axial },
    /// Controlled descent of the whole structure (REQ-SYS-006).
    Emergency,
}

impl Task {
    /// Slot the module occupies or is heading for, if any.
    pub fn target_slot(&self) -> Option<Axial> {
        match *self {
            Task::Join { slot } | Task::Hold { slot } => Some(slot),
            Task::Recycle { to, .. } => Some(to),
            _ => None,
        }
    }

    /// The module is leaving its slot (it no longer counts as structure).
    pub fn is_departing(&self) -> bool {
        matches!(self, Task::Recycle { .. } | Task::Exchange { .. })
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Phase {
    InProgress,
    Complete,
    Failed,
}

/// What the coordinator knows about one module (from its heartbeats).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct ModuleStatus {
    pub task: Task,
    pub phase: Phase,
    /// Remaining usable energy above the reserve, as a fraction of usable energy (0..1).
    pub energy: f64,
    /// No rotor, dock or sensor fault.
    pub healthy: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct PlannerConfig {
    /// Road kept behind the vehicle's rear axle (m).
    pub behind: f64,
    /// Road kept ahead of the vehicle's front axle (m).
    pub ahead: f64,
    /// Length of road formed before any vehicle is present (m).
    pub initial_length: f64,
    /// Energy fraction below which a module is sent out for exchange.
    pub exchange_energy: f64,
    pub max_concurrent_moves: usize,
    pub thrust_reserve: f64,
    pub load_margin: f64,
    pub min_wheel_links: usize,
    /// Seconds of vehicle motion treated as "about to be under a wheel".
    pub wheel_horizon: f64,
}

impl Default for PlannerConfig {
    fn default() -> Self {
        Self {
            behind: 0.6,
            ahead: 1.6,
            initial_length: 2.0,
            exchange_energy: 0.15,
            max_concurrent_moves: 1,
            thrust_reserve: 0.3,
            load_margin: 1.5,
            min_wheel_links: 2,
            wheel_horizon: 1.5,
        }
    }
}

pub struct PlannerInput<'a> {
    pub graph: &'a StructureGraph,
    pub layout: &'a RoadLayout,
    pub frame: &'a RoadFrame,
    pub vehicle: Option<(VehicleParams, VehicleState)>,
    pub modules: &'a BTreeMap<ModuleId, ModuleStatus>,
    pub module_params: &'a ModuleParams,
    pub config: PlannerConfig,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Plan {
    pub tasks: BTreeMap<ModuleId, Task>,
    pub desired: BTreeSet<Axial>,
    pub notes: Vec<String>,
}

/// Station window [from, to] of road that must exist.
pub fn desired_window(input: &PlannerInput) -> (f64, f64) {
    let c = &input.config;
    match &input.vehicle {
        None => (0.0, c.initial_length),
        Some((vp, vs)) => {
            let s = input.layout.station_of(input.frame.world_to_local(&vs.position));
            let rear = s - vp.cg_from_rear - c.behind;
            let front = s + (vp.wheelbase - vp.cg_from_rear) + c.ahead + vs.speed.max(0.0) * 1.0;
            (rear.max(0.0), front.max(c.initial_length))
        }
    }
}

pub fn plan(input: &PlannerInput) -> Plan {
    let mut tasks: BTreeMap<ModuleId, Task> = BTreeMap::new();
    let mut notes = Vec::new();

    // 1. Settle finished tasks.
    for (&m, st) in input.modules {
        let t = match (st.task, st.phase) {
            (Task::Join { slot } | Task::Recycle { to: slot, .. }, Phase::Complete) => Task::Hold { slot },
            (Task::Exchange { .. }, Phase::Complete) => Task::Standby,
            // A module still caught in the structure keeps the slot it physically occupies;
            // only a free one goes back to standby.
            (Task::Recycle { from, to }, Phase::Failed) if input.graph.is_engaged(m) => {
                // Caught where its engaged partners are: still at the slot it left, or at the
                // one it failed to dock into.
                let g = input.graph;
                let near =
                    |slot: Axial| g.engaged_partners(m).iter().filter(|p| g.slot(**p).is_some_and(|s| s.distance(slot) == 1)).count();
                let slot = if near(to) > near(from) { to } else { from };
                let what = if slot == to { "docking" } else { "departure" };
                notes.push(format!("{m}: {what} failed while latched, holding {slot:?}"));
                Task::Hold { slot }
            }
            (Task::Join { slot }, Phase::Failed) if input.graph.is_engaged(m) => {
                notes.push(format!("{m}: join failed while latched, holding {slot:?}"));
                Task::Hold { slot }
            }
            (Task::Join { .. } | Task::Recycle { .. }, Phase::Failed) => {
                notes.push(format!("{m}: move failed, returning to standby"));
                Task::Standby
            }
            (t, _) => t,
        };
        tasks.insert(m, t);
    }
    if tasks.values().any(|t| *t == Task::Emergency) {
        tasks.values_mut().for_each(|t| *t = Task::Emergency);
        return Plan { tasks, desired: BTreeSet::new(), notes };
    }

    let (from, to) = desired_window(input);
    let desired: BTreeSet<Axial> = input.layout.sections_between(from, to).flat_map(|s| s.cells.iter().copied()).collect();
    let held: BTreeMap<Axial, ModuleId> =
        tasks.iter().filter_map(|(m, t)| if let Task::Hold { slot } = t { Some((*slot, *m)) } else { None }).collect();
    let mut claimed: BTreeSet<Axial> = tasks.values().filter_map(Task::target_slot).collect();
    let mut departing: BTreeSet<ModuleId> = tasks.iter().filter(|(_, t)| t.is_departing()).map(|(m, _)| *m).collect();
    let mut moves = tasks.values().filter(|t| matches!(t, Task::Join { .. } | Task::Recycle { .. } | Task::Exchange { .. })).count();

    let (wheel_cells, payload) = match &input.vehicle {
        Some((vp, vs)) => (vp.wheel_cells(vs, input.frame, input.config.wheel_horizon, 0.05), vp.mass * input.module_params.gravity),
        None => (BTreeSet::new(), 0.0),
    };
    let ok = |m: ModuleId, departing: &BTreeSet<ModuleId>| {
        check_departure(
            m,
            &DepartureContext {
                graph: input.graph,
                wheel_cells: &wheel_cells,
                payload_weight: payload,
                module: input.module_params,
                departing,
                thrust_reserve: input.config.thrust_reserve,
                load_margin: input.config.load_margin,
                min_wheel_links: input.config.min_wheel_links,
                max_concurrent: input.config.max_concurrent_moves,
            },
        )
    };

    // 2. Exchange depleted or faulty modules when it is safe. A module that is merely low and
    // holds a slot of the window waits until a spare can take the slot: leaving would open a
    // hole in the road. Below a third of the exchange threshold, or faulty, it leaves anyway,
    // while it still has the energy to reach a pad. Holes already open have a spare's claim
    // first, so they count against the spares too.
    let spares = tasks
        .iter()
        .filter(|(m, t)| **t == Task::Standby && input.modules[*m].healthy)
        .filter(|(m, _)| input.modules[*m].energy >= 2.0 * input.config.exchange_energy)
        .count();
    let mut exchanges_planned = desired.iter().filter(|s| !claimed.contains(s)).count();
    for (&slot, &m) in &held {
        let st = &input.modules[&m];
        let needs_out = st.energy < input.config.exchange_energy || !st.healthy;
        let can_wait = st.healthy && st.energy >= input.config.exchange_energy / 3.0;
        if needs_out && can_wait && desired.contains(&slot) && exchanges_planned >= spares {
            notes.push(format!("{m}: exchange waits for a spare"));
            continue;
        }
        if needs_out && moves < input.config.max_concurrent_moves {
            match ok(m, &departing) {
                Ok(()) => {
                    exchanges_planned += 1;
                    tasks.insert(m, Task::Exchange { from: slot });
                    departing.insert(m);
                    claimed.remove(&slot);
                    moves += 1;
                }
                Err(why) => notes.push(format!("{m}: exchange deferred ({why:?})")),
            }
        }
    }

    // 3. Fill missing slots, nearest to the existing structure and lowest station first.
    let occupied: BTreeSet<Axial> = held.keys().copied().filter(|s| claimed.contains(s)).collect();
    let mut missing: Vec<Axial> = desired
        .iter()
        .copied()
        .filter(|s| !claimed.contains(s))
        .filter(|s| occupied.is_empty() || s.neighbors().any(|(_, n)| occupied.contains(&n)))
        .collect();
    if occupied.is_empty() && missing.is_empty() {
        missing = desired.iter().copied().filter(|s| !claimed.contains(s)).take(1).collect();
    }
    if occupied.is_empty() {
        // Seed: start at the lowest station so the structure grows forward.
        missing.sort_by(|a, b| input.layout.station_of_cell(*a).total_cmp(&input.layout.station_of_cell(*b)));
        missing.truncate(1);
    } else {
        missing.sort_by(|a, b| input.layout.station_of_cell(*a).total_cmp(&input.layout.station_of_cell(*b)));
    }

    for target in missing {
        if moves >= input.config.max_concurrent_moves {
            break;
        }
        // Prefer a charged, healthy spare; otherwise recycle the rearmost surplus module.
        let spare = tasks
            .iter()
            .filter(|(m, t)| **t == Task::Standby && input.modules[*m].healthy)
            .filter(|(m, _)| input.modules[*m].energy >= 2.0 * input.config.exchange_energy)
            .max_by(|a, b| input.modules[a.0].energy.total_cmp(&input.modules[b.0].energy))
            .map(|(m, _)| *m);
        if let Some(m) = spare {
            tasks.insert(m, Task::Join { slot: target });
            claimed.insert(target);
            moves += 1;
            continue;
        }
        let mut surplus: Vec<(Axial, ModuleId)> = held
            .iter()
            .filter(|(s, m)| !desired.contains(*s) && !departing.contains(*m))
            // A module due out is not moved forward, however far behind the window it sits.
            .filter(|(_, m)| input.modules[*m].healthy && input.modules[*m].energy >= input.config.exchange_energy)
            .map(|(s, m)| (*s, *m))
            .collect();
        surplus.sort_by(|a, b| input.layout.station_of_cell(a.0).total_cmp(&input.layout.station_of_cell(b.0)));
        let mut refused = Vec::new();
        let candidate = surplus.into_iter().find(|(_, m)| match ok(*m, &departing) {
            Ok(()) => true,
            Err(why) => {
                refused.push(format!("{m} {why:?}"));
                false
            }
        });
        if let Some((from, m)) = candidate {
            tasks.insert(m, Task::Recycle { from, to: target });
            departing.insert(m);
            claimed.insert(target);
            moves += 1;
        } else {
            let why = if refused.is_empty() { "no surplus behind the window".to_string() } else { refused.join(", ") };
            notes.push(format!("slot {target:?} missing: no spare and no eligible surplus module ({why})"));
            break;
        }
    }
    Plan { tasks, desired, notes }
}

#[cfg(test)]
mod tests;
