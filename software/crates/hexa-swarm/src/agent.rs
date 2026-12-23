//! The swarm agent of one module: membership, election, task acceptance, coordinator duties.

use std::collections::{BTreeMap, BTreeSet};

use hexa_core::eligibility::Ineligible;
use hexa_core::formation::{ModuleStatus, Phase, PlannerConfig, Task};
use hexa_core::graph::{FaceReport, StructureGraph};
use hexa_core::load::{VehicleParams, VehicleState};
use hexa_core::params::ModuleParams;
use hexa_core::road::{RoadFrame, RoadLayout};
use hexa_core::{Axial, ModuleId, Term};
use hexa_hal::Micros;
use hexa_proto::{EmergencyReason, Envelope, Heartbeat, Message, PROTOCOL_VERSION, Role, VEHICLE_ID};
use nalgebra::Vector3;

use crate::coordinator::{CoordinatorInput, CoordinatorState};

/// Age (µs) up to which the vehicle's broadcast state counts as current.
const VEHICLE_FRESH: Micros = 1_000_000;
/// Time constant (s) with which a stale load feed-forward fades out.
const LOAD_FADE: f64 = 1.5;
/// How long (µs) a module keeps predicting a vehicle it no longer hears.
const DEAD_RECKON: Micros = 3_000_000;
use crate::election::{Election, ElectionConfig};
use crate::view::{self, DepartureCheck, Peer};

#[derive(Clone, Debug)]
pub struct SwarmConfig {
    pub roster: Vec<ModuleId>,
    pub layout: RoadLayout,
    pub frame: RoadFrame,
    pub planner: PlannerConfig,
    pub module: ModuleParams,
    pub vehicle: Option<VehicleParams>,
    pub heartbeat_period: Micros,
    pub member_timeout: Micros,
    pub election: ElectionConfig,
    pub initial_task: Task,
}

/// The module's own state, reported by the drone controller.
#[derive(Clone, Copy, Debug)]
pub struct OwnStatus {
    pub position: Vector3<f64>,
    pub velocity: Vector3<f64>,
    pub yaw: f64,
    pub energy: f64,
    pub healthy: bool,
    pub rotor_faults: u8,
    pub faces: [FaceReport; 6],
    pub task: Task,
    pub phase: Phase,
}

#[derive(Clone, Debug)]
pub struct SwarmOutputs {
    pub task: Task,
    pub frame: RoadFrame,
    pub vehicle: Option<VehicleState>,
    /// Feed-forward vertical thrust for carried load (N).
    pub load_ff: f64,
    pub emergency: bool,
    /// Why the emergency was declared, and by whom.
    pub emergency_cause: Option<(ModuleId, EmergencyReason)>,
    pub releasing: BTreeSet<ModuleId>,
    pub departure_ok: Result<(), Ineligible>,
    pub role: Role,
    pub term: Term,
    pub coordinator: Option<ModuleId>,
    pub heard: Vec<ModuleId>,
    /// Slots occupied by modules according to the latest heartbeats (including our own).
    pub occupied: BTreeSet<Axial>,
    /// Which module occupies each of those slots.
    pub occupants: BTreeMap<Axial, ModuleId>,
    pub notes: Vec<String>,
}

pub struct SwarmAgent {
    id: ModuleId,
    cfg: SwarmConfig,
    election: Election,
    peers: BTreeMap<ModuleId, Peer>,
    seq: u32,
    next_heartbeat: Micros,
    task: Task,
    vehicle: Option<(VehicleState, Micros)>,
    load_ff: (f64, Micros),
    emergency: bool,
    emergency_cause: Option<(ModuleId, EmergencyReason)>,
    /// Last load feed-forward applied from a live source, and when.
    applied_ff: (f64, Micros),
    coordinator: CoordinatorState,
}

impl SwarmAgent {
    pub fn new(id: ModuleId, cfg: SwarmConfig, now: Micros) -> Self {
        let election = Election::new(id, cfg.roster.len(), cfg.election, now);
        let task = cfg.initial_task;
        Self {
            id,
            cfg,
            election,
            peers: BTreeMap::new(),
            seq: 0,
            next_heartbeat: now,
            task,
            vehicle: None,
            load_ff: (0.0, 0),
            emergency: false,
            emergency_cause: None,
            applied_ff: (0.0, 0),
            coordinator: CoordinatorState::default(),
        }
    }

    pub fn id(&self) -> ModuleId {
        self.id
    }

    fn envelope(&mut self, now: Micros, body: Message) -> Envelope {
        self.seq = self.seq.wrapping_add(1);
        Envelope { version: PROTOCOL_VERSION, src: self.id, seq: self.seq, sent_us: now, body }
    }

    /// Extra thrust for the wheel load this module carries. Computed locally from the vehicle's
    /// own broadcast when it is heard; otherwise the coordinator's last share, then the last
    /// value fading out (τ = LOAD_FADE) so a radio loss does not drop the load all at once.
    fn load_feed_forward(&mut self, now: Micros, vehicle: Option<&(VehicleParams, VehicleState)>, graph: &StructureGraph) -> f64 {
        let value = if let Some((vp, vs)) = vehicle {
            let shares = crate::coordinator::load_shares(vp, vs, graph, &self.cfg.frame, &self.cfg.module, &self.cfg.planner);
            shares.get(&self.id).copied().unwrap_or(0.0)
        } else if now.saturating_sub(self.load_ff.1) < 500_000 {
            self.load_ff.0
        } else {
            let age = now.saturating_sub(self.applied_ff.1) as f64 * 1e-6;
            return self.applied_ff.0 * (-age / LOAD_FADE).exp();
        };
        self.applied_ff = (value, now);
        value
    }

    fn heard(&self, now: Micros) -> Vec<ModuleId> {
        self.peers.iter().filter(|(_, p)| now.saturating_sub(p.last_heard) <= self.cfg.member_timeout).map(|(id, _)| *id).collect()
    }

    /// One control cycle. `frames` are the envelopes received since the last call.
    pub fn step(&mut self, now: Micros, own: &OwnStatus, frames: Vec<Envelope>) -> (SwarmOutputs, Vec<Envelope>) {
        let mut out_msgs: Vec<Message> = Vec::new();
        self.election.eligible = own.healthy && own.energy > self.cfg.planner.exchange_energy;

        for env in frames {
            if env.src == self.id {
                continue;
            }
            if env.src == VEHICLE_ID {
                if let Message::Vehicle(v) = env.body {
                    self.vehicle = Some((v, now));
                }
                continue;
            }
            match &env.body {
                Message::Heartbeat(hb) => {
                    self.peers.insert(env.src, Peer { last_heard: now, heartbeat: hb.clone() });
                }
                Message::Assign { term, module, task, .. } => {
                    if *module == self.id && *term == self.election.term && self.election.coordinator == Some(env.src) {
                        self.task = *task;
                    }
                }
                Message::LoadShare { term, loads } => {
                    if *term == self.election.term {
                        let mine = loads.iter().find(|(m, _)| *m == self.id).map(|(_, f)| f64::from(*f)).unwrap_or(0.0);
                        self.load_ff = (mine, now);
                    }
                }
                Message::Emergency { term, reason } => {
                    if *term >= self.election.term {
                        self.emergency = true;
                        self.emergency_cause.get_or_insert((env.src, *reason));
                    }
                }
                Message::Coordinator { vehicle, .. } => {
                    if let Some(v) = vehicle
                        && self.vehicle.is_none_or(|(_, t)| now.saturating_sub(t) > 200_000)
                    {
                        self.vehicle = Some((*v, now));
                    }
                    out_msgs.extend(self.election.on_message(env.src, &env.body, now));
                }
                _ => out_msgs.extend(self.election.on_message(env.src, &env.body, now)),
            }
        }
        if self.emergency {
            self.task = Task::Emergency;
        }

        let heard = self.heard(now);
        let quorum = self.election.quorum();
        let (msgs, beat) = self.election.tick(now, heard.len() + 1 >= quorum);
        out_msgs.extend(msgs);

        let graph = view::build_graph(self.id, &own.task, &own.faces, &self.peers, now, self.cfg.member_timeout);
        let vehicle = self.vehicle.filter(|(_, t)| now.saturating_sub(*t) < VEHICLE_FRESH).map(|(v, _)| v);
        // Checks that depend on where the wheels are fail closed: a vehicle once seen stays
        // where it was last seen, and while its state is stale nothing may leave.
        let vehicle_stale = self.vehicle.is_some() && vehicle.is_none();
        let vp = self.cfg.vehicle.zip(self.vehicle.map(|(v, _)| v));

        if beat {
            let own_status = ModuleStatus { task: own.task, phase: own.phase, energy: own.energy, healthy: own.healthy };
            let msgs = self.coordinator.step(&CoordinatorInput {
                term: self.election.term,
                now,
                member_timeout: self.cfg.member_timeout,
                own: (self.id, own_status),
                peers: &self.peers,
                graph: &graph,
                layout: &self.cfg.layout,
                frame: &self.cfg.frame,
                vehicle: vp,
                vehicle_stale,
                module: &self.cfg.module,
                planner: self.cfg.planner,
            });
            for m in &msgs {
                match m {
                    Message::Assign { module, task, .. } if *module == self.id => self.task = *task,
                    Message::LoadShare { loads, .. } => {
                        let mine = loads.iter().find(|(id, _)| *id == self.id).map(|(_, f)| f64::from(*f)).unwrap_or(0.0);
                        self.load_ff = (mine, now);
                    }
                    Message::Emergency { reason, .. } => {
                        self.emergency = true;
                        self.emergency_cause.get_or_insert((self.id, *reason));
                        self.task = Task::Emergency;
                    }
                    _ => {}
                }
            }
            out_msgs.extend(msgs);
        }

        if now >= self.next_heartbeat {
            self.next_heartbeat = now + self.cfg.heartbeat_period;
            out_msgs.push(Message::Heartbeat(Heartbeat {
                term: self.election.term,
                role: self.election.role,
                coordinator: self.election.coordinator,
                task: own.task,
                phase: own.phase,
                position: own.position.cast::<f32>(),
                velocity: own.velocity.cast::<f32>(),
                yaw: own.yaw as f32,
                energy: own.energy as f32,
                healthy: own.healthy,
                rotor_faults: own.rotor_faults,
                faces: own.faces,
                heard: heard.clone(),
            }));
        }

        let departure_ok = if vehicle_stale {
            Err(Ineligible::VehicleStateStale)
        } else {
            view::may_depart(
                self.id,
                &DepartureCheck {
                    now,
                    member_timeout: self.cfg.member_timeout,
                    graph: &graph,
                    peers: &self.peers,
                    vehicle: vp,
                    frame: &self.cfg.frame,
                    module: &self.cfg.module,
                    planner: &self.cfg.planner,
                },
            )
        };
        // Only a current vehicle state gives a load estimate; otherwise the share fades out.
        // A vehicle no longer heard keeps driving: predict it for a while, then let the share fade.
        let estimate = match self.vehicle {
            Some((vs, t)) if now.saturating_sub(t) <= DEAD_RECKON => {
                self.cfg.vehicle.map(|p| (p, vs.predict(now.saturating_sub(t) as f64 * 1e-6)))
            }
            _ => None,
        };
        let load_ff = self.load_feed_forward(now, estimate.as_ref(), &graph);
        let outputs = SwarmOutputs {
            task: self.task,
            frame: self.cfg.frame,
            vehicle,
            load_ff,
            emergency: self.emergency,
            emergency_cause: self.emergency_cause,
            releasing: view::releasing_neighbors(self.id, &self.peers),
            departure_ok,
            role: self.election.role,
            term: self.election.term,
            coordinator: self.election.coordinator,
            heard,
            occupied: graph.modules().filter_map(|m| graph.slot(m)).collect(),
            occupants: graph.modules().filter_map(|m| graph.slot(m).map(|s| (s, m))).collect(),
            notes: if beat { self.coordinator.notes.clone() } else { Vec::new() },
        };
        let envs = out_msgs.into_iter().map(|m| self.envelope(now, m)).collect();
        (outputs, envs)
    }

    /// Latest heartbeat of every peer (for the drone controller and telemetry).
    pub fn peers(&self) -> &BTreeMap<ModuleId, Peer> {
        &self.peers
    }
}
