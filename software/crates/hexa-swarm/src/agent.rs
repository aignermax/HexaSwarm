//! The swarm agent of one module: membership, election, task acceptance, coordinator duties.

use std::collections::{BTreeMap, BTreeSet};

use hexa_core::authority::{authority_on_deck, deck_offset, movement_authority};
use hexa_core::eligibility::Ineligible;
use hexa_core::formation::{ModuleStatus, Phase, PlannerConfig, Task};
use hexa_core::graph::{FaceReport, StructureGraph};
use hexa_core::load::{LoadEvidence, VehicleParams, VehicleState, feed_forward};
use hexa_core::params::ModuleParams;
use hexa_core::road::{RoadFrame, RoadLayout};
use hexa_core::{Axial, ModuleId, Term};
use hexa_hal::Micros;
use hexa_proto::{EmergencyReason, Envelope, Heartbeat, Message, PROTOCOL_VERSION, Role, VEHICLE_ID};
use nalgebra::{Vector2, Vector3};

use crate::coordinator::{CoordinatorInput, CoordinatorState};

/// Age (µs) up to which the vehicle's broadcast state counts as current.
const VEHICLE_FRESH: Micros = 1_000_000;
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
    /// Coordinator only, with a fresh vehicle state: station the vehicle's front axle may reach
    /// (`hexa_core::authority`).
    pub authority: Option<f64>,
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

    /// Extra thrust for the wheel load this module carries: gathers the evidence and leaves the
    /// rules to `hexa_core::load::feed_forward`. The module's own vehicle state (heard directly
    /// or relayed) comes first; the coordinator's share is used only without one.
    fn load_feed_forward(&mut self, now: Micros, graph: &StructureGraph) -> f64 {
        let secs = |t: Micros| now.saturating_sub(t) as f64 * 1e-6;
        let evidence = match (self.cfg.vehicle, self.vehicle) {
            (Some(vp), Some((vs, t))) => {
                let age = secs(t);
                let share = |s: &VehicleState| {
                    let all = crate::coordinator::load_shares(&vp, s, graph, &self.cfg.frame, &self.cfg.module, &self.cfg.planner);
                    all.get(&self.id).copied().unwrap_or(0.0)
                };
                LoadEvidence::Vehicle { age, predicted: share(&vs.predict(age)) }
            }
            (_, None) if self.load_ff.1 > 0 => LoadEvidence::Coordinator { age: secs(self.load_ff.1), share: self.load_ff.0 },
            _ => LoadEvidence::None,
        };
        let (value, confirmed) = feed_forward(evidence, self.applied_ff.0, secs(self.applied_ff.1));
        if confirmed {
            self.applied_ff = (value, now);
        }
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
                    // Keep whichever state is newest at its source: the relay says how old it is.
                    if let Some((v, age_us)) = vehicle {
                        let at = now.saturating_sub(Micros::from(*age_us));
                        if self.vehicle.is_none_or(|(_, t)| at > t) {
                            self.vehicle = Some((*v, at));
                        }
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
        // The structure floats centimetres off its lattice and the vehicle moves with it: the
        // emergency, departure and authority checks ask which cells the wheels stand on with
        // the vehicle's place on the deck.
        let placed: Vec<_> = self
            .peers
            .iter()
            .map(|(id, p)| (*id, p.heartbeat.position.cast::<f64>()))
            .chain(std::iter::once((self.id, own.position)))
            .filter_map(|(id, p)| graph.slot(id).filter(|_| !graph.load_bearing_neighbors(id).is_empty()).map(|s| (s, p)))
            .collect();
        let offset = deck_offset(&self.cfg.frame, placed);
        let shift = self.cfg.frame.local_to_world(offset) - self.cfg.frame.local_to_world(Vector2::zeros());
        let on_deck = |v: VehicleState| VehicleState { position: v.position - shift, ..v };
        let vp = self.cfg.vehicle.zip(self.vehicle.map(|(v, _)| on_deck(v)));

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
                vehicle_age: self.vehicle.map_or(0, |(_, t)| now.saturating_sub(t)),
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
        // The feed-forward keeps the lattice position: it should rather come early than late,
        // and a deck pushed ahead by the vehicle climbing on must not lose it.
        let load_ff = self.load_feed_forward(now, &graph);
        let authority = match (self.election.role, self.cfg.vehicle, vehicle) {
            (Role::Coordinator, Some(params), Some(state)) => {
                let front = params.wheel_positions(&on_deck(state))[..2]
                    .iter()
                    .map(|w| self.cfg.layout.station_of(self.cfg.frame.world_to_local(w)))
                    .fold(f64::MIN, f64::max);
                let silent: BTreeSet<ModuleId> = self
                    .peers
                    .iter()
                    .filter(|(_, p)| now.saturating_sub(p.last_heard) > self.cfg.member_timeout)
                    .map(|(id, _)| *id)
                    .collect();
                let granted = movement_authority(&self.cfg.layout, &graph, front, self.cfg.planner.min_wheel_links, &silent);
                Some(authority_on_deck(&self.cfg.layout, granted, offset))
            }
            _ => None,
        };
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
            authority,
        };
        let envs = out_msgs.into_iter().map(|m| self.envelope(now, m)).collect();
        (outputs, envs)
    }

    /// Latest heartbeat of every peer (for the drone controller and telemetry).
    pub fn peers(&self) -> &BTreeMap<ModuleId, Peer> {
        &self.peers
    }
}
