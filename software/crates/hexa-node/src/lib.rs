//! The complete software of one module, wired to any [`ModuleHal`].
//!
//! The same [`ModuleSoftware`] runs in the in-process simulation (one instance per module, each
//! with its own `SimHal`), in lock-step SIL over UDP, and on the module's companion computer.

use hexa_core::ModuleId;
use hexa_core::docking::DockState;
use hexa_core::formation::{Phase, Task};
use hexa_core::graph::FaceReport;
use hexa_drone::{Directive, DroneConfig, DroneController, DroneReport, Stage};
use hexa_hal::ModuleHal;
use hexa_proto::{Role, decode, encode};
use hexa_swarm::{OwnStatus, SwarmAgent, SwarmConfig, SwarmOutputs};

/// What the module reports about itself for telemetry and recordings.
#[derive(Clone, Debug, PartialEq)]
pub struct Telemetry {
    pub role: Role,
    pub term: u64,
    pub coordinator: Option<ModuleId>,
    pub task: Task,
    pub phase: Phase,
    pub stage: Stage,
    pub faces: [FaceReport; 6],
    pub heard: Vec<ModuleId>,
    pub emergency: bool,
    pub emergency_cause: Option<(ModuleId, hexa_proto::EmergencyReason)>,
    pub notes: Vec<String>,
    /// Movement authority granted to the vehicle while this node coordinates (m of road).
    pub authority: Option<f64>,
    pub decode_errors: u64,
}

pub struct ModuleSoftware {
    swarm: SwarmAgent,
    drone: DroneController,
    last: Option<DroneReport>,
    telemetry: Telemetry,
}

impl ModuleSoftware {
    pub fn new(id: ModuleId, swarm: SwarmConfig, drone: DroneConfig, now_us: u64) -> Self {
        let initial = swarm.initial_task;
        let params = swarm.module.clone();
        let telemetry = Telemetry {
            role: Role::Follower,
            term: 0,
            coordinator: None,
            task: initial,
            phase: Phase::InProgress,
            stage: Stage::Landed,
            faces: [FaceReport { partner: None, state: DockState::Free }; 6],
            heard: Vec::new(),
            emergency: false,
            emergency_cause: None,
            notes: Vec::new(),
            authority: None,
            decode_errors: 0,
        };
        Self { swarm: SwarmAgent::new(id, swarm, now_us), drone: DroneController::new(params, drone, initial), last: None, telemetry }
    }

    /// For scenarios that start with an already assembled platform in the air.
    pub fn start_docked(&mut self) {
        self.drone.start_docked();
    }

    pub fn debug_line(&self) -> Option<String> {
        self.drone.debug_line()
    }

    pub fn telemetry(&self) -> &Telemetry {
        &self.telemetry
    }

    pub fn swarm(&self) -> &SwarmAgent {
        &self.swarm
    }

    /// One companion-computer cycle.
    pub fn step(&mut self, hal: &mut impl ModuleHal, dt: f64) -> SwarmOutputs {
        let now = hal.now_us();
        let mut frames = Vec::new();
        while let Some(bytes) = hal.recv() {
            match decode(&bytes) {
                Ok(e) => frames.push(e),
                Err(_) => self.telemetry.decode_errors += 1,
            }
        }
        let own = match &self.last {
            Some(r) => OwnStatus {
                position: r.position,
                velocity: r.velocity,
                yaw: r.yaw,
                energy: r.energy,
                healthy: r.healthy,
                rotor_faults: r.rotor_faults,
                faces: r.faces,
                task: r.task,
                phase: r.phase,
            },
            None => {
                let nav = hal.nav();
                OwnStatus {
                    position: nav.position,
                    velocity: nav.velocity,
                    yaw: 0.0,
                    energy: hal.battery().energy_fraction,
                    healthy: true,
                    rotor_faults: 0,
                    faces: self.telemetry.faces,
                    task: self.telemetry.task,
                    phase: Phase::InProgress,
                }
            }
        };
        let (out, envelopes) = self.swarm.step(now, &own, frames);
        let directive = Directive {
            task: out.task,
            frame: out.frame,
            load_ff: out.load_ff,
            emergency: out.emergency,
            releasing: out.releasing.clone(),
            departure_ok: out.departure_ok.is_ok(),
            occupied: out.occupied.clone(),
            occupants: out.occupants.clone(),
        };
        let report = self.drone.step(hal, &directive, dt);
        for e in &envelopes {
            hal.send(&encode(e));
        }
        self.telemetry = Telemetry {
            role: out.role,
            term: out.term.0,
            coordinator: out.coordinator,
            task: report.task,
            phase: report.phase,
            stage: report.stage,
            faces: report.faces,
            heard: out.heard.clone(),
            emergency: out.emergency,
            emergency_cause: out.emergency_cause,
            notes: if out.notes.is_empty() { std::mem::take(&mut self.telemetry.notes) } else { out.notes.clone() },
            decode_errors: self.telemetry.decode_errors,
            authority: out.authority,
        };
        self.last = Some(report);
        out
    }
}
