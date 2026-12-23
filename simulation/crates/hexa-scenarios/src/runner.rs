//! Runs a scenario: one `ModuleSoftware` per module, each stepped through its own `SimHal`
//! at 50 Hz, physics at 1 kHz, metrics at 100 Hz, recording at 30 Hz.

use std::collections::{BTreeMap, BTreeSet};
use std::time::Instant;

use hexa_core::ModuleId;
use hexa_core::formation::{Phase, Task};
use hexa_drone::{DroneConfig, Stage};
use hexa_node::ModuleSoftware;
use hexa_proto::Role;
use hexa_sim::SimWorld;
use hexa_sim::faults::Fault;
use hexa_sim::recording::{Recorder, RecordingHeader};
use hexa_sim::vehicle::DriverInput;
use hexa_swarm::SwarmConfig;
use nalgebra::Vector3;
use serde::Serialize;

use crate::driver::{Authority, Cruise, Steering};
use crate::metrics::Metrics;
use crate::setup::{DriverMode, Event, Setup, WheelFault};

/// Companion computer period (50 Hz) and metric sampling period (100 Hz).
pub const COMPANION_PERIOD: f64 = 0.02;
pub const SAMPLE_PERIOD: f64 = 0.01;

#[derive(Clone, Debug, Serialize)]
pub struct CriterionResult {
    pub name: String,
    pub verifies: String,
    pub passed: bool,
    pub detail: String,
}

#[derive(Debug, Serialize)]
pub struct RunResult {
    pub id: String,
    pub title: String,
    pub description: String,
    pub seed: u64,
    pub passed: bool,
    pub criteria: Vec<CriterionResult>,
    pub metrics: Metrics,
    pub parameter_notes: Vec<String>,
    #[serde(skip)]
    pub recording: Option<Recorder>,
}

pub struct RunOptions {
    pub record: bool,
    pub record_rate: f64,
}

impl Default for RunOptions {
    fn default() -> Self {
        Self { record: true, record_rate: 30.0 }
    }
}

/// World + software of a running scenario; also used by the browser build, step by step.
pub struct Session {
    pub setup: Setup,
    pub world: SimWorld,
    pub software: BTreeMap<ModuleId, ModuleSoftware>,
    pub metrics: Metrics,
    pub recorder: Option<Recorder>,
    pub driver: DriverMode,
    cruise: Cruise,
    /// Movement authority as the vehicle last heard it from the coordinator. The simulation
    /// reads it from the coordinator's telemetry, like the emergency flag; the radio message to
    /// the vehicle is not modelled yet.
    authority: Authority,
    steps: u64,
    next_event: usize,
    seen: BTreeSet<(ModuleId, String)>,
    last_plan_notes: Vec<String>,
    crashed: BTreeSet<ModuleId>,
    recognised: Option<ModuleId>,
    /// Time and module of an injected coordinator loss, until a successor is recognised.
    lost_at: Option<(f64, ModuleId)>,
    /// Module whose radio was cut under the wheel, and when, until most others stop hearing it.
    radio_victim: Option<(f64, ModuleId)>,
    /// Where every module was when the first emergency was seen (truth).
    pub(crate) emergency_poses: Option<BTreeMap<ModuleId, nalgebra::Vector3<f64>>>,
}

impl Session {
    pub fn new(mut setup: Setup, opts: &RunOptions) -> Self {
        setup.events.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut world = SimWorld::new(setup.sim.clone());
        for (c, h) in &setup.statics {
            world.add_static_box(*c, *h);
        }
        for (c, h) in &setup.wheel_plates {
            world.add_wheel_plate(*c, *h);
        }
        let roster: Vec<ModuleId> = setup.modules.iter().map(|m| ModuleId(m.id)).collect();
        let mut software = BTreeMap::new();
        for m in &setup.modules {
            let id = ModuleId(m.id);
            match (m.in_slot, m.task.target_slot()) {
                (true, Some(slot)) => world.add_module(id, setup.module.clone(), setup.frame.slot_world(slot), setup.frame.yaw, m.energy),
                _ => world.add_landed_module(id, setup.module.clone(), m.home.x, m.home.y, m.energy),
            }
            let cfg = SwarmConfig {
                roster: roster.clone(),
                layout: setup.layout.clone(),
                frame: setup.frame,
                planner: setup.planner,
                module: setup.module.clone(),
                vehicle: setup.vehicle.map(|v| v.0.body),
                heartbeat_period: 200_000,
                member_timeout: 600_000,
                election: Default::default(),
                initial_task: m.task,
            };
            let mut sw = ModuleSoftware::new(id, cfg, DroneConfig::with_home(m.home, setup.frame.pitch), 0);
            if m.in_slot {
                sw.start_docked();
            }
            software.insert(id, sw);
        }
        if let Some((vp, cg, yaw)) = setup.vehicle {
            world.add_vehicle(vp, cg, yaw);
        }
        let recorder = opts.record.then(|| {
            let g = &setup.module.geometry;
            Recorder::new(
                RecordingHeader {
                    scenario: setup.id.clone(),
                    seed: setup.sim.seed,
                    flat_to_flat: g.flat_to_flat,
                    body_height: g.body_height,
                    rotor_positions: (0..g.rotor_count).map(|i| g.rotor_position(i).cast::<f32>().into()).collect(),
                    rotor_diameter: g.rotor_diameter,
                    vehicle: setup.vehicle.map(|v| [v.0.chassis_length, v.0.chassis_width, v.0.chassis_height, v.0.wheel_radius]),
                    statics: world.statics.clone(),
                },
                opts.record_rate,
            )
        });
        let vx = setup.vehicle.map(|v| v.1.x).unwrap_or(0.0);
        let metrics = Metrics { min_energy: 1.0, vehicle_start_x: vx, vehicle_end_x: vx, vehicle_min_z: f64::MAX, ..Default::default() };
        Self {
            setup,
            world,
            software,
            metrics,
            recorder,
            driver: DriverMode::Manual(DriverInput::default()),
            cruise: Cruise::default(),
            authority: Authority::default(),
            steps: 0,
            next_event: 0,
            seen: BTreeSet::new(),
            last_plan_notes: Vec::new(),
            crashed: BTreeSet::new(),
            recognised: None,
            lost_at: None,
            radio_victim: None,
            emergency_poses: None,
        }
    }

    pub fn time(&self) -> f64 {
        self.world.time
    }

    /// One physics step (1 ms), with software, driver, metrics and recording when due.
    pub fn step(&mut self) {
        let t = self.world.time;
        while self.next_event < self.setup.events.len() && self.setup.events[self.next_event].0 <= t {
            let e = self.setup.events[self.next_event].1.clone();
            self.apply_event(e);
            self.next_event += 1;
        }
        let every = |period: f64| ((period / self.world.cfg.dt).round() as u64).max(1);
        let (companion, sample) = (every(COMPANION_PERIOD), every(SAMPLE_PERIOD));
        if self.steps.is_multiple_of(companion) {
            let dt = self.world.cfg.dt * companion as f64;
            for (id, sw) in self.software.iter_mut() {
                if let Some(mut hal) = self.world.hal_snapshot(*id) {
                    sw.step(&mut hal, dt);
                    self.world.apply_hal(hal);
                }
            }
            self.drive(dt);
            self.observe_software();
            self.observe_loss_detection();
            crate::debug::trace(self);
        }
        self.world.step();
        self.steps += 1;
        if self.steps.is_multiple_of(sample) {
            self.sample();
        }
        if self.recorder.as_ref().is_some_and(|r| r.due(self.world.time)) {
            let frame = crate::overlay::frame(self);
            if let Some(r) = self.recorder.as_mut() {
                r.push(frame);
            }
        }
    }

    pub fn apply_event(&mut self, e: Event) {
        match e {
            Event::Fault(f) => self.world.inject(f),
            Event::Drive(mode) => self.driver = mode,
            Event::IsolateCoordinator => match self.recognised {
                Some(module) => {
                    self.world.inject(Fault::RadioLoss { module });
                    self.lost_at = Some((self.world.time, module));
                }
                None => self.metrics.notes.push(format!("t={:.3} IsolateCoordinator: no coordinator recognised", self.world.time)),
            },
            Event::UnderFrontWheel(kind) => self.fault_under_front_wheel(kind),
            Event::Payload { slot, mass } => {
                let p = self.setup.frame.slot_world(slot);
                let top = p.z + self.setup.module.geometry.body_height / 2.0;
                let half = Vector3::new(0.08, 0.08, 0.05);
                self.world.add_dynamic_box(Vector3::new(p.x, p.y, top + half.z + 0.002), half, mass);
            }
        }
    }

    /// Resolves the module under the front-left wheel and injects the fault there. Records the
    /// wheel load on it and how many joints the fault opened, so a criterion can prove the fault
    /// hit a loaded module.
    fn fault_under_front_wheel(&mut self, kind: WheelFault) {
        let t = self.world.time;
        let wheel = self.world.vehicle.as_ref().map(|v| v.wheels[0]);
        let victim = wheel
            .filter(|w| w.in_contact)
            .and_then(|w| w.ground)
            .and_then(|g| self.world.modules.iter().find(|m| m.body == g).map(|m| m.id));
        let Some((victim, wheel)) = victim.zip(wheel) else {
            self.metrics.notes.push(format!("t={t:.3} front wheel on no module: fault not injected"));
            return;
        };
        self.metrics.values.insert("fault_target_wheel_load".into(), wheel.normal_force);
        self.metrics.notes.push(format!("t={t:.3} {kind:?} on {victim} (front wheel load {:.1} N)", wheel.normal_force));
        let fault = match kind {
            WheelFault::RadioLoss => {
                self.radio_victim = Some((t, victim));
                Fault::RadioLoss { module: victim }
            }
            WheelFault::Rotor(rotor) => Fault::RotorFailure { module: victim, rotor },
            WheelFault::ForwardDock => {
                let road = self.setup.frame.local_to_world(nalgebra::Vector2::new(1.0, 0.0))
                    - self.setup.frame.local_to_world(nalgebra::Vector2::zeros());
                let me = self.world.module(victim).map(|m| self.world.body_state(m.body).position);
                let forward = self
                    .world
                    .links
                    .iter()
                    .filter(|l| l.latched && (l.probe == victim || l.receptacle == victim))
                    .filter_map(|l| {
                        let (other, face) =
                            if l.probe == victim { (l.receptacle, l.probe_face) } else { (l.probe, l.probe_face.opposite()) };
                        let p = self.world.module(other).map(|m| self.world.body_state(m.body).position)?;
                        Some(((p - me?).dot(&road), face))
                    })
                    .max_by(|a, b| a.0.total_cmp(&b.0));
                let Some((_, face)) = forward else {
                    self.metrics.notes.push(format!("t={t:.3} {victim} has no latched joint: fault not injected"));
                    return;
                };
                Fault::DockFailure { module: victim, face }
            }
            WheelFault::AllDocks => {
                let faces: Vec<_> = self
                    .world
                    .links
                    .iter()
                    .filter(|l| l.latched && (l.probe == victim || l.receptacle == victim))
                    .map(|l| if l.probe == victim { l.probe_face } else { l.probe_face.opposite() })
                    .collect();
                let before = self.world.links.iter().filter(|l| l.broken).count();
                for face in faces {
                    self.world.inject(Fault::DockFailure { module: victim, face });
                }
                let opened = self.world.links.iter().filter(|l| l.broken).count() - before;
                if opened == 0 {
                    self.metrics.notes.push(format!("t={t:.3} {victim} has no latched joint: fault not injected"));
                }
                self.metrics.values.insert("fault_joints_opened".into(), opened as f64);
                return;
            }
        };
        let before = self.world.links.iter().filter(|l| l.broken).count();
        self.world.inject(fault);
        let opened = self.world.links.iter().filter(|l| l.broken).count() - before;
        self.metrics.values.insert("fault_joints_opened".into(), opened as f64);
    }

    fn drive(&mut self, dt: f64) {
        let emergency = self.software.values().any(|s| s.telemetry().emergency);
        let now = self.world.time;
        let granted = self
            .software
            .iter()
            .filter(|(id, _)| self.world.module(**id).is_some_and(|m| m.radio_alive))
            .filter_map(|(_, sw)| sw.telemetry().authority.map(|a| (sw.telemetry().term, a)))
            .max_by(|a, b| a.0.cmp(&b.0).then(a.1.total_cmp(&b.1)));
        if let Some((_, station)) = granted {
            self.authority.grant(station, now);
        }
        let Some(mut state) = self.world.vehicle_state() else { return };
        let Some(v) = self.world.vehicle.as_mut() else { return };
        // The driver's speed control runs on wheel odometry, i.e. relative to the deck: speed
        // over the world would make it push a deck that gives way further away.
        state.speed = v.wheel_speed;
        let front = v.params.body.wheel_positions(&state)[..2]
            .iter()
            .map(|w| self.setup.layout.station_of(self.setup.frame.world_to_local(w)))
            .fold(f64::MIN, f64::max);
        let held = !self.authority.may_proceed(now, front, state.speed);
        let input = match (&self.driver, emergency) {
            (_, true) | (DriverMode::Stop, _) => DriverInput { throttle: 0.0, brake: 1.0, steer: 0.0 },
            (DriverMode::Manual(i), _) => *i,
            (DriverMode::Cruise(_) | DriverMode::CruiseTo { .. }, _) if held => DriverInput { throttle: 0.0, brake: 1.0, steer: 0.0 },
            (DriverMode::CruiseTo { station, .. }, _)
                if self.setup.layout.station_of(self.setup.frame.world_to_local(&state.position)) >= *station =>
            {
                DriverInput { throttle: 0.0, brake: 1.0, steer: 0.0 }
            }
            (DriverMode::Cruise(speed) | DriverMode::CruiseTo { speed, .. }, _) => self.cruise.control(
                &state,
                &self.setup.layout,
                &self.setup.frame,
                *speed,
                Steering { wheelbase: v.params.body.wheelbase, max_steer: v.params.max_steer },
                dt,
            ),
        };
        v.input = input;
    }

    fn observe_software(&mut self) {
        let t = self.world.time;
        let mut by_term: BTreeMap<u64, usize> = BTreeMap::new();
        let mut votes: BTreeMap<ModuleId, usize> = BTreeMap::new();
        for (id, sw) in &self.software {
            let tel = sw.telemetry();
            if tel.role == Role::Coordinator && self.world.module(*id).is_some_and(|m| m.radio_alive) {
                *by_term.entry(tel.term).or_default() += 1;
            }
            if let Some(c) = tel.coordinator {
                *votes.entry(c).or_default() += 1;
            }
            if tel.phase == Phase::Complete {
                let kind = match tel.task {
                    Task::Join { .. } => "join",
                    Task::Recycle { .. } => "recycle",
                    Task::Exchange { .. } => "exchange",
                    _ => "",
                };
                if !kind.is_empty() && self.seen.insert((*id, format!("{kind}{:?}", tel.task))) {
                    match kind {
                        "join" => self.metrics.completed_joins += 1,
                        "recycle" => self.metrics.completed_recycles += 1,
                        _ => self.metrics.completed_exchanges += 1,
                    }
                }
            }
            // The coordinator's planner notes whenever they change, so a run explains its choices.
            if tel.role == Role::Coordinator && !tel.notes.is_empty() && tel.notes != self.last_plan_notes {
                self.last_plan_notes = tel.notes.clone();
                for n in &tel.notes {
                    self.metrics.notes.push(format!("t={t:.3} {id} plan: {n}"));
                }
            }
            if tel.emergency && self.metrics.emergency_time.is_none() {
                self.metrics.emergency_time = Some(t);
                self.metrics.notes.push(format!("t={t:.3} EMERGENCY seen by {id}, cause {:?}", tel.emergency_cause));
            }
        }
        let max = by_term.values().copied().max().unwrap_or(0);
        self.metrics.max_coordinators_same_term = self.metrics.max_coordinators_same_term.max(max);
        let majority = self.software.len() / 2 + 1;
        let recognised = votes.into_iter().find(|(_, n)| *n >= majority).map(|(c, _)| c);
        match (self.recognised, recognised) {
            (None, Some(_)) if self.metrics.first_coordinator_time.is_none() => self.metrics.first_coordinator_time = Some(t),
            (Some(a), Some(b)) if a != b => self.metrics.coordinator_changes += 1,
            (None, Some(_)) => self.metrics.coordinator_changes += 1,
            _ => {}
        }
        // Failover is timed from the injected loss (truth), not from when modules noticed it.
        if let (Some((t0, old)), Some(b)) = (self.lost_at, recognised)
            && b != old
        {
            self.metrics.failover_time.get_or_insert(t - t0);
            self.lost_at = None;
        }
        if recognised.is_some() || self.recognised.is_none() {
            self.recognised = recognised.or(self.recognised);
        }
        if recognised.is_none() {
            self.recognised = None;
        }
    }

    fn sample(&mut self) {
        crate::sampling::sample(self);
        if let Some(lat) = self.world.first_contacts.iter().map(|c| c.1).reduce(f64::max) {
            let ang = self.world.first_contacts.iter().map(|c| c.2).fold(0.0, f64::max);
            self.metrics.values.insert("capture_lateral_max_mm".into(), lat * 1e3);
            self.metrics.values.insert("capture_angle_max_deg".into(), ang.to_degrees());
        }
    }

    /// Time from a module's radio loss until a majority of the others no longer hear it.
    fn observe_loss_detection(&mut self) {
        let Some((t0, victim)) = self.radio_victim else { return };
        let others: Vec<_> = self.software.iter().filter(|(id, _)| **id != victim).collect();
        let still_hearing = others.iter().filter(|(_, sw)| sw.telemetry().heard.contains(&victim)).count();
        if still_hearing * 2 < others.len() {
            self.metrics.values.insert("loss_detected_after".into(), self.world.time - t0);
            self.radio_victim = None;
        }
    }

    pub(crate) fn crashed(&mut self) -> &mut BTreeSet<ModuleId> {
        &mut self.crashed
    }

    pub fn is_docked(&self, id: ModuleId) -> bool {
        self.software
            .get(&id)
            .is_some_and(|s| s.telemetry().stage == Stage::Docked && s.telemetry().faces.iter().any(|f| f.state.is_load_bearing()))
    }
}

pub fn evaluate(setup: &Setup, metrics: &Metrics) -> Vec<CriterionResult> {
    setup
        .criteria
        .iter()
        .map(|c| {
            let (passed, detail) = (c.check)(metrics);
            CriterionResult { name: c.name.clone(), verifies: c.verifies.clone(), passed, detail }
        })
        .collect()
}

pub fn run(setup: Setup, opts: &RunOptions, notes: Vec<String>) -> RunResult {
    let started = Instant::now();
    let duration = setup.duration;
    let mut s = Session::new(setup, opts);
    let steps = (duration / s.world.cfg.dt).round() as u64;
    for k in 0..steps {
        s.step();
        if s.setup.stop_when_passed && k % 1000 == 999 && s.world.time > 1.0 && evaluate(&s.setup, &s.metrics).iter().all(|c| c.passed) {
            break;
        }
    }
    s.metrics.sim_time = s.world.time;
    s.metrics.wall_time = started.elapsed().as_secs_f64();
    s.metrics.real_time_factor = s.metrics.sim_time / s.metrics.wall_time.max(1e-9);
    s.metrics.crashed_modules = s.crashed.len();
    let criteria = evaluate(&s.setup, &s.metrics);
    RunResult {
        id: s.setup.id.clone(),
        title: s.setup.title.clone(),
        description: s.setup.description.clone(),
        seed: s.setup.sim.seed,
        passed: criteria.iter().all(|c| c.passed),
        criteria,
        metrics: s.metrics,
        parameter_notes: notes,
        recording: s.recorder,
    }
}
