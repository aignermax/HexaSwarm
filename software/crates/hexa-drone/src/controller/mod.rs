//! Task execution of one module: climb, transit on the side lane, approach and dock with visual
//! correction, hold the slot with load feed-forward, release and withdraw, return and land.

use std::collections::{BTreeMap, BTreeSet};

use hexa_core::docking::DockLimits;
use hexa_core::formation::{Phase, Task};
use hexa_core::graph::FaceReport;
use hexa_core::params::ModuleParams;
use hexa_core::road::RoadFrame;
use hexa_core::{Axial, Face, ModuleId};
use hexa_hal::{FlightCommand, FlightProfile, ModuleHal, NavState};
use nalgebra::{Vector2, Vector3};
use serde::{Deserialize, Serialize};

use crate::faces::Faces;
use crate::insertion::{Insertion, InsertionConfig};
use crate::path::{self, Carrot};
use crate::platform;

mod stages;

/// What the swarm layer wants from this module (mapped from `hexa-swarm` by the composition root).
#[derive(Clone, Debug)]
pub struct Directive {
    pub task: Task,
    pub frame: RoadFrame,
    pub load_ff: f64,
    pub emergency: bool,
    pub releasing: BTreeSet<ModuleId>,
    pub departure_ok: bool,
    pub occupied: BTreeSet<Axial>,
    /// Module occupying each slot (to reject fiducial sightings of the wrong neighbour).
    pub occupants: BTreeMap<Axial, ModuleId>,
}

/// Where each neighbour face was first seen while backing out, and the faces that must come clear.
type Withdrawal = (BTreeMap<Face, Vector3<f64>>, BTreeSet<Face>);

/// Face gap (m) beyond which a probe is out of its 20 mm cone and the module may fly sideways.
const WITHDRAW_CLEAR: f64 = 0.03;
/// Longest back-out before moving on regardless (a neighbour that cannot be seen any more).
const WITHDRAW_TIMEOUT: f64 = 8.0;

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct DroneConfig {
    /// Landing pad of this module (world).
    pub home: Vector3<f64>,
    pub lane_offset: f64,
    pub staging_distance: f64,
    /// How far a released module backs out of its slot before it turns away (m): enough to pull
    /// its probes clear (probe length / cos 30°, the angle between the withdrawal bisector and
    /// each probe axis of a two-face module, plus margin), short enough to stay clear of an
    /// abutment or of structure behind it.
    pub withdraw_distance: f64,
    pub transit_speed: f64,
    pub approach_speed: f64,
    pub climb_speed: f64,
    pub land_rate: f64,
    pub release_timeout: f64,
    pub dock_timeout: f64,
    /// Lattice-plane y of the road centreline; side lanes run on either side of it.
    pub lane_center_y: f64,
    /// Distance ahead of the structure's front where modules change sides (m).
    pub cross_ahead: f64,
}

impl DroneConfig {
    /// Defaults for a module whose pad is at `home`, on a lattice of `pitch` (m).
    pub fn with_home(home: Vector3<f64>, pitch: f64) -> Self {
        Self {
            home,
            lane_offset: 0.9,
            staging_distance: 0.45,
            withdraw_distance: 0.045,
            transit_speed: 1.0,
            approach_speed: 0.08,
            climb_speed: 0.8,
            land_rate: 0.4,
            release_timeout: 10.0,
            dock_timeout: 25.0,
            // Halfway between the two rows of the road: row r = 1 sits at y = pitch·√3/2.
            lane_center_y: pitch * 3f64.sqrt() / 4.0,
            cross_ahead: 0.8,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Stage {
    Landed,
    Climb,
    Transit,
    Approach,
    Docking,
    Docked,
    Releasing,
    Withdraw,
    Descend,
    Emergency,
}

#[derive(Clone, Copy, Debug)]
pub struct DroneReport {
    pub faces: [FaceReport; 6],
    pub task: Task,
    pub phase: Phase,
    pub stage: Stage,
    pub healthy: bool,
    pub rotor_faults: u8,
    pub energy: f64,
    pub position: Vector3<f64>,
    pub velocity: Vector3<f64>,
    pub yaw: f64,
}

pub struct DroneController {
    cfg: DroneConfig,
    params: ModuleParams,
    /// Attitude-loop schedule last sent to the flight controller.
    profile: Option<FlightProfile>,
    faces: Faces,
    task: Task,
    stage: Stage,
    phase: Phase,
    carrot: Option<Carrot>,
    /// Backing out of a structure: which faces must come clear, and where each neighbour face
    /// was (world frame) when it was first seen during the withdrawal.
    withdraw_from: Option<Withdrawal>,
    stage_time: f64,
    /// Low-passed offset between where the neighbours say we are and the nominal slot.
    bias: Vector3<f64>,
    /// Where we are flying to after the current transit (slot or home).
    goal: Option<Axial>,
    /// False until the first task has been started.
    started: bool,
    insertion: Option<Insertion>,
    yaw_ref: f64,
}

impl DroneController {
    pub fn new(params: ModuleParams, cfg: DroneConfig, initial: Task) -> Self {
        let limits = DockLimits::from_params(&params.dock);
        let gap = params.geometry.dock_gap;
        Self {
            cfg,
            faces: Faces::new(limits, gap),
            params,
            profile: None,
            task: initial,
            stage: Stage::Landed,
            phase: Phase::InProgress,
            carrot: None,
            withdraw_from: None,
            stage_time: 0.0,
            bias: Vector3::zeros(),
            goal: None,
            started: false,
            insertion: None,
            yaw_ref: 0.0,
        }
    }

    /// Human-readable state of the final approach (telemetry, traces).
    pub fn debug_line(&self) -> Option<String> {
        self.insertion.as_ref().map(|i| {
            format!(
                "{:?} bias=({:.3},{:.3},{:.3}) yaw={:.3} mis={:?} retries={} d={:?}",
                i.phase,
                i.bias.x,
                i.bias.y,
                i.bias.z,
                i.yaw_ref,
                i.misalignment,
                i.retries,
                i.last.iter().map(|(f, p, d)| format!("f{f}:M{p:02}({:.3},{:.3},{:.3})", d.x, d.y, d.z)).collect::<Vec<_>>()
            )
        })
    }

    pub fn stage(&self) -> Stage {
        self.stage
    }

    /// Starts in the air at a slot (pre-assembled scenarios).
    pub fn start_docked(&mut self) {
        self.stage = Stage::Docked;
        self.goal = self.task.target_slot();
        self.started = true;
    }

    fn touched_down(&self, nav: &NavState) -> bool {
        nav.position.z < self.params.geometry.body_height / 2.0 + 0.06 && nav.velocity.norm() < 0.25
    }

    fn set_stage(&mut self, s: Stage) {
        self.stage = s;
        self.stage_time = 0.0;
    }

    fn altitude(&self, d: &Directive) -> f64 {
        d.frame.origin.z
    }

    fn transit_to(&mut self, nav: &NavState, d: &Directive, target: Vector3<f64>) {
        let c = self.cfg.lane_center_y;
        let local_p = d.frame.world_to_local(&nav.position);
        let local_t = d.frame.world_to_local(&target);
        let side = if local_t.y >= c { 1.0 } else { -1.0 };
        let lane_y =
            if side > 0.0 { (local_t.y + self.cfg.lane_offset).max(local_p.y) } else { (local_t.y - self.cfg.lane_offset).min(local_p.y) };
        let z = self.altitude(d);
        let at = |x: f64, y: f64, z: f64| {
            let mut w = d.frame.local_to_world(Vector2::new(x, y));
            w.z = z;
            w
        };
        let mut wps = Vec::new();
        if (local_p.y - c) * side < 0.0 {
            // Wrong side of the road: change sides ahead of the structure, never above it
            // (the rotor wake would push docked modules down).
            let own_lane = if side > 0.0 { local_p.y.min(c - self.cfg.lane_offset) } else { local_p.y.max(c + self.cfg.lane_offset) };
            let front = d.occupied.iter().map(|a| a.to_xy(d.frame.pitch).0).fold(f64::MIN, f64::max);
            let x_cross = if d.occupied.is_empty() { local_p.x } else { front + self.cfg.cross_ahead };
            wps.push(at(local_p.x, own_lane, z));
            wps.push(at(x_cross, own_lane, z));
            wps.push(at(x_cross, lane_y, z));
            wps.push(at(local_t.x, lane_y, z));
            wps.push(at(local_t.x, local_t.y, z));
            self.carrot = Some(Carrot::new(nav.position, wps, self.cfg.transit_speed));
            self.set_stage(Stage::Transit);
            return;
        }
        wps.push(at(local_p.x, lane_y, z));
        wps.push(at(local_t.x, lane_y, z));
        wps.push(at(local_t.x, local_t.y, z));
        self.carrot = Some(Carrot::new(nav.position, wps, self.cfg.transit_speed));
        self.set_stage(Stage::Transit);
    }

    fn start_task(&mut self, nav: &NavState, d: &Directive) {
        self.phase = Phase::InProgress;
        let airborne = self.stage != Stage::Landed;
        match self.task {
            Task::Emergency => self.set_stage(Stage::Emergency),
            Task::Standby => {
                self.goal = None;
                if self.faces.any_latched() {
                    // Still caught in the structure: hold where we are until the planner gives
                    // this slot back as a Hold (or releases us).
                    self.goal = Some(d.frame.cell_at(&nav.position));
                    self.set_stage(Stage::Docked);
                } else if airborne {
                    let above_home = Vector3::new(self.cfg.home.x, self.cfg.home.y, self.altitude(d));
                    self.transit_to(nav, d, above_home);
                }
            }
            Task::Recycle { .. } | Task::Exchange { .. } => {
                self.goal = self.task.target_slot();
                self.set_stage(if self.faces.any_engaged() { Stage::Releasing } else { Stage::Withdraw });
                if self.stage == Stage::Withdraw {
                    self.after_withdraw(nav, d);
                }
            }
            Task::Join { slot } | Task::Hold { slot } => {
                let same_slot = self.goal == Some(slot) && matches!(self.stage, Stage::Approach | Stage::Docking | Stage::Docked);
                self.goal = Some(slot);
                if same_slot {
                    // Join became Hold (or was re-sent): keep flying the same approach.
                } else if self.faces.load_bearing_count() > 0 {
                    self.set_stage(Stage::Docked);
                } else if !airborne {
                    let top = Vector3::new(nav.position.x, nav.position.y, self.altitude(d));
                    self.carrot = Some(Carrot::new(nav.position, vec![top], self.cfg.climb_speed));
                    self.set_stage(Stage::Climb);
                } else {
                    let st = path::staging(&d.frame, slot, &d.occupied, self.side_of(d, slot), self.cfg.staging_distance);
                    self.transit_to(nav, d, st);
                }
            }
        }
    }

    fn after_withdraw(&mut self, nav: &NavState, d: &Directive) {
        self.withdraw_from = None;
        match self.goal {
            Some(slot) => {
                let st = path::staging(&d.frame, slot, &d.occupied, self.side_of(d, slot), self.cfg.staging_distance);
                self.transit_to(nav, d, st);
            }
            None => {
                let above_home = Vector3::new(self.cfg.home.x, self.cfg.home.y, self.altitude(d));
                self.transit_to(nav, d, above_home);
            }
        }
    }

    /// Direction from the road centreline towards the slot's side (lattice plane).
    fn side_of(&self, d: &Directive, slot: Axial) -> Vector2<f64> {
        let (_, y) = slot.to_xy(d.frame.pitch);
        Vector2::new(0.0, if y >= self.cfg.lane_center_y { 1.0 } else { -1.0 })
    }

    /// Faces of `slot` that face an occupied neighbour.
    fn target_faces(d: &Directive, slot: Axial) -> BTreeSet<Face> {
        Face::ALL.into_iter().filter(|f| d.occupied.contains(&slot.neighbor(*f))).collect()
    }

    fn out_world(&self, d: &Directive, slot: Axial) -> Vector3<f64> {
        let o = path::outward(slot, &d.occupied, self.side_of(d, slot));
        d.frame.local_to_world(o) - d.frame.origin
    }

    pub fn step(&mut self, hal: &mut impl ModuleHal, d: &Directive, dt: f64) -> DroneReport {
        let nav = hal.nav();
        let raw = Face::ALL.map(|f| hal.dock(f));
        // With a slot in view, a face may only see the module that occupies the neighbouring
        // slot; cameras also see modules further away through gaps in the structure. A module
        // backing out of its slot is still surrounded by that slot's neighbours.
        let around = match (self.stage, self.task) {
            (Stage::Releasing | Stage::Withdraw, Task::Recycle { from, .. }) => Some(from),
            _ => self.goal,
        };
        let relative: Vec<_> = hal
            .relative()
            .into_iter()
            .filter(|o| match around {
                Some(slot) => d.occupants.get(&slot.neighbor(o.face)).is_none_or(|m| *m == o.partner),
                None => true,
            })
            .collect();
        let views = self.faces.view(&relative, &raw);
        let motors = hal.motors();
        let battery = hal.battery();
        self.stage_time += dt;
        let failed = motors.failed.iter().any(|f| *f);

        let task = if d.emergency { Task::Emergency } else { d.task };
        if task != self.task || !self.started {
            self.started = true;
            self.task = task;
            self.start_task(&nav, d);
        }
        if failed && !self.faces.any_latched() && !matches!(self.stage, Stage::Landed | Stage::Descend | Stage::Emergency) {
            // Free-flying module lost a rotor: abort and land (spinning descent if yaw is lost).
            self.phase = Phase::Failed;
            self.set_stage(Stage::Descend);
        }

        let mut engage: BTreeSet<Face> = BTreeSet::new();
        let mut release: BTreeSet<Face> = BTreeSet::new();
        let visible: BTreeSet<Face> = Face::ALL.into_iter().filter(|f| views[f.index() as usize].sensing.partner_visible).collect();
        for f in Face::ALL {
            if self.faces.partner(f).is_some_and(|p| d.releasing.contains(&p)) {
                release.insert(f);
            }
        }
        if self.stage == Stage::Withdraw
            && let Some((_, faces)) = &self.withdraw_from
        {
            release.extend(faces.iter().copied());
        }
        if !matches!(self.stage, Stage::Docking | Stage::Docked) {
            // Fly with the road's heading, so body faces and lattice faces coincide.
            self.yaw_ref = d.frame.yaw;
        }
        let yaw = self.yaw_ref;
        let hold = |p: Vector3<f64>, v: Vector3<f64>, ff: f64| FlightCommand::Position {
            position: p,
            velocity: v,
            accel: Vector3::zeros(),
            yaw,
            thrust_ff: ff,
        };

        let cmd = match self.stage {
            Stage::Landed => FlightCommand::Disarm,
            Stage::Emergency => {
                if self.touched_down(&nav) {
                    self.set_stage(Stage::Landed);
                }
                FlightCommand::Land { descent_rate: 0.5 }
            }
            Stage::Climb | Stage::Transit | Stage::Withdraw => {
                let (mut p, v) = self.carrot.as_mut().map(|c| c.advance(dt)).unwrap_or((nav.position, Vector3::zeros()));
                let carrot_done = self.carrot.as_ref().is_none_or(Carrot::finished);
                let mut done = carrot_done && (nav.position - p).norm() < 0.08;
                if self.stage == Stage::Withdraw
                    && let Some((mut start, faces)) = self.withdraw_from.clone()
                {
                    // Back out relative to the neighbours, which move with the structure, and
                    // finish when every probe is out of its cone. Each face is compared with its
                    // own first sighting, so a face dropping out of view does not move the mean.
                    let now = self.neighbour_anchors(&nav, &views, &faces);
                    let moved: Vec<Vector3<f64>> = now.iter().filter_map(|(f, n)| start.get(f).map(|s| n - s)).collect();
                    if !moved.is_empty() {
                        p += moved.iter().sum::<Vector3<f64>>() / moved.len() as f64;
                    }
                    if now.keys().any(|f| !start.contains_key(f)) {
                        for (f, n) in now {
                            start.entry(f).or_insert(n);
                        }
                        self.withdraw_from = Some((start, faces.clone()));
                    }
                    let clear = faces.iter().all(|f| {
                        let s = &views[f.index() as usize].sensing;
                        !s.partner_visible || s.gap > WITHDRAW_CLEAR
                    });
                    done = carrot_done && (clear || self.stage_time > WITHDRAW_TIMEOUT);
                }
                if self.stage == Stage::Withdraw {
                    release.extend(Face::ALL);
                }
                if done {
                    match (self.stage, self.goal) {
                        (Stage::Climb, Some(slot)) => {
                            let st = path::staging(&d.frame, slot, &d.occupied, self.side_of(d, slot), self.cfg.staging_distance);
                            self.transit_to(&nav, d, st);
                        }
                        (Stage::Withdraw, _) => self.after_withdraw(&nav, d),
                        (Stage::Transit, Some(slot)) => {
                            let pre = d.frame.slot_world(slot) + self.out_world(d, slot) * 0.10;
                            self.carrot = Some(Carrot::new(nav.position, vec![pre], self.cfg.approach_speed * 2.0));
                            self.set_stage(Stage::Approach);
                        }
                        (Stage::Transit, None) | (Stage::Climb, None) => self.set_stage(Stage::Descend),
                        _ => {}
                    }
                }
                hold(p, v, 0.0)
            }
            Stage::Approach => {
                let slot = self.goal.expect("approach has a goal");
                let (p, v) = self.carrot.as_mut().map(|c| c.advance(dt)).unwrap_or((nav.position, Vector3::zeros()));
                if self.carrot.as_ref().is_none_or(Carrot::finished) && (nav.position - p).norm() < 0.03 {
                    if Self::target_faces(d, slot).is_empty() {
                        // First module of a structure: nothing to dock to.
                        self.set_stage(Stage::Docked);
                    } else {
                        self.insertion = Some(Insertion::new(InsertionConfig::default(), d.frame.yaw));
                        self.set_stage(Stage::Docking);
                    }
                }
                hold(p, v, 0.0)
            }
            Stage::Docking => self.docking(&nav, d, &views, &visible, &mut engage, dt),
            Stage::Docked => self.docked(&nav, d, &visible, &release, &mut engage, dt),
            Stage::Releasing => self.releasing(&nav, d, &views, &visible, &mut engage, &mut release),
            Stage::Descend => {
                if self.touched_down(&nav) {
                    self.set_stage(Stage::Landed);
                    if matches!(self.task, Task::Exchange { .. }) {
                        self.phase = Phase::Complete;
                    }
                }
                FlightCommand::Land { descent_rate: self.cfg.land_rate }
            }
        };

        let latches = self.faces.step(&views, &engage, &release, dt);
        for f in Face::ALL {
            hal.command_latch(f, latches[f.index() as usize]);
        }
        let profile = match self.stage {
            Stage::Docked | Stage::Releasing => {
                platform::docked_profile(self.params.mass, self.params.inertia[(2, 2)], &d.occupied, d.frame.pitch)
            }
            _ => FlightProfile::FREE,
        };
        if self.profile != Some(profile) {
            hal.set_flight_profile(profile);
            self.profile = Some(profile);
        }
        hal.command_flight(cmd);

        let mut rotor_faults = 0u8;
        for (i, f) in motors.failed.iter().enumerate() {
            if *f {
                rotor_faults |= 1 << i;
            }
        }
        DroneReport {
            faces: self.faces.reports(),
            task: self.task,
            phase: self.phase,
            stage: self.stage,
            healthy: !failed && battery.energy_fraction > 0.0,
            rotor_faults,
            energy: battery.energy_fraction,
            position: nav.position,
            velocity: nav.velocity,
            yaw: nav.attitude.euler_angles().2,
        }
    }
}

fn wrap_angle(a: f64) -> f64 {
    (a + std::f64::consts::PI).rem_euclid(2.0 * std::f64::consts::PI) - std::f64::consts::PI
}
