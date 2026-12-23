//! Scenario description: world, swarm, vehicle, scripted events and acceptance criteria.

use hexa_core::Axial;
use hexa_core::formation::{PlannerConfig, Task};
use hexa_core::params::ModuleParams;
use hexa_core::road::{RoadFrame, RoadLayout};
use hexa_sim::vehicle::{DriverInput, VehicleSimParams};
use hexa_sim::{Fault, SimConfig};
use nalgebra::Vector3;

use crate::metrics::Metrics;

#[derive(Clone, Debug)]
pub struct ModuleSpawn {
    pub id: u16,
    /// Landing pad / spawn point (world). Landed modules rest on the ground here.
    pub home: Vector3<f64>,
    pub energy: f64,
    pub task: Task,
    /// Spawn in the air at the task's slot, already in position (pre-assembled platform).
    pub in_slot: bool,
}

#[derive(Clone, Debug)]
pub enum DriverMode {
    Manual(DriverInput),
    /// Follow the road centreline at a target speed (m/s).
    Cruise(f64),
    /// Cruise, then brake to a stop at a road station (m).
    CruiseTo {
        speed: f64,
        station: f64,
    },
    /// Brake to standstill.
    Stop,
}

#[derive(Clone, Debug)]
pub enum Event {
    Fault(Fault),
    Drive(DriverMode),
    /// Place a static payload (kg) on the deck of the module at this slot (rigid box).
    Payload {
        slot: Axial,
        mass: f64,
    },
    /// Silence the radio of whichever module is the recognised coordinator at that moment.
    IsolateCoordinator,
    /// A fault on whichever module carries the vehicle's front-left wheel at that moment,
    /// resolved from simulation truth.
    UnderFrontWheel(WheelFault),
}

#[derive(Clone, Copy, Debug)]
pub enum WheelFault {
    RadioLoss,
    Rotor(usize),
    /// The module's latched joint that points furthest along the road opens for good.
    ForwardDock,
    /// Every latched joint of the module opens for good: it is cut out of the structure.
    AllDocks,
}

/// Evaluates the metrics: passed, and a one-line account of the measured value.
pub type Check = Box<dyn Fn(&Metrics) -> (bool, String)>;

pub struct Criterion {
    pub name: String,
    /// Requirement IDs this criterion verifies.
    pub verifies: String,
    pub check: Check,
}

impl Criterion {
    pub fn new(name: &str, verifies: &str, check: impl Fn(&Metrics) -> (bool, String) + 'static) -> Self {
        Self { name: name.into(), verifies: verifies.into(), check: Box::new(check) }
    }
}

pub struct Setup {
    pub id: String,
    pub title: String,
    pub description: String,
    pub sim: SimConfig,
    pub module: ModuleParams,
    pub layout: RoadLayout,
    pub frame: RoadFrame,
    pub planner: PlannerConfig,
    pub modules: Vec<ModuleSpawn>,
    pub vehicle: Option<(VehicleSimParams, Vector3<f64>, f64)>,
    pub statics: Vec<(Vector3<f64>, Vector3<f64>)>,
    /// Plates only the wheels touch (centre, half extents): see `SimWorld::add_wheel_plate`.
    pub wheel_plates: Vec<(Vector3<f64>, Vector3<f64>)>,
    pub duration: f64,
    pub events: Vec<(f64, Event)>,
    pub criteria: Vec<Criterion>,
    /// Stop early once every criterion passes (keeps runs short).
    pub stop_when_passed: bool,
}

impl Setup {
    pub fn at(mut self, t: f64, e: Event) -> Self {
        self.events.push((t, e));
        self
    }

    pub fn expect(mut self, c: Criterion) -> Self {
        self.criteria.push(c);
        self
    }
}
