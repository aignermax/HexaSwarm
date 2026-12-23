//! One simulated module: rigid body, rotors with motor lag, battery, flight-controller firmware.

use ::nalgebra::{UnitQuaternion, Vector3};
use hexa_core::ModuleId;
use hexa_core::docking::LatchCommand;
use hexa_core::params::ModuleParams;
use hexa_flight::{FlightController, Gains};
use hexa_hal::{FlightCommand, PowerMode};
use rapier3d_f64::prelude::*;

use crate::convert::{from_rapier, quat_from_rapier, to_rapier};

#[derive(Clone, Debug)]
pub struct Battery {
    /// Energy left including reserve (J).
    pub energy: f64,
    /// Energy at "full" for fraction calculations (usable + reserve, J).
    pub capacity: f64,
    pub reserve: f64,
    pub voltage: f64,
    pub current: f64,
    pub power: f64,
    pub consumed: f64,
}

impl Battery {
    pub fn new(p: &ModuleParams, initial_fraction: f64) -> Self {
        let usable = p.battery.usable_energy_j;
        let reserve = usable * p.battery.reserve_fraction;
        let capacity = usable;
        Self {
            energy: capacity * initial_fraction,
            capacity,
            reserve,
            voltage: p.battery.voltage_full,
            current: 0.0,
            power: 0.0,
            consumed: 0.0,
        }
    }

    /// Usable energy above the reserve as a fraction of (capacity − reserve).
    pub fn fraction_above_reserve(&self) -> f64 {
        ((self.energy - self.reserve) / (self.capacity - self.reserve)).clamp(0.0, 1.0)
    }

    pub fn update(&mut self, p: &ModuleParams, power: f64, dt: f64) {
        let soc = (self.energy / self.capacity).clamp(0.0, 1.0);
        let open = p.battery.voltage_empty + (p.battery.voltage_full - p.battery.voltage_empty) * soc;
        // I from P = (V_oc − I R) I, smaller root.
        let r = p.battery.internal_resistance;
        let disc = (open * open - 4.0 * r * power).max(0.0);
        self.current = (open - disc.sqrt()) / (2.0 * r);
        self.voltage = open - self.current * r;
        self.power = power;
        let drawn = power * dt + self.current * self.current * r * dt;
        self.energy = (self.energy - drawn).max(0.0);
        self.consumed += drawn;
    }

    pub fn is_empty(&self) -> bool {
        self.energy <= 0.0
    }
}

#[derive(Clone, Debug)]
pub struct SimModule {
    pub id: ModuleId,
    pub params: ModuleParams,
    pub body: RigidBodyHandle,
    pub collider: ColliderHandle,
    pub fc: FlightController,
    pub command: FlightCommand,
    pub rotor_cmd: [f64; 6],
    pub rotor_thrust: [f64; 6],
    pub rotor_failed: [bool; 6],
    pub battery: Battery,
    /// Probe latch actuator per face: 1 = plunger forward (holding), 0 = retracted.
    pub latch_position: [f64; 6],
    pub latch_command: [LatchCommand; 6],
    pub radio_alive: bool,
    pub power_mode: PowerMode,
    /// Thrust factor from ground effect and downwash of modules above (1 = none).
    pub inflow_factor: f64,
    pub extra_down_force: f64,
    /// Externally applied force (tests, scripted pushes), world frame (N).
    pub external_force: Vector3<f64>,
}

/// Hexagonal prism collider, slightly undersized so a docked pair (4 mm gap) never touches.
pub fn module_collider(p: &ModuleParams) -> Collider {
    let r = (p.geometry.flat_to_flat - 0.002) / 3f64.sqrt();
    let h = p.geometry.body_height / 2.0;
    let mut pts = Vec::with_capacity(12);
    for k in 0..6 {
        let a = std::f64::consts::FRAC_PI_6 + k as f64 * std::f64::consts::FRAC_PI_3;
        for z in [-h, h] {
            pts.push(Vector::new(r * a.cos(), r * a.sin(), z));
        }
    }
    ColliderBuilder::convex_hull(&pts).expect("hexagonal prism is convex").density(0.0).friction(0.8).build()
}

impl SimModule {
    pub fn spawn(
        world: &mut rapier3d_f64::pipeline::PhysicsWorld,
        id: ModuleId,
        params: ModuleParams,
        position: Vector3<f64>,
        yaw: f64,
        energy_fraction: f64,
    ) -> Self {
        let inertia = params.inertia;
        let mp = MassProperties::with_inertia_matrix(
            to_rapier(&params.com),
            params.mass,
            rapier3d_f64::math::Matrix::from_cols_array(&[
                inertia[(0, 0)],
                inertia[(1, 0)],
                inertia[(2, 0)],
                inertia[(0, 1)],
                inertia[(1, 1)],
                inertia[(2, 1)],
                inertia[(0, 2)],
                inertia[(1, 2)],
                inertia[(2, 2)],
            ]),
        );
        let rb = RigidBodyBuilder::dynamic()
            .translation(to_rapier(&position))
            .rotation(Vector::new(0.0, 0.0, yaw))
            .additional_mass_properties(mp)
            .can_sleep(false)
            .build();
        let body = world.insert_body(rb);
        let collider = world.insert_collider(module_collider(&params), Some(body));
        let fc = FlightController::new(&params, Gains::default());
        let battery = Battery::new(&params, energy_fraction);
        Self {
            id,
            params,
            body,
            collider,
            fc,
            command: FlightCommand::Disarm,
            rotor_cmd: [0.0; 6],
            rotor_thrust: [0.0; 6],
            rotor_failed: [false; 6],
            battery,
            latch_position: [1.0; 6],
            latch_command: [LatchCommand::Hold; 6],
            radio_alive: true,
            power_mode: PowerMode::Normal,
            inflow_factor: 1.0,
            extra_down_force: 0.0,
            external_force: Vector3::zeros(),
        }
    }

    pub fn total_thrust(&self) -> f64 {
        self.rotor_thrust.iter().sum()
    }

    /// First-order motor response; failed rotors and an empty battery give no thrust.
    pub fn update_rotors(&mut self, dt: f64) {
        let tau = self.params.rotor.time_constant;
        let alpha = (dt / tau).min(1.0);
        let dead = self.battery.is_empty();
        for i in 0..6 {
            let target = if self.rotor_failed[i] || dead { 0.0 } else { self.rotor_cmd[i].clamp(0.0, self.params.rotor.thrust_max) };
            self.rotor_thrust[i] += (target - self.rotor_thrust[i]) * alpha;
        }
    }

    /// Applies rotor thrust and reaction torque to the rigid body.
    pub fn apply_rotor_forces(&self, body: &mut RigidBody) {
        let q = quat_from_rapier(body.rotation());
        let origin = from_rapier(body.translation());
        let g = &self.params.geometry;
        let mut drag_torque = Vector3::zeros();
        for i in 0..6 {
            let t = self.rotor_thrust[i] * self.inflow_factor;
            let p = origin + q * g.rotor_position(i);
            // A canted rotor pushes, and its drag torque acts, along its own tilted axis.
            let axis = q * g.rotor_axis(i);
            body.add_force_at_point(to_rapier(&(axis * t)), to_rapier(&p), true);
            drag_torque += axis * (-g.rotor_spin(i) * self.params.rotor.yaw_torque_per_thrust * t);
        }
        body.add_torque(to_rapier(&drag_torque), true);
    }

    pub fn pose(&self, world: &rapier3d_f64::pipeline::PhysicsWorld) -> (Vector3<f64>, UnitQuaternion<f64>) {
        let b = &world.bodies[self.body];
        (from_rapier(b.translation()), quat_from_rapier(b.rotation()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tests::params;

    #[test]
    fn battery_drains_and_reports_current() {
        let p = params();
        let mut b = Battery::new(&p, 1.0);
        let e0 = b.energy;
        b.update(&p, 600.0, 1.0);
        assert!(b.current > 600.0 / p.battery.voltage_full);
        assert!(e0 - b.energy > 600.0);
        assert!(b.fraction_above_reserve() < 1.0);
    }
}
