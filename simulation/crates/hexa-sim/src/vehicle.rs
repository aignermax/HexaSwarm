//! Four-wheel vehicle: rigid chassis with raycast suspension, drive, brakes and steering.
//! Each wheel's contact force acts on the chassis and, equal and opposite, on the body it
//! stands on (a module deck), which is how the moving load reaches the swarm.

use hexa_core::load::VehicleParams;
use ::nalgebra::{UnitQuaternion, Vector3};
use rapier3d_f64::pipeline::PhysicsWorld;
use rapier3d_f64::prelude::*;
use serde::{Deserialize, Serialize};

use crate::convert::{from_rapier, quat_from_rapier, to_rapier};

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct VehicleSimParams {
    pub body: VehicleParams,
    pub chassis_length: f64,
    pub chassis_width: f64,
    pub chassis_height: f64,
    pub wheel_radius: f64,
    /// Suspension rest length from mount to wheel centre (m).
    pub suspension_rest: f64,
    pub suspension_stiffness: f64,
    pub suspension_damping: f64,
    pub friction: f64,
    /// Lateral slip stiffness (N per m/s of lateral sliding, per N of normal load).
    pub lateral_stiffness: f64,
    pub max_drive_force: f64,
    pub max_brake_force: f64,
    pub max_steer: f64,
}

impl VehicleSimParams {
    /// 1:10 scale RC car (HX-500 demonstrator payload, values from hx500.yaml `payload`).
    pub fn rc_car(body: VehicleParams) -> Self {
        let w = body.mass * 9.81;
        Self {
            body,
            chassis_length: body.wheelbase + 0.12,
            chassis_width: body.track + 0.03,
            chassis_height: 0.06,
            wheel_radius: 0.05,
            suspension_rest: 0.03,
            // ≈ 1 cm static compression, ζ ≈ 0.5
            suspension_stiffness: w / 4.0 / 0.01,
            suspension_damping: 2.0 * 0.5 * (w / 4.0 / 0.01 * body.mass / 4.0).sqrt(),
            friction: 0.9,
            lateral_stiffness: 8.0,
            max_drive_force: 0.5 * w,
            max_brake_force: 0.8 * w,
            max_steer: 0.45,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct DriverInput {
    /// -1..1, negative = reverse.
    pub throttle: f64,
    /// 0..1
    pub brake: f64,
    /// -1..1, positive = left.
    pub steer: f64,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct WheelContact {
    pub point: Vector3<f64>,
    pub normal_force: f64,
    /// Body the wheel stands on.
    pub ground: Option<RigidBodyHandle>,
    pub in_contact: bool,
}

#[derive(Clone, Debug)]
pub struct SimVehicle {
    pub params: VehicleSimParams,
    pub body: RigidBodyHandle,
    pub collider: ColliderHandle,
    pub input: DriverInput,
    pub wheels: [WheelContact; 4],
    prev_compression: [f64; 4],
    pub last_accel: f64,
    prev_speed: f64,
}

impl SimVehicle {
    pub fn spawn(world: &mut PhysicsWorld, params: VehicleSimParams, cg: Vector3<f64>, yaw: f64) -> Self {
        let b = &params.body;
        let rb = RigidBodyBuilder::dynamic()
            .translation(to_rapier(&cg))
            .rotation(Vector::new(0.0, 0.0, yaw))
            .can_sleep(false)
            .build();
        let body = world.insert_body(rb);
        let (hx, hy, hz) = (params.chassis_length / 2.0, params.chassis_width / 2.0, params.chassis_height / 2.0);
        let vol = 8.0 * hx * hy * hz;
        // Chassis centred on the CG so the CG height is set by the suspension geometry.
        let collider = ColliderBuilder::cuboid(hx, hy, hz).density(b.mass / vol).friction(0.5).build();
        let collider = world.insert_collider(collider, Some(body));
        Self {
            params,
            body,
            collider,
            input: DriverInput::default(),
            wheels: [WheelContact::default(); 4],
            prev_compression: [0.0; 4],
            last_accel: 0.0,
            prev_speed: 0.0,
        }
    }

    /// Spawn height of the CG above a deck at `deck_z`, with static compression.
    pub fn spawn_height(params: &VehicleSimParams, deck_z: f64) -> f64 {
        deck_z + params.wheel_radius + params.suspension_rest - 0.01 + params.chassis_height / 2.0
    }

    /// Wheel mount points in the chassis frame (FL, FR, RL, RR), at the chassis bottom.
    fn mounts(&self) -> [Vector3<f64>; 4] {
        let b = &self.params.body;
        let a = b.wheelbase - b.cg_from_rear;
        let r = b.cg_from_rear;
        let h = b.track / 2.0;
        let z = -self.params.chassis_height / 2.0;
        [Vector3::new(a, h, z), Vector3::new(a, -h, z), Vector3::new(-r, h, z), Vector3::new(-r, -h, z)]
    }

    pub fn pose(&self, world: &PhysicsWorld) -> (Vector3<f64>, UnitQuaternion<f64>) {
        let b = &world.bodies[self.body];
        (from_rapier(b.translation()), quat_from_rapier(b.rotation()))
    }

    pub fn forward_speed(&self, world: &PhysicsWorld) -> f64 {
        let b = &world.bodies[self.body];
        let q = quat_from_rapier(b.rotation());
        from_rapier(b.linvel()).dot(&(q * Vector3::x()))
    }

    /// Computes and applies wheel forces for one step.
    pub fn apply_forces(&mut self, world: &mut PhysicsWorld, dt: f64) {
        let p = self.params;
        // Rapier keeps user forces until reset: start every step from zero.
        world.bodies[self.body].reset_forces(true);
        world.bodies[self.body].reset_torques(true);
        let (pos, q) = self.pose(world);
        let chassis = world.bodies[self.body].clone();
        let down = q * -Vector3::z();
        let fwd_body = q * Vector3::x();
        let speed = self.forward_speed(world);
        self.last_accel = (speed - self.prev_speed) / dt;
        self.prev_speed = speed;
        let steer = self.input.steer.clamp(-1.0, 1.0) * p.max_steer;
        let max_len = p.suspension_rest + p.wheel_radius;
        let mut applied: Vec<(Option<RigidBodyHandle>, Vector3<f64>, Vector3<f64>)> = Vec::new();

        for (i, m) in self.mounts().iter().enumerate() {
            let origin = pos + q * m;
            let ray = Ray::new(to_rapier(&origin), to_rapier(&down));
            let filter = QueryFilter::default().exclude_rigid_body(self.body);
            let hit = world.cast_ray_and_get_normal(&ray, max_len, true, filter);
            let Some((collider, hit)) = hit else {
                self.wheels[i] = WheelContact { in_contact: false, ..Default::default() };
                self.prev_compression[i] = 0.0;
                continue;
            };
            let ground = world.colliders[collider].parent();
            let compression = max_len - hit.time_of_impact;
            let comp_rate = if self.wheels[i].in_contact { (compression - self.prev_compression[i]) / dt } else { 0.0 };
            self.prev_compression[i] = compression;
            let n = from_rapier(hit.normal);
            let normal_force = (p.suspension_stiffness * compression + p.suspension_damping * comp_rate).max(0.0);
            let contact = origin + down * hit.time_of_impact;

            // Wheel heading, projected on the contact plane.
            let heading = if i < 2 {
                UnitQuaternion::from_axis_angle(&(q * Vector3::z_axis()), steer) * fwd_body
            } else {
                fwd_body
            };
            let fwd = (heading - n * heading.dot(&n)).normalize();
            let side = n.cross(&fwd);
            let ground_vel = ground
                .map(|h| from_rapier(world.bodies[h].velocity_at_point(to_rapier(&contact))))
                .unwrap_or_else(Vector3::zeros);
            let rel = from_rapier(chassis.velocity_at_point(to_rapier(&contact))) - ground_vel;
            let v_long = rel.dot(&fwd);
            let v_lat = rel.dot(&side);

            let mut f_long = self.input.throttle.clamp(-1.0, 1.0) * p.max_drive_force / 4.0;
            let brake = self.input.brake.clamp(0.0, 1.0) * p.max_brake_force / 4.0;
            if v_long.abs() > 0.02 {
                f_long -= brake * v_long.signum();
            } else {
                f_long -= (v_long / 0.02) * brake;
            }
            let f_lat = -v_lat * p.lateral_stiffness * normal_force;
            let limit = p.friction * normal_force;
            let mag = (f_long * f_long + f_lat * f_lat).sqrt();
            let scale = if mag > limit && mag > 0.0 { limit / mag } else { 1.0 };
            let force = n * normal_force + fwd * (f_long * scale) + side * (f_lat * scale);
            self.wheels[i] = WheelContact { point: contact, normal_force, ground, in_contact: true };
            applied.push((ground, force, contact));
        }
        for (ground, force, contact) in applied {
            world.bodies[self.body].add_force_at_point(to_rapier(&force), to_rapier(&contact), true);
            if let Some(h) = ground {
                let g = &mut world.bodies[h];
                if g.is_dynamic() {
                    g.add_force_at_point(to_rapier(&-force), to_rapier(&contact), true);
                }
            }
        }
    }
}
