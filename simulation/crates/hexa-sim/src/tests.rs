use hexa_core::load::VehicleParams;
use hexa_core::params::*;
use hexa_core::ModuleId;
use hexa_hal::FlightCommand;
use nalgebra::{Matrix3, Vector3};

use crate::config::{SensorConfig, SimConfig};
use crate::vehicle::{DriverInput, VehicleSimParams};
use crate::world::SimWorld;

pub fn params() -> ModuleParams {
    ModuleParams {
        geometry: ModuleGeometry {
            flat_to_flat: 0.5,
            dock_gap: 0.004,
            body_height: 0.085,
            rotor_count: 6,
            rotor_diameter: 0.1524,
            rotor_radius_position: 0.17,
            rotor_spin_pattern: vec![1.0, 1.0, -1.0, -1.0, 1.0, -1.0],
        },
        mass: 2.4,
        com: Vector3::zeros(),
        inertia: Matrix3::from_diagonal(&Vector3::new(0.045, 0.045, 0.085)),
        rotor: RotorParams { thrust_max: 11.0, yaw_torque_per_thrust: 0.012, time_constant: 0.04 },
        dock: DockParams {
            capture_radius: 0.012,
            capture_angle: 0.087,
            stiffness_translational: 2e4,
            stiffness_rotational: 300.0,
            damping_ratio: 0.7,
            force_limit: 300.0,
            moment_limit: 8.0,
            latch_retention: 400.0,
        },
        battery: BatteryParams {
            usable_energy_j: 5.6e5,
            reserve_fraction: 0.2,
            voltage_full: 25.2,
            voltage_empty: 18.0,
            internal_resistance: 0.03,
            power_continuous: 1900.0,
        },
        power: PowerModel {
            air_density: 1.225,
            figure_of_merit: 0.6,
            motor_efficiency: 0.82,
            esc_efficiency: 0.95,
            deck_loss_factor: 1.1,
            avionics_power: 12.0,
        },
        gravity: 9.80665,
    }
}

fn hold(p: Vector3<f64>) -> FlightCommand {
    FlightCommand::Position { position: p, velocity: Vector3::zeros(), accel: Vector3::zeros(), yaw: 0.0, thrust_ff: 0.0 }
}

fn world() -> SimWorld {
    SimWorld::new(SimConfig { sensors: SensorConfig::default(), ..SimConfig::default() })
}

#[test]
fn single_module_takes_off_and_hovers_on_rotor_thrust_only() {
    let mut w = world();
    w.add_landed_module(ModuleId(0), params(), 0.0, 0.0, 1.0);
    w.run_for(0.5);
    let z0 = w.modules[0].pose(&w.physics).0.z;
    assert!(z0 < 0.06, "rests on the ground while disarmed: {z0}");
    let target = Vector3::new(0.3, -0.2, 2.0);
    w.modules[0].command = hold(target);
    w.run_for(8.0);
    let (p, q) = w.modules[0].pose(&w.physics);
    assert!((p - target).norm() < 0.05, "position {p:?}");
    assert!(q.angle() < 0.05);
    let hover = w.modules[0].total_thrust();
    let weight = 2.4 * 9.80665;
    assert!((hover - weight).abs() / weight < 0.05, "thrust {hover} vs weight {weight}");
    assert!(w.modules[0].battery.consumed > 0.0);
}

#[test]
fn two_modules_pushed_together_latch_passively() {
    let mut w = world();
    let pitch = 0.504;
    w.add_module(ModuleId(0), params(), Vector3::new(0.0, 0.0, 2.0), 0.0, 1.0);
    w.add_module(ModuleId(1), params(), Vector3::new(pitch + 0.15, 0.0, 2.0), 0.0, 1.0);
    w.modules[0].command = hold(Vector3::new(0.0, 0.0, 2.0));
    w.modules[1].command = hold(Vector3::new(pitch + 0.15, 0.0, 2.0));
    w.run_for(3.0);
    // Slow approach to the nominal pitch (slightly beyond, to press the faces together).
    for k in 0..300 {
        let x = pitch + 0.15 - 0.16 * (f64::from(k) / 300.0);
        w.modules[1].command = hold(Vector3::new(x, 0.0, 2.0));
        w.run_for(0.01);
    }
    w.run_for(1.0);
    let link = w.links.iter().find(|l| l.probe == ModuleId(0)).expect("link exists");
    assert!(link.latched, "gap {} lateral {}", link.gap, link.lateral);
    // Coupled multirotors cannot pull apart horizontally (that needs opposite tilts, which the
    // dock's rotational stiffness forbids), but they share vertical load through the dock:
    // command the receptacle module 0.1 m lower and the link carries the shear.
    w.modules[1].command = hold(Vector3::new(pitch, 0.0, 1.9));
    w.run_for(2.0);
    let link = w.links.iter().find(|l| l.probe == ModuleId(0)).expect("still linked");
    assert!(link.latched && link.force.z.abs() > 1.0, "shear {:?}", link.force);
    let (p0, _) = w.modules[0].pose(&w.physics);
    let (p1, _) = w.modules[1].pose(&w.physics);
    assert!(((p1 - p0).norm() - pitch).abs() < 0.003);
}

#[test]
fn same_seed_same_result() {
    let run = || {
        let mut w = world();
        w.add_landed_module(ModuleId(0), params(), 0.0, 0.0, 1.0);
        w.modules[0].command = hold(Vector3::new(1.0, 0.0, 1.5));
        w.run_for(2.0);
        w.modules[0].pose(&w.physics).0
    };
    assert_eq!(run(), run());
}

#[test]
fn vehicle_drives_and_brakes_on_the_ground() {
    let mut w = world();
    let body = VehicleParams { mass: 2.5, wheelbase: 0.26, track: 0.2, cg_height: 0.06, cg_from_rear: 0.13 };
    let vp = VehicleSimParams::rc_car(body);
    w.add_vehicle(vp, Vector3::new(0.0, 0.0, crate::vehicle::SimVehicle::spawn_height(&vp, 0.0)), 0.0);
    w.run_for(0.5);
    let loads: f64 = w.vehicle.as_ref().unwrap().wheels.iter().map(|wh| wh.normal_force).sum();
    assert!((loads - 2.5 * 9.80665).abs() < 1.0, "static wheel loads {loads}");
    w.vehicle.as_mut().unwrap().input = DriverInput { throttle: 0.5, brake: 0.0, steer: 0.0 };
    w.run_for(1.5);
    let v = w.vehicle_state().unwrap();
    assert!(v.speed > 1.0 && v.position.x > 0.5, "{v:?}");
    w.vehicle.as_mut().unwrap().input = DriverInput { throttle: 0.0, brake: 1.0, steer: 0.0 };
    w.run_for(1.5);
    assert!(w.vehicle_state().unwrap().speed.abs() < 0.05);
}


#[test]
fn docked_platform_holds_under_independent_flight_controllers() {
    use hexa_core::Axial;
    // Eight independently controlled modules, rigidly latched, with noisy sensors.
    let mut w = world();
    let pitch = 0.504;
    let cells = [(0, 0), (0, 1), (1, 0), (1, 1), (2, 0), (2, 1), (3, 0), (3, 1)];
    for (k, (q, r)) in cells.iter().enumerate() {
        let (x, y) = Axial::new(*q, *r - 0).to_xy(pitch);
        let p = Vector3::new(x, y, 1.0);
        w.add_module(ModuleId(k as u16), params(), p, 0.0, 1.0);
        w.modules[k].command = hold(p);
    }
    for _ in 0..50 {
        w.run_for(0.1);
        let fmax = w.links.iter().map(|l| l.force.norm()).fold(0.0, f64::max);
        let mmax = w.links.iter().map(|l| l.moment.norm()).fold(0.0, f64::max);
        assert!(fmax < 50.0 && mmax < 5.0, "t={:.1} Fmax={fmax:.1} Mmax={mmax:.2}", w.time);
    }
    assert_eq!(w.links.len(), 13);
    assert!(w.links.iter().all(|l| l.latched && !l.broken));
}

#[test]
fn latched_link_reports_the_weight_of_a_hanging_neighbour() {
    let mut w = SimWorld::new(SimConfig { sensors: SensorConfig::ideal(), ..SimConfig::default() });
    let pitch = 0.504;
    let (pa, pb) = (Vector3::new(0.0, 0.0, 1.0), Vector3::new(pitch, 0.0, 1.0));
    w.add_module(ModuleId(0), params(), pa, 0.0, 1.0);
    w.add_module(ModuleId(1), params(), pb, 0.0, 1.0);
    w.modules[0].command = hold(pa);
    w.modules[1].command = hold(pb);
    w.run_for(0.5);
    // Module 1 stops its rotors: module 0 (probe side, face 0) must carry it through the lock.
    w.modules[1].rotor_failed = [true; 6];
    w.run_for(0.3);
    let l = w.links.iter().find(|l| l.probe == ModuleId(0)).expect("linked");
    let weight = 2.4 * 9.80665;
    assert!(l.latched);
    // The pair sinks (one module cannot lift both), so the shear is below the full weight.
    assert!(l.force.z < -0.2 * weight && l.force.z > -1.2 * weight, "probe is pulled down by the hanging module: {:?}", l.force);
}

#[test]
fn joint_reaction_is_read_as_force_on_the_first_body() {
    // Guards the impulse-to-force conversion of latched links against engine changes.
    use rapier3d_f64::prelude::*;
    let mut w = SimWorld::new(SimConfig::default());
    let a = w.physics.insert_body(RigidBodyBuilder::fixed().translation(Vector::new(0.0, 0.0, 5.0)).build());
    let b = w.physics.insert_body(RigidBodyBuilder::dynamic().translation(Vector::new(0.5, 0.0, 5.0)).build());
    w.physics.insert_collider(ColliderBuilder::ball(0.1).mass(2.0).build(), Some(b));
    let j = FixedJointBuilder::new().local_anchor1(Vector::new(0.25, 0.0, 0.0)).local_anchor2(Vector::new(-0.25, 0.0, 0.0)).build();
    let h = w.physics.impulse_joints.insert(a, b, j, true);
    w.run_for(0.2);
    let i = w.physics.impulse_joints.get(h).expect("joint").impulses;
    let fz = i[2] * w.physics.integration_parameters.num_solver_iterations as f64 / w.cfg.dt;
    assert!((fz + 2.0 * 9.80665).abs() < 0.2, "hanging 2 kg pulls the fixed body down: {fz}");
}

#[test]
fn tension_above_retention_pulls_the_lock_open() {
    let mut w = SimWorld::new(SimConfig { sensors: SensorConfig::ideal(), ..SimConfig::default() });
    let pitch = 0.504;
    let (pa, pb) = (Vector3::new(0.0, 0.0, 1.0), Vector3::new(pitch, 0.0, 1.0));
    w.add_module(ModuleId(0), params(), pa, 0.0, 1.0);
    w.add_module(ModuleId(1), params(), pb, 0.0, 1.0);
    w.modules[0].command = hold(pa);
    w.modules[1].command = hold(pb);
    w.run_for(0.3);
    assert!(w.links.iter().any(|l| l.latched));
    // Pulling both modules apart with 600 N each puts ~600 N of tension on the lock.
    w.modules[0].external_force = Vector3::new(-600.0, 0.0, 0.0);
    w.modules[1].external_force = Vector3::new(600.0, 0.0, 0.0);
    w.run_for(0.2);
    assert!(w.link_overloads >= 1, "600 N tension exceeds the 400 N retention");
    assert!(!w.links.iter().any(|l| l.latched));
}
