//! Low-level flight control for one HX-500 module.
//!
//! On hardware this layer is PX4 on the Pixhawk (ADR-0002). In simulation `hexa-sim` runs this
//! crate as the flight-controller firmware stand-in, so that the companion software above it
//! (`hexa-drone`, `hexa-swarm`) sees the same command interface in SIL as on the module.

pub mod allocation;
pub mod controller;

pub use allocation::{Allocation, Allocator, Wrench};
pub use controller::{FlightController, FlightOutput, Gains};

#[cfg(test)]
pub(crate) mod tests {
    use hexa_core::params::*;
    use nalgebra::{Matrix3, Vector3};

    /// `params()` with the HX-500's canted rotors (ADR-0009).
    pub fn params_canted() -> ModuleParams {
        let mut p = params();
        p.geometry.rotor_spin_pattern = vec![1.0, 1.0, -1.0, 1.0, -1.0, -1.0];
        p.geometry.rotor_cant = [10.0f64, -10.0, 10.0, -10.0, 10.0, -10.0].iter().map(|d| d.to_radians()).collect();
        p
    }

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
                rotor_cant: vec![],
            },
            mass: 2.4,
            com: Vector3::zeros(),
            inertia: Matrix3::from_diagonal(&Vector3::new(0.045, 0.045, 0.085)),
            rotor: RotorParams { thrust_max: 11.0, yaw_torque_per_thrust: 0.012, time_constant: 0.04 },
            dock: DockParams {
                capture_radius: 0.012,
                capture_angle: 0.087,
                cone_half_angle: 30f64.to_radians(),
                stiffness_translational: 2e5,
                stiffness_rotational: 300.0,
                damping_ratio: 0.1,
                force_limit: 300.0,
                moment_limit: 8.0,
                latch_retention: 400.0,
                ejector_force: 8.0,
                ejector_stroke: 0.006,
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

    /// Closed-loop check with an ideal rigid body (no motor lag): hover converges to setpoint.
    /// Collective thrust (N) after `secs` of a module held at its setpoint while its velocity
    /// reads `vz` (pushed up by a neighbour, or pulled down by an unknown load).
    fn collective_after_windup(vz: f64, secs: f64) -> f64 {
        use crate::{FlightController, Gains};
        use hexa_hal::{FlightCommand, NavState};
        use nalgebra::UnitQuaternion;
        let p = params();
        let mut fc = FlightController::new(&p, Gains::default());
        let nav = NavState {
            t_us: 0,
            position: Vector3::zeros(),
            velocity: Vector3::new(0.0, 0.0, vz),
            attitude: UnitQuaternion::identity(),
            angular_rate: Vector3::zeros(),
            valid: true,
        };
        let cmd = FlightCommand::Position {
            position: Vector3::zeros(),
            velocity: Vector3::zeros(),
            accel: Vector3::zeros(),
            yaw: 0.0,
            thrust_ff: 0.0,
        };
        let mut c = 0.0;
        for _ in 0..(secs / 0.002) as usize {
            c = fc.update(&cmd, &nav, 0.002).collective;
        }
        c
    }

    #[test]
    fn vertical_integrator_winds_up_for_load_but_not_far_down() {
        let p = params();
        let g = crate::Gains::default();
        let hover = p.mass * p.gravity;
        // Pushed up for long: lift may drop by at most the ordinary limit (plus the P term).
        let pushed = collective_after_windup(0.5, 30.0);
        assert!(pushed >= p.mass * (p.gravity - g.vel_i_limit - g.vel_p.z * 0.5) - 1e-6, "{pushed} of {hover}");
        // Pulled down for long: the integrator may use the spare thrust, not more.
        let pulled = collective_after_windup(-0.5, 30.0);
        assert!(pulled > hover + 0.5 * p.spare_thrust(0.3), "{pulled}");
        assert!(pulled <= hover + p.spare_thrust(0.3) + p.mass * g.vel_p.z * 0.5 + 1e-6, "{pulled}");
    }

    #[test]
    fn leaving_a_structure_clears_the_horizontal_integrator() {
        use crate::{FlightController, Gains};
        use hexa_hal::{FlightCommand, FlightProfile, NavState};
        use nalgebra::UnitQuaternion;
        let p = params();
        let docked = FlightProfile { inertia_scale: Vector3::new(1.0, 1.0, 4.0), vertical_gain_scale: 2.0, lateral_thrust: true };
        let tilt_after = |leave: bool| {
            let mut fc = FlightController::new(&p, Gains::default());
            fc.set_profile(&docked);
            // Docked 3 cm off its slot for 20 s: the structure holds it there.
            let mut nav = NavState {
                t_us: 0,
                position: Vector3::new(0.03, 0.0, 0.0),
                velocity: Vector3::zeros(),
                attitude: UnitQuaternion::identity(),
                angular_rate: Vector3::zeros(),
                valid: true,
            };
            let cmd = |at: Vector3<f64>| FlightCommand::Position {
                position: at,
                velocity: Vector3::zeros(),
                accel: Vector3::zeros(),
                yaw: 0.0,
                thrust_ff: 0.0,
            };
            for _ in 0..10_000 {
                fc.update(&cmd(Vector3::zeros()), &nav, 0.002);
            }
            if leave {
                fc.set_profile(&FlightProfile::FREE);
            } else {
                fc.set_vertical_gain_scale(1.0);
            }
            // Free again and at its new setpoint: it should hang level.
            nav.position = Vector3::new(0.5, 0.0, 0.0);
            let q = fc.update(&cmd(nav.position), &nav, 0.002).attitude_setpoint;
            q.angle()
        };
        assert!(tilt_after(true) < 1e-3, "{}", tilt_after(true));
        assert!(tilt_after(false) > 0.01, "the wound-up integrator would tilt it: {}", tilt_after(false));
    }

    #[test]
    fn closed_loop_rigid_body_reaches_setpoint() {
        use crate::{FlightController, Gains};
        use hexa_hal::{FlightCommand, NavState};
        use nalgebra::UnitQuaternion;
        let p = params();
        let mut fc = FlightController::new(&p, Gains::default());
        let mut nav = NavState {
            t_us: 0,
            position: Vector3::zeros(),
            velocity: Vector3::zeros(),
            attitude: UnitQuaternion::identity(),
            angular_rate: Vector3::zeros(),
            valid: true,
        };
        let target = Vector3::new(1.0, -0.5, 2.0);
        let cmd =
            FlightCommand::Position { position: target, velocity: Vector3::zeros(), accel: Vector3::zeros(), yaw: 0.3, thrust_ff: 0.0 };
        let dt = 0.002;
        let alloc = crate::Allocator::new(&p);
        for _ in 0..(8.0 / dt) as usize {
            let out = fc.update(&cmd, &nav, dt);
            let w = alloc.wrench(&out.allocation.thrusts);
            let f_world = nav.attitude * w.force - Vector3::new(0.0, 0.0, p.mass * p.gravity);
            let tau = w.torque;
            let wdot = p.inertia.try_inverse().unwrap() * (tau - nav.angular_rate.cross(&(p.inertia * nav.angular_rate)));
            nav.velocity += f_world / p.mass * dt;
            nav.position += nav.velocity * dt;
            nav.angular_rate += wdot * dt;
            nav.attitude *= UnitQuaternion::from_scaled_axis(nav.angular_rate * dt);
        }
        assert!((nav.position - target).norm() < 0.02, "pos {:?}", nav.position);
        assert!((nav.attitude.euler_angles().2 - 0.3).abs() < 0.02);
    }

    #[test]
    fn a_free_canted_module_corrects_small_offsets_level_and_tilts_for_large_ones() {
        use crate::{FlightController, Gains};
        use hexa_hal::{FlightCommand, NavState};
        use nalgebra::UnitQuaternion;
        let nav = NavState {
            t_us: 0,
            position: Vector3::zeros(),
            velocity: Vector3::zeros(),
            attitude: UnitQuaternion::identity(),
            angular_rate: Vector3::zeros(),
            valid: true,
        };
        let tilt = |p: &hexa_core::params::ModuleParams, dx: f64| {
            let mut fc = FlightController::new(p, Gains::default());
            let cmd = FlightCommand::Position {
                position: Vector3::new(dx, 0.0, 0.0),
                velocity: Vector3::zeros(),
                accel: Vector3::zeros(),
                yaw: 0.0,
                thrust_ff: 0.0,
            };
            fc.update(&cmd, &nav, 0.002).attitude_setpoint.angle()
        };
        // 2 cm off: the push needed is well inside the canted rotors' reach.
        assert!(tilt(&params_canted(), 0.02) < 1e-9);
        assert!(tilt(&params(), 0.02) > 1e-3);
        // 1 m off: far beyond it, so the module tilts as well.
        assert!(tilt(&params_canted(), 1.0) > 0.05);
    }
}
