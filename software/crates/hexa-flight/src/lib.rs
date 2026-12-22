//! Low-level flight control for one HX-500 module.
//!
//! On hardware this layer is PX4 on the Pixhawk (ADR-0002). In simulation `hexa-sim` runs this
//! crate as the flight-controller firmware stand-in, so that the companion software above it
//! (`hexa-drone`, `hexa-swarm`) sees the same command interface in SIL as on the module.

pub mod allocation;
pub mod controller;

pub use allocation::{Allocation, Allocator};
pub use controller::{FlightController, FlightOutput, Gains};

#[cfg(test)]
pub(crate) mod tests {
    use hexa_core::params::*;
    use nalgebra::{Matrix3, Vector3};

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
                stiffness_translational: 2e5,
                stiffness_rotational: 300.0,
                damping_ratio: 0.1,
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

    /// Closed-loop check with an ideal rigid body (no motor lag): hover converges to setpoint.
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
        let cmd = FlightCommand::Position { position: target, velocity: Vector3::zeros(), accel: Vector3::zeros(), yaw: 0.3, thrust_ff: 0.0 };
        let dt = 0.002;
        let alloc = crate::Allocator::new(&p);
        for _ in 0..(8.0 / dt) as usize {
            let out = fc.update(&cmd, &nav, dt);
            let w = alloc.wrench(&out.allocation.thrusts);
            let f_world = nav.attitude * Vector3::new(0.0, 0.0, w[0]) - Vector3::new(0.0, 0.0, p.mass * p.gravity);
            let tau = Vector3::new(w[1], w[2], w[3]);
            let wdot = p.inertia.try_inverse().unwrap() * (tau - nav.angular_rate.cross(&(p.inertia * nav.angular_rate)));
            nav.velocity += f_world / p.mass * dt;
            nav.position += nav.velocity * dt;
            nav.angular_rate += wdot * dt;
            nav.attitude = nav.attitude * UnitQuaternion::from_scaled_axis(nav.angular_rate * dt);
        }
        assert!((nav.position - target).norm() < 0.02, "pos {:?}", nav.position);
        assert!((nav.attitude.euler_angles().2 - 0.3).abs() < 0.02);
    }
}
