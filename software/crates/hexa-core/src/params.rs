//! Module parameters as plain data. The composition root fills them from
//! `engineering/parameters/hx500.yaml` and the generated CAD/analysis JSON; the core never reads files.

use nalgebra::{Matrix3, Vector3};
use serde::{Deserialize, Serialize};

use crate::hex::Face;

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ModuleGeometry {
    /// Flat-to-flat width of the hexagon (m).
    pub flat_to_flat: f64,
    /// Nominal face-to-face gap of a locked dock (m).
    pub dock_gap: f64,
    /// Body height, deck top to bottom guard (m).
    pub body_height: f64,
    pub rotor_count: usize,
    pub rotor_diameter: f64,
    /// Distance of the rotor axes from the module centre, on vertex directions (m).
    pub rotor_radius_position: f64,
    /// Spin of rotor i: +1 counter-clockwise seen from above, -1 clockwise. HX-500 uses PPNPNN (ADR-0009),
    /// which keeps full control margin after 4 of 6 single rotor failures (alternating PNPNPN
    /// keeps none); see `hexa-flight` allocation tests and ADR-0003.
    pub rotor_spin_pattern: Vec<f64>,
    /// Cant of rotor i (rad): its thrust axis tilts by this angle towards the
    /// counter-clockwise tangent of the rotor circle. Missing entries are 0. Canted rotors let
    /// a level module push sideways (ADR-0009).
    #[serde(default)]
    pub rotor_cant: Vec<f64>,
}

impl ModuleGeometry {
    /// Centre-to-centre distance of docked neighbours (m).
    pub fn pitch(&self) -> f64 {
        self.flat_to_flat + self.dock_gap
    }

    /// Distance from centre to a vertex (m).
    pub fn circumradius(&self) -> f64 {
        self.flat_to_flat / 3f64.sqrt()
    }

    /// Height of the deck surface above the body origin (m).
    pub fn deck_top_z(&self) -> f64 {
        self.body_height / 2.0
    }

    /// Rotor hub position in the body frame. Rotors sit on vertex directions 30° + 60°·i.
    pub fn rotor_position(&self, i: usize) -> Vector3<f64> {
        let a = std::f64::consts::FRAC_PI_6 + i as f64 * std::f64::consts::FRAC_PI_3;
        Vector3::new(self.rotor_radius_position * a.cos(), self.rotor_radius_position * a.sin(), 0.0)
    }

    /// Thrust axis of rotor i in the body frame (unit vector).
    pub fn rotor_axis(&self, i: usize) -> Vector3<f64> {
        let c = self.rotor_cant.get(i).copied().unwrap_or(0.0);
        let a = std::f64::consts::FRAC_PI_6 + i as f64 * std::f64::consts::FRAC_PI_3;
        Vector3::new(-a.sin() * c.sin(), a.cos() * c.sin(), c.cos())
    }

    /// +1 for counter-clockwise seen from above, -1 otherwise.
    /// The reaction torque on the body has the opposite sign.
    pub fn rotor_spin(&self, i: usize) -> f64 {
        self.rotor_spin_pattern[i]
    }

    /// Centre of the dock face in the body frame.
    pub fn face_center(&self, face: Face) -> Vector3<f64> {
        let (nx, ny) = face.normal();
        Vector3::new(nx, ny, 0.0) * (self.flat_to_flat / 2.0)
    }

    pub fn rotor_disk_area(&self) -> f64 {
        std::f64::consts::PI * (self.rotor_diameter / 2.0).powi(2)
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RotorParams {
    /// Maximum static thrust of one rotor (N).
    pub thrust_max: f64,
    /// Rotor reaction torque per unit thrust (m).
    pub yaw_torque_per_thrust: f64,
    /// First-order thrust response time constant (s).
    pub time_constant: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct DockParams {
    /// Lateral misalignment the cone still captures (m).
    pub capture_radius: f64,
    /// Maximum angular misalignment for capture (rad).
    pub capture_angle: f64,
    /// Half angle of the receptacle cone (rad). Withdrawing the probe by `a` opens
    /// `a · tan(half angle)` of lateral clearance.
    pub cone_half_angle: f64,
    pub stiffness_translational: f64,
    pub stiffness_rotational: f64,
    pub damping_ratio: f64,
    /// Per-face force above which the joint is treated as failed (N).
    pub force_limit: f64,
    pub moment_limit: f64,
    /// Passive latch retention force (N).
    pub latch_retention: f64,
    /// Force (N) and stroke (m) of the ejector that pushes the probe out while the bolt is
    /// retracted.
    pub ejector_force: f64,
    pub ejector_stroke: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct BatteryParams {
    pub usable_energy_j: f64,
    pub reserve_fraction: f64,
    pub voltage_full: f64,
    pub voltage_empty: f64,
    pub internal_resistance: f64,
    /// Electrical power the pack can deliver continuously (W).
    pub power_continuous: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PowerModel {
    pub air_density: f64,
    pub figure_of_merit: f64,
    pub motor_efficiency: f64,
    pub esc_efficiency: f64,
    /// Multiplier ≥ 1 on induced power for the deck grating pressure loss.
    pub deck_loss_factor: f64,
    /// Constant avionics load (W).
    pub avionics_power: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ModuleParams {
    pub geometry: ModuleGeometry,
    pub mass: f64,
    /// Centre of mass in the body frame (m).
    pub com: Vector3<f64>,
    /// Inertia about the centre of mass, body axes (kg·m²).
    pub inertia: Matrix3<f64>,
    pub rotor: RotorParams,
    pub dock: DockParams,
    pub battery: BatteryParams,
    pub power: PowerModel,
    pub gravity: f64,
}

impl ModuleParams {
    pub fn weight(&self) -> f64 {
        self.mass * self.gravity
    }

    pub fn thrust_max_total(&self) -> f64 {
        self.rotor.thrust_max * self.geometry.rotor_count as f64
    }

    /// Thrust a module can spare for payload while keeping `reserve` (fraction of max thrust)
    /// for control authority (N).
    pub fn spare_thrust(&self, reserve: f64) -> f64 {
        self.thrust_max_total() * (1.0 - reserve) - self.weight()
    }

    /// Electrical power to hover with total thrust `thrust` (W), momentum theory with
    /// figure of merit, deck loss, motor and ESC efficiency, plus avionics.
    pub fn electrical_power(&self, thrust: f64) -> f64 {
        let n = self.geometry.rotor_count as f64;
        let per_rotor = (thrust / n).max(0.0);
        let area = self.geometry.rotor_disk_area();
        let ideal = per_rotor.powf(1.5) / (2.0 * self.power.air_density * area).sqrt();
        let shaft = ideal * self.power.deck_loss_factor / self.power.figure_of_merit;
        n * shaft / (self.power.motor_efficiency * self.power.esc_efficiency) + self.power.avionics_power
    }
}

#[cfg(any(test, feature = "fixtures"))]
pub mod fixtures {
    use super::*;

    /// Test-only parameter set, numerically close to HX-500. Production code loads
    /// the real values from `engineering/parameters`.
    pub fn module() -> ModuleParams {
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
                capture_angle: 5f64.to_radians(),
                cone_half_angle: 30f64.to_radians(),
                stiffness_translational: 2.0e5,
                stiffness_rotational: 300.0,
                damping_ratio: 0.1,
                force_limit: 300.0,
                moment_limit: 8.0,
                latch_retention: 400.0,
                ejector_force: 8.0,
                ejector_stroke: 0.006,
            },
            battery: BatteryParams {
                usable_energy_j: 0.8 * 194.4 * 3600.0,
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
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rotors_sit_on_vertex_directions_and_spins_balance() {
        let g = fixtures::module().geometry;
        let p = g.rotor_position(0);
        assert!((p.y.atan2(p.x) - 30f64.to_radians()).abs() < 1e-12);
        let net: f64 = (0..6).map(|i| g.rotor_spin(i)).sum();
        assert_eq!(net, 0.0);
    }

    #[test]
    fn hover_power_grows_with_thrust_to_the_power_1_5() {
        let m = fixtures::module();
        let p1 = m.electrical_power(20.0) - m.power.avionics_power;
        let p2 = m.electrical_power(40.0) - m.power.avionics_power;
        assert!((p2 / p1 - 2f64.powf(1.5)).abs() < 1e-9);
    }
}
