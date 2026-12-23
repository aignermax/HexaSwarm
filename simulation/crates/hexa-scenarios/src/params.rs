//! Loads module and vehicle parameters from the single sources of truth:
//! `engineering/parameters/hx500.yaml` and the generated `engineering/generated/*.json`
//! (CAD mass properties, propulsion/battery analysis). Every fallback is reported.

use hexa_core::load::VehicleParams;
use hexa_core::params::*;
use nalgebra::{Matrix3, Vector3};
use serde_json::Value as Json;
use serde_yaml::Value as Yaml;

pub const HX500_YAML: &str = include_str!("../../../../engineering/parameters/hx500.yaml");

#[derive(Clone, Debug)]
pub struct Parameters {
    pub module: ModuleParams,
    pub vehicle: VehicleParams,
    /// Provenance of each value that did not come from a generated file.
    pub notes: Vec<String>,
}

fn y(doc: &Yaml, path: &str) -> Option<f64> {
    let mut v = doc;
    for k in path.split('.') {
        v = v.get(k)?;
    }
    let v = v.get("value").unwrap_or(v);
    v.as_f64().or_else(|| v.as_i64().map(|i| i as f64))
}

fn j(doc: &Option<Json>, path: &str) -> Option<f64> {
    let mut v = doc.as_ref()?;
    for k in path.split('.') {
        v = v.get(k)?;
    }
    v.as_f64()
}

struct Src<'a> {
    yaml: Yaml,
    mass: Option<Json>,
    prop: Option<Json>,
    notes: &'a mut Vec<String>,
}

impl Src<'_> {
    fn yaml(&self, path: &str) -> f64 {
        y(&self.yaml, path).unwrap_or_else(|| panic!("hx500.yaml lacks {path}"))
    }

    /// Generated value, else a labelled fallback.
    fn generated(&mut self, which: &str, path: &str, fallback: f64, why: &str) -> f64 {
        let doc = if which == "mass" { &self.mass } else { &self.prop };
        match j(doc, path) {
            Some(v) => v,
            None => {
                self.notes.push(format!("ASSUMED {which}:{path} = {fallback} ({why})"));
                fallback
            }
        }
    }
}

pub fn from_sources(yaml: &str, mass_json: Option<&str>, prop_json: Option<&str>) -> Parameters {
    let mut notes = Vec::new();
    let mut s = Src {
        yaml: serde_yaml::from_str(yaml).expect("hx500.yaml parses"),
        mass: mass_json.and_then(|t| serde_json::from_str(t).ok()),
        prop: prop_json.and_then(|t| serde_json::from_str(t).ok()),
        notes: &mut notes,
    };
    let g = s.yaml("environment.g");
    let rho = s.yaml("environment.air_density");
    let spins: Vec<f64> = s
        .yaml
        .get("geometry")
        .and_then(|v| v.get("rotor_spin_pattern"))
        .and_then(|v| v.get("value"))
        .and_then(|v| v.as_sequence())
        .map(|seq| seq.iter().filter_map(|x| x.as_f64().or_else(|| x.as_i64().map(|i| i as f64))).collect())
        .expect("geometry.rotor_spin_pattern missing from hx500.yaml");
    let cant: Vec<f64> = s
        .yaml
        .get("geometry")
        .and_then(|v| v.get("rotor_cant"))
        .and_then(|v| v.get("value"))
        .and_then(|v| v.as_sequence())
        .map(|seq| seq.iter().filter_map(|x| x.as_f64().or_else(|| x.as_i64().map(|i| i as f64))).map(f64::to_radians).collect())
        .unwrap_or_default();
    let geometry = ModuleGeometry {
        flat_to_flat: s.yaml("geometry.flat_to_flat"),
        dock_gap: s.yaml("geometry.dock_gap"),
        body_height: s.yaml("geometry.body_height"),
        rotor_count: s.yaml("geometry.rotor_count") as usize,
        rotor_diameter: s.yaml("geometry.rotor_diameter"),
        rotor_radius_position: s.yaml("geometry.rotor_radius_position"),
        rotor_spin_pattern: spins,
        rotor_cant: cant,
    };
    let mass = s.generated("mass", "mass_kg", 2.4, "CAD mass properties not generated yet");
    let r = geometry.flat_to_flat / 3f64.sqrt();
    let iz = 5.0 / 12.0 * mass * r * r;
    let ixy = iz / 2.0 + mass * geometry.body_height.powi(2) / 12.0;
    let inertia =
        match s.mass.as_ref().and_then(|m| m.get("inertia_kgm2")).and_then(|v| serde_json::from_value::<[[f64; 3]; 3]>(v.clone()).ok()) {
            Some(m) => Matrix3::from_fn(|i, k| m[i][k]),
            None => {
                s.notes.push("ASSUMED inertia: uniform hexagonal plate".into());
                Matrix3::from_diagonal(&Vector3::new(ixy, ixy, iz))
            }
        };
    let com = match s.mass.as_ref().and_then(|m| m.get("com_m")).and_then(|v| serde_json::from_value::<[f64; 3]>(v.clone()).ok()) {
        Some(c) => Vector3::new(c[0], c[1], c[2]),
        None => Vector3::zeros(),
    };

    let cells = s.yaml("battery.series") * s.yaml("battery.parallel");
    let pack_wh = cells * s.yaml("battery.cell_capacity") * s.yaml("battery.cell_voltage_nominal");
    let usable_fraction = s.yaml("battery.usable_fraction");
    let usable_wh = s.generated("prop", "battery.usable_Wh", pack_wh * usable_fraction, "pack energy × usable fraction from hx500.yaml");
    let series = s.yaml("battery.series");
    let battery = BatteryParams {
        usable_energy_j: usable_wh * 3600.0,
        reserve_fraction: s.yaml("battery.reserve_fraction"),
        voltage_full: s.generated("prop", "battery.voltage_full_V", 4.2 * series, "4.2 V/cell"),
        voltage_empty: s.generated("prop", "battery.voltage_empty_V", 3.0 * series, "3.0 V/cell"),
        internal_resistance: s.generated(
            "prop",
            "battery.internal_resistance_ohm",
            0.016 * series / s.yaml("battery.parallel"),
            "≈16 mΩ per cell",
        ),
        power_continuous: s.yaml("battery.cell_current_continuous") * s.yaml("battery.parallel") * 3.6 * series,
    };
    let rotor = RotorParams {
        thrust_max: s.generated("prop", "rotor.thrust_max_N", 11.0, "typical 6-inch / 2207 bench data, mid of 10–13 N range"),
        yaw_torque_per_thrust: s.generated("prop", "rotor.yaw_torque_per_thrust_m", 0.010, "C_P/(2π C_T)·D for C_P/C_T ≈ 0.4"),
        time_constant: s.generated("prop", "rotor.time_constant_s", s.yaml("propulsion.motor_time_constant"), "hx500.yaml"),
    };
    let power = PowerModel {
        air_density: rho,
        figure_of_merit: s.generated("prop", "rotor.figure_of_merit", s.yaml("propulsion.figure_of_merit"), "hx500.yaml"),
        motor_efficiency: s.yaml("propulsion.motor_efficiency"),
        esc_efficiency: s.yaml("propulsion.esc_efficiency"),
        deck_loss_factor: s.generated("prop", "power_model.deck_loss_factor", 1.10, "screening estimate before the grating analysis"),
        avionics_power: s.yaml("avionics.avionics_power"),
    };
    let dock = DockParams {
        capture_radius: s.yaml("docking.capture_radius"),
        capture_angle: s.yaml("docking.capture_angle").to_radians(),
        cone_half_angle: s.yaml("docking.cone_half_angle_deg").to_radians(),
        stiffness_translational: s.yaml("docking.stiffness_translational"),
        stiffness_rotational: s.yaml("docking.stiffness_rotational"),
        damping_ratio: s.yaml("docking.damping_ratio"),
        force_limit: s.yaml("docking.force_limit"),
        moment_limit: s.yaml("docking.moment_limit"),
        latch_retention: s.yaml("docking.latch_retention_force"),
        ejector_force: s.yaml("docking.ejector_force"),
        ejector_stroke: s.yaml("docking.ejector_stroke"),
    };
    let vehicle = VehicleParams {
        mass: s.yaml("payload.vehicle_mass"),
        wheelbase: s.yaml("payload.vehicle_wheelbase"),
        track: s.yaml("payload.vehicle_track"),
        cg_height: s.yaml("payload.vehicle_cg_height"),
        cg_from_rear: s.yaml("payload.vehicle_wheelbase") / 2.0,
    };
    let module = ModuleParams { geometry, mass, com, inertia, rotor, dock, battery, power, gravity: g };
    Parameters { module, vehicle, notes }
}

/// Parameters from the repository files (generated JSON optional).
pub fn load() -> Parameters {
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../../../engineering/generated/");
    let read = |f: &str| std::fs::read_to_string(format!("{root}{f}")).ok();
    from_sources(HX500_YAML, read("module_mass_properties.json").as_deref(), read("propulsion.json").as_deref())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn yaml_alone_gives_a_flyable_module_and_reports_assumptions() {
        let p = from_sources(HX500_YAML, None, None);
        assert_eq!(p.module.geometry.rotor_count, 6);
        assert!(p.module.thrust_max_total() / p.module.weight() >= 2.0, "REQ-PROP-002");
        assert!(p.notes.iter().any(|n| n.contains("mass_kg")));
    }

    #[test]
    fn generated_json_overrides_fallbacks() {
        let mass = r#"{"mass_kg": 2.9, "com_m": [0,0,-0.005], "inertia_kgm2": [[0.06,0,0],[0,0.06,0],[0,0,0.11]]}"#;
        let p = from_sources(HX500_YAML, Some(mass), None);
        assert_eq!(p.module.mass, 2.9);
        assert_eq!(p.module.inertia[(2, 2)], 0.11);
        assert!(!p.notes.iter().any(|n| n.contains("mass_kg")));
    }
}
