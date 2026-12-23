//! Simulation configuration: rates, sensor imperfections, network, environment.

use nalgebra::Vector3;
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SimConfig {
    /// Physics step (s).
    pub dt: f64,
    /// Physics steps per flight-controller update (500 Hz at dt = 1 ms).
    pub fc_divider: u32,
    pub seed: u64,
    pub sensors: SensorConfig,
    pub network: NetworkConfig,
    pub environment: EnvironmentConfig,
}

impl Default for SimConfig {
    fn default() -> Self {
        Self {
            dt: 0.001,
            fc_divider: 2,
            seed: 1,
            sensors: SensorConfig::default(),
            network: NetworkConfig::default(),
            environment: EnvironmentConfig::default(),
        }
    }
}

/// Sensor imperfections. Values are assumptions for an RTK-GNSS + vision-aided EKF, a
/// global-shutter fiducial camera at < 0.6 m range and strain-gauge load cells.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SensorConfig {
    pub position_sigma: f64,
    pub velocity_sigma: f64,
    pub attitude_sigma: f64,
    pub gyro_sigma: f64,
    pub accel_sigma: f64,
    /// Delay of the navigation solution seen by the companion computer (s).
    pub nav_latency: f64,
    pub position_quantum: f64,
    pub relative_sigma: f64,
    pub relative_range: f64,
    pub force_sigma: f64,
    pub force_quantum: f64,
}

impl Default for SensorConfig {
    fn default() -> Self {
        Self {
            position_sigma: 0.01,
            velocity_sigma: 0.02,
            attitude_sigma: 0.2f64.to_radians(),
            gyro_sigma: 0.005,
            accel_sigma: 0.05,
            nav_latency: 0.02,
            position_quantum: 0.001,
            relative_sigma: 0.001,
            relative_range: 0.6,
            force_sigma: 0.5,
            force_quantum: 0.1,
        }
    }
}

impl SensorConfig {
    /// Perfect sensors, for controller unit checks.
    pub fn ideal() -> Self {
        Self {
            position_sigma: 0.0,
            velocity_sigma: 0.0,
            attitude_sigma: 0.0,
            gyro_sigma: 0.0,
            accel_sigma: 0.0,
            nav_latency: 0.0,
            position_quantum: 0.0,
            relative_sigma: 0.0,
            relative_range: 0.6,
            force_sigma: 0.0,
            force_quantum: 0.0,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct NetworkConfig {
    pub latency: f64,
    pub jitter: f64,
    pub loss: f64,
    /// Radio range (m).
    pub range: f64,
}

impl Default for NetworkConfig {
    fn default() -> Self {
        Self { latency: 0.005, jitter: 0.003, loss: 0.01, range: 100.0 }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct EnvironmentConfig {
    pub air_density: f64,
    pub gravity: f64,
    /// Mean wind, world frame (m/s).
    pub wind: Vector3<f64>,
    /// Standard deviation of gusts (m/s); first-order Gauss–Markov process.
    pub gust_sigma: f64,
    pub gust_time_constant: f64,
    /// Drag coefficient of a module body (side and top).
    pub module_drag_coefficient: f64,
}

impl Default for EnvironmentConfig {
    fn default() -> Self {
        Self {
            air_density: 1.225,
            gravity: 9.80665,
            wind: Vector3::zeros(),
            gust_sigma: 0.0,
            gust_time_constant: 2.0,
            module_drag_coefficient: 1.1,
        }
    }
}
