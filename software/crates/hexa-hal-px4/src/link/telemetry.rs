//! PX4 telemetry → HAL types (world ENU, body FLU, SI). Pure functions plus a store of the
//! latest samples with their arrival times on the companion clock.

use hexa_hal::{BatteryTelemetry, ImuSample, Micros, MotorTelemetry, NavState};
use nalgebra::{Quaternion, UnitQuaternion, Vector3};

use super::config::LinkConfig;
use crate::frames::{attitude_ned_to_enu, frd_to_flu, ned_to_enu};
use crate::mavlink::consts::{MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, MAV_MODE_FLAG_SAFETY_ARMED};
use crate::mavlink::{AttitudeQuaternion, BatteryStatus, EscStatus, Heartbeat, HighresImu, LocalPositionNed};

/// PX4 custom main modes (`px4_custom_mode.h`, *assumed* from memory): byte 2 of `custom_mode`
/// is the main mode, byte 3 the sub mode.
pub const PX4_MAIN_MODE_AUTO: u8 = 4;
pub const PX4_MAIN_MODE_OFFBOARD: u8 = 6;
pub const PX4_AUTO_SUB_MODE_LAND: u8 = 6;

/// Vehicle state PX4 reports in its heartbeat.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Px4Status {
    pub armed: bool,
    pub offboard: bool,
    pub landing: bool,
}

impl Px4Status {
    pub fn from_heartbeat(h: &Heartbeat) -> Self {
        let custom = h.base_mode & MAV_MODE_FLAG_CUSTOM_MODE_ENABLED != 0;
        let main = (h.custom_mode >> 16) as u8;
        let sub = (h.custom_mode >> 24) as u8;
        Self {
            armed: h.base_mode & MAV_MODE_FLAG_SAFETY_ARMED != 0,
            offboard: custom && main == PX4_MAIN_MODE_OFFBOARD,
            landing: custom && main == PX4_MAIN_MODE_AUTO && sub == PX4_AUTO_SUB_MODE_LAND,
        }
    }
}

/// Body-to-world attitude (ENU/FLU) and FLU body rates. `None` for a zero quaternion.
pub fn attitude(m: &AttitudeQuaternion) -> Option<(UnitQuaternion<f64>, Vector3<f64>)> {
    let [w, x, y, z] = m.q.map(f64::from);
    let q = Quaternion::new(w, x, y, z);
    if q.norm().is_nan() || q.norm() <= 1e-6 {
        return None;
    }
    let rates = Vector3::from(m.rates.map(f64::from));
    Some((attitude_ned_to_enu(&UnitQuaternion::new_normalize(q)), frd_to_flu(&rates)))
}

/// Position and velocity in world ENU.
pub fn position(m: &LocalPositionNed) -> (Vector3<f64>, Vector3<f64>) {
    (ned_to_enu(&Vector3::from(m.position.map(f64::from))), ned_to_enu(&Vector3::from(m.velocity.map(f64::from))))
}

pub fn imu(m: &HighresImu, t_us: Micros) -> ImuSample {
    ImuSample { t_us, accel: frd_to_flu(&Vector3::from(m.accel.map(f64::from))), gyro: frd_to_flu(&Vector3::from(m.gyro.map(f64::from))) }
}

/// Battery state. Energy comes from PX4's state of charge times the pack energy (*assumed*
/// mapping); unknown values (−1, `i16::MAX`) become NaN rather than a plausible number.
pub fn battery(m: &BatteryStatus, cfg: &LinkConfig) -> BatteryTelemetry {
    let cells: Vec<f64> = m.voltages.iter().filter(|&&v| v != u16::MAX).map(|&v| f64::from(v) / 1000.0).collect();
    let voltage = if cells.is_empty() { f64::NAN } else { cells.iter().sum() };
    let current = if m.current_battery < 0 { f64::NAN } else { f64::from(m.current_battery) / 100.0 };
    let temperature = if m.temperature == i16::MAX { f64::NAN } else { f64::from(m.temperature) / 100.0 };
    let (energy_remaining, energy_fraction) = if m.battery_remaining < 0 {
        (f64::NAN, f64::NAN)
    } else {
        let soc = (f64::from(m.battery_remaining) / 100.0).clamp(0.0, 1.0);
        let r = cfg.reserve_fraction;
        (soc * cfg.pack_energy, ((soc - r) / (1.0 - r)).clamp(0.0, 1.0))
    };
    BatteryTelemetry { voltage, current, energy_remaining, energy_fraction, temperature }
}

/// Rotor thrust from ESC rpm (quadratic model, *assumed*) and failure flags while armed.
pub fn motors(rpm: &[Option<f64>; 6], armed: bool, cfg: &LinkConfig) -> MotorTelemetry {
    let mut out = MotorTelemetry::default();
    for (i, r) in rpm.iter().enumerate() {
        if let Some(r) = r {
            let ratio = r.abs() / cfg.rpm_at_thrust_max;
            out.thrust[i] = cfg.rotor_thrust_max * ratio * ratio;
            out.failed[i] = armed && r.abs() < cfg.failed_rpm;
        }
    }
    out
}

/// Latest telemetry, stamped with the companion time of arrival.
///
/// PX4's own timestamps (`time_boot_ms`) are on the flight controller clock; without a
/// TIMESYNC exchange the offset is unknown, so the arrival time is used.
#[derive(Clone, Debug, Default)]
pub struct TelemetryStore {
    attitude: Option<(Micros, UnitQuaternion<f64>, Vector3<f64>)>,
    position: Option<(Micros, Vector3<f64>, Vector3<f64>)>,
    imu: Option<ImuSample>,
    battery: Option<BatteryTelemetry>,
    rpm: [Option<f64>; 6],
}

impl TelemetryStore {
    pub fn on_attitude(&mut self, m: &AttitudeQuaternion, now: Micros) {
        if let Some((q, w)) = attitude(m) {
            self.attitude = Some((now, q, w));
        }
    }
    pub fn on_position(&mut self, m: &LocalPositionNed, now: Micros) {
        let (p, v) = position(m);
        self.position = Some((now, p, v));
    }
    pub fn on_imu(&mut self, m: &HighresImu, now: Micros) {
        self.imu = Some(imu(m, now));
    }
    pub fn on_battery(&mut self, m: &BatteryStatus, cfg: &LinkConfig) {
        self.battery = Some(battery(m, cfg));
    }
    pub fn on_esc(&mut self, m: &EscStatus) {
        for (k, &r) in m.rpm.iter().enumerate() {
            if let Some(slot) = self.rpm.get_mut(m.index as usize + k) {
                *slot = Some(f64::from(r));
            }
        }
    }

    /// Navigation solution. `valid` is false until attitude and position have arrived, when
    /// either is older than `stream_timeout`, or when PX4's heartbeat is gone.
    pub fn nav(&self, now: Micros, cfg: &LinkConfig, px4_alive: bool) -> NavState {
        let fresh = |t: Micros| now.saturating_sub(t) <= cfg.stream_timeout;
        let (ta, attitude, angular_rate) = self.attitude.unwrap_or((0, UnitQuaternion::identity(), Vector3::zeros()));
        let (tp, position, velocity) = self.position.unwrap_or((0, Vector3::zeros(), Vector3::zeros()));
        let have = self.attitude.is_some() && self.position.is_some();
        NavState { t_us: ta.max(tp), position, velocity, attitude, angular_rate, valid: have && fresh(ta) && fresh(tp) && px4_alive }
    }

    pub fn imu(&self) -> ImuSample {
        self.imu.unwrap_or(ImuSample { t_us: 0, accel: Vector3::zeros(), gyro: Vector3::zeros() })
    }

    pub fn battery(&self) -> BatteryTelemetry {
        self.battery.unwrap_or(BatteryTelemetry {
            voltage: f64::NAN,
            current: f64::NAN,
            energy_remaining: f64::NAN,
            energy_fraction: f64::NAN,
            temperature: f64::NAN,
        })
    }

    pub fn rpm(&self) -> &[Option<f64>; 6] {
        &self.rpm
    }
}
