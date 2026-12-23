//! Messages PX4 sends to the companion. Field order is wire order (pymavlink common dialect;
//! ESC_STATUS from `tools/px4_supplement.xml`, *assumed*). Extension fields we do not use are
//! left out: on decode they are skipped, on encode they would be trailing zeros anyway.

use super::wire::{Reader, Writer};

/// HEARTBEAT (0), CRC_EXTRA 50.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Heartbeat {
    pub custom_mode: u32,
    pub mav_type: u8,
    pub autopilot: u8,
    pub base_mode: u8,
    pub system_status: u8,
    pub mavlink_version: u8,
}

impl Heartbeat {
    pub(super) fn write(&self, w: &mut Writer) {
        w.u32(self.custom_mode);
        w.u8(self.mav_type);
        w.u8(self.autopilot);
        w.u8(self.base_mode);
        w.u8(self.system_status);
        w.u8(self.mavlink_version);
    }
    pub(super) fn read(r: &mut Reader) -> Self {
        Self {
            custom_mode: r.u32(),
            mav_type: r.u8(),
            autopilot: r.u8(),
            base_mode: r.u8(),
            system_status: r.u8(),
            mavlink_version: r.u8(),
        }
    }
}

/// ATTITUDE_QUATERNION (31), CRC_EXTRA 246. Body FRD to local NED; `q` is (w, x, y, z).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AttitudeQuaternion {
    pub time_boot_ms: u32,
    pub q: [f32; 4],
    /// Body rates about FRD x, y, z (rad/s).
    pub rates: [f32; 3],
}

impl AttitudeQuaternion {
    pub(super) fn write(&self, w: &mut Writer) {
        w.u32(self.time_boot_ms);
        w.f32s(&self.q);
        w.f32s(&self.rates);
    }
    pub(super) fn read(r: &mut Reader) -> Self {
        Self { time_boot_ms: r.u32(), q: r.f32s(), rates: r.f32s() }
    }
}

/// LOCAL_POSITION_NED (32), CRC_EXTRA 185.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LocalPositionNed {
    pub time_boot_ms: u32,
    pub position: [f32; 3],
    pub velocity: [f32; 3],
}

impl LocalPositionNed {
    pub(super) fn write(&self, w: &mut Writer) {
        w.u32(self.time_boot_ms);
        w.f32s(&self.position);
        w.f32s(&self.velocity);
    }
    pub(super) fn read(r: &mut Reader) -> Self {
        Self { time_boot_ms: r.u32(), position: r.f32s(), velocity: r.f32s() }
    }
}

/// HIGHRES_IMU (105), CRC_EXTRA 93. Body FRD, SI units (m/s², rad/s, gauss, hPa, °C).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct HighresImu {
    pub time_usec: u64,
    pub accel: [f32; 3],
    pub gyro: [f32; 3],
    pub mag: [f32; 3],
    pub abs_pressure: f32,
    pub diff_pressure: f32,
    pub pressure_alt: f32,
    pub temperature: f32,
    pub fields_updated: u16,
    /// Extension field.
    pub id: u8,
}

impl HighresImu {
    pub(super) fn write(&self, w: &mut Writer) {
        w.u64(self.time_usec);
        w.f32s(&self.accel);
        w.f32s(&self.gyro);
        w.f32s(&self.mag);
        w.f32(self.abs_pressure);
        w.f32(self.diff_pressure);
        w.f32(self.pressure_alt);
        w.f32(self.temperature);
        w.u16(self.fields_updated);
        w.u8(self.id);
    }
    pub(super) fn read(r: &mut Reader) -> Self {
        Self {
            time_usec: r.u64(),
            accel: r.f32s(),
            gyro: r.f32s(),
            mag: r.f32s(),
            abs_pressure: r.f32(),
            diff_pressure: r.f32(),
            pressure_alt: r.f32(),
            temperature: r.f32(),
            fields_updated: r.u16(),
            id: r.u8(),
        }
    }
}

/// BATTERY_STATUS (147), CRC_EXTRA 154. Base fields only.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BatteryStatus {
    /// mAh, −1 if unknown.
    pub current_consumed: i32,
    /// hJ (100 J), −1 if unknown.
    pub energy_consumed: i32,
    /// c°C, `i16::MAX` if unknown.
    pub temperature: i16,
    /// Cell voltages in mV, `u16::MAX` for cells that are not present.
    pub voltages: [u16; 10],
    /// cA, −1 if unknown.
    pub current_battery: i16,
    pub id: u8,
    pub battery_function: u8,
    pub battery_type: u8,
    /// Percent, −1 if unknown.
    pub battery_remaining: i8,
}

impl BatteryStatus {
    pub(super) fn write(&self, w: &mut Writer) {
        w.i32(self.current_consumed);
        w.i32(self.energy_consumed);
        w.i16(self.temperature);
        self.voltages.iter().for_each(|&v| w.u16(v));
        w.i16(self.current_battery);
        w.u8(self.id);
        w.u8(self.battery_function);
        w.u8(self.battery_type);
        w.i8(self.battery_remaining);
    }
    pub(super) fn read(r: &mut Reader) -> Self {
        Self {
            current_consumed: r.i32(),
            energy_consumed: r.i32(),
            temperature: r.i16(),
            voltages: core::array::from_fn(|_| r.u16()),
            current_battery: r.i16(),
            id: r.u8(),
            battery_function: r.u8(),
            battery_type: r.u8(),
            battery_remaining: r.i8(),
        }
    }
}

/// ESC_STATUS (291), CRC_EXTRA 10 (*assumed* definition, see `tools/px4_supplement.xml`).
/// Four ESCs per message, starting at `index`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct EscStatus {
    pub time_usec: u64,
    pub rpm: [i32; 4],
    pub voltage: [f32; 4],
    pub current: [f32; 4],
    pub index: u8,
}

impl EscStatus {
    pub(super) fn write(&self, w: &mut Writer) {
        w.u64(self.time_usec);
        self.rpm.iter().for_each(|&v| w.i32(v));
        w.f32s(&self.voltage);
        w.f32s(&self.current);
        w.u8(self.index);
    }
    pub(super) fn read(r: &mut Reader) -> Self {
        Self { time_usec: r.u64(), rpm: core::array::from_fn(|_| r.i32()), voltage: r.f32s(), current: r.f32s(), index: r.u8() }
    }
}
