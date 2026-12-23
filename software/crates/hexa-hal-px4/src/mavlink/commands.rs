//! Messages the companion sends to PX4. Field order is wire order (pymavlink common dialect;
//! the `thrust_body` extension of SET_ATTITUDE_TARGET from `tools/px4_supplement.xml`).

use super::wire::{Reader, Writer};

/// SET_POSITION_TARGET_LOCAL_NED (84), CRC_EXTRA 143.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SetPositionTargetLocalNed {
    pub time_boot_ms: u32,
    pub position: [f32; 3],
    pub velocity: [f32; 3],
    pub accel: [f32; 3],
    pub yaw: f32,
    pub yaw_rate: f32,
    /// POSITION_TARGET_TYPEMASK: a set bit means "ignore this field".
    pub type_mask: u16,
    pub target_system: u8,
    pub target_component: u8,
    /// MAV_FRAME; 1 = MAV_FRAME_LOCAL_NED.
    pub coordinate_frame: u8,
}

impl SetPositionTargetLocalNed {
    pub(super) fn write(&self, w: &mut Writer) {
        w.u32(self.time_boot_ms);
        w.f32s(&self.position);
        w.f32s(&self.velocity);
        w.f32s(&self.accel);
        w.f32(self.yaw);
        w.f32(self.yaw_rate);
        w.u16(self.type_mask);
        w.u8(self.target_system);
        w.u8(self.target_component);
        w.u8(self.coordinate_frame);
    }
    pub(super) fn read(r: &mut Reader) -> Self {
        Self {
            time_boot_ms: r.u32(),
            position: r.f32s(),
            velocity: r.f32s(),
            accel: r.f32s(),
            yaw: r.f32(),
            yaw_rate: r.f32(),
            type_mask: r.u16(),
            target_system: r.u8(),
            target_component: r.u8(),
            coordinate_frame: r.u8(),
        }
    }
}

/// SET_ATTITUDE_TARGET (82), CRC_EXTRA 49. `q` is body FRD to local NED, (w, x, y, z).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SetAttitudeTarget {
    pub time_boot_ms: u32,
    pub q: [f32; 4],
    pub body_rates: [f32; 3],
    /// Collective thrust, normalised 0..1.
    pub thrust: f32,
    pub target_system: u8,
    pub target_component: u8,
    /// ATTITUDE_TARGET_TYPEMASK: a set bit means "ignore this field".
    pub type_mask: u8,
    /// Extension: thrust vector in body FRD, normalised −1..1 (fully actuated vehicles).
    pub thrust_body: [f32; 3],
}

impl SetAttitudeTarget {
    pub(super) fn write(&self, w: &mut Writer) {
        w.u32(self.time_boot_ms);
        w.f32s(&self.q);
        w.f32s(&self.body_rates);
        w.f32(self.thrust);
        w.u8(self.target_system);
        w.u8(self.target_component);
        w.u8(self.type_mask);
        w.f32s(&self.thrust_body);
    }
    pub(super) fn read(r: &mut Reader) -> Self {
        Self {
            time_boot_ms: r.u32(),
            q: r.f32s(),
            body_rates: r.f32s(),
            thrust: r.f32(),
            target_system: r.u8(),
            target_component: r.u8(),
            type_mask: r.u8(),
            thrust_body: r.f32s(),
        }
    }
}

/// COMMAND_LONG (76), CRC_EXTRA 152.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CommandLong {
    pub params: [f32; 7],
    pub command: u16,
    pub target_system: u8,
    pub target_component: u8,
    pub confirmation: u8,
}

impl CommandLong {
    pub(super) fn write(&self, w: &mut Writer) {
        w.f32s(&self.params);
        w.u16(self.command);
        w.u8(self.target_system);
        w.u8(self.target_component);
        w.u8(self.confirmation);
    }
    pub(super) fn read(r: &mut Reader) -> Self {
        Self { params: r.f32s(), command: r.u16(), target_system: r.u8(), target_component: r.u8(), confirmation: r.u8() }
    }
}

/// PARAM_SET (23), CRC_EXTRA 168.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ParamSet {
    pub param_value: f32,
    pub target_system: u8,
    pub target_component: u8,
    /// Parameter name, NUL-padded (not NUL-terminated at 16 characters).
    pub param_id: [u8; 16],
    /// MAV_PARAM_TYPE; 9 = REAL32.
    pub param_type: u8,
}

impl ParamSet {
    pub const REAL32: u8 = 9;

    /// A REAL32 parameter write. Names longer than 16 bytes are cut.
    pub fn real32(target_system: u8, target_component: u8, name: &str, value: f32) -> Self {
        let mut param_id = [0u8; 16];
        for (d, s) in param_id.iter_mut().zip(name.bytes()) {
            *d = s;
        }
        Self { param_value: value, target_system, target_component, param_id, param_type: Self::REAL32 }
    }

    pub fn name(&self) -> &str {
        let end = self.param_id.iter().position(|&b| b == 0).unwrap_or(16);
        core::str::from_utf8(&self.param_id[..end]).unwrap_or("")
    }

    pub(super) fn write(&self, w: &mut Writer) {
        w.f32(self.param_value);
        w.u8(self.target_system);
        w.u8(self.target_component);
        w.bytes(&self.param_id);
        w.u8(self.param_type);
    }
    pub(super) fn read(r: &mut Reader) -> Self {
        Self { param_value: r.f32(), target_system: r.u8(), target_component: r.u8(), param_id: r.bytes(), param_type: r.u8() }
    }
}
