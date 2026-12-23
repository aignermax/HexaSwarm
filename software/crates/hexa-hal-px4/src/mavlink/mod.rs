//! Minimal MAVLink v2 codec for the messages the PX4 link needs.
//!
//! No external MAVLink crate: framing ([`codec`]), checksum ([`crc`]), zero-extending field
//! access ([`wire`]) and ten message types. Field order and CRC_EXTRA are taken from pymavlink's
//! common dialect and checked against byte vectors pymavlink packed (`tests/codec_golden.rs`).

pub mod codec;
pub mod commands;
pub mod crc;
pub mod telemetry;
pub mod wire;

pub use codec::{Encoder, Frame, Parser, ParserStats};
pub use commands::{CommandLong, ParamSet, SetAttitudeTarget, SetPositionTargetLocalNed};
pub use telemetry::{AttitudeQuaternion, BatteryStatus, EscStatus, Heartbeat, HighresImu, LocalPositionNed};

use wire::{Reader, Writer};

/// MAVLink enum values used by the link (common dialect).
pub mod consts {
    pub const MAV_TYPE_HEXAROTOR: u8 = 13;
    pub const MAV_TYPE_ONBOARD_CONTROLLER: u8 = 18;
    pub const MAV_AUTOPILOT_PX4: u8 = 12;
    pub const MAV_AUTOPILOT_INVALID: u8 = 8;
    pub const MAV_STATE_ACTIVE: u8 = 4;
    pub const MAV_MODE_FLAG_CUSTOM_MODE_ENABLED: u8 = 1;
    pub const MAV_MODE_FLAG_SAFETY_ARMED: u8 = 128;
    pub const MAV_FRAME_LOCAL_NED: u8 = 1;
    pub const MAV_CMD_NAV_LAND: u16 = 21;
    pub const MAV_CMD_DO_SET_MODE: u16 = 176;
    pub const MAV_CMD_COMPONENT_ARM_DISARM: u16 = 400;
    pub const MAV_COMP_ID_AUTOPILOT1: u8 = 1;
    pub const MAV_COMP_ID_ONBOARD_COMPUTER: u8 = 191;
    pub const MAVLINK_VERSION: u8 = 3;
}

/// One decoded message.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Message {
    Heartbeat(Heartbeat),
    AttitudeQuaternion(AttitudeQuaternion),
    LocalPositionNed(LocalPositionNed),
    HighresImu(HighresImu),
    BatteryStatus(BatteryStatus),
    EscStatus(EscStatus),
    SetPositionTargetLocalNed(SetPositionTargetLocalNed),
    SetAttitudeTarget(SetAttitudeTarget),
    CommandLong(CommandLong),
    ParamSet(ParamSet),
}

/// (message id, CRC_EXTRA) of every supported message.
const TABLE: [(u32, u8); 10] = [(0, 50), (31, 246), (32, 185), (105, 93), (147, 154), (291, 10), (84, 143), (82, 49), (76, 152), (23, 168)];

impl Message {
    pub fn id(&self) -> u32 {
        match self {
            Message::Heartbeat(_) => 0,
            Message::AttitudeQuaternion(_) => 31,
            Message::LocalPositionNed(_) => 32,
            Message::HighresImu(_) => 105,
            Message::BatteryStatus(_) => 147,
            Message::EscStatus(_) => 291,
            Message::SetPositionTargetLocalNed(_) => 84,
            Message::SetAttitudeTarget(_) => 82,
            Message::CommandLong(_) => 76,
            Message::ParamSet(_) => 23,
        }
    }

    /// CRC_EXTRA of a message id, `None` for ids this codec does not know.
    pub fn crc_extra(id: u32) -> Option<u8> {
        TABLE.iter().find(|(i, _)| *i == id).map(|(_, c)| *c)
    }

    /// Untrimmed payload in wire order.
    pub fn payload(&self) -> Vec<u8> {
        let mut w = Writer::default();
        match self {
            Message::Heartbeat(m) => m.write(&mut w),
            Message::AttitudeQuaternion(m) => m.write(&mut w),
            Message::LocalPositionNed(m) => m.write(&mut w),
            Message::HighresImu(m) => m.write(&mut w),
            Message::BatteryStatus(m) => m.write(&mut w),
            Message::EscStatus(m) => m.write(&mut w),
            Message::SetPositionTargetLocalNed(m) => m.write(&mut w),
            Message::SetAttitudeTarget(m) => m.write(&mut w),
            Message::CommandLong(m) => m.write(&mut w),
            Message::ParamSet(m) => m.write(&mut w),
        }
        w.buf
    }

    /// Decode a (possibly trimmed) payload; missing trailing bytes read as zero.
    pub fn decode(id: u32, payload: &[u8]) -> Option<Self> {
        let r = &mut Reader::new(payload);
        Some(match id {
            0 => Message::Heartbeat(Heartbeat::read(r)),
            31 => Message::AttitudeQuaternion(AttitudeQuaternion::read(r)),
            32 => Message::LocalPositionNed(LocalPositionNed::read(r)),
            105 => Message::HighresImu(HighresImu::read(r)),
            147 => Message::BatteryStatus(BatteryStatus::read(r)),
            291 => Message::EscStatus(EscStatus::read(r)),
            84 => Message::SetPositionTargetLocalNed(SetPositionTargetLocalNed::read(r)),
            82 => Message::SetAttitudeTarget(SetAttitudeTarget::read(r)),
            76 => Message::CommandLong(CommandLong::read(r)),
            23 => Message::ParamSet(ParamSet::read(r)),
            _ => return None,
        })
    }
}
