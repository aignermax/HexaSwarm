//! Encode and decode against frames packed by pymavlink (`tools/gen_vectors.py`). The message
//! values here mirror the ones in the generator.

#[path = "golden/vectors.rs"]
mod vectors;

use hexa_hal_px4::mavlink::*;

fn check(name: &str, bytes: &[u8], crc_extra: u8, msg: Message) {
    assert_eq!(Message::crc_extra(msg.id()), Some(crc_extra), "{name}: CRC_EXTRA differs from pymavlink");
    let mut enc = Encoder::new(bytes[5], bytes[6]).with_seq(bytes[4]);
    assert_eq!(enc.encode(&msg), bytes, "{name}: encoded bytes differ from pymavlink");
    let frames = Parser::new().push(bytes);
    assert_eq!(frames.len(), 1, "{name}: pymavlink frame did not parse");
    let f = frames[0];
    assert_eq!((f.seq, f.sysid, f.compid), (bytes[4], bytes[5], bytes[6]));
    // Compare through the payload so that NaN fields compare by bit pattern.
    assert_eq!(f.message.payload(), msg.payload(), "{name}: decoded fields differ");
}

#[test]
fn heartbeats() {
    let px4 = Heartbeat { custom_mode: 6 << 16, mav_type: 13, autopilot: 12, base_mode: 0x99, system_status: 4, mavlink_version: 3 };
    check("HEARTBEAT_PX4", vectors::HEARTBEAT_PX4, vectors::HEARTBEAT_PX4_CRC_EXTRA, Message::Heartbeat(px4));
    let Message::Heartbeat(companion) = hexa_hal_px4::link::setpoints::companion_heartbeat() else { panic!() };
    check("HEARTBEAT_COMPANION", vectors::HEARTBEAT_COMPANION, vectors::HEARTBEAT_COMPANION_CRC_EXTRA, Message::Heartbeat(companion));
}

#[test]
fn telemetry() {
    let att = AttitudeQuaternion { time_boot_ms: 123456, q: [0.5, -0.5, 0.5, 0.5], rates: [0.25, -0.125, 1.5] };
    check("ATTITUDE_QUATERNION", vectors::ATTITUDE_QUATERNION, vectors::ATTITUDE_QUATERNION_CRC_EXTRA, Message::AttitudeQuaternion(att));
    let pos = LocalPositionNed { time_boot_ms: 5000, position: [1.5, -2.25, -3.0], velocity: [0.5, 0.75, 0.0] };
    check("LOCAL_POSITION_NED", vectors::LOCAL_POSITION_NED, vectors::LOCAL_POSITION_NED_CRC_EXTRA, Message::LocalPositionNed(pos));
    let imu = HighresImu {
        time_usec: 9_000_000_123,
        accel: [0.5, -0.25, -9.75],
        gyro: [0.125, -0.0625, 0.03125],
        mag: [0.2, 0.0, 0.4],
        abs_pressure: 1013.25,
        diff_pressure: 0.0,
        pressure_alt: 120.5,
        temperature: 31.5,
        fields_updated: 0x1FFF,
        id: 0,
    };
    check("HIGHRES_IMU", vectors::HIGHRES_IMU, vectors::HIGHRES_IMU_CRC_EXTRA, Message::HighresImu(imu));
    let mut voltages = [u16::MAX; 10];
    voltages[..6].copy_from_slice(&[4100, 4100, 4050, 4000, 4000, 4050]);
    let bat = BatteryStatus {
        current_consumed: 830,
        energy_consumed: 1200,
        temperature: 2550,
        voltages,
        current_battery: 1250,
        id: 0,
        battery_function: 1,
        battery_type: 3,
        battery_remaining: 72,
    };
    check("BATTERY_STATUS", vectors::BATTERY_STATUS, vectors::BATTERY_STATUS_CRC_EXTRA, Message::BatteryStatus(bat));
    let esc = EscStatus {
        time_usec: 77_000_000,
        rpm: [8000, -7900, 0, 12000],
        voltage: [24.5, 24.25, 24.0, 23.75],
        current: [5.5, 5.25, 0.0, 9.5],
        index: 4,
    };
    check("ESC_STATUS", vectors::ESC_STATUS, vectors::ESC_STATUS_CRC_EXTRA, Message::EscStatus(esc));
}

#[test]
fn setpoints() {
    let sp = SetPositionTargetLocalNed {
        time_boot_ms: 2000,
        position: [2.0, 1.0, -3.0],
        velocity: [0.5, 0.25, -0.125],
        accel: [0.0625, 0.03125, -0.5],
        yaw: std::f32::consts::FRAC_PI_2,
        yaw_rate: 0.0,
        type_mask: 0x0800,
        target_system: 1,
        target_component: 1,
        coordinate_frame: 1,
    };
    check(
        "SET_POSITION_TARGET_LOCAL_NED",
        vectors::SET_POSITION_TARGET_LOCAL_NED,
        vectors::SET_POSITION_TARGET_LOCAL_NED_CRC_EXTRA,
        Message::SetPositionTargetLocalNed(sp),
    );
    let at = SetAttitudeTarget {
        time_boot_ms: 3000,
        q: [1.0, 0.0, 0.0, 0.0],
        body_rates: [0.0; 3],
        thrust: 0.5,
        target_system: 1,
        target_component: 1,
        type_mask: 0x07,
        thrust_body: [0.0; 3],
    };
    check("SET_ATTITUDE_TARGET", vectors::SET_ATTITUDE_TARGET, vectors::SET_ATTITUDE_TARGET_CRC_EXTRA, Message::SetAttitudeTarget(at));
    let tb = SetAttitudeTarget { time_boot_ms: 3000, q: [0.70710677, 0.0, 0.0, 0.70710677], thrust_body: [0.125, -0.0625, -0.5], ..at };
    check(
        "SET_ATTITUDE_TARGET_THRUST_BODY",
        vectors::SET_ATTITUDE_TARGET_THRUST_BODY,
        vectors::SET_ATTITUDE_TARGET_THRUST_BODY_CRC_EXTRA,
        Message::SetAttitudeTarget(tb),
    );
}

#[test]
fn commands_and_params() {
    let cmd =
        |command, params| Message::CommandLong(CommandLong { params, command, target_system: 1, target_component: 1, confirmation: 0 });
    check(
        "COMMAND_LONG_ARM",
        vectors::COMMAND_LONG_ARM,
        vectors::COMMAND_LONG_ARM_CRC_EXTRA,
        cmd(400, [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
    );
    check(
        "COMMAND_LONG_SET_MODE",
        vectors::COMMAND_LONG_SET_MODE,
        vectors::COMMAND_LONG_SET_MODE_CRC_EXTRA,
        cmd(176, [1.0, 6.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
    );
    let nan = f32::NAN;
    check(
        "COMMAND_LONG_LAND",
        vectors::COMMAND_LONG_LAND,
        vectors::COMMAND_LONG_LAND_CRC_EXTRA,
        cmd(21, [0.0, 0.0, 0.0, nan, nan, nan, nan]),
    );
    let p = ParamSet::real32(1, 1, "MC_ROLLRATE_K", 1.25);
    check("PARAM_SET", vectors::PARAM_SET, vectors::PARAM_SET_CRC_EXTRA, Message::ParamSet(p));
}

#[test]
fn link_builders_match_pymavlink() {
    // The link's own builders, not hand-made structs, produce the pymavlink bytes.
    use hexa_core::params::fixtures::module;
    use hexa_hal_px4::link::{LinkConfig, setpoints};
    let cfg = LinkConfig::for_module(&module());
    let mut enc = Encoder::new(1, 191).with_seq(12);
    assert_eq!(enc.encode(&setpoints::arm(&cfg, true)), vectors::COMMAND_LONG_ARM);
    assert_eq!(enc.encode(&setpoints::set_mode_offboard(&cfg)), vectors::COMMAND_LONG_SET_MODE);
    assert_eq!(enc.encode(&setpoints::land(&cfg)), vectors::COMMAND_LONG_LAND);
}

#[test]
fn trimmed_payloads_are_zero_extended() {
    // pymavlink trimmed these payloads below their full length.
    assert_eq!(vectors::LOCAL_POSITION_NED[1], 24, "full length 28: vz = 0 trimmed");
    assert_eq!(vectors::COMMAND_LONG_ARM[1], 32, "full length 33: confirmation = 0 trimmed");
    assert_eq!(vectors::BATTERY_STATUS[1], 36, "full length 54: zero extensions trimmed");
    let f = Parser::new().push(vectors::LOCAL_POSITION_NED)[0];
    let Message::LocalPositionNed(p) = f.message else { panic!() };
    assert_eq!(p.velocity, [0.5, 0.75, 0.0]);
}
