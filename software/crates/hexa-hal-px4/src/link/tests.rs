use std::f64::consts::FRAC_PI_2;

use hexa_core::params::fixtures::module;
use hexa_hal::{FlightCommand, FlightProfile};
use nalgebra::Vector3;

use super::*;
use crate::mavlink::consts::*;
use crate::mavlink::{AttitudeQuaternion, BatteryStatus, CommandLong, EscStatus, Heartbeat, LocalPositionNed};

fn link() -> Px4Link {
    Px4Link::new(LinkConfig::for_module(&module()))
}

fn from_px4(message: Message) -> Frame {
    Frame { seq: 0, sysid: 1, compid: 1, message }
}

fn heartbeat(armed: bool, main_mode: u8, sub_mode: u8) -> Frame {
    let base_mode = MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | if armed { MAV_MODE_FLAG_SAFETY_ARMED } else { 0 };
    let custom_mode = (u32::from(main_mode) << 16) | (u32::from(sub_mode) << 24);
    from_px4(Message::Heartbeat(Heartbeat {
        custom_mode,
        mav_type: MAV_TYPE_HEXAROTOR,
        autopilot: MAV_AUTOPILOT_PX4,
        base_mode,
        system_status: 4,
        mavlink_version: 3,
    }))
}

fn stream(l: &mut Px4Link, now: Micros) {
    l.on_frame(
        &from_px4(Message::AttitudeQuaternion(AttitudeQuaternion { time_boot_ms: 0, q: [1.0, 0.0, 0.0, 0.0], rates: [0.0; 3] })),
        now,
    );
    l.on_frame(
        &from_px4(Message::LocalPositionNed(LocalPositionNed { time_boot_ms: 0, position: [1.0, 2.0, -3.0], velocity: [0.0; 3] })),
        now,
    );
}

fn hover(z: f64) -> FlightCommand {
    FlightCommand::Position {
        position: Vector3::new(0.0, 0.0, z),
        velocity: Vector3::zeros(),
        accel: Vector3::zeros(),
        yaw: 0.0,
        thrust_ff: 0.0,
    }
}

fn commands(out: &[Message]) -> Vec<CommandLong> {
    out.iter().filter_map(|m| if let Message::CommandLong(c) = m { Some(*c) } else { None }).collect()
}

#[test]
fn position_setpoint_is_ned_with_yaw_and_load_feed_forward() {
    let cfg = LinkConfig::for_module(&module());
    let t = PositionTarget {
        position: Vector3::new(1.0, 2.0, 3.0),
        velocity: Vector3::new(0.5, 0.0, 0.25),
        accel: Vector3::zeros(),
        yaw: 0.0,
        thrust_ff: cfg.mass * 0.5,
    };
    let Message::SetPositionTargetLocalNed(m) = setpoints::position_target(&t, 2_500_000, &cfg) else { panic!() };
    assert_eq!(m.position, [2.0, 1.0, -3.0]);
    assert_eq!(m.velocity, [0.0, 0.5, -0.25]);
    assert!((m.accel[2] + 0.5).abs() < 1e-6, "0.5 m/s² up from thrust_ff is −0.5 in NED: {:?}", m.accel);
    assert!((f64::from(m.yaw) - FRAC_PI_2).abs() < 1e-6, "ENU yaw 0 is NED +90°");
    assert_eq!(m.type_mask, setpoints::POSITION_TYPE_MASK);
    assert_eq!((m.coordinate_frame, m.time_boot_ms), (MAV_FRAME_LOCAL_NED, 2500));
}

#[test]
fn handshake_streams_then_offboard_then_arm() {
    let mut l = link();
    let cfg = *l.config();
    let mut now = 0;
    l.on_frame(&heartbeat(false, 0, 0), now);
    l.command(hover(2.0));
    let mut sent = Vec::new();
    for _ in 1..cfg.prestream_setpoints {
        sent.extend(l.poll(now));
        now += cfg.setpoint_period;
        l.on_frame(&heartbeat(false, 0, 0), now);
    }
    assert!(commands(&sent).is_empty(), "no mode request before the setpoint stream is up");
    // The setpoint that completes the pre-stream goes out with the mode request.
    let c = commands(&l.poll(now));
    assert_eq!(c.len(), 1);
    assert_eq!((c[0].command, c[0].params[0], c[0].params[1]), (MAV_CMD_DO_SET_MODE, 1.0, 6.0));
    assert!(commands(&l.poll(now + 1)).is_empty(), "no retry before command_retry");
    l.on_frame(&heartbeat(false, telemetry::PX4_MAIN_MODE_OFFBOARD, 0), now + 2);
    let c = commands(&l.poll(now + 3));
    assert_eq!((c[0].command, c[0].params[0]), (MAV_CMD_COMPONENT_ARM_DISARM, 1.0));
    l.on_frame(&heartbeat(true, telemetry::PX4_MAIN_MODE_OFFBOARD, 0), now + 4);
    assert!(commands(&l.poll(now + 5 + cfg.command_retry)).is_empty(), "armed in offboard: nothing left to request");
}

#[test]
fn requests_are_retried_until_confirmed() {
    let mut l = link();
    let cfg = *l.config();
    l.on_frame(&heartbeat(true, 0, 0), 0);
    l.command(FlightCommand::Disarm);
    assert_eq!(commands(&l.poll(0)).len(), 1);
    assert!(commands(&l.poll(cfg.command_retry - 1)).is_empty());
    l.on_frame(&heartbeat(true, 0, 0), cfg.command_retry);
    let c = commands(&l.poll(cfg.command_retry));
    assert_eq!((c[0].command, c[0].params[0], c[0].params[1]), (MAV_CMD_COMPONENT_ARM_DISARM, 0.0, 0.0), "never a forced disarm");
}

#[test]
fn keep_alive_runs_at_the_setpoint_rate_and_heartbeat_at_one_hertz() {
    let mut l = link();
    l.command(hover(1.0));
    let (mut setpoints, mut beats) = (0, 0);
    for t in (0..2_000_000).step_by(10_000) {
        for m in l.poll(t) {
            match m {
                Message::SetPositionTargetLocalNed(_) => setpoints += 1,
                Message::Heartbeat(h) => {
                    assert_eq!(h.mav_type, MAV_TYPE_ONBOARD_CONTROLLER);
                    beats += 1
                }
                _ => {}
            }
        }
    }
    assert_eq!(setpoints, 40, "20 Hz for 2 s (PX4 needs ≥ 2 Hz)");
    assert_eq!(beats, 2);
}

#[test]
fn nav_goes_invalid_when_the_stream_stops() {
    let mut l = link();
    let cfg = *l.config();
    assert!(!l.nav(0).valid, "nothing received yet");
    l.on_frame(&heartbeat(false, 0, 0), 0);
    stream(&mut l, 0);
    let nav = l.nav(1000);
    assert!(nav.valid);
    assert_eq!(nav.position, Vector3::new(2.0, 1.0, 3.0));
    assert!(l.nav(cfg.stream_timeout).valid);
    assert!(!l.nav(cfg.stream_timeout + 1).valid, "stale stream must fail safe");
    stream(&mut l, cfg.heartbeat_timeout + 10);
    assert!(!l.nav(cfg.heartbeat_timeout + 10).valid, "fresh data but PX4 heartbeat gone");
}

#[test]
fn leaving_offboard_in_flight_is_not_overridden() {
    let mut l = link();
    let cfg = *l.config();
    l.command(hover(2.0));
    l.on_frame(&heartbeat(true, telemetry::PX4_MAIN_MODE_OFFBOARD, 0), 0);
    l.poll(0);
    // The pilot switches to position mode (main mode 3) with the RC.
    l.on_frame(&heartbeat(true, 3, 0), 10);
    assert!(l.status(10).offboard_lost);
    for t in 1..4 {
        l.on_frame(&heartbeat(true, 3, 0), t * cfg.command_retry);
        assert!(commands(&l.poll(t * cfg.command_retry)).is_empty());
    }
    // The pilot disarms: still latched, nothing re-arms the vehicle behind the pilot's back.
    l.on_frame(&heartbeat(false, 3, 0), 5 * cfg.command_retry);
    assert!(l.status(5 * cfg.command_retry).offboard_lost, "a disarm does not clear the hand-over");
    for t in 6..10 {
        l.on_frame(&heartbeat(false, 3, 0), t * cfg.command_retry);
        assert!(commands(&l.poll(t * cfg.command_retry)).is_empty(), "no ARM or DO_SET_MODE after a pilot takeover");
    }
    // Only a new command phase (or the operator) hands control back.
    l.command(FlightCommand::Disarm);
    assert!(!l.status(10 * cfg.command_retry).offboard_lost);
}

#[test]
fn a_pilot_disarm_in_offboard_is_never_undone() {
    // Review finding: the link used to send ARM in the same poll after an RC disarm.
    let mut l = link();
    let cfg = *l.config();
    l.command(hover(2.0));
    l.on_frame(&heartbeat(true, telemetry::PX4_MAIN_MODE_OFFBOARD, 0), 0);
    l.poll(0);
    l.on_frame(&heartbeat(false, telemetry::PX4_MAIN_MODE_OFFBOARD, 0), 100);
    for t in 0..10 {
        let now = 100 + t * cfg.command_retry;
        l.on_frame(&heartbeat(false, telemetry::PX4_MAIN_MODE_OFFBOARD, 0), now);
        l.command(hover(2.0));
        assert!(commands(&l.poll(now)).is_empty(), "re-armed after a pilot disarm at t={now}");
    }
    l.reengage();
    let now = 100 + 11 * cfg.command_retry;
    l.on_frame(&heartbeat(false, telemetry::PX4_MAIN_MODE_OFFBOARD, 0), now);
    assert!(!commands(&l.poll(now)).is_empty(), "the operator can hand control back");
}

#[test]
fn land_sends_land_speed_once_and_nav_land() {
    let mut l = link();
    l.on_frame(&heartbeat(true, telemetry::PX4_MAIN_MODE_OFFBOARD, 0), 0);
    l.command(FlightCommand::Land { descent_rate: 0.4 });
    let out = l.poll(0);
    let p: Vec<_> = out.iter().filter_map(|m| if let Message::ParamSet(p) = m { Some(*p) } else { None }).collect();
    assert_eq!((p[0].name(), p[0].param_value), (BaseGains::LAND_SPEED, 0.4));
    assert_eq!(commands(&out)[0].command, MAV_CMD_NAV_LAND);
    l.on_frame(&heartbeat(true, telemetry::PX4_MAIN_MODE_AUTO, telemetry::PX4_AUTO_SUB_MODE_LAND), 1);
    let out = l.poll(1_000_000);
    assert!(commands(&out).is_empty() && !out.iter().any(|m| matches!(m, Message::ParamSet(_))));
}

#[test]
fn profile_scales_rate_and_height_gains() {
    let mut l = link();
    let p = FlightProfile { inertia_scale: Vector3::new(4.0, 2.0, 3.0), vertical_gain_scale: 1.5, lateral_thrust: false };
    let got: Vec<(String, f32)> = l
        .set_profile(p)
        .iter()
        .map(|m| if let Message::ParamSet(s) = m { (s.name().to_string(), s.param_value) } else { panic!() })
        .collect();
    let want = [("MC_ROLLRATE_K", 4.0), ("MC_PITCHRATE_K", 2.0), ("MC_YAWRATE_K", 3.0), ("MPC_Z_P", 1.5), ("MPC_Z_VEL_P_ACC", 6.0)];
    assert_eq!(got, want.map(|(n, v)| (n.to_string(), v)).to_vec());
    assert!(l.set_profile(p).is_empty(), "an unchanged profile writes nothing");
}

#[test]
fn lateral_profile_needs_the_config_flag() {
    let mut l = link();
    l.on_frame(&heartbeat(true, telemetry::PX4_MAIN_MODE_OFFBOARD, 0), 0);
    stream(&mut l, 0);
    l.set_profile(FlightProfile { lateral_thrust: true, ..FlightProfile::FREE });
    l.command(hover(3.0));
    assert!(l.poll(0).iter().any(|m| matches!(m, Message::SetPositionTargetLocalNed(_))), "flag off: position setpoints");

    let mut cfg = LinkConfig::for_module(&module());
    cfg.lateral.enabled = true;
    let mut l = Px4Link::new(cfg);
    l.on_frame(&heartbeat(true, telemetry::PX4_MAIN_MODE_OFFBOARD, 0), 0);
    stream(&mut l, 0);
    l.set_profile(FlightProfile { lateral_thrust: true, ..FlightProfile::FREE });
    // Nav is at ENU (2, 1, 3); ask for 1 m further east at the same height.
    let target = Vector3::new(3.0, 1.0, 3.0);
    l.command(FlightCommand::Position { position: target, velocity: Vector3::zeros(), accel: Vector3::zeros(), yaw: 0.0, thrust_ff: 0.0 });
    let out = l.poll(0);
    let Some(Message::SetAttitudeTarget(a)) = out.iter().find(|m| matches!(m, Message::SetAttitudeTarget(_))) else { panic!("{out:?}") };
    let q = nalgebra::UnitQuaternion::from_quaternion(nalgebra::Quaternion::new(a.q[0], a.q[1], a.q[2], a.q[3]).cast::<f64>());
    let (roll, pitch, yaw) = q.euler_angles();
    assert!(roll.abs() < 1e-6 && pitch.abs() < 1e-6 && (yaw - FRAC_PI_2).abs() < 1e-6, "level, facing east");
    let forward = f64::from(a.thrust_body[0]) * cfg.thrust_max_total;
    assert!((forward - cfg.lateral.authority).abs() < 1e-4, "push east capped at the authority: {forward} N");
    let up = -f64::from(a.thrust_body[2]) * cfg.thrust_max_total;
    assert!((up - cfg.mass * cfg.gravity).abs() < 1e-3, "body thrust holds the weight: {up} N");
}

#[test]
fn battery_and_motor_conversion() {
    let cfg = LinkConfig::for_module(&module());
    let mut v = [u16::MAX; 10];
    v[..6].copy_from_slice(&[4000; 6]);
    let b = BatteryStatus {
        current_consumed: 100,
        energy_consumed: -1,
        temperature: 3150,
        voltages: v,
        current_battery: 1234,
        battery_remaining: 60,
        ..Default::default()
    };
    let t = telemetry::battery(&b, &cfg);
    assert!((t.voltage - 24.0).abs() < 1e-9 && (t.current - 12.34).abs() < 1e-9 && (t.temperature - 31.5).abs() < 1e-9);
    let r = cfg.reserve_fraction;
    assert!((t.energy_fraction - (0.6 - r) / (1.0 - r)).abs() < 1e-9);
    assert!((t.energy_remaining - 0.6 * cfg.pack_energy).abs() < 1e-6);
    let unknown = telemetry::battery(&BatteryStatus { battery_remaining: -1, current_battery: -1, temperature: i16::MAX, ..b }, &cfg);
    assert!(unknown.energy_fraction.is_nan() && unknown.current.is_nan() && unknown.temperature.is_nan());

    let mut l = link();
    l.on_frame(&from_px4(Message::EscStatus(EscStatus { index: 0, rpm: [24_000, -12_000, 0, 24_000], ..Default::default() })), 0);
    l.on_frame(&from_px4(Message::EscStatus(EscStatus { index: 4, rpm: [24_000, 24_000, 0, 0], ..Default::default() })), 0);
    let m = l.motors();
    assert!((m.thrust[0] - cfg.rotor_thrust_max).abs() < 1e-9 && (m.thrust[1] - cfg.rotor_thrust_max / 4.0).abs() < 1e-9);
    assert!(!m.failed.iter().any(|&f| f), "disarmed: a stopped rotor is not a failure");
    l.on_frame(&heartbeat(true, 0, 0), 1);
    assert_eq!(l.motors().failed, [false, false, true, false, false, false]);
}

#[test]
fn frames_from_other_components_are_ignored() {
    let mut l = link();
    let mut f = heartbeat(true, 0, 0);
    f.compid = MAV_COMP_ID_ONBOARD_COMPUTER;
    l.on_frame(&f, 0);
    assert!(!l.status(0).px4_alive);
}
