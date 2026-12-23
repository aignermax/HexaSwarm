//! Px4Hal (and the full ModuleSoftware) against the fake PX4 in `fake_px4`, over in-memory pipes.
//! *Simulated* evidence only: the fake is written for these tests, not PX4.

mod fake_px4;

use fake_px4::FakePx4;
use hexa_core::ModuleId;
use hexa_core::params::fixtures::module;
use hexa_hal::{FlightCommand, FlightProfile, Micros, ModuleHal};
use hexa_hal_px4::hal::fakes::{FakeDock, FakeRadio, FakeSensing, ManualClock, MemoryLink};
use hexa_hal_px4::mavlink::consts::*;
use hexa_hal_px4::{LinkConfig, Ports, Px4Hal};
use nalgebra::Vector3;

type Hal = Px4Hal<MemoryLink, FakeDock, FakeRadio, ManualClock, FakeSensing>;

const CYCLE: Micros = 10_000;

fn setup(cfg: LinkConfig) -> (Hal, FakePx4, ManualClock) {
    let (companion, fc) = MemoryLink::pair();
    let clock = ManualClock::default();
    let ports = Ports {
        px4: companion,
        dock: FakeDock::default(),
        radio: FakeRadio::default(),
        clock: clock.clone(),
        sensing: FakeSensing::default(),
    };
    (Px4Hal::new(ModuleId(7), cfg, ports), FakePx4::new(fc), clock)
}

/// One 100 Hz cycle: PX4 runs, the companion services its link, then commands.
fn cycle(hal: &mut Hal, px4: &mut FakePx4, clock: &ManualClock, cmd: FlightCommand) {
    clock.advance(CYCLE);
    px4.step(clock.now());
    hal.service();
    hal.command_flight(cmd);
}

trait Now {
    fn now(&self) -> Micros;
}
impl Now for ManualClock {
    fn now(&self) -> Micros {
        hexa_hal_px4::hal::Clock::now_us(self)
    }
}

fn goto(east: f64, north: f64, up: f64) -> FlightCommand {
    FlightCommand::Position {
        position: Vector3::new(east, north, up),
        velocity: Vector3::zeros(),
        accel: Vector3::zeros(),
        yaw: 0.0,
        thrust_ff: 0.0,
    }
}

#[test]
fn arming_offboard_and_position_setpoints_end_to_end() {
    let (mut hal, mut px4, clock) = setup(LinkConfig::for_module(&module()));
    for _ in 0..100 {
        cycle(&mut hal, &mut px4, &clock, FlightCommand::Disarm);
    }
    assert!(px4.commands.is_empty() && px4.setpoints.is_empty(), "disarmed on the ground: nothing to command");
    assert!(hal.nav().valid, "telemetry flows before arming");

    for _ in 0..500 {
        cycle(&mut hal, &mut px4, &clock, goto(1.0, 2.0, 3.0));
    }
    let ids = px4.command_ids();
    let first_mode = ids.iter().position(|&c| c == MAV_CMD_DO_SET_MODE).expect("offboard requested");
    let first_arm = ids.iter().position(|&c| c == MAV_CMD_COMPONENT_ARM_DISARM).expect("arm requested");
    assert!(first_mode < first_arm, "offboard before arming: {ids:?}");
    let mode_time = px4.commands[first_mode].0;
    assert!(px4.setpoints.iter().filter(|(t, _)| *t <= mode_time).count() >= 10, "setpoints streamed before the switch");
    assert!(px4.armed && px4.offboard);

    let (_, sp) = px4.setpoints.last().unwrap();
    assert_eq!(sp.position, [2.0, 1.0, -3.0], "ENU (1, 2, 3) is NED (2, 1, −3)");
    assert_eq!((sp.target_system, sp.target_component), (1, 1));
    let nav = hal.nav();
    assert!((nav.position - Vector3::new(1.0, 2.0, 3.0)).norm() < 0.05, "fake vehicle flew there: {:?}", nav.position);
    let (roll, pitch, yaw) = nav.attitude.euler_angles();
    assert!(roll.abs() < 1e-6 && pitch.abs() < 1e-6 && yaw.abs() < 1e-6, "NED yaw 90° reads as ENU yaw 0");

    // Keep-alive: every 0.5 s window after the switch carries at least one setpoint (≥ 2 Hz).
    let end = clock.now();
    let mut t = mode_time;
    while t + 500_000 <= end {
        assert!(px4.setpoints.iter().any(|(s, _)| *s >= t && *s < t + 500_000), "gap in the keep-alive at {t}");
        t += 500_000;
    }
    assert!(px4.companion_heartbeats >= 5, "companion heartbeat ~1 Hz over 6 s: {}", px4.companion_heartbeats);
    assert!(hal.motors().thrust.iter().all(|&f| f > 0.0), "ESC telemetry arrives");
    assert!(hal.battery().energy_fraction > 0.0);
    assert_eq!(hal.parser_stats().crc_errors, 0);
}

#[test]
fn land_then_disarm() {
    let (mut hal, mut px4, clock) = setup(LinkConfig::for_module(&module()));
    for _ in 0..400 {
        cycle(&mut hal, &mut px4, &clock, goto(0.0, 0.0, 2.0));
    }
    assert!(px4.armed);
    for _ in 0..600 {
        cycle(&mut hal, &mut px4, &clock, FlightCommand::Land { descent_rate: 0.5 });
    }
    assert!(px4.command_ids().contains(&MAV_CMD_NAV_LAND));
    assert_eq!(px4.land_speed, 0.5, "MPC_LAND_SPEED written from the descent rate");
    assert!(!px4.armed && px4.position_ned.z >= 0.0, "landed and disarmed");
}

#[test]
fn stale_px4_stream_invalidates_nav() {
    let cfg = LinkConfig::for_module(&module());
    let (mut hal, mut px4, clock) = setup(cfg);
    for _ in 0..300 {
        cycle(&mut hal, &mut px4, &clock, goto(0.0, 0.0, 1.0));
    }
    assert!(hal.nav().valid);
    px4.streaming = false;
    let stopped = clock.now();
    let mut invalid_at = None;
    for _ in 0..100 {
        cycle(&mut hal, &mut px4, &clock, goto(0.0, 0.0, 1.0));
        if invalid_at.is_none() && !hal.nav().valid {
            invalid_at = Some(clock.now());
        }
    }
    let lag = invalid_at.expect("nav must go invalid") - stopped;
    assert!(lag > cfg.stream_timeout - 2 * CYCLE && lag <= cfg.stream_timeout + 2 * CYCLE, "failsafe after {lag} µs");
    px4.streaming = true;
    for _ in 0..10 {
        cycle(&mut hal, &mut px4, &clock, goto(0.0, 0.0, 1.0));
    }
    assert!(hal.nav().valid, "recovers when the stream returns");
}

#[test]
fn profile_changes_become_param_sets() {
    let (mut hal, mut px4, clock) = setup(LinkConfig::for_module(&module()));
    hal.set_flight_profile(FlightProfile { inertia_scale: Vector3::new(3.0, 3.0, 2.0), vertical_gain_scale: 2.0, lateral_thrust: true });
    cycle(&mut hal, &mut px4, &clock, FlightCommand::Disarm);
    let names: Vec<(&str, f32)> = px4.params.iter().map(|p| (p.name(), p.param_value)).collect();
    assert_eq!(
        names,
        vec![("MC_ROLLRATE_K", 3.0), ("MC_PITCHRATE_K", 3.0), ("MC_YAWRATE_K", 2.0), ("MPC_Z_P", 2.0), ("MPC_Z_VEL_P_ACC", 8.0)]
    );
}

#[test]
fn lateral_path_sends_attitude_targets_when_enabled() {
    let mut cfg = LinkConfig::for_module(&module());
    cfg.lateral.enabled = true;
    let (mut hal, mut px4, clock) = setup(cfg);
    hal.set_flight_profile(FlightProfile { lateral_thrust: true, ..FlightProfile::FREE });
    for _ in 0..300 {
        cycle(&mut hal, &mut px4, &clock, goto(0.5, 0.0, 0.0));
    }
    assert!(px4.armed && px4.offboard, "the handshake also works on attitude targets");
    let (_, a) = px4.attitude_targets.last().expect("attitude targets sent");
    assert!(a.thrust_body[0] > 0.0 && a.thrust_body[2] < 0.0, "push forward (east) and up: {:?}", a.thrust_body);
}

mod module_software {
    use super::*;
    use hexa_core::formation::{PlannerConfig, Task};
    use hexa_core::hex::Axial;
    use hexa_core::road::{RoadFrame, RoadLayout};
    use hexa_drone::DroneConfig;
    use hexa_node::ModuleSoftware;
    use hexa_swarm::SwarmConfig;

    /// The complete module software flies through Px4Hal: arming, offboard and climbing
    /// setpoints come from `hexa-drone`, not from the test.
    #[test]
    fn join_task_arms_and_climbs_through_px4() {
        let params = module();
        let (mut hal, mut px4, clock) = setup(LinkConfig::for_module(&params));
        let pitch = params.geometry.pitch();
        let frame = RoadFrame { origin: Vector3::new(0.0, 0.0, 3.0), yaw: 0.0, pitch };
        let id = ModuleId(7);
        let cfg = SwarmConfig {
            roster: vec![id],
            layout: RoadLayout::straight(4.0, pitch),
            frame,
            planner: PlannerConfig::default(),
            module: params.clone(),
            vehicle: None,
            heartbeat_period: 200_000,
            member_timeout: 600_000,
            election: Default::default(),
            initial_task: Task::Join { slot: Axial::new(0, 0) },
        };
        let mut sw = ModuleSoftware::new(id, cfg, DroneConfig::with_home(Vector3::zeros(), pitch), 0);
        for _ in 0..800 {
            clock.advance(CYCLE);
            px4.step(clock.now());
            hal.service();
            sw.step(&mut hal, CYCLE as f64 * 1e-6);
        }
        assert!(px4.armed && px4.offboard, "commands: {:?}", px4.command_ids());
        let z: Vec<f32> = px4.setpoints.iter().map(|(_, s)| s.position[2]).collect();
        assert!(z.last().unwrap() < &-0.5, "setpoints climb (NED z negative): last {:?}", z.last());
        assert!(!hal.ports().radio.sent.is_empty(), "swarm heartbeats on the radio");
    }
}

mod nav_loss {
    use super::*;
    use hexa_core::formation::{PlannerConfig, Task};
    use hexa_core::hex::Axial;
    use hexa_core::road::{RoadFrame, RoadLayout};
    use hexa_drone::DroneConfig;
    use hexa_node::ModuleSoftware;
    use hexa_swarm::SwarmConfig;

    /// PX4's attitude and position stop while a free module climbs (heartbeats go on, as with
    /// an estimator failure): the module stops deciding and, after NAV_LOSS_LAND_S, asks PX4 to
    /// land (*simulated*, fake PX4). With the heartbeat gone too, nothing reaches PX4 and its
    /// own offboard-loss failsafe acts instead.
    #[test]
    fn a_free_module_that_loses_its_navigation_lands() {
        let params = module();
        let (mut hal, mut px4, clock) = setup(LinkConfig::for_module(&params));
        let pitch = params.geometry.pitch();
        let frame = RoadFrame { origin: Vector3::new(0.0, 0.0, 3.0), yaw: 0.0, pitch };
        let id = ModuleId(7);
        let cfg = SwarmConfig {
            roster: vec![id],
            layout: RoadLayout::straight(4.0, pitch),
            frame,
            planner: PlannerConfig::default(),
            module: params.clone(),
            vehicle: None,
            heartbeat_period: 200_000,
            member_timeout: 600_000,
            election: Default::default(),
            initial_task: Task::Join { slot: Axial::new(0, 0) },
        };
        let mut sw = ModuleSoftware::new(id, cfg, DroneConfig::with_home(Vector3::zeros(), pitch), 0);
        let run = |n: usize, hal: &mut Hal, px4: &mut FakePx4, sw: &mut ModuleSoftware| {
            for _ in 0..n {
                clock.advance(CYCLE);
                px4.step(clock.now());
                hal.service();
                sw.step(hal, CYCLE as f64 * 1e-6);
            }
        };
        run(600, &mut hal, &mut px4, &mut sw);
        assert!(px4.armed && px4.offboard, "airborne first: {:?}", px4.command_ids());
        let lands_before = px4.command_ids().iter().filter(|c| **c == MAV_CMD_NAV_LAND).count();
        px4.nav_streaming = false;
        // 1 s without navigation: holding, no landing yet.
        run(100, &mut hal, &mut px4, &mut sw);
        assert!(!hal.nav().valid);
        assert_eq!(px4.command_ids().iter().filter(|c| **c == MAV_CMD_NAV_LAND).count(), lands_before, "no landing within 1 s");
        // Past NAV_LOSS_LAND_S: the module asks PX4 to land.
        run(200, &mut hal, &mut px4, &mut sw);
        assert!(px4.command_ids().iter().filter(|c| **c == MAV_CMD_NAV_LAND).count() > lands_before, "lands after losing navigation");
        assert_eq!(sw.telemetry().phase, hexa_core::formation::Phase::Failed, "committed to the landing");
        // Navigation returns: the module keeps landing, and nothing asks PX4 to take off again.
        let commands_before = px4.commands.len();
        px4.nav_streaming = true;
        run(400, &mut hal, &mut px4, &mut sw);
        let relaunch = px4.commands[commands_before..]
            .iter()
            .filter(|(_, c)| c.command == MAV_CMD_DO_SET_MODE || (c.command == MAV_CMD_COMPONENT_ARM_DISARM && c.params[0] == 1.0))
            .count();
        assert_eq!(relaunch, 0, "no offboard or arm request after a nav-loss landing: {:?}", px4.command_ids());
        assert!(!px4.offboard, "PX4 stays out of offboard");
    }
}
