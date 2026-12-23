//! A fake PX4 for loopback tests. It is a stand-in written for these tests, not a model of PX4:
//! it follows the documented offboard rules only roughly (*assumed* behaviour):
//! - offboard is accepted only while setpoints arrive (one within the last 0.5 s);
//! - arming is accepted only in offboard;
//! - offboard is left (to land) when setpoints stop for 0.5 s;
//! - NAV_LAND descends at MPC_LAND_SPEED and disarms on the ground.
//!
//! The vehicle follows the position setpoint with a first-order lag.

#![allow(dead_code)]

use hexa_hal::Micros;
use hexa_hal_px4::hal::ByteLink;
use hexa_hal_px4::hal::fakes::MemoryLink;
use hexa_hal_px4::mavlink::consts::*;
use hexa_hal_px4::mavlink::*;
use nalgebra::Vector3;

pub const OFFBOARD_LOSS: Micros = 500_000;

pub struct FakePx4 {
    link: MemoryLink,
    parser: Parser,
    encoder: Encoder,
    pub armed: bool,
    pub offboard: bool,
    pub landing: bool,
    /// Stops all outgoing telemetry when false (cable pulled, PX4 hung).
    pub streaming: bool,
    /// Stops attitude and position only, heartbeats go on (estimator failure).
    pub nav_streaming: bool,
    pub position_ned: Vector3<f64>,
    pub land_speed: f64,
    pub setpoints: Vec<(Micros, SetPositionTargetLocalNed)>,
    pub attitude_targets: Vec<(Micros, SetAttitudeTarget)>,
    pub commands: Vec<(Micros, CommandLong)>,
    pub params: Vec<ParamSet>,
    pub companion_heartbeats: u32,
    last_setpoint: Option<Micros>,
    next_heartbeat: Micros,
    next_stream: Micros,
    last_step: Micros,
}

impl FakePx4 {
    pub fn new(link: MemoryLink) -> Self {
        Self {
            link,
            parser: Parser::new(),
            encoder: Encoder::new(1, MAV_COMP_ID_AUTOPILOT1),
            armed: false,
            offboard: false,
            landing: false,
            streaming: true,
            nav_streaming: true,
            position_ned: Vector3::zeros(),
            land_speed: 0.7,
            setpoints: Vec::new(),
            attitude_targets: Vec::new(),
            commands: Vec::new(),
            params: Vec::new(),
            companion_heartbeats: 0,
            last_setpoint: None,
            next_heartbeat: 0,
            next_stream: 0,
            last_step: 0,
        }
    }

    pub fn step(&mut self, now: Micros) {
        let dt = (now - self.last_step) as f64 * 1e-6;
        self.last_step = now;
        let mut buf = [0u8; 256];
        loop {
            let n = self.link.read(&mut buf);
            if n == 0 {
                break;
            }
            for f in self.parser.push(&buf[..n]) {
                if f.compid == MAV_COMP_ID_ONBOARD_COMPUTER {
                    self.handle(f.message, now);
                }
            }
        }
        if self.offboard && self.last_setpoint.is_none_or(|t| now - t > OFFBOARD_LOSS) {
            self.offboard = false;
            self.landing = self.armed;
        }
        self.fly(dt);
        if self.streaming {
            self.emit(now);
        }
    }

    fn handle(&mut self, m: Message, now: Micros) {
        match m {
            Message::Heartbeat(_) => self.companion_heartbeats += 1,
            Message::SetPositionTargetLocalNed(s) => {
                self.setpoints.push((now, s));
                self.last_setpoint = Some(now);
            }
            Message::SetAttitudeTarget(a) => {
                self.attitude_targets.push((now, a));
                self.last_setpoint = Some(now);
            }
            Message::ParamSet(p) => {
                if p.name() == "MPC_LAND_SPEED" {
                    self.land_speed = f64::from(p.param_value);
                }
                self.params.push(p);
            }
            Message::CommandLong(c) => {
                self.commands.push((now, c));
                match c.command {
                    MAV_CMD_DO_SET_MODE if c.params[1] == 6.0 => {
                        if self.last_setpoint.is_some_and(|t| now - t <= OFFBOARD_LOSS) {
                            self.offboard = true;
                            self.landing = false;
                        }
                    }
                    MAV_CMD_COMPONENT_ARM_DISARM if c.params[0] == 1.0 => self.armed = self.offboard,
                    MAV_CMD_COMPONENT_ARM_DISARM => self.armed = self.armed && self.position_ned.z < -0.05,
                    MAV_CMD_NAV_LAND if self.armed => {
                        self.offboard = false;
                        self.landing = true;
                    }
                    _ => {}
                }
            }
            _ => {}
        }
    }

    fn fly(&mut self, dt: f64) {
        if self.landing {
            self.position_ned.z = (self.position_ned.z + self.land_speed * dt).min(0.0);
            if self.position_ned.z >= 0.0 {
                self.landing = false;
                self.armed = false;
            }
        } else if self.armed
            && self.offboard
            && let Some((_, s)) = self.setpoints.last()
        {
            let target = Vector3::from(s.position.map(f64::from));
            self.position_ned += (target - self.position_ned) * (dt / 0.5).min(1.0);
        }
    }

    fn emit(&mut self, now: Micros) {
        let ms = (now / 1000) as u32;
        let mut out = Vec::new();
        if now >= self.next_heartbeat {
            let mut base_mode = MAV_MODE_FLAG_CUSTOM_MODE_ENABLED;
            if self.armed {
                base_mode |= MAV_MODE_FLAG_SAFETY_ARMED;
            }
            let custom_mode = if self.offboard {
                6 << 16
            } else if self.landing {
                (4 << 16) | (6 << 24)
            } else {
                3 << 16
            };
            out.push(Message::Heartbeat(Heartbeat {
                custom_mode,
                mav_type: MAV_TYPE_HEXAROTOR,
                autopilot: MAV_AUTOPILOT_PX4,
                base_mode,
                system_status: 4,
                mavlink_version: 3,
            }));
            out.push(Message::BatteryStatus(BatteryStatus {
                voltages: [4000, 4000, 4000, 4000, 4000, 4000, u16::MAX, u16::MAX, u16::MAX, u16::MAX],
                battery_remaining: 80,
                ..Default::default()
            }));
            self.next_heartbeat = now + 1_000_000;
        }
        if now >= self.next_stream && self.nav_streaming {
            // Facing east (NED yaw +90°), level.
            let h = std::f32::consts::FRAC_1_SQRT_2;
            out.push(Message::AttitudeQuaternion(AttitudeQuaternion { time_boot_ms: ms, q: [h, 0.0, 0.0, h], rates: [0.0; 3] }));
            let p = self.position_ned.map(|c| c as f32);
            out.push(Message::LocalPositionNed(LocalPositionNed { time_boot_ms: ms, position: [p.x, p.y, p.z], velocity: [0.0; 3] }));
            let rpm = if self.armed { 12_000 } else { 0 };
            out.push(Message::EscStatus(EscStatus { index: 0, rpm: [rpm; 4], ..Default::default() }));
            out.push(Message::EscStatus(EscStatus { index: 4, rpm: [rpm; 4], ..Default::default() }));
            self.next_stream = now + 20_000;
        }
        for m in out {
            let bytes = self.encoder.encode(&m);
            self.link.write(&bytes);
        }
    }

    /// Commands received, in order, by MAV_CMD id.
    pub fn command_ids(&self) -> Vec<u16> {
        self.commands.iter().map(|(_, c)| c.command).collect()
    }
}
