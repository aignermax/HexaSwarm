//! [`Px4Link`]: the pure state machine between the HAL and PX4.
//!
//! It consumes decoded MAVLink messages, keeps the latest telemetry in HAL types, and turns
//! `FlightCommand`s and `FlightProfile`s into outgoing messages. It does no I/O and reads no
//! clock: every call takes the companion time.
//!
//! Offboard handshake for `FlightCommand::Position`:
//! 1. stream setpoints at `setpoint_period` (they are also the offboard keep-alive);
//! 2. after `prestream_setpoints` of them, request offboard (MAV_CMD_DO_SET_MODE) until the
//!    PX4 heartbeat reports offboard;
//! 3. then request arming until the heartbeat reports armed.
//!
//! Once the link has had the vehicle armed in offboard, any exit that it did not ask for (RC
//! mode switch, pilot disarm, PX4 failsafe) latches `offboard_lost`. The link then sends no
//! mode or arm request until the HAL starts a new command phase (Land or Disarm, then a new
//! Position) or the operator calls [`Px4Link::reengage`]. A pilot's disarm is never undone.

pub mod config;
pub mod params;
pub mod setpoints;
pub mod telemetry;

#[cfg(test)]
mod tests;

use hexa_hal::{BatteryTelemetry, FlightCommand, FlightProfile, ImuSample, Micros, MotorTelemetry, NavState};

pub use config::{BaseGains, LateralConfig, LinkConfig};
pub use setpoints::PositionTarget;
pub use telemetry::Px4Status;

use crate::mavlink::{Frame, Message};
use telemetry::TelemetryStore;

/// A request that is repeated until PX4's heartbeat confirms it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Request {
    Offboard,
    Arm,
    Land,
    Disarm,
}

/// What the link knows about PX4 and the handshake.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct LinkStatus {
    /// A PX4 heartbeat arrived within `heartbeat_timeout`.
    pub px4_alive: bool,
    pub px4: Px4Status,
    pub setpoints_sent: u64,
    /// PX4 left offboard or disarmed without the link asking; no mode or arm request is sent
    /// until a new command phase or [`Px4Link::reengage`].
    pub offboard_lost: bool,
}

pub struct Px4Link {
    cfg: LinkConfig,
    telemetry: TelemetryStore,
    px4: Px4Status,
    last_heartbeat: Option<Micros>,
    command: Option<FlightCommand>,
    profile: FlightProfile,
    land_speed: Option<f64>,
    next_heartbeat: Micros,
    next_setpoint: Micros,
    setpoints_sent: u64,
    pending: Option<(Request, Micros)>,
    offboard_seen: bool,
    offboard_lost: bool,
}

impl Px4Link {
    pub fn new(cfg: LinkConfig) -> Self {
        Self {
            cfg,
            telemetry: TelemetryStore::default(),
            px4: Px4Status::default(),
            last_heartbeat: None,
            command: None,
            profile: FlightProfile::FREE,
            land_speed: None,
            next_heartbeat: 0,
            next_setpoint: 0,
            setpoints_sent: 0,
            pending: None,
            offboard_seen: false,
            offboard_lost: false,
        }
    }

    pub fn config(&self) -> &LinkConfig {
        &self.cfg
    }

    fn px4_alive(&self, now: Micros) -> bool {
        self.last_heartbeat.is_some_and(|t| now.saturating_sub(t) <= self.cfg.heartbeat_timeout)
    }

    pub fn status(&self, now: Micros) -> LinkStatus {
        LinkStatus { px4_alive: self.px4_alive(now), px4: self.px4, setpoints_sent: self.setpoints_sent, offboard_lost: self.offboard_lost }
    }

    /// Feed one received frame. Frames from other systems or components are ignored.
    pub fn on_frame(&mut self, f: &Frame, now: Micros) {
        if f.sysid != self.cfg.target_system || f.compid != self.cfg.target_component {
            return;
        }
        match &f.message {
            Message::Heartbeat(h) => self.on_heartbeat(Px4Status::from_heartbeat(h), now),
            Message::AttitudeQuaternion(m) => self.telemetry.on_attitude(m, now),
            Message::LocalPositionNed(m) => self.telemetry.on_position(m, now),
            Message::HighresImu(m) => self.telemetry.on_imu(m, now),
            Message::BatteryStatus(m) => self.telemetry.on_battery(m, &self.cfg),
            Message::EscStatus(m) => self.telemetry.on_esc(m),
            _ => {}
        }
    }

    fn on_heartbeat(&mut self, s: Px4Status, now: Micros) {
        self.last_heartbeat = Some(now);
        if s.offboard && s.armed {
            self.offboard_seen = true;
        }
        if self.offboard_seen && (!s.armed || !s.offboard) && matches!(self.command, Some(FlightCommand::Position { .. })) {
            // Taken away from us: by the pilot, by RC or by a PX4 failsafe.
            self.offboard_lost = true;
            self.offboard_seen = false;
        }
        self.px4 = s;
    }

    /// Latest flight command. Takes effect at the next [`Px4Link::poll`].
    pub fn command(&mut self, cmd: FlightCommand) {
        if !matches!(cmd, FlightCommand::Position { .. }) {
            self.setpoints_sent = 0;
            self.offboard_seen = false;
            // A new command phase: the software has acknowledged the hand-over.
            self.offboard_lost = false;
        }
        if matches!(cmd, FlightCommand::Position { .. }) && !matches!(self.command, Some(FlightCommand::Position { .. })) {
            // A new position phase sends its first setpoint at once.
            self.next_setpoint = 0;
        }
        self.command = Some(cmd);
    }

    /// Operator action: allow the link to request offboard and arming again after PX4 or the
    /// pilot took the vehicle away from it.
    pub fn reengage(&mut self) {
        self.offboard_lost = false;
        self.setpoints_sent = 0;
    }

    /// PARAM_SET messages for a new profile; nothing when it is unchanged.
    pub fn set_profile(&mut self, p: FlightProfile) -> Vec<Message> {
        if p == self.profile {
            return Vec::new();
        }
        self.profile = p;
        params::profile_messages(&p, &self.cfg)
    }

    /// The setpoint type the current profile and configuration select.
    pub fn uses_lateral_path(&self) -> bool {
        self.cfg.lateral.enabled && self.profile.lateral_thrust
    }

    fn request_due(&self, r: Request, now: Micros) -> bool {
        match self.pending {
            Some((p, t)) if p == r => now.saturating_sub(t) >= self.cfg.command_retry,
            _ => true,
        }
    }

    fn request(&mut self, r: Request, now: Micros, out: &mut Vec<Message>) {
        if !self.request_due(r, now) {
            return;
        }
        self.pending = Some((r, now));
        out.push(match r {
            Request::Offboard => setpoints::set_mode_offboard(&self.cfg),
            Request::Arm => setpoints::arm(&self.cfg, true),
            Request::Land => setpoints::land(&self.cfg),
            Request::Disarm => setpoints::arm(&self.cfg, false),
        });
    }

    /// Everything due at `now`: heartbeat, setpoint keep-alive, handshake requests.
    pub fn poll(&mut self, now: Micros) -> Vec<Message> {
        let mut out = Vec::new();
        if now >= self.next_heartbeat {
            out.push(setpoints::companion_heartbeat());
            self.next_heartbeat = now + self.cfg.heartbeat_period;
        }
        let alive = self.px4_alive(now);
        match self.command {
            None => {}
            Some(FlightCommand::Position { position, velocity, accel, yaw, thrust_ff }) => {
                if now >= self.next_setpoint {
                    let t = PositionTarget { position, velocity, accel, yaw, thrust_ff };
                    out.push(self.setpoint(&t, now));
                    self.setpoints_sent += 1;
                    self.next_setpoint = now + self.cfg.setpoint_period;
                }
                if alive && !self.offboard_lost {
                    if !self.px4.offboard {
                        if self.setpoints_sent >= u64::from(self.cfg.prestream_setpoints) {
                            self.request(Request::Offboard, now, &mut out);
                        }
                    } else if !self.px4.armed {
                        self.request(Request::Arm, now, &mut out);
                    }
                }
            }
            Some(FlightCommand::Land { descent_rate }) => {
                if self.land_speed != Some(descent_rate) {
                    self.land_speed = Some(descent_rate);
                    out.push(params::param_set(&self.cfg, BaseGains::LAND_SPEED, descent_rate));
                }
                if alive && self.px4.armed && !self.px4.landing {
                    self.request(Request::Land, now, &mut out);
                }
            }
            Some(FlightCommand::Disarm) if alive && self.px4.armed => self.request(Request::Disarm, now, &mut out),
            Some(FlightCommand::Disarm) => {}
        }
        out
    }

    fn setpoint(&self, t: &PositionTarget, now: Micros) -> Message {
        let nav = self.nav(now);
        if self.uses_lateral_path() && nav.valid {
            setpoints::lateral_attitude_target(t, &nav, now, &self.cfg)
        } else {
            setpoints::position_target(t, now, &self.cfg)
        }
    }

    pub fn nav(&self, now: Micros) -> NavState {
        self.telemetry.nav(now, &self.cfg, self.px4_alive(now))
    }

    pub fn imu(&self) -> ImuSample {
        self.telemetry.imu()
    }

    pub fn battery(&self) -> BatteryTelemetry {
        self.telemetry.battery()
    }

    pub fn motors(&self) -> MotorTelemetry {
        telemetry::motors(self.telemetry.rpm(), self.px4.armed, &self.cfg)
    }
}
