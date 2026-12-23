//! [`Px4Hal`]: `ModuleHal` over PX4. It only moves bytes between the ports, the codec and
//! [`Px4Link`]; every decision is in the link.
//!
//! The main loop must call [`Px4Hal::service`] every cycle, before `ModuleSoftware::step`, and at
//! least at the setpoint rate: it reads PX4's bytes and sends the heartbeat, the offboard
//! keep-alive and pending handshake requests. `ModuleHal`'s getters take `&self` and so cannot
//! read the link themselves.

pub mod fakes;
pub mod ports;

use hexa_core::docking::LatchCommand;
use hexa_core::{Face, ModuleId};
use hexa_hal::{
    BatteryTelemetry, DockFaceRaw, FlightCommand, FlightProfile, ImuSample, Micros, ModuleHal, MotorTelemetry, NavState, PowerMode,
    RelativeObservation,
};

pub use ports::{ByteLink, Clock, DockSensors, RelativeSensing, SwarmRadio};

use crate::link::{LinkConfig, LinkStatus, Px4Link};
use crate::mavlink::consts::MAV_COMP_ID_ONBOARD_COMPUTER;
use crate::mavlink::{Encoder, Message, Parser, ParserStats};

/// The ports of one module.
pub struct Ports<T, D, R, C, S> {
    pub px4: T,
    pub dock: D,
    pub radio: R,
    pub clock: C,
    pub sensing: S,
}

pub struct Px4Hal<T: ByteLink, D: DockSensors, R: SwarmRadio, C: Clock, S: RelativeSensing> {
    id: ModuleId,
    ports: Ports<T, D, R, C, S>,
    link: Px4Link,
    parser: Parser,
    encoder: Encoder,
}

impl<T: ByteLink, D: DockSensors, R: SwarmRadio, C: Clock, S: RelativeSensing> Px4Hal<T, D, R, C, S> {
    /// The companion speaks as PX4's system id with the onboard-computer component id.
    pub fn new(id: ModuleId, cfg: LinkConfig, ports: Ports<T, D, R, C, S>) -> Self {
        let encoder = Encoder::new(cfg.target_system, MAV_COMP_ID_ONBOARD_COMPUTER);
        Self { id, ports, link: Px4Link::new(cfg), parser: Parser::new(), encoder }
    }

    /// Read everything PX4 sent, then send whatever the link has due.
    pub fn service(&mut self) {
        let now = self.ports.clock.now_us();
        let mut buf = [0u8; 512];
        loop {
            let n = self.ports.px4.read(&mut buf);
            if n == 0 {
                break;
            }
            for f in self.parser.push(&buf[..n]) {
                self.link.on_frame(&f, now);
            }
        }
        let out = self.link.poll(now);
        self.write(&out);
    }

    fn write(&mut self, msgs: &[Message]) {
        for m in msgs {
            let bytes = self.encoder.encode(m);
            self.ports.px4.write(&bytes);
        }
    }

    pub fn link_status(&self) -> LinkStatus {
        self.link.status(self.ports.clock.now_us())
    }

    pub fn parser_stats(&self) -> ParserStats {
        self.parser.stats()
    }

    pub fn ports(&self) -> &Ports<T, D, R, C, S> {
        &self.ports
    }

    pub fn ports_mut(&mut self) -> &mut Ports<T, D, R, C, S> {
        &mut self.ports
    }
}

impl<T: ByteLink, D: DockSensors, R: SwarmRadio, C: Clock, S: RelativeSensing> ModuleHal for Px4Hal<T, D, R, C, S> {
    fn id(&self) -> ModuleId {
        self.id
    }
    fn now_us(&self) -> Micros {
        self.ports.clock.now_us()
    }
    fn nav(&self) -> NavState {
        self.link.nav(self.ports.clock.now_us())
    }
    fn imu(&self) -> ImuSample {
        self.link.imu()
    }
    fn relative(&self) -> Vec<RelativeObservation> {
        self.ports.sensing.observations()
    }
    fn dock(&self, face: Face) -> DockFaceRaw {
        self.ports.dock.dock(face)
    }
    fn battery(&self) -> BatteryTelemetry {
        self.link.battery()
    }
    fn motors(&self) -> MotorTelemetry {
        self.link.motors()
    }

    /// Stores the command and sends what is due at once (a new position phase sends its first
    /// setpoint immediately).
    fn command_flight(&mut self, cmd: FlightCommand) {
        self.link.command(cmd);
        let out = self.link.poll(self.ports.clock.now_us());
        self.write(&out);
    }
    fn command_latch(&mut self, face: Face, cmd: LatchCommand) {
        self.ports.dock.command_latch(face, cmd);
    }
    fn set_power_mode(&mut self, mode: PowerMode) {
        self.ports.sensing.set_power_mode(mode);
    }
    fn set_flight_profile(&mut self, profile: FlightProfile) {
        let out = self.link.set_profile(profile);
        self.write(&out);
    }
    fn send(&mut self, frame: &[u8]) {
        self.ports.radio.send(frame);
    }
    fn recv(&mut self) -> Option<Vec<u8>> {
        self.ports.radio.recv()
    }
}
