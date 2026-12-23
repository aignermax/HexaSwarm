//! `ModuleHal` for simulation. The world fills a [`SimHal`] with one module's sensor readings
//! and received frames, hands it to that module's software, and afterwards collects the
//! commands and sent frames from it. The software never sees the world itself.

use std::collections::VecDeque;

use hexa_core::docking::LatchCommand;
use hexa_core::{Face, ModuleId};
use hexa_hal::{
    BatteryTelemetry, DockFaceRaw, FlightCommand, FlightProfile, ImuSample, Micros, ModuleHal, MotorTelemetry, NavState, PowerMode,
    RelativeObservation,
};

#[derive(Clone, Debug)]
pub struct SimHal {
    pub id: ModuleId,
    pub now_us: Micros,
    pub nav: NavState,
    pub imu: ImuSample,
    pub relative: Vec<RelativeObservation>,
    pub dock: [DockFaceRaw; 6],
    pub battery: BatteryTelemetry,
    pub motors: MotorTelemetry,
    pub inbox: VecDeque<Vec<u8>>,
    // outputs
    pub flight: Option<FlightCommand>,
    pub latches: [Option<LatchCommand>; 6],
    pub power: Option<PowerMode>,
    pub profile: Option<FlightProfile>,
    pub outbox: Vec<Vec<u8>>,
}

impl ModuleHal for SimHal {
    fn id(&self) -> ModuleId {
        self.id
    }
    fn now_us(&self) -> Micros {
        self.now_us
    }
    fn nav(&self) -> NavState {
        self.nav
    }
    fn imu(&self) -> ImuSample {
        self.imu
    }
    fn relative(&self) -> Vec<RelativeObservation> {
        self.relative.clone()
    }
    fn dock(&self, face: Face) -> DockFaceRaw {
        self.dock[face.index() as usize]
    }
    fn battery(&self) -> BatteryTelemetry {
        self.battery
    }
    fn motors(&self) -> MotorTelemetry {
        self.motors
    }
    fn command_flight(&mut self, cmd: FlightCommand) {
        self.flight = Some(cmd);
    }
    fn command_latch(&mut self, face: Face, cmd: LatchCommand) {
        self.latches[face.index() as usize] = Some(cmd);
    }
    fn set_power_mode(&mut self, mode: PowerMode) {
        self.power = Some(mode);
    }
    fn set_flight_profile(&mut self, profile: FlightProfile) {
        self.profile = Some(profile);
    }
    fn send(&mut self, frame: &[u8]) {
        self.outbox.push(frame.to_vec());
    }
    fn recv(&mut self) -> Option<Vec<u8>> {
        self.inbox.pop_front()
    }
}
