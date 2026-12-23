//! In-memory implementations of the ports, for tests and loopback runs. No OS calls.

use std::cell::{Cell, RefCell};
use std::collections::VecDeque;
use std::rc::Rc;

use hexa_core::Face;
use hexa_core::docking::LatchCommand;
use hexa_hal::{DockFaceRaw, Micros, PowerMode, RelativeObservation};

use super::ports::{ByteLink, Clock, DockSensors, RelativeSensing, SwarmRadio};

type Pipe = Rc<RefCell<VecDeque<u8>>>;

/// One end of an in-memory byte pipe pair. Writes on one end are read on the other.
#[derive(Clone, Debug, Default)]
pub struct MemoryLink {
    rx: Pipe,
    tx: Pipe,
}

impl MemoryLink {
    /// Two connected ends: (companion side, flight-controller side).
    pub fn pair() -> (Self, Self) {
        let a: Pipe = Default::default();
        let b: Pipe = Default::default();
        (Self { rx: a.clone(), tx: b.clone() }, Self { rx: b, tx: a })
    }

    /// Disconnect: drop everything waiting in both directions.
    pub fn clear(&self) {
        self.rx.borrow_mut().clear();
        self.tx.borrow_mut().clear();
    }
}

impl ByteLink for MemoryLink {
    fn read(&mut self, buf: &mut [u8]) -> usize {
        let mut rx = self.rx.borrow_mut();
        let n = buf.len().min(rx.len());
        for (d, s) in buf.iter_mut().zip(rx.drain(..n)) {
            *d = s;
        }
        n
    }
    fn write(&mut self, bytes: &[u8]) {
        self.tx.borrow_mut().extend(bytes.iter().copied());
    }
}

/// A clock the test advances. Clones share the time.
#[derive(Clone, Debug, Default)]
pub struct ManualClock(Rc<Cell<Micros>>);

impl ManualClock {
    pub fn set(&self, t: Micros) {
        self.0.set(t);
    }
    pub fn advance(&self, dt: Micros) {
        self.0.set(self.0.get() + dt);
    }
}

impl Clock for ManualClock {
    fn now_us(&self) -> Micros {
        self.0.get()
    }
}

/// Six free dock faces; records latch commands.
#[derive(Clone, Debug, Default)]
pub struct FakeDock {
    pub faces: [DockFaceRaw; 6],
    pub latches: Vec<(Face, LatchCommand)>,
}

impl DockSensors for FakeDock {
    fn dock(&self, face: Face) -> DockFaceRaw {
        self.faces[face.index() as usize]
    }
    fn command_latch(&mut self, face: Face, cmd: LatchCommand) {
        self.latches.push((face, cmd));
    }
}

/// Fixed relative observations; records the power mode.
#[derive(Clone, Debug)]
pub struct FakeSensing {
    pub seen: Vec<RelativeObservation>,
    pub power: PowerMode,
}

impl Default for FakeSensing {
    fn default() -> Self {
        Self { seen: Vec::new(), power: PowerMode::Normal }
    }
}

impl RelativeSensing for FakeSensing {
    fn observations(&self) -> Vec<RelativeObservation> {
        self.seen.clone()
    }
    fn set_power_mode(&mut self, mode: PowerMode) {
        self.power = mode;
    }
}

/// Loopback radio: records sent frames, hands out queued ones.
#[derive(Clone, Debug, Default)]
pub struct FakeRadio {
    pub sent: Vec<Vec<u8>>,
    pub inbox: VecDeque<Vec<u8>>,
}

impl SwarmRadio for FakeRadio {
    fn send(&mut self, frame: &[u8]) {
        self.sent.push(frame.to_vec());
    }
    fn recv(&mut self) -> Option<Vec<u8>> {
        self.inbox.pop_front()
    }
}
