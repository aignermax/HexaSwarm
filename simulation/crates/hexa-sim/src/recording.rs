//! Simulation recording: frames of physical state (from the simulation) plus a software overlay
//! (roles, tasks, comm links: reported by the modules' own software). Written as JSON lines;
//! the browser app and the animation renderer replay it.

use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct ModuleFrame {
    pub id: u16,
    pub p: [f32; 3],
    /// Quaternion x, y, z, w.
    pub q: [f32; 4],
    pub thrust: [f32; 6],
    pub failed: [bool; 6],
    pub energy: f32,
    pub power: f32,
    // software overlay
    pub role: String,
    pub task: String,
    pub term: u64,
    pub docks: [String; 6],
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct LinkFrame {
    pub probe: u16,
    pub face: u8,
    pub receptacle: u16,
    pub latched: bool,
    pub broken: bool,
    /// |force| (N)
    pub force: f32,
    pub moment: f32,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct VehicleFrame {
    pub p: [f32; 3],
    pub q: [f32; 4],
    pub speed: f32,
    pub wheels: [[f32; 4]; 4],
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Frame {
    pub t: f64,
    pub modules: Vec<ModuleFrame>,
    pub links: Vec<LinkFrame>,
    pub vehicle: Option<VehicleFrame>,
    /// Comm links heard within the membership timeout (software overlay).
    pub comms: Vec<(u16, u16)>,
    pub events: Vec<String>,
    /// Loose payload boxes: centre, quaternion (x, y, z, w), half extents.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub payloads: Vec<[f32; 10]>,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct RecordingHeader {
    pub scenario: String,
    pub seed: u64,
    pub flat_to_flat: f64,
    pub body_height: f64,
    pub rotor_positions: Vec<[f32; 3]>,
    pub rotor_diameter: f64,
    pub vehicle: Option<[f64; 4]>,
    pub statics: Vec<StaticBox>,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct StaticBox {
    pub center: [f64; 3],
    pub half: [f64; 3],
}

#[derive(Clone, Debug, Default)]
pub struct Recorder {
    pub header: RecordingHeader,
    pub frames: Vec<Frame>,
    pub interval: f64,
    next: f64,
}

impl Recorder {
    pub fn new(header: RecordingHeader, rate_hz: f64) -> Self {
        Self { header, frames: Vec::new(), interval: 1.0 / rate_hz, next: 0.0 }
    }

    pub fn due(&self, t: f64) -> bool {
        t + 1e-9 >= self.next
    }

    pub fn push(&mut self, frame: Frame) {
        self.next = frame.t + self.interval;
        self.frames.push(frame);
    }

    /// JSON lines: header first, then one frame per line.
    pub fn to_jsonl(&self) -> String {
        let mut s = serde_json::to_string(&self.header).expect("header serializes");
        s.push('\n');
        for f in &self.frames {
            s.push_str(&serde_json::to_string(f).expect("frame serializes"));
            s.push('\n');
        }
        s
    }
}
