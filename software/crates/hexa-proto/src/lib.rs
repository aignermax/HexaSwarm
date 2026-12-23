//! Inter-module protocol. Every frame is a postcard-encoded [`Envelope`] broadcast on the swarm
//! radio. Frames are small (heartbeat ≈ 100 bytes) so 5–20 Hz from dozens of modules fits a
//! single 802.11s mesh channel.

use hexa_core::formation::{Phase, Task};
use hexa_core::graph::FaceReport;
use hexa_core::load::VehicleState;
use hexa_core::road::RoadFrame;
use hexa_core::{ModuleId, Term};
use nalgebra::Vector3;
use serde::{Deserialize, Serialize};

pub const PROTOCOL_VERSION: u8 = 1;

/// Source id used by the vehicle's transponder.
pub const VEHICLE_ID: ModuleId = ModuleId(u16::MAX);

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Envelope {
    pub version: u8,
    pub src: ModuleId,
    /// Per-sender sequence number, for loss statistics. Receivers do not reject duplicates:
    /// the UDP and radio transports in use do not duplicate frames.
    pub seq: u32,
    /// Sender clock at transmission (µs).
    pub sent_us: u64,
    pub body: Message,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Role {
    Follower,
    Candidate,
    Coordinator,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Heartbeat {
    pub term: Term,
    pub role: Role,
    /// Coordinator this module currently follows.
    pub coordinator: Option<ModuleId>,
    pub task: Task,
    pub phase: Phase,
    pub position: Vector3<f32>,
    pub velocity: Vector3<f32>,
    pub yaw: f32,
    /// Usable energy above reserve, fraction 0..1.
    pub energy: f32,
    pub healthy: bool,
    /// Bit i set: rotor i failed.
    pub rotor_faults: u8,
    pub faces: [FaceReport; 6],
    /// Modules this one heard from within the membership timeout.
    pub heard: Vec<ModuleId>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Message {
    Heartbeat(Heartbeat),
    RequestVote {
        term: Term,
        candidate: ModuleId,
    },
    Vote {
        term: Term,
        candidate: ModuleId,
        granted: bool,
    },
    /// Periodic coordinator beat carrying the shared reference for the platform.
    Coordinator {
        term: Term,
        plan_seq: u32,
        frame: RoadFrame,
        /// Last vehicle state the coordinator holds and its age at sending (µs).
        vehicle: Option<(VehicleState, u32)>,
    },
    /// Task assignment for one module (repeated until the heartbeat shows it was taken).
    Assign {
        term: Term,
        plan_seq: u32,
        module: ModuleId,
        task: Task,
    },
    /// Feed-forward vertical load per module from the wheel-load model (N).
    LoadShare {
        term: Term,
        loads: Vec<(ModuleId, f32)>,
    },
    /// Vehicle transponder state.
    Vehicle(VehicleState),
    Emergency {
        term: Term,
        reason: EmergencyReason,
    },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum EmergencyReason {
    StructureBroken,
    ThrustMarginLost,
    PlatformTilt,
    Operator,
}

#[derive(Debug, PartialEq, Eq)]
pub enum DecodeError {
    Malformed,
    WrongVersion(u8),
}

pub fn encode(e: &Envelope) -> Vec<u8> {
    postcard::to_allocvec(e).expect("envelope types are always serializable")
}

pub fn decode(bytes: &[u8]) -> Result<Envelope, DecodeError> {
    let e: Envelope = postcard::from_bytes(bytes).map_err(|_| DecodeError::Malformed)?;
    if e.version != PROTOCOL_VERSION {
        return Err(DecodeError::WrongVersion(e.version));
    }
    Ok(e)
}

#[cfg(test)]
mod tests {
    use super::*;
    use hexa_core::Axial;
    use hexa_core::docking::DockState;

    fn heartbeat() -> Envelope {
        let face = FaceReport { partner: Some(ModuleId(3)), state: DockState::LoadBearing };
        Envelope {
            version: PROTOCOL_VERSION,
            src: ModuleId(7),
            seq: 42,
            sent_us: 123_456,
            body: Message::Heartbeat(Heartbeat {
                term: Term(5),
                role: Role::Follower,
                coordinator: Some(ModuleId(1)),
                task: Task::Hold { slot: Axial::new(2, 1) },
                phase: Phase::InProgress,
                position: Vector3::new(1.0, 2.0, 3.0),
                velocity: Vector3::zeros(),
                yaw: 0.1,
                energy: 0.7,
                healthy: true,
                rotor_faults: 0,
                faces: [face; 6],
                heard: (0..12).map(ModuleId).collect(),
            }),
        }
    }

    #[test]
    fn round_trip() {
        let e = heartbeat();
        assert_eq!(decode(&encode(&e)), Ok(e));
    }

    #[test]
    fn heartbeat_fits_comfortably_in_one_radio_frame() {
        let n = encode(&heartbeat()).len();
        assert!(n < 200, "{n} bytes");
    }

    #[test]
    fn rejects_garbage_and_other_versions() {
        assert_eq!(decode(&[1, 2, 3]), Err(DecodeError::Malformed));
        let mut e = heartbeat();
        e.version = 9;
        assert_eq!(decode(&encode(&e)), Err(DecodeError::WrongVersion(9)));
    }
}
