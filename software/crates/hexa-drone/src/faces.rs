//! The six dock faces of a module: sensing fusion and one docking state machine per face.

use std::collections::BTreeSet;

use hexa_core::docking::{DockIntent, DockLimits, DockMachine, DockState, FaceSensing, LatchCommand};
use hexa_core::graph::FaceReport;
use hexa_core::{Face, ModuleId};
use hexa_hal::{DockFaceRaw, RelativeObservation};
use nalgebra::Vector3;

#[derive(Clone, Debug)]
pub struct Faces {
    machines: [DockMachine; 6],
    partners: [Option<ModuleId>; 6],
    dock_gap: f64,
}

/// Per-face fused sensing plus the observation it came from.
#[derive(Clone, Copy, Debug)]
pub struct FaceView {
    pub sensing: FaceSensing,
    pub observation: Option<RelativeObservation>,
}

impl Faces {
    pub fn new(limits: DockLimits, dock_gap: f64) -> Self {
        Self { machines: std::array::from_fn(|_| DockMachine::new(limits)), partners: [None; 6], dock_gap }
    }

    pub fn state(&self, f: Face) -> DockState {
        self.machines[f.index() as usize].state()
    }

    pub fn partner(&self, f: Face) -> Option<ModuleId> {
        self.partners[f.index() as usize]
    }

    pub fn reports(&self) -> [FaceReport; 6] {
        std::array::from_fn(|i| FaceReport { partner: self.partners[i], state: self.machines[i].state() })
    }

    pub fn any_engaged(&self) -> bool {
        self.machines.iter().any(|m| m.state().is_engaged())
    }

    pub fn any_latched(&self) -> bool {
        self.machines.iter().any(|m| m.state().is_latched() || matches!(m.state(), DockState::Unlock))
    }

    pub fn load_bearing_count(&self) -> usize {
        self.machines.iter().filter(|m| m.state().is_load_bearing()).count()
    }

    /// Fuses the fiducial observation and the dock sensors of each face.
    pub fn view(&self, relative: &[RelativeObservation], raw: &[DockFaceRaw; 6]) -> [FaceView; 6] {
        std::array::from_fn(|i| {
            let face = Face::ALL[i];
            let (nx, ny) = face.normal();
            let n = Vector3::new(nx, ny, 0.0);
            let obs = relative.iter().filter(|o| o.face == face).min_by(|a, b| a.offset.norm().total_cmp(&b.offset.norm())).copied();
            let r = raw[i];
            let mut s = FaceSensing {
                seated: r.seated,
                latch_closed: r.latch_closed,
                force: r.force.norm(),
                moment: r.moment.norm(),
                ..Default::default()
            };
            if let Some(o) = obs {
                let axial = o.offset.dot(&n);
                s.partner_visible = true;
                s.gap = axial;
                s.lateral_error = (o.offset - n * axial).norm();
                s.angle_error = o.yaw_error.abs() + o.tilt_error.abs();
            } else if r.seated || r.latch_closed {
                // Camera occluded at contact: the dock sensors still see the partner.
                s.partner_visible = true;
                s.gap = self.dock_gap;
            }
            FaceView { sensing: s, observation: obs }
        })
    }

    /// Steps all six machines. `engage`: faces we want docked; `release`: faces to let go.
    pub fn step(&mut self, views: &[FaceView; 6], engage: &BTreeSet<Face>, release: &BTreeSet<Face>, dt: f64) -> [LatchCommand; 6] {
        let mut latches = [LatchCommand::Hold; 6];
        for f in Face::ALL {
            let i = f.index() as usize;
            let v = &views[i];
            if let Some(o) = v.observation {
                self.partners[i] = Some(o.partner);
            }
            let intent = if release.contains(&f) {
                DockIntent::Release
            } else if engage.contains(&f) {
                if self.machines[i].state() == DockState::Fault { DockIntent::Reset } else { DockIntent::Engage }
            } else {
                DockIntent::Hold
            };
            let out = self.machines[i].step(intent, &v.sensing, dt);
            latches[i] = out.latch;
            if self.machines[i].state() == DockState::Free && !v.sensing.partner_visible {
                self.partners[i] = None;
            }
        }
        latches
    }
}
