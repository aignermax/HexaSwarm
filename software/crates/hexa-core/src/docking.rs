//! Docking state machine for one face of a module (REQ-DOCK-003, REQ-DOCK-004).
//!
//! ```text
//! Free → Approach → Align → Capture → Lock → Verify → LoadBearing → Unload → Unlock → Depart → Free
//!          ↑   (misalignment) │                                            │
//!          └──────────────────┘          any illegal sensing ───────────→ Fault → (Reset) → Free/Verify
//! ```
//!
//! The machine is driven by sensing and an intent; it never moves the module itself. It tells the
//! caller what the latch should do and whether the face may be counted as load-bearing.
//! Only [`DockState::LoadBearing`] is load-bearing: a partially docked face never is.

use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum DockState {
    Free,
    Approach,
    Align,
    Capture,
    Lock,
    Verify,
    LoadBearing,
    Unload,
    Unlock,
    Depart,
    Fault,
}

impl DockState {
    /// The single authority on whether a face may carry structural load.
    pub fn is_load_bearing(self) -> bool {
        matches!(self, DockState::LoadBearing)
    }

    /// The latch is (or should be) engaged: the joint holds mechanically even if not yet trusted.
    pub fn is_latched(self) -> bool {
        matches!(self, DockState::Lock | DockState::Verify | DockState::LoadBearing | DockState::Unload)
    }

    /// The module is physically engaged with a neighbour and must not manoeuvre freely.
    pub fn is_engaged(self) -> bool {
        !matches!(self, DockState::Free | DockState::Approach | DockState::Depart)
    }
}

/// What the module wants from this face.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum DockIntent {
    /// Stay as you are.
    Hold,
    /// Dock to the neighbour in front of this face.
    Engage,
    /// Hand off load and separate.
    Release,
    /// Clear a fault after the cause was handled.
    Reset,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum LatchCommand {
    /// Spring-held bolt, passive: also the power-off state.
    Hold,
    /// Actively retract the bolt.
    Release,
}

/// Sensing of one face, as delivered by the HAL.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct FaceSensing {
    /// A neighbour face is observed (fiducial / UWB) in front of this face.
    pub partner_visible: bool,
    /// Face-to-face gap along the normal (m); meaningful when `partner_visible`.
    pub gap: f64,
    /// Lateral misalignment in the face plane (m).
    pub lateral_error: f64,
    /// Angular misalignment (rad).
    pub angle_error: f64,
    /// Probe fully seated in the receptacle (end-stop switch).
    pub seated: bool,
    /// Latch bolt engaged (Hall sensor).
    pub latch_closed: bool,
    /// Magnitude of the force measured through the dock (N).
    pub force: f64,
    /// Magnitude of the moment measured through the dock (N·m).
    pub moment: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct DockLimits {
    pub capture_radius: f64,
    pub capture_angle: f64,
    pub force_limit: f64,
    pub moment_limit: f64,
    /// Gap below which fine alignment starts (m).
    pub align_gap: f64,
    /// Gap beyond which a departing face counts as clear (m).
    pub clear_gap: f64,
    /// Force below which the face counts as unloaded (N).
    pub unload_force: f64,
    pub lock_timeout: f64,
    pub verify_time: f64,
    pub unload_timeout: f64,
    pub unlock_timeout: f64,
    pub max_retries: u8,
}

impl DockLimits {
    pub fn from_params(p: &crate::params::DockParams) -> Self {
        Self {
            capture_radius: p.capture_radius,
            capture_angle: p.capture_angle,
            force_limit: p.force_limit,
            moment_limit: p.moment_limit,
            align_gap: 0.04,
            clear_gap: 0.05,
            unload_force: 15.0,
            lock_timeout: 0.5,
            verify_time: 0.25,
            unload_timeout: 2.0,
            // Receptacle faces wait for the neighbour's probe to retract (heartbeat + latch travel).
            unlock_timeout: 2.0,
            max_retries: 3,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum DockFault {
    TooManyRetries,
    LatchDidNotClose,
    LatchOpenedUnderLoad,
    LostSeat,
    Overload,
    UnlockFailed,
    /// The link still carried load when the unload time ran out; it was not opened.
    StillLoaded,
}

/// Result of one step.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct DockOutput {
    pub latch: LatchCommand,
    /// The module may close the remaining gap (Capture phase).
    pub may_close_in: bool,
    pub transitioned: Option<(DockState, DockState)>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct DockMachine {
    state: DockState,
    limits: DockLimits,
    time_in_state: f64,
    retries: u8,
    last_fault: Option<DockFault>,
}

impl DockMachine {
    pub fn new(limits: DockLimits) -> Self {
        Self { state: DockState::Free, limits, time_in_state: 0.0, retries: 0, last_fault: None }
    }

    pub fn state(&self) -> DockState {
        self.state
    }

    pub fn last_fault(&self) -> Option<DockFault> {
        self.last_fault
    }

    pub fn time_in_state(&self) -> f64 {
        self.time_in_state
    }

    /// Advances the machine by `dt` seconds.
    pub fn step(&mut self, intent: DockIntent, s: &FaceSensing, dt: f64) -> DockOutput {
        self.time_in_state += dt;
        let next = self.next_state(intent, s);
        let from = self.state;
        if next != from {
            // A fresh start (docked, or free with the partner out of sight) resets the retry
            // budget; a reset out of Fault in front of the partner does not, or the retry
            // limit would never be reached.
            if next == DockState::LoadBearing || (next == DockState::Free && (from == DockState::Depart || !s.partner_visible)) {
                self.retries = 0;
            }
            self.state = next;
            self.time_in_state = 0.0;
        }
        DockOutput {
            // The bolt is spring-forward: a free face catches any probe that seats. A face the
            // module is backing away from keeps it retracted, so a probe that swings back into
            // the cone does not latch again.
            latch: if matches!(self.state, DockState::Unlock | DockState::Depart)
                || (self.state == DockState::Free && intent == DockIntent::Release)
            {
                LatchCommand::Release
            } else {
                LatchCommand::Hold
            },
            may_close_in: self.state == DockState::Capture,
            transitioned: (next != from).then_some((from, next)),
        }
    }

    fn fault(&mut self, f: DockFault) -> DockState {
        self.last_fault = Some(f);
        DockState::Fault
    }

    fn aligned(&self, s: &FaceSensing, slack: f64) -> bool {
        s.partner_visible && s.lateral_error <= self.limits.capture_radius * slack && s.angle_error <= self.limits.capture_angle * slack
    }

    fn overloaded(&self, s: &FaceSensing) -> bool {
        s.force > self.limits.force_limit || s.moment > self.limits.moment_limit
    }

    fn next_state(&mut self, intent: DockIntent, s: &FaceSensing) -> DockState {
        use DockState::*;
        let l = self.limits;
        let t = self.time_in_state;
        match self.state {
            Free => match intent {
                DockIntent::Engage if s.partner_visible => Approach,
                _ => Free,
            },
            Approach => match intent {
                DockIntent::Release | DockIntent::Hold => Free,
                _ if !s.partner_visible => Free,
                _ if s.gap <= l.align_gap => Align,
                _ => Approach,
            },
            Align => match intent {
                DockIntent::Release | DockIntent::Hold => Free,
                _ if self.aligned(s, 1.0) => Capture,
                _ if s.gap > 1.5 * l.align_gap => Approach,
                _ => Align,
            },
            Capture => {
                if s.seated {
                    Lock
                } else if !self.aligned(s, 1.5) || intent == DockIntent::Release {
                    self.retries += 1;
                    if self.retries > l.max_retries { self.fault(DockFault::TooManyRetries) } else { Approach }
                } else {
                    Capture
                }
            }
            Lock => {
                if s.latch_closed && s.seated {
                    Verify
                } else if t > l.lock_timeout {
                    self.fault(DockFault::LatchDidNotClose)
                } else {
                    Lock
                }
            }
            Verify => {
                if !s.latch_closed {
                    self.fault(DockFault::LatchOpenedUnderLoad)
                } else if !s.seated {
                    self.fault(DockFault::LostSeat)
                } else if self.overloaded(s) {
                    self.fault(DockFault::Overload)
                } else if t >= l.verify_time {
                    LoadBearing
                } else {
                    Verify
                }
            }
            LoadBearing => {
                if !s.latch_closed {
                    self.fault(DockFault::LatchOpenedUnderLoad)
                } else if !s.seated {
                    self.fault(DockFault::LostSeat)
                } else if self.overloaded(s) {
                    self.fault(DockFault::Overload)
                } else if intent == DockIntent::Release {
                    Unload
                } else {
                    LoadBearing
                }
            }
            Unload => {
                if intent == DockIntent::Engage {
                    Verify
                } else if s.force <= l.unload_force {
                    Unlock
                } else if t > l.unload_timeout {
                    // Never open a lock under load: go back to carrying and say why.
                    self.last_fault = Some(DockFault::StillLoaded);
                    Verify
                } else {
                    Unload
                }
            }
            Unlock => {
                if !s.latch_closed {
                    Depart
                } else if t > l.unlock_timeout {
                    self.fault(DockFault::UnlockFailed)
                } else {
                    Unlock
                }
            }
            Depart => {
                if !s.partner_visible || s.gap >= l.clear_gap {
                    Free
                } else {
                    Depart
                }
            }
            Fault => match intent {
                DockIntent::Reset if s.seated && s.latch_closed => Verify,
                // Seated but the lock slipped: wait for the plunger to snap in again.
                DockIntent::Reset if s.seated => Lock,
                DockIntent::Reset => Free,
                DockIntent::Release if s.seated => Unlock,
                // Nothing is attached: releasing a faulted, unseated face leaves it free.
                DockIntent::Release => Free,
                _ => Fault,
            },
        }
    }
}

#[cfg(test)]
mod tests;
