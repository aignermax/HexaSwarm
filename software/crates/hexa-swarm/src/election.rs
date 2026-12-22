//! Coordinator election (Raft-style leader election without a replicated log).
//!
//! * Terms strictly increase; every message carries one; older terms are ignored.
//! * One vote per term; a candidate needs a majority of the **mission roster** (not of the
//!   modules currently heard), so a minority partition can never elect a coordinator
//!   (REQ-SW-004, REQ-SW-005).
//! * Randomised election timeouts make split votes rare.
//! * A coordinator that cannot hear a majority steps down.

use std::collections::BTreeSet;

use hexa_core::{ModuleId, Term};
use hexa_hal::Micros;
use hexa_proto::{Message, Role};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ElectionConfig {
    /// Coordinator beat period (µs).
    pub beat_period: Micros,
    /// Election timeout is drawn uniformly from this range (µs).
    pub timeout_min: Micros,
    pub timeout_max: Micros,
}

impl Default for ElectionConfig {
    fn default() -> Self {
        Self { beat_period: 100_000, timeout_min: 350_000, timeout_max: 650_000 }
    }
}

#[derive(Clone, Debug)]
pub struct Election {
    id: ModuleId,
    quorum: usize,
    cfg: ElectionConfig,
    pub term: Term,
    pub role: Role,
    pub coordinator: Option<ModuleId>,
    voted_for: Option<ModuleId>,
    votes: BTreeSet<ModuleId>,
    deadline: Micros,
    next_beat: Micros,
    rng: u64,
    /// May this module stand as candidate (healthy, enough energy)?
    pub eligible: bool,
}

impl Election {
    pub fn new(id: ModuleId, roster_size: usize, cfg: ElectionConfig, now: Micros) -> Self {
        let mut e = Self {
            id,
            quorum: roster_size / 2 + 1,
            cfg,
            term: Term(0),
            role: Role::Follower,
            coordinator: None,
            voted_for: None,
            votes: BTreeSet::new(),
            deadline: 0,
            next_beat: 0,
            rng: 0x9E37_79B9_7F4A_7C15 ^ (u64::from(id.0) << 17 | 1),
            eligible: true,
        };
        e.reset_deadline(now);
        e
    }

    pub fn quorum(&self) -> usize {
        self.quorum
    }

    fn random(&mut self) -> u64 {
        // xorshift64*: deterministic per module, no global RNG.
        self.rng ^= self.rng >> 12;
        self.rng ^= self.rng << 25;
        self.rng ^= self.rng >> 27;
        self.rng.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }

    fn reset_deadline(&mut self, now: Micros) {
        let span = self.cfg.timeout_max - self.cfg.timeout_min;
        self.deadline = now + self.cfg.timeout_min + self.random() % span.max(1);
    }

    fn adopt_term(&mut self, term: Term) {
        if term > self.term {
            self.term = term;
            self.voted_for = None;
            self.votes.clear();
            if self.role != Role::Follower {
                self.role = Role::Follower;
            }
            self.coordinator = None;
        }
    }

    /// Handles one election-related message; returns replies to broadcast.
    pub fn on_message(&mut self, src: ModuleId, msg: &Message, now: Micros) -> Vec<Message> {
        match *msg {
            Message::RequestVote { term, candidate } => {
                self.adopt_term(term);
                let grant = term == self.term
                    && self.voted_for.is_none_or(|v| v == candidate)
                    && self.role != Role::Coordinator;
                if grant {
                    self.voted_for = Some(candidate);
                    self.reset_deadline(now);
                }
                vec![Message::Vote { term: self.term, candidate, granted: grant }]
            }
            Message::Vote { term, candidate, granted } => {
                self.adopt_term(term);
                if granted && term == self.term && candidate == self.id && self.role == Role::Candidate {
                    self.votes.insert(src);
                    if self.votes.len() >= self.quorum {
                        self.role = Role::Coordinator;
                        self.coordinator = Some(self.id);
                        self.next_beat = now;
                    }
                }
                Vec::new()
            }
            Message::Coordinator { term, .. } => {
                if term >= self.term && src != self.id {
                    self.adopt_term(term);
                    if self.role != Role::Follower {
                        self.role = Role::Follower;
                    }
                    self.coordinator = Some(src);
                    self.reset_deadline(now);
                }
                Vec::new()
            }
            _ => Vec::new(),
        }
    }

    /// Timers. `heard_majority`: this module heard from a quorum within the membership timeout.
    /// Returns messages to broadcast and whether a coordinator beat is due.
    pub fn tick(&mut self, now: Micros, heard_majority: bool) -> (Vec<Message>, bool) {
        match self.role {
            Role::Coordinator => {
                if !heard_majority || !self.eligible {
                    // Lost the majority (partition) or unfit: step down, let others decide.
                    self.role = Role::Follower;
                    self.coordinator = None;
                    self.reset_deadline(now);
                    return (Vec::new(), false);
                }
                if now >= self.next_beat {
                    self.next_beat = now + self.cfg.beat_period;
                    return (Vec::new(), true);
                }
                (Vec::new(), false)
            }
            Role::Follower | Role::Candidate => {
                if now < self.deadline {
                    return (Vec::new(), false);
                }
                self.reset_deadline(now);
                if !self.eligible {
                    return (Vec::new(), false);
                }
                self.term = self.term.next();
                self.role = Role::Candidate;
                self.coordinator = None;
                self.voted_for = Some(self.id);
                self.votes = BTreeSet::from([self.id]);
                if self.votes.len() >= self.quorum {
                    self.role = Role::Coordinator;
                    self.coordinator = Some(self.id);
                    self.next_beat = now;
                }
                (vec![Message::RequestVote { term: self.term, candidate: self.id }], false)
            }
        }
    }
}

#[cfg(test)]
mod tests;
