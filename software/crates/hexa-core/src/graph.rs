//! Structural graph of the swarm (REQ-SW-006).
//!
//! Two independent edge sets: **dock links** (mechanical, from each module's per-face dock state)
//! and **comm links** (radio, from heartbeats). A dock link is load-bearing only when *both* faces
//! report [`DockState::LoadBearing`] towards each other.

use std::collections::{BTreeMap, BTreeSet, VecDeque};

use serde::{Deserialize, Serialize};

use crate::docking::DockState;
use crate::hex::{Axial, Face};
use crate::ids::ModuleId;

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct FaceReport {
    pub partner: Option<ModuleId>,
    pub state: DockState,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct CommLink {
    /// Fraction of expected heartbeats received recently, 0..1.
    pub quality: f64,
    /// Seconds since the last message on this link.
    pub age: f64,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct StructureGraph {
    slots: BTreeMap<ModuleId, Axial>,
    faces: BTreeMap<(ModuleId, Face), FaceReport>,
    comms: BTreeMap<(ModuleId, ModuleId), CommLink>,
}

fn ordered(a: ModuleId, b: ModuleId) -> (ModuleId, ModuleId) {
    if a <= b { (a, b) } else { (b, a) }
}

impl StructureGraph {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn set_slot(&mut self, m: ModuleId, slot: Option<Axial>) {
        match slot {
            Some(s) => self.slots.insert(m, s),
            None => self.slots.remove(&m),
        };
    }

    pub fn slot(&self, m: ModuleId) -> Option<Axial> {
        self.slots.get(&m).copied()
    }

    pub fn module_at(&self, slot: Axial) -> Option<ModuleId> {
        self.slots.iter().find(|(_, s)| **s == slot).map(|(m, _)| *m)
    }

    pub fn modules(&self) -> impl Iterator<Item = ModuleId> + '_ {
        self.slots.keys().copied()
    }

    pub fn report_face(&mut self, m: ModuleId, face: Face, report: FaceReport) {
        self.faces.insert((m, face), report);
    }

    pub fn face(&self, m: ModuleId, face: Face) -> Option<FaceReport> {
        self.faces.get(&(m, face)).copied()
    }

    pub fn remove_module(&mut self, m: ModuleId) {
        self.slots.remove(&m);
        self.faces.retain(|(id, _), _| *id != m);
        self.comms.retain(|(a, b), _| *a != m && *b != m);
    }

    pub fn set_comm(&mut self, a: ModuleId, b: ModuleId, link: Option<CommLink>) {
        let k = ordered(a, b);
        match link {
            Some(l) => self.comms.insert(k, l),
            None => self.comms.remove(&k),
        };
    }

    pub fn comm(&self, a: ModuleId, b: ModuleId) -> Option<CommLink> {
        self.comms.get(&ordered(a, b)).copied()
    }

    /// Modules joined to `m` by a load-bearing dock link (both sides agree).
    pub fn load_bearing_neighbors(&self, m: ModuleId) -> Vec<(Face, ModuleId)> {
        Face::ALL
            .into_iter()
            .filter_map(|f| {
                let mine = self.face(m, f)?;
                let partner = mine.partner?;
                let theirs = self.face(partner, f.opposite())?;
                (mine.state.is_load_bearing() && theirs.state.is_load_bearing() && theirs.partner == Some(m)).then_some((f, partner))
            })
            .collect()
    }

    /// Modules with at least one face latched or engaged (they are not free flyers).
    pub fn is_engaged(&self, m: ModuleId) -> bool {
        Face::ALL.into_iter().any(|f| self.face(m, f).is_some_and(|r| r.state.is_engaged()))
    }

    /// Partners of the faces of `m` that are engaged.
    pub fn engaged_partners(&self, m: ModuleId) -> Vec<ModuleId> {
        Face::ALL.into_iter().filter_map(|f| self.face(m, f).filter(|r| r.state.is_engaged()).and_then(|r| r.partner)).collect()
    }

    /// Every face of `m` is either load-bearing or free: no docking or undocking in progress.
    pub fn is_settled(&self, m: ModuleId) -> bool {
        Face::ALL.into_iter().all(|f| self.face(m, f).is_none_or(|r| matches!(r.state, DockState::LoadBearing | DockState::Free)))
    }

    /// No dock of `m` is on its way into the structure. Its own release (Unload, Unlock,
    /// Depart) is the departure itself and does not count against it.
    pub fn is_settled_for_departure(&self, m: ModuleId) -> bool {
        Face::ALL.into_iter().all(|f| {
            self.face(m, f).is_none_or(|r| {
                matches!(r.state, DockState::LoadBearing | DockState::Free | DockState::Unload | DockState::Unlock | DockState::Depart)
            })
        })
    }

    /// Neighbours `m` is still latched to on both sides, including links it is releasing.
    pub fn latched_neighbors(&self, m: ModuleId) -> Vec<ModuleId> {
        Face::ALL
            .into_iter()
            .filter_map(|f| {
                let mine = self.face(m, f)?;
                let partner = mine.partner?;
                let theirs = self.face(partner, f.opposite())?;
                (mine.state.is_latched() && theirs.state.is_latched() && theirs.partner == Some(m)).then_some(partner)
            })
            .collect()
    }

    /// Connected component over load-bearing links that contains `start`, ignoring `excluded`.
    pub fn load_bearing_component(&self, start: ModuleId, excluded: Option<ModuleId>) -> BTreeSet<ModuleId> {
        let mut seen = BTreeSet::new();
        if Some(start) == excluded {
            return seen;
        }
        let mut queue = VecDeque::from([start]);
        seen.insert(start);
        while let Some(m) = queue.pop_front() {
            for (_, n) in self.load_bearing_neighbors(m) {
                if Some(n) != excluded && seen.insert(n) {
                    queue.push_back(n);
                }
            }
        }
        seen
    }

    /// All load-bearing components (each module appears in exactly one).
    pub fn load_bearing_components(&self) -> Vec<BTreeSet<ModuleId>> {
        let mut out: Vec<BTreeSet<ModuleId>> = Vec::new();
        for m in self.modules() {
            if !out.iter().any(|c| c.contains(&m)) {
                out.push(self.load_bearing_component(m, None));
            }
        }
        out
    }

    /// Modules reachable from `start` over comm links whose age is below `max_age`.
    pub fn comm_component(&self, start: ModuleId, max_age: f64) -> BTreeSet<ModuleId> {
        let mut seen = BTreeSet::from([start]);
        let mut queue = VecDeque::from([start]);
        while let Some(m) = queue.pop_front() {
            for ((a, b), l) in &self.comms {
                if l.age > max_age {
                    continue;
                }
                let other = if *a == m {
                    *b
                } else if *b == m {
                    *a
                } else {
                    continue;
                };
                if seen.insert(other) {
                    queue.push_back(other);
                }
            }
        }
        seen
    }
}

#[cfg(any(test, feature = "fixtures"))]
pub mod fixtures {
    use super::*;

    /// A fully docked platform on the given slots: every lattice-adjacent pair load-bearing.
    pub fn docked_platform(slots: &[Axial]) -> StructureGraph {
        let mut g = StructureGraph::new();
        for (i, s) in slots.iter().enumerate() {
            g.set_slot(ModuleId(i as u16), Some(*s));
        }
        for (i, s) in slots.iter().enumerate() {
            for (f, n) in s.neighbors() {
                if let Some(j) = slots.iter().position(|x| *x == n) {
                    let rep = FaceReport { partner: Some(ModuleId(j as u16)), state: DockState::LoadBearing };
                    g.report_face(ModuleId(i as u16), f, rep);
                }
            }
        }
        g
    }
}

#[cfg(test)]
mod tests {
    use super::fixtures::docked_platform;
    use super::*;

    #[test]
    fn seven_module_hex_is_one_component_with_12_links() {
        let g = docked_platform(&Axial::ORIGIN.spiral(1));
        let comps = g.load_bearing_components();
        assert_eq!(comps.len(), 1);
        let links: usize = g.modules().map(|m| g.load_bearing_neighbors(m).len()).sum();
        assert_eq!(links / 2, 12);
    }

    #[test]
    fn one_sided_load_bearing_report_is_not_a_link() {
        let mut g = docked_platform(&[Axial::new(0, 0), Axial::new(1, 0)]);
        g.report_face(ModuleId(1), Face::new(3).unwrap(), FaceReport { partner: Some(ModuleId(0)), state: DockState::Verify });
        assert!(g.load_bearing_neighbors(ModuleId(0)).is_empty());
        assert_eq!(g.load_bearing_components().len(), 2);
    }

    #[test]
    fn comm_links_do_not_create_structure() {
        let mut g = StructureGraph::new();
        g.set_slot(ModuleId(0), Some(Axial::new(0, 0)));
        g.set_slot(ModuleId(1), Some(Axial::new(1, 0)));
        g.set_comm(ModuleId(0), ModuleId(1), Some(CommLink { quality: 1.0, age: 0.0 }));
        assert_eq!(g.load_bearing_components().len(), 2);
        assert_eq!(g.comm_component(ModuleId(0), 1.0).len(), 2);
        g.set_comm(ModuleId(1), ModuleId(0), Some(CommLink { quality: 0.0, age: 5.0 }));
        assert_eq!(g.comm_component(ModuleId(0), 1.0).len(), 1, "stale link ignored");
    }

    #[test]
    fn removing_the_bridge_of_a_chain_splits_it() {
        let g = docked_platform(&[Axial::new(0, 0), Axial::new(1, 0), Axial::new(2, 0)]);
        assert_eq!(g.load_bearing_component(ModuleId(0), Some(ModuleId(1))).len(), 1);
        assert_eq!(g.load_bearing_component(ModuleId(0), Some(ModuleId(2))).len(), 2);
    }
}
