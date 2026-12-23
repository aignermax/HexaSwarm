use super::*;
use std::collections::BTreeMap;

/// A tiny lossless bus with 2 ms delivery for N election instances.
struct Bus {
    nodes: BTreeMap<ModuleId, Election>,
    alive: BTreeSet<ModuleId>,
    groups: Option<Vec<BTreeSet<ModuleId>>>,
    queue: Vec<(Micros, ModuleId, Message)>,
    now: Micros,
}

impl Bus {
    fn new(n: u16) -> Self {
        let nodes = (0..n).map(|i| (ModuleId(i), Election::new(ModuleId(i), n as usize, ElectionConfig::default(), 0))).collect();
        Self { nodes, alive: (0..n).map(ModuleId).collect(), groups: None, queue: Vec::new(), now: 0 }
    }

    fn reachable(&self, a: ModuleId, b: ModuleId) -> bool {
        self.alive.contains(&a)
            && self.alive.contains(&b)
            && self.groups.as_ref().is_none_or(|g| g.iter().any(|s| s.contains(&a) && s.contains(&b)))
    }

    fn majority_heard(&self, id: ModuleId) -> bool {
        let q = self.nodes[&id].quorum();
        self.nodes.keys().filter(|o| **o == id || self.reachable(id, **o)).count() >= q
    }

    fn run(&mut self, micros: Micros) {
        let end = self.now + micros;
        while self.now < end {
            self.now += 1_000;
            let due: Vec<_> = self.queue.iter().filter(|(t, ..)| *t <= self.now).cloned().collect();
            self.queue.retain(|(t, ..)| *t > self.now);
            for (_, src, msg) in due {
                let ids: Vec<ModuleId> = self.nodes.keys().copied().collect();
                for id in ids {
                    if id != src && self.reachable(src, id) {
                        let replies = self.nodes.get_mut(&id).unwrap().on_message(src, &msg, self.now);
                        for r in replies {
                            self.queue.push((self.now + 2_000, id, r));
                        }
                    }
                }
            }
            let ids: Vec<ModuleId> = self.alive.iter().copied().collect();
            for id in ids {
                let heard = self.majority_heard(id);
                let e = self.nodes.get_mut(&id).unwrap();
                let (out, beat) = e.tick(self.now, heard);
                let term = e.term;
                for m in out {
                    self.queue.push((self.now + 2_000, id, m));
                }
                if beat {
                    let m = Message::Coordinator {
                        term,
                        plan_seq: 0,
                        frame: hexa_core::road::RoadFrame { origin: nalgebra::Vector3::zeros(), yaw: 0.0, pitch: 0.5 },
                        vehicle: None,
                    };
                    self.queue.push((self.now + 2_000, id, m));
                }
            }
        }
    }

    fn coordinators(&self) -> Vec<ModuleId> {
        self.nodes.iter().filter(|(id, e)| self.alive.contains(id) && e.role == Role::Coordinator).map(|(id, _)| *id).collect()
    }
}

#[test]
fn exactly_one_coordinator_emerges_and_everyone_follows_it() {
    let mut bus = Bus::new(7);
    bus.run(2_000_000);
    let c = bus.coordinators();
    assert_eq!(c.len(), 1, "{c:?}");
    for e in bus.nodes.values() {
        assert_eq!(e.coordinator, Some(c[0]));
    }
}

#[test]
fn failover_within_one_second_with_a_higher_term() {
    let mut bus = Bus::new(7);
    bus.run(2_000_000);
    let old = bus.coordinators()[0];
    let old_term = bus.nodes[&old].term;
    bus.alive.remove(&old);
    let lost_at = bus.now;
    let mut elected_after = None;
    for _ in 0..200 {
        bus.run(10_000);
        let c = bus.coordinators();
        if c.len() == 1 && bus.nodes.values().filter(|e| e.coordinator == Some(c[0])).count() >= 4 {
            elected_after = Some(bus.now - lost_at);
            break;
        }
    }
    let after = elected_after.expect("a new coordinator");
    assert!(after < 1_000_000, "took {after} µs");
    let new = bus.coordinators()[0];
    assert!(bus.nodes[&new].term > old_term);
}

#[test]
fn minority_partition_never_has_a_coordinator() {
    let mut bus = Bus::new(7);
    bus.run(2_000_000);
    let old = bus.coordinators()[0];
    // Put the old coordinator with one other module in the minority.
    let other = bus.nodes.keys().copied().find(|id| *id != old).unwrap();
    let minority: BTreeSet<_> = [old, other].into();
    let majority: BTreeSet<_> = bus.nodes.keys().copied().filter(|id| !minority.contains(id)).collect();
    bus.groups = Some(vec![minority.clone(), majority.clone()]);
    bus.run(3_000_000);
    let c = bus.coordinators();
    assert_eq!(c.len(), 1);
    assert!(majority.contains(&c[0]), "coordinator {c:?} must be in the majority");
    // Healing: the old coordinator rejoins as follower of the newer term.
    bus.groups = None;
    bus.run(2_000_000);
    assert_eq!(bus.coordinators().len(), 1);
    assert_eq!(bus.nodes[&old].role, Role::Follower);
}

#[test]
fn even_split_has_no_coordinator_at_all() {
    let mut bus = Bus::new(6);
    bus.run(2_000_000);
    let a: BTreeSet<_> = (0..3).map(ModuleId).collect();
    let b: BTreeSet<_> = (3..6).map(ModuleId).collect();
    bus.groups = Some(vec![a, b]);
    bus.run(3_000_000);
    assert!(bus.coordinators().is_empty(), "3 of 6 is not a majority");
}
