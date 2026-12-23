//! Broadcast radio model: latency, jitter, loss, range, dead radios and partitions.

use std::collections::{BTreeMap, BTreeSet, VecDeque};

use hexa_core::ModuleId;
use nalgebra::Vector3;
use rand::Rng;
use rand_chacha::ChaCha8Rng;

use crate::config::NetworkConfig;

#[derive(Clone, Debug)]
struct InFlight {
    deliver_at: f64,
    order: u64,
    to: ModuleId,
    bytes: Vec<u8>,
}

#[derive(Clone, Debug, Default)]
pub struct NetworkStats {
    pub sent: u64,
    pub delivered: u64,
    pub lost: u64,
    pub bytes: u64,
}

#[derive(Clone, Debug)]
pub struct SimNetwork {
    pub config: NetworkConfig,
    in_flight: Vec<InFlight>,
    inbox: BTreeMap<ModuleId, VecDeque<Vec<u8>>>,
    /// Radios that neither send nor receive.
    pub dead: BTreeSet<ModuleId>,
    /// If set, frames only travel within a group. Nodes in no group are isolated.
    pub partitions: Option<Vec<BTreeSet<ModuleId>>>,
    pub stats: NetworkStats,
    counter: u64,
}

impl SimNetwork {
    pub fn new(config: NetworkConfig) -> Self {
        Self {
            config,
            in_flight: Vec::new(),
            inbox: BTreeMap::new(),
            dead: BTreeSet::new(),
            partitions: None,
            stats: NetworkStats::default(),
            counter: 0,
        }
    }

    fn same_partition(&self, a: ModuleId, b: ModuleId) -> bool {
        // The vehicle transponder is a separate radio outside the swarm's partitions.
        if a.0 == u16::MAX || b.0 == u16::MAX {
            return true;
        }
        match &self.partitions {
            None => true,
            Some(groups) => groups.iter().any(|g| g.contains(&a) && g.contains(&b)),
        }
    }

    /// Broadcasts `bytes` from `from` to every node in `nodes` (id → position).
    pub fn broadcast(
        &mut self,
        now: f64,
        from: ModuleId,
        from_pos: Vector3<f64>,
        bytes: &[u8],
        nodes: &BTreeMap<ModuleId, Vector3<f64>>,
        rng: &mut ChaCha8Rng,
    ) {
        if self.dead.contains(&from) {
            return;
        }
        self.stats.sent += 1;
        self.stats.bytes += bytes.len() as u64;
        for (&to, pos) in nodes {
            if to == from || self.dead.contains(&to) || !self.same_partition(from, to) {
                continue;
            }
            if (pos - from_pos).norm() > self.config.range {
                continue;
            }
            // Draw both numbers for every receiver so the stream stays aligned across runs.
            let lost = rng.random::<f64>() < self.config.loss;
            let jitter = rng.random::<f64>() * self.config.jitter;
            if lost {
                self.stats.lost += 1;
                continue;
            }
            self.counter += 1;
            self.in_flight.push(InFlight {
                deliver_at: now + self.config.latency + jitter,
                order: self.counter,
                to,
                bytes: bytes.to_vec(),
            });
        }
    }

    /// Moves due frames into inboxes, in delivery-time order.
    pub fn deliver(&mut self, now: f64) {
        let mut due: Vec<InFlight> = Vec::new();
        self.in_flight.retain(|f| {
            if f.deliver_at <= now {
                due.push(f.clone());
                false
            } else {
                true
            }
        });
        due.sort_by(|a, b| a.deliver_at.total_cmp(&b.deliver_at).then(a.order.cmp(&b.order)));
        for f in due {
            if self.dead.contains(&f.to) {
                continue;
            }
            self.stats.delivered += 1;
            self.inbox.entry(f.to).or_default().push_back(f.bytes);
        }
    }

    pub fn take_inbox(&mut self, id: ModuleId) -> VecDeque<Vec<u8>> {
        self.inbox.remove(&id).unwrap_or_default()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rand::SeedableRng;

    fn nodes(n: u16) -> BTreeMap<ModuleId, Vector3<f64>> {
        (0..n).map(|i| (ModuleId(i), Vector3::new(f64::from(i), 0.0, 0.0))).collect()
    }

    #[test]
    fn delivers_after_latency_to_everyone_else() {
        let mut net = SimNetwork::new(NetworkConfig { latency: 0.01, jitter: 0.0, loss: 0.0, range: 100.0 });
        let mut rng = ChaCha8Rng::seed_from_u64(1);
        net.broadcast(0.0, ModuleId(0), Vector3::zeros(), b"hi", &nodes(3), &mut rng);
        net.deliver(0.005);
        assert!(net.take_inbox(ModuleId(1)).is_empty());
        net.deliver(0.011);
        assert_eq!(net.take_inbox(ModuleId(1)).len(), 1);
        assert_eq!(net.take_inbox(ModuleId(2)).len(), 1);
        assert!(net.take_inbox(ModuleId(0)).is_empty(), "no self-delivery");
    }

    #[test]
    fn partitions_and_dead_radios_block_traffic() {
        let mut net = SimNetwork::new(NetworkConfig { latency: 0.0, jitter: 0.0, loss: 0.0, range: 100.0 });
        let mut rng = ChaCha8Rng::seed_from_u64(1);
        net.partitions = Some(vec![BTreeSet::from([ModuleId(0), ModuleId(1)]), BTreeSet::from([ModuleId(2)])]);
        net.dead.insert(ModuleId(1));
        net.broadcast(0.0, ModuleId(0), Vector3::zeros(), b"x", &nodes(3), &mut rng);
        net.deliver(1.0);
        assert!(net.take_inbox(ModuleId(1)).is_empty());
        assert!(net.take_inbox(ModuleId(2)).is_empty());
    }

    #[test]
    fn loss_rate_is_roughly_respected() {
        let mut net = SimNetwork::new(NetworkConfig { latency: 0.0, jitter: 0.0, loss: 0.2, range: 100.0 });
        let mut rng = ChaCha8Rng::seed_from_u64(7);
        for _ in 0..2000 {
            net.broadcast(0.0, ModuleId(0), Vector3::zeros(), b"x", &nodes(2), &mut rng);
        }
        let rate = net.stats.lost as f64 / 2000.0;
        assert!((rate - 0.2).abs() < 0.03, "{rate}");
    }
}
