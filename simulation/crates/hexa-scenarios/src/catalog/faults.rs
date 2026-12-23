//! Faults during a loaded crossing (S13–S20). REQ-SYS-004: any one rotor, dock joint or module
//! radio may fail without the vehicle dropping.

use hexa_core::{Face, ModuleId};
use hexa_sim::faults::Fault;

use super::vehicle::{crossing, crossing_criteria};
use crate::common::*;
use crate::params::Parameters;
use crate::setup::{Event, Setup};

/// Module whose deck carries the front wheels about `t` s into a 0.3 m/s crossing of the
/// two-row platform: the vehicle starts driving at 3 s from x = -0.6 m.
fn module_under_vehicle(t: f64) -> ModuleId {
    let x: f64 = -0.6 + 0.13 + 0.3 * (t - 3.0);
    // Row r = 0 holds the even ids at x = 0, 0.504, ...; the lane runs between the rows.
    ModuleId((2.0 * (x / 0.504).round()).max(0.0) as u16)
}

pub fn s13_network_impairment(p: &Parameters, seed: u64) -> Setup {
    let s = crossing(
        "S13",
        "Crossing on an impaired network",
        "S06 with 50 ms radio latency, 20 ms jitter and 10 % packet loss from the start.",
        p,
        seed,
        3.0,
        0.3,
    )
    .at(0.0, Event::Fault(Fault::Network { latency: 0.05, jitter: 0.02, loss: 0.10 }));
    crossing_criteria(s, p, 2.3).expect(no_broken_links()).expect(single_coordinator())
}

pub fn s14_module_radio_loss(p: &Parameters, seed: u64) -> Setup {
    let victim = module_under_vehicle(8.0);
    let s = crossing(
        "S14",
        "A module's radio fails under the vehicle",
        "During an S06 crossing the radio of the module carrying the front wheels goes silent. It keeps flying on its last task; the others declare it lost.",
        p,
        seed,
        3.0,
        0.3,
    )
    .at(8.0, Event::Fault(Fault::RadioLoss { module: victim }));
    crossing_criteria(s, p, 2.3).expect(no_broken_links()).expect(single_coordinator())
}

pub fn s15_coordinator_failover(p: &Parameters, seed: u64) -> Setup {
    let s = crossing(
        "S15",
        "Coordinator fails during the crossing",
        "During an S06 crossing the radio of the elected coordinator goes silent; the rest elect a new one.",
        p,
        seed,
        3.0,
        0.3,
    )
    .at(8.0, Event::IsolateCoordinator);
    crossing_criteria(s, p, 2.3).expect(no_broken_links()).expect(single_coordinator()).expect(crit(
        "new coordinator within 1.0 s",
        "REQ-SW-004",
        |m| match m.failover_time {
            Some(t) => (t <= 1.0, format!("{t:.2} s")),
            None => (false, "no failover observed".into()),
        },
    ))
}

pub fn s16_rotor_failure_under_load(p: &Parameters, seed: u64) -> Setup {
    let victim = module_under_vehicle(8.0);
    let s = crossing(
        "S16",
        "Rotor failure under the vehicle",
        "During an S06 crossing one rotor of the module carrying the front wheels stops.",
        p,
        seed,
        3.0,
        0.3,
    )
    .at(8.0, Event::Fault(Fault::RotorFailure { module: victim, rotor: 0 }));
    crossing_criteria(s, p, 2.3).expect(no_broken_links())
}

pub fn s17_dock_failure_under_load(p: &Parameters, seed: u64) -> Setup {
    let victim = module_under_vehicle(8.0);
    let s = crossing(
        "S17",
        "Dock joint fails under the vehicle",
        "During an S06 crossing the forward joint of the module carrying the front wheels opens for good.",
        p,
        seed,
        3.0,
        0.3,
    )
    .at(8.0, Event::Fault(Fault::DockFailure { module: victim, face: Face::ALL[0] }));
    crossing_criteria(s, p, 2.3)
        .expect(crit("no further joint lost", "REQ-SYS-004", |m| (m.links_broken <= 1, format!("{} broken (1 injected)", m.links_broken))))
}
