//! Faults during a loaded crossing (S13–S17). REQ-SYS-004: any one rotor, dock joint or module
//! radio may fail without the vehicle dropping.

use hexa_sim::faults::Fault;

use super::vehicle::{crossing, crossing_criteria};
use crate::common::*;
use crate::params::Parameters;
use crate::setup::{Event, Setup, WheelFault};

/// The fault landed on a module that was carrying the front wheel (simulation truth).
fn fault_hit_loaded_module() -> crate::setup::Criterion {
    crit("fault injected under a loaded wheel", "REQ-SYS-004", |m| {
        let load = m.values.get("fault_target_wheel_load").copied().unwrap_or(0.0);
        (load > 1.0, format!("front wheel load on the victim {load:.1} N"))
    })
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
    let s = crossing(
        "S14",
        "A module's radio fails under the vehicle",
        "During an S06 crossing the radio (transmit and receive) of the module carrying the front-left wheel goes silent; the others must stop counting on it.",
        p,
        seed,
        3.0,
        0.3,
    )
    .at(8.0, Event::UnderFrontWheel(WheelFault::RadioLoss));
    crossing_criteria(s, p, 2.3).expect(fault_hit_loaded_module()).expect(no_broken_links()).expect(single_coordinator()).expect(crit(
        "silent module declared lost within 0.6 s",
        "REQ-SW-003",
        |m| match m.values.get("loss_detected_after") {
            Some(t) => (*t <= 0.6, format!("{t:.2} s")),
            None => (false, "never declared lost".into()),
        },
    ))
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
    let s = crossing(
        "S16",
        "Rotor failure under the vehicle",
        "During an S06 crossing one rotor of the module carrying the front-left wheel stops.",
        p,
        seed,
        3.0,
        0.3,
    )
    .at(8.0, Event::UnderFrontWheel(WheelFault::Rotor(0)));
    crossing_criteria(s, p, 2.3).expect(fault_hit_loaded_module()).expect(no_broken_links())
}

pub fn s17_dock_failure_under_load(p: &Parameters, seed: u64) -> Setup {
    let s = crossing(
        "S17",
        "Dock joint fails under the vehicle",
        "During an S06 crossing the forward joint of the module carrying the front-left wheel opens for good.",
        p,
        seed,
        3.0,
        0.3,
    )
    .at(8.0, Event::UnderFrontWheel(WheelFault::ForwardDock));
    crossing_criteria(s, p, 2.3).expect(fault_hit_loaded_module()).expect(crit("exactly the injected joint lost", "REQ-SYS-004", |m| {
        let opened = m.values.get("fault_joints_opened").copied().unwrap_or(0.0);
        (opened == 1.0 && m.links_broken == 1, format!("{opened} opened by the fault, {} broken in all", m.links_broken))
    }))
}
