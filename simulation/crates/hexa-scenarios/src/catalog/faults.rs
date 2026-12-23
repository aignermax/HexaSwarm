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

/// S20: an unrecoverable fault. Every joint of the module under the front-left wheel opens, so
/// the wheel stands on a module cut out of the structure. The swarm declares an emergency: the
/// vehicle brakes and the whole platform descends together, no module flies off.
pub fn s20_controlled_emergency(p: &Parameters, seed: u64) -> Setup {
    const FAULT_AT: f64 = 8.0;
    let mut s = crossing(
        "S20",
        "Controlled emergency descent",
        "During an S06 crossing every joint of the module carrying the front-left wheel opens. The structure is broken under a wheel: the platform must brake the vehicle and descend at no more than 1 m/s with no module leaving.",
        p,
        seed,
        3.0,
        0.3,
    )
    .at(FAULT_AT, Event::UnderFrontWheel(WheelFault::AllDocks));
    s.duration = 20.0;
    s.expect(fault_hit_loaded_module())
        .expect(crit("emergency declared within 1 s of the fault", "REQ-SYS-006", |m| match m.emergency_time {
            Some(t) => (t - FAULT_AT <= 1.0 && t >= FAULT_AT, format!("after {:.2} s", t - FAULT_AT)),
            None => (false, "no emergency".into()),
        }))
        .expect(crit("modules descend at no more than 1.0 m/s", "REQ-SYS-006", |m| {
            let v = m.value("emergency_max_sink_rate");
            (v <= 1.0, format!("max sink rate {v:.2} m/s"))
        }))
        .expect(crit("vehicle brakes to a stop within 2 s", "REQ-SYS-006", |m| {
            let (t, v) = (m.value("emergency_vehicle_stopped_after"), m.value("emergency_vehicle_speed"));
            (t <= 2.0 && v > 0.1, format!("moving at {v:.2} m/s, stopped after {t:.2} s"))
        }))
        .expect(crit("no module leaves the platform (≤ 0.3 m horizontal)", "REQ-SYS-006", |m| {
            let d = m.value("emergency_max_stray");
            (d <= 0.3, format!("max horizontal stray {d:.2} m"))
        }))
        .expect(no_crash())
}
