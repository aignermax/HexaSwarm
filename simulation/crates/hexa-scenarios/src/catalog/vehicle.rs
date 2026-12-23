//! A vehicle on the platform (S06–S12).

use crate::common::*;
use crate::params::Parameters;
use crate::setup::{DriverMode, Event, Setup};

/// Crossing of a pre-assembled straight platform of `length` m at `speed`. The vehicle's
/// centre stops 0.8 m before the end, so the front wheels stay a module's width inside. Shared by the vehicle and fault scenarios.
pub fn crossing(id: &str, title: &str, description: &str, p: &Parameters, seed: u64, length: f64, speed: f64) -> Setup {
    let mut s = base(id, title, description, p, seed);
    s.layout = hexa_core::road::RoadLayout::straight(length, s.frame.pitch);
    let cells = road_cells(&s, 0.0, length);
    s = with_platform(s, &cells, 0, 1.0);
    s = with_vehicle(s, p, p.module.geometry.dock_gap);
    // A static platform: nothing behind the vehicle is recycled.
    s.planner.behind = 10.0 * length;
    s.duration = 6.0 + length / speed + 6.0;
    s.at(3.0, Event::Drive(DriverMode::CruiseTo { speed, station: length - 0.8 }))
}

/// Criteria every loaded crossing must meet.
pub fn crossing_criteria(s: Setup, p: &Parameters, travel: f64) -> Setup {
    s.expect(no_crash())
        .expect(vehicle_travelled(travel))
        .expect(wheels_supported())
        .expect(vehicle_not_fallen())
        .expect(links_within_limits(p.module.dock.force_limit))
        .expect(level_within_limits())
}

pub fn s06_vehicle_crosses_platform(p: &Parameters, seed: u64) -> Setup {
    s06_at(p, seed, 0.3)
}

/// S06 at another cruise speed. Slow crossings keep the load on the same modules for long and
/// are the harder case for the deck's height hold (`tests/slow_crossing.rs`).
pub fn s06_at(p: &Parameters, seed: u64, speed: f64) -> Setup {
    let s = crossing(
        "S06",
        "Vehicle crosses a static platform",
        "A pre-assembled 3 m road of modules; the RC car drives off the abutment, across the platform at 0.3 m/s and stops near the end. The modules share the wheel loads.",
        p,
        seed,
        3.0,
        speed,
    );
    // The driver stops at station 2.2 m, 2.8 m from the start; 5 cm below that, so the criterion
    // asks for the station and not for sub-millimetre overshoot.
    crossing_criteria(s, p, 2.75).expect(no_broken_links())
}

pub fn s07_fast_crossing(p: &Parameters, seed: u64) -> Setup {
    let s = crossing(
        "S07",
        "Vehicle crosses at 1.0 m/s and brakes hard",
        "Same platform as S06, driven at 1.0 m/s and braked to a stop on the last modules. The demonstrator's software limit is 1.5 m/s; that speed is not tested yet.",
        p,
        seed,
        4.0,
        1.0,
    );
    crossing_criteria(s, p, 3.6).expect(no_broken_links())
}

/// S09: the flying road. The vehicle drives further than the platform is long; modules behind it
/// leave, fly round and dock ahead of it.
pub fn s09_recycling_road(p: &Parameters, seed: u64) -> Setup {
    let length = 7.0;
    let initial = 2.6;
    let speed = 0.04;
    let mut s = base(
        "S09",
        "Recycling road: rear modules re-dock ahead",
        "A 2.6 m platform and a vehicle that drives 4 m. Modules that fall behind the vehicle undock, fly round it and dock ahead, so the road moves with the vehicle.",
        p,
        seed,
    );
    s.layout = hexa_core::road::RoadLayout::straight(length, s.frame.pitch);
    let cells = road_cells(&s, 0.0, initial);
    s = with_platform(s, &cells, 0, 1.0);
    s = with_vehicle(s, p, RECYCLING_CLEARANCE);
    let stop = 4.0;
    // The vehicle waits at the end of its movement authority while modules are recycled (one
    // about every 14 s, two per section), so the run allows for the recycling as well as the drive.
    s.duration = 6.0 + (stop + 0.4) / speed + 100.0;
    let travel = initial + 3.0 * s.frame.pitch;
    let s = s.at(3.0, Event::Drive(DriverMode::CruiseTo { speed, station: stop }));
    crossing_criteria(s, p, travel).expect(recycles_completed(3)).expect(no_broken_links())
}

/// S10: stop-and-go. The vehicle accelerates to 0.8 m/s, brakes to a stop in the middle of the
/// platform, pulls away again and stops at the end. Braking and traction push the deck.
pub fn s10_accelerate_and_brake(p: &Parameters, seed: u64) -> Setup {
    let mut s = crossing(
        "S10",
        "Vehicle accelerates and brakes on the platform",
        "A 4 m platform. The vehicle accelerates to 0.8 m/s, brakes to a stop at 1.8 m, waits 2 s, accelerates to 0.8 m/s again and brakes to a stop near the end.",
        p,
        seed,
        4.0,
        0.8,
    );
    s.events.clear();
    s.duration = 20.0;
    let s = s
        .at(3.0, Event::Drive(DriverMode::CruiseTo { speed: 0.8, station: 1.8 }))
        .at(8.0, Event::Drive(DriverMode::CruiseTo { speed: 0.8, station: 3.2 }));
    // The vehicle starts at x = -0.6, so stopping at station 3.2 is 3.8 m of travel.
    crossing_criteria(s, p, 3.7)
        .expect(no_broken_links())
        .expect(crit("reached 0.8 m/s", "REQ-SYS-001", |m| {
            (m.vehicle_max_speed >= 0.75, format!("max speed {:.2} m/s", m.vehicle_max_speed))
        }))
        // Braking from 0.8 m/s overshoots the 1.8 m mark by up to 0.12 m. Before the rotors were
        // canted the braked vehicle crept on with the drifting deck at 0.04 m/s (ADR-0008); now
        // the deck holds (ADR-0009), so it must stand still.
        .expect(crit("stopped at 1.8 m before pulling away", "REQ-SYS-001", |m| {
            let (a, b) = (m.value("vehicle_station_t7"), m.value("vehicle_station_t8"));
            ((1.8..=2.0).contains(&a) && (b - a).abs() <= 0.02, format!("station {a:.2} m at 7 s, {b:.2} m at 8 s"))
        }))
}

/// S11: a road with a 60° bend, laid as two 30° kinks so the second leg runs along the lattice's
/// 60° axis. The vehicle steers along the centreline.
pub fn s11_vehicle_turning(p: &Parameters, seed: u64) -> Setup {
    const HALF_WIDTH: f64 = 0.6;
    let mut s = base(
        "S11",
        "Vehicle follows a bend",
        "A road that turns left by 60° in two 30° kinks; the vehicle crosses it at 0.3 m/s, steering along the centreline, and stops on the second leg.",
        p,
        seed,
    );
    let pitch = s.frame.pitch;
    let y = pitch * 3f64.sqrt() / 4.0;
    let leg = |a: f64, l: f64| nalgebra::Vector2::new(a.to_radians().cos(), a.to_radians().sin()) * l;
    let p0 = nalgebra::Vector2::new(0.0, y);
    let p1 = p0 + leg(0.0, 1.3);
    let p2 = p1 + leg(30.0, 0.6);
    let p3 = p2 + leg(60.0, 1.6);
    s.layout = hexa_core::road::RoadLayout::from_polyline(vec![p0, p1, p2, p3], HALF_WIDTH * pitch, pitch);
    let length = s.layout.length();
    let cells = road_cells(&s, 0.0, length);
    s = with_platform(s, &cells, 0, 1.0);
    s = with_vehicle(s, p, p.module.geometry.dock_gap);
    s.planner.behind = 10.0 * length;
    s.duration = 6.0 + length / 0.3 + 6.0;
    let stop = length - 0.7;
    let s = s.at(3.0, Event::Drive(DriverMode::CruiseTo { speed: 0.3, station: stop }));
    // Travel along x means little on a bend; the end station below is the measure.
    crossing_criteria(s, p, 0.0).expect(no_broken_links()).expect(crit("reached the second leg", "REQ-SYS-001", move |m| {
        let st = m.value("vehicle_end_station");
        (st >= stop - 0.1, format!("stopped at station {st:.2} m (target {stop:.2} m)"))
    }))
}

/// S08: dynamic load redistribution. While the vehicle crosses, an unannounced 0.5 kg load lands
/// on a module ahead of it, beside the wheel tracks; the module then carries the box and part of
/// a wheel's load at once. The vehicle's load is fed forward, the box only shows as height error.
pub fn s08_dynamic_load_redistribution(p: &Parameters, seed: u64) -> Setup {
    let s = crossing(
        "S08",
        "Dynamic load redistribution",
        "S06, and at 5 s an unannounced 0.5 kg load lands on the module at (3,0), ahead of the vehicle and beside its wheel tracks; the vehicle then drives past it.",
        p,
        seed,
        3.0,
        0.3,
    )
    .at(5.0, Event::Payload { slot: hexa_core::Axial::new(3, 0), mass: super::structure::UNANNOUNCED_PAYLOAD });
    crossing_criteria(s, p, 2.3).expect(no_broken_links())
}

/// S12: a crossing in a steady crosswind with gusts. Before the rotors were canted the deck had
/// almost no horizontal stiffness and ran away at 3 m/s (6.5 m, seed 1); see ADR-0009.
pub fn s12_crossing_in_crosswind(p: &Parameters, seed: u64) -> Setup {
    const WIND: f64 = 3.0;
    const GUST: f64 = 1.0;
    let s = crossing(
        "S12",
        "Crossing in a gusty crosswind",
        "S06 in a 3 m/s crosswind across the road with 1 m/s gusts from the start; the deck must stay within 0.15 m of its lattice.",
        p,
        seed,
        3.0,
        0.3,
    )
    .at(0.0, Event::Fault(hexa_sim::faults::Fault::Wind { velocity: nalgebra::Vector3::new(0.0, WIND, 0.0), gust_sigma: GUST }));
    crossing_criteria(s, p, 2.3).expect(no_broken_links()).expect(crit("deck drift ≤ 0.15 m", "REQ-SYS-003", |m| {
        let d = m.value("max_deck_drift");
        (d <= 0.15, format!("deck moved {d:.3} m off its lattice"))
    }))
}
