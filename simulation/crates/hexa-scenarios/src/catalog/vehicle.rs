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
