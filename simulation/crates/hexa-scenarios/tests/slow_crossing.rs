//! A vehicle crawling across the platform keeps its weight on the same modules for long. Two
//! mechanisms made S06 fail at <= 0.1 m/s (simulated):
//! * the deck sagged under the wheels with a free module's height gains, the sag tilted the
//!   rigid deck and the tilt pushed the platform sideways (guarded by the 0.02 and 0.07 m/s
//!   runs: they fail with `DOCKED_VERTICAL_GAIN` = 1);
//! * a wheel resting on one ray dropped into the 4 mm gaps between deck plates (guarded by the
//!   0.04 m/s run and by the wheel tests in `hexa-sim`).

use hexa_scenarios::catalog::s06_at;
use hexa_scenarios::{RunOptions, params, run};

fn crosses(seed: u64, speed: f64) {
    let p = params::load();
    let r = run(s06_at(&p, seed, speed), &RunOptions { record: false, ..RunOptions::default() }, Vec::new());
    let failed: Vec<_> = r.criteria.iter().filter(|c| !c.passed).map(|c| format!("{}: {}", c.name, c.detail)).collect();
    assert!(failed.is_empty(), "seed {seed}, {speed} m/s: {failed:#?}");
}

#[test]
fn a_crawling_vehicle_crosses_the_platform() {
    crosses(1, 0.04);
}

#[test]
fn a_creeping_vehicle_does_not_sag_the_deck() {
    for seed in 1..=3 {
        crosses(seed, 0.02);
    }
}

#[test]
fn a_slow_vehicle_does_not_sag_the_deck() {
    for seed in 2..=3 {
        crosses(seed, 0.07);
    }
}
