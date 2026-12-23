//! A vehicle crawling across the platform keeps its weight on the same modules for long. With a
//! free module's height gains the deck sagged under it, the sag tilted the rigid deck, and the
//! tilt pushed the whole platform sideways until the vehicle fell (S06 failed at ≤ 0.1 m/s).
//! Docked modules hold height with `DOCKED_VERTICAL_GAIN`.

use hexa_scenarios::catalog::s06_at;
use hexa_scenarios::{RunOptions, params, run};

#[test]
fn a_crawling_vehicle_crosses_the_platform() {
    let p = params::load();
    let r = run(s06_at(&p, 1, 0.04), &RunOptions { record: false, ..RunOptions::default() }, Vec::new());
    let failed: Vec<_> = r.criteria.iter().filter(|c| !c.passed).map(|c| format!("{}: {}", c.name, c.detail)).collect();
    assert!(failed.is_empty(), "{failed:#?}");
}
