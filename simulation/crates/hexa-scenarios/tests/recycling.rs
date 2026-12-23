//! S09 across seeds: the CI scenario job runs seed 1 only, and seed 3 used to lose a module that
//! caught on the probe of the module it was docking to and then held the slot it had left.

use hexa_scenarios::{RunOptions, build, params, run};

#[test]
fn the_recycling_road_carries_the_vehicle_on_other_seeds() {
    let p = params::load();
    for seed in [2, 3] {
        let r = run(build("S09", &p, seed).unwrap(), &RunOptions { record: false, ..RunOptions::default() }, Vec::new());
        let failed: Vec<_> = r.criteria.iter().filter(|c| !c.passed).map(|c| format!("{}: {}", c.name, c.detail)).collect();
        assert!(failed.is_empty(), "seed {seed}: {failed:#?}");
    }
}
