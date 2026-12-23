//! The latched dock joint is an explicit spring-damper (ADR-0006). These runs guard its
//! stability limit at the stiff, highly damped corner of the ranges in `hx500.yaml`: without
//! the damping limit S04 breaks 12 links and crashes 5 modules there.

use hexa_scenarios::{RunOptions, params, run};

fn s04_with(k_t: f64, k_r: f64, zeta: f64) -> bool {
    let mut p = params::load();
    p.module.dock.stiffness_translational = k_t;
    p.module.dock.stiffness_rotational = k_r;
    p.module.dock.damping_ratio = zeta;
    let s04 = hexa_scenarios::catalog::all().into_iter().find(|(id, _)| *id == "S04").expect("S04 registered").1;
    let r = run(s04(&p, 1), &RunOptions { record: false, ..RunOptions::default() }, Vec::new());
    let failed: Vec<_> = r.criteria.iter().filter(|c| !c.passed).map(|c| format!("{}: {}", c.name, c.detail)).collect();
    assert!(failed.is_empty(), "k_t {k_t} k_r {k_r} zeta {zeta}: {failed:#?}");
    r.passed
}

#[test]
fn platform_holds_at_the_stiffest_translational_corner() {
    assert!(s04_with(5.0e4, 300.0, 0.7));
}

#[test]
fn platform_holds_at_the_stiffest_rotational_corner() {
    assert!(s04_with(2.0e4, 2.0e3, 0.7));
}
