use super::*;
use crate::tests::{params, params_canted};

#[test]
fn pure_thrust_is_shared_equally() {
    let a = Allocator::new(&params());
    let r = a.allocate(Wrench::vertical(30.0, Vector3::zeros()));
    for t in r.thrusts {
        assert!((t - 5.0).abs() < 1e-9);
    }
}

#[test]
fn achievable_wrench_is_reproduced_exactly() {
    for p in [params(), params_canted()] {
        let a = Allocator::new(&p);
        let w = Wrench::vertical(30.0, Vector3::new(0.4, -0.3, 0.05));
        let r = a.allocate(w);
        assert!((a.wrench(&r.thrusts) - w).norm() < 1e-6);
        assert_eq!((r.lateral_scale, r.rp_scale, r.yaw_scale), (1.0, 1.0, 1.0));
    }
}

#[test]
fn upright_and_canted_sets_keep_full_control_after_four_of_six_single_failures() {
    // Both sets keep roll, pitch and yaw after four of the six single rotor failures: the
    // uncanted one (the LP analysis in ADR-0003) and the HX-500's canted one (ADR-0009). Which
    // four differs between them.
    let demands: Vec<Vector3<f64>> = [(1.0, 1.0, 1.0), (1.0, -1.0, -1.0), (-1.0, 1.0, -1.0), (-1.0, -1.0, 1.0)]
        .iter()
        .map(|(a, b, c)| Vector3::new(0.2 * a, 0.2 * b, 0.02 * c))
        .collect();
    for (p, expected) in [(params(), vec![0, 1, 2, 3]), (params_canted(), vec![0, 1, 4, 5])] {
        let mut ok = Vec::new();
        for f in 0..6 {
            let mut a = Allocator::new(&p);
            let mut failed = [false; 6];
            failed[f] = true;
            a.set_failed(failed);
            let mut all = true;
            for tq in &demands {
                let w = Wrench::vertical(p.mass * p.gravity, *tq);
                let r = a.allocate(w);
                assert_eq!(r.thrusts[f], 0.0);
                assert!(r.thrusts.iter().all(|t| *t >= 0.0 && *t <= p.rotor.thrust_max + 1e-9));
                let got = a.wrench(&r.thrusts);
                if (got.torque - w.torque).norm() > 1e-6 || (got.force.z - w.force.z).abs() > 1e-6 {
                    all = false;
                    // Best effort keeps most of the thrust; the module then descends spinning.
                    assert!(got.force.z > 0.85 * w.force.z, "rotor {f}: {got:?}");
                }
            }
            if all {
                ok.push(f);
            }
        }
        assert_eq!(ok, expected);
    }
}

#[test]
fn saturation_sacrifices_yaw_before_roll_pitch() {
    let a = Allocator::new(&params());
    let r = a.allocate(Wrench::vertical(60.0, Vector3::new(0.5, 0.0, 0.5)));
    assert!(r.yaw_scale < 1.0);
    assert!(r.rp_scale >= r.yaw_scale);
    assert!(r.thrusts.iter().all(|t| *t >= 0.0 && *t <= 11.0 + 1e-9));
}

#[test]
fn canted_rotors_push_sideways_without_tilting() {
    let p = params_canted();
    let a = Allocator::new(&p);
    let hover = p.mass * p.gravity;
    for k in 0..12 {
        let ang = f64::from(k) * std::f64::consts::PI / 6.0;
        let w = Wrench::new(Vector3::new(ang.cos(), ang.sin(), 0.0) * 1.2 + Vector3::z() * hover, Vector3::zeros());
        let r = a.allocate(w);
        assert_eq!(r.lateral_scale, 1.0, "direction {k}");
        assert!((a.wrench(&r.thrusts) - w).norm() < 1e-6, "direction {k}");
    }
    // Calculated with an LP over the same geometry: 1.75 N at 2.4 kg.
    let auth = a.lateral_authority(hover);
    assert!((1.65..1.85).contains(&auth), "{auth}");
    // With no lateral demand, the canted rotors cancel each other out.
    let r = a.allocate(Wrench::vertical(hover, Vector3::zeros()));
    assert!(a.wrench(&r.thrusts).force.xy().norm() < 1e-6);
}

#[test]
fn uncanted_rotors_cannot_push_sideways() {
    let p = params();
    let a = Allocator::new(&p);
    let hover = p.mass * p.gravity;
    let r = a.allocate(Wrench::new(Vector3::new(1.0, 0.0, hover), Vector3::new(0.1, 0.0, 0.0)));
    assert_eq!(r.lateral_scale, 0.0);
    // Thrust and torque are still delivered in full.
    let got = a.wrench(&r.thrusts);
    assert!((got.force.z - hover).abs() < 1e-6 && (got.torque - Vector3::new(0.1, 0.0, 0.0)).norm() < 1e-6);
    assert!(a.lateral_authority(hover) < 1e-9);
}

#[test]
fn a_failed_canted_rotor_gives_up_the_lateral_force_not_the_attitude() {
    let p = params_canted();
    let hover = p.mass * p.gravity;
    let w = Wrench::new(Vector3::new(1.0, 0.0, hover), Vector3::new(0.1, -0.1, 0.0));
    // Rotor 0's failure is tolerated: thrust and torque are delivered in full. Five rotors
    // cannot hold six rows, so the lateral force is only minimised: an LP over the same
    // geometry finds at best 1.93 N (|Fx| + |Fy|) at hover with zero torque.
    let mut a = Allocator::new(&p);
    a.set_failed([true, false, false, false, false, false]);
    let r = a.allocate(w);
    let got = a.wrench(&r.thrusts);
    assert_eq!(r.lateral_scale, 0.0);
    assert!((got.force.z - hover).abs() < 1e-6 && (got.torque - w.torque).norm() < 1e-6, "{got:?}");
    assert!(got.force.xy().norm() < 2.2, "stray {:?}", got.force.xy());
    // Rotor 2's failure is not tolerated: most of the thrust stays.
    a.set_failed([false, false, true, false, false, false]);
    let r = a.allocate(w);
    assert!(a.wrench(&r.thrusts).force.z > 0.85 * hover);
}

#[test]
fn a_healthy_canted_module_gives_up_yaw_before_it_pushes_sideways() {
    let p = params_canted();
    let a = Allocator::new(&p);
    let r = a.allocate(Wrench::vertical(p.mass * p.gravity, Vector3::new(0.0, 0.0, 2.0)));
    assert!(r.yaw_scale < 1.0);
    assert!(a.wrench(&r.thrusts).force.xy().norm() < 1e-6, "no push bought with yaw");
}

#[test]
fn an_untolerated_failure_never_overshoots_thrust_or_kicks_the_attitude() {
    // Review finding: an infeasible request used to come back as a least-squares compromise
    // with up to 28 % more thrust than asked and an uncommanded torque, not flagged.
    let p = params_canted();
    let hover = p.mass * p.gravity;
    for failed in [2usize, 3, 0] {
        let mut a = Allocator::new(&p);
        let mut f = [false; 6];
        f[failed] = true;
        a.set_failed(f);
        let grid = [-0.6, -0.3, -0.1, 0.0, 0.1, 0.3, 0.6];
        let cases = [0.6, 1.0, 1.4, 1.9]
            .into_iter()
            .flat_map(|fz| grid.into_iter().flat_map(move |tx| grid.into_iter().map(move |ty| (fz, tx, ty, 0.05 * tx))));
        for (fz, tx, ty, tz) in cases {
            // Lateral requests too: the controller sends them, scaled away after a failure.
            let w = Wrench::new(Vector3::new(4.0 * ty, -3.0 * tx, fz * hover), Vector3::new(tx, ty, tz));
            let r = a.allocate(w);
            let got = a.wrench(&r.thrusts);
            assert!(got.force.z <= w.force.z + 1e-6, "rotor {failed}: Fz {} for {}", got.force.z, w.force.z);
            // Roll and pitch torque never act against the request (yaw may be let go).
            for k in 0..2 {
                assert!(got.torque[k] * w.torque[k] >= -1e-6, "rotor {failed}: torque {:?} against {:?}", got.torque, w.torque);
            }
            assert_eq!(r.thrust_saturated, (got.force.z - w.force.z).abs() > 1e-6);
            // Hover thrust is kept: the module may spin, but it does not drop.
            if fz <= 1.0 {
                assert!((got.force.z - w.force.z).abs() < 1e-6, "rotor {failed}: Fz {} for {}", got.force.z, w.force.z);
            }
        }
    }
}

#[test]
fn roll_and_pitch_survive_where_an_lp_keeps_them() {
    // Review findings, LP values from scipy over the same geometry (2.4 kg fixture):
    // rotors 0 and 3 out, Fz 19.66 N: full roll and pitch with zero yaw is feasible
    // (t = [0, 9.29, 0.72, 0, 8.98, 0.98]); a null space of rounding noise used to break it.
    let p = params_canted();
    let mut a = Allocator::new(&p);
    a.set_failed([true, false, false, true, false, false]);
    let r = a.allocate(Wrench::vertical(19.66, Vector3::new(0.027, -0.04, 0.0)));
    assert!(r.rp_scale > 0.99, "rp {}", r.rp_scale);
    // Rotor 0 out near its thrust limit: yaw goes before roll and pitch (rp used to be 0.03
    // at 41.4 N and 0.72 at 42.0 N).
    a.set_failed([true, false, false, false, false, false]);
    let r = a.allocate(Wrench::vertical(41.0, Vector3::new(0.1, 0.1, 0.05)));
    assert!(r.rp_scale > 0.5, "rp {}", r.rp_scale);
}
