//! Hexarotor control allocation with saturation handling and rotor-failure reconfiguration.
//!
//! Wrench `w = [Fz, τx, τy, τz]` (body frame) relates to rotor thrusts `t` by `w = B t` with
//! column i of `B` = `[1, y_i, -x_i, -s_i k_q]` (s_i = +1 for counter-clockwise rotors, whose
//! reaction torque on the body is clockwise). The minimum-norm solution is `t = Bᵀ(BBᵀ)⁻¹ w`.
//! Failed rotors get a zero column. When the solution leaves `[0, t_max]`, yaw authority is
//! given up first, then roll/pitch is scaled, so thrust and attitude are protected (PX4-like).

use hexa_core::params::ModuleParams;
use nalgebra::{Matrix4, SMatrix, SVector, Vector4};

pub type Thrusts = [f64; 6];

#[derive(Clone, Debug)]
pub struct Allocator {
    b: SMatrix<f64, 4, 6>,
    t_max: f64,
    failed: [bool; 6],
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Allocation {
    pub thrusts: Thrusts,
    /// Fraction of the requested roll/pitch torque delivered (1 = all).
    pub rp_scale: f64,
    /// Fraction of the requested yaw torque delivered.
    pub yaw_scale: f64,
    /// Requested collective thrust could not be met.
    pub thrust_saturated: bool,
}

const FEASIBLE: f64 = 1e-6;

/// `Bᵀ (BBᵀ)⁺` with the 4×4 pseudo-inverse from a symmetric eigendecomposition. Accurate for
/// the badly scaled yaw row and well defined when failed rotors make `BBᵀ` singular.
fn pseudo_inverse(b: &SMatrix<f64, 4, 6>) -> SMatrix<f64, 6, 4> {
    let eig = (b * b.transpose()).symmetric_eigen();
    let max = eig.eigenvalues.max();
    let inv = eig.eigenvalues.map(|l| if l > max * 1e-10 { 1.0 / l } else { 0.0 });
    let m = eig.eigenvectors * Matrix4::from_diagonal(&inv) * eig.eigenvectors.transpose();
    b.transpose() * m
}

impl Allocator {
    pub fn new(p: &ModuleParams) -> Self {
        assert_eq!(p.geometry.rotor_count, 6, "allocator is written for hexarotors");
        let mut b = SMatrix::<f64, 4, 6>::zeros();
        for i in 0..6 {
            let r = p.geometry.rotor_position(i) - p.com;
            let s = p.geometry.rotor_spin(i);
            b.set_column(i, &Vector4::new(1.0, r.y, -r.x, -s * p.rotor.yaw_torque_per_thrust));
        }
        Self { b, t_max: p.rotor.thrust_max, failed: [false; 6] }
    }

    pub fn set_failed(&mut self, failed: [bool; 6]) {
        self.failed = failed;
    }

    pub fn failed(&self) -> [bool; 6] {
        self.failed
    }

    /// Redistributed pseudo-inverse: solve with the free rotors, pin the worst violator to its
    /// bound, repeat. Uses the 2-D null space of the hexarotor, which a plain pseudo-inverse
    /// ignores. Returns thrusts within bounds and the wrench residual norm.
    fn redistribute(&self, w: Vector4<f64>) -> (SVector<f64, 6>, f64) {
        let mut fixed: [Option<f64>; 6] = [None; 6];
        for i in 0..6 {
            if self.failed[i] {
                fixed[i] = Some(0.0);
            }
        }
        let mut t = SVector::<f64, 6>::zeros();
        for _ in 0..7 {
            let mut b_free = self.b;
            let mut t_fixed = SVector::<f64, 6>::zeros();
            for i in 0..6 {
                if let Some(v) = fixed[i] {
                    b_free.set_column(i, &Vector4::zeros());
                    t_fixed[i] = v;
                }
            }
            let residual = w - self.b * t_fixed;
            let pinv = pseudo_inverse(&b_free);
            t = pinv * residual + t_fixed;
            let worst = (0..6)
                .filter(|i| fixed[*i].is_none())
                .map(|i| (i, (-t[i]).max(t[i] - self.t_max)))
                .filter(|(_, v)| *v > 1e-12)
                .max_by(|a, b| a.1.total_cmp(&b.1));
            match worst {
                Some((i, _)) => fixed[i] = Some(t[i].clamp(0.0, self.t_max)),
                None => break,
            }
        }
        let t = t.map(|v| v.clamp(0.0, self.t_max));
        let err = (self.b * t - w).norm();
        (t, err)
    }

    /// Largest k in [0, 1] for which `make(k)` is feasible (bisection), with its solution.
    fn best_scale(&self, make: impl Fn(f64) -> Vector4<f64>) -> (f64, SVector<f64, 6>) {
        let (t1, e1) = self.redistribute(make(1.0));
        if e1 < FEASIBLE {
            return (1.0, t1);
        }
        let (mut lo, mut hi) = (0.0, 1.0);
        let mut best = self.redistribute(make(0.0)).0;
        for _ in 0..12 {
            let mid = 0.5 * (lo + hi);
            let (t, e) = self.redistribute(make(mid));
            if e < FEASIBLE {
                lo = mid;
                best = t;
            } else {
                hi = mid;
            }
        }
        (lo, best)
    }

    /// Priorities: collective thrust, then roll/pitch, then yaw.
    pub fn allocate(&self, wrench: Vector4<f64>) -> Allocation {
        let usable = self.failed.iter().filter(|f| !**f).count() as f64;
        let fz = wrench[0].clamp(0.0, self.t_max * usable);
        let (rp_scale, yaw_scale, t) = {
            let (yaw_scale, t) = self.best_scale(|k| Vector4::new(fz, wrench[1], wrench[2], wrench[3] * k));
            if (self.b * t - Vector4::new(fz, wrench[1], wrench[2], wrench[3] * yaw_scale)).norm() < FEASIBLE {
                (1.0, yaw_scale, t)
            } else {
                let (rp, t) = self.best_scale(|k| Vector4::new(fz, wrench[1] * k, wrench[2] * k, 0.0));
                (rp, 0.0, t)
            }
        };
        let mut thrusts = [0.0; 6];
        for i in 0..6 {
            thrusts[i] = if self.failed[i] { 0.0 } else { t[i] };
        }
        Allocation { thrusts, rp_scale, yaw_scale, thrust_saturated: fz < wrench[0] - 1e-9 }
    }

    /// Wrench produced by a set of rotor thrusts.
    pub fn wrench(&self, t: &Thrusts) -> Vector4<f64> {
        self.b * SVector::<f64, 6>::from_column_slice(t)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tests::params;

    #[test]
    fn pure_thrust_is_shared_equally() {
        let a = Allocator::new(&params());
        let r = a.allocate(Vector4::new(30.0, 0.0, 0.0, 0.0));
        for t in r.thrusts {
            assert!((t - 5.0).abs() < 1e-9);
        }
    }

    #[test]
    fn achievable_wrench_is_reproduced_exactly() {
        let a = Allocator::new(&params());
        let w = Vector4::new(30.0, 0.4, -0.3, 0.05);
        let r = a.allocate(w);
        assert!((a.wrench(&r.thrusts) - w).norm() < 1e-6);
        assert_eq!((r.rp_scale, r.yaw_scale), (1.0, 1.0));
    }

    #[test]
    fn ppnnpn_keeps_full_control_after_four_of_six_single_failures() {
        let p = params();
        // Control margin means: every sign of a small roll, pitch and yaw demand is achievable.
        let demands: Vec<Vector4<f64>> = [(1.0, 1.0, 1.0), (1.0, -1.0, -1.0), (-1.0, 1.0, -1.0), (-1.0, -1.0, 1.0)]
            .iter()
            .map(|(a, b, c)| Vector4::new(p.mass * p.gravity, 0.2 * a, 0.2 * b, 0.02 * c))
            .collect();
        let mut ok = Vec::new();
        for f in 0..6 {
            let mut a = Allocator::new(&p);
            let mut failed = [false; 6];
            failed[f] = true;
            a.set_failed(failed);
            let mut all = true;
            for w in &demands {
                let r = a.allocate(*w);
                assert_eq!(r.thrusts[f], 0.0);
                assert!(r.thrusts.iter().all(|t| *t >= 0.0 && *t <= p.rotor.thrust_max + 1e-9));
                if (a.wrench(&r.thrusts) - w).norm() > 1e-6 {
                    all = false;
                    // Best effort keeps most of the thrust; the module then descends spinning.
                    assert!(a.wrench(&r.thrusts)[0] > 0.85 * w[0], "rotor {f}: {:?}", a.wrench(&r.thrusts));
                }
            }
            if all {
                ok.push(f);
            }
        }
        assert_eq!(ok, vec![0, 1, 2, 3], "matches the LP analysis in ADR-0003");
    }

    #[test]
    fn saturation_sacrifices_yaw_before_roll_pitch() {
        let a = Allocator::new(&params());
        let r = a.allocate(Vector4::new(60.0, 0.5, 0.0, 0.5));
        assert!(r.yaw_scale < 1.0);
        assert!(r.rp_scale >= r.yaw_scale);
        assert!(r.thrusts.iter().all(|t| *t >= 0.0 && *t <= 11.0 + 1e-9));
    }
}
