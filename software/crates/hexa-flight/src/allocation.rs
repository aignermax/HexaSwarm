//! Hexarotor control allocation with saturation handling and rotor-failure reconfiguration.
//!
//! Body wrench `w = [Fx, Fy, Fz, τx, τy, τz]` relates to rotor thrusts `t` by `w = B t`. Column
//! i of `B` is `[a_i, r_i × a_i − s_i k_q a_i]`. Here:
//! - `a_i` is the rotor's thrust axis; a canted rotor tilts it sideways
//!   (`ModuleGeometry::rotor_axis`).
//! - `r_i` is its hub position relative to the centre of mass.
//! - `s_i` is its spin, +1 counter-clockwise; that rotor's reaction torque on the body is
//!   clockwise.
//!
//! The minimum-norm solution is `t = Bᵀ(BBᵀ)⁺ w`. A failed rotor gets a zero column.
//!
//! When the request cannot be met, the allocator protects the axes in this order: collective
//! thrust, roll and pitch, yaw, and lateral force last:
//! 1. all six rows, with the requested lateral force scaled down as far as needed;
//! 2. zero lateral force, with yaw scaled down;
//! 3. thrust and all torques exact, with the lateral force only *minimised* in the null space.
//!    Five rotors cannot meet six rows, so after a tolerated single rotor failure (rotors 0, 1,
//!    4, 5 of the HX-500) a canted set ends up here and pushes sideways by itself (2.6-3.0 N
//!    at hover, ADR-0009). A free module tilts against that push; in a structure, its
//!    neighbours hold it;
//! 4. when not even zero yaw torque fits with thrust, roll and pitch (a failure that is not
//!    tolerated, rotors 2 or 3, or a tolerated one near full thrust): yaw is let go and only
//!    steered towards its request (the module may spin), roll and pitch scaled only if needed.

use hexa_core::params::ModuleParams;
use nalgebra::{Matrix6, Vector3, Vector6};

pub type Thrusts = [f64; 6];

/// Force and torque in the body frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wrench {
    pub force: Vector3<f64>,
    pub torque: Vector3<f64>,
}

impl Wrench {
    pub fn new(force: Vector3<f64>, torque: Vector3<f64>) -> Self {
        Self { force, torque }
    }

    /// Thrust along body z and a torque, no sideways force.
    pub fn vertical(fz: f64, torque: Vector3<f64>) -> Self {
        Self { force: Vector3::new(0.0, 0.0, fz), torque }
    }

    fn rows(&self) -> Vector6<f64> {
        Vector6::new(self.force.x, self.force.y, self.force.z, self.torque.x, self.torque.y, self.torque.z)
    }

    pub fn norm(&self) -> f64 {
        self.rows().norm()
    }
}

impl std::ops::Sub for Wrench {
    type Output = Wrench;
    fn sub(self, o: Wrench) -> Wrench {
        Wrench { force: self.force - o.force, torque: self.torque - o.torque }
    }
}

#[derive(Clone, Debug)]
pub struct Allocator {
    /// Effectiveness, rows Fx, Fy, Fz, τx, τy, τz.
    b: Matrix6<f64>,
    t_max: f64,
    failed: [bool; 6],
    /// Largest Fz the module can make while holding zero roll and pitch torque (yaw and lateral
    /// force minimised, not held).
    fz_max: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Allocation {
    pub thrusts: Thrusts,
    /// Fraction of the requested lateral force delivered (1 = all); 0 also when the lateral
    /// rows had to be given up.
    pub lateral_scale: f64,
    /// Fraction of the requested roll/pitch torque delivered (1 = all).
    pub rp_scale: f64,
    /// Fraction of the requested yaw torque delivered.
    pub yaw_scale: f64,
    /// Requested collective thrust could not be met.
    pub thrust_saturated: bool,
}

const FEASIBLE: f64 = 1e-6;
/// Row masks: rows that must be met exactly, and rows only minimised in their null space.
const ALL: [f64; 6] = [1.0; 6];
const NONE: [f64; 6] = [0.0; 6];
const NO_LATERAL: [f64; 6] = [0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
const LATERAL: [f64; 6] = [1.0, 1.0, 0.0, 0.0, 0.0, 0.0];
const THRUST_RP: [f64; 6] = [0.0, 0.0, 1.0, 1.0, 1.0, 0.0];
const LATERAL_YAW: [f64; 6] = [1.0, 1.0, 0.0, 0.0, 0.0, 1.0];

/// `Bᵀ (BBᵀ)⁺` with the pseudo-inverse from a symmetric eigendecomposition. Accurate for the
/// badly scaled yaw row and well defined when uncanted or failed rotors make `BBᵀ` singular.
fn pseudo_inverse(b: &Matrix6<f64>) -> Matrix6<f64> {
    let eig = (b * b.transpose()).symmetric_eigen();
    let max = eig.eigenvalues.max();
    let inv = eig.eigenvalues.map(|l| if l > max * 1e-10 { 1.0 / l } else { 0.0 });
    let m = eig.eigenvectors * Matrix6::from_diagonal(&inv) * eig.eigenvectors.transpose();
    b.transpose() * m
}

impl Allocator {
    pub fn new(p: &ModuleParams) -> Self {
        assert_eq!(p.geometry.rotor_count, 6, "allocator is written for hexarotors");
        let mut b = Matrix6::<f64>::zeros();
        for i in 0..6 {
            let a = p.geometry.rotor_axis(i);
            let r = p.geometry.rotor_position(i) - p.com;
            let s = p.geometry.rotor_spin(i);
            let torque = r.cross(&a) - a * (s * p.rotor.yaw_torque_per_thrust);
            b.set_column(i, &Vector6::new(a.x, a.y, a.z, torque.x, torque.y, torque.z));
        }
        let mut a = Self { b, t_max: p.rotor.thrust_max, failed: [false; 6], fz_max: 0.0 };
        a.fz_max = a.level_fz_max();
        a
    }

    /// Bisection for the largest Fz that is feasible with zero roll and pitch torque, yaw and
    /// lateral force only minimised. With canted rotors this is below `t_max` × rotors
    /// (ADR-0009). Clamping a request to it keeps a feasible solution; roll and pitch authority
    /// still fades to zero as the request approaches it.
    fn level_fz_max(&self) -> f64 {
        let usable = self.failed.iter().filter(|f| !**f).count() as f64;
        let feasible = |fz: f64| self.redistribute(&THRUST_RP, &LATERAL_YAW, Vector6::new(0.0, 0.0, fz, 0.0, 0.0, 0.0)).1 < FEASIBLE;
        let (mut lo, mut hi) = (0.0, self.t_max * usable);
        if feasible(hi) {
            return hi;
        }
        for _ in 0..30 {
            let mid = 0.5 * (lo + hi);
            if feasible(mid) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        lo
    }

    pub fn set_failed(&mut self, failed: [bool; 6]) {
        self.failed = failed;
        self.fz_max = self.level_fz_max();
    }

    pub fn failed(&self) -> [bool; 6] {
        self.failed
    }

    /// Redistributed pseudo-inverse. It meets the rows in `hard` and, in what is left of the
    /// null space, minimises the residual of the rows in `soft`. It then pins the worst bound
    /// violator and repeats; that uses the null space, which a plain pseudo-inverse ignores.
    /// Returns thrusts within bounds and the residual norm of the hard rows.
    fn redistribute(&self, hard: &[f64; 6], soft: &[f64; 6], w: Vector6<f64>) -> (Vector6<f64>, f64) {
        let h = Matrix6::from_diagonal(&Vector6::from_column_slice(hard));
        let sm = Matrix6::from_diagonal(&Vector6::from_column_slice(soft));
        let mut fixed: [Option<f64>; 6] = [None; 6];
        for i in 0..6 {
            if self.failed[i] {
                fixed[i] = Some(0.0);
            }
        }
        let mut t = Vector6::zeros();
        for _ in 0..7 {
            let mut b_free = self.b;
            let mut t_fixed = Vector6::zeros();
            for i in 0..6 {
                if let Some(v) = fixed[i] {
                    b_free.set_column(i, &Vector6::zeros());
                    t_fixed[i] = v;
                }
            }
            let rest = w - self.b * t_fixed;
            let bh = h * b_free;
            let ph = pseudo_inverse(&bh);
            let tf = ph * (h * rest);
            t = tf + t_fixed;
            let free: Vec<usize> = (0..6).filter(|i| fixed[*i].is_none()).collect();
            // Null space of the hard rows among the free rotors only (a pinned rotor's own axis is
            // trivially in the null space of `bh`, but it must not move).
            let keep = Matrix6::from_diagonal(&Vector6::from_fn(|i, _| if fixed[i].is_none() { 1.0 } else { 0.0 }));
            let null = keep * (Matrix6::identity() - ph * bh) * keep;
            // Soft target: the step along the null space that best meets the soft rows.
            let bs = sm * b_free;
            // A null space of numerical noise only (trace ~1e-14) must not be inverted into an
            // O(1) step: the pseudo-inverse's cutoff is relative.
            let has_null = null.trace() > 0.5;
            let step = if has_null && soft.iter().any(|x| *x > 0.0) {
                null * pseudo_inverse(&(bs * null)) * (sm * rest - bs * tf)
            } else {
                Vector6::zeros()
            };
            if null.trace().round() as i64 == 1 {
                // One free direction v (one rotor out, four hard rows): every solution of the
                // hard rows is t + a·v. Take the a nearest the soft target that keeps all free
                // rotors in bounds; this is exact, where pinning alone can miss it.
                let col = (0..6).map(|k| null.column(k).into_owned()).max_by(|a, b| a.norm().total_cmp(&b.norm())).unwrap_or_default();
                let v = col.normalize();
                let (mut lo, mut hi) = (f64::NEG_INFINITY, f64::INFINITY);
                for &i in &free {
                    if v[i].abs() < 1e-12 {
                        if t[i] < -1e-9 || t[i] > self.t_max + 1e-9 {
                            lo = f64::INFINITY;
                        }
                        continue;
                    }
                    let (a, b) = ((-t[i]) / v[i], (self.t_max - t[i]) / v[i]);
                    lo = lo.max(a.min(b));
                    hi = hi.min(a.max(b));
                }
                // Exact only if the hard rows are met: on an infeasible request `tf` is a
                // least-squares compromise, and accepting it would trade torque error into Fz.
                if lo <= hi {
                    let c = t + v * step.dot(&v).clamp(lo, hi);
                    if (h * (self.b * c - w)).norm() < FEASIBLE {
                        t = c;
                        break;
                    }
                }
            } else if has_null && soft.iter().any(|x| *x > 0.0) {
                // Move towards the soft target only as far as the bounds allow (line search).
                let mut alpha: f64 = 1.0;
                for &i in &free {
                    if t[i] < -1e-12 || t[i] > self.t_max + 1e-12 {
                        alpha = 0.0;
                    } else if step[i] < 0.0 {
                        alpha = alpha.min(-t[i] / step[i]);
                    } else if step[i] > 0.0 {
                        alpha = alpha.min((self.t_max - t[i]) / step[i]);
                    }
                }
                t += step * alpha.max(0.0);
            }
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
        let err = (h * (self.b * t - w)).norm();
        (t, err)
    }

    /// Largest k in [0, 1] for which `make(k)` is feasible on the rows of `mask` (bisection),
    /// with its solution. Returns `None` when not even k = 0 is feasible.
    fn best_scale(&self, (hard, soft): (&[f64; 6], &[f64; 6]), make: impl Fn(f64) -> Vector6<f64>) -> Option<(f64, Vector6<f64>)> {
        let (t1, e1) = self.redistribute(hard, soft, make(1.0));
        if e1 < FEASIBLE {
            return Some((1.0, t1));
        }
        let (t0, e0) = self.redistribute(hard, soft, make(0.0));
        if e0 >= FEASIBLE {
            return None;
        }
        let (mut lo, mut hi, mut best) = (0.0, 1.0, t0);
        for _ in 0..12 {
            let mid = 0.5 * (lo + hi);
            let (t, e) = self.redistribute(hard, soft, make(mid));
            if e < FEASIBLE {
                lo = mid;
                best = t;
            } else {
                hi = mid;
            }
        }
        Some((lo, best))
    }

    /// Priorities: collective thrust, then roll/pitch, then yaw, then lateral force.
    pub fn allocate(&self, wrench: Wrench) -> Allocation {
        let w = wrench.rows();
        let fz = w[2].clamp(0.0, self.fz_max);
        let with = |fx: f64, fy: f64, tx: f64, ty: f64, tz: f64| Vector6::new(fx, fy, fz, tx, ty, tz);
        let exact = (&ALL, &NONE);
        let loose = (&NO_LATERAL, &LATERAL);
        let (lateral_scale, rp_scale, yaw_scale, t) =
            if let Some((k, t)) = self.best_scale(exact, |k| with(w[0] * k, w[1] * k, w[3], w[4], w[5])) {
                (k, 1.0, 1.0, t)
            } else if let Some((yaw, t)) = self.best_scale(exact, |k| with(0.0, 0.0, w[3], w[4], w[5] * k)) {
                (0.0, 1.0, yaw, t)
            } else if let Some((yaw, t)) = self.best_scale(loose, |k| with(0.0, 0.0, w[3], w[4], w[5] * k)) {
                (0.0, 1.0, yaw, t)
            } else {
                // Not even zero yaw torque fits with roll and pitch (a failure that is not
                // tolerated, or a tolerated one near full thrust): yaw goes before roll and
                // pitch. Yaw is only steered towards its request; the module may spin.
                let spin = (&THRUST_RP, &LATERAL_YAW);
                let rp = self.best_scale(spin, |k| with(0.0, 0.0, w[3] * k, w[4] * k, w[5]));
                // `fz_max` guarantees that zero roll and pitch torque is feasible here.
                let (rp, t) = rp.unwrap_or_else(|| (0.0, self.redistribute(&THRUST_RP, &LATERAL_YAW, with(0.0, 0.0, 0.0, 0.0, 0.0)).0));
                (0.0, rp, 0.0, t)
            };
        let mut thrusts = [0.0; 6];
        for i in 0..6 {
            thrusts[i] = if self.failed[i] { 0.0 } else { t[i] };
        }
        let delivered = (self.b * Vector6::from_column_slice(&thrusts))[2];
        // Saturated whenever the delivered thrust differs from the request, short or over.
        Allocation { thrusts, lateral_scale, rp_scale, yaw_scale, thrust_saturated: (delivered - w[2]).abs() > 1e-6 }
    }

    /// Wrench produced by a set of rotor thrusts.
    pub fn wrench(&self, t: &Thrusts) -> Wrench {
        let w = self.b * Vector6::from_column_slice(t);
        Wrench { force: Vector3::new(w[0], w[1], w[2]), torque: Vector3::new(w[3], w[4], w[5]) }
    }

    /// Largest sideways force (N) the module can hold level in every direction at `fz` thrust
    /// and zero torque, sampled every 15°.
    pub fn lateral_authority(&self, fz: f64) -> f64 {
        (0..24)
            .map(|k| {
                let a = f64::from(k) * std::f64::consts::PI / 12.0;
                let d = Vector3::new(a.cos(), a.sin(), 0.0);
                let r = self.allocate(Wrench::new(d * 100.0 + Vector3::z() * fz, Vector3::zeros()));
                self.wrench(&r.thrusts).force.dot(&d).max(0.0)
            })
            .fold(f64::INFINITY, f64::min)
    }
}

#[cfg(test)]
mod tests;
