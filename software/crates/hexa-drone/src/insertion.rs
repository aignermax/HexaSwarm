//! Final approach into a slot, the step that docks a module to its neighbours.
//!
//! 1. Align: hover at a standoff in front of the pocket. Correct position and yaw from the
//!    fiducial observations of the neighbours' faces until every target face is within half
//!    the cone's capture radius.
//! 2. Insert: move straight in at low speed, following the pocket slowly, so the module never
//!    chases a structure it is pushing. While the measured misalignment is above
//!    `HOLD_FACTOR` × `lateral_ready` and the cones have not met yet, the stroke pauses: a gust
//!    that moves the pocket by a centimetre is corrected before contact, not captured by the
//!    cone. Stop when every target face is load-bearing.
//! 3. Back off and retry when insertion does not complete in time.

use std::collections::BTreeSet;

use hexa_core::Face;
use hexa_hal::NavState;
use nalgebra::Vector3;

use crate::faces::FaceView;

/// Time constant (s) with which the pocket estimate follows the structure during the stroke.
const INSERT_TRACKING: f64 = 0.5;
/// Misalignment, as a multiple of `lateral_ready`, above which the stroke pauses before contact.
const HOLD_FACTOR: f64 = 1.5;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct InsertionConfig {
    pub standoff: f64,
    pub insert_speed: f64,
    /// Depth pressed beyond the nominal seat so the cones close the last gap (m).
    pub press: f64,
    pub lateral_ready: f64,
    pub yaw_ready: f64,
    pub insert_timeout: f64,
    pub max_retries: u32,
}

impl Default for InsertionConfig {
    fn default() -> Self {
        Self {
            standoff: 0.05,
            insert_speed: 0.02,
            press: 0.002,
            lateral_ready: 0.006,
            yaw_ready: 0.035,
            insert_timeout: 8.0,
            max_retries: 3,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Phase {
    Align { settled: f64 },
    Insert { depth: f64, time: f64 },
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Outcome {
    Continue,
    Seated,
    Failed,
}

/// What the controller needs to know about the pocket.
pub struct Pocket<'a> {
    pub slot_world: Vector3<f64>,
    /// Unit vector out of the pocket (world, horizontal).
    pub out: Vector3<f64>,
    pub targets: &'a BTreeSet<Face>,
    pub dock_gap: f64,
    pub all_bearing: bool,
}

#[derive(Clone, Debug)]
pub struct Insertion {
    pub cfg: InsertionConfig,
    pub phase: Phase,
    /// Offset between where the neighbours say the slot is and the nominal slot.
    pub bias: Vector3<f64>,
    pub yaw_ref: f64,
    pub retries: u32,
    /// Low-passed worst lateral and yaw misalignment (relative measurements are noisy).
    pub misalignment: Option<(f64, f64)>,
    /// Per target face: partner and displacement still needed (world), for telemetry.
    pub last: Vec<(u8, u16, Vector3<f64>)>,
}

impl Insertion {
    pub fn new(cfg: InsertionConfig, yaw: f64) -> Self {
        Self {
            cfg,
            phase: Phase::Align { settled: 0.0 },
            bias: Vector3::zeros(),
            yaw_ref: yaw,
            retries: 0,
            misalignment: None,
            last: Vec::new(),
        }
    }

    /// Updates the slot correction from the target faces' observations. Returns the worst
    /// misalignment across the insertion axis, the worst yaw misalignment and the mean remaining
    /// insertion distance along the axis, or None when no target face is visible.
    fn observe(&mut self, nav: &NavState, views: &[FaceView; 6], pocket: &Pocket, alpha: f64) -> Option<(f64, f64, f64)> {
        let (mut sum, mut yaw_sum, mut dist_sum, mut n) = (Vector3::zeros(), 0.0, 0.0, 0.0);
        let (mut lat, mut yaw) = (0.0f64, 0.0f64);
        self.last.clear();
        for f in pocket.targets {
            let v = &views[f.index() as usize];
            let Some(o) = v.observation else { continue };
            let (nx, ny) = f.normal();
            // Displacement still needed to seat this face (world frame).
            let d = nav.attitude * (o.offset - Vector3::new(nx, ny, 0.0) * pocket.dock_gap);
            sum += nav.position + d - pocket.slot_world;
            self.last.push((f.index(), o.partner.0, d));
            yaw_sum += o.yaw_error;
            let along = d.dot(&pocket.out);
            dist_sum -= along;
            lat = lat.max((d - pocket.out * along).norm());
            yaw = yaw.max(o.yaw_error.abs());
            n += 1.0;
        }
        if n == 0.0 {
            return None;
        }
        self.bias += (sum / n - self.bias) * alpha;
        let my_yaw = nav.attitude.euler_angles().2;
        let target = my_yaw + yaw_sum / n;
        // Wrapped: near ±π the measured heading jumps by 2π.
        self.yaw_ref += wrap(target - self.yaw_ref) * alpha;
        Some((lat, yaw, dist_sum / n))
    }

    /// One control cycle: returns the position target, the yaw target and the outcome.
    pub fn step(&mut self, nav: &NavState, views: &[FaceView; 6], pocket: &Pocket, dt: f64) -> (Vector3<f64>, f64, Outcome) {
        let c = self.cfg;
        let base = pocket.slot_world + self.bias;
        if pocket.all_bearing {
            // Latched on every target face, whatever the phase: a structure drifting into the
            // module can complete the capture before the insertion stroke starts.
            return (base - pocket.out * c.press, self.yaw_ref, Outcome::Seated);
        }
        match self.phase {
            Phase::Align { settled } => {
                let target = pocket.slot_world + self.bias + pocket.out * c.standoff;
                let mut ready = false;
                if let Some((lat, yaw, dist)) = self.observe(nav, views, pocket, 0.08) {
                    let (fl, fy) = self.misalignment.unwrap_or((lat, yaw));
                    let (fl, fy) = (fl + (lat - fl) * 0.2, fy + (yaw - fy) * 0.2);
                    self.misalignment = Some((fl, fy));
                    // Standoff judged from the relative measurement, not from the absolute
                    // navigation solution (centimetre noise).
                    let at_standoff = (dist - c.standoff).abs() < 0.015;
                    ready = at_standoff && fl < c.lateral_ready && fy < c.yaw_ready;
                }
                let settled = if ready { settled + dt } else { (settled - dt).max(0.0) };
                self.phase = if settled > 0.5 { Phase::Insert { depth: 0.0, time: 0.0 } } else { Phase::Align { settled } };
                (target, self.yaw_ref, Outcome::Continue)
            }
            Phase::Insert { depth, time } => {
                // Keep following the pocket while pressing in: a floating structure moves by
                // centimetres in the seconds the stroke takes.
                if let Some((lat, yaw, _)) = self.observe(nav, views, pocket, (dt / INSERT_TRACKING).min(1.0)) {
                    let (fl, fy) = self.misalignment.unwrap_or((lat, yaw));
                    self.misalignment = Some((fl + (lat - fl) * 0.2, fy + (yaw - fy) * 0.2));
                }
                let base = pocket.slot_world + self.bias;
                let off = self.misalignment.is_some_and(|(fl, _)| fl > HOLD_FACTOR * c.lateral_ready);
                let speed = if off && depth < c.standoff { 0.0 } else { c.insert_speed };
                let depth = (depth + speed * dt).min(c.standoff + c.press);
                let time = time + dt;
                if time > c.insert_timeout {
                    self.retries += 1;
                    if self.retries > c.max_retries {
                        return (base + pocket.out * c.standoff, self.yaw_ref, Outcome::Failed);
                    }
                    self.phase = Phase::Align { settled: 0.0 };
                } else {
                    self.phase = Phase::Insert { depth, time };
                }
                (base + pocket.out * (c.standoff - depth), self.yaw_ref, Outcome::Continue)
            }
        }
    }
}

fn wrap(a: f64) -> f64 {
    (a + std::f64::consts::PI).rem_euclid(2.0 * std::f64::consts::PI) - std::f64::consts::PI
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::faces::FaceView;
    use hexa_core::ModuleId;
    use hexa_core::docking::FaceSensing;
    use hexa_hal::RelativeObservation;
    use nalgebra::UnitQuaternion;

    fn nav(p: Vector3<f64>) -> NavState {
        NavState {
            t_us: 0,
            position: p,
            velocity: Vector3::zeros(),
            attitude: UnitQuaternion::identity(),
            angular_rate: Vector3::zeros(),
            valid: true,
        }
    }

    /// One neighbour on face 3 (at -x); its face is `offset` away from ours.
    fn views(offset: Vector3<f64>) -> [FaceView; 6] {
        let mut v = [FaceView { sensing: FaceSensing::default(), observation: None }; 6];
        let n = Vector3::new(-1.0, 0.0, 0.0);
        let axial = offset.dot(&n);
        v[3] = FaceView {
            sensing: FaceSensing { partner_visible: true, gap: axial, lateral_error: (offset - n * axial).norm(), ..Default::default() },
            observation: Some(RelativeObservation {
                face: Face::new(3).unwrap(),
                partner: ModuleId(1),
                partner_face: Face::new(0).unwrap(),
                offset,
                yaw_error: 0.0,
                tilt_error: 0.0,
            }),
        };
        v
    }

    #[test]
    fn aligns_at_the_standoff_then_inserts_and_seats() {
        let targets: BTreeSet<Face> = [Face::new(3).unwrap()].into();
        let slot = Vector3::new(1.0, 0.0, 0.6);
        let mut pocket =
            Pocket { slot_world: slot, out: Vector3::new(1.0, 0.0, 0.0), targets: &targets, dock_gap: 0.004, all_bearing: false };
        let mut ins = Insertion::new(InsertionConfig::default(), 0.0);
        // The neighbour sits 1 cm further in +y than nominal: the module must shift by +1 cm.
        let mut p = slot + Vector3::new(0.05, 0.0, 0.0);
        let mut inserted = false;
        for _ in 0..2000 {
            let gap_vec = Vector3::new(-(p.x - slot.x) - 0.004, 0.01 - (p.y - slot.y), 0.0);
            let (target, _, out) = ins.step(&nav(p), &views(gap_vec), &pocket, 0.02);
            p += (target - p) * 0.3; // ideal position loop
            inserted |= matches!(ins.phase, Phase::Insert { .. });
            assert_ne!(out, Outcome::Failed);
            if out == Outcome::Seated {
                break;
            }
            if (p.x - slot.x).abs() < 0.001 {
                pocket.all_bearing = true;
            }
        }
        assert!(inserted, "went through the insert phase");
        assert!(pocket.all_bearing, "reached the seat");
        assert!((p.y - slot.y - 0.01).abs() < 0.002, "followed the neighbour laterally: {p:?}");
    }

    #[test]
    fn the_stroke_follows_a_pocket_that_moves_during_insertion() {
        let targets: BTreeSet<Face> = [Face::new(3).unwrap()].into();
        let slot = Vector3::new(1.0, 0.0, 0.6);
        let mut pocket =
            Pocket { slot_world: slot, out: Vector3::new(1.0, 0.0, 0.0), targets: &targets, dock_gap: 0.004, all_bearing: false };
        let mut ins = Insertion::new(InsertionConfig::default(), 0.0);
        let mut p = slot + Vector3::new(0.05, 0.0, 0.0);
        // The structure (and with it the pocket) drifts 3 cm sideways once the stroke starts.
        let mut drift = 0.0;
        for _ in 0..3000 {
            if matches!(ins.phase, Phase::Insert { .. }) {
                drift = (drift + 0.0002f64).min(0.03);
            }
            let gap_vec = Vector3::new(-(p.x - slot.x) - 0.004, drift - (p.y - slot.y), 0.0);
            let (target, _, out) = ins.step(&nav(p), &views(gap_vec), &pocket, 0.02);
            p += (target - p) * 0.3;
            assert_ne!(out, Outcome::Failed);
            if out == Outcome::Seated {
                break;
            }
            // The cone centres what arrives within its capture radius (12 mm).
            if (p.x - slot.x).abs() < 0.001 && (p.y - slot.y - drift).abs() < 0.008 {
                pocket.all_bearing = true;
            }
        }
        assert!(pocket.all_bearing, "seated in the moved pocket: {p:?}, drift {drift}");
        assert_eq!(ins.retries, 0, "seated on the first stroke, not after a fresh alignment");
    }

    #[test]
    fn the_stroke_pauses_while_a_gust_has_moved_the_pocket_out_of_reach() {
        let targets: BTreeSet<Face> = [Face::new(3).unwrap()].into();
        let slot = Vector3::new(1.0, 0.0, 0.6);
        let pocket = Pocket { slot_world: slot, out: Vector3::new(1.0, 0.0, 0.0), targets: &targets, dock_gap: 0.004, all_bearing: false };
        let mut ins = Insertion::new(InsertionConfig::default(), 0.0);
        ins.phase = Phase::Insert { depth: 0.01, time: 0.0 };
        ins.misalignment = Some((0.0, 0.0));
        // The module stands 15 mm beside the pocket (it has not caught up yet), 4 cm out.
        let p = slot + Vector3::new(0.04, -0.015, 0.0);
        for _ in 0..50 {
            ins.step(&nav(p), &views(Vector3::new(-0.044, 0.015, 0.0)), &pocket, 0.02);
        }
        let Phase::Insert { depth, .. } = ins.phase else { panic!("still inserting") };
        assert!(depth < 0.012, "the stroke waited for the module to catch up: depth {depth}");
        // Caught up: the stroke goes on.
        let p = slot + Vector3::new(0.04, 0.0, 0.0);
        for _ in 0..50 {
            ins.step(&nav(p), &views(Vector3::new(-0.044, 0.0, 0.0)), &pocket, 0.02);
        }
        let Phase::Insert { depth, .. } = ins.phase else { panic!("still inserting") };
        assert!(depth > 0.02, "inserting again: depth {depth}");
    }

    #[test]
    fn a_capture_during_alignment_seats_the_module() {
        // The structure drifted into the module while it was still aligning at the standoff:
        // every target face latched. The module must seat, not keep pulling to the standoff.
        let targets: BTreeSet<Face> = [Face::new(3).unwrap()].into();
        let slot = Vector3::new(1.0, 0.0, 0.6);
        let pocket = Pocket { slot_world: slot, out: Vector3::new(1.0, 0.0, 0.0), targets: &targets, dock_gap: 0.004, all_bearing: true };
        let mut ins = Insertion::new(InsertionConfig::default(), 0.0);
        assert!(matches!(ins.phase, Phase::Align { .. }));
        let (_, _, out) = ins.step(&nav(slot), &views(Vector3::new(-0.004, 0.0, 0.0)), &pocket, 0.02);
        assert_eq!(out, Outcome::Seated);
    }

    #[test]
    fn gives_up_after_the_retries() {
        let targets: BTreeSet<Face> = [Face::new(3).unwrap()].into();
        let slot = Vector3::new(1.0, 0.0, 0.6);
        let pocket = Pocket { slot_world: slot, out: Vector3::new(1.0, 0.0, 0.0), targets: &targets, dock_gap: 0.004, all_bearing: false };
        let cfg = InsertionConfig { insert_timeout: 1.0, max_retries: 1, ..Default::default() };
        let mut ins = Insertion::new(cfg, 0.0);
        let mut p = slot + Vector3::new(0.05, 0.0, 0.0);
        let mut failed = false;
        for _ in 0..3000 {
            let gap_vec = Vector3::new(-(p.x - slot.x) - 0.004, -(p.y - slot.y), 0.0);
            let (target, _, out) = ins.step(&nav(p), &views(gap_vec), &pocket, 0.02);
            p += (target - p) * 0.3;
            if out == Outcome::Failed {
                failed = true;
                break;
            }
        }
        assert!(failed && ins.retries == 2);
    }
}
