//! Dock physics between a probe face (faces 0, 2, 4) and the receptacle face of a neighbour.
//!
//! Mechanism modelled (see `documentation/mechanical/docking_concepts.md`): a tapered probe with
//! a spring-forward ball-lock plunger enters a conical receptacle. While inserted, the cone
//! pushes the pair into alignment (lateral and angular springs, no tension). When the probe is
//! seated and the probe owner's plunger is forward, the balls snap into the groove: the pair is
//! then joined by a compliant 6-DoF spring (stiffness/damping from `hx500.yaml`) that also
//! carries tension. Tension above the latch retention force shears the lock (joint failure).
//! The plunger is retracted only by the probe owner's actuator.

use hexa_core::{Face, ModuleId};
use nalgebra::{UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};

/// Probe length beyond the face plane (m): the cone engages within this gap.
pub const PROBE_LENGTH: f64 = 0.020;
/// Seated: gap within this tolerance of nominal and lateral error below `SEAT_LATERAL`.
pub const SEAT_TOLERANCE: f64 = 0.0008;
pub const SEAT_LATERAL: f64 = 0.002;
/// Plunger travel time (s) for the servo-driven release.
pub const LATCH_TRAVEL_TIME: f64 = 0.15;
/// Stiffness of the cone guidance relative to the locked stiffness.
const CONE_RATIO: f64 = 0.15;

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct DockLink {
    pub probe: ModuleId,
    pub probe_face: Face,
    pub receptacle: ModuleId,
    pub latched: bool,
    /// Lock destroyed (overload or injected failure): it never latches again.
    pub broken: bool,
    pub gap: f64,
    pub lateral: f64,
    pub angle: f64,
    /// Force on the probe module from the receptacle module, world frame (N).
    pub force: Vector3<f64>,
    pub moment: Vector3<f64>,
}

/// Kinematic state of one body as seen by the dock model.
#[derive(Clone, Copy, Debug)]
pub struct BodyState {
    pub position: Vector3<f64>,
    pub rotation: UnitQuaternion<f64>,
    pub velocity: Vector3<f64>,
    pub angular_velocity: Vector3<f64>,
}

impl BodyState {
    pub fn point_velocity(&self, p: &Vector3<f64>) -> Vector3<f64> {
        self.velocity + self.angular_velocity.cross(&(p - self.position))
    }
}

#[derive(Clone, Copy, Debug)]
pub struct DockStiffness {
    pub k_t: f64,
    pub k_r: f64,
    pub c_t: f64,
    pub c_r: f64,
    pub latch_retention: f64,
    pub capture_radius: f64,
    pub flat_to_flat: f64,
    pub dock_gap: f64,
}

/// Geometry of a face pair: (gap, lateral offset vector, angle, contact point, normal), world frame.
pub fn face_geometry(a: &BodyState, face: Face, b: &BodyState, s: &DockStiffness) -> (f64, Vector3<f64>, f64, Vector3<f64>, Vector3<f64>) {
    let (nx, ny) = face.normal();
    let n = a.rotation * Vector3::new(nx, ny, 0.0);
    let pitch = s.flat_to_flat + s.dock_gap;
    let e = (b.position - a.position) - n * pitch;
    let gap = s.dock_gap + e.dot(&n);
    let lateral = e - n * e.dot(&n);
    let rel = a.rotation.inverse() * b.rotation;
    let angle = rel.angle();
    let contact = a.position + n * (s.flat_to_flat / 2.0 + gap / 2.0);
    (gap, lateral, angle, contact, n)
}

/// Is a free pair close enough for the cone to engage?
pub fn can_engage(a: &BodyState, face: Face, b: &BodyState, s: &DockStiffness) -> bool {
    let (gap, lateral, angle, _, _) = face_geometry(a, face, b, s);
    gap < PROBE_LENGTH && gap > -0.01 && lateral.norm() < s.capture_radius * 1.5 && angle < 0.15
}

/// Forces of one link for this step: returns (force on probe body, application point, torque on
/// probe body). The receptacle body receives the opposite. Updates the link's measurements.
pub fn link_forces(
    link: &mut DockLink,
    a: &BodyState,
    b: &BodyState,
    s: &DockStiffness,
    plunger_forward: bool,
) -> (Vector3<f64>, Vector3<f64>, Vector3<f64>) {
    let (gap, lateral, angle, contact, n) = face_geometry(a, link.probe_face, b, s);
    link.gap = gap;
    link.lateral = lateral.norm();
    link.angle = angle;

    let seated = (gap - s.dock_gap).abs() < SEAT_TOLERANCE && link.lateral < SEAT_LATERAL;
    if !link.latched && !link.broken && seated && plunger_forward {
        link.latched = true;
    }
    if link.latched && !plunger_forward {
        link.latched = false;
    }

    let dv = b.point_velocity(&contact) - a.point_velocity(&contact);
    let dw = b.angular_velocity - a.angular_velocity;
    let rot_err = {
        let rel = b.rotation * a.rotation.inverse();
        rel.scaled_axis()
    };
    let axial_err = gap - s.dock_gap;
    let (mut force, torque) = if link.latched {
        let e = lateral + n * axial_err;
        let f = e * s.k_t + dv * s.c_t;
        (f, rot_err * s.k_r + dw * s.c_r)
    } else {
        // Cone guidance: lateral and angular centring, axial contact in compression only.
        let k = CONE_RATIO;
        let mut f = lateral * (s.k_t * k) + (dv - n * dv.dot(&n)) * (s.c_t * k.sqrt());
        if axial_err < 0.0 {
            f += n * (axial_err * s.k_t + dv.dot(&n).min(0.0) * s.c_t);
        }
        (f, rot_err * (s.k_r * k) + dw * (s.c_r * k.sqrt()))
    };
    // Tension beyond the retention force shears the lock.
    if link.latched && force.dot(&n) > s.latch_retention {
        link.latched = false;
        link.broken = true;
        force = Vector3::zeros();
    }
    link.force = force;
    link.moment = torque;
    (force, contact, torque)
}

/// Is the link finished (probe fully withdrawn)?
pub fn is_separated(link: &DockLink) -> bool {
    !link.latched && (link.gap > PROBE_LENGTH + 0.005 || link.lateral > 0.05)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn stiff() -> DockStiffness {
        DockStiffness {
            k_t: 2e5,
            k_r: 300.0,
            c_t: 140.0,
            c_r: 2.0,
            latch_retention: 400.0,
            capture_radius: 0.012,
            flat_to_flat: 0.5,
            dock_gap: 0.004,
        }
    }

    fn at(x: f64, y: f64) -> BodyState {
        BodyState {
            position: Vector3::new(x, y, 0.0),
            rotation: UnitQuaternion::identity(),
            velocity: Vector3::zeros(),
            angular_velocity: Vector3::zeros(),
        }
    }

    fn link() -> DockLink {
        DockLink {
            probe: ModuleId(0),
            probe_face: Face::new(0).unwrap(),
            receptacle: ModuleId(1),
            latched: false,
            broken: false,
            gap: 1.0,
            lateral: 0.0,
            angle: 0.0,
            force: Vector3::zeros(),
            moment: Vector3::zeros(),
        }
    }

    #[test]
    fn nominal_pose_has_nominal_gap_and_latches() {
        let s = stiff();
        let (a, b) = (at(0.0, 0.0), at(0.504, 0.0));
        let mut l = link();
        let (f, _, t) = link_forces(&mut l, &a, &b, &s, true);
        assert!((l.gap - 0.004).abs() < 1e-12);
        assert!(l.latched);
        assert!(f.norm() < 1e-9 && t.norm() < 1e-9);
    }

    #[test]
    fn cone_centres_laterally_and_pushes_apart_only_in_compression() {
        let s = stiff();
        let a = at(0.0, 0.0);
        let mut l = link();
        let (f, _, _) = link_forces(&mut l, &a, &at(0.51, 0.005), &s, true);
        assert!(!l.latched, "not seated");
        assert!(f.y > 0.0, "pulls probe towards the receptacle axis");
        assert!(f.x.abs() < 1e-9, "no axial tension before latching");
        let (f, _, _) = link_forces(&mut l, &a, &at(0.502, 0.0), &s, false);
        assert!(f.x < 0.0 && !l.latched, "faces pressed together push the probe module back");
    }

    #[test]
    fn tension_over_retention_breaks_the_lock() {
        let s = stiff();
        let a = at(0.0, 0.0);
        let mut l = link();
        link_forces(&mut l, &a, &at(0.504, 0.0), &s, true);
        assert!(l.latched);
        link_forces(&mut l, &a, &at(0.504 + 0.0025, 0.0), &s, true); // 500 N tension
        assert!(l.broken && !l.latched);
        link_forces(&mut l, &a, &at(0.504, 0.0), &s, true);
        assert!(!l.latched, "a broken lock never latches again");
    }

    #[test]
    fn retracting_the_plunger_unlatches() {
        let s = stiff();
        let mut l = link();
        link_forces(&mut l, &at(0.0, 0.0), &at(0.504, 0.0), &s, true);
        link_forces(&mut l, &at(0.0, 0.0), &at(0.504, 0.0), &s, false);
        assert!(!l.latched && !l.broken);
    }
}
