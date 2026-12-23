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
/// Radial play of the seated probe in its bore (m), assumed (the fit of the CAD draft, not
/// measured): an unlatched probe tilts this far over its length before it bears on the bore.
pub const PROBE_FLOAT: f64 = 0.0003;

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct DockLink {
    pub probe: ModuleId,
    pub probe_face: Face,
    pub receptacle: ModuleId,
    pub latched: bool,
    /// Lock destroyed (overload or injected failure): it never latches again.
    pub broken: bool,
    /// The lock just slipped open under tension; it re-latches only after the faces unseat and seat again.
    #[serde(default)]
    pub slipped: bool,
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
    /// Damping of a latched pair (from the joint's damping ratio, not floored like the cone's).
    pub c_t_lock: f64,
    pub c_r_lock: f64,
    pub latch_retention: f64,
    /// Damping ratio of the latched joint.
    pub zeta: f64,
    pub capture_radius: f64,
    /// tan of the cone half angle: lateral clearance gained per metre of withdrawal.
    pub cone_tan: f64,
    /// Ejector: pushes an unlatched probe out while its owner's bolt is retracted (N, m).
    pub ejector_force: f64,
    pub ejector_stroke: f64,
    pub flat_to_flat: f64,
    pub dock_gap: f64,
}

/// Geometry of a face pair, world frame. The two anchors are body-fixed points at the middle of
/// the nominal gap: on the probe face of `a` and on the receptacle face of `b`. Measuring the
/// offset between body-fixed anchors (not between body centres) keeps the link force
/// conservative when the bodies rotate.
pub struct FacePair {
    pub gap: f64,
    pub lateral: Vector3<f64>,
    pub angle: f64,
    pub anchor_a: Vector3<f64>,
    pub anchor_b: Vector3<f64>,
    pub normal: Vector3<f64>,
}

pub fn face_geometry(a: &BodyState, face: Face, b: &BodyState, s: &DockStiffness) -> FacePair {
    let (nx, ny) = face.normal();
    let n_local = Vector3::new(nx, ny, 0.0);
    let half = (s.flat_to_flat + s.dock_gap) / 2.0;
    let n = a.rotation * n_local;
    let anchor_a = a.position + n * half;
    let anchor_b = b.position - b.rotation * n_local * half;
    let e = anchor_b - anchor_a;
    let rel = a.rotation.inverse() * b.rotation;
    FacePair { gap: s.dock_gap + e.dot(&n), lateral: e - n * e.dot(&n), angle: rel.angle(), anchor_a, anchor_b, normal: n }
}

/// Is a free pair close enough for the cone to engage?
pub fn can_engage(a: &BodyState, face: Face, b: &BodyState, s: &DockStiffness) -> bool {
    let g = face_geometry(a, face, b, s);
    let (gap, lateral, angle) = (g.gap, g.lateral, g.angle);
    gap < PROBE_LENGTH && gap > -0.01 && lateral.norm() < s.capture_radius * 1.5 && angle < 0.15
}

/// Forces of one link for this step. Updates the link's measurements.
pub fn link_forces(link: &mut DockLink, a: &BodyState, b: &BodyState, s: &DockStiffness, plunger_forward: bool) -> LinkForce {
    let g = face_geometry(a, link.probe_face, b, s);
    let (gap, lateral, angle, n) = (g.gap, g.lateral, g.angle, g.normal);
    link.gap = gap;
    link.lateral = lateral.norm();
    link.angle = angle;

    let seated = (gap - s.dock_gap).abs() < SEAT_TOLERANCE && link.lateral < SEAT_LATERAL;
    if link.slipped && !seated {
        link.slipped = false;
    }
    if !link.latched && !link.broken && !link.slipped && seated && plunger_forward {
        link.latched = true;
    }
    if link.latched && !plunger_forward {
        link.latched = false;
    }

    let dv = b.point_velocity(&g.anchor_b) - a.point_velocity(&g.anchor_a);
    let dw = b.angular_velocity - a.angular_velocity;
    let rot_err = {
        let rel = b.rotation * a.rotation.inverse();
        rel.scaled_axis()
    };
    let axial_err = gap - s.dock_gap;
    // A latched link is the compliant lock: a 6-DoF spring-damper between the face anchors
    // (translational and rotational stiffness and damping from `hx500.yaml`). It carries tension.
    let (force, torque) = if link.latched {
        let e = n * axial_err + lateral;
        (e * s.k_t + dv * s.c_t_lock, rot_err * s.k_r + dw * s.c_r_lock)
    } else {
        // Cone guidance: lateral and angular centring, axial contact in compression only. The
        // cone wall is only touched beyond the clearance that withdrawal has opened, so a module
        // held by two probes at 60° can still back out along their bisector.
        let k = CONE_RATIO;
        let clearance = PROBE_FLOAT + (gap - s.dock_gap).max(0.0) * s.cone_tan;
        let lat = lateral.norm();
        let pressed = if lat > clearance { lateral * ((lat - clearance) / lat) } else { Vector3::zeros() };
        // Damping acts only through wall contact, so a probe sliding freely in its clearance
        // does not drag the neighbour along.
        let mut f = Vector3::zeros();
        if lat > clearance {
            let dir = lateral / lat;
            f += pressed * (s.k_t * k) + dir * (dv.dot(&dir) * s.c_t * k.sqrt());
        }
        if axial_err < 0.0 {
            f += n * (axial_err * s.k_t + dv.dot(&n).min(0.0) * s.c_t);
        }
        if !plunger_forward && axial_err < s.ejector_stroke {
            // The ejector pushes the probe (body a) out of the receptacle, fading over its stroke.
            f -= n * (s.ejector_force * (1.0 - axial_err.max(0.0) / s.ejector_stroke));
        }
        // The probe resists tilting in proportion to how deep it still sits in the cone, and
        // only beyond the angular play of the probe in its bore, which grows as the cone
        // opens: a module that backs out has to tilt to fly, and must not tilt its neighbour.
        let depth = (1.0 - (gap - s.dock_gap).max(0.0) / PROBE_LENGTH).clamp(0.0, 1.0);
        let play = (PROBE_FLOAT + (gap - s.dock_gap).max(0.0) * s.cone_tan) / PROBE_LENGTH;
        let tilt = rot_err.norm();
        let torque = if tilt > play {
            let dir = rot_err / tilt;
            dir * ((tilt - play) * s.k_r * k) + dir * (dw.dot(&dir) * s.c_r * k.sqrt())
        } else {
            Vector3::zeros()
        };
        (f, torque * depth)
    };
    link.force = force;
    link.moment = torque;
    LinkForce { force, at_a: g.anchor_a, at_b: g.anchor_b, torque }
}

/// Force on the probe body at `at_a` and pure torque on it; the receptacle body receives the
/// opposite force at `at_b` and the opposite torque.
pub struct LinkForce {
    pub force: Vector3<f64>,
    pub at_a: Vector3<f64>,
    pub at_b: Vector3<f64>,
    pub torque: Vector3<f64>,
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
            c_t_lock: 140.0,
            c_r_lock: 2.0,
            latch_retention: 400.0,
            zeta: 0.7,
            capture_radius: 0.012,
            cone_tan: 30f64.to_radians().tan(),
            ejector_force: 8.0,
            ejector_stroke: 0.006,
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
            slipped: false,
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
        let LinkForce { force: f, torque: t, .. } = link_forces(&mut l, &a, &b, &s, true);
        assert!((l.gap - 0.004).abs() < 1e-12);
        assert!(l.latched);
        assert!(f.norm() < 1e-9 && t.norm() < 1e-9);
    }

    #[test]
    fn a_latched_link_resists_tilt_and_tension_with_the_specified_stiffness() {
        let s = stiff();
        let (a, b) = (at(0.0, 0.0), at(0.504, 0.0));
        let mut l = link();
        link_forces(&mut l, &a, &b, &s, true);
        assert!(l.latched);
        // Neighbour rolled 0.05 rad about the shared face's axis: torque k_r · θ, not less.
        let mut tilted = b;
        tilted.rotation = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), 0.05);
        let t = link_forces(&mut l, &a, &tilted, &s, true).torque;
        assert!((t.x - s.k_r * 0.05).abs() < 1e-6 * s.k_r, "{t:?}");
        // Pulled 1 mm apart: tension k_t · 1 mm on the probe, towards the neighbour.
        let f = link_forces(&mut l, &a, &at(0.505, 0.0), &s, true).force;
        assert!((f.x - s.k_t * 0.001).abs() < 1e-6 * s.k_t, "{f:?}");
    }

    #[test]
    fn cone_centres_laterally_and_pushes_apart_only_in_compression() {
        let s = stiff();
        let a = at(0.0, 0.0);
        let mut l = link();
        let f = link_forces(&mut l, &a, &at(0.51, 0.005), &s, true).force;
        assert!(!l.latched, "not seated");
        assert!(f.y > 0.0, "pulls probe towards the receptacle axis");
        assert!(f.x.abs() < 1e-9, "no axial tension before latching");
        let f = link_forces(&mut l, &a, &at(0.502, 0.0), &s, false).force;
        assert!(f.x < 0.0 && !l.latched, "faces pressed together push the probe module back");
    }

    #[test]
    fn the_ejector_pushes_an_unlocked_probe_out_over_its_stroke_only() {
        let s = stiff();
        let a = at(0.0, 0.0);
        let mut l = link();
        // Seated, bolt retracted: the ejector pushes the probe module away (−x) with its force.
        let f = link_forces(&mut l, &a, &at(0.504, 0.0), &s, false).force;
        assert!(!l.latched);
        assert!((f.x + s.ejector_force).abs() < 1e-9, "{f:?}");
        // Half the stroke out: half the force; beyond it nothing.
        let f = link_forces(&mut l, &a, &at(0.504 + s.ejector_stroke / 2.0, 0.0), &s, false).force;
        assert!((f.x + s.ejector_force / 2.0).abs() < 1e-9, "{f:?}");
        let f = link_forces(&mut l, &a, &at(0.504 + s.ejector_stroke + 0.001, 0.0), &s, false).force;
        assert!(f.x.abs() < 1e-9, "{f:?}");
        // Bolt forward (capturing): no ejector, the probe is free to seat.
        let mut l = link();
        l.slipped = true; // keep it from latching in this check
        let f = link_forces(&mut l, &a, &at(0.506, 0.0), &s, true).force;
        assert!(f.x.abs() < 1e-9, "{f:?}");
    }

    #[test]
    fn an_unlatched_probe_tilts_freely_within_its_play() {
        let s = stiff();
        let a = at(0.0, 0.0);
        let mut l = link();
        let mut b = at(0.504, 0.0);
        // Seated: the play is PROBE_FLOAT over the probe length (0.86°).
        let play = PROBE_FLOAT / PROBE_LENGTH;
        b.rotation = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), 0.8 * play);
        assert!(link_forces(&mut l, &a, &b, &s, false).torque.norm() < 1e-12);
        b.rotation = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), 2.0 * play);
        let t = link_forces(&mut l, &a, &b, &s, false).torque;
        assert!(t.norm() > 0.0 && t.norm() < s.k_r * 2.0 * play, "only the part beyond the play: {t:?}");
    }

    #[test]
    fn an_injected_broken_lock_never_latches_again() {
        let s = stiff();
        let mut l = DockLink { broken: true, ..link() };
        link_forces(&mut l, &at(0.0, 0.0), &at(0.504, 0.0), &s, true);
        assert!(!l.latched);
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
