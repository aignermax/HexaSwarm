//! Flight paths around the formation: staging points outside a slot, the side transit lane,
//! and a carrot that moves along a polyline at a set speed.

use std::collections::BTreeSet;

use hexa_core::road::RoadFrame;
use hexa_core::{Axial, Face};
use nalgebra::{Vector2, Vector3};

/// Unit vector (lattice plane) pointing out of `slot` through its unoccupied neighbours;
/// `fallback` when that is ambiguous (no or symmetric neighbours).
pub fn outward(slot: Axial, occupied: &BTreeSet<Axial>, fallback: Vector2<f64>) -> Vector2<f64> {
    let mut v = Vector2::zeros();
    for f in Face::ALL {
        if !occupied.contains(&slot.neighbor(f)) {
            let (x, y) = f.normal();
            v += Vector2::new(x, y);
        }
    }
    if v.norm() < 1e-6 { fallback } else { v.normalize() }
}

/// World direction (unit, horizontal) that backs a module straight out of the probes on
/// `faces`: against the sum of their normals. `None` without faces or when they cancel.
pub fn withdraw_direction(frame: &RoadFrame, faces: &BTreeSet<Face>) -> Option<Vector3<f64>> {
    let v: Vector2<f64> = faces
        .iter()
        .map(|f| {
            let (x, y) = f.normal();
            -Vector2::new(x, y)
        })
        .sum();
    (v.norm() > 1e-6).then(|| frame.local_to_world(v.normalize()) - frame.local_to_world(Vector2::zeros()))
}

/// Point `distance` outside the slot, at road altitude.
pub fn staging(frame: &RoadFrame, slot: Axial, occupied: &BTreeSet<Axial>, fallback: Vector2<f64>, distance: f64) -> Vector3<f64> {
    let (x, y) = slot.to_xy(frame.pitch);
    frame.local_to_world(Vector2::new(x, y) + outward(slot, occupied, fallback) * distance)
}

/// Side lane: a line parallel to lattice x at local `y = lane_y`.
pub fn lane_point(frame: &RoadFrame, x_local: f64, lane_y: f64) -> Vector3<f64> {
    frame.local_to_world(Vector2::new(x_local, lane_y))
}

/// Carrot following a polyline at constant speed.
#[derive(Clone, Debug)]
pub struct Carrot {
    points: Vec<Vector3<f64>>,
    segment: usize,
    pos: Vector3<f64>,
    pub speed: f64,
}

impl Carrot {
    pub fn new(start: Vector3<f64>, mut waypoints: Vec<Vector3<f64>>, speed: f64) -> Self {
        waypoints.insert(0, start);
        Self { points: waypoints, segment: 0, pos: start, speed }
    }

    pub fn position(&self) -> Vector3<f64> {
        self.pos
    }

    pub fn finished(&self) -> bool {
        self.segment + 1 >= self.points.len()
    }

    /// Advances and returns (position, velocity feed-forward).
    pub fn advance(&mut self, dt: f64) -> (Vector3<f64>, Vector3<f64>) {
        let mut step = self.speed * dt;
        let mut vel = Vector3::zeros();
        while step > 0.0 && !self.finished() {
            let target = self.points[self.segment + 1];
            let d = target - self.pos;
            let len = d.norm();
            if len <= step {
                self.pos = target;
                step -= len;
                self.segment += 1;
            } else {
                self.pos += d / len * step;
                vel = d / len * self.speed;
                step = 0.0;
            }
        }
        (self.pos, vel)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn outward_points_away_from_the_structure() {
        let occ: BTreeSet<Axial> = [Axial::new(1, 0), Axial::new(0, 1), Axial::new(1, -1)].into();
        let o = outward(Axial::new(0, 0), &occ, Vector2::new(0.0, 1.0));
        assert!(o.x < -0.5, "{o:?}");
    }

    #[test]
    fn carrot_reaches_the_end_in_time() {
        let mut c = Carrot::new(Vector3::zeros(), vec![Vector3::new(1.0, 0.0, 0.0), Vector3::new(1.0, 1.0, 0.0)], 0.5);
        for _ in 0..39 {
            c.advance(0.1);
        }
        assert!(!c.finished());
        c.advance(0.11);
        assert!(c.finished());
        assert!((c.position() - Vector3::new(1.0, 1.0, 0.0)).norm() < 1e-9);
    }

    #[test]
    fn withdrawal_runs_against_the_bisector_of_the_engaged_probes() {
        let frame = RoadFrame { origin: Vector3::new(1.0, 2.0, 0.6), yaw: 0.3, pitch: 0.504 };
        let faces: BTreeSet<Face> = [Face::new(0).unwrap(), Face::new(5).unwrap()].into();
        let d = withdraw_direction(&frame, &faces).unwrap();
        // Faces at 0° and −60°: straight out is 150°, turned by the road heading.
        let a = 150f64.to_radians() + 0.3;
        assert!((d - Vector3::new(a.cos(), a.sin(), 0.0)).norm() < 1e-9, "{d:?}");
        let opposite: BTreeSet<Face> = [Face::new(0).unwrap(), Face::new(3).unwrap()].into();
        assert!(withdraw_direction(&frame, &opposite).is_none());
        assert!(withdraw_direction(&frame, &BTreeSet::new()).is_none());
    }
}
