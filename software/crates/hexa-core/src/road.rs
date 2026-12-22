//! The flying road: a strip of lattice cells along a centreline, cut into sections by station
//! (arc length). The swarm keeps a window of sections occupied around the vehicle.

use std::collections::BTreeMap;

use nalgebra::{Vector2, Vector3};
use serde::{Deserialize, Serialize};

use crate::hex::Axial;

/// Placement of the road lattice in the world (ENU, metres).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct RoadFrame {
    /// World position of lattice cell (0,0) at body-origin height.
    pub origin: Vector3<f64>,
    /// Rotation of the lattice about world z (rad).
    pub yaw: f64,
    /// Lattice pitch: centre-to-centre distance of docked modules (m).
    pub pitch: f64,
}

impl RoadFrame {
    pub fn local_to_world(&self, p: Vector2<f64>) -> Vector3<f64> {
        let (s, c) = self.yaw.sin_cos();
        self.origin + Vector3::new(c * p.x - s * p.y, s * p.x + c * p.y, 0.0)
    }

    pub fn world_to_local(&self, w: &Vector3<f64>) -> Vector2<f64> {
        let d = w - self.origin;
        let (s, c) = self.yaw.sin_cos();
        Vector2::new(c * d.x + s * d.y, -s * d.x + c * d.y)
    }

    pub fn slot_world(&self, slot: Axial) -> Vector3<f64> {
        let (x, y) = slot.to_xy(self.pitch);
        self.local_to_world(Vector2::new(x, y))
    }

    pub fn cell_at(&self, w: &Vector3<f64>) -> Axial {
        let l = self.world_to_local(w);
        Axial::from_xy(l.x, l.y, self.pitch)
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Section {
    pub index: i32,
    /// Station of the section start along the centreline (m).
    pub station: f64,
    pub cells: Vec<Axial>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RoadLayout {
    /// Centreline in lattice-plane coordinates (m).
    pub centerline: Vec<Vector2<f64>>,
    pub half_width: f64,
    pub pitch: f64,
    pub sections: Vec<Section>,
}

impl RoadLayout {
    /// Road following `centerline`; every cell whose centre lies within `half_width` belongs to it.
    pub fn from_polyline(centerline: Vec<Vector2<f64>>, half_width: f64, pitch: f64) -> Self {
        assert!(centerline.len() >= 2, "centreline needs two points");
        let margin = half_width + pitch;
        let (mut lo, mut hi) = (Vector2::repeat(f64::MAX), Vector2::repeat(f64::MIN));
        for p in &centerline {
            lo = lo.inf(p);
            hi = hi.sup(p);
        }
        let r_lo = ((lo.y - margin) / (pitch * 0.866)).floor() as i32 - 1;
        let r_hi = ((hi.y + margin) / (pitch * 0.866)).ceil() as i32 + 1;
        let mut by_section: BTreeMap<i32, Vec<Axial>> = BTreeMap::new();
        for r in r_lo..=r_hi {
            let q_lo = ((lo.x - margin) / pitch - 0.5 * f64::from(r)).floor() as i32 - 1;
            let q_hi = ((hi.x + margin) / pitch - 0.5 * f64::from(r)).ceil() as i32 + 1;
            for q in q_lo..=q_hi {
                let cell = Axial::new(q, r);
                let (x, y) = cell.to_xy(pitch);
                let (station, dist) = project(&centerline, Vector2::new(x, y));
                if dist <= half_width {
                    by_section.entry((station / pitch).floor() as i32).or_default().push(cell);
                }
            }
        }
        let sections = by_section
            .into_iter()
            .map(|(index, mut cells)| {
                cells.sort();
                Section { index, station: f64::from(index) * pitch, cells }
            })
            .collect();
        Self { centerline, half_width, pitch, sections }
    }

    /// Straight road along lattice +x, starting at the origin cell, `length` metres long, two rows wide.
    pub fn straight(length: f64, pitch: f64) -> Self {
        let y = pitch * 3f64.sqrt() / 4.0; // midway between rows r=0 and r=1
        Self::from_polyline(vec![Vector2::new(0.0, y), Vector2::new(length, y)], 0.45 * pitch, pitch)
    }

    pub fn length(&self) -> f64 {
        self.centerline.windows(2).map(|w| (w[1] - w[0]).norm()).sum()
    }

    /// Station (arc length) of the projection of a lattice-plane point onto the centreline.
    pub fn station_of(&self, p: Vector2<f64>) -> f64 {
        project(&self.centerline, p).0
    }

    /// Point on the centreline at station `s` and the unit tangent there.
    pub fn point_at(&self, s: f64) -> (Vector2<f64>, Vector2<f64>) {
        let last = self.centerline.len() - 2;
        let mut acc = 0.0;
        for (i, w) in self.centerline.windows(2).enumerate() {
            let seg = w[1] - w[0];
            let len = seg.norm();
            if s <= acc + len || i == last {
                let t = ((s - acc) / len).clamp(0.0, 1.0);
                return (w[0] + seg * t, seg / len);
            }
            acc += len;
        }
        unreachable!("centreline has at least one segment")
    }

    /// Sections whose start station lies in `[from, to]`.
    pub fn sections_between(&self, from: f64, to: f64) -> impl Iterator<Item = &Section> {
        let p = self.pitch;
        self.sections.iter().filter(move |s| s.station + p > from && s.station <= to)
    }

    /// Station of a cell (projection of its centre).
    pub fn station_of_cell(&self, cell: Axial) -> f64 {
        let (x, y) = cell.to_xy(self.pitch);
        self.station_of(Vector2::new(x, y))
    }

    pub fn contains(&self, cell: Axial) -> bool {
        self.sections.iter().any(|s| s.cells.contains(&cell))
    }
}

/// (station, distance) of the closest point on the polyline.
fn project(line: &[Vector2<f64>], p: Vector2<f64>) -> (f64, f64) {
    let mut best = (0.0, f64::MAX);
    let mut acc = 0.0;
    for w in line.windows(2) {
        let seg = w[1] - w[0];
        let len2 = seg.norm_squared();
        let t = ((p - w[0]).dot(&seg) / len2).clamp(0.0, 1.0);
        let d = (w[0] + seg * t - p).norm();
        if d < best.1 {
            best = (acc + t * len2.sqrt(), d);
        }
        acc += len2.sqrt();
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeSet;

    fn connected(cells: &BTreeSet<Axial>) -> bool {
        let Some(&start) = cells.iter().next() else { return true };
        let mut seen = BTreeSet::from([start]);
        let mut stack = vec![start];
        while let Some(c) = stack.pop() {
            for (_, n) in c.neighbors() {
                if cells.contains(&n) && seen.insert(n) {
                    stack.push(n);
                }
            }
        }
        seen.len() == cells.len()
    }

    #[test]
    fn straight_road_has_two_cells_per_section_and_is_connected() {
        let road = RoadLayout::straight(5.0, 0.504);
        assert!(road.sections.len() >= 9);
        for s in &road.sections[1..road.sections.len() - 1] {
            assert_eq!(s.cells.len(), 2, "section {}", s.index);
        }
        let all: BTreeSet<Axial> = road.sections.iter().flat_map(|s| s.cells.iter().copied()).collect();
        assert!(connected(&all));
    }

    #[test]
    fn curved_road_stays_connected_in_every_window() {
        let pitch = 0.504;
        let pts: Vec<Vector2<f64>> = (0..=20)
            .map(|i| {
                let a = f64::from(i) / 20.0 * std::f64::consts::FRAC_PI_2;
                Vector2::new(3.0 * a.sin(), 3.0 * (1.0 - a.cos()))
            })
            .collect();
        let road = RoadLayout::from_polyline(pts, 0.55 * pitch, pitch);
        for w in road.sections.windows(4) {
            let cells: BTreeSet<Axial> = w.iter().flat_map(|s| s.cells.iter().copied()).collect();
            assert!(connected(&cells), "window at section {}", w[0].index);
        }
    }

    #[test]
    fn frame_round_trip() {
        let f = RoadFrame { origin: Vector3::new(1.0, -2.0, 3.0), yaw: 0.7, pitch: 0.5 };
        let cell = Axial::new(3, -1);
        assert_eq!(f.cell_at(&f.slot_world(cell)), cell);
        assert!((f.slot_world(Axial::ORIGIN) - f.origin).norm() < 1e-12);
    }
}
