//! Hexagonal lattice in axial coordinates.
//!
//! Orientation (shared with CAD, see `engineering/cad`): face `i` of a module has its outward
//! normal at `60°·i` from +x, so faces 0 and 3 point along ±x and vertices lie at `30° + 60°·i`.
//! Neighbour across face `i` sits one lattice pitch away along that normal.

use serde::{Deserialize, Serialize};

/// One of the six faces of a hexagonal module.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct Face(u8);

impl Face {
    pub const ALL: [Face; 6] = [Face(0), Face(1), Face(2), Face(3), Face(4), Face(5)];

    /// Returns `None` for indices outside 0..6.
    pub const fn new(index: u8) -> Option<Face> {
        if index < 6 { Some(Face(index)) } else { None }
    }

    pub const fn index(self) -> u8 {
        self.0
    }

    /// The face of the neighbour that meets this face.
    pub const fn opposite(self) -> Face {
        Face((self.0 + 3) % 6)
    }

    /// Faces 0, 2, 4 carry docking probes (male); 1, 3, 5 carry receptacles (female).
    /// Opposite faces differ by 3, so a probe always meets a receptacle.
    pub const fn is_probe(self) -> bool {
        self.0.is_multiple_of(2)
    }

    /// Outward normal angle in radians, measured from +x towards +y.
    pub fn normal_angle(self) -> f64 {
        f64::from(self.0) * std::f64::consts::FRAC_PI_3
    }

    /// Can a module with neighbours on `faces` back out in the plane? A fixed probe comes out of
    /// its receptacle along any direction with a positive component along its axis (the cone
    /// gives way), so one direction must pull away from every face: the faces must lie within an
    /// open half-plane, i.e. within three adjacent faces. Neighbours on opposite faces trap the
    /// module. Static obstacles (abutments) are not considered here.
    pub fn can_back_out_of(faces: &std::collections::BTreeSet<Face>) -> bool {
        faces.is_empty() || (0..6u8).any(|k| faces.iter().all(|f| (f.0 + 6 - k) % 6 <= 2))
    }

    /// Outward unit normal in the module plane.
    pub fn normal(self) -> (f64, f64) {
        let a = self.normal_angle();
        (a.cos(), a.sin())
    }
}

/// Lattice cell in axial coordinates `(q, r)`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct Axial {
    pub q: i32,
    pub r: i32,
}

const DIRECTIONS: [(i32, i32); 6] = [(1, 0), (0, 1), (-1, 1), (-1, 0), (0, -1), (1, -1)];

impl Axial {
    pub const ORIGIN: Axial = Axial { q: 0, r: 0 };

    pub const fn new(q: i32, r: i32) -> Self {
        Self { q, r }
    }

    pub fn neighbor(self, face: Face) -> Axial {
        let (dq, dr) = DIRECTIONS[face.index() as usize];
        Axial::new(self.q + dq, self.r + dr)
    }

    pub fn neighbors(self) -> impl Iterator<Item = (Face, Axial)> {
        Face::ALL.into_iter().map(move |f| (f, self.neighbor(f)))
    }

    /// Face of `self` that touches `other`, if the two cells are adjacent.
    pub fn face_towards(self, other: Axial) -> Option<Face> {
        Face::ALL.into_iter().find(|&f| self.neighbor(f) == other)
    }

    /// Lattice distance in cells.
    pub fn distance(self, other: Axial) -> i32 {
        let dq = self.q - other.q;
        let dr = self.r - other.r;
        (dq.abs() + dr.abs() + (dq + dr).abs()) / 2
    }

    /// Centre of the cell in the lattice plane, for centre-to-centre spacing `pitch` (m).
    pub fn to_xy(self, pitch: f64) -> (f64, f64) {
        let q = f64::from(self.q);
        let r = f64::from(self.r);
        (pitch * (q + 0.5 * r), pitch * r * 3f64.sqrt() / 2.0)
    }

    /// Cell containing the lattice-plane point `(x, y)`.
    pub fn from_xy(x: f64, y: f64, pitch: f64) -> Axial {
        let r = y * 2.0 / (3f64.sqrt() * pitch);
        let q = x / pitch - 0.5 * r;
        round_axial(q, r)
    }

    /// All cells within `radius` lattice steps, ordered by ring then angle.
    pub fn spiral(self, radius: i32) -> Vec<Axial> {
        let mut cells = vec![self];
        for ring in 1..=radius {
            let mut cell = Axial::new(self.q, self.r - ring); // corner in direction 4, then walk faces 0..5
            for face in Face::ALL {
                for _ in 0..ring {
                    cells.push(cell);
                    cell = cell.neighbor(face);
                }
            }
        }
        cells
    }
}

fn round_axial(q: f64, r: f64) -> Axial {
    let s = -q - r;
    let (mut rq, mut rr, rs) = (q.round(), r.round(), s.round());
    let (dq, dr, ds) = ((rq - q).abs(), (rr - r).abs(), (rs - s).abs());
    if dq > dr && dq > ds {
        rq = -rr - rs;
    } else if dr > ds {
        rr = -rq - rs;
    }
    Axial::new(rq as i32, rr as i32)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_module_backs_out_of_up_to_three_adjacent_faces_but_not_from_between_two() {
        let set = |v: &[u8]| v.iter().map(|i| Face::new(*i).unwrap()).collect::<std::collections::BTreeSet<_>>();
        assert!(Face::can_back_out_of(&set(&[])));
        assert!(Face::can_back_out_of(&set(&[0, 1])));
        assert!(Face::can_back_out_of(&set(&[5, 0, 1])));
        assert!(Face::can_back_out_of(&set(&[4, 5])));
        assert!(!Face::can_back_out_of(&set(&[0, 3])), "opposite faces");
        assert!(!Face::can_back_out_of(&set(&[0, 2, 4])));
        assert!(!Face::can_back_out_of(&set(&[0, 1, 2, 3])));
    }

    #[test]
    fn opposite_faces_pair_probe_with_receptacle() {
        for f in Face::ALL {
            assert_ne!(f.is_probe(), f.opposite().is_probe());
            assert_eq!(f.opposite().opposite(), f);
        }
    }

    #[test]
    fn neighbor_direction_matches_face_normal() {
        let pitch = 0.504;
        for f in Face::ALL {
            let (x, y) = Axial::ORIGIN.neighbor(f).to_xy(pitch);
            let (nx, ny) = f.normal();
            assert!((x - pitch * nx).abs() < 1e-12 && (y - pitch * ny).abs() < 1e-12, "face {f:?}");
        }
    }

    #[test]
    fn neighbour_relation_is_symmetric() {
        let a = Axial::new(2, -1);
        for f in Face::ALL {
            let b = a.neighbor(f);
            assert_eq!(b.face_towards(a), Some(f.opposite()));
            assert_eq!(a.distance(b), 1);
        }
    }

    #[test]
    fn xy_round_trip() {
        for cell in Axial::new(1, 1).spiral(4) {
            let (x, y) = cell.to_xy(0.5);
            assert_eq!(Axial::from_xy(x + 0.1, y - 0.1, 0.5), cell);
        }
    }

    #[test]
    fn spiral_counts() {
        assert_eq!(Axial::ORIGIN.spiral(1).len(), 7);
        assert_eq!(Axial::ORIGIN.spiral(2).len(), 19);
        let mut v = Axial::ORIGIN.spiral(3);
        let n = v.len();
        v.sort();
        v.dedup();
        assert_eq!(v.len(), n, "no duplicates");
    }
}
