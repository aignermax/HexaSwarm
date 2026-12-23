//! Slot hold inside a docked structure.
//!
//! Docked modules share one attitude, so their thrust vectors stay parallel. Together they can
//! push the platform sideways (by rolling together), but they cannot turn it about the vertical:
//! that would need opposite side forces at the two ends. A position error caused by a platform
//! rotation must therefore not be fought by tilting. Each module would tilt its own way against
//! the rigid structure and wind up its integrators until the platform oscillates in yaw.
//! Instead, the rotation is corrected by the rotors' yaw torques (every module holds the road
//! heading), and each module's position target turns with the current platform rotation about
//! the structure's centroid.

use std::collections::BTreeSet;

use hexa_core::Axial;
use hexa_core::road::RoadFrame;
use hexa_hal::FlightProfile;
use nalgebra::{Rotation2, Vector2, Vector3};

/// Largest rotation (rad) the slot targets follow; beyond it the structure is not in a hold.
const MAX_FOLLOW: f64 = 0.2;

/// World position target of `slot` for a structure turned by its heading error `yaw_error`
/// (own heading minus road heading; every docked module measures the same angle).
pub fn rigid_slot_target(frame: &RoadFrame, slot: Axial, occupied: &BTreeSet<Axial>, yaw_error: f64) -> Vector3<f64> {
    let own = frame.slot_world(slot);
    if occupied.is_empty() {
        return own;
    }
    let pitch = frame.pitch;
    let xy = |a: &Axial| {
        let (x, y) = a.to_xy(pitch);
        Vector2::new(x, y)
    };
    let centroid = occupied.iter().map(xy).sum::<Vector2<f64>>() / occupied.len() as f64;
    let angle = wrap(yaw_error).clamp(-MAX_FOLLOW, MAX_FOLLOW);
    let local = centroid + Rotation2::new(angle) * (xy(&slot) - centroid);
    let mut w = frame.local_to_world(local);
    w.z = own.z;
    w
}

/// Vertical gain multiple of a docked module (see `FlightProfile::vertical_gain_scale`).
/// With ×2 the velocity loop crosses over near 8 rad/s for the module's own mass, a third of
/// the motor pole (τ = 0.04 s); calculated, without a margin analysis. With ×1 the deck sags
/// under a crawling vehicle (0.02 to 0.07 m/s) long enough to tilt and push the platform
/// sideways; ×1.5 to ×2.5 hold it (simulated, S06, `tests/slow_crossing.rs`).
pub const DOCKED_VERTICAL_GAIN: f64 = 2.0;

/// Attitude-loop schedule for a module docked in a structure occupying `slots`.
///
/// Yaw: the structure turns as one body, and only the rotors' drag torques turn it. Each module
/// supplies 1/n of the torque for the whole structure's yaw inertia about its centroid.
/// Roll and pitch keep the free module's tuning: the structure's roll and pitch are held by
/// every module holding its own height (thrust differences over long lever arms), not by the
/// modules' own small roll and pitch torques. Height runs with `DOCKED_VERTICAL_GAIN`.
/// Horizontally the module stays level and pushes with its canted rotors (ADR-0009), once it
/// is part of a deck of at least two modules. A module alone in its slot tilts as a free one
/// does: nothing stops it tilting, and tilting answers a gust far faster than pushing.
pub fn docked_profile(mass: f64, izz: f64, slots: &BTreeSet<Axial>, pitch: f64) -> FlightProfile {
    let n = slots.len().max(1) as f64;
    let xy = |a: &Axial| {
        let (x, y) = a.to_xy(pitch);
        Vector2::new(x, y)
    };
    let c = slots.iter().map(xy).sum::<Vector2<f64>>() / n;
    let spread: f64 = slots.iter().map(|a| (xy(a) - c).norm_squared()).sum();
    let share = izz + mass * spread / n;
    FlightProfile {
        inertia_scale: Vector3::new(1.0, 1.0, share / izz),
        vertical_gain_scale: DOCKED_VERTICAL_GAIN,
        lateral_thrust: slots.len() > 1,
    }
}

fn wrap(a: f64) -> f64 {
    (a + std::f64::consts::PI).rem_euclid(2.0 * std::f64::consts::PI) - std::f64::consts::PI
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame() -> RoadFrame {
        RoadFrame { origin: Vector3::new(0.0, 0.0, 0.6), yaw: 0.0, pitch: 0.504 }
    }

    #[test]
    fn level_structure_keeps_the_slot() {
        let occ: BTreeSet<_> = (0..4).map(|q| Axial::new(q, 0)).collect();
        let t = rigid_slot_target(&frame(), Axial::new(3, 0), &occ, 0.0);
        assert!((t - frame().slot_world(Axial::new(3, 0))).norm() < 1e-12);
    }

    #[test]
    fn target_turns_with_the_structure_about_its_centroid() {
        let occ: BTreeSet<_> = (0..5).map(|q| Axial::new(q, 0)).collect();
        // Centroid at q = 2 (x = 1.008). The end slot q = 4 sits 1.008 m ahead of it.
        let t = rigid_slot_target(&frame(), Axial::new(4, 0), &occ, 0.05);
        assert!((t.y - 1.008 * 0.05f64.sin()).abs() < 1e-9, "{t}");
        let c = rigid_slot_target(&frame(), Axial::new(2, 0), &occ, 0.05);
        assert!((c - frame().slot_world(Axial::new(2, 0))).norm() < 1e-12);
    }

    #[test]
    fn large_rotation_is_not_followed() {
        let occ: BTreeSet<_> = (0..5).map(|q| Axial::new(q, 0)).collect();
        let t = rigid_slot_target(&frame(), Axial::new(4, 0), &occ, 1.0);
        assert!((t.y - 1.008 * MAX_FOLLOW.sin()).abs() < 1e-9);
    }

    #[test]
    fn docked_yaw_loop_acts_on_the_structure_share() {
        let (mass, izz) = (3.5, 0.12);
        let one: BTreeSet<_> = [Axial::new(0, 0)].into();
        assert_eq!(docked_profile(mass, izz, &one, 0.504).inertia_scale, Vector3::new(1.0, 1.0, 1.0));
        let line: BTreeSet<_> = (0..12).map(|q| Axial::new(q, 0)).collect();
        let s = docked_profile(mass, izz, &line, 0.504).inertia_scale;
        // 12 modules in a row: share = Izz + m * mean(r^2), mean(r^2) = pitch^2 (n^2 - 1) / 12.
        let expected = (izz + mass * 0.504f64.powi(2) * 143.0 / 12.0) / izz;
        assert!((s.z - expected).abs() < 1e-9 && s.z > 50.0, "{s}");
        assert_eq!((s.x, s.y), (1.0, 1.0));
    }
}
