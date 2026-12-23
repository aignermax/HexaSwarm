//! Frame conversion between the HAL (world ENU, body FLU) and PX4 (local NED, body FRD).
//!
//! - ENU → NED swaps x and y and negates z. The map is its own inverse.
//! - FLU → FRD negates y and z. Also its own inverse.
//! - A body-to-world attitude converts as `q_ned_frd = R_ned←enu · q_enu_flu · R_flu←frd`.
//! - Heading: ENU yaw is measured from east, counter-clockwise; NED yaw from north, clockwise.
//!   `yaw_ned = π/2 − yaw_enu`, so ENU yaw 0 (facing east) is NED yaw +90°.

use std::f64::consts::{FRAC_PI_2, PI};

use nalgebra::{Matrix3, Rotation3, UnitQuaternion, Vector3};

/// World vector ENU → NED (positions, velocities, accelerations).
pub fn enu_to_ned(v: &Vector3<f64>) -> Vector3<f64> {
    Vector3::new(v.y, v.x, -v.z)
}

/// World vector NED → ENU.
pub fn ned_to_enu(v: &Vector3<f64>) -> Vector3<f64> {
    Vector3::new(v.y, v.x, -v.z)
}

/// Body vector FLU → FRD (body rates, specific force, body thrust).
pub fn flu_to_frd(v: &Vector3<f64>) -> Vector3<f64> {
    Vector3::new(v.x, -v.y, -v.z)
}

/// Body vector FRD → FLU.
pub fn frd_to_flu(v: &Vector3<f64>) -> Vector3<f64> {
    Vector3::new(v.x, -v.y, -v.z)
}

/// Rotation taking ENU coordinates to NED coordinates (180° about (1, 1, 0)/√2).
fn ned_from_enu() -> UnitQuaternion<f64> {
    let m = Matrix3::new(0.0, 1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, -1.0);
    UnitQuaternion::from_rotation_matrix(&Rotation3::from_matrix_unchecked(m))
}

/// Rotation taking FRD coordinates to FLU coordinates (180° about x).
fn flu_from_frd() -> UnitQuaternion<f64> {
    UnitQuaternion::from_axis_angle(&Vector3::x_axis(), PI)
}

/// Body(FLU)-to-world(ENU) attitude → body(FRD)-to-world(NED) attitude.
pub fn attitude_enu_to_ned(q_enu_flu: &UnitQuaternion<f64>) -> UnitQuaternion<f64> {
    ned_from_enu() * q_enu_flu * flu_from_frd()
}

/// Body(FRD)-to-world(NED) attitude → body(FLU)-to-world(ENU) attitude.
pub fn attitude_ned_to_enu(q_ned_frd: &UnitQuaternion<f64>) -> UnitQuaternion<f64> {
    ned_from_enu().inverse() * q_ned_frd * flu_from_frd().inverse()
}

/// Wrap an angle to (−π, π].
pub fn wrap_angle(a: f64) -> f64 {
    let w = (a + PI).rem_euclid(2.0 * PI) - PI;
    if w <= -PI { w + 2.0 * PI } else { w }
}

/// ENU yaw (from east, counter-clockwise) → NED yaw (from north, clockwise).
pub fn yaw_enu_to_ned(yaw_enu: f64) -> f64 {
    wrap_angle(FRAC_PI_2 - yaw_enu)
}

/// NED yaw → ENU yaw.
pub fn yaw_ned_to_enu(yaw_ned: f64) -> f64 {
    wrap_angle(FRAC_PI_2 - yaw_ned)
}

#[cfg(test)]
mod tests {
    use super::*;

    const EPS: f64 = 1e-12;

    fn close(a: &Vector3<f64>, b: &Vector3<f64>) -> bool {
        (a - b).norm() < 1e-9
    }

    #[test]
    fn world_vectors_swap_and_flip() {
        let east_north_up = Vector3::new(1.0, 2.0, 3.0);
        assert_eq!(enu_to_ned(&east_north_up), Vector3::new(2.0, 1.0, -3.0));
        assert_eq!(ned_to_enu(&enu_to_ned(&east_north_up)), east_north_up);
    }

    #[test]
    fn body_vectors_flip_right_and_down() {
        let v = Vector3::new(1.0, 2.0, 3.0);
        assert_eq!(flu_to_frd(&v), Vector3::new(1.0, -2.0, -3.0));
        assert_eq!(frd_to_flu(&flu_to_frd(&v)), v);
    }

    #[test]
    fn identity_enu_attitude_faces_east_in_ned() {
        // FLU body aligned with ENU: nose east, left north, up up.
        let q = attitude_enu_to_ned(&UnitQuaternion::identity());
        // Body x (forward) must point east: NED (0, 1, 0). Body z (down) must point down.
        assert!(close(&(q * Vector3::x()), &Vector3::new(0.0, 1.0, 0.0)));
        // Body y (right) of an east-facing vehicle points south.
        assert!(close(&(q * Vector3::y()), &Vector3::new(-1.0, 0.0, 0.0)));
        assert!(close(&(q * Vector3::z()), &Vector3::new(0.0, 0.0, 1.0)));
        let (roll, pitch, yaw) = q.euler_angles();
        assert!(roll.abs() < EPS && pitch.abs() < EPS);
        assert!((yaw - FRAC_PI_2).abs() < 1e-9, "ENU yaw 0 = NED yaw +90°, got {yaw}");
    }

    #[test]
    fn yaw_helpers_match_quaternion_conversion() {
        for yaw_enu in [-3.0, -1.2, 0.0, 0.4, FRAC_PI_2, 2.9] {
            let q = attitude_enu_to_ned(&UnitQuaternion::from_euler_angles(0.0, 0.0, yaw_enu));
            let (_, _, yaw_ned) = q.euler_angles();
            assert!(wrap_angle(yaw_ned - yaw_enu_to_ned(yaw_enu)).abs() < 1e-9, "{yaw_enu}");
            assert!(wrap_angle(yaw_ned_to_enu(yaw_enu_to_ned(yaw_enu)) - yaw_enu).abs() < 1e-12);
        }
        // Facing north in ENU (yaw +90°) is NED yaw 0.
        assert!(yaw_enu_to_ned(FRAC_PI_2).abs() < EPS);
    }

    #[test]
    fn attitude_round_trips() {
        for (r, p, y) in [(0.0, 0.0, 0.0), (0.3, -0.2, 1.1), (-1.0, 0.5, -2.5), (0.05, 0.02, 3.1)] {
            let q = UnitQuaternion::from_euler_angles(r, p, y);
            let back = attitude_ned_to_enu(&attitude_enu_to_ned(&q));
            assert!(q.angle_to(&back) < 1e-12);
        }
    }

    #[test]
    fn rotated_vectors_agree_in_both_frames() {
        // Rotating a body vector and converting the result must equal converting both first.
        let q = UnitQuaternion::from_euler_angles(0.3, -0.4, 0.9);
        let q_ned = attitude_enu_to_ned(&q);
        let body_flu = Vector3::new(0.2, -1.0, 0.7);
        let world_enu = q * body_flu;
        assert!(close(&enu_to_ned(&world_enu), &(q_ned * flu_to_frd(&body_flu))));
    }

    #[test]
    fn positive_roll_keeps_its_sign_between_flu_and_frd() {
        // Roll about the forward axis is the same rotation in FLU and FRD (x is shared).
        let q = attitude_enu_to_ned(&UnitQuaternion::from_euler_angles(0.2, 0.0, FRAC_PI_2));
        let (roll, pitch, yaw) = q.euler_angles();
        assert!((roll - 0.2).abs() < 1e-9 && pitch.abs() < 1e-9 && yaw.abs() < 1e-9);
        // Nose up in FLU (negative pitch about +y left) is nose up in FRD (positive pitch).
        let q = attitude_enu_to_ned(&UnitQuaternion::from_euler_angles(0.0, -0.3, FRAC_PI_2));
        let (_, pitch, _) = q.euler_angles();
        assert!((pitch - 0.3).abs() < 1e-9, "{pitch}");
    }

    #[test]
    fn wrap_angle_stays_in_range() {
        assert!((wrap_angle(3.0 * PI) - PI).abs() < EPS);
        assert!((wrap_angle(-PI) - PI).abs() < EPS);
        assert!((wrap_angle(0.5 + 4.0 * PI) - 0.5).abs() < 1e-12);
    }
}
