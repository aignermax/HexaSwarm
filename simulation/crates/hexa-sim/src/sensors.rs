//! Sensor models: navigation solution, IMU, neighbour fiducials, dock sensors.
//! Noise is Gaussian (seeded), with latency and quantisation where real sensors have them.

use hexa_core::{Face, ModuleId};
use hexa_hal::{DockFaceRaw, ImuSample, NavState, RelativeObservation};
use nalgebra::{UnitQuaternion, Vector3};
use rand_chacha::ChaCha8Rng;
use rand_distr::{Distribution, Normal};

use crate::config::SensorConfig;
use crate::dock::{DockLink, SEAT_LATERAL, SEAT_TOLERANCE};

fn gauss(rng: &mut ChaCha8Rng, sigma: f64) -> f64 {
    if sigma <= 0.0 {
        return 0.0;
    }
    Normal::new(0.0, sigma).expect("sigma is positive").sample(rng)
}

fn gauss3(rng: &mut ChaCha8Rng, sigma: f64) -> Vector3<f64> {
    Vector3::new(gauss(rng, sigma), gauss(rng, sigma), gauss(rng, sigma))
}

fn quantize(v: f64, q: f64) -> f64 {
    if q > 0.0 { (v / q).round() * q } else { v }
}

/// Navigation solution with noise and quantisation (latency is applied by the caller).
pub fn noisy_nav(truth: &NavState, cfg: &SensorConfig, rng: &mut ChaCha8Rng) -> NavState {
    let p = truth.position + gauss3(rng, cfg.position_sigma);
    let att_noise = UnitQuaternion::from_scaled_axis(gauss3(rng, cfg.attitude_sigma));
    NavState {
        position: p.map(|v| quantize(v, cfg.position_quantum)),
        velocity: truth.velocity + gauss3(rng, cfg.velocity_sigma),
        attitude: truth.attitude * att_noise,
        angular_rate: truth.angular_rate + gauss3(rng, cfg.gyro_sigma),
        ..*truth
    }
}

/// Flight-controller estimate: same sensors fused at high rate; noise but negligible delay.
pub fn fc_nav(truth: &NavState, cfg: &SensorConfig, rng: &mut ChaCha8Rng) -> NavState {
    let att_noise = UnitQuaternion::from_scaled_axis(gauss3(rng, cfg.attitude_sigma * 0.5));
    NavState {
        position: truth.position + gauss3(rng, cfg.position_sigma * 0.5),
        velocity: truth.velocity + gauss3(rng, cfg.velocity_sigma * 0.5),
        attitude: truth.attitude * att_noise,
        angular_rate: truth.angular_rate + gauss3(rng, cfg.gyro_sigma),
        ..*truth
    }
}

pub fn imu(truth: &NavState, specific_force_world: Vector3<f64>, cfg: &SensorConfig, rng: &mut ChaCha8Rng) -> ImuSample {
    ImuSample {
        t_us: truth.t_us,
        accel: truth.attitude.inverse() * specific_force_world + gauss3(rng, cfg.accel_sigma),
        gyro: truth.angular_rate + gauss3(rng, cfg.gyro_sigma),
    }
}

/// Pose of one module as needed by the relative-sensor model.
#[derive(Clone, Copy, Debug)]
pub struct Pose {
    pub id: ModuleId,
    pub position: Vector3<f64>,
    pub rotation: UnitQuaternion<f64>,
}

/// Fiducial camera / UWB: every partner face within range in front of one of our faces.
pub fn relative_observations(
    me: &Pose,
    others: &[Pose],
    flat_to_flat: f64,
    cfg: &SensorConfig,
    rng: &mut ChaCha8Rng,
) -> Vec<RelativeObservation> {
    let mut out = Vec::new();
    for face in Face::ALL {
        let (nx, ny) = face.normal();
        let n_body = Vector3::new(nx, ny, 0.0);
        let my_face = me.position + me.rotation * (n_body * flat_to_flat / 2.0);
        for o in others.iter().filter(|o| o.id != me.id) {
            let pf = face.opposite();
            let (px, py) = pf.normal();
            let their_face = o.position + o.rotation * (Vector3::new(px, py, 0.0) * flat_to_flat / 2.0);
            let d_world = their_face - my_face;
            if d_world.norm() > cfg.relative_range {
                continue;
            }
            let d = me.rotation.inverse() * d_world;
            // In front of the face, inside a ±50° cone.
            if d.dot(&n_body) < -0.005 || (d.norm() > 0.01 && d.normalize().dot(&n_body) < 0.64) {
                continue;
            }
            let rel = me.rotation.inverse() * o.rotation;
            let (roll, pitch, yaw) = rel.euler_angles();
            let range_sigma = cfg.relative_sigma * (1.0 + d.norm() * 5.0);
            out.push(RelativeObservation {
                face,
                partner: o.id,
                partner_face: pf,
                offset: d + gauss3(rng, range_sigma),
                yaw_error: yaw + gauss(rng, 0.002),
                tilt_error: (roll * roll + pitch * pitch).sqrt() + gauss(rng, 0.002).abs(),
            });
        }
    }
    out
}

/// Dock sensors of one face from the physics link state (force in the module's body frame).
pub fn dock_raw(
    me: ModuleId,
    face: Face,
    rotation: &UnitQuaternion<f64>,
    links: &[DockLink],
    dock_gap: f64,
    cfg: &SensorConfig,
    rng: &mut ChaCha8Rng,
) -> DockFaceRaw {
    let link = links.iter().find(|l| {
        (l.probe == me && l.probe_face == face) || (l.receptacle == me && l.probe_face.opposite() == face)
    });
    let Some(l) = link else { return DockFaceRaw::default() };
    let sign = if l.probe == me { 1.0 } else { -1.0 };
    let f = rotation.inverse() * (l.force * sign);
    let m = rotation.inverse() * (l.moment * sign);
    let q = cfg.force_quantum;
    DockFaceRaw {
        // The seat switch rides on the compliant insert: a latched probe always reads seated.
        seated: l.latched || ((l.gap - dock_gap).abs() < SEAT_TOLERANCE * 1.5 && l.lateral < SEAT_LATERAL * 1.5),
        latch_closed: l.latched,
        force: (f + gauss3(rng, cfg.force_sigma)).map(|v| quantize(v, q)),
        moment: (m + gauss3(rng, cfg.force_sigma * 0.02)).map(|v| quantize(v, q * 0.01)),
    }
}
