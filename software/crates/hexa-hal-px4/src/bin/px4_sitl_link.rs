//! Real-transport adapter: `Px4Hal` over UDP to PX4 SITL.
//!
//!     cargo run -p hexa-hal-px4 --bin px4-sitl-link -- [bind-addr] [seconds]
//!
//! Binds `bind-addr` (default 127.0.0.1:14540, the port PX4 SITL sends its onboard/offboard
//! stream to), answers whichever address PX4 sends from, climbs to 2 m above the start point,
//! holds, lands. Dock, radio and relative sensing are the in-memory fakes.
//!
//! It compiles in CI but has never been run: PX4 SITL is not installed where this was written.

use std::net::{SocketAddr, UdpSocket};
use std::time::{Duration, Instant};

use hexa_core::ModuleId;
use hexa_core::params::ModuleParams;
use hexa_hal::{FlightCommand, Micros, ModuleHal};
use hexa_hal_px4::hal::fakes::{FakeDock, FakeRadio, FakeSensing};
use hexa_hal_px4::hal::{ByteLink, Clock};
use hexa_hal_px4::{LinkConfig, Ports, Px4Hal};
use nalgebra::{Matrix3, Vector3};

struct UdpLink {
    socket: UdpSocket,
    peer: Option<SocketAddr>,
}

impl ByteLink for UdpLink {
    fn read(&mut self, buf: &mut [u8]) -> usize {
        match self.socket.recv_from(buf) {
            Ok((n, from)) => {
                self.peer = Some(from);
                n
            }
            Err(_) => 0,
        }
    }
    fn write(&mut self, bytes: &[u8]) {
        if let Some(peer) = self.peer {
            // Best effort, like the radio: a dropped datagram is repeated by the next cycle.
            let _ = self.socket.send_to(bytes, peer);
        }
    }
}

struct StdClock(Instant);

impl Clock for StdClock {
    fn now_us(&self) -> Micros {
        self.0.elapsed().as_micros() as Micros
    }
}

/// Mass, thrust and battery of the link config. *Assumed* HX-500-like values; the real
/// composition root loads `engineering/parameters/hx500.yaml`.
fn link_config() -> LinkConfig {
    LinkConfig::for_module(&placeholder_params())
}

fn placeholder_params() -> ModuleParams {
    use hexa_core::params::*;
    ModuleParams {
        geometry: ModuleGeometry {
            flat_to_flat: 0.5,
            dock_gap: 0.004,
            body_height: 0.085,
            rotor_count: 6,
            rotor_diameter: 0.1524,
            rotor_radius_position: 0.17,
            rotor_spin_pattern: vec![1.0, 1.0, -1.0, 1.0, -1.0, -1.0],
            rotor_cant: vec![],
        },
        mass: 3.52,
        com: Vector3::zeros(),
        inertia: Matrix3::from_diagonal(&Vector3::new(0.045, 0.045, 0.085)),
        rotor: RotorParams { thrust_max: 12.5, yaw_torque_per_thrust: 0.012, time_constant: 0.04 },
        dock: DockParams {
            capture_radius: 0.012,
            capture_angle: 0.087,
            cone_half_angle: 0.52,
            stiffness_translational: 2e5,
            stiffness_rotational: 300.0,
            damping_ratio: 0.1,
            force_limit: 300.0,
            moment_limit: 8.0,
            latch_retention: 400.0,
            ejector_force: 8.0,
            ejector_stroke: 0.006,
        },
        battery: BatteryParams {
            usable_energy_j: 5.6e5,
            reserve_fraction: 0.2,
            voltage_full: 25.2,
            voltage_empty: 18.0,
            internal_resistance: 0.03,
            power_continuous: 3000.0,
        },
        power: PowerModel {
            air_density: 1.225,
            figure_of_merit: 0.65,
            motor_efficiency: 0.85,
            esc_efficiency: 0.95,
            deck_loss_factor: 1.1,
            avionics_power: 10.0,
        },
        gravity: 9.81,
    }
}

fn main() -> std::io::Result<()> {
    let args: Vec<String> = std::env::args().collect();
    let bind = args.get(1).map_or("127.0.0.1:14540", String::as_str);
    let seconds: f64 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(20.0);
    let socket = UdpSocket::bind(bind)?;
    socket.set_nonblocking(true)?;
    let ports = Ports {
        px4: UdpLink { socket, peer: None },
        dock: FakeDock::default(),
        radio: FakeRadio::default(),
        clock: StdClock(Instant::now()),
        sensing: FakeSensing::default(),
    };
    let mut hal = Px4Hal::new(ModuleId(1), link_config(), ports);
    println!("listening on {bind}; waiting for PX4");
    let mut start: Option<Vector3<f64>> = None;
    let mut t_start = 0;
    loop {
        hal.service();
        let now = hal.now_us();
        let nav = hal.nav();
        if start.is_none() && nav.valid {
            start = Some(nav.position);
            t_start = now;
            println!("PX4 stream up at {:?}", nav.position);
        }
        let cmd = match start {
            None => FlightCommand::Disarm,
            Some(p0) if (now - t_start) as f64 * 1e-6 < seconds => FlightCommand::Position {
                position: p0 + Vector3::z() * 2.0,
                velocity: Vector3::zeros(),
                accel: Vector3::zeros(),
                yaw: 0.0,
                thrust_ff: 0.0,
            },
            Some(_) => FlightCommand::Land { descent_rate: 0.5 },
        };
        hal.command_flight(cmd);
        let s = hal.link_status();
        if start.is_some() && (now - t_start) as f64 * 1e-6 > seconds + 2.0 && !s.px4.armed {
            println!("landed and disarmed");
            return Ok(());
        }
        std::thread::sleep(Duration::from_millis(10));
    }
}
