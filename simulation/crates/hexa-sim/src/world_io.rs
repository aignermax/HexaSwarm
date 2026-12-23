//! The world's boundary: HAL snapshots for module software, command application, vehicle state,
//! fault injection and recording frames.

use hexa_core::load::VehicleState;
use hexa_core::{Face, ModuleId};
use hexa_hal::{BatteryTelemetry, MotorTelemetry};
use nalgebra::Vector3;

use crate::convert::from_rapier;
use crate::faults::Fault;
use crate::hal::SimHal;
use crate::recording::{Frame, LinkFrame, ModuleFrame, VehicleFrame};
use crate::sensors::{self, Pose};
use crate::world::SimWorld;

impl SimWorld {
    /// Sensor readings and received frames of one module, as its software sees them.
    pub fn hal_snapshot(&mut self, id: ModuleId) -> Option<SimHal> {
        let i = *self.index.get(&id)?;
        let truth = self.truth_nav(&self.modules[i]);
        let delayed = self
            .nav_history
            .get(&id)
            .and_then(|h| {
                let cutoff = truth.t_us.saturating_sub((self.cfg.sensors.nav_latency * 1e6) as u64);
                h.iter().rev().find(|n| n.t_us <= cutoff).copied()
            })
            .unwrap_or(truth);
        let nav = sensors::noisy_nav(&delayed, &self.cfg.sensors, &mut self.rng);
        let m = &self.modules[i];
        let up = truth.attitude * Vector3::z();
        let specific = up * (m.total_thrust() / m.params.mass);
        let imu = sensors::imu(&truth, specific, &self.cfg.sensors, &mut self.rng);
        let poses: Vec<Pose> = self
            .modules
            .iter()
            .map(|o| {
                let s = self.body_state(o.body);
                Pose { id: o.id, position: s.position, rotation: s.rotation }
            })
            .collect();
        let me = poses[i];
        let flat = m.params.geometry.flat_to_flat;
        let relative = sensors::relative_observations(&me, &poses, flat, &self.cfg.sensors, &mut self.rng);
        let gap = m.params.geometry.dock_gap;
        let dock = Face::ALL.map(|f| sensors::dock_raw(id, f, &me.rotation, &self.links, gap, &self.cfg.sensors, &mut self.rng));
        let m = &self.modules[i];
        let battery = BatteryTelemetry {
            voltage: m.battery.voltage,
            current: m.battery.current,
            energy_remaining: m.battery.energy,
            energy_fraction: m.battery.fraction_above_reserve(),
            temperature: 25.0,
        };
        let motors = MotorTelemetry { thrust: m.rotor_thrust, failed: m.rotor_failed };
        let inbox = if m.radio_alive { self.network.take_inbox(id) } else { Default::default() };
        Some(SimHal {
            id,
            now_us: truth.t_us,
            nav,
            imu,
            relative,
            dock,
            battery,
            motors,
            inbox,
            flight: None,
            latches: [None; 6],
            power: None,
            profile: None,
            outbox: Vec::new(),
        })
    }

    /// Takes over the commands and frames a module's software left in its HAL.
    pub fn apply_hal(&mut self, hal: SimHal) {
        let Some(&i) = self.index.get(&hal.id) else { return };
        let m = &mut self.modules[i];
        if let Some(cmd) = hal.flight {
            m.command = cmd;
        }
        for (f, cmd) in hal.latches.iter().enumerate() {
            if let Some(c) = cmd {
                m.latch_command[f] = *c;
            }
        }
        if let Some(p) = hal.power {
            m.power_mode = p;
        }
        if let Some(p) = hal.profile {
            m.fc.set_inertia_scale(p.inertia_scale);
            m.fc.set_vertical_gain_scale(p.vertical_gain_scale);
        }
        if !m.radio_alive {
            return;
        }
        let pos = from_rapier(self.physics.bodies[m.body].translation());
        let nodes = self.radio_nodes();
        for frame in hal.outbox {
            self.network.broadcast(self.time, hal.id, pos, &frame, &nodes, &mut self.net_rng);
        }
    }

    /// Vehicle state as its transponder reports it (truth; the radio adds delay and loss).
    pub fn vehicle_state(&self) -> Option<VehicleState> {
        let v = self.vehicle.as_ref()?;
        let (p, q) = v.pose(&self.physics);
        let (_, _, yaw) = q.euler_angles();
        let b = &self.physics.bodies[v.body];
        Some(VehicleState {
            position: p,
            yaw,
            speed: v.forward_speed(&self.physics),
            accel: v.last_accel,
            yaw_rate: from_rapier(b.angvel()).z,
        })
    }

    pub fn inject(&mut self, fault: Fault) {
        self.events.push(format!("t={:.3} FAULT {fault:?}", self.time));
        match fault {
            Fault::RotorFailure { module, rotor } => {
                if let Some(m) = self.module_mut(module) {
                    m.rotor_failed[rotor] = true;
                }
            }
            Fault::DockFailure { module, face } => {
                for l in &mut self.links {
                    let hit = (l.probe == module && l.probe_face == face) || (l.receptacle == module && l.probe_face.opposite() == face);
                    if hit {
                        l.latched = false;
                        l.broken = true;
                    }
                }
            }
            Fault::RadioLoss { module } => {
                if let Some(m) = self.module_mut(module) {
                    m.radio_alive = false;
                }
                self.network.dead.insert(module);
            }
            Fault::RadioRestore { module } => {
                if let Some(m) = self.module_mut(module) {
                    m.radio_alive = true;
                }
                self.network.dead.remove(&module);
            }
            Fault::Partition { groups } => self.network.partitions = Some(groups),
            Fault::HealPartition => self.network.partitions = None,
            Fault::BatteryCapacity { module, factor } => {
                if let Some(m) = self.module_mut(module) {
                    m.battery.energy *= factor;
                }
            }
            Fault::Wind { velocity, gust_sigma } => {
                self.cfg.environment.wind = velocity;
                self.cfg.environment.gust_sigma = gust_sigma;
            }
            Fault::Network { latency, jitter, loss } => {
                self.network.config.latency = latency;
                self.network.config.jitter = jitter;
                self.network.config.loss = loss;
            }
        }
    }

    /// Physical part of a recording frame (the software overlay is added by the caller).
    pub fn frame(&mut self) -> Frame {
        let modules = self
            .modules
            .iter()
            .map(|m| {
                let s = self.body_state(m.body);
                ModuleFrame {
                    id: m.id.0,
                    p: [s.position.x as f32, s.position.y as f32, s.position.z as f32],
                    q: [s.rotation.i as f32, s.rotation.j as f32, s.rotation.k as f32, s.rotation.w as f32],
                    thrust: m.rotor_thrust.map(|t| t as f32),
                    failed: m.rotor_failed,
                    energy: m.battery.fraction_above_reserve() as f32,
                    power: m.battery.power as f32,
                    ..Default::default()
                }
            })
            .collect();
        let links = self
            .links
            .iter()
            .map(|l| LinkFrame {
                probe: l.probe.0,
                face: l.probe_face.index(),
                receptacle: l.receptacle.0,
                latched: l.latched,
                broken: l.broken,
                force: l.force.norm() as f32,
                moment: l.moment.norm() as f32,
            })
            .collect();
        let vehicle = self.vehicle.as_ref().map(|v| {
            let (p, q) = v.pose(&self.physics);
            let mut wheels = [[0f32; 4]; 4];
            for (k, w) in v.wheels.iter().enumerate() {
                wheels[k] = [w.point.x as f32, w.point.y as f32, w.point.z as f32, w.normal_force as f32];
            }
            VehicleFrame {
                p: [p.x as f32, p.y as f32, p.z as f32],
                q: [q.i as f32, q.j as f32, q.k as f32, q.w as f32],
                speed: v.forward_speed(&self.physics) as f32,
                wheels,
            }
        });
        let payloads = self
            .payloads
            .iter()
            .map(|(b, h)| {
                let s = self.body_state(*b);
                let (p, q) = (s.position, s.rotation);
                [p.x, p.y, p.z, q.i, q.j, q.k, q.w, h.x, h.y, h.z].map(|v| v as f32)
            })
            .collect();
        Frame { t: self.time, modules, links, vehicle, comms: Vec::new(), events: self.take_events(), payloads }
    }
}
