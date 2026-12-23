//! The simulated world: one physics step advances flight-controller firmware, motors,
//! aerodynamics, docks, vehicle, rigid bodies, batteries and the radio network.

use std::collections::{BTreeMap, VecDeque};

use ::nalgebra::Vector3;
use hexa_core::params::ModuleParams;
use hexa_core::{Face, ModuleId};
use hexa_hal::{FlightCommand, NavState, PowerMode};
use rand::SeedableRng;
use rand_chacha::ChaCha8Rng;
use rapier3d_f64::pipeline::PhysicsWorld;
use rapier3d_f64::prelude::*;

use crate::aero::{self, Wind};
use crate::config::SimConfig;
use crate::convert::{from_rapier, quat_from_rapier, to_rapier};
use crate::dock::{self, BodyState, DockLink, DockStiffness};
use crate::module::SimModule;
use crate::network::SimNetwork;
use crate::recording::StaticBox;
use crate::sensors;
use crate::vehicle::{SimVehicle, VehicleSimParams};

pub struct SimWorld {
    pub cfg: SimConfig,
    pub physics: PhysicsWorld,
    pub modules: Vec<SimModule>,
    pub(crate) index: BTreeMap<ModuleId, usize>,
    pub links: Vec<DockLink>,
    /// Lateral (m) and angular (rad) misalignment of every probe at its first cone contact.
    pub first_contacts: Vec<(f64, f64, f64)>,
    /// When each latched link (keyed by probe, face) closed: the first 50 ms carry the seating
    /// impulse and are not judged for pull-out.
    pub(crate) latched_since: BTreeMap<(ModuleId, u8), f64>,
    /// Latched links pulled apart by tension above the retention force (lock slipped, not destroyed).
    pub link_overloads: usize,
    pub vehicle: Option<SimVehicle>,
    pub network: SimNetwork,
    pub statics: Vec<StaticBox>,
    /// Loose rigid payload boxes (body, half extents).
    pub payloads: Vec<(RigidBodyHandle, Vector3<f64>)>,
    /// Physical events since the last call to `take_events` (latching, breakage, faults).
    pub(crate) events: Vec<String>,
    pub(crate) rng: ChaCha8Rng,
    pub(crate) net_rng: ChaCha8Rng,
    pub(crate) nav_history: BTreeMap<ModuleId, VecDeque<NavState>>,
    pub(crate) wind: Wind,
    pub wind_now: Vector3<f64>,
    pub time: f64,
    steps: u64,
    vehicle_tx_next: f64,
}

impl SimWorld {
    pub fn new(cfg: SimConfig) -> Self {
        let mut physics = PhysicsWorld::new();
        physics.gravity = Vector::new(0.0, 0.0, -cfg.environment.gravity);
        physics.integration_parameters.dt = cfg.dt;
        physics.integration_parameters.num_solver_iterations = 8;
        let ground = ColliderBuilder::cuboid(500.0, 500.0, 0.5).translation(Vector::new(0.0, 0.0, -0.5)).friction(0.9).build();
        physics.insert_collider(ground, None);
        let rng = ChaCha8Rng::seed_from_u64(cfg.seed);
        let net_rng = ChaCha8Rng::seed_from_u64(cfg.seed ^ 0x5eed_0fab_1e00);
        let network = SimNetwork::new(cfg.network.clone());
        Self {
            cfg,
            physics,
            modules: Vec::new(),
            index: BTreeMap::new(),
            links: Vec::new(),
            first_contacts: Vec::new(),
            vehicle: None,
            network,
            statics: Vec::new(),
            payloads: Vec::new(),
            latched_since: BTreeMap::new(),
            link_overloads: 0,
            events: Vec::new(),
            rng,
            net_rng,
            nav_history: BTreeMap::new(),
            wind: Wind::new(),
            wind_now: Vector3::zeros(),
            time: 0.0,
            steps: 0,
            vehicle_tx_next: 0.0,
        }
    }

    pub fn add_module(&mut self, id: ModuleId, params: ModuleParams, position: Vector3<f64>, yaw: f64, energy: f64) {
        let airborne = position.z > params.geometry.body_height;
        let hover = params.weight() / params.geometry.rotor_count as f64;
        let mut m = SimModule::spawn(&mut self.physics, id, params, position, yaw, energy);
        if airborne {
            // Spawned in flight: motors already spinning at hover, holding position.
            m.rotor_cmd = [hover; 6];
            m.rotor_thrust = [hover; 6];
            m.command = FlightCommand::Position { position, velocity: Vector3::zeros(), accel: Vector3::zeros(), yaw, thrust_ff: 0.0 };
        }
        self.index.insert(id, self.modules.len());
        self.modules.push(m);
    }

    /// Module resting on the ground at (x, y).
    pub fn add_landed_module(&mut self, id: ModuleId, params: ModuleParams, x: f64, y: f64, energy: f64) {
        let z = params.geometry.body_height / 2.0 + 0.001;
        self.add_module(id, params, Vector3::new(x, y, z), 0.0, energy);
    }

    pub fn add_vehicle(&mut self, params: VehicleSimParams, cg: Vector3<f64>, yaw: f64) {
        self.vehicle = Some(SimVehicle::spawn(&mut self.physics, params, cg, yaw));
    }

    /// Fixed box (abutment, ramp, landing pad).
    pub fn add_static_box(&mut self, center: Vector3<f64>, half: Vector3<f64>) {
        let c = ColliderBuilder::cuboid(half.x, half.y, half.z).translation(to_rapier(&center)).friction(0.9).build();
        self.physics.insert_collider(c, None);
        self.statics.push(StaticBox { center: center.into(), half: half.into() });
    }

    /// Fixed plate that only the vehicle's wheels touch (their contact is a ray query); module
    /// bodies pass through it. Models a hinged flap that rides up out of a module's way.
    pub fn add_wheel_plate(&mut self, center: Vector3<f64>, half: Vector3<f64>) {
        let c = ColliderBuilder::cuboid(half.x, half.y, half.z)
            .translation(to_rapier(&center))
            .collision_groups(InteractionGroups::none())
            .build();
        self.physics.insert_collider(c, None);
        self.statics.push(StaticBox { center: center.into(), half: half.into() });
    }

    /// Loose rigid box of `mass` kg (payload test weights).
    pub fn add_dynamic_box(&mut self, center: Vector3<f64>, half: Vector3<f64>, mass: f64) {
        let body = self.physics.insert_body(RigidBodyBuilder::dynamic().translation(to_rapier(&center)).build());
        let volume = 8.0 * half.x * half.y * half.z;
        let c = ColliderBuilder::cuboid(half.x, half.y, half.z).density(mass / volume).friction(0.8).build();
        self.physics.insert_collider(c, Some(body));
        self.payloads.push((body, half));
    }

    pub fn module(&self, id: ModuleId) -> Option<&SimModule> {
        self.index.get(&id).map(|i| &self.modules[*i])
    }

    pub fn module_mut(&mut self, id: ModuleId) -> Option<&mut SimModule> {
        self.index.get(&id).copied().map(move |i| &mut self.modules[i])
    }

    pub fn take_events(&mut self) -> Vec<String> {
        std::mem::take(&mut self.events)
    }

    pub fn body_state(&self, h: RigidBodyHandle) -> BodyState {
        let b = &self.physics.bodies[h];
        BodyState {
            position: from_rapier(b.translation()),
            rotation: quat_from_rapier(b.rotation()),
            velocity: from_rapier(b.linvel()),
            angular_velocity: from_rapier(b.angvel()),
        }
    }

    pub fn truth_nav(&self, m: &SimModule) -> NavState {
        let s = self.body_state(m.body);
        NavState {
            t_us: (self.time * 1e6) as u64,
            position: s.position,
            velocity: s.velocity,
            attitude: s.rotation,
            angular_rate: s.rotation.inverse() * s.angular_velocity,
            valid: true,
        }
    }

    fn stiffness(&self) -> Option<DockStiffness> {
        let p = &self.modules.first()?.params;
        let m_eff = p.mass / 2.0;
        let i_eff = p.inertia[(0, 0)] / 2.0;
        let d = &p.dock;
        let half = (p.geometry.flat_to_flat + p.geometry.dock_gap) / 2.0;
        let (c_t_lock, c_r_lock) = explicit_lock_damping(p.mass, p.inertia[(0, 0)], half, d, self.cfg.dt);
        Some(DockStiffness {
            k_t: d.stiffness_translational,
            k_r: d.stiffness_rotational,
            c_t: 2.0 * d.damping_ratio.max(0.3) * (d.stiffness_translational * m_eff).sqrt(),
            c_r: 2.0 * d.damping_ratio.max(0.3) * (d.stiffness_rotational * i_eff).sqrt(),
            c_t_lock,
            c_r_lock,
            latch_retention: d.latch_retention,
            zeta: d.damping_ratio,
            capture_radius: d.capture_radius,
            cone_tan: d.cone_half_angle.tan(),
            ejector_force: d.ejector_force,
            ejector_stroke: d.ejector_stroke,
            flat_to_flat: p.geometry.flat_to_flat,
            dock_gap: p.geometry.dock_gap,
        })
    }

    /// Advances the world by one physics step.
    pub fn step(&mut self) {
        let dt = self.cfg.dt;
        let fc_tick = self.steps.is_multiple_of(u64::from(self.cfg.fc_divider));
        let fc_dt = dt * f64::from(self.cfg.fc_divider);
        self.wind_now = self.wind.step(&self.cfg.environment, dt, &mut self.rng);

        // Flight-controller firmware and motors.
        for i in 0..self.modules.len() {
            if fc_tick {
                let truth = self.truth_nav(&self.modules[i]);
                let nav = sensors::fc_nav(&truth, &self.cfg.sensors, &mut self.rng);
                let m = &mut self.modules[i];
                m.fc.set_failed_rotors(m.rotor_failed);
                let out = m.fc.update(&m.command, &nav, fc_dt);
                m.rotor_cmd = if matches!(m.command, FlightCommand::Disarm) { [0.0; 6] } else { out.allocation.thrusts };
            }
            self.modules[i].update_rotors(dt);
        }

        self.apply_aero_and_rotor_forces();
        self.update_latches(dt);
        self.update_docks();
        if let Some(v) = self.vehicle.as_mut() {
            v.apply_forces(&mut self.physics, dt);
        }
        self.physics.step();

        for m in &mut self.modules {
            let thrust = m.total_thrust();
            let power = if thrust < 1e-3 {
                if m.power_mode == PowerMode::Low { 3.0 } else { m.params.power.avionics_power }
            } else {
                m.params.electrical_power(thrust)
            };
            let p = m.params.clone();
            m.battery.update(&p, power, dt);
        }

        self.time += dt;
        self.steps += 1;
        self.network.deliver(self.time);
        if self.steps.is_multiple_of(5) {
            self.record_nav_history();
        }
        self.vehicle_transponder();
    }

    pub fn run_for(&mut self, seconds: f64) {
        let n = (seconds / self.cfg.dt).round() as u64;
        for _ in 0..n {
            self.step();
        }
    }

    fn apply_aero_and_rotor_forces(&mut self) {
        let env = self.cfg.environment.clone();
        let states: Vec<BodyState> = self.modules.iter().map(|m| self.body_state(m.body)).collect();
        let thrusts: Vec<f64> = self.modules.iter().map(SimModule::total_thrust).collect();
        for (i, m) in self.modules.iter_mut().enumerate() {
            let g = &m.params.geometry;
            let area = g.rotor_disk_area() * g.rotor_count as f64;
            let own_vi = aero::induced_velocity(thrusts[i], area, env.air_density).max(0.5);
            let ge = aero::ground_effect(g.rotor_diameter / 2.0, states[i].position.z);
            let mut wake = 0.0_f64;
            for (j, s) in states.iter().enumerate() {
                if j == i {
                    continue;
                }
                let d = s.position - states[i].position;
                let vi = aero::induced_velocity(thrusts[j], area, env.air_density);
                wake = wake.max(aero::wake_velocity(vi, g.circumradius(), d.xy().norm(), d.z));
            }
            m.inflow_factor = ge * (1.0 - wake / (2.0 * own_vi)).clamp(0.4, 1.0);
            let plan = 3f64.sqrt() / 2.0 * g.flat_to_flat.powi(2);
            m.extra_down_force = 0.5 * env.air_density * env.module_drag_coefficient * plan * wake * wake;
            let v_rel = self.wind_now - states[i].velocity;
            let drag = aero::body_drag(&env, v_rel, g.flat_to_flat, g.body_height);
            let body = &mut self.physics.bodies[m.body];
            body.reset_forces(true);
            body.reset_torques(true);
            body.add_force(to_rapier(&(drag - Vector3::new(0.0, 0.0, m.extra_down_force) + m.external_force)), true);
            m.apply_rotor_forces(body);
        }
    }

    fn update_latches(&mut self, dt: f64) {
        let rate = dt / dock::LATCH_TRAVEL_TIME;
        for m in &mut self.modules {
            for f in 0..6 {
                let target = match m.latch_command[f] {
                    hexa_core::docking::LatchCommand::Hold => 1.0,
                    hexa_core::docking::LatchCommand::Release => 0.0,
                };
                let p = &mut m.latch_position[f];
                *p += (target - *p).clamp(-rate, rate);
            }
        }
    }

    fn update_docks(&mut self) {
        let Some(stiff) = self.stiffness() else { return };
        let pitch = stiff.flat_to_flat + stiff.dock_gap;
        let states: Vec<BodyState> = self.modules.iter().map(|m| self.body_state(m.body)).collect();

        // New engagements: each adjacent pair has exactly one probe side.
        for i in 0..self.modules.len() {
            for j in 0..self.modules.len() {
                if i == j || (states[i].position - states[j].position).norm() > pitch + 0.06 {
                    continue;
                }
                for face in Face::ALL.into_iter().filter(|f| f.is_probe()) {
                    let (pi, pj) = (self.modules[i].id, self.modules[j].id);
                    if self.links.iter().any(|l| l.probe == pi && l.probe_face == face) {
                        continue;
                    }
                    if dock::can_engage(&states[i], face, &states[j], &stiff) {
                        let g = dock::face_geometry(&states[i], face, &states[j], &stiff);
                        self.first_contacts.push((self.time, g.lateral.norm(), g.angle));
                        self.links.push(DockLink {
                            probe: pi,
                            probe_face: face,
                            receptacle: pj,
                            latched: false,
                            broken: false,
                            slipped: false,
                            gap: g.gap,
                            lateral: g.lateral.norm(),
                            angle: g.angle,
                            force: Vector3::zeros(),
                            moment: Vector3::zeros(),
                        });
                    }
                }
            }
        }

        let t = self.time;
        let mut links = std::mem::take(&mut self.links);
        for l in &mut links {
            let (ia, ib) = (self.index[&l.probe], self.index[&l.receptacle]);
            let forward = self.modules[ia].latch_position[l.probe_face.index() as usize] > 0.9;
            let was = (l.latched, l.broken);
            let lf = dock::link_forces(l, &states[ia], &states[ib], &stiff, forward);
            let (ha, hb) = (self.modules[ia].body, self.modules[ib].body);
            let key = (l.probe, l.probe_face.index());
            // Both latched and unlatched links are explicit force laws (see `dock::link_forces`):
            // a latched pair is a 6-DoF spring-damper with the dock's stiffness and damping.
            self.physics.bodies[ha].add_force_at_point(to_rapier(&lf.force), to_rapier(&lf.at_a), true);
            self.physics.bodies[ha].add_torque(to_rapier(&lf.torque), true);
            self.physics.bodies[hb].add_force_at_point(to_rapier(&-lf.force), to_rapier(&lf.at_b), true);
            self.physics.bodies[hb].add_torque(to_rapier(&-lf.torque), true);
            if l.latched {
                let since = *self.latched_since.entry(key).or_insert(t);
                let settling = t - since < 0.05;
                let n = states[ia].rotation * {
                    let (nx, ny) = l.probe_face.normal();
                    Vector3::new(nx, ny, 0.0)
                };
                if !settling && l.force.dot(&n) > stiff.latch_retention {
                    // Tension pulls the balls out of their seat: the lock slips open. It may
                    // re-latch once the faces are seated again.
                    l.latched = false;
                    l.slipped = true;
                    self.link_overloads += 1;
                    self.events.push(format!(
                        "t={t:.3} dock {}:{} -> {} PULLED OUT ({:.0} N)",
                        l.probe,
                        l.probe_face.index(),
                        l.receptacle,
                        l.force.dot(&n)
                    ));
                }
            }
            if !l.latched {
                self.latched_since.remove(&key);
            }
            if (l.latched, l.broken) != was {
                let what = if l.broken {
                    "BROKE"
                } else if l.latched {
                    "latched"
                } else {
                    "unlatched"
                };
                self.events.push(format!("t={t:.3} dock {}:{} -> {} {what}", l.probe, l.probe_face.index(), l.receptacle));
            }
        }
        links.retain(|l| !dock::is_separated(l));
        self.links = links;
    }

    fn record_nav_history(&mut self) {
        let keep = self.cfg.sensors.nav_latency + 0.05;
        for i in 0..self.modules.len() {
            let nav = self.truth_nav(&self.modules[i]);
            let h = self.nav_history.entry(self.modules[i].id).or_default();
            h.push_back(nav);
            while h.front().is_some_and(|n| (nav.t_us - n.t_us) as f64 * 1e-6 > keep) {
                h.pop_front();
            }
        }
    }

    fn vehicle_transponder(&mut self) {
        if self.time < self.vehicle_tx_next {
            return;
        }
        self.vehicle_tx_next = self.time + 0.05;
        if let Some(state) = self.vehicle_state() {
            let env = hexa_proto::Envelope {
                version: hexa_proto::PROTOCOL_VERSION,
                src: hexa_proto::VEHICLE_ID,
                seq: (self.time * 20.0) as u32,
                sent_us: (self.time * 1e6) as u64,
                body: hexa_proto::Message::Vehicle(state),
            };
            let bytes = hexa_proto::encode(&env);
            let nodes = self.radio_nodes();
            let pos = state.position;
            self.network.broadcast(self.time, hexa_proto::VEHICLE_ID, pos, &bytes, &nodes, &mut self.net_rng);
        }
    }

    pub(crate) fn radio_nodes(&self) -> BTreeMap<ModuleId, Vector3<f64>> {
        self.modules.iter().filter(|m| m.radio_alive).map(|m| (m.id, from_rapier(self.physics.bodies[m.body].translation()))).collect()
    }
}

/// Most latched links one module can carry (one per face).
const LINKS_PER_BODY: f64 = 6.0;

/// Damping of a latched link from its damping ratio, limited to what the explicit force law can
/// carry at the physics step `dt`.
///
/// The link's forces are applied once per step (semi-implicit Euler), so a body under `n` links
/// is stable only while `n · c · dt / m_mode ≤ 1` for each damper. The translational damper acts
/// at the face anchor, `half` from the centre, and so also damps tilt: its mode mass is
/// `1 / (2/m + 2·half²/I)` (both bodies move). Above that limit the damping is clamped: the
/// joint is then less damped than `damping_ratio` asks, never unstable. The springs must be
/// stable on their own (`n · k · dt² / m_mode < 2`); parameters outside that panic, because no
/// clamp can make them physical.
pub(crate) fn explicit_lock_damping(mass: f64, ixx: f64, half: f64, d: &hexa_core::params::DockParams, dt: f64) -> (f64, f64) {
    let inv_t = 2.0 / mass + 2.0 * half * half / ixx;
    let inv_r = 2.0 / ixx;
    for (k, inv, what) in [(d.stiffness_translational, inv_t, "translational"), (d.stiffness_rotational, inv_r, "rotational")] {
        let w2dt2 = LINKS_PER_BODY * k * inv * dt * dt;
        assert!(w2dt2 < 2.0, "dock {what} stiffness {k} is unstable at dt {dt} s (n·k·dt²/m = {w2dt2:.2}); reduce dt");
    }
    let c_t = 2.0 * d.damping_ratio * (d.stiffness_translational * mass / 2.0).sqrt();
    let c_r = 2.0 * d.damping_ratio * (d.stiffness_rotational * ixx / 2.0).sqrt();
    let limit = |inv: f64| 1.0 / (LINKS_PER_BODY * dt * inv);
    (c_t.min(limit(inv_t)), c_r.min(limit(inv_r)))
}
