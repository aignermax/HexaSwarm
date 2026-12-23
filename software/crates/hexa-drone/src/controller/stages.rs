//! The stages in contact with the structure: final insertion, holding a slot, and release.

use std::collections::{BTreeMap, BTreeSet};

use hexa_core::Face;
use hexa_core::docking::DockState;
use hexa_core::formation::{Phase, Task};
use hexa_hal::{FlightCommand, NavState};
use nalgebra::Vector3;

use super::{Directive, DroneController, Stage, WITHDRAW_CLEAR, wrap_angle};
use crate::faces::FaceView;
use crate::insertion::{Insertion, InsertionConfig, Outcome, Pocket};
use crate::path::{self, Carrot};
use crate::platform;

/// Time constant (s) with which a docked module forgets the neighbours' correction and heading.
const DOCKED_RELAX: f64 = 3.0;

/// Descent rate of an emergency landing (m/s); REQ-SYS-006 allows up to 1.0.
const EMERGENCY_DESCENT: f64 = 0.5;
/// Height above touchdown (m) below which an emergency descent slows to `EMERGENCY_TOUCHDOWN`.
const EMERGENCY_FLARE_HEIGHT: f64 = 0.15;
const EMERGENCY_TOUCHDOWN: f64 = 0.15;

fn position(target: Vector3<f64>, yaw: f64, thrust_ff: f64) -> FlightCommand {
    FlightCommand::Position { position: target, velocity: Vector3::zeros(), accel: Vector3::zeros(), yaw, thrust_ff }
}

impl DroneController {
    /// On the ground. A module still latched into a structure must be all the way down before
    /// it lets go of its thrust, or its neighbours drop the last few centimetres with it.
    pub(super) fn touched_down(&self, nav: &NavState) -> bool {
        let margin = if self.faces.any_latched() { 0.01 } else { 0.06 };
        nav.position.z < self.params.geometry.body_height / 2.0 + margin && nav.velocity.norm() < 0.25
    }

    /// Emergency landing. Docked, the structure descends as one, each module keeping its share
    /// of the load (REQ-SYS-006): a plain land command would drop the load feed-forward and let
    /// the loaded modules sink faster than the rest. The last `EMERGENCY_FLARE_HEIGHT` is flown
    /// slowly, so modules touching down first do not jerk the rest of the structure. A free
    /// module that still carries load (a wheel on a module cut out of the structure) descends
    /// the same way; an unloaded free one simply lands.
    pub(super) fn emergency_descent(&mut self, nav: &NavState, d: &Directive, dt: f64) -> FlightCommand {
        if self.touched_down(nav) {
            self.set_stage(Stage::Landed);
        }
        if !self.faces.any_latched() && d.load_ff <= 0.0 {
            return FlightCommand::Land { descent_rate: EMERGENCY_DESCENT };
        }
        let ground = self.params.geometry.body_height / 2.0;
        let flare = ground + EMERGENCY_FLARE_HEIGHT;
        let at = |z: f64| Vector3::new(nav.position.x, nav.position.y, z);
        if let Some(c) = self.carrot.as_ref().filter(|c| c.finished() && c.speed > EMERGENCY_TOUCHDOWN) {
            let from = c.position();
            self.carrot = Some(Carrot::new(from, vec![Vector3::new(from.x, from.y, ground)], EMERGENCY_TOUCHDOWN));
        }
        let carrot = self.carrot.get_or_insert_with(|| {
            if nav.position.z > flare {
                Carrot::new(nav.position, vec![at(flare)], EMERGENCY_DESCENT)
            } else {
                Carrot::new(nav.position, vec![at(ground)], EMERGENCY_TOUCHDOWN)
            }
        });
        let (p, v) = carrot.advance(dt);
        FlightCommand::Position { position: p, velocity: v, accel: Vector3::zeros(), yaw: self.yaw_ref, thrust_ff: d.load_ff }
    }

    /// World position of each neighbour face seen on `faces` (from the face cameras).
    pub(super) fn neighbour_anchors(&self, nav: &NavState, views: &[FaceView; 6], faces: &BTreeSet<Face>) -> BTreeMap<Face, Vector3<f64>> {
        let half = self.params.geometry.flat_to_flat / 2.0;
        faces
            .iter()
            .filter_map(|f| {
                let o = views[f.index() as usize].observation.as_ref()?;
                let (nx, ny) = f.normal();
                Some((*f, nav.position + nav.attitude * (Vector3::new(nx, ny, 0.0) * half + o.offset)))
            })
            .collect()
    }

    /// Slot target of a docked module: the slot turned with the structure (see `platform`).
    fn slot_hold(&self, nav: &NavState, d: &Directive, slot: hexa_core::Axial) -> Vector3<f64> {
        let yaw_error = nav.attitude.euler_angles().2 - d.frame.yaw;
        platform::rigid_slot_target(&d.frame, slot, &d.occupied, yaw_error) + self.bias
    }

    pub(super) fn docking(
        &mut self,
        nav: &NavState,
        d: &Directive,
        views: &[FaceView; 6],
        visible: &BTreeSet<Face>,
        engage: &mut BTreeSet<Face>,
        dt: f64,
    ) -> FlightCommand {
        let slot = self.goal.expect("docking has a goal");
        if self.stage_time > self.cfg.dock_timeout {
            // Give up and report: the planner decides what to do with this module next.
            return self.abort_docking(nav, d);
        }
        let targets = Self::target_faces(d, slot);
        engage.extend(targets.iter().copied().filter(|f| visible.contains(f)));
        let all_bearing = !targets.is_empty() && targets.iter().all(|f| self.faces.state(*f).is_load_bearing());
        let pocket = Pocket {
            slot_world: d.frame.slot_world(slot),
            out: self.out_world(d, slot),
            targets: &targets,
            dock_gap: self.params.geometry.dock_gap,
            all_bearing,
        };
        let yaw0 = d.frame.yaw;
        let ins = self.insertion.get_or_insert_with(|| Insertion::new(InsertionConfig::default(), yaw0));
        let (target, yaw_t, outcome) = ins.step(nav, views, &pocket, dt);
        let (bias, yaw_ref) = (ins.bias, ins.yaw_ref);
        self.yaw_ref = yaw_t;
        match outcome {
            Outcome::Seated => {
                self.bias = bias;
                self.yaw_ref = yaw_ref;
                self.insertion = None;
                self.set_stage(Stage::Docked);
            }
            Outcome::Failed => return self.abort_docking(nav, d),
            Outcome::Continue => {}
        }
        position(target, yaw_t, 0.0)
    }

    /// Backs out of a pocket that could not be entered, releasing whatever caught.
    fn abort_docking(&mut self, nav: &NavState, d: &Directive) -> FlightCommand {
        self.phase = Phase::Failed;
        self.insertion = None;
        let slot = self.goal.expect("docking has a goal");
        let out = d.frame.slot_world(slot) + self.out_world(d, slot) * self.cfg.staging_distance;
        self.carrot = Some(Carrot::new(nav.position, vec![out], 0.15));
        // Every face that saw a partner backs away with its bolt retracted, so a probe that
        // touches a cone on the way out does not latch.
        let near: BTreeSet<Face> = Face::ALL.into_iter().filter(|f| self.faces.partner(*f).is_some()).collect();
        self.withdraw_from = Some((BTreeMap::new(), near));
        self.set_stage(Stage::Withdraw);
        position(nav.position, d.frame.yaw, 0.0)
    }

    pub(super) fn docked(
        &mut self,
        nav: &NavState,
        d: &Directive,
        visible: &BTreeSet<Face>,
        release: &BTreeSet<Face>,
        engage: &mut BTreeSet<Face>,
        dt: f64,
    ) -> FlightCommand {
        let slot = self.goal.expect("docked has a goal");
        // The structure is anchored by every module holding its absolute slot; following the
        // neighbours here would be circular and let the platform drift.
        let relax = 1.0 - (dt / DOCKED_RELAX).min(1.0);
        self.bias *= relax;
        // Heading: the road's. The yaw torques of all modules turn the structure back.
        self.yaw_ref = d.frame.yaw + wrap_angle(self.yaw_ref - d.frame.yaw) * relax;
        engage.extend(visible.iter().copied().filter(|f| !release.contains(f)));
        if matches!(self.task, Task::Join { .. } | Task::Recycle { .. }) {
            self.phase = Phase::Complete;
        }
        position(self.slot_hold(nav, d, slot), self.yaw_ref, d.load_ff)
    }

    /// Leaving the structure: hold the slot and keep carrying the load share until every face
    /// has let go, then back out along the outward direction.
    pub(super) fn releasing(
        &mut self,
        nav: &NavState,
        d: &Directive,
        views: &[FaceView; 6],
        visible: &BTreeSet<Face>,
        engage: &mut BTreeSet<Face>,
        release: &mut BTreeSet<Face>,
    ) -> FlightCommand {
        let from = match self.task {
            Task::Recycle { from, .. } | Task::Exchange { from } => from,
            _ => d.frame.cell_at(&nav.position),
        };
        let hold = position(self.slot_hold(nav, d, from), d.frame.yaw, d.load_ff);
        // Once a latch is opening the module is leaving: its own links no longer count as
        // structure, so the re-check cannot judge it any more and is not asked.
        let committed = Face::ALL.into_iter().any(|f| matches!(self.faces.state(f), DockState::Unlock | DockState::Depart));
        if !d.departure_ok && !committed {
            // Re-check failed: stay latched. After the timeout report failure and keep holding;
            // the planner turns a latched failure back into Hold of this slot.
            if self.stage_time >= self.cfg.release_timeout {
                self.phase = Phase::Failed;
            }
            engage.extend(visible.iter().copied());
            return hold;
        }
        release.extend(Face::ALL);
        let all_free = Face::ALL.into_iter().all(|f| matches!(self.faces.state(f), DockState::Free | DockState::Depart));
        if all_free && !self.faces.any_latched() {
            let engaged: BTreeSet<Face> = Face::ALL
                .into_iter()
                .filter(|f| {
                    let s = &views[f.index() as usize].sensing;
                    s.partner_visible && s.gap < WITHDRAW_CLEAR
                })
                .collect();
            // Back out straight along the probes, against the sum of the engaged face normals,
            // and relative to where the module is: probes at 60° to each other open both
            // cones only on their bisector, and any other direction drags a neighbour along by
            // its cone wall. A module whose probes face each other cannot leave sideways.
            let mut occ = d.occupied.clone();
            occ.remove(&from);
            let away = path::withdraw_direction(&d.frame, &engaged).map(|dir| dir * self.cfg.withdraw_distance).unwrap_or_else(|| {
                path::staging(&d.frame, from, &occ, self.side_of(d, from), self.cfg.withdraw_distance) - d.frame.slot_world(from)
            });
            self.carrot = Some(Carrot::new(nav.position, vec![nav.position + away], 0.05));
            self.withdraw_from = Some((self.neighbour_anchors(nav, views, &engaged), engaged));
            self.set_stage(Stage::Withdraw);
        }
        hold
    }
}
