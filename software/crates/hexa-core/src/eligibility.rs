//! When may a module leave the structure? (REQ-SW-007)
//!
//! A module may depart only if every rule holds. The rules are deliberately conservative: a
//! successful leader election says nothing about physical safety, so the coordinator must
//! pass this check for each departure, and the departing module re-checks it locally.

use std::collections::BTreeSet;

use serde::{Deserialize, Serialize};

use crate::graph::StructureGraph;
use crate::hex::{Axial, Face};
use crate::ids::ModuleId;
use crate::params::ModuleParams;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Ineligible {
    /// The module has no slot in the structure.
    NotInStructure,
    /// A dock of the module is still engaging (Approach to Verify) or faulted.
    NotSettled,
    /// A wheel stands on the module now or within the look-ahead horizon.
    UnderWheel,
    /// Another departure is in progress next to it or in the same structure beyond the limit.
    ConcurrentDeparture,
    /// The remaining load-bearing structure would fall apart.
    WouldSplitStructure,
    /// A module under a wheel would keep fewer load-bearing links than required.
    WheelSupportTooWeak,
    /// The remaining modules could not carry the payload with the required margin.
    InsufficientThrustMargin,
    /// The vehicle has been seen but its state is no longer current: where the wheels are is
    /// unknown, so nothing may leave.
    VehicleStateStale,
    /// Neighbours on opposite faces: with fixed probes no direction pulls every probe out.
    Trapped,
}

#[derive(Clone, Debug)]
pub struct DepartureContext<'a> {
    pub graph: &'a StructureGraph,
    /// Cells under or about to be under a wheel.
    pub wheel_cells: &'a BTreeSet<Axial>,
    /// Payload weight resting on the structure (N).
    pub payload_weight: f64,
    pub module: &'a ModuleParams,
    /// Modules already unloading, undocking or departing.
    pub departing: &'a BTreeSet<ModuleId>,
    /// Fraction of maximum thrust kept for control authority (e.g. 0.3).
    pub thrust_reserve: f64,
    /// Required ratio of spare thrust to payload weight (e.g. 1.5).
    pub load_margin: f64,
    /// Load-bearing links a wheel module must keep (e.g. 2).
    pub min_wheel_links: usize,
    pub max_concurrent: usize,
}

pub fn check_departure(m: ModuleId, ctx: &DepartureContext) -> Result<(), Ineligible> {
    let g = ctx.graph;
    let slot = g.slot(m).ok_or(Ineligible::NotInStructure)?;
    // Checked again during the module's own release, so its release states must not refuse it.
    if !g.is_settled_for_departure(m) {
        return Err(Ineligible::NotSettled);
    }
    if ctx.wheel_cells.contains(&slot) {
        return Err(Ineligible::UnderWheel);
    }
    // The structure the module leaves: itself plus what its neighbours carry. Built from its
    // neighbours, because its own links stop being load-bearing once it starts to unload.
    let mut component: BTreeSet<ModuleId> = g.load_bearing_component(m, None);
    for n in g.latched_neighbors(m) {
        component.extend(g.load_bearing_component(n, Some(m)));
    }
    let busy_here = ctx.departing.iter().filter(|d| **d != m && component.contains(d)).count();
    let busy_adjacent = ctx.departing.iter().filter(|d| **d != m).any(|d| g.slot(*d).is_some_and(|s| s.distance(slot) <= 1));
    if busy_adjacent || busy_here >= ctx.max_concurrent {
        return Err(Ineligible::ConcurrentDeparture);
    }

    // Structure after removal: every other member must still hang together.
    let remaining: BTreeSet<ModuleId> = component.iter().copied().filter(|x| *x != m).collect();
    if let Some(&anchor) = remaining.iter().next()
        && g.load_bearing_component(anchor, Some(m)).len() != remaining.len()
    {
        return Err(Ineligible::WouldSplitStructure);
    }
    // Geometry, not latch state: a fixed probe pins the module to any neighbour whose
    // receptacle it sits in, latched or not.
    let neighbours: BTreeSet<Face> = Face::ALL.into_iter().filter(|f| g.module_at(slot.neighbor(*f)).is_some()).collect();
    if !Face::can_back_out_of(&neighbours) {
        return Err(Ineligible::Trapped);
    }

    // Modules carrying wheels keep enough load paths.
    for w in remaining.iter().filter(|x| g.slot(**x).is_some_and(|s| ctx.wheel_cells.contains(&s))) {
        let links = g.load_bearing_neighbors(*w).iter().filter(|(_, n)| *n != m).count();
        if links < ctx.min_wheel_links {
            return Err(Ineligible::WheelSupportTooWeak);
        }
    }

    // Thrust margin of what stays, counting modules still busy departing as contributing nothing.
    let carrying = remaining.iter().filter(|x| !ctx.departing.contains(x)).count() as f64;
    let spare = carrying * ctx.module.spare_thrust(ctx.thrust_reserve);
    if ctx.payload_weight > 0.0 && spare < ctx.payload_weight * ctx.load_margin {
        return Err(Ineligible::InsufficientThrustMargin);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::graph::fixtures::docked_platform;
    use crate::params::fixtures;

    fn strip(n: i32) -> Vec<Axial> {
        (0..n).flat_map(|q| [Axial::new(q, 0), Axial::new(q, 1)]).collect()
    }

    fn ctx<'a>(
        g: &'a StructureGraph,
        wheels: &'a BTreeSet<Axial>,
        p: &'a ModuleParams,
        busy: &'a BTreeSet<ModuleId>,
        payload: f64,
    ) -> DepartureContext<'a> {
        DepartureContext {
            graph: g,
            wheel_cells: wheels,
            payload_weight: payload,
            module: p,
            departing: busy,
            thrust_reserve: 0.3,
            load_margin: 1.5,
            min_wheel_links: 2,
            max_concurrent: 1,
        }
    }

    #[test]
    fn rear_corner_of_a_strip_may_leave() {
        let g = docked_platform(&strip(4));
        let p = fixtures::module();
        let wheels = BTreeSet::from([Axial::new(2, 0), Axial::new(2, 1)]);
        let none: BTreeSet<ModuleId> = BTreeSet::new();
        assert_eq!(check_departure(ModuleId(0), &ctx(&g, &wheels, &p, &none, 25.0)), Ok(()));
    }

    #[test]
    fn module_under_a_wheel_may_not_leave() {
        let g = docked_platform(&strip(4));
        let p = fixtures::module();
        let wheels = BTreeSet::from([Axial::new(0, 0)]);
        let none: BTreeSet<ModuleId> = BTreeSet::new();
        assert_eq!(check_departure(ModuleId(0), &ctx(&g, &wheels, &p, &none, 25.0)), Err(Ineligible::UnderWheel));
    }

    #[test]
    fn cut_vertex_may_not_leave() {
        let g = docked_platform(&[Axial::new(0, 0), Axial::new(1, 0), Axial::new(2, 0)]);
        let p = fixtures::module();
        let none: BTreeSet<ModuleId> = BTreeSet::new();
        assert_eq!(check_departure(ModuleId(1), &ctx(&g, &BTreeSet::new(), &p, &none, 0.0)), Err(Ineligible::WouldSplitStructure));
    }

    #[test]
    fn one_departure_at_a_time_and_never_next_to_another() {
        let g = docked_platform(&strip(4));
        let p = fixtures::module();
        let busy = BTreeSet::from([ModuleId(7)]);
        assert_eq!(check_departure(ModuleId(0), &ctx(&g, &BTreeSet::new(), &p, &busy, 0.0)), Err(Ineligible::ConcurrentDeparture));
    }

    #[test]
    fn heavy_payload_blocks_departure() {
        let g = docked_platform(&strip(2));
        let p = fixtures::module();
        let none: BTreeSet<ModuleId> = BTreeSet::new();
        let heavy = 3.0 * p.spare_thrust(0.3);
        assert_eq!(check_departure(ModuleId(0), &ctx(&g, &BTreeSet::new(), &p, &none, heavy)), Err(Ineligible::InsufficientThrustMargin));
    }

    #[test]
    fn module_mid_docking_is_not_settled() {
        use crate::docking::DockState;
        use crate::graph::FaceReport;
        use crate::hex::Face;
        let mut g = docked_platform(&strip(3));
        let f = Face::new(0).unwrap();
        g.report_face(ModuleId(0), f, FaceReport { partner: Some(ModuleId(2)), state: DockState::Verify });
        let p = fixtures::module();
        let none: BTreeSet<ModuleId> = BTreeSet::new();
        assert_eq!(check_departure(ModuleId(0), &ctx(&g, &BTreeSet::new(), &p, &none, 0.0)), Err(Ineligible::NotSettled));
    }

    #[test]
    fn a_module_already_unloading_stays_eligible() {
        // The drone re-checks its departure while it releases; its own Unload must not abort it.
        use crate::docking::DockState;
        use crate::graph::FaceReport;
        use crate::hex::Face;
        let mut g = docked_platform(&strip(3));
        g.report_face(ModuleId(0), Face::new(0).unwrap(), FaceReport { partner: Some(ModuleId(2)), state: DockState::Unload });
        let p = fixtures::module();
        let none: BTreeSet<ModuleId> = BTreeSet::new();
        assert_eq!(check_departure(ModuleId(0), &ctx(&g, &BTreeSet::new(), &p, &none, 0.0)), Ok(()));
    }

    #[test]
    fn thrust_margin_counts_the_structure_a_module_is_unloading_from() {
        use crate::docking::DockState;
        use crate::graph::FaceReport;
        let mut g = docked_platform(&strip(3));
        // Module 0 has started to unload every link; the rest of the platform still carries.
        for f in crate::hex::Face::ALL {
            if let Some(r) = g.face(ModuleId(0), f) {
                g.report_face(ModuleId(0), f, FaceReport { state: DockState::Unload, ..r });
            }
        }
        let p = fixtures::module();
        let none: BTreeSet<ModuleId> = BTreeSet::new();
        let payload = p.spare_thrust(0.3) * 2.0;
        assert_eq!(check_departure(ModuleId(0), &ctx(&g, &BTreeSet::new(), &p, &none, payload)), Ok(()));
    }
}
