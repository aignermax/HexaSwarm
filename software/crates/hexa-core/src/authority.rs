//! Movement authority: how far the vehicle may drive (REQ-SAFE-002).
//!
//! As in railway signalling, the structure grants the vehicle a station up to which the road is
//! ready, and the vehicle must be able to stop before it. A cell is ready when a module sits in
//! it, holds at least `min_links` load-bearing links (the rule for a module under a wheel,
//! `PlannerConfig::min_wheel_links`) and is not leaving (no dock unloading, unlocking or
//! departing). A faulted or re-capturing dock does not make the cell unready while the other
//! links hold: whether the structure can carry on is the emergency check's call. The authority ends half a pitch before the centre of the
//! first cell ahead of the vehicle that is not ready: the deck plate of the last ready cell
//! reaches that far.

use crate::docking::DockState;
use crate::graph::StructureGraph;
use crate::hex::{Axial, Face};
use crate::road::{RoadFrame, RoadLayout};
use nalgebra::{Vector2, Vector3};

/// Is the module in `cell` ready to carry a wheel?
pub fn cell_ready(graph: &StructureGraph, cell: Axial, min_links: usize) -> bool {
    graph.module_at(cell).is_some_and(|m| {
        let leaving = Face::ALL
            .into_iter()
            .any(|f| graph.face(m, f).is_some_and(|r| matches!(r.state, DockState::Unload | DockState::Unlock | DockState::Depart)));
        !leaving && graph.load_bearing_neighbors(m).len() >= min_links.max(1)
    })
}

/// Furthest station (m along the road) the vehicle's front axle may reach, scanning forward from
/// the section that holds `front`. The road's end when every cell ahead is ready.
pub fn movement_authority(layout: &RoadLayout, graph: &StructureGraph, front: f64, min_links: usize) -> f64 {
    let half = layout.pitch / 2.0;
    for section in layout.sections.iter().filter(|s| s.station + layout.pitch > front) {
        let missing = section
            .cells
            .iter()
            .filter(|c| !cell_ready(graph, **c, min_links))
            .map(|c| layout.station_of_cell(*c) - half)
            .fold(f64::INFINITY, f64::min);
        if missing.is_finite() {
            return missing;
        }
    }
    layout.length()
}

/// Mean horizontal offset (lattice plane, m) of the docked modules from their nominal slots.
/// The structure floats a few centimetres off the lattice, and the vehicle on it moves with it,
/// so the authority is shifted by it before it is handed to the vehicle.
pub fn deck_offset(frame: &RoadFrame, placed: impl IntoIterator<Item = (Axial, Vector3<f64>)>) -> Vector2<f64> {
    let (sum, n) = placed.into_iter().fold((Vector2::zeros(), 0usize), |(sum, n), (slot, p)| {
        (sum + (frame.world_to_local(&p) - frame.world_to_local(&frame.slot_world(slot))), n + 1)
    });
    if n == 0 { Vector2::zeros() } else { sum / n as f64 }
}

/// The authority as the vehicle measures it (stations of its own world position): the
/// lattice authority moved along the road by the deck offset.
pub fn authority_on_deck(layout: &RoadLayout, lattice_authority: f64, offset: Vector2<f64>) -> f64 {
    let (_, tangent) = layout.point_at(lattice_authority.min(layout.length()));
    lattice_authority + offset.dot(&tangent)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ModuleId;
    use crate::graph::FaceReport;
    use crate::graph::fixtures::docked_platform;

    const PITCH: f64 = 0.504;

    /// Road cells of the first `n` sections of a 4 m straight road.
    fn road(n: usize) -> (RoadLayout, Vec<Axial>) {
        let layout = RoadLayout::straight(4.0, PITCH);
        let cells = layout.sections.iter().take(n).flat_map(|s| s.cells.clone()).collect();
        (layout, cells)
    }

    #[test]
    fn a_complete_road_grants_its_full_length() {
        let (layout, cells) = road(usize::MAX);
        let g = docked_platform(&cells);
        assert_eq!(movement_authority(&layout, &g, 0.5, 2), layout.length());
    }

    #[test]
    fn the_authority_ends_at_the_deck_edge_before_the_first_empty_cell() {
        let (layout, cells) = road(4);
        let g = docked_platform(&cells);
        let next = &layout.sections[4];
        let edge = next.cells.iter().map(|c| layout.station_of_cell(*c)).fold(f64::INFINITY, f64::min) - PITCH / 2.0;
        let a = movement_authority(&layout, &g, 0.5, 2);
        assert!((a - edge).abs() < 1e-9, "{a} vs {edge}");
        // The last ready cell's plate reaches at least to the authority.
        let last_ready = cells.iter().map(|c| layout.station_of_cell(*c)).fold(f64::MIN, f64::max);
        assert!(a <= last_ready + PITCH / 2.0 + 1e-9);
    }

    #[test]
    fn a_module_still_docking_on_its_second_face_is_not_road_yet() {
        let (layout, cells) = road(5);
        let mut g = docked_platform(&cells);
        // The newest module at the front hangs on one link and is still capturing the other.
        let front = *cells.iter().max_by(|a, b| layout.station_of_cell(**a).total_cmp(&layout.station_of_cell(**b))).unwrap();
        let m = g.module_at(front).unwrap();
        let links = g.load_bearing_neighbors(m);
        assert_eq!(links.len(), 2);
        let (face, partner) = links[0];
        g.report_face(m, face, FaceReport { partner: Some(partner), state: DockState::Capture });
        let a = movement_authority(&layout, &g, 0.5, 2);
        assert!((a - (layout.station_of_cell(front) - PITCH / 2.0)).abs() < 1e-9, "{a}");
    }

    #[test]
    fn a_module_without_a_load_bearing_link_is_not_road() {
        let (layout, mut cells) = road(3);
        let g0 = docked_platform(&cells);
        // A lone module two sections further on sits in its slot but is not docked to anything.
        let lone = layout.sections[5].cells[0];
        cells.push(lone);
        let mut g = g0.clone();
        g.set_slot(ModuleId(99), Some(lone));
        assert!(!cell_ready(&g, lone, 2));
        assert!(movement_authority(&layout, &g, 0.2, 2) < layout.station_of_cell(lone));
    }

    #[test]
    fn nothing_ready_under_the_front_axle_grants_nothing_beyond_it() {
        let (layout, _) = road(0);
        let g = StructureGraph::new();
        assert!(movement_authority(&layout, &g, 1.0, 2) <= 1.0);
    }

    #[test]
    fn a_faulted_dock_leaves_its_module_carrying_and_an_undocking_one_does_not() {
        let (layout, cells) = road(6);
        let mut g = docked_platform(&cells);
        // A module in the middle of the road: three or four links.
        let cell = cells[6];
        let m = g.module_at(cell).unwrap();
        let (face, partner) = g.load_bearing_neighbors(m)[0];
        assert!(g.load_bearing_neighbors(m).len() >= 3);
        g.report_face(m, face, FaceReport { partner: Some(partner), state: DockState::Fault });
        assert!(cell_ready(&g, cell, 2));
        g.report_face(m, face, FaceReport { partner: Some(partner), state: DockState::Unload });
        assert!(!cell_ready(&g, cell, 2));
        let _ = layout;
    }

    #[test]
    fn the_authority_moves_with_the_deck() {
        let layout = RoadLayout::straight(4.0, PITCH);
        let frame = RoadFrame { origin: Vector3::new(1.0, -2.0, 0.6), yaw: 0.4, pitch: PITCH };
        let shift = Vector2::new(0.05, -0.02);
        let world = |slot: Axial| frame.slot_world(slot) + frame.local_to_world(shift) - frame.local_to_world(Vector2::zeros());
        let placed = [Axial::new(0, 0), Axial::new(1, 0), Axial::new(0, 1)].map(|s| (s, world(s)));
        let off = deck_offset(&frame, placed);
        assert!((off - shift).norm() < 1e-9, "{off:?}");
        // Along a straight road only the along-road part moves the authority.
        assert!((authority_on_deck(&layout, 2.0, off) - 2.05).abs() < 1e-9);
        assert_eq!(deck_offset(&frame, []), Vector2::zeros());
    }
}
