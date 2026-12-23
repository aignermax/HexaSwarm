//! Developer trace: `HX_TRACE=<module id>[,from,to]` prints the dock geometry of one module
//! (simulation truth) every companion cycle. Off unless the variable is set.

use hexa_core::{Face, ModuleId};
use hexa_sim::dock::{DockStiffness, face_geometry};

use crate::runner::Session;

pub fn trace(s: &Session) {
    let Ok(spec) = std::env::var("HX_TRACE") else { return };
    let mut it = spec.split(',');
    let id = ModuleId(it.next().and_then(|v| v.parse().ok()).unwrap_or(0));
    let from: f64 = it.next().and_then(|v| v.parse().ok()).unwrap_or(0.0);
    let to: f64 = it.next().and_then(|v| v.parse().ok()).unwrap_or(f64::MAX);
    let t = s.world.time;
    if t < from || t > to {
        return;
    }
    let Some(me) = s.world.module(id) else { return };
    let a = s.world.body_state(me.body);
    let g = &me.params.geometry;
    let st = DockStiffness {
        k_t: 0.0,
        k_r: 0.0,
        c_t: 0.0,
        c_r: 0.0,
        c_t_lock: 0.0,
        c_r_lock: 0.0,
        latch_retention: 0.0,
        zeta: 0.0,
        capture_radius: 0.0,
        cone_tan: 0.0,
        ejector_force: 0.0,
        ejector_stroke: 0.0,
        flat_to_flat: g.flat_to_flat,
        dock_gap: g.dock_gap,
    };
    let tel = s.software.get(&id).map(|sw| sw.telemetry());
    let mut line = format!("t={t:.2} M{:02} p=({:.3},{:.3},{:.3})", id.0, a.position.x, a.position.y, a.position.z);
    if let Some(tel) = tel {
        line += &format!(" {:?}/{:?} docks={:?}", tel.stage, tel.task, tel.faces.map(|f| f.state));
        if let Some(n) = s.software.get(&id).and_then(|sw| sw.debug_line()) {
            line += &format!(" [{n}]");
        }
    }
    for f in Face::ALL {
        for o in &s.world.modules {
            if o.id == id {
                continue;
            }
            let b = s.world.body_state(o.body);
            let fp = face_geometry(&a, f, &b, &st);
            if fp.gap.abs() < 0.15 && fp.lateral.norm() < 0.1 {
                line += &format!(" | f{} M{:02} gap={:.4} lat={:.4} ang={:.3}", f.index(), o.id.0, fp.gap, fp.lateral.norm(), fp.angle);
            }
        }
    }
    eprintln!("{line}");
}
