//! Metric sampling at 100 Hz from simulation truth (never from what the software believes).

use std::collections::HashMap;

use hexa_core::ModuleId;
use nalgebra::Vector3;

use crate::runner::Session;

const DT: f64 = 0.01;

pub fn sample(s: &mut Session) {
    let w = &s.world;
    let m = &mut s.metrics;

    // Dock links.
    let mut latched = 0;
    for l in &w.links {
        if l.latched && !l.broken {
            latched += 1;
            m.max_link_force = m.max_link_force.max(l.force.norm());
            m.max_link_moment = m.max_link_moment.max(l.moment.norm());
        }
    }
    m.links_broken = w.links.iter().filter(|l| l.broken).count() + w.link_overloads;
    m.max_latched_links = m.max_latched_links.max(latched);
    m.latched_links_end = latched;

    // Modules.
    let body_of: HashMap<_, ModuleId> = w.modules.iter().map(|sm| (sm.body, sm.id)).collect();
    let mut docked = 0;
    let mut crashed = Vec::new();
    let mut min_energy: f64 = 1.0;
    let mut slot_error: f64 = 0.0;
    for sm in &w.modules {
        let b = w.body_state(sm.body);
        min_energy = min_energy.min(sm.battery.fraction_above_reserve());
        let up = b.rotation * Vector3::z();
        if b.position.z < 0.12 && (b.velocity.z < -2.5 || up.z < 0.5) {
            crashed.push(sm.id);
        }
        let docked_here = s.software.get(&sm.id).is_some_and(|sw| {
            let t = sw.telemetry();
            t.stage == hexa_drone::Stage::Docked && t.faces.iter().any(|f| f.state.is_load_bearing())
        });
        let held = s.software.get(&sm.id).and_then(|sw| {
            let t = sw.telemetry();
            (t.stage == hexa_drone::Stage::Docked).then(|| t.task.target_slot()).flatten()
        });
        if let Some(slot) = held {
            slot_error = slot_error.max((b.position - s.setup.frame.slot_world(slot)).norm());
        }
        if docked_here {
            docked += 1;
            let tilt = up.z.clamp(-1.0, 1.0).acos();
            if tilt > m.max_platform_tilt {
                m.max_platform_tilt = tilt;
                m.values.insert("max_tilt_module".into(), f64::from(sm.id.0));
                m.values.insert("max_tilt_time".into(), w.time);
            }
            m.max_height_error = m.max_height_error.max((b.position.z - s.setup.frame.origin.z).abs());
            let sat = sm.rotor_thrust.iter().fold(0.0f64, |a, t| a.max(*t)) / sm.params.rotor.thrust_max;
            m.max_saturation = m.max_saturation.max(sat);
        }
    }
    m.docked_modules_end = docked;
    m.values.insert("final_slot_error".into(), slot_error);
    m.min_energy = m.min_energy.min(min_energy);

    // Vehicle.
    if let (Some(v), Some(state)) = (w.vehicle.as_ref(), w.vehicle_state()) {
        m.vehicle_end_x = state.position.x;
        m.vehicle_max_speed = m.vehicle_max_speed.max(state.speed.abs());
        m.vehicle_min_z = m.vehicle_min_z.min(state.position.z);
        let mut unsupported = false;
        for wc in &v.wheels {
            m.max_wheel_load = m.max_wheel_load.max(wc.normal_force);
            if !wc.in_contact {
                // Wheel in the air (bump, transition): not a support failure by itself.
                m.wheel_airborne_time += DT / 4.0;
                continue;
            }
            let cell = s.setup.frame.cell_at(&wc.point);
            if !s.setup.layout.contains(cell) {
                continue;
            }
            let on_module = wc.in_contact
                && wc
                    .ground
                    .and_then(|g| body_of.get(&g))
                    .is_some_and(|id| s.software.get(id).is_some_and(|sw| sw.telemetry().faces.iter().any(|f| f.state.is_load_bearing())));
            let on_abutment = wc.in_contact && wc.ground.is_none() && wc.point.z > 0.05;
            if !on_module && !on_abutment {
                unsupported = true;
                if m.notes.len() < 400 && m.unsupported_wheel_time < 0.3 {
                    let what = wc.ground.and_then(|g| body_of.get(&g)).map(|id| format!("{id}")).unwrap_or_else(|| "static/none".into());
                    m.notes.push(format!(
                        "{:.2}s wheel at ({:.2},{:.2},{:.2}) cell {},{} contact={} on {what} unsupported",
                        w.time, wc.point.x, wc.point.y, wc.point.z, cell.q, cell.r, wc.in_contact
                    ));
                }
            }
        }
        if unsupported {
            m.unsupported_wheel_time += DT;
        }
    }
    let st = &w.network.stats;
    m.network_loss_rate = st.lost as f64 / (st.sent.max(1)) as f64;

    for id in crashed {
        s.crashed().insert(id);
    }
}
