//! Recording frames: the physical frame from the simulation plus what each module's own
//! software reports (role, task, term, dock states, who it hears).

use hexa_core::formation::Task;
use hexa_proto::Role;
use hexa_sim::recording::Frame;

use crate::runner::Session;

pub fn task_label(t: &Task) -> String {
    match t {
        Task::Standby => "standby".into(),
        Task::Join { slot } => format!("join {},{}", slot.q, slot.r),
        Task::Hold { slot } => format!("hold {},{}", slot.q, slot.r),
        Task::Recycle { from, to } => format!("recycle {},{}→{},{}", from.q, from.r, to.q, to.r),
        Task::Exchange { from } => format!("exchange {},{}", from.q, from.r),
        Task::Emergency => "emergency".into(),
    }
}

pub fn frame(s: &mut Session) -> Frame {
    let mut f = s.world.frame();
    for m in &mut f.modules {
        let Some(sw) = s.software.get(&hexa_core::ModuleId(m.id)) else { continue };
        let tel = sw.telemetry();
        m.role = match tel.role {
            Role::Coordinator => "coordinator",
            Role::Candidate => "candidate",
            Role::Follower => "follower",
        }
        .into();
        m.task = format!("{} · {:?}", task_label(&tel.task), tel.stage).to_lowercase();
        m.term = tel.term;
        m.docks = std::array::from_fn(|i| format!("{:?}", tel.faces[i].state));
        for h in &tel.heard {
            if h.0 > m.id {
                f.comms.push((m.id, h.0));
            }
        }
    }
    for e in &f.events {
        if s.metrics.notes.len() < 400 {
            s.metrics.notes.push(format!("{:.2}s {e}", f.t));
        }
    }
    f
}
