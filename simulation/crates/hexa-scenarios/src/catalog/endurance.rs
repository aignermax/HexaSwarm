//! Energy (S18, S19): weak batteries and the exchange of a depleted module.

use hexa_core::ModuleId;
use hexa_sim::faults::Fault;

use super::vehicle::{crossing, crossing_criteria};
use crate::common::*;
use crate::params::Parameters;
use crate::setup::{Event, Setup};

/// S18: a crossing with every module at 45 % charge and three of them with packs that hold only
/// 60 % of that (aged cells). The crossing must still succeed, no module may dip into its
/// reserve, and none of the weak ones may be pulled out from under the vehicle.
pub fn s18_reduced_battery(p: &Parameters, seed: u64) -> Setup {
    let mut s = crossing(
        "S18",
        "Crossing on reduced battery capacity",
        "S06 with every module at 45 % charge; modules 2, 5 and 8 have aged packs at 60 % of that, below the exchange threshold with no spare to replace them. The crossing must succeed without any module reaching its reserve or leaving the road.",
        p,
        seed,
        3.0,
        0.3,
    );
    for m in &mut s.modules {
        m.energy = 0.45;
    }
    for id in [2, 5, 8] {
        s = s.at(0.0, Event::Fault(Fault::BatteryCapacity { module: ModuleId(id), factor: 0.6 }));
    }
    crossing_criteria(s, p, 2.3).expect(no_broken_links()).expect(crit("no module reached its reserve", "REQ-ELEC-003", |m| {
        (m.min_energy > 0.0, format!("lowest energy above reserve {:.0} %", m.min_energy * 100.0))
    }))
}

/// S19: the module at the front end of a held platform reports a nearly empty pack. The planner
/// sends it out and a charged spare into its slot, while the platform holds. (A module between
/// neighbours on opposite faces cannot back out with fixed probes; see ADR-0008.)
pub fn s19_depleted_module_exchange(p: &Parameters, seed: u64) -> Setup {
    let mut s = base(
        "S19",
        "Replacement of a depleted module",
        "An eight-module platform with two charged spares on their pads. At 5 s the front module's pack drops to 30 % (a failing cell); it falls below the exchange threshold, it lands on a pad and a spare takes its slot.",
        p,
        seed,
    );
    let cells = road_cells(&s, 0.0, 2.0);
    s = with_platform(s, &cells, 2, 1.0);
    s.duration = 90.0;
    s.stop_when_passed = true;
    let n = cells.len();
    let front = (cells.len() - 1) as u16;
    s.at(5.0, Event::Fault(Fault::BatteryCapacity { module: ModuleId(front), factor: 0.3 }))
        .expect(no_crash())
        .expect(no_broken_links())
        .expect(crit("depleted module exchanged", "REQ-SYS-005", |m| {
            (m.completed_exchanges >= 1, format!("{} exchanges", m.completed_exchanges))
        }))
        .expect(crit("platform complete after the exchange", "REQ-SYS-005", move |m| {
            (m.docked_modules_end >= n, format!("{}/{n} docked", m.docked_modules_end))
        }))
        .expect(crit("no module reached its reserve", "REQ-ELEC-003", |m| {
            (m.min_energy > 0.0, format!("lowest energy above reserve {:.0} %", m.min_energy * 100.0))
        }))
        .expect(tilt_within_limit())
}
