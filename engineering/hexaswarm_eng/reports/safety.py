"""Demonstrator downwash, noise statement and cost."""

from __future__ import annotations

from typing import Any

from ..aerodynamic import momentum
from ..aerodynamic.propeller import Propeller
from ..aerodynamic.system import PropulsionConfig, hover_point
from ..electrical import cost
from ..electrical.closure import evaluate
from ..feasibility import environment
from ..params import Params


def build(p: Params) -> dict[str, Any]:
    cfg = PropulsionConfig.from_params(p)
    prop = Propeller.from_params(p)
    m = evaluate(p, int(p("battery.parallel"))).module_mass
    m_car = float(p("payload.vehicle_mass"))
    out: dict[str, Any] = {"downwash": {}}
    for name, mass in (("free_module", m), ("platform_7_loaded", m + m_car / 7), ("platform_19_loaded", m + m_car / 19)):
        hp = hover_point(cfg, prop, mass)
        w = momentum.wake_velocity(hp.thrust_per_rotor, cfg.rho, prop.area)
        out["downwash"][name] = {"disk_loading_Pa": hp.disk_loading, "wake_velocity": w, "wake_dynamic_pressure_Pa": 0.5 * cfg.rho * w**2,
                                 "beaufort": environment.beaufort(w), "beaufort_name": environment.BEAUFORT_NAMES[environment.beaufort(w)]}
    out["noise"] = {
        "rotors_single": 6, "rotors_7": 42, "rotors_19": 114,
        "db_7_over_single_module": float(environment.incoherent_sum_db(7)),
        "db_19_over_single_module": float(environment.incoherent_sum_db(19)),
        "db_change_5m_to_20m": environment.spreading_db(5.0, 20.0),
    }
    c, items = cost.demonstrator_module(p)
    out["cost"] = {"module": c.__dict__, "items": items,
                   "swarm_7": {k: 7 * v for k, v in c.__dict__.items()}, "swarm_19": {k: 19 * v for k, v in c.__dict__.items()}}
    return out
