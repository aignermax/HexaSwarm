"""Load factor the pack allows within its continuous current limit (REQ-ELEC-004)."""

from __future__ import annotations

from ..aerodynamic.propeller import Propeller
from ..aerodynamic.system import PropulsionConfig, hover_point
from ..params import Params
from .pack import Pack


def reserve_soc(pack: Pack) -> float:
    """State of charge at the 20 % reserve of usable energy."""
    return 1.0 - pack.usable_fraction * (1.0 - pack.reserve_fraction)


def max_load_factor(p: Params, mass: float, soc: float) -> float:
    """Largest load factor (thrust / weight) whose battery power stays within the pack's
    continuous current at the given state of charge (bisection, 50 steps)."""
    pack, cfg, prop = Pack.from_params(p), PropulsionConfig.from_params(p), Propeller.from_params(p)
    lo, hi = 1.0, float(p("battery_model.manoeuvre_load_factor"))
    for _ in range(50):
        mid = 0.5 * (lo + hi)
        i = pack.pack_current(hover_point(cfg, prop, mass, mid).battery_power, soc)
        lo, hi = (mid, hi) if i == i and i <= pack.current_limit else (lo, mid)
    return lo
