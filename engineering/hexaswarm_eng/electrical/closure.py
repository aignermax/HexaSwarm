"""Mass closure and battery sizing of the HX-500 module (REQ-ELEC-001/002/004, REQ-PROP-002).

Two views:

1. Discrete: for each parallel count ``P`` the bottom-up mass budget gives the module mass;
   hover power, currents, thrust-to-weight and endurance follow. This shows the optimum:
   endurance ``t ~ m_b / (m_0 + m_b)^1.5`` peaks at ``m_b = 2 m_0`` (``d t/d m_b = 0``),
   so battery beyond the optimum reduces endurance.
2. Continuous: battery mass for a required endurance, found by fixed-point iteration
   ``m_b,k+1 = E(m_0 + m_b,k) / e_pack`` until the change is below 0.1 % (REQ-ELEC-001).
"""

from __future__ import annotations

from dataclasses import dataclass

from ..aerodynamic.propeller import Propeller
from ..aerodynamic.system import PropulsionConfig, hover_point, max_thrust_installed
from ..module import battery_mass, module_mass_budget
from ..params import Params
from .pack import Pack, discharge_constant_power


@dataclass(frozen=True)
class ClosureRow:
    """Module figures for one parallel count and one load case."""

    parallel: int
    module_mass: float
    battery_mass: float
    total_mass: float
    thrust_to_weight: float
    hover_power: float
    hover_current: float
    manoeuvre_power: float
    manoeuvre_current: float
    manoeuvre_feasible: bool
    full_throttle_current: float
    current_limit: float
    endurance_s: float
    end_reason: str

    @property
    def meets_current(self) -> bool:
        return self.manoeuvre_current <= self.current_limit and self.hover_current <= self.current_limit


def evaluate(
    p: Params,
    parallel: int,
    payload_share: float = 0.0,
    cfg: PropulsionConfig | None = None,
    prop: Propeller | None = None,
    open_area: float | None = None,
) -> ClosureRow:
    """Evaluate a module with ``parallel`` cell strings carrying ``payload_share`` kg."""
    cfg = cfg or PropulsionConfig.from_params(p, **({"open_area": open_area} if open_area else {}))
    prop = prop or Propeller.from_params(p)
    budget = module_mass_budget(p, parallel, open_area=cfg.open_area)
    m_mod = budget.total
    m = m_mod + payload_share
    pack = Pack.from_params(p, parallel=parallel)
    hp = hover_point(cfg, prop, m)
    n_load = float(p("battery_model.manoeuvre_load_factor"))
    t_max = max_thrust_installed(cfg, prop)
    man = hover_point(cfg, prop, m, thrust_factor=n_load)
    feasible = n_load * m * cfg.g <= t_max
    full = hover_point(cfg, prop, t_max / cfg.g)
    # currents at the end of the mission (SOC where the reserve starts): worst sag
    soc_end = 1.0 - pack.usable_fraction * (1.0 - pack.reserve_fraction)
    dis = discharge_constant_power(pack, hp.battery_power)
    return ClosureRow(
        parallel=parallel,
        module_mass=m_mod,
        battery_mass=budget.get("battery.pack"),
        total_mass=m,
        thrust_to_weight=t_max / (m * cfg.g),
        hover_power=hp.battery_power,
        hover_current=pack.pack_current(hp.battery_power, soc_end),
        manoeuvre_power=man.battery_power,
        manoeuvre_current=pack.pack_current(man.battery_power, soc_end),
        manoeuvre_feasible=feasible,
        full_throttle_current=pack.pack_current(full.battery_power, soc_end),
        current_limit=pack.current_limit,
        endurance_s=dis.time_s,
        end_reason=dis.end_reason,
    )


def sweep_parallel(p: Params, parallels: range, payload_share: float = 0.0, **kw: object) -> list[ClosureRow]:
    """:func:`evaluate` over parallel counts."""
    return [evaluate(p, n, payload_share, **kw) for n in parallels]  # type: ignore[arg-type]


@dataclass(frozen=True)
class ContinuousClosure:
    """Battery mass for a required endurance (continuous cell count)."""

    target_s: float
    battery_mass: float
    total_mass: float
    iterations: int
    converged: bool
    history: list[float]


def battery_for_endurance(p: Params, target_s: float, payload_share: float = 0.0, max_iter: int = 200) -> ContinuousClosure:
    """Fixed-point mass closure for a required hover time to reserve.

    Mission energy per kg of pack ``e = e_cell / (m_cell (1 + overhead)) x usable x (1 - reserve)``;
    the mean hover power is evaluated at the closed mass. Diverges (returns
    ``converged=False``) when no battery mass reaches the target.
    """
    cfg = PropulsionConfig.from_params(p)
    prop = Propeller.from_params(p)
    m_fixed = module_mass_budget(p, 0).total + payload_share
    e_cell = float(p("battery_model.cell_energy_nominal"))
    m_cell = float(p("battery.cell_mass")) * (1 + float(p("battery.pack_overhead_fraction")))
    e_pack = e_cell / m_cell * float(p("battery.usable_fraction")) * (1 - float(p("battery.reserve_fraction")))
    m_b = battery_mass(p, int(p("battery.parallel")))
    hist = [m_b]
    for k in range(max_iter):
        power = hover_point(cfg, prop, m_fixed + m_b).battery_power
        m_new = power * target_s / 3600.0 / e_pack
        hist.append(m_new)
        if m_new > 50 * m_fixed:
            return ContinuousClosure(target_s, float("inf"), float("inf"), k + 1, False, hist)
        if abs(m_new - m_b) / m_new < 1e-3:
            return ContinuousClosure(target_s, m_new, m_fixed + m_new, k + 1, True, hist)
        m_b = m_new
    return ContinuousClosure(target_s, m_b, m_fixed + m_b, max_iter, False, hist)
