"""Electrical results: pack, mass closure, endurance, energy per km, operating cost."""

from __future__ import annotations

from typing import Any

import numpy as np

from ..aerodynamic.propeller import Propeller
from ..aerodynamic.system import PropulsionConfig, hover_point
from ..electrical.closure import battery_for_endurance, evaluate, sweep_parallel
from ..electrical.pack import Pack, discharge_constant_power
from ..module import module_mass_budget
from ..params import Params
from ..plots import style


def build(p: Params) -> dict[str, Any]:
    par = int(p("battery.parallel"))
    pack = Pack.from_params(p)
    m_car = float(p("payload.vehicle_mass"))
    share7 = m_car / 7.0
    nb = float(p("aero_interference.neighbour_thrust_ratio"))
    cfg_docked = PropulsionConfig.from_params(p, neighbour_ratio=nb)
    rows_empty = sweep_parallel(p, range(1, 13))
    rows_loaded = sweep_parallel(p, range(1, 13), share7, cfg=cfg_docked)
    design = evaluate(p, par)
    design_loaded = evaluate(p, par, share7, cfg=cfg_docked)
    soc_end = 1.0 - pack.usable_fraction * (1.0 - pack.reserve_fraction)

    budget = module_mass_budget(p)
    dis = discharge_constant_power(pack, design.hover_power)
    eol = float(p("battery_model.capacity_at_end_of_life"))
    r_lo, r_hi = p.range("battery_model.cell_internal_resistance")
    end_r = {lab: discharge_constant_power(Pack.from_params(p, cell_resistance=r), design.hover_power).time_s for lab, r in (("r_low", r_lo), ("r_high", r_hi))}

    # platform energy per km of road (demonstrator: 7 and 19 modules, car at max speed)
    v = float(p("payload.vehicle_max_speed"))
    prop = Propeller.from_params(p)
    per_km = {}
    for n in (7, 19):
        hp = hover_point(cfg_docked, prop, design.module_mass + m_car / n)
        p_plat = n * hp.battery_power
        per_km[str(n)] = {"power_W": p_plat, "energy_Wh_per_km": p_plat / v * 1000 / 3600}

    price = float(p("operations.electricity_price"))
    eta_ch = float(p("operations.charger_efficiency"))
    cell_cost = float(p("battery_model.cell_cost"))
    cycles = float(p("battery_model.cycle_life"))
    e_flight_wh = dis.energy_from_cells_wh
    cost_energy = e_flight_wh / 1000 / eta_ch * price
    cost_wear = pack.cells * cell_cost / cycles
    flight_h = dis.time_s / 3600
    out: dict[str, Any] = {
        "pack": {
            "series": pack.series, "parallel": pack.parallel, "cells": pack.cells,
            "capacity_Ah": pack.capacity_ah, "energy_Wh": pack.energy_wh, "usable_Wh": pack.usable_wh,
            "reserve_Wh": pack.reserve_wh, "mission_Wh": pack.mission_wh, "internal_resistance_ohm": pack.resistance,
            "voltage_full_V": pack.series * pack.v_max, "voltage_empty_V": pack.series * pack.v_empty,
            "current_limit_A": pack.current_limit, "mass_kg": budget.get("battery.pack"),
        },
        "budget": [{"name": i.name, "mass": i.mass, "label": i.label} for i in budget.items],
        "design": design.__dict__,
        "design_loaded_7": design_loaded.__dict__,
        "soc_at_reserve": soc_end,
        "endurance_eol_s": dis.time_s * eol,
        "endurance_resistance_range_s": end_r,
        "sweep_empty": [r.__dict__ for r in rows_empty],
        "sweep_loaded_7": [r.__dict__ for r in rows_loaded],
        "closure_5min": battery_for_endurance(p, 300).__dict__,
        "closure_10min": battery_for_endurance(p, 600).__dict__,
        "closure_20min": battery_for_endurance(p, 1200).__dict__,
        "energy_per_km": per_km,
        "cost": {
            "energy_per_flight_eur": cost_energy, "wear_per_flight_eur": cost_wear,
            "per_flight_hour_eur": (cost_energy + cost_wear) / flight_h,
            "per_km_7_eur": (per_km["7"]["energy_Wh_per_km"] / 1000 / eta_ch * price
                             + 7 * cost_wear / (flight_h * v * 3.6)),
            "wear_share": cost_wear / (cost_energy + cost_wear),
        },
    }
    # REQ-ELEC-004 detail: 2 g current at full charge, and the load factor the pack allows at reserve
    cfg = PropulsionConfig.from_params(p)
    out["manoeuvre_current_full_soc"] = pack.pack_current(design.manoeuvre_power, 1.0)
    lo, hi = 1.0, float(p("battery_model.manoeuvre_load_factor"))
    for _ in range(50):
        mid = 0.5 * (lo + hi)
        i = pack.pack_current(hover_point(cfg, prop, design.module_mass, mid).battery_power, soc_end)
        lo, hi = (mid, hi) if i == i and i <= pack.current_limit else (lo, mid)
    out["max_load_factor_at_reserve"] = lo
    out["figures"] = _figures(p, rows_empty, rows_loaded, dis, design)
    return out


def _figures(p: Params, rows_e: list, rows_l: list, dis: Any, design: Any) -> list[str]:
    figs = []
    fig, (a1, a2) = style.figure(10, 4, ncols=2)
    par = np.array([r.parallel for r in rows_e])
    for rows, lab, c in ((rows_e, "free module, empty", 0), (rows_l, "docked, 1/7 of car", 1)):
        a1.plot(par, [r.endurance_s / 60 for r in rows], "o-", color=style.SERIES[c], ms=5, label=lab)
    tw_ok = np.array([r.thrust_to_weight >= 2.0 for r in rows_e])
    a1.axvspan(par[~tw_ok].min() - 0.5, par.max() + 0.5, color=style.SERIES[7], alpha=0.08, lw=0)
    a1.text(par[~tw_ok].min() - 0.3, 4.6, "T/W < 2: REQ-PROP-002 violated", fontsize=8, color=style.TEXT_2)
    a1.axhline(5, color=style.LIMIT, lw=1, ls=":")
    a1.text(0.7, 5.15, "REQ-ELEC-002: 5 min", fontsize=8, color=style.TEXT_2)
    a1.axvline(int(p("battery.parallel")), color=style.LIMIT, lw=1)
    a1.set_xlabel("cells in parallel P (6S P x Molicel P45B)")
    a1.set_ylabel("hover time to 20 % reserve [min]")
    a1.set_title("Endurance vs battery size")
    a1.legend(loc="upper left")
    a2.plot(par, [r.thrust_to_weight for r in rows_e], "o-", color=style.SERIES[0], ms=5, label="T/W, empty module")
    a2.axhline(2.0, color=style.LIMIT, lw=1, ls=":")
    a2.set_xlabel("cells in parallel P")
    a2.set_ylabel("thrust-to-weight [-]")
    a2.set_title("Thrust-to-weight vs battery size")
    a2.legend()
    figs.append(style.save(fig, "endurance_vs_parallel"))

    fig, (a1, a2) = style.figure(10, 3.8, ncols=2)
    a1.plot(par, [r.hover_current for r in rows_e], "o-", color=style.SERIES[0], ms=5, label="hover")
    a1.plot(par, [r.manoeuvre_current for r in rows_e], "o-", color=style.SERIES[1], ms=5, label="2 g manoeuvre")
    a1.plot(par, [r.current_limit for r in rows_e], "-", color=style.LIMIT, lw=1.2, label="P x 45 A continuous")
    a1.set_xlabel("cells in parallel P")
    a1.set_ylabel("pack current at reserve SOC [A]")
    a1.set_title("REQ-ELEC-004 current check")
    a1.legend()
    t = dis.t / 60
    a2.plot(t, dis.voltage, color=style.SERIES[0])
    a2.set_xlabel("hover time [min]")
    a2.set_ylabel("loaded pack voltage [V]")
    a2.set_title(f"Constant-power discharge at {design.hover_power:.0f} W")
    figs.append(style.save(fig, "current_and_discharge", "calculated (Rint model, assumed OCV curve)"))
    return figs
