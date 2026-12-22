"""Full-scale feasibility results, comparisons, sensitivity and cost."""

from __future__ import annotations

import math
from typing import Any

import numpy as np

from ..aerodynamic import deck
from ..electrical import cost
from ..feasibility import comparison, environment, fullscale, sensitivity
from ..params import Params
from ..plots import style

SIZES = (0.5, 1.0, 1.5, 2.0, 3.0, 4.0)
WIDTH_FACTORS = (1.0, 1.5, 2.0, 3.0)


def _tmax(inp: fullscale.Inputs) -> float:
    return fullscale.max_endurance(inp, fullscale.layout(inp))[0]


def _best(base: fullscale.Inputs) -> tuple[fullscale.Inputs, float]:
    best, best_t = base, -1.0
    for s in SIZES:
        for wf in WIDTH_FACTORS:
            inp = base.with_(module_size=s, width_factor=wf)
            t = _tmax(inp)
            if t > best_t:
                best, best_t = inp, t
    return best, best_t


REFERENCE_MISSION_S = 240.0
"""Hover time of the 'today' reference design: short enough that today's cells close (study decision)."""


def _min_power(base: fullscale.Inputs, t: float) -> fullscale.Result | None:
    """Lowest-power closed design over module size and platform width for hover time ``t``."""
    best = None
    for s in SIZES:
        for wf in WIDTH_FACTORS:
            r = fullscale.evaluate(base.with_(module_size=s, width_factor=wf, mission_time=t), with_max_endurance=False)
            if r.closes and (best is None or r.total_power < best.total_power):
                best = r
    return best


def _required_e_cell(inp: fullscale.Inputs, t_req: float) -> float:
    """Cell specific energy at which the design reaches ``t_req`` (bisection, Wh/kg)."""
    lo, hi = 100.0, 3000.0
    if _tmax(inp.with_(e_cell=hi)) < t_req:
        return math.inf
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        if _tmax(inp.with_(e_cell=mid)) >= t_req:
            hi = mid
        else:
            lo = mid
    return hi


def _summary(r: fullscale.Result) -> dict[str, Any]:
    d = {k: getattr(r, k) for k in ("closes", "module_mass", "battery_mass_module", "propulsion_mass_module",
                                     "structure_mass_module", "total_mass", "platform_power", "transit_power",
                                     "disk_loading", "wake_velocity", "beaufort", "battery_mass_total",
                                     "energy_per_km_kwh", "max_endurance_s")}
    d["total_power"] = r.total_power
    d["layout"] = r.layout.__dict__
    d["inputs"] = {k: getattr(r.inputs, k) for k in ("module_size", "width_factor", "e_cell", "recycle", "mission_time", "fm", "phi")}
    return {k: (None if isinstance(v, float) and not math.isfinite(v) else v) for k, v in d.items()}


def build(p: Params) -> dict[str, Any]:
    base = fullscale.Inputs.from_params(p)
    scen = [float(x) for x in p("full_scale_model.cell_specific_energy_scenarios")]
    grid = {str(e): {str(s): _tmax(base.with_(module_size=s, e_cell=e)) / 60 for s in SIZES} for e in scen}
    width = {str(wf): {str(s): _tmax(base.with_(module_size=s, width_factor=wf)) / 60 for s in SIZES} for wf in WIDTH_FACTORS}
    road_best, road_t = _best(base)
    static_best, static_t = _best(base.with_(recycle=False))
    t_req = base.mission_time
    out: dict[str, Any] = {
        "tmax_min_by_ecell_size": grid,
        "tmax_min_by_width_size_today": width,
        "road_best": _summary(fullscale.evaluate(road_best)),
        "static_best": _summary(fullscale.evaluate(static_best)),
        "road_best_tmax_min": road_t / 60,
        "static_best_tmax_min": static_t / 60,
        "required_e_cell_road": _required_e_cell(road_best, t_req),
        "required_e_cell_static": _required_e_cell(static_best, t_req),
        "scenarios": {},
    }
    optimistic = road_best.with_(fm=p.range("full_scale_model.figure_of_merit")[1], phi=p("full_scale_model.rotor_area_fraction_range")[1],
                                 sp_motor=p.range("full_scale_model.motor_specific_power")[1], open_area=p.range("deck.open_area_ratio")[1],
                                 pack_overhead=p.range("full_scale_model.pack_overhead_fraction")[0], eta_drive=p.range("full_scale_model.drive_efficiency")[1],
                                 thrust_to_weight=p.range("full_scale_model.thrust_to_weight")[0])
    out["optimistic_tmax_min_today"] = _tmax(optimistic) / 60
    out["required_e_cell_optimistic"] = _required_e_cell(optimistic, t_req)
    for e in scen:
        r = fullscale.evaluate(road_best.with_(e_cell=e))
        s = fullscale.evaluate(static_best.with_(e_cell=e))
        out["scenarios"][str(e)] = {"road": _summary(r), "static": _summary(s), "optimistic_road": _summary(fullscale.evaluate(optimistic.with_(e_cell=e)))}
    # comparison concepts at today's cells (10 min mission)
    f_s1 = float(p("full_scale_model.structural_fraction_single"))
    dl_nom = float(p("full_scale_model.single_multirotor_disk_loading"))
    out["single_multirotor"] = {str(dl): comparison.single_multirotor(base, dl, f_s1).__dict__ for dl in (300.0, dl_nom, 1000.0)}
    out["helicopters"] = {k: comparison.helicopter(p, k, n).__dict__ for k, n in (("ch47f", "CH-47F"), ("mi26", "Mi-26"))}
    # today's reference: lowest-power closed design for a short reference hover time
    ref = _min_power(base, REFERENCE_MISSION_S)
    ref_static = _min_power(base.with_(recycle=False), REFERENCE_MISSION_S)
    assert ref is not None and ref_static is not None, "reference mission must close with today's cells"
    out["reference_mission_s"] = REFERENCE_MISSION_S
    out["today_reference"] = _summary(ref)
    out["today_reference_static"] = _summary(ref_static)
    out["single_multirotor_reference"] = comparison.single_multirotor(base.with_(mission_time=REFERENCE_MISSION_S), float(p("full_scale_model.single_multirotor_disk_loading")), float(p("full_scale_model.structural_fraction_single"))).__dict__
    # airborne mass vs hover time at the reference geometries
    times = np.arange(60.0, 961.0, 30.0)
    curves: dict[str, Any] = {"t_s": times.tolist()}
    for e in (scen[0], scen[2]):
        for name, geo in (("road", ref.inputs), ("static", ref_static.inputs)):
            vals = []
            for t in times:
                r = fullscale.evaluate(geo.with_(e_cell=e, mission_time=float(t)), with_max_endurance=False)
                vals.append(r.total_mass if r.closes else None)
            curves[f"{name}_{e:.0f}"] = vals
        curves[f"single_{e:.0f}"] = [comparison.single_multirotor(base.with_(e_cell=e, mission_time=float(t)), dl_nom, f_s1).gross_mass for t in times]
    out["mass_vs_time"] = curves
    # inflow blockage by the car at full scale (gap-flow model)
    dl = ref.disk_loading
    cover = deck.vehicle_cover(base.body_length, base.body_width, float(p("full_scale_model.ground_clearance")), base.phi, dl, base.rho)
    out["vehicle_cover"] = cover.__dict__
    out["vehicle_cover_disk_loading_used"] = dl
    # noise: relative only
    lay = ref.layout
    out["noise_relative_db"] = {"rotors_road": 6 * lay.n_total, "db_over_one_rotor": float(environment.incoherent_sum_db(6 * lay.n_total))}
    # cost ROM for the road-best design at the scenario where it closes first
    out["cost"] = _cost(p, out)
    base_val, bars = sensitivity.tornado(road_best, p)
    out["tornado"] = {"base_min": base_val, "bars": [b.__dict__ for b in bars]}
    out["figures"] = _figures(out, scen, bars, base_val)
    return out


def _cost(p: Params, out: dict[str, Any]) -> dict[str, Any]:
    res = {}
    designs = {"today_road": out["today_reference"], "today_static": out["today_reference_static"]}
    designs.update({f"road_{e}": sc["road"] for e, sc in out["scenarios"].items()})
    for e, r in designs.items():
        if not r["closes"]:
            continue
        e_cell = float(r["inputs"]["e_cell"])
        n = r["layout"]["n_platform"] + r["layout"]["n_transit"]
        n_lift = r["layout"]["rotor_area"] / (float(r["inputs"]["phi"]) * r["layout"]["module_area"])
        p_peak = r["platform_power"] / n_lift * float(p("full_scale_model.drive_efficiency")) * float(p("full_scale_model.thrust_to_weight")) ** 1.5
        kwh = r["battery_mass_module"] * e_cell / (1 + float(p("full_scale_model.pack_overhead_fraction"))) / 1000
        c = cost.full_scale_module(p, p_peak, kwh, r["structure_mass_module"])
        res[e] = {"modules": n, "module_eur": c.__dict__, "swarm_eur": {k: v * n for k, v in c.__dict__.items()}}
    return res


def _figures(out: dict[str, Any], scen: list[float], bars: list, base_val: float) -> list[str]:
    figs = []
    fig, (a1, a2) = style.figure(11, 4.2, ncols=2)
    for k, e in enumerate(scen):
        g = out["tmax_min_by_ecell_size"][str(e)]
        a1.plot([float(s) for s in g], list(g.values()), "o-", ms=4, color=style.SERIES[k], label=f"{e:.0f} Wh/kg cell")
    a1.axhline(10, color=style.LIMIT, lw=1, ls=":")
    a1.text(0.5, 10.3, "10 min design mission", fontsize=8, color=style.TEXT_2)
    a1.set_xlabel("module flat-to-flat size [m]")
    a1.set_ylabel("max hover time of a loaded module [min]")
    a1.set_title("Full-scale road (1 800 kg car), base width")
    a1.legend(fontsize=8)
    for k, wf in enumerate(out["tmax_min_by_width_size_today"]):
        g = out["tmax_min_by_width_size_today"][wf]
        a2.plot([float(s) for s in g], list(g.values()), "o-", ms=4, color=style.SERIES[k], label=f"platform width x {float(wf):g}")
    a2.axhline(10, color=style.LIMIT, lw=1, ls=":")
    a2.set_xlabel("module flat-to-flat size [m]")
    a2.set_ylabel("max hover time [min]")
    a2.set_title("Wider platform lowers disk loading (250 Wh/kg)")
    a2.legend(fontsize=8)
    figs.append(style.save(fig, "fullscale_endurance", "calculated (assumed technology inputs)"))

    fig, ax = style.figure(8, 5)
    names = [b.name for b in bars][::-1]
    lows = [b.metric_at_low - base_val for b in bars][::-1]
    highs = [b.metric_at_high - base_val for b in bars][::-1]
    y = np.arange(len(names))
    ax.barh(y, lows, left=base_val, color=style.SERIES[0], height=0.6, label="input at low end of range")
    ax.barh(y, highs, left=base_val, color=style.SERIES[1], height=0.6, label="input at high end of range")
    ax.axvline(base_val, color=style.LIMIT, lw=1)
    ax.set_yticks(y, names, fontsize=8)
    ax.set_xlabel("max hover time of a loaded full-scale module [min]")
    ax.set_title(f"Sensitivity at the best road configuration (base {base_val:.1f} min)")
    ax.legend(fontsize=8, loc="lower right")
    ax.grid(axis="y", visible=False)
    figs.append(style.save(fig, "fullscale_tornado"))

    fig, ax = style.figure(8, 4.2)
    concepts = []
    t_ref = out["reference_mission_s"] / 60
    rb, sb, sm = out["today_reference"], out["today_reference_static"], out["single_multirotor_reference"]
    concepts.append((f"swarm road, {t_ref:.0f} min hover", rb["disk_loading"], rb["total_power"]))
    concepts.append((f"swarm static platform, {t_ref:.0f} min", sb["disk_loading"], sb["total_power"]))
    concepts.append((f"single multirotor, {t_ref:.0f} min", sm["disk_loading"], sm["power"]))
    for h in out["helicopters"].values():
        concepts.append((h["name"] + " (installed, gross)", h["disk_loading"], h["installed_power"]))
    for k, (n, dl, pw) in enumerate(concepts):
        ax.scatter(dl, pw / 1e6, s=60, color=style.SERIES[k % 8], zorder=3, edgecolor="white", linewidth=2)
        ax.annotate(n, (dl, pw / 1e6), textcoords="offset points", xytext=(6, 4), fontsize=8, color=style.TEXT)
    ax.set_xscale("log")
    ax.set_yscale("log")
    ax.set_xlabel("disk loading [N/m^2]")
    ax.set_ylabel("power [MW]")
    ax.set_title("Carrying an 1 800 kg car: disk loading and power (250 Wh/kg cells)")
    figs.append(style.save(fig, "fullscale_concepts", "calculated; helicopters documented"))

    mv = out["mass_vs_time"]
    fig, ax = style.figure(8, 4.5)
    t_min = np.asarray(mv["t_s"]) / 60
    for key, vals in mv.items():
        if key == "t_s":
            continue
        y = np.array([np.nan if v is None or not np.isfinite(v) else v / 1000 for v in vals], dtype=float)
        name, e = key.rsplit("_", 1)
        label = {"road": "swarm road", "static": "swarm static platform", "single": "single multirotor"}[name]
        ax.semilogy(t_min, y, color=style.SERIES[["road", "static", "single"].index(name)],
                    ls="-" if e == f"{scen[0]:.0f}" else "--", label=f"{label}, {e} Wh/kg")
    ax.set_xlabel("required hover time per charge [min]")
    ax.set_ylabel("airborne mass incl. 1.8 t car [t]")
    ax.set_title("Mass closure: the swarm curves end where no design closes")
    ax.legend(fontsize=8, ncol=2)
    figs.append(style.save(fig, "fullscale_mass_vs_time", "calculated (assumed technology inputs)"))
    return figs
