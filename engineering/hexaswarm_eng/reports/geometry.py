"""Module shape comparison: hexagon, square, triangle, rhombus at equal module area."""

from __future__ import annotations

from typing import Any

import numpy as np

from ..geometry import packing, rigidity, tiling
from ..module import ModuleLayout
from ..params import Params
from ..plots import style

ROAD_WIDTH_MODULES = 3.0
"""Road strip width in module widths (sqrt of module area) for the coverage test (decision of this study)."""


def build(p: Params) -> dict[str, Any]:
    lay = ModuleLayout.from_params(p)
    area = lay.area
    k_w = float(p("docking.stiffness_translational"))
    k_r = float(p("docking.stiffness_rotational"))
    clearance = lay.tip_clearance
    width = ROAD_WIDTH_MODULES * np.sqrt(area)
    length = 12 * np.sqrt(area)
    headings = np.arange(0.0, 90.01, 7.5)
    rng = np.random.default_rng(7)
    shapes: dict[str, Any] = {}
    for name, make in tiling.ALL.items():
        t = make(area)
        key = tuple(t.tile_of(np.array([1e-3]), np.array([1e-3]))[0])
        poly = t.polygon(key)
        overhead = tiling.mean_strip_overhead(t, width, length, headings, 0.01, rng, 10)
        arcs = {}
        for rad in (1.5, 3.0):
            x, y = tiling.arc_samples(width, rad, 90.0, 0.01)
            arcs[str(rad)] = tiling.coverage_overhead(t, x, y, width * rad * np.pi / 2)
        mech = {}
        for rad in (0.8, 1.3, 2.0):
            patch = rigidity.build_patch(t, rad)
            mech[str(rad)] = {"tiles": len(patch.centroids), "mechanisms_hinged": rigidity.mechanism_count(patch, k_w, 0.0, k_r)}
        patch = rigidity.build_patch(t, 1.3)
        shapes[name] = {
            "edges": t.edges,
            "side_m": t.side,
            "perimeter_per_area": t.perimeter_per_area,
            "joints_per_area": t.joints_per_area,
            "edge_neighbours": t.edges,
            "straight_fold_lines": t.straight_edge_lines,
            "single_disk_fraction": t.single_disk_fraction,
            "six_disk_fraction": packing.packing_fraction(poly, area, 6, clearance, starts=25),
            "strip_overhead_mean": float(overhead.mean()),
            "strip_overhead_max": float(overhead.max()),
            "strip_overhead_spread": float(overhead.max() - overhead.min()),
            "strip_overhead_by_heading": overhead.tolist(),
            "arc_overhead": arcs,
            "mechanisms": mech,
            "mechanisms_full_joints": rigidity.mechanism_count(patch, k_w, k_r, k_r),
            "compliance_centre_load": rigidity.centre_load_compliance(patch, k_w, k_r, k_r),
            "removal_compliance_ratio": rigidity.removal_stiffness_ratio(t, 1.3, k_w, k_r, k_r),
        }
    out = {"tile_area_m2": area, "road_width_m": float(width), "headings_deg": headings.tolist(), "shapes": shapes,
           "hx500_layout_disk_fraction": lay.rotor_area_fraction}
    out["figures"] = _figures(out)
    return out


def _figures(r: dict[str, Any]) -> list[str]:
    names = list(r["shapes"])
    figs = []
    metrics = [
        ("perimeter_per_area", "perimeter / area [1/m]\n(dock hardware, lower better)"),
        ("single_disk_fraction", "one-rotor disk fraction [-]\n(higher better)"),
        ("six_disk_fraction", "six-rotor disk fraction [-]\n(higher better)"),
        ("compliance_centre_load", "deflection per N, centre load [m/N]\n(lower better)"),
        ("removal_compliance_ratio", "compliance ratio with a module removed [-]\n(lower better)"),
        ("strip_overhead_mean", "module area / road area, straight road [-]\n(lower better)"),
    ]
    fig, axs = style.figure(11, 6.5, nrows=2, ncols=3)
    for ax, (key, label) in zip(axs.ravel(), metrics):
        vals = [r["shapes"][n][key] for n in names]
        ax.bar(names, vals, color=style.SERIES[0], width=0.6)
        ax.set_title(label, fontsize=9)
        ax.tick_params(axis="x", labelsize=8)
        ax.grid(axis="x", visible=False)
    figs.append(style.save(fig, "geometry_comparison", "calculated (pure geometry + rigid-tile FE)"))

    fig, ax = style.figure(7, 4)
    for k, n in enumerate(names):
        ax.plot(r["headings_deg"], r["shapes"][n]["strip_overhead_by_heading"], "o-", ms=4, color=style.SERIES[k], label=n)
    ax.set_xlabel("road heading relative to the lattice [deg]")
    ax.set_ylabel("module area / road strip area [-]")
    ax.set_title(f"Covering a {r['road_width_m']:.2f} m wide road strip (equal module area)")
    ax.legend()
    figs.append(style.save(fig, "geometry_road_heading"))

    fig, ax = style.figure(7, 4)
    for k, n in enumerate(names):
        mech = r["shapes"][n]["mechanisms"]
        ax.plot([v["tiles"] for v in mech.values()], [v["mechanisms_hinged"] for v in mech.values()], "o-", ms=5, color=style.SERIES[k], label=n)
    ax.set_xlabel("modules in platform")
    ax.set_ylabel("zero-stiffness modes beyond rigid body [-]")
    ax.set_title("Mechanisms when docks cannot carry fold moment (hinged edges)")
    ax.legend()
    figs.append(style.save(fig, "geometry_mechanisms", "calculated (rigid-tile FE eigenvalues)"))
    return figs
