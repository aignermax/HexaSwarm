"""Cost estimates (all **assumed** prices; ranges propagate as low/high sums).

* Demonstrator: bill of materials per module from ``cost_demo`` in ``hx500.yaml`` plus the
  cells of the chosen pack. Labour and machine time are excluded (in-house build).
* Full scale: rough order of magnitude from cost per kW of installed propulsion, per kWh of
  battery, per kg of structure and per module of avionics (``full_scale_model``).
"""

from __future__ import annotations

from dataclasses import dataclass

from ..params import Params


@dataclass(frozen=True)
class CostRange:
    nominal: float
    low: float
    high: float


def demonstrator_module(p: Params, parallel: int | None = None) -> tuple[CostRange, dict[str, float]]:
    """Per-module BOM cost [EUR] and the nominal line items."""
    items: dict[str, float] = {}
    lo = hi = 0.0
    for name, node in p.raw("cost_demo").items():
        n = float(node["per_module"])
        items[name] = n * float(node["value"])
        lo += n * float(node["range"][0])
        hi += n * float(node["range"][1])
    par = int(p("battery.parallel")) if parallel is None else parallel
    cells = int(p("battery.series")) * par
    c_lo, c_hi = p.range("battery_model.cell_cost")
    items["cells"] = cells * float(p("battery_model.cell_cost"))
    lo += cells * c_lo
    hi += cells * c_hi
    return CostRange(sum(items.values()), lo, hi), items


def full_scale_module(p: Params, peak_shaft_power: float, battery_kwh: float, structure_kg: float) -> CostRange:
    """ROM cost of one full-scale module [EUR]."""
    fs = "full_scale_model."
    keys = ("propulsion_cost_per_kw", "pack_cost_per_kwh", "structure_cost_per_kg", "avionics_cost_per_module")
    qty = (peak_shaft_power / 1000.0, battery_kwh, structure_kg, 1.0)
    nom = sum(q * float(p(fs + k)) for q, k in zip(qty, keys))
    lo = sum(q * p.range(fs + k)[0] for q, k in zip(qty, keys))
    hi = sum(q * p.range(fs + k)[1] for q, k in zip(qty, keys))
    return CostRange(nom, lo, hi)
