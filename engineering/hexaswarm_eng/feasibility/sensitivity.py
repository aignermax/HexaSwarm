"""One-at-a-time sensitivity (tornado) of the full-scale maximum hover time.

Each input is moved to the ends of its range in ``hx500.yaml`` while the others stay at
their base values; the metric is :func:`fullscale.max_endurance` (calculated).
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Callable

from ..params import Params
from . import fullscale


@dataclass(frozen=True)
class Bar:
    name: str
    low_input: float
    high_input: float
    metric_at_low: float
    metric_at_high: float

    @property
    def span(self) -> float:
        return abs(self.metric_at_high - self.metric_at_low)


def ranges(p: Params) -> dict[str, tuple[str, tuple[float, float]]]:
    """Input field -> (label, range) for the full-scale tornado."""
    fs = "full_scale_model."
    return {
        "e_cell": ("cell specific energy [Wh/kg]", p.range(fs + "cell_specific_energy_today")),
        "fm": ("figure of merit [-]", p.range(fs + "figure_of_merit")),
        "f_struct": ("structural fraction [-]", p.range(fs + "structural_fraction")),
        "deck_share": ("deck share of structure [-]", p.range(fs + "deck_share_of_structure")),
        "deck_deflection_ratio": ("deck deflection / span [-]", p.range(fs + "deck_deflection_ratio")),
        "sp_motor": ("motor specific power [W/kg]", p.range(fs + "motor_specific_power")),
        "eta_drive": ("drive efficiency [-]", p.range(fs + "drive_efficiency")),
        "pack_overhead": ("pack overhead [-]", p.range(fs + "pack_overhead_fraction")),
        "phi": ("rotor area fraction [-]", tuple(p(fs + "rotor_area_fraction_range"))),
        "thrust_to_weight": ("thrust/weight [-]", p.range(fs + "thrust_to_weight")),
        "open_area": ("deck open area [-]", p.range("deck.open_area_ratio")),
        "rho": ("air density [kg/m^3]", tuple(p("environment.air_density_range"))),
        "m_avionics": ("avionics per module [kg]", p.range(fs + "avionics_mass_per_module")),
    }


def max_endurance_minutes(inp: fullscale.Inputs) -> float:
    return fullscale.max_endurance(inp, fullscale.layout(inp))[0] / 60.0


def tornado(base: fullscale.Inputs, p: Params, metric: Callable[[fullscale.Inputs], float] = max_endurance_minutes) -> tuple[float, list[Bar]]:
    """Base metric and bars sorted by span (largest first)."""
    base_val = metric(base)
    bars = []
    for field, (label, (lo, hi)) in ranges(p).items():
        bars.append(Bar(label, lo, hi, metric(base.with_(**{field: lo})), metric(base.with_(**{field: hi}))))
    return base_val, sorted(bars, key=lambda b: b.span, reverse=True)
