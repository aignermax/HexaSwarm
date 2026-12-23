"""Inflow losses of the deck grating above the rotors and blockage by the vehicle.

The rotor draws its inflow from above through the grating (thrust up, wake down), so the
grating sits in the inlet where the mean through-flow velocity equals the rotor induced
velocity ``v_h`` (ducted rotor, grating covering the duct mouth).

Pressure-loss coefficient referred to the approach velocity ``v`` (``dp = K rho v^2 / 2``):

* Upper bound, thin sharp-edged perforated plate (Idelchik, *Handbook of Hydraulic
  Resistance*, 3rd ed., Diagram 8-1, Re > 1e5):
  ``K = (0.707 sqrt(1 - f) + 1 - f)^2 / f^2``
* Lower bound, ideal jet expansion only (Borda-Carnot, contraction coefficient 1):
  ``K = (1/f - 1)^2``

At the grating's own Reynolds number (``v d_cell / nu ~ 5e3``) Idelchik's low-Re correction
raises the loss further, so the thin-plate value is the design value, not a pessimistic one.

Power penalty in hover: the loss adds ``K rho v_h^3 A / 2`` to the ideal power
``2 rho A v_h^3``, i.e. ``P = P_ideal (1/FM + K/4)`` and the hover-power factor is
``1 + K FM / 4``.
"""

from __future__ import annotations

import math
from dataclasses import dataclass


def k_thin_sharp(open_area: float) -> float:
    """Idelchik thin sharp-edged plate loss coefficient (upper bound)."""
    f = open_area
    return (0.707 * math.sqrt(1.0 - f) + 1.0 - f) ** 2 / f**2


def k_borda_carnot(open_area: float) -> float:
    """Jet-expansion (Borda-Carnot) loss coefficient (physical lower bound)."""
    return (1.0 / open_area - 1.0) ** 2


def hover_power_factor(k: float, fm: float, area_ratio: float = 1.0) -> float:
    """Multiplier on hover shaft power caused by an inlet loss ``K``: ``1 + K FM a^2 / 4``.

    ``a = A_disk / A_grating`` (rotor disk area over the grating area the inflow passes, here the
    duct mouth). The through-flow velocity is ``v_h a``, so the loss ``K 1/2 rho (v_h a)^2`` per unit
    volume flow scales with ``a^2``; ``a = 1`` is a grating exactly the size of the disk.
    """
    return 1.0 + k * fm * area_ratio**2 / 4.0


def thrust_ratio_at_constant_power(k: float, fm: float, area_ratio: float = 1.0) -> float:
    """Thrust with grating / thrust without, at equal shaft power.

    From ``P ~ T^1.5 (1/FM + K a^2/4)``: ``T_K/T_0 = (1 + K FM a^2/4)^(-2/3)``.
    """
    return hover_power_factor(k, fm, area_ratio) ** (-2.0 / 3.0)


@dataclass(frozen=True)
class TyreBlockage:
    """Inflow blockage of one rotor inlet by a tyre standing on the grating."""

    blocked_fraction_low: float
    blocked_fraction_high: float
    thrust_ratio_low_blockage: float
    thrust_ratio_high_blockage: float


def blocked_open_area(open_area: float, blocked_fraction: float) -> float:
    """Effective open-area ratio when a fraction of the inlet is covered."""
    return open_area * (1.0 - blocked_fraction)


def tyre_blockage(
    disk_area: float,
    open_area: float,
    fm: float,
    tyre_width: float,
    contact_length: float,
    tyre_diameter: float,
) -> TyreBlockage:
    """Thrust ratio at constant power of a rotor whose inlet is partly covered by a tyre.

    Low bound: only the contact patch ``w x l`` is blocked. High bound: the whole plan
    projection of the tyre ``w x D_tyre`` is blocked (flow cannot pass under the tyre body).
    The covered fraction lowers the effective open area; the rotor area itself is unchanged,
    so the inlet velocity is unchanged and only the loss coefficient rises.
    """
    k0 = k_thin_sharp(open_area)
    out = []
    for area in (tyre_width * contact_length, tyre_width * tyre_diameter):
        frac = min(area / disk_area, 0.95)
        k = k_thin_sharp(blocked_open_area(open_area, frac))
        out.append((frac, thrust_ratio_at_constant_power(k, fm) / thrust_ratio_at_constant_power(k0, fm)))
    return TyreBlockage(out[0][0], out[1][0], out[0][1], out[1][1])


@dataclass(frozen=True)
class VehicleCover:
    """Gap-flow estimate for rotors covered by a vehicle body standing on the deck."""

    covered_area: float
    volume_flow: float
    gap_area: float
    gap_velocity: float
    suction_pressure: float
    disk_loading: float
    suction_to_disk_loading: float
    download_on_vehicle: float


def vehicle_cover(
    body_length: float,
    body_width: float,
    clearance: float,
    rotor_area_fraction: float,
    disk_loading: float,
    rho: float,
    entry_loss: float = 0.5,
) -> VehicleCover:
    """Lumped gap-flow model of a vehicle body acting as a lid over the deck.

    The covered rotors must draw ``Q = phi A_body v_h`` through the side gap of area
    ``perimeter x clearance``. Suction under the body ``dp = (1 + K_entry) rho v_gap^2 / 2``
    (sharp gap entry ``K_entry = 0.5``, Idelchik Diagram 3-1 class value; assumed).
    ``dp`` is compared with the disk loading ``T/A``; a ratio near or above 1 means the
    covered rotors cannot draw their inflow, and ``dp A_body`` pulls the vehicle down.
    Order-of-magnitude model (assumed): no radial pressure gradient, uniform rotors.
    """
    area = body_length * body_width
    vh = math.sqrt(disk_loading / (2.0 * rho))
    q = rotor_area_fraction * area * vh
    gap = 2.0 * (body_length + body_width) * clearance
    v_gap = q / gap
    dp = (1.0 + entry_loss) * 0.5 * rho * v_gap**2
    return VehicleCover(area, q, gap, v_gap, dp, disk_loading, dp / disk_loading, dp * area)


def deck_loss_summary(open_area: float, fm: float, area_ratio: float = 1.0) -> dict[str, float]:
    """Loss coefficients, power factors and thrust ratios for both bounds."""
    k_hi = k_thin_sharp(open_area)
    k_lo = k_borda_carnot(open_area)
    return {
        "open_area": open_area,
        "disk_to_grating_area_ratio": area_ratio,
        "k_thin_sharp": k_hi,
        "k_borda_carnot": k_lo,
        "power_factor_design": hover_power_factor(k_hi, fm, area_ratio),
        "power_factor_lower": hover_power_factor(k_lo, fm, area_ratio),
        "thrust_ratio_design": thrust_ratio_at_constant_power(k_hi, fm, area_ratio),
        "thrust_ratio_lower": thrust_ratio_at_constant_power(k_lo, fm, area_ratio),
    }

