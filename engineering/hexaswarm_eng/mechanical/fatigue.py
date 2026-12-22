"""Fatigue of the dock pin and stress in frame members.

Dock pin (6061-T6, diameter ``d``): the joint shear ``F`` and moment ``M`` of the platform FE
are carried by the pin and the latch bolt; the moment as a couple ``M / e`` over the
pin-latch spacing ``e``. The pin is a short cantilever of engagement length ``l`` loaded at
mid-length: bending stress ``sigma = 32 F_pin (l/2) / (pi d^3)`` with
``F_pin = |F| + |M|/e``; transverse shear ``tau = (4/3) F_pin / (pi d^2 / 4)``.

Modified Goodman (Shigley, *Mechanical Engineering Design*, 10th ed., eq. 6-46):
``n = 1 / (sigma_a / S_e + sigma_m / S_ut)``, with ``S_e`` the documented 6061-T6 fatigue
strength at 5e8 cycles (ASM, R = -1 rotating-beam). Aluminium has no true endurance limit;
5e8 cycles is the design life used here. Marin surface/size factors are applied as an
assumed lumped factor ``k_marin`` (0.6-0.9, machined small part).
"""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class PinFatigue:
    pin_force: float
    sigma_mean: float
    sigma_alt: float
    tau_max: float
    endurance: float
    goodman_factor: float
    static_factor: float


def pin_stress(force: float, moment: float, d: float, engagement: float, spacing: float) -> tuple[float, float, float]:
    """Pin force, bending stress and peak transverse shear stress."""
    f_pin = abs(force) + abs(moment) / spacing
    sigma = 32.0 * f_pin * (engagement / 2.0) / (math.pi * d**3)
    tau = 4.0 / 3.0 * f_pin / (math.pi * d**2 / 4.0)
    return f_pin, sigma, tau


def goodman(sigma_mean: float, sigma_alt: float, endurance: float, ultimate: float) -> float:
    """Modified-Goodman safety factor."""
    denom = sigma_alt / endurance + max(sigma_mean, 0.0) / ultimate
    return math.inf if denom == 0 else 1.0 / denom


def pin_fatigue(force_mean: float, moment_mean: float, force_alt: float, moment_alt: float, d: float, engagement: float,
                spacing: float, fatigue_strength: float, ultimate: float, yield_strength: float, k_marin: float) -> PinFatigue:
    """Goodman check of the dock pin for a mean + alternating joint load."""
    f_m, s_m, t_m = pin_stress(force_mean, moment_mean, d, engagement, spacing)
    f_a, s_a, t_a = pin_stress(force_alt, moment_alt, d, engagement, spacing)
    se = fatigue_strength * k_marin
    s_max = s_m + s_a
    vm = math.sqrt(s_max**2 + 3 * (t_m + t_a) ** 2)
    return PinFatigue(f_m + f_a, s_m, s_a, t_m + t_a, se, goodman(s_m, s_a, se, ultimate), yield_strength / vm)


def tube_section_moduli(width: float, height: float, wall: float) -> tuple[float, float]:
    """Elastic section modulus ``Z = I/(h/2)`` and Bredt torsion modulus ``2 A_m t``."""
    b, h, t = width, height, wall
    i = (b * h**3 - (b - 2 * t) * (h - 2 * t) ** 3) / 12.0
    return i / (h / 2.0), 2.0 * (b - t) * (h - t) * t
