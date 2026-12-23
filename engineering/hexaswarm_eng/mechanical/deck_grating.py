"""Deck grating over a rotor duct under a wheel load (REQ-MECH-002).

Model (calculated, assumptions stated):

* The grating over one duct is a circular plate of radius ``a`` = duct radius, simply
  supported on the duct rim, loaded by the wheel force ``W`` over a contact circle of
  equivalent radius ``r_0`` (Roark's *Formulas for Stress and Strain*, 8th ed., Table 11.2,
  case 16): centre moment per unit width ``M = W/(4 pi) [(1 + nu) ln(a / r_0') + 1]``,
  centre deflection ``y = W a^2 (3 + nu) / (16 pi D (1 + nu))``; ``r_0' = sqrt(1.6 r_0^2 +
  t^2) - 0.675 t`` if ``r_0 < 0.5 t`` (Roark thick-plate correction), else ``r_0``.
* Homogenised bending stiffness of a hexagonal grid of vertical ribs (depth ``h``, solidity
  ``rho* = 1 - f``): ribs in all in-plane directions give ``D = (3/8) rho* E h^3 / 12``
  (``<cos^4> = 3/8``; rib torsion neglected, conservative). The rib bending stress follows
  from the same homogenisation: ``sigma = 6 M / ((3/8) rho* h^2)``.
* Shear in the ribs at the contact edge: ``tau = W / (2 pi r_0 rho* h)`` (mean, ribs only).

Load: ``W = m_vehicle g / 4 x dynamic factor`` (REQ-MECH-002: stress <= yield/1.5,
deflection <= 2 mm).
"""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class GratingResult:
    load: float
    stiffness_d: float
    stress: float
    shear_stress: float
    deflection: float
    allowable_stress: float
    utilisation_stress: float
    utilisation_deflection: float
    areal_mass: float


def grating_check(
    wheel_load: float,
    radius: float,
    depth: float,
    open_area: float,
    youngs_modulus: float,
    yield_strength: float,
    density: float,
    contact_radius: float,
    poisson: float = 0.3,
    deflection_limit: float = 0.002,
    safety_factor: float = 1.5,
) -> GratingResult:
    """Stress, deflection and utilisation of a grating disk under a central wheel load."""
    rho_s = 1.0 - open_area
    d = 0.375 * rho_s * youngs_modulus * depth**3 / 12.0
    r0 = contact_radius
    if r0 < 0.5 * depth:
        r0 = math.sqrt(1.6 * r0**2 + depth**2) - 0.675 * depth
    m = wheel_load / (4 * math.pi) * ((1 + poisson) * math.log(radius / r0) + 1)
    sigma = 6.0 * m / (0.375 * rho_s * depth**2)
    tau = wheel_load / (2 * math.pi * contact_radius * rho_s * depth)
    y = wheel_load * radius**2 * (3 + poisson) / (16 * math.pi * d * (1 + poisson))
    allow = yield_strength / safety_factor
    return GratingResult(
        load=wheel_load,
        stiffness_d=d,
        stress=sigma,
        shear_stress=tau,
        deflection=y,
        allowable_stress=allow,
        utilisation_stress=max(sigma, math.sqrt(3) * tau) / allow,
        utilisation_deflection=y / deflection_limit,
        areal_mass=rho_s * depth * density,
    )


def contact_radius(tyre_width: float, contact_length: float) -> float:
    """Radius of the circle with the contact-patch area ``w x l``."""
    return math.sqrt(tyre_width * contact_length / math.pi)


def minimum_depth(wheel_load: float, radius: float, open_area: float, youngs_modulus: float, yield_strength: float,
                  contact_r: float, deflection_limit: float = 0.002, lo: float = 0.001, hi: float = 0.5) -> float:
    """Smallest grating depth that meets REQ-MECH-002 (bisection on max utilisation)."""
    def worst(h: float) -> float:
        r = grating_check(wheel_load, radius, h, open_area, youngs_modulus, yield_strength, 1.0, contact_r,
                          deflection_limit=deflection_limit)
        return max(r.utilisation_stress, r.utilisation_deflection)

    if worst(hi) > 1.0:
        return math.inf
    for _ in range(80):
        mid = 0.5 * (lo + hi)
        if worst(mid) > 1.0:
            lo = mid
        else:
            hi = mid
    return hi
