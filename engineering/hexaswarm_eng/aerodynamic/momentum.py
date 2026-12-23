"""Actuator-disk (momentum) theory for hover and axial climb.

References
----------
Leishman, J. G., *Principles of Helicopter Aerodynamics*, 2nd ed., Cambridge UP 2006,
ch. 2 (momentum theory, figure of merit) and ch. 2.14 (axial climb).

Equations (SI):

* induced velocity in hover   ``v_h = sqrt(T / (2 rho A))``
* ideal hover power            ``P_i = T v_h = T^1.5 / sqrt(2 rho A)``
* shaft power with figure of merit ``P = P_i / FM``
* far-wake velocity            ``w = 2 v_h``; far-wake dynamic pressure ``q_w = T / A`` (disk loading)
* climb at ``V_c``             ``v_i = -V_c/2 + sqrt((V_c/2)^2 + v_h^2)``, ``P_ideal = T (V_c + v_i)``
"""

from __future__ import annotations

import math

import numpy as np
from scipy.optimize import brentq


def disk_area(diameter: float) -> float:
    """Rotor disk area ``A = pi D^2 / 4`` [m^2]."""
    return math.pi * diameter**2 / 4.0


def induced_velocity_hover(thrust: float, rho: float, area: float) -> float:
    """Hover induced velocity ``v_h = sqrt(T/(2 rho A))`` [m/s]."""
    return math.sqrt(max(thrust, 0.0) / (2.0 * rho * area))


def ideal_power_hover(thrust: float, rho: float, area: float) -> float:
    """Ideal (Froude) hover power ``T^1.5 / sqrt(2 rho A)`` [W]."""
    return max(thrust, 0.0) ** 1.5 / math.sqrt(2.0 * rho * area)


def shaft_power_hover(thrust: float, rho: float, area: float, fm: float) -> float:
    """Hover shaft power ``P_i / FM`` [W]."""
    return ideal_power_hover(thrust, rho, area) / fm


def induced_velocity_climb(thrust: float, rho: float, area: float, v_climb: float) -> float:
    """Induced velocity in axial climb (``v_climb >= 0``), momentum theory [m/s].

    A downward external inflow through the disk (e.g. the wake of a module hovering above)
    acts on the lower rotor like a climb velocity of the same magnitude.
    """
    vh = induced_velocity_hover(thrust, rho, area)
    half = v_climb / 2.0
    return -half + math.sqrt(half**2 + vh**2)


def shaft_power_climb(thrust: float, rho: float, area: float, v_climb: float, fm: float) -> float:
    """Shaft power in climb: useful ``T V_c`` plus induced ``T v_i / FM`` [W].

    The figure of merit is applied to the induced part only (a common simplification,
    Leishman 2nd ed. ch. 2.14).
    """
    vi = induced_velocity_climb(thrust, rho, area, v_climb)
    return thrust * v_climb + thrust * vi / fm


def thrust_at_power_climb(power: float, rho: float, area: float, v_climb: float, fm: float) -> float:
    """Invert :func:`shaft_power_climb` for thrust at a fixed shaft power [N]."""
    if power <= 0.0:
        return 0.0
    hi = (power * fm * math.sqrt(2.0 * rho * area)) ** (2.0 / 3.0) * 1.5 + 1.0
    return brentq(lambda t: shaft_power_climb(t, rho, area, v_climb, fm) - power, 1e-9, hi)


def figure_of_merit_from_coefficients(ct: float, cp: float) -> float:
    """Figure of merit from propeller-convention coefficients.

    With ``C_T = T/(rho n^2 D^4)`` and ``C_P = P/(rho n^3 D^5)`` (n in rev/s):
    ``FM = C_T^1.5 / (sqrt(pi/2) C_P)``.
    """
    return ct**1.5 / (math.sqrt(math.pi / 2.0) * cp)


def wake_velocity(thrust: float, rho: float, area: float) -> float:
    """Fully contracted far-wake velocity ``2 v_h`` [m/s] (ideal, no mixing)."""
    return 2.0 * induced_velocity_hover(thrust, rho, area)


def axial_velocity_on_axis(v_h: float, z_below: np.ndarray | float, radius: float) -> np.ndarray:
    """Ideal actuator-disk axial velocity on the axis below the disk.

    ``v(z) = v_h (1 + z / sqrt(z^2 + R^2))`` for distance ``z`` below the disk (potential
    flow of a uniformly loaded actuator disk; Leishman ch. 2). Mixing decay is neglected,
    so the value is an upper bound far downstream.
    """
    z = np.asarray(z_below, dtype=float)
    return v_h * (1.0 + z / np.sqrt(z**2 + radius**2))
