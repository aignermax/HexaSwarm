"""Lateral force authority and rotor-failure tolerance of a hexarotor with canted rotors.

A rotor's thrust axis is tilted by its cant angle towards the counter-clockwise tangent of
the rotor circle. With uncanted rotors a module can only push sideways by tilting, and a
docked module cannot tilt without tilting the whole deck. That leaves the floating deck
without horizontal stiffness (ADR-0007, ADR-0008). Canted rotors push sideways while level
(ADR-0009).

Wrench model, rows ``[Fx, Fy, Fz, tx, ty, tz]``; column i is ``[a_i, r_i x a_i - s_i k a_i]``.
It is the same model the Rust allocator (``hexa-flight``) uses. Every result here is
*calculated*.
"""

from __future__ import annotations

import itertools
import math
from dataclasses import dataclass

import numpy as np
from scipy.optimize import linprog


@dataclass(frozen=True)
class Rotors:
    radius: float
    spin: tuple[float, ...]
    cant_deg: tuple[float, ...]
    thrust_max: float
    yaw_k: float

    def effectiveness(self) -> np.ndarray:
        b = np.zeros((6, len(self.spin)))
        for i, (s, c) in enumerate(zip(self.spin, self.cant_deg)):
            ph = math.radians(30 + 60 * i)
            c = math.radians(c)
            pos = np.array([self.radius * math.cos(ph), self.radius * math.sin(ph), 0.0])
            axis = np.array([-math.sin(ph) * math.sin(c), math.cos(ph) * math.sin(c), math.cos(c)])
            b[:3, i] = axis
            b[3:, i] = np.cross(pos, axis) - s * self.yaw_k * axis
        return b

    @property
    def vertical_factor(self) -> float:
        """Share of the total rotor thrust that acts vertically when the module holds level."""
        return float(np.mean([math.cos(math.radians(c)) for c in self.cant_deg]))


def _bounds(n: int, failed: int | None, t_max: float) -> list[tuple[float, float]]:
    return [(0.0, 0.0) if i == failed else (0.0, t_max) for i in range(n)]


def lateral_authority(r: Rotors, weight: float, directions: int = 24) -> float:
    """Smallest, over ``directions`` headings, of the largest sideways force (N) the module
    can hold level, at thrust ``weight`` and zero torque."""
    b = r.effectiveness()
    n = b.shape[1]
    worst = math.inf
    for k in range(directions):
        a = 2 * math.pi * k / directions
        d = np.array([math.cos(a), math.sin(a)])
        cost = -(d[0] * b[0] + d[1] * b[1])
        a_eq = np.vstack([b[2], b[3], b[4], b[5], -d[1] * b[0] + d[0] * b[1]])
        res = linprog(cost, A_eq=a_eq, b_eq=[weight, 0, 0, 0, 0], bounds=_bounds(n, None, r.thrust_max), method="highs")
        worst = min(worst, -res.fun if res.status == 0 else 0.0)
    return worst


def full_control_after_failure(r: Rotors, weight: float, torque: float = 0.2, yaw: float = 0.02) -> list[int]:
    """Rotors whose single failure still leaves hover with every sign of a small roll, pitch
    and yaw torque achievable (sideways force left free)."""
    b = r.effectiveness()
    n = b.shape[1]
    ok = []
    for f in range(n):
        good = True
        for sx, sy, sz in itertools.product((1, -1), repeat=3):
            res = linprog(np.zeros(n), A_eq=b[2:], b_eq=[weight, sx * torque, sy * torque, sz * yaw],
                          bounds=_bounds(n, f, r.thrust_max), method="highs")
            if res.status != 0:
                good = False
                break
        if good:
            ok.append(f)
    return ok


def search(radius: float, thrust_max: float, yaw_k: float, weight: float, cant_deg: float,
           min_lateral: float = 1.0) -> list[dict]:
    """All PPNNPN-balanced spin patterns times cant patterns (-1, 0, +1 per rotor) with at
    least ``min_lateral`` N of lateral authority, best first: most rotor failures tolerated,
    then most lateral authority."""
    spins = [s for s in itertools.product((1, -1), repeat=6) if sum(s) == 0 and s[0] == 1]
    rows = []
    for spin in spins:
        for cant in itertools.product((1, 0, -1), repeat=6):
            if not any(cant):
                continue
            r = Rotors(radius, spin, tuple(c * cant_deg for c in cant), thrust_max, yaw_k)
            lat = lateral_authority(r, weight, directions=12)
            if lat < min_lateral:
                continue
            rows.append({"spin": spin, "cant": cant, "lateral_N": lat,
                         "tolerated": full_control_after_failure(r, weight)})
    rows.sort(key=lambda x: (-len(x["tolerated"]), -x["lateral_N"]))
    return rows
