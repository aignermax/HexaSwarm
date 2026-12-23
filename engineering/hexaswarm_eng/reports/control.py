"""Lateral force authority and rotor-failure tolerance of the canted rotor set (ADR-0009)."""

from __future__ import annotations

from typing import Any

from ..control.rotor_cant import Rotors, full_control_after_failure, lateral_authority
from ..electrical.closure import evaluate
from ..params import Params


def rotors(p: Params, prop: dict[str, Any], cant: list[float] | None = None) -> Rotors:
    n = int(p("geometry.rotor_count"))
    cant = [float(c) for c in (p("geometry.rotor_cant") if cant is None else cant)]
    return Rotors(
        radius=float(p("geometry.rotor_radius_position")),
        spin=tuple(float(s) for s in p("geometry.rotor_spin_pattern")),
        cant_deg=tuple((cant + [0.0] * n)[:n]),
        thrust_max=float(prop["rotor"]["thrust_max_installed_N"]),
        yaw_k=float(prop["rotor"]["yaw_torque_per_thrust_m"]),
    )


def build(p: Params, prop: dict[str, Any]) -> dict[str, Any]:
    m = evaluate(p, int(p("battery.parallel"))).module_mass
    weight = m * float(p("environment.g"))
    out: dict[str, Any] = {"module_mass_kg": m}
    for name, cant in (("design", None), ("uncanted", [0.0] * 6), ("alternating", [15.0, -15.0] * 3)):
        r = rotors(p, prop, cant)
        out[name] = {
            "cant_deg": list(r.cant_deg),
            "lateral_authority_N": lateral_authority(r, weight),
            "lateral_accel_m_s2": lateral_authority(r, weight) / m,
            "vertical_thrust_factor": r.vertical_factor,
            "full_control_after_single_failure": full_control_after_failure(r, weight),
        }
    return out
