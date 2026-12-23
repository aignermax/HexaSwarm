"""Lateral force authority and rotor-failure tolerance of the canted rotor set (ADR-0009)."""

from __future__ import annotations

from typing import Any

from ..control.rotor_cant import Rotors, full_control_after_failure, lateral_authority, level_thrust_factor, stray_force_after_failure
from ..electrical.closure import evaluate
from ..params import Params


def rotors(p: Params, prop: dict[str, Any], cant: list[float] | None = None, spin: list[float] | None = None) -> Rotors:
    n = int(p("geometry.rotor_count"))
    cant = [float(c) for c in (p("geometry.rotor_cant") if cant is None else cant)]
    return Rotors(
        radius=float(p("geometry.rotor_radius_position")),
        spin=tuple(float(s) for s in (p("geometry.rotor_spin_pattern") if spin is None else spin)),
        cant_deg=tuple((cant + [0.0] * n)[:n]),
        thrust_max=float(prop["rotor"]["thrust_max_installed_N"]),
        yaw_k=float(prop["rotor"]["yaw_torque_per_thrust_m"]),
    )


def build(p: Params, prop: dict[str, Any]) -> dict[str, Any]:
    m = evaluate(p, int(p("battery.parallel"))).module_mass
    weight = m * float(p("environment.g"))
    out: dict[str, Any] = {"module_mass_kg": m}
    variants = (
        ("design", None, None),
        ("upright_ppnnpn", [0.0] * 6, [1, 1, -1, -1, 1, -1]),
        ("first_try_15_four_rotors", [-15.0, 15.0, -15.0, 15.0, 0.0, 0.0], [1, 1, -1, -1, 1, -1]),
    )
    for name, cant, spin in variants:
        r = rotors(p, prop, cant, spin)
        tolerated = full_control_after_failure(r, weight)
        out[name] = {
            "cant_deg": list(r.cant_deg),
            "spin": list(r.spin),
            "lateral_authority_N": lateral_authority(r, weight),
            "lateral_accel_m_s2": lateral_authority(r, weight) / m,
            "level_thrust_factor": level_thrust_factor(r),
            "full_control_after_single_failure": tolerated,
            "stray_force_after_failure_N": {str(f): stray_force_after_failure(r, weight, f) for f in tolerated},
        }
    return out
