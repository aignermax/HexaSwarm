"""Reference concepts for the 1 800 kg payload (calculated unless marked documented).

* **Single large electric multirotor**: one airframe, open rotors at a chosen disk loading,
  no deck grating, same battery/motor technology as the swarm. Closure
  ``M = m_p + f_s M + m_batt + m_prop + m_av`` with ``P = M g sqrt(DL/(2 rho)) / (FM eta)``.
* **Heavy-lift helicopters** (documented specifications, ``reference_aircraft`` in
  ``hx500.yaml``): disk loading ``DL = m_gross g / A``, installed power per kg of payload,
  ideal wake velocity ``2 sqrt(DL / (2 rho))``.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from ..params import Params
from . import environment
from .fullscale import Inputs


@dataclass(frozen=True)
class SingleMultirotor:
    disk_loading: float
    closes: bool
    gross_mass: float
    power: float
    rotor_area: float
    battery_mass: float
    wake_velocity: float
    max_endurance_s: float


def _single_residual(m: float, inp: Inputs, dl: float, f_s: float, t: float) -> float:
    p = m * inp.g * math.sqrt(dl / (2 * inp.rho)) / (inp.fm * inp.eta_drive)
    m_b = p * t / inp.e_mission
    m_prop = p * inp.eta_drive * inp.thrust_to_weight**1.5 / inp.sp_motor
    return inp.payload + f_s * m + m_b + m_prop + inp.m_avionics - m


def single_multirotor(inp: Inputs, dl: float, f_s: float) -> SingleMultirotor:
    """Closed single multirotor for ``inp.mission_time`` (linear in M, so closed form exists)."""
    # power per unit mass is independent of M at fixed DL, so the residual is linear in M
    p_per_kg = inp.g * math.sqrt(dl / (2 * inp.rho)) / (inp.fm * inp.eta_drive)
    frac = f_s + p_per_kg * inp.mission_time / inp.e_mission + p_per_kg * inp.eta_drive * inp.thrust_to_weight**1.5 / inp.sp_motor
    t_max = (1.0 - f_s - p_per_kg * inp.eta_drive * inp.thrust_to_weight**1.5 / inp.sp_motor) * inp.e_mission / p_per_kg
    wake = environment.wake_velocity_from_disk_loading(dl, inp.rho)
    if frac >= 1.0:
        return SingleMultirotor(dl, False, math.inf, math.inf, math.inf, math.inf, wake, max(t_max, 0.0))
    m = (inp.payload + inp.m_avionics) / (1.0 - frac)
    assert abs(_single_residual(m, inp, dl, f_s, inp.mission_time)) < 1e-6 * m
    p = p_per_kg * m
    return SingleMultirotor(dl, True, m, p, m * inp.g / dl, p * inp.mission_time / inp.e_mission, wake, t_max)


@dataclass(frozen=True)
class Helicopter:
    name: str
    gross_mass: float
    payload: float
    disk_loading: float
    installed_power: float
    power_per_payload_kg: float
    wake_velocity: float
    beaufort: int
    ideal_hover_power: float


def helicopter(p: Params, key: str, name: str, fm: float = 0.75) -> Helicopter:
    """Documented helicopter data plus momentum-theory derived quantities."""
    d = p.raw(f"reference_aircraft.{key}")
    rho, g = float(p("environment.air_density")), float(p("environment.g"))
    w = float(d["gross_weight"]) * g
    dl = w / float(d["rotor_area_total"])
    wake = environment.wake_velocity_from_disk_loading(dl, rho)
    ideal = w**1.5 / math.sqrt(2 * rho * float(d["rotor_area_total"])) / fm
    return Helicopter(name, float(d["gross_weight"]), float(d["payload"]), dl, float(d["installed_power"]),
                      float(d["installed_power"]) / float(d["payload"]), wake, environment.beaufort(wake), ideal)


def solve_single_for_endurance(inp: Inputs, dl: float, f_s: float, t: float) -> float:
    """Gross mass of the single multirotor for hover time ``t`` (inf if impossible)."""
    single = single_multirotor(inp.with_(mission_time=t), dl, f_s)
    return single.gross_mass

