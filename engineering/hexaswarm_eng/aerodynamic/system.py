"""Propulsion system of one HX-500 module: from required thrust to battery power.

Power chain (hover, per rotor):

``P_shaft = T^1.5 / (sqrt(2 rho A) FM)``                       momentum theory
``P_aero  = P_shaft (1 + K FM a^2/4) r_n^-1.5``                deck grating loss, neighbours
``P_elec  = P_aero / (eta_motor eta_esc)``                    drive losses
``P_batt  = n_rotor P_elec + P_avionics``

``r_n`` is the thrust ratio at constant power for a rotor among docked neighbours
(assumed band, ``aero_interference.neighbour_thrust_ratio``), 1.0 for a free module; ``a`` is
the rotor disk area over the duct-mouth (grating) area.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from ..module import ModuleLayout
from ..params import Params
from . import deck, momentum
from .propeller import Propeller


@dataclass(frozen=True)
class PropulsionConfig:
    """Inputs of the power chain; defaults from ``hx500.yaml``."""

    rho: float
    g: float
    fm: float
    eta_motor: float
    eta_esc: float
    open_area: float
    rotor_count: int
    avionics_power: float
    neighbour_ratio: float
    grating_area_ratio: float
    cant_factor: float = 1.0
    """Mean cosine of the rotor cant angles: the vertical share of the rotor thrust in hover,
    where the canted rotors run at (nearly) equal thrust and their sideways parts cancel."""
    level_factor: float = 1.0
    """Largest vertical thrust a level module makes with zero sideways force and zero torque,
    as a share of all rotors at full thrust (an LP, ``control.rotor_cant.level_thrust_factor``).
    Below ``cant_factor``: the drag torque along the tilted axes must be trimmed (ADR-0009)."""

    @classmethod
    def from_params(cls, p: Params, **overrides: float) -> "PropulsionConfig":
        values = dict(
            rho=float(p("environment.air_density")),
            g=float(p("environment.g")),
            fm=float(p("propulsion.figure_of_merit")),
            eta_motor=float(p("propulsion.motor_efficiency")),
            eta_esc=float(p("propulsion.esc_efficiency")),
            open_area=float(p("deck.open_area_ratio")),
            rotor_count=int(p("geometry.rotor_count")),
            avionics_power=float(p("avionics.avionics_power")),
            neighbour_ratio=1.0,
            grating_area_ratio=ModuleLayout.from_params(p).disk_to_duct_area_ratio,
            cant_factor=cant_factor(p),
            level_factor=level_factor(p),
        )
        values.update(overrides)
        return cls(**values)  # type: ignore[arg-type]

    @property
    def deck_k(self) -> float:
        return deck.k_thin_sharp(self.open_area)

    @property
    def deck_factor(self) -> float:
        return deck.hover_power_factor(self.deck_k, self.fm, self.grating_area_ratio)


@dataclass(frozen=True)
class HoverPoint:
    """Hover operating point of a module."""

    mass: float
    thrust_per_rotor: float
    rpm: float
    induced_velocity: float
    disk_loading: float
    shaft_power_per_rotor: float
    aero_power_per_rotor: float
    electrical_power_per_rotor: float
    battery_power: float


def hover_point(cfg: PropulsionConfig, prop: Propeller, total_mass: float, thrust_factor: float = 1.0) -> HoverPoint:
    """Operating point when the module's rotors carry ``thrust_factor x total_mass x g``."""
    t = thrust_factor * total_mass * cfg.g / (cfg.rotor_count * cfg.cant_factor)
    a = prop.area
    shaft = momentum.shaft_power_hover(t, cfg.rho, a, cfg.fm)
    aero = shaft * cfg.deck_factor * cfg.neighbour_ratio**-1.5
    elec = aero / (cfg.eta_motor * cfg.eta_esc)
    return HoverPoint(
        mass=total_mass,
        thrust_per_rotor=t,
        rpm=prop.rpm_for_thrust(t / cfg.neighbour_ratio, cfg.rho),
        induced_velocity=momentum.induced_velocity_hover(t, cfg.rho, a),
        disk_loading=t / a,
        shaft_power_per_rotor=shaft,
        aero_power_per_rotor=aero,
        electrical_power_per_rotor=elec,
        battery_power=cfg.rotor_count * elec + cfg.avionics_power,
    )


def cant_factor(p: Params) -> float:
    """Mean cosine of the rotor cant angles in ``geometry.rotor_cant`` (degrees; 1 if absent)."""
    try:
        cants = [float(c) for c in p("geometry.rotor_cant")]
    except KeyError:
        return 1.0
    n = int(p("geometry.rotor_count"))
    cants = (cants + [0.0] * n)[:n]
    return sum(math.cos(math.radians(c)) for c in cants) / n


def level_factor(p: Params) -> float:
    """:attr:`PropulsionConfig.level_factor` for the rotors in ``hx500.yaml``, with the reaction
    torque ratio of the propeller at full thrust."""
    from ..control.rotor_cant import Rotors, level_thrust_factor

    n = int(p("geometry.rotor_count"))
    try:
        cants = [float(c) for c in p("geometry.rotor_cant")]
    except KeyError:
        return 1.0
    prop = Propeller.from_params(p)
    rho, fm = float(p("environment.air_density")), float(p("propulsion.figure_of_merit"))
    t = prop.thrust_max(rho)
    r = Rotors(radius=float(p("geometry.rotor_radius_position")),
               spin=tuple(float(x) for x in p("geometry.rotor_spin_pattern")),
               cant_deg=tuple((cants + [0.0] * n)[:n]), thrust_max=t, yaw_k=prop.yaw_torque_per_thrust(rho, fm, t))
    return level_thrust_factor(r)


def max_thrust_installed(cfg: PropulsionConfig, prop: Propeller) -> float:
    """Module thrust at the rotor RPM limit, including the grating loss.

    At the RPM limit the shaft power is fixed; the grating lowers thrust at that power by
    ``(1 + K FM a^2/4)^(-2/3)`` (:func:`deck.thrust_ratio_at_constant_power`).
    """
    ratio = deck.thrust_ratio_at_constant_power(cfg.deck_k, cfg.fm, cfg.grating_area_ratio) * cfg.neighbour_ratio
    return cfg.rotor_count * prop.thrust_max(cfg.rho) * ratio * cfg.level_factor


def layout_rotor_area(p: Params) -> float:
    """Total rotor disk area of one module [m^2]."""
    return ModuleLayout.from_params(p).rotor_area_total
