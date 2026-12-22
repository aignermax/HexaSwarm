"""Full-scale sizing: can a swarm of hexagonal modules carry an 1 800 kg car?

Everything here is **calculated** from assumed and documented inputs (``full_scale_model``
in ``hx500.yaml``); no number is measured.

Platform layout
    Wheels must stand on modules that are not edge modules (REQ-SW-007), so the docked
    platform covers the wheel rectangle ``(wheelbase + tyre) x (track + tyre)`` plus
    ``edge_margin`` module pitches all round, plus ``front_rows`` pitches ahead for the
    recycling front (road mode only). The module count is the number of hexagons the
    planner needs to cover that rectangle (best of a grid of lattice offsets).

Lift
    Rotor area ``A_rot = phi (N_p A_hex - A_body)`` if rotors under the car body are taken
    as blocked (gap-flow model in :mod:`aerodynamic.deck`), else ``phi N_p A_hex``.
    Hover power ``P = W^1.5 / sqrt(2 rho A_rot) / FM x (1 + K FM/4) / eta_drive``.

Recycling (road mode)
    Modules leave the rear and re-dock at the front at the rate ``v_car N_p / L`` [1/s];
    each is in transit for ``t_dock + (L + extra) / v_module``. Transit modules hover-fly
    on their own (power taken as hover power: forward-flight savings and parasite drag
    neglected).

Module mass closure (REQ-ELEC-001 logic at full scale)
    ``m = m_struct(m) + m_batt(m) + m_prop(m) + m_av`` with
    ``m_struct = max(f_s m, m_deck / deck_share)``: the structural fraction may not drop below
    what the deck grating needs to carry a dynamic wheel load (:mod:`mechanical.deck_grating`,
    span = duct diameter of the scaled HX-500 rotor layout), and
    ``m_batt = P_mod t / (e_pack usable (1 - reserve))``, ``e_pack = e_cell / (1 + overhead)``,
    ``m_prop = P_mod,shaft (T/W)^1.5 / sp``. The smallest root is the closed design; if the
    residual has no root the design does not close (mass spiral).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace

import numpy as np
from scipy.optimize import brentq

from ..aerodynamic import deck
from ..geometry import tiling
from ..mechanical import deck_grating
from ..module import ModuleLayout, hex_area
from ..params import Params
from . import environment


@dataclass(frozen=True)
class Inputs:
    module_size: float
    payload: float
    wheelbase: float
    track: float
    tyre_width: float
    body_length: float
    body_width: float
    e_cell: float
    pack_overhead: float
    usable: float
    reserve: float
    f_struct: float
    fm: float
    eta_drive: float
    thrust_to_weight: float
    sp_motor: float
    m_avionics: float
    phi: float
    open_area: float
    mission_time: float
    v_car: float
    v_module: float
    dock_time: float
    extra_path: float
    edge_margin: int
    front_rows: int
    width_factor: float
    covered_rotors_lost: bool
    recycle: bool
    rho: float
    g: float
    deck_e: float
    deck_yield: float
    deck_density: float
    deck_deflection_ratio: float
    deck_share: float
    wheel_load: float
    contact_radius: float
    duct_radius_ratio: float
    grating_area_ratio: float

    @classmethod
    def from_params(cls, p: Params, **over: object) -> "Inputs":
        fs = "full_scale_model."
        mat = p.material(p(fs + "deck_material"))
        lay = ModuleLayout.from_params(p)
        v = dict(
            module_size=2.0,
            payload=float(p("full_scale.vehicle_mass")),
            wheelbase=float(p("full_scale.vehicle_wheelbase")),
            track=float(p("full_scale.vehicle_track")),
            tyre_width=float(p(fs + "tyre_width")),
            body_length=float(p(fs + "vehicle_length")),
            body_width=float(p(fs + "vehicle_width")),
            e_cell=float(p(fs + "cell_specific_energy_today")),
            pack_overhead=float(p(fs + "pack_overhead_fraction")),
            usable=float(p("battery.usable_fraction")),
            reserve=float(p("battery.reserve_fraction")),
            f_struct=float(p(fs + "structural_fraction")),
            fm=float(p(fs + "figure_of_merit")),
            eta_drive=float(p(fs + "drive_efficiency")),
            thrust_to_weight=float(p(fs + "thrust_to_weight")),
            sp_motor=float(p(fs + "motor_specific_power")),
            m_avionics=float(p(fs + "avionics_mass_per_module")),
            phi=lay.rotor_area_fraction,
            open_area=float(p("deck.open_area_ratio")),
            mission_time=float(p(fs + "mission_time")),
            v_car=float(p(fs + "crossing_speed")),
            v_module=float(p(fs + "module_speed")),
            dock_time=float(p(fs + "dock_cycle_time")),
            extra_path=float(p(fs + "transit_extra_path")),
            edge_margin=int(p(fs + "edge_margin_modules")),
            front_rows=int(p(fs + "front_rows")),
            width_factor=1.0,
            covered_rotors_lost=True,
            recycle=True,
            rho=float(p("environment.air_density")),
            g=float(p("environment.g")),
            deck_e=float(mat["youngs_modulus"]),
            deck_yield=float(mat["yield_strength"]),
            deck_density=float(mat["density"]),
            deck_deflection_ratio=float(p(fs + "deck_deflection_ratio")),
            deck_share=float(p(fs + "deck_share_of_structure")),
            wheel_load=float(p("full_scale.vehicle_mass")) * float(p("environment.g")) / 4.0 * float(p(fs + "dynamic_factor")),
            contact_radius=deck_grating.contact_radius(float(p(fs + "tyre_width")), float(p(fs + "tyre_contact_length"))),
            duct_radius_ratio=lay.duct_radius / lay.flat_to_flat,
            grating_area_ratio=lay.disk_to_duct_area_ratio,
        )
        v.update(over)
        return cls(**v)  # type: ignore[arg-type]

    def with_(self, **kw: object) -> "Inputs":
        return replace(self, **kw)  # type: ignore[arg-type]

    @property
    def e_mission(self) -> float:
        """Mission energy per kg of pack [J/kg]."""
        return self.e_cell / (1.0 + self.pack_overhead) * self.usable * (1.0 - self.reserve) * 3600.0

    @property
    def deck_factor(self) -> float:
        return deck.hover_power_factor(deck.k_thin_sharp(self.open_area), self.fm, self.grating_area_ratio)

    def deck_mass(self) -> float:
        """Grating mass of one module carrying the dynamic wheel load [kg] (inf if impossible)."""
        a = self.duct_radius_ratio * self.module_size
        h = deck_grating.minimum_depth(self.wheel_load, a, self.open_area, self.deck_e, self.deck_yield,
                                       self.contact_radius, deflection_limit=self.deck_deflection_ratio * 2 * a)
        return (1.0 - self.open_area) * h * self.deck_density * hex_area(self.module_size)


@dataclass(frozen=True)
class Layout:
    length: float
    width: float
    n_platform: int
    n_transit: int
    rotor_area: float
    module_area: float
    covered_area: float

    @property
    def n_total(self) -> int:
        return self.n_platform + self.n_transit


def count_hexagons(width: float, length: float, size: float, offsets: int = 4) -> int:
    """Fewest hexagons (flat-to-flat ``size``) covering a ``length x width`` rectangle."""
    t = tiling.hexagon(hex_area(size))
    spacing = size / 12.0
    xs = np.arange(0.0, length + 1e-9, spacing)
    ys = np.arange(0.0, width + 1e-9, spacing)
    xx, yy = np.meshgrid(xs, ys)
    best = 10**9
    for i in range(offsets):
        for j in range(offsets):
            ox, oy = i * size / offsets, j * size / offsets
            best = min(best, tiling.tiles_covering(t, xx.ravel() + ox, yy.ravel() + oy))
    return best


def layout(inp: Inputs, module_mass: float = 0.0) -> Layout:
    """Platform and transit module counts for a module size."""
    s = inp.module_size
    a_hex = hex_area(s)
    length = inp.wheelbase + inp.tyre_width + 2 * inp.edge_margin * s + (inp.front_rows * s if inp.recycle else 0.0)
    width = (inp.track + inp.tyre_width + 2 * inp.edge_margin * s) * inp.width_factor
    n_p = count_hexagons(width, length, s)
    covered = inp.body_length * inp.body_width if inp.covered_rotors_lost else 0.0
    rotor_area = inp.phi * max(n_p * a_hex - covered, 0.0)
    n_tr = 0
    if inp.recycle:
        rate = inp.v_car * n_p / length
        # The landing slot moves ahead with the car: a module flying back at v_module closes on it
        # at v_module - v_car, so the flight leg stretches by 1 / (1 - v_car / v_module).
        if inp.v_module <= inp.v_car:
            raise ValueError("module transit speed must exceed the crossing speed")
        t_tr = (inp.dock_time + (length + inp.extra_path) / inp.v_module) / (1.0 - inp.v_car / inp.v_module)
        n_tr = math.ceil(rate * t_tr)
    return Layout(length, width, n_p, n_tr, rotor_area, a_hex, covered)


def hover_power(weight: float, rotor_area: float, inp: Inputs) -> float:
    """Electrical hover power [W] of a lifting system with deck loss and drive efficiency."""
    if rotor_area <= 0:
        return math.inf
    return weight**1.5 / math.sqrt(2 * inp.rho * rotor_area) / inp.fm * inp.deck_factor / inp.eta_drive


@dataclass(frozen=True)
class Result:
    inputs: Inputs
    layout: Layout
    closes: bool
    module_mass: float
    battery_mass_module: float
    propulsion_mass_module: float
    structure_mass_module: float
    total_mass: float
    platform_power: float
    transit_power: float
    disk_loading: float
    wake_velocity: float
    beaufort: int
    battery_mass_total: float
    energy_per_km_kwh: float
    max_endurance_s: float

    @property
    def total_power(self) -> float:
        return self.platform_power + self.transit_power


def _module_power(m: float, inp: Inputs, lay: Layout) -> float:
    """Electrical power of one loaded lifting module [W] (platform power / lifting modules)."""
    w = (lay.n_platform * m + inp.payload) * inp.g
    p_plat = hover_power(w, lay.rotor_area, inp)
    n_lift = lay.rotor_area / (inp.phi * lay.module_area)
    return p_plat / n_lift


def _structure(m: float, inp: Inputs, m_deck: float) -> float:
    return max(inp.f_struct * m, m_deck / inp.deck_share)


def _residual(m: float, inp: Inputs, lay: Layout, battery_time: float, m_deck: float) -> float:
    p_mod = _module_power(m, inp, lay)
    m_b = p_mod * battery_time / inp.e_mission
    m_prop = p_mod * inp.eta_drive * inp.thrust_to_weight**1.5 / inp.sp_motor
    return _structure(m, inp, m_deck) + m_b + m_prop + inp.m_avionics - m


def close_module(inp: Inputs, lay: Layout, battery_time: float) -> float | None:
    """Smallest module mass that closes for a battery sized for ``battery_time``; None if none."""
    m_deck = inp.deck_mass()
    if not math.isfinite(m_deck):
        return None
    grid = np.geomspace(max(inp.m_avionics, 1e-3), 1e6, 400)
    prev_m, prev_r = grid[0], _residual(grid[0], inp, lay, battery_time, m_deck)
    for m in grid[1:]:
        r = _residual(m, inp, lay, battery_time, m_deck)
        if prev_r > 0 >= r:
            return float(brentq(_residual, prev_m, m, args=(inp, lay, battery_time, m_deck)))
        prev_m, prev_r = m, r
    return None


def max_endurance(inp: Inputs, lay: Layout) -> tuple[float, float]:
    """Largest hover time any battery mass gives (bisection on closure); returns (t, m)."""
    lo, hi = 0.0, 4 * 3600.0
    if close_module(inp, lay, lo + 1.0) is None:
        return 0.0, math.nan
    for _ in range(50):
        mid = 0.5 * (lo + hi)
        if close_module(inp, lay, mid) is None:
            hi = mid
        else:
            lo = mid
    m = close_module(inp, lay, lo)
    return lo, (m if m is not None else math.nan)


def evaluate(inp: Inputs, with_max_endurance: bool = True) -> Result:
    """Close the design for ``inp.mission_time`` and report power, downwash and masses."""
    lay = layout(inp)
    t_max = max_endurance(inp, lay)[0] if with_max_endurance else math.nan
    m = close_module(inp, lay, inp.mission_time)
    if m is None:
        nan = math.nan
        return Result(inp, lay, False, nan, nan, nan, nan, nan, nan, nan, nan, nan, 12, nan, nan, t_max)
    p_mod = _module_power(m, inp, lay)
    w = (lay.n_platform * m + inp.payload) * inp.g
    p_plat = hover_power(w, lay.rotor_area, inp)
    a_mod_rot = inp.phi * lay.module_area
    p_tr = lay.n_transit * hover_power(m * inp.g, a_mod_rot, inp)
    dl = w / lay.rotor_area
    wake = environment.wake_velocity_from_disk_loading(dl, inp.rho)
    m_b = p_mod * inp.mission_time / inp.e_mission
    m_prop = p_mod * inp.eta_drive * inp.thrust_to_weight**1.5 / inp.sp_motor
    return Result(
        inputs=inp,
        layout=lay,
        closes=True,
        module_mass=m,
        battery_mass_module=m_b,
        propulsion_mass_module=m_prop,
        structure_mass_module=_structure(m, inp, inp.deck_mass()),
        total_mass=lay.n_total * m + inp.payload,
        platform_power=p_plat,
        transit_power=p_tr,
        disk_loading=dl,
        wake_velocity=wake,
        beaufort=environment.beaufort(wake),
        battery_mass_total=lay.n_total * m_b,
        energy_per_km_kwh=(p_plat + p_tr) / inp.v_car * 1000.0 / 3.6e6,
        max_endurance_s=t_max,
    )
