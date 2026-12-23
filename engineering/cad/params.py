"""Loader for engineering/parameters/hx500.yaml.

Every dimension in the CAD comes from here. Values in the YAML are SI (m, kg);
CadQuery works in millimetres, so `mm()` converts lengths.
"""
from __future__ import annotations

import math
from functools import lru_cache
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[2]
YAML_PATH = REPO / "engineering" / "parameters" / "hx500.yaml"


@lru_cache(maxsize=1)
def raw() -> dict:
    with open(YAML_PATH, encoding="utf-8") as fh:
        return yaml.safe_load(fh)


def val(path: str):
    """Value at a dotted path, e.g. 'geometry.flat_to_flat'. Returns `value` if present."""
    node = raw()
    for key in path.split("."):
        node = node[key]
    if isinstance(node, dict) and "value" in node:
        return node["value"]
    return node


def mm(path: str):
    """Length parameter in millimetres (scalar or list)."""
    v = val(path)
    if isinstance(v, (list, tuple)):
        return [x * 1000.0 for x in v]
    return v * 1000.0


def density(material: str) -> float:
    """kg/m^3 for a material key of `materials` or `cad.extra_materials`."""
    mats = raw()["materials"]
    if material in mats:
        return mats[material]["density"]
    return raw()["cad"]["extra_materials"][material]["density"]


# ---- frequently used derived geometry (mm) -------------------------------------------
class G:
    """Derived module geometry in mm. Computed from the YAML only."""

    apothem = mm("geometry.flat_to_flat") / 2.0
    circumradius = apothem / math.cos(math.radians(30))
    body_h = mm("geometry.body_height")
    z_top = body_h / 2.0
    z_bot = -body_h / 2.0
    deck_t = mm("geometry.deck_thickness")
    z_deck_bot = z_top - deck_t
    rotor_r_pos = mm("geometry.rotor_radius_position")
    rotor_d = mm("geometry.rotor_diameter")
    rotor_r = rotor_d / 2.0
    tip_clear = mm("geometry.rotor_tip_clearance_min")
    bore_r = rotor_r + tip_clear  # duct inner radius
    duct_wall = mm("cad.pod.duct_wall")
    duct_r_out = bore_r + duct_wall
    seam = mm("cad.manufacturing.seam_gap")
    dock_gap = mm("geometry.dock_gap")

    # bottom layer stack
    arm_t = mm("cad.frame.arm_thickness")
    z_arm_top = z_bot + arm_t
    hub_t = mm("cad.frame.hub_thickness")
    z_hub_top = z_arm_top + hub_t
    guard_t = mm("cad.pod.guard_thickness")
    z_guard_top = z_arm_top + guard_t
    z_duct_bot = z_guard_top
    motor_h = mm("cad.propulsion_cad.motor_body_height")
    prop_hub_h = mm("cad.propulsion_cad.prop_hub_height")
    z_prop = z_arm_top + motor_h + prop_hub_h / 2.0

    hatch_apothem = mm("cad.core.hatch_apothem")


def rotor_angle_deg(i: int) -> float:
    """Rotors sit on the vertex directions 30 + 60 i."""
    return 30.0 + 60.0 * i


def face_angle_deg(i: int) -> float:
    """Outward normal of face i."""
    return 60.0 * i


def rotor_xy_mm(i: int) -> tuple[float, float]:
    a = math.radians(rotor_angle_deg(i))
    return (G.rotor_r_pos * math.cos(a), G.rotor_r_pos * math.sin(a))


def spin(i: int) -> int:
    """+1 = CCW seen from above."""
    return int(val("geometry.rotor_spin_pattern")[i])


def is_probe_face(i: int) -> bool:
    return i % 2 == 0
