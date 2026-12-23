"""Canted rotor mounts (ADR-0009): seat geometry, rotor axes and blade-tip clearances.

Every motor stands on an HX-AL-09 seat whose top face is tilted by |geometry.rotor_cant| about
the arm (radial) axis. "+" tilts the thrust axis towards the counter-clockwise tangent:

    axis (body frame) = (-sin a sin c, cos a sin c, cos c),  a = 30 deg + 60 deg i

In the pod-local frame of rotor i (+x radial, +y the CCW tangent) the axis is (0, sin c, cos c).
A negative cant is the positive seat turned 180 deg about the rotor axis, so one seat part
and one arm part serve all six rotors (`placement`).

The seat shifts the motor base tangentially so that the propeller hub stays on the duct axis
(`cad.frame.motor_seat_keep_prop_on_axis`). The tilted blade circle then reaches the duct wall
only at its radial tips, at the untilted clearance, and moves R sin c up and down at its
tangential tips. Values are calculated from hx500.yaml; nothing here is measured.
"""
from __future__ import annotations

import json
import math

from params import G, REPO, mm, rotor_angle_deg, val
from rounding import canonical, q

OUT = REPO / "engineering" / "generated" / "rotor_mounts.json"

SEAT_R = mm("cad.frame.motor_seat_diameter") / 2.0
SEAT_T_MIN = mm("cad.frame.motor_seat_min_thickness")
KEEP_ON_AXIS = bool(val("cad.frame.motor_seat_keep_prop_on_axis"))
# motor base to propeller centre, along the motor axis
HUB_ABOVE_BASE = G.motor_h + G.prop_hub_h / 2.0


def cants_deg() -> list[float]:
    return [float(c) for c in val("geometry.rotor_cant")]


def cant_magnitude_deg() -> float:
    """One seat part for every rotor: all cants must have the same magnitude."""
    mags = {round(abs(c), 9) for c in cants_deg()}
    if len(mags) != 1:
        raise ValueError(f"geometry.rotor_cant {cants_deg()}: the CAD has one seat part, so every "
                         "rotor needs the same cant magnitude")
    return mags.pop()


def sign(i: int) -> int:
    return -1 if cants_deg()[i] < 0 else 1


C = math.radians(cant_magnitude_deg())
SIN_C, COS_C, TAN_C = math.sin(C), math.cos(C), math.tan(C)
# vertical seat thickness on the motor axis (top face through the motor base centre)
SEAT_T_CENTRE = SEAT_T_MIN + SEAT_R * TAN_C
SEAT_T_MAX = SEAT_T_MIN + 2.0 * SEAT_R * TAN_C


# ---- positive seat, pod-local frame (mm) ----------------------------------------------
def axis_local() -> tuple[float, float, float]:
    return (0.0, SIN_C, COS_C)


def motor_base_local() -> tuple[float, float, float]:
    """Centre of the motor base on the seat top face."""
    dy = -HUB_ABOVE_BASE * SIN_C if KEEP_ON_AXIS else 0.0
    return (G.rotor_r_pos, dy, G.z_arm_top + SEAT_T_CENTRE)


def seat_plan_centre() -> tuple[float, float]:
    p = motor_base_local()
    return (p[0], p[1])


def prop_centre_local() -> tuple[float, float, float]:
    p, a = motor_base_local(), axis_local()
    return tuple(p[k] + HUB_ABOVE_BASE * a[k] for k in range(3))


def in_plane_basis():
    """Two unit vectors spanning the seat top face / propeller plane: radial, tilted tangent."""
    return (1.0, 0.0, 0.0), (0.0, COS_C, -SIN_C)


def seat_top_z(x: float, y: float) -> float:
    """Height of the seat top plane at plan point (x, y), pod-local."""
    p = motor_base_local()
    return p[2] - (y - p[1]) * TAN_C


def placement(i: int, angle_deg: float):
    """(angle, offset) of an instance whose shape is built for a positive cant in the pod-local
    frame: a negative cant turns it by 180 deg about the rotor axis first."""
    if sign(i) > 0:
        return angle_deg, (0.0, 0.0, 0.0)
    a = math.radians(angle_deg)
    d = 2.0 * G.rotor_r_pos
    return angle_deg + 180.0, (d * math.cos(a), d * math.sin(a), 0.0)


# ---- blade-tip clearances -------------------------------------------------------------
def _tip_points(n: int = 720):
    """Blade-tip circle (radius geometry.rotor_diameter / 2), pod-local, positive seat."""
    c = prop_centre_local()
    e1, e2 = in_plane_basis()
    r = G.rotor_r
    pts = []
    for k in range(n):
        t = 2.0 * math.pi * k / n
        pts.append(tuple(c[j] + r * (math.cos(t) * e1[j] + math.sin(t) * e2[j]) for j in range(3)))
    return pts


def grating_underside_z() -> float:
    """Lowest face of the inlet grating over the rotor (radial ribs, ring and hub disk)."""
    return G.z_top - mm("cad.pod.grating_rib_depth")


def clearances() -> dict:
    """Blade-tip clearances in mm for the positive seat (a negative seat is its mirror image
    about the rotor axis, so the numbers are the same)."""
    pts = _tip_points()
    duct = min(G.bore_r - math.hypot(p[0] - G.rotor_r_pos, p[1]) for p in pts)
    z_hi = max(p[2] for p in pts)
    z_lo = min(p[2] for p in pts)
    return {
        "duct_wall_mm": duct,
        "grating_mm": grating_underside_z() - z_hi,
        "exhaust_guard_mm": z_lo - G.z_guard_top,
        "tip_rise_mm": z_hi - prop_centre_local()[2],
        "tip_drop_mm": prop_centre_local()[2] - z_lo,
        "required_mm": G.tip_clear,
    }


def clearance_without_recentring() -> float:
    """Duct-wall clearance if the motor base stayed on the rotor axis (the rejected layout)."""
    shift = HUB_ABOVE_BASE * SIN_C
    return G.bore_r - (shift + G.rotor_r * COS_C) if shift > 0 else G.bore_r - G.rotor_r


def axis_body(i: int) -> tuple[float, float, float]:
    a = math.radians(rotor_angle_deg(i))
    c = math.radians(cants_deg()[i])
    return (-math.sin(a) * math.sin(c), math.cos(a) * math.sin(c), math.cos(c))


def _to_body(p, i):
    """Pod-local point of the positive seat -> body frame for rotor i (with its sign)."""
    x, y, z = p
    if sign(i) < 0:
        x, y = 2.0 * G.rotor_r_pos - x, -y
    a = math.radians(rotor_angle_deg(i))
    return (x * math.cos(a) - y * math.sin(a), x * math.sin(a) + y * math.cos(a), z)


def report() -> dict:
    cl = clearances()
    rotors = []
    for i in range(int(val("geometry.rotor_count"))):
        rotors.append({
            "rotor": i,
            "cant_deg": cants_deg()[i],
            "axis": [q(x, 1e-6) for x in axis_body(i)],
            "motor_base_m": [q(x / 1000.0, 1e-6) for x in _to_body(motor_base_local(), i)],
            "prop_centre_m": [q(x / 1000.0, 1e-6) for x in _to_body(prop_centre_local(), i)],
        })
    return {
        "source": "engineering/cad/rotor_mount.py (ADR-0009 canted rotors, seat HX-AL-09)",
        "status": "preliminary, calculated from hx500.yaml; not measured",
        "frame": "module body frame: origin hex centre, z=0 mid-height of body, z up, metres",
        "seat": {
            "part": "HX-AL-09",
            "tilt_deg": cant_magnitude_deg(),
            "thickness_mm": {"min": q(SEAT_T_MIN, 0.01), "on_axis": q(SEAT_T_CENTRE, 0.01),
                             "max": q(SEAT_T_MAX, 0.01)},
            "motor_base_shift_mm": q(-motor_base_local()[1], 0.01),
            "prop_on_duct_axis": KEEP_ON_AXIS,
        },
        "tip_clearance_mm": {k: q(v, 0.01) for k, v in cl.items()},
        "duct_wall_clearance_without_recentring_mm": q(clearance_without_recentring(), 0.01),
        "rotors": rotors,
    }


def write(path=OUT):
    d = report()
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(canonical(d), indent=2) + "\n", encoding="utf-8", newline="\n")
    return d


if __name__ == "__main__":
    print(json.dumps(report()["tip_clearance_mm"], indent=1))
