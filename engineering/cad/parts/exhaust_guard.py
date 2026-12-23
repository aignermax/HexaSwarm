"""HX-PR-02 exhaust guard (printed PETG), one under each rotor, pod-local frame.

Sits on top of the motor arm and carries the foot of the duct wall. Coarse honeycomb,
keeps fingers and debris out of the rotor from below (REQ-MECH-006).
"""
from __future__ import annotations

import cadquery as cq

from common import cyl, hex_mesh_face, kite_points, prism
from params import G, mm
from parts.motor_seat import footprint_both_signs
from parts.pod_shell import boss_x

CELL = mm("cad.pod.guard_cell")
WALL = 1.0
R_OUT = G.duct_r_out + 3.0


def open_ratio_nominal() -> float:
    return (CELL / (CELL + WALL)) ** 2


def build() -> cq.Workplane:
    z0 = G.z_arm_top
    t = G.guard_t
    rot = (G.rotor_r_pos, 0.0)
    motor_r = mm("cad.propulsion_cad.motor_body_diameter") / 2 + 1.5

    def skip(p):
        dx, dy = p[0] - rot[0], p[1] - rot[1]
        return (dx * dx + dy * dy) ** 0.5 < motor_r + CELL * 0.6

    mesh, _ = hex_mesh_face(rot, G.bore_r, CELL + WALL, CELL, z0, t, extra_cut=skip,
                             partial=True)
    g = mesh.union(cq.Workplane("XY").workplane(offset=z0).center(*rot)
                   .circle(R_OUT).circle(G.bore_r).extrude(t))
    g = g.union(cyl(motor_r + 3.0, z0, z0 + t, *rot))
    g = g.cut(cyl(motor_r, z0 - 1, z0 + t + 1, *rot))
    kite = prism(kite_points(mm("cad.core.hatch_apothem") + G.seam / 2), z0 - 1, z0 + t + 1)
    g = g.intersect(kite)
    for x in boss_x():
        g = g.union(cyl(3.5, z0, z0 + t, x, 0)).cut(cyl(1.7, z0 - 1, z0 + t + 1, x, 0))
    # the canted motor seats stand on the arm in the same layer: clear both cant signs by 0.5 mm
    g = g.cut(footprint_both_signs(z0 - 1, z0 + t + 1, grow=0.5))
    hub_clear = mm("cad.frame.hub_apothem") + 0.5  # stay clear of the hub plate (same layer)
    return g.cut(cq.Workplane("XY").box(200, 400, 20).translate((hub_clear - 100, 0, z0)))
