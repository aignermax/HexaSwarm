"""HX-AL-09 canted motor seat (6061-T6), one per rotor, pod-local frame (+x radial).

The top face is tilted by |geometry.rotor_cant| about the arm axis (ADR-0009); it is built
for a positive cant and turned 180 deg about the rotor axis for a negative one
(rotor_mount.placement). Two ears on the arm axis take 2 x M3 from below the arm (tapped
through). The motor bolts on with 4 x M3 x 6 low-head screws from below, their heads in
spot faces perpendicular to the motor axis.

Machined on the 3-axis mill from 10 mm plate in 3 setups: (1) flat, profile and the two
tapped ear holes; (2) on a 10 deg angle block, face the top plane and drill the motor holes
and the shaft bore square to it; (3) top face down on parallels, which makes the motor axis
vertical, spot-face the four screw-head seats from below.
"""
from __future__ import annotations

import cadquery as cq

from common import box, cyl
from params import G, mm
from rotor_mount import (COS_C, SEAT_R, SIN_C, SEAT_T_MAX, axis_local, cant_magnitude_deg, in_plane_basis,
                         motor_base_local, seat_plan_centre)

EAR_X = mm("cad.frame.motor_seat_ear_x")
EAR_W = mm("cad.frame.motor_seat_ear_width")
EAR_END = EAR_X + 4.0           # ear end beyond the screw axis
MOTOR_SQ = mm("cad.propulsion_cad.motor_bolt_square")
HEAD_D, HEAD_H = mm("cad.propulsion_cad.motor_screw_head")
SPOT_R = HEAD_D / 2.0 + 0.35    # spot face Ø6.2 for the DIN 7984 head
CLAMP = 2.2                     # seat material under the screw head, along the motor axis
SHAFT_BORE_R = 5.0              # shaft end and circlip clearance
TAP_DRILL_R = 1.25              # M3 tap drill Ø2.5


def _along_axis(r, start, length):
    """Cylinder of radius r from `start` along the motor axis (negative length: downwards)."""
    a = cq.Vector(*axis_local())
    if length < 0:
        a, length = -a, -length
    return cq.Workplane(obj=cq.Solid.makeCylinder(r, length, cq.Vector(*start), a))


def motor_hole_points():
    """Motor screw axes on the seat top face (motor bolt square, in the tilted plane)."""
    p = motor_base_local()
    e1, e2 = in_plane_basis()
    h = MOTOR_SQ / 2.0
    return [tuple(p[k] + sx * h * e1[k] + sy * h * e2[k] for k in range(3))
            for sx in (-1, 1) for sy in (-1, 1)]


def ear_points():
    return [(G.rotor_r_pos - EAR_X, 0.0), (G.rotor_r_pos + EAR_X, 0.0)]


def footprint(z0, z1, grow=0.0):
    """Plan outline of the seat (disk under the motor plus the two ears), extruded."""
    cx, cy = seat_plan_centre()
    disk = cyl(SEAT_R + grow, z0, z1, cx, cy)
    ears = box(G.rotor_r_pos - EAR_END - grow, G.rotor_r_pos + EAR_END + grow,
               -EAR_W / 2 - grow, EAR_W / 2 + grow, z0, z1)
    return disk.union(ears)


def footprint_both_signs(z0, z1, grow=0.0):
    """Union of the seat outline for both cant signs (for parts shared by all six rotors)."""
    f = footprint(z0, z1, grow)
    turned = f.rotate((G.rotor_r_pos, 0, 0), (G.rotor_r_pos, 0, 1), 180.0)
    return f.union(turned)


def build() -> cq.Workplane:
    z0 = G.z_arm_top
    s = footprint(z0, z0 + SEAT_T_MAX + 2.0).edges("|Z").fillet(2.0)
    # everything above the tilted top plane goes
    p = motor_base_local()
    above = (cq.Workplane("XY").box(400, 400, 60, centered=(True, True, False))
             .rotate((0, 0, 0), (1, 0, 0), -cant_magnitude_deg())
             .translate(p))
    s = s.cut(above)
    s = s.cut(_along_axis(SHAFT_BORE_R, p, -40.0).union(_along_axis(SHAFT_BORE_R, p, 40.0)))
    for h in motor_hole_points():
        s = s.cut(_along_axis(1.65, h, -30.0))
        seat_of_head = tuple(h[k] - CLAMP * axis_local()[k] for k in range(3))
        s = s.cut(_along_axis(SPOT_R, seat_of_head, -30.0))
    for x, y in ear_points():
        s = s.cut(cyl(TAP_DRILL_R, z0 - 1, z0 + SEAT_T_MAX + 3, x, y))
    return s


def head_inside_seat_margin() -> float:
    """Smallest distance (mm, along the motor axis) between a screw-head bottom and the seat
    bottom face; > 0 means every head sits inside its spot face, clear of the arm."""
    out = []
    for h in motor_hole_points():
        # axial distance from the head bottom (CLAMP + HEAD_H below the top face) to the
        # bottom plane z = z_arm_top
        # bottom plane z = z_arm_top; the low rim of the tilted head is HEAD_D/2 sin c lower
        z_head_bottom = h[2] - (CLAMP + HEAD_H) * COS_C - HEAD_D / 2.0 * SIN_C
        out.append((z_head_bottom - G.z_arm_top) / COS_C)
    return min(out)


def motor() -> cq.Workplane:
    """HX-BY-10 motor envelope on the canted seat (pod-local, positive cant)."""
    d, h = mm("cad.propulsion_cad.motor_body_diameter"), mm("cad.propulsion_cad.motor_body_height")
    return _along_axis(d / 2.0, motor_base_local(), h)


def propeller() -> cq.Workplane:
    """Propeller envelope: hub and a 1 mm disk of geometry.rotor_diameter, square to the axis."""
    from rotor_mount import prop_centre_local
    c = prop_centre_local()
    a = axis_local()
    lo = lambda d: tuple(c[k] - d * a[k] for k in range(3))  # noqa: E731
    hub = _along_axis(7.0, lo(G.prop_hub_h / 2.0), G.prop_hub_h)
    disk = _along_axis(G.rotor_r, lo(0.5), 1.0)
    return disk.union(hub)
