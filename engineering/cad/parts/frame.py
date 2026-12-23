"""Aluminium 2.5D frame parts (6061-T6 plate): motor arm, dock spoke, hub plate.

All three lie in the bottom layer of the module. Arms and spokes are 4 mm plate with
their bottom face on z = z_bot; the 2 mm hub plate sits on top of their inner ends
(lap joint, 2 x M3 per arm/spoke) and is the floor of the core.
"""
from __future__ import annotations

import math

import cadquery as cq

from common import bar, cyl, prism
from params import G, mm
from parts.motor_seat import ear_points as seat_ear_points
from parts.pod_shell import boss_x

ARM_W = mm("cad.frame.arm_width")
R_IN = mm("cad.frame.arm_inner_radius")
R_OUT = mm("cad.frame.arm_outer_radius")
PAD_D = mm("cad.frame.motor_pad_diameter")
SPOKE_W = mm("cad.frame.spoke_width")
SPOKE_R = mm("cad.frame.spoke_outer_radius")
HUB_A = mm("cad.frame.hub_apothem")

# lap-joint bolt radii under the hub plate
LAP_R = (R_IN + 8.0, HUB_A - 8.0)


def arm() -> cq.Workplane:
    """HX-AL-01 motor arm, pod-local (+x radial). The motor stands on the canted seat HX-AL-09."""
    z0, z1 = G.z_bot, G.z_arm_top
    a = bar((R_IN, 0), (R_OUT, 0), ARM_W, z0, z1)
    a = a.union(cyl(PAD_D / 2, z0, z1, G.rotor_r_pos, 0))
    a = a.edges("|Z").fillet(2.0)
    # lap joint, duct bosses and the two screws of the canted motor seat (HX-AL-09). The seat
    # ears lie on the arm axis, symmetric about the rotor, so one arm serves both cant signs.
    holes = [(x, 0.0) for x in LAP_R] + [(x, 0.0) for x in boss_x()] + list(seat_ear_points())
    for p in holes:
        a = a.cut(cyl(1.65, z0 - 1, z1 + 1, *p))
    a = a.cut(cyl(4.0, z0 - 1, z1 + 1, G.rotor_r_pos, 0))  # drain / inspection hole under the seat
    # lightening slots (keep material around holes)
    for xa, xb in ((HUB_A + 6, G.rotor_r_pos - PAD_D / 2 - 6),
                   (G.rotor_r_pos + PAD_D / 2 + 6, boss_x()[1] - 7)):
        if xb - xa > 12:
            slot = (cq.Workplane("XY").workplane(offset=z0 - 1)
                    .center((xa + xb) / 2, 0).slot2D(xb - xa, ARM_W - 9).extrude(G.arm_t + 2))
            a = a.cut(slot)
    return a


def spoke() -> cq.Workplane:
    """HX-AL-02 dock spoke, spoke-local (+x along the face normal)."""
    z0, z1 = G.z_bot, G.z_arm_top
    s = bar((R_IN, 0), (SPOKE_R, 0), SPOKE_W, z0, z1).edges("|Z").fillet(1.5)
    # pin block (probe faces) at apothem - 7/-17; insert carrier (receptacle faces) further in
    from parts.dock import CARRIER_SCREWS_U
    holes = [LAP_R[0], LAP_R[1] - 6.0, G.apothem - 7.0, G.apothem - 17.0] + [G.apothem + u for u in CARRIER_SCREWS_U]
    for x in holes:
        s = s.cut(cyl(1.65 if x < 150 else 2.1, z0 - 1, z1 + 1, x, 0))
    xa, xb = LAP_R[1] + 22.0, G.apothem + CARRIER_SCREWS_U[0] - 5.0
    slot = (cq.Workplane("XY").workplane(offset=z0 - 1)
            .center((xa + xb) / 2, 0).slot2D(xb - xa, SPOKE_W - 5).extrude(G.arm_t + 2))
    return s.cut(slot)


def hub_plate() -> cq.Workplane:
    """HX-AL-03 hub plate (body frame). Hexagon with flats facing the rotor directions."""
    z0, z1 = G.z_arm_top, G.z_hub_top
    circ = HUB_A / math.cos(math.radians(30))
    h = (cq.Workplane("XY").workplane(offset=z0).polygon(6, 2 * circ).extrude(z1 - z0)
         .edges("|Z").fillet(6.0))
    # lap-joint holes on the 12 radial directions
    for k in range(12):
        ang = math.radians(30.0 * k)
        rs = LAP_R if k % 2 else (LAP_R[0], LAP_R[1] - 6.0)
        for r in rs:
            h = h.cut(cyl(1.65, z0 - 1, z1 + 1, r * math.cos(ang), r * math.sin(ang)))
    # rangefinder window in the +y crescent (beside the pack), baro vent, lightening holes
    from parts.purchased import LIDAR_POS
    # optics window 22 x 12 under the +x end of the rangefinder, clear of the arm along 90 deg
    # (under the plate, x within +-7.5) and of its lap bolts
    h = h.cut(cq.Workplane("XY").workplane(offset=z0 - 1).center(LIDAR_POS[0] + 6.0, LIDAR_POS[1])
              .rect(22, 12).extrude(5))
    h = h.cut(cyl(3.0, z0 - 1, z1 + 1, -20.0, 46.0))  # baro vent under the FC
    from parts.core import TRAY_POSTS
    for p in TRAY_POSTS:  # battery tray screws (M2.5 into the plate, tapped)
        h = h.cut(cyl(1.05, z0 - 1, z1 + 1, *p))
    for k in range(12):
        ang = math.radians(15.0 + 30.0 * k)
        if k in (2, 3):  # under the FC (baro vent side): keep solid for its mount
            continue
        h = h.cut(cyl(6.5, z0 - 1, z1 + 1, 60.0 * math.cos(ang), 60.0 * math.sin(ang)))
    for k in range(4):
        ang = math.radians(45.0 + 90.0 * k)
        h = h.cut(cyl(9.0, z0 - 1, z1 + 1, 36.0 * math.cos(ang), 36.0 * math.sin(ang)))
    # core-shell mounting holes (6, at the face-direction corners) and tray posts
    for k in range(6):
        ang = math.radians(60.0 * k)
        h = h.cut(cyl(1.4, z0 - 1, z1 + 1, 84.0 * math.cos(ang), 84.0 * math.sin(ang)))
    return h
