"""Purchased components as simple envelopes (body frame unless noted).

Their masses come from hx500.yaml; the envelope only carries the mass distribution
(uniform density = mass / envelope volume) and the packaging check.
"""
from __future__ import annotations

import cadquery as cq

from common import box, cyl
from params import G, mm, val
from parts import core, dock

# Core layout for the 3-layer 6S3P pack (x +-65.5, y +-36.3, on the hub plate):
FC_POS = (0.0, 47.0)        # on edge, +y crescent
LIDAR_POS = (14.0, 63.0)    # +y crescent, clear of the core-shell screw tab at 60 deg, looks down through the hub-plate window
CM5_POS = (0.0, -46.0)      # on edge, -y crescent
ESC_X = 70.8                # on edge in the +-x corners of the core hexagon
UWB_POS = (0.0, 66.0, 26.0)


def motor() -> cq.Workplane:  # pod-local
    d, h = mm("cad.propulsion_cad.motor_body_diameter"), mm("cad.propulsion_cad.motor_body_height")
    return cyl(d / 2, G.z_arm_top, G.z_arm_top + h, G.rotor_r_pos, 0)


def propeller() -> cq.Workplane:  # pod-local
    hub = cyl(7.0, G.z_prop - G.prop_hub_h / 2, G.z_prop + G.prop_hub_h / 2, G.rotor_r_pos, 0)
    disk = cyl(G.rotor_r, G.z_prop - 0.5, G.z_prop + 0.5, G.rotor_r_pos, 0)
    return disk.union(hub)


def battery() -> cq.Workplane:
    bx, by, bz = core.battery_envelope()
    z0 = mm("cad.core.tray_top_z")
    return box(-bx / 2, bx / 2, -by / 2, by / 2, z0, z0 + bz)


def flight_controller() -> cq.Workplane:
    x, y, z = mm("cad.avionics_cad.fc_box")
    z0 = G.z_hub_top + 3.0  # on edge: board plane x-z, thickness along y
    return box(FC_POS[0] - x / 2, FC_POS[0] + x / 2, FC_POS[1] - z / 2, FC_POS[1] + z / 2, z0, z0 + y)


def cm5_carrier() -> cq.Workplane:
    x, y, z = mm("cad.avionics_cad.cm5_carrier_box")
    z0 = G.z_hub_top + 3.0
    return box(CM5_POS[0] - x / 2, CM5_POS[0] + x / 2, CM5_POS[1] - y / 2, CM5_POS[1] + y / 2, z0, z0 + z)


def esc(side=1) -> cq.Workplane:
    """4-in-1 ESC on edge (board plane y-z) in the +-x corner of the core hexagon."""
    x, y, z = mm("cad.avionics_cad.esc_box")
    z0 = G.z_hub_top + 1.0
    cx = side * ESC_X
    return box(cx - z / 2, cx + z / 2, -y / 2, y / 2, z0, z0 + x)


def lidar() -> cq.Workplane:
    x, y, z = mm("cad.avionics_cad.lidar_box")
    z0 = G.z_hub_top
    cx, cy = LIDAR_POS
    return box(cx - x / 2, cx + x / 2, cy - y / 2, cy + y / 2, z0, z0 + z)  # long axis along x, over the window


def uwb() -> cq.Workplane:
    x, y, z = mm("cad.avionics_cad.uwb_box")
    return box(UWB_POS[0] - x / 2, UWB_POS[0] + x / 2, UWB_POS[1] - y / 2, UWB_POS[1] + y / 2,
               UWB_POS[2], UWB_POS[2] + z)


def camera() -> cq.Workplane:  # dock-local frame of the face it looks through
    x, y, z = mm("cad.avionics_cad.camera_box")
    t = mm("cad.pod.camera_offset_t")
    zc = mm("cad.pod.feature_z")
    panel = 1.6
    board = box(-panel - 8.0, -panel, t - x / 2, t + x / 2, zc - y / 2, zc + y / 2)
    lens = (cq.Workplane("YZ").workplane(offset=-panel - 8.0).center(t, zc).circle(6.0)
            .extrude(panel + 8.0 - 0.3))  # M12 lens through the panel window, 0.3 mm behind the face
    return board.union(lens)


def radio() -> cq.Workplane:
    """Wi-Fi/ESP radio module, in the -y crescent next to the CM5 carrier."""
    return box(-15, 15, -66, -56, G.z_hub_top + 3.0, G.z_hub_top + 9.0)


def wiring_core() -> cq.Workplane:
    """Mass-only stand-in: power distribution, XT60, harness inside the core."""
    return box(-15, 15, 40, 54, G.z_hub_top + 46.0, G.z_hub_top + 51.0)  # above the FC


def wiring_arm() -> cq.Workplane:  # pod-local, motor leads along the arm
    return box(mm("cad.core.hatch_apothem"), G.rotor_r_pos - 18, 10.5, 13.5, G.z_bot + 0.5, G.z_arm_top - 0.5)


def fasteners() -> cq.Workplane:  # pod-local mass-only ring segment over the pod
    return box(150, 190, -20, 20, -1.0, 1.0)
