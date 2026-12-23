"""Docking hardware, dock-local frame: X = u (outward face normal, u = 0 on the face
plane), Y = t (CCW tangent), Z = body z.

Concept (documentation/mechanical/docking_concepts.md): one tapered probe pin with a
spring-held latch bolt (passive retention), one anti-roll dowel, four contact pads.
Probe faces 0, 2, 4; receptacle faces 1, 3, 5.

Compliant float (rev A2, after simulation S03): the receptacle insert (Al latch core +
printed lead-in cone) floats +-FLOAT in u, t and z inside an Al carrier on elastomer pads
(about 2e4 N/m per axis), then meets metal hard stops. The pin-seated and bolt Hall
sensors ride on the insert. Retention load path at the hard stop:
pin -> latch bolt -> insert core -> core ears -> carrier ear slots -> carrier -> dock spoke.
Probe side: pin -> Al pin block -> dock spoke. Printed housings carry pads, servo, sensors.
"""
from __future__ import annotations

import math

import cadquery as cq

from common import box, cyl
from params import G, mm, val

GAP = G.dock_gap
PIN_D = mm("docking.pin_diameter")
PIN_R = PIN_D / 2
HALF_ANGLE = math.radians(val("docking.cone_half_angle_deg"))
CAPTURE = mm("docking.capture_radius")
MOUTH_R = PIN_R + CAPTURE
CONE_DEPTH = (MOUTH_R - PIN_R) / math.tan(HALF_ANGLE)
PZ = mm("cad.dock.primary_z")
PROTRUDE = mm("cad.dock.pin_protrusion")
EMBED = mm("cad.dock.pin_embed")
NOTCH = mm("cad.dock.notch_depth")
LATCH_U = mm("cad.dock.latch_depth")  # depth of the bolt plane in the receptacle
BOLT_T = mm("cad.dock.bolt_thickness")
TRAVEL = mm("cad.dock.bolt_travel")
SEC_D = mm("cad.dock.secondary_d")
SEC_P = mm("cad.dock.secondary_protrusion")
SEC_T = mm("cad.dock.secondary_t")
SEC_MOUTH = mm("cad.dock.secondary_mouth_r")
SEC_CONE = (SEC_MOUTH - SEC_D / 2) / math.tan(HALF_ANGLE)
PAD_T = mm("cad.dock.pad_t")
PAD_Z = mm("cad.dock.pad_z")
PAD = mm("cad.dock.pad_size")
HW = mm("cad.dock.housing_half_width")
PLATE = 3.0  # housing front plate
Z0 = G.z_arm_top            # housings and blocks stand on the dock spoke
Z1 = G.z_deck_bot           # and reach the underside of the pod decks
NOSE_TIP_R = 1.5
# Receptacle depth reached by the pin tip when docked (faces GAP apart)
PIN_TIP_DEPTH = PROTRUDE - GAP
BORE_DEPTH = PIN_TIP_DEPTH + 3.0
SPRING_L = 8.0
BOLT_L = 10.0   # bolt length along its travel (z): the bolt rises from below into the notch
BOLT_W = 10.0   # bolt width along t
# ---- compliant float (cad.dock.float_*)
FLOAT = mm("cad.dock.float_travel")
PAD_L = mm("cad.dock.float_pad_lateral")      # (a, b, h)
PAD_A = mm("cad.dock.float_pad_axial")
PRE = mm("cad.dock.float_pad_preload")
POCKET = PAD_L[2] - FLOAT - PRE                # pocket depth so the pad is preloaded by PRE
# ---- insert core (HX-AL-05), receptacle-local mm
CU0, CU1 = -(BORE_DEPTH + 3.0), -(LATCH_U - 2.2)        # rear face, front face
CT = 9.0                                              # core half width (t)
ZC0, ZC1 = PZ - 25.0, PZ + 13.0                       # core bottom, top
EAR = (CU0, CU0 + 3.0, 4.0)                           # ears: u0, u1, depth beyond CT
BOLT_TOP = PZ - (PIN_R - NOTCH) - 0.1                 # bolt top when locked
U_BOLT = (-(LATCH_U + BOLT_T), -LATCH_U)
SCREWS = ((-6.0, PZ + 10.0), (6.0, PZ - 20.0))        # M3 core -> nose (t, z)
T_ZPAD = 5.5                                          # t of the top/bottom pads (clear of the plug)
# ---- carrier (HX-AL-07) + cap (HX-AL-08)
CW_IN = CT + FLOAT                                    # carrier inner half width
SLOT = (EAR[0] - FLOAT - POCKET, EAR[1] + FLOAT + POCKET)   # ear slot incl. pad pockets (u)
U_LAT = SLOT[1] + 1.5 + PAD_L[0] / 2                  # u of the t/z float pads, 1.5 mm web to the slot
CW_OUT = CT + EAR[2] + FLOAT + 2.5                    # carrier outer half width
CA_U0, CA_U1 = SLOT[0] - 2.5, U_LAT + PAD_L[0] / 2 + 3.0
CAP_Z0 = ZC1 + FLOAT
CAP_Z1 = CAP_Z0 + POCKET + 1.6
FLOOR_Z1 = ZC0 - FLOAT
CARRIER_SCREWS_U = (CA_U0 + 2.5 + 1.0, -31.0)         # M4 from below through the spoke
# ---- printed lead-in cone (HX-PR-09), floats with the core
NOSE_R = MOUTH_R + 1.5
NOSE_FLANGE = (CU1, CU1 + 3.0)
# pull-out force: strain-gauge full bridge on the outer face of the -t carrier wall beside the
# ear slot (the wall is the flexure): (u centre, z centre, size, thickness)
GAUGE = ((EAR[1] + FLOAT + SLOT[1]) / 2 + 1.0, PZ - 12.0, 6.0, 0.3)
# legacy name used by the drawings / mass report
BLOCK_U = (CU0, CU1)


def _ucyl(r, u0, u1, t=0.0, z=0.0):
    return cq.Workplane("YZ").workplane(offset=u0).center(t, z).circle(r).extrude(u1 - u0)


def _ucone(r0, r1, u0, u1, t=0.0, z=0.0):
    """Solid frustum along u: radius r0 at u0, r1 at u1."""
    return cq.Workplane("XY").add(
        cq.Solid.makeCone(r0, r1, abs(u1 - u0), cq.Vector(u0, t, z),
                          cq.Vector(1 if u1 > u0 else -1, 0, 0)))


def _pads():
    p = None
    for t in (-PAD_T, PAD_T):
        for z in PAD_Z:
            b = box(0, (GAP - FLOAT) / 2, t - PAD / 2, t + PAD / 2, z - PAD / 2, z + PAD / 2)
            p = b if p is None else p.union(b)
    return p


def _housing_frame(depth):
    """Front plate, pads, side ribs and top/bottom flanges of a printed housing."""
    h = box(-PLATE, 0, -HW, HW, Z0, Z1).edges("|X").fillet(3)
    h = h.union(_pads())
    for t in (-HW, HW - 1.6):
        h = h.union(box(-depth, -PLATE, t, t + 1.6, Z0, Z1))
    h = h.union(box(-depth, -PLATE, -HW, HW, Z1 - 2.0, Z1))   # top flange (screws up into the decks)
    return h


# ---------------------------------------------------------------------------- probe side
def probe_pin() -> cq.Workplane:
    """HX-ST-01 probe pin, 1.4305 stainless, made on the mill (collet block)."""
    nose_len = (PIN_R - NOSE_TIP_R) / math.tan(HALF_ANGLE)
    body = _ucyl(PIN_R, -EMBED, PROTRUDE - nose_len, z=PZ)
    nose = _ucone(PIN_R, NOSE_TIP_R, PROTRUDE - nose_len, PROTRUDE, z=PZ)
    pin = body.union(nose)
    # latch notch: one-sided flat on the underside (the receptacle bolt rises from below)
    u_bolt = GAP + LATCH_U
    pin = pin.cut(box(u_bolt - 0.3, u_bolt + BOLT_T + 0.5, -6, 6, PZ - PIN_R - 1, PZ - (PIN_R - NOTCH)))
    # anti-rotation flat for the set screw (top), lightening bore from the back
    pin = pin.cut(box(-EMBED - 1, -6, -6, 6, PZ + PIN_R - 0.8, PZ + 6))
    pin = pin.cut(_ucyl(mm("cad.dock.pin_bore_d") / 2, -EMBED - 1, 20.0, z=PZ))
    return pin


def secondary_dowel(sign=1) -> cq.Workplane:
    """ISO 8734 dowel 6 x 30 (purchased)."""
    return _ucyl(SEC_D / 2, SEC_P - 30.0, SEC_P, t=sign * SEC_T, z=PZ)


def _block_profile(u0, u1, t0, t1):
    """Al block around the pin axis with a leg down to the spoke (2.5D, (t,z) profile)."""
    head = box(u0, u1, t0, t1, PZ - 8, PZ + 8)
    leg = box(u0, u1, -5.5, 5.5, Z0, PZ - 8)
    foot = box(u0, u1, -9, 9, Z0, Z0 + 4)
    blk = head.union(leg).union(foot)
    if u1 - u0 > 14.0:  # lightening window through the leg, 4 mm flanges front and back
        blk = blk.cut(box(u0 + 4.0, u1 - 4.0, -6, 6, Z0 + 11.0, PZ - 11.0))
    return blk


def pin_block() -> cq.Workplane:
    """HX-AL-04 pin block (6061-T6)."""
    u0, u1 = -(EMBED + 3.0), -PLATE
    b = _block_profile(u0, u1, -9, 9)
    b = b.cut(_ucyl(PIN_R, -EMBED - 0.1, 0, z=PZ))  # 10 H7 (nominal)
    b = b.cut(cyl(1.7, PZ, PZ + 10, -EMBED / 2 - 1, 0))  # M4 set screw (tapped) onto the flat
    for u in (-7.0, -17.0):  # M4 tapped into the leg from below (spoke screws)
        b = b.cut(cyl(1.65, Z0 - 1, Z0 + 10, u, 0))
    return b


def probe_housing() -> cq.Workplane:
    """HX-PR-07 probe housing (printed PA12-CF)."""
    depth = EMBED + 4.0
    h = _housing_frame(depth)
    h = h.union(_ucyl(7.0, -13.0, -PLATE, t=SEC_T, z=PZ))  # dowel boss
    h = h.cut(_ucyl(PIN_R + 0.3, -depth - 1, 1, z=PZ))
    h = h.cut(_ucyl(SEC_D / 2 - 0.02, -14.0, 1, t=SEC_T, z=PZ))
    h = h.cut(box(-EMBED - 3.5, -PLATE + 0.01, -9.5, 9.5, Z0 - 1, PZ + 9.5))  # pin-block pocket
    return h


# ------------------------------------------------------------------------ receptacle side
def _zslot_pad_pocket(u0, u1, t0, t1, z_bottom, z_top):
    """Pad pocket milled from the top (open upwards, closed by the cap): 2.5D."""
    return box(u0, u1, t0, t1, z_bottom, z_top)


def latch_core() -> cq.Workplane:
    """HX-AL-05 floating latch core (6061-T6): pin bore, vertical bolt slot, spring bore,
    ears for the axial hard stops, Hall pockets. Floats with the cone nose."""
    b = box(CU0, CU1, -CT, CT, ZC0, ZC1)
    for sg in (-1, 1):
        b = b.union(box(EAR[0], EAR[1], sg * CT, sg * (CT + EAR[2]), ZC0, ZC1))
    b = b.cut(_ucyl(PIN_R, CU0 + 3.0, CU1 + 1, z=PZ))                         # bore 10 H8
    u0, u1 = U_BOLT
    b = b.cut(box(u0 - 0.1, u1 + 0.1, -BOLT_W / 2 - 0.1, BOLT_W / 2 + 0.1,
                  BOLT_TOP - BOLT_L - TRAVEL - 0.1, PZ + PIN_R + 1.0))       # bolt slot
    ub = (u0 + u1) / 2
    b = b.cut(cyl(2.75, ZC0 - 1, BOLT_TOP - BOLT_L + 0.5, ub, 0))           # spring bore + M6x0.75 plug
    b = b.cut(box(CU0 - 0.1, CU0 + 2.7, -2.2, 2.2, PZ - 2.2, PZ + 2.2))       # pin-seated Hall pocket
    b = b.cut(box(u0, u1, CT - 2.0, CT + 0.1, BOLT_TOP - BOLT_L - TRAVEL - 2.0, BOLT_TOP - BOLT_L + 2.0))  # bolt Hall
    for t, z in SCREWS:                                                       # M3 x 25 from the rear
        b = b.cut(_ucyl(1.7, CU0 - 1, CU1 + 1, t=t, z=z))
    return b


def latch_bolt(locked=True) -> cq.Workplane:
    """HX-AL-06 latch bolt (6061-T6, hard anodised): rises from below into the pin notch."""
    top = BOLT_TOP - (0 if locked else TRAVEL)
    u0, u1 = U_BOLT
    bolt = box(u0, u1, -BOLT_W / 2, BOLT_W / 2, top - BOLT_L, top)
    # lead-in chamfer on the face side so the arriving pin nose cams the bolt down
    return bolt.edges(">Z and >X").chamfer(BOLT_T * 0.9)


def latch_spring(locked=True) -> cq.Workplane:
    top = BOLT_TOP - BOLT_L - (0 if locked else TRAVEL)
    ub = sum(U_BOLT) / 2
    length = (top - (ZC0 + 4.0))
    return cq.Workplane("XY").workplane(offset=ZC0 + 4.0).center(ub, 0).circle(2.5).circle(2.0).extrude(length)


def float_nose() -> cq.Workplane:
    """HX-PR-09 lead-in cone (printed PA12-CF), screwed to the latch core; floats with it."""
    f0, f1 = NOSE_FLANGE
    n = box(f0, f1, -CT, CT, ZC0 + 1.0, ZC1 - 1.0)
    n = n.union(_ucyl(NOSE_R, -8.0, 0.0, z=PZ))
    n = n.union(_ucone(PIN_R + 3.0, NOSE_R, f1 - 0.01, -8.0, z=PZ))
    n = n.cut(_ucone(MOUTH_R, PIN_R + 0.3, 0.01, -CONE_DEPTH - 0.01, z=PZ))
    n = n.cut(_ucyl(PIN_R + 0.3, f0 - 1, -CONE_DEPTH + 0.5, z=PZ))
    for t, z in SCREWS:                                     # heat-set inserts M3
        n = n.cut(_ucyl(2.0, f0 - 1, f1 - 0.5, t=t, z=z))
    return n


def insert_carrier() -> cq.Workplane:
    """HX-AL-07 insert carrier (6061-T6, 2 setups): floor, side walls with ear slots, pad
    pockets milled from the top. Stops: core sides/floor/cap after FLOAT, ears after FLOAT."""
    c = box(CA_U0, CA_U1, -CW_OUT, CW_OUT, Z0, CAP_Z0)
    c = c.cut(box(CA_U0 - 1, CA_U1 + 1, -CW_IN, CW_IN, FLOOR_Z1, CAP_Z0 + 1))   # core cavity
    for sg in (-1, 1):
        t_in, t_out = sorted((sg * CW_IN - sg * 0.1, sg * (CT + EAR[2] + FLOAT)))
        c = c.cut(box(EAR[0] - FLOAT, EAR[1] + FLOAT, t_in, t_out, FLOOR_Z1, CAP_Z0 + 1))  # ear slot
        tp0, tp1 = sorted((sg * (CT + EAR[2] / 2 - PAD_A[1] / 2), sg * (CT + EAR[2] / 2 + PAD_A[1] / 2)))
        zb = PZ - PAD_A[0] / 2
        c = c.cut(_zslot_pad_pocket(SLOT[0], EAR[0] - FLOAT + 0.01, tp0, tp1, zb, CAP_Z0 + 1))   # axial pads
        c = c.cut(_zslot_pad_pocket(EAR[1] + FLOAT - 0.01, SLOT[1], tp0, tp1, zb, CAP_Z0 + 1))
        tw0, tw1 = sorted((sg * (CW_IN - 0.01), sg * (CW_IN + POCKET)))
        c = c.cut(_zslot_pad_pocket(U_LAT - PAD_L[0] / 2, U_LAT + PAD_L[0] / 2, tw0, tw1,
                                    PZ - PAD_L[1] / 2, CAP_Z0 + 1))                          # t pads
    c = c.cut(box(U_LAT - PAD_L[0] / 2, U_LAT + PAD_L[0] / 2, T_ZPAD - PAD_L[1] / 2, T_ZPAD + PAD_L[1] / 2,
                  FLOOR_Z1 - POCKET, FLOOR_Z1 + 0.01))                                       # bottom pad
    c = c.cut(box(sum(U_BOLT) / 2 - 1.0, sum(U_BOLT) / 2 + 1.0, -CW_OUT - 1, 0, FLOOR_Z1 - 1.5, FLOOR_Z1 + 0.01))  # pull-wire groove (-t, to the servo)
    for u in CARRIER_SCREWS_U:
        c = c.cut(cyl(1.65, Z0 - 1, FLOOR_Z1 - 3.5, u, 0))                                   # M4 tapped
    for u in (CA_U0 + 2.0, CA_U1 - 2.0):
        for sg in (-1, 1):
            c = c.cut(cyl(1.05, CAP_Z0 - 6, CAP_Z0 + 1, u, sg * (CW_OUT - 1.6)))            # M2.5 cap screws
    # bottom relief beside the spoke: clears the exhaust guards (cut in the bottom setup)
    for sg in (-1, 1):
        c = c.cut(box(CA_U0 - 1, CA_U1 + 1, sg * 6.0, sg * (CW_OUT + 1), Z0 - 1, G.z_guard_top + 0.3))
    # lightening: pocket from below between the screws, 2 mm skin under the pads
    c = c.cut(box(CARRIER_SCREWS_U[0] + 3.5, CARRIER_SCREWS_U[1] - 3.5, -CW_OUT + 2.0, CW_OUT - 2.0,
                  Z0 - 1, FLOOR_Z1 - POCKET - 1.5))
    return c


def carrier_cap() -> cq.Workplane:
    """HX-AL-08 carrier cap (6061-T6 plate): top stop and top pad pocket."""
    c = box(CA_U0, CA_U1, -CW_OUT, CW_OUT, CAP_Z0, CAP_Z1)
    c = c.cut(box(U_LAT - PAD_L[0] / 2, U_LAT + PAD_L[0] / 2, T_ZPAD - PAD_L[1] / 2, T_ZPAD + PAD_L[1] / 2,
                  CAP_Z0 - 0.01, CAP_Z0 + POCKET))
    for u in (CA_U0 + 2.0, CA_U1 - 2.0):
        for sg in (-1, 1):
            c = c.cut(cyl(1.35, CAP_Z0 - 1, CAP_Z1 + 1, u, sg * (CW_OUT - 1.6)))
    return c


def float_pads() -> cq.Workplane:
    """HX-BY-05 elastomer float pads (8 per receptacle), at their preloaded nominal size."""
    pads = []
    zb = PZ - PAD_A[0] / 2
    for sg in (-1, 1):
        tc = sg * (CT + EAR[2] / 2)
        for u0, u1 in ((SLOT[0], EAR[0]), (EAR[1], SLOT[1])):
            pads.append(box(u0, u1, tc - PAD_A[1] / 2, tc + PAD_A[1] / 2, zb, zb + PAD_A[0]))
        tw0, tw1 = sorted((sg * CT, sg * (CW_IN + POCKET)))
        pads.append(box(U_LAT - PAD_L[0] / 2, U_LAT + PAD_L[0] / 2, tw0, tw1, PZ - PAD_L[1] / 2, PZ + PAD_L[1] / 2))
    for z0, z1 in ((FLOOR_Z1 - POCKET, ZC0), (ZC1, CAP_Z0 + POCKET)):
        pads.append(box(U_LAT - PAD_L[0] / 2, U_LAT + PAD_L[0] / 2, T_ZPAD - PAD_L[1] / 2, T_ZPAD + PAD_L[1] / 2, z0, z1))
    out = pads[0]
    for p in pads[1:]:
        out = out.union(p)
    return out


def receptacle_housing() -> cq.Workplane:
    """HX-PR-08 receptacle housing (printed PA12-CF): pads, window for the floating cone,
    secondary cone with a float-clearance bore, servo bay."""
    h = _housing_frame(-NOSE_FLANGE[0] - 1.0)
    wall = 2.5
    h = h.cut(_ucyl(NOSE_R + FLOAT + 0.3, -PLATE - 1, 1, z=PZ))                       # nose window
    sw = 1.5  # secondary cone wall: keeps the cone inside the housing width (tag/camera panels beside it)
    h = h.union(_ucone(SEC_MOUTH + sw, SEC_D / 2 + FLOAT + wall, 0, -SEC_CONE, t=-SEC_T, z=PZ))
    h = h.union(_ucyl(SEC_D / 2 + FLOAT + wall, -(SEC_P - GAP + 3.0), -SEC_CONE + 0.01, t=-SEC_T, z=PZ))
    h = h.cut(_ucone(SEC_MOUTH, SEC_D / 2 + FLOAT, 0.01 + GAP / 2, -SEC_CONE - 0.01, t=-SEC_T, z=PZ))
    h = h.cut(_ucyl(SEC_MOUTH, 0, GAP, t=-SEC_T, z=PZ))
    h = h.cut(_ucyl(SEC_D / 2 + FLOAT, -(SEC_P - GAP + 1.0), 0, t=-SEC_T, z=PZ))      # roll stop, float clearance
    # servo bracket beside the housing (-t side), shallow behind the face
    sx, st, sz = mm("cad.dock.servo_box")
    t1 = -HW - 11.0
    bracket = box(-sx - 3.5, -PLATE, t1 - st - 2, -HW + 0.5, PZ - sz / 2 - 2, PZ - sz / 2)
    return h.union(bracket)


def servo(fitted=True) -> cq.Workplane:
    sx, st, sz = mm("cad.dock.servo_box")
    t1 = -HW - 11.0
    return box(-sx - 3.5, -3.5, t1 - st, t1, PZ - sz / 2, PZ + sz / 2)


def sensor_pack() -> cq.Workplane:
    """On the floating core: Hall at the bore bottom (pin seated), Hall beside the bolt tail.
    On the carrier: strain-gauge bridge on the -t wall beside the ear slot (pull-out load)."""
    u0, u1 = U_BOLT
    hall_bolt = box(u0 + 0.3, u1 - 0.3, CT - 1.9, CT - 0.1, BOLT_TOP - BOLT_L - TRAVEL - 1.5, BOLT_TOP - BOLT_L + 1.5)
    hall_tip = box(CU0 + 0.5, CU0 + 2.5, -2, 2, PZ - 2, PZ + 2)
    ug, zg, sg, tg = GAUGE
    gauge = box(ug - sg / 2, ug + sg / 2, -CW_OUT - tg, -CW_OUT, zg - sg / 2, zg + sg / 2)
    return hall_bolt.union(hall_tip).union(gauge)


def place(shape: cq.Workplane, face: int) -> cq.Workplane:
    return shape.translate((G.apothem, 0, 0)).rotate((0, 0, 0), (0, 0, 1), 60.0 * face)
