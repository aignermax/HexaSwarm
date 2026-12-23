"""Docking hardware, dock-local frame: X = u (outward face normal, u = 0 on the face
plane), Y = t (CCW tangent), Z = body z. Receptacle depth d = -u.

Concept (documentation/mechanical/docking_concepts.md): one probe pin with a 35° nose and a
short locating land, a spring-held latch bolt (passive retention), an ejector plunger, one
anti-roll dowel in a horizontal groove, four contact pads. Probe faces 0, 2, 4; receptacle
faces 1, 3, 5.

Rev A3 (corner withdrawal): a module docked on two faces 60° apart leaves along their
bisector, 30° off each pin axis. Every engaged feature is therefore either a >= 35° cone, a
short cylinder whose engagement L satisfies L tan 30° < float, or a groove open in t
(dock_calcs.oblique_withdrawal).

Compliant float (rev A2, simulation S03): the receptacle insert (Al latch core + printed
lead-in cone) floats +-FLOAT in u, t and z inside a two-piece Al carrier on elastomer pads,
then meets metal hard stops. Retention load path at the hard stop:
pin -> latch bolt -> core -> core ears -> carrier ear slots -> carrier halves -> M4 -> spoke.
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
CONE_DEPTH = (MOUTH_R - PIN_R) / math.tan(HALF_ANGLE)   # cone reaches the pin radius here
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
SEC_MOUTH = mm("cad.dock.secondary_mouth_r")            # groove mouth half height (z)
PAD_T = mm("cad.dock.pad_t")
PAD_Z = mm("cad.dock.pad_z")
PAD = mm("cad.dock.pad_size")
HW = mm("cad.dock.housing_half_width")
PLATE = 3.0  # housing front plate
Z0 = G.z_arm_top            # housings and blocks stand on the dock spoke
Z1 = G.z_deck_bot           # and reach the underside of the pod decks
NOSE_TIP_R = 1.5
NOSE_LEN = (PIN_R - NOSE_TIP_R) / math.tan(HALF_ANGLE)
# ---- seated pin, receptacle depths
PIN_TIP_DEPTH = PROTRUDE - GAP                  # tip depth when docked (faces GAP apart)
PIN_BODY_DEPTH = PIN_TIP_DEPTH - NOSE_LEN       # deepest full-diameter point of the pin
LAND_ENGAGE = PIN_BODY_DEPTH - CONE_DEPTH       # full-diameter engagement in the 10 H8 land
BORE_DEPTH = PIN_TIP_DEPTH + 0.5                # flat bottom of the 10 H8 bore, 0.5 tip clearance
NOTCH_U = (LATCH_U - 0.3, LATCH_U + BOLT_T + 0.5)   # notch depth range on the seated pin
BOLT_L = 10.0   # bolt length along its travel (z): the bolt rises from below into the notch
BOLT_W = 10.0   # bolt width along t
SLOT_W = BOLT_T + 0.2                            # bolt slot, Ø3 end mill finished to 3.2
SLOT_END_R = SLOT_W / 2                          # full-radius slot ends: the square bolt clears them
# ---- ejector (docking.ejector_*): plunger at the bore bottom pushes the pin tip
EJ_F = val("docking.ejector_force")
EJ_STROKE = mm("docking.ejector_stroke")
EJ_STEM_R = 1.75                                 # Ø3.5 stainless stem
EJ_HOLE_R = 2.1                                  # Ø4.2 hole through the web
EJ_HEAD_R, EJ_HEAD_L = 2.5, 2.0                  # Ø5 x 2 NdFeB disc magnet as the head
EJ_BORE_R = 2.75                                 # Ø5.5 bore from the rear
EJ_WEB = (BORE_DEPTH, BORE_DEPTH + 2.0)          # depth range of the web between the bores
EJ_SPRING_L0 = 11.0                              # free length; 0 N at full extension
EJ_TIP_FREE = PIN_TIP_DEPTH - EJ_STROKE          # stem tip depth when extended
EJ_PLUG = (EJ_WEB[1] + EJ_HEAD_L + EJ_SPRING_L0, EJ_WEB[1] + EJ_HEAD_L + EJ_SPRING_L0 + 4.0)
# ---- compliant float (cad.dock.float_*)
FLOAT = mm("cad.dock.float_travel")
PAD_L = mm("cad.dock.float_pad_lateral")      # (a, b, h)
PAD_A = mm("cad.dock.float_pad_axial")
PRE = mm("cad.dock.float_pad_preload")
POCKET = PAD_L[2] - FLOAT - PRE                # pocket depth so the pad is preloaded by PRE
# ---- insert core (HX-AL-05), receptacle-local mm
CU0, CU1 = -EJ_PLUG[1], -(LATCH_U - 2.2)              # rear face, front face
CT = 9.0                                              # core half width (t)
ZC0, ZC1 = PZ - 26.0, PZ + 11.0                       # core bottom, top
EAR = (CU0, CU0 + 3.0, 4.0)                           # ears: u0, u1, depth beyond CT
EAR_Z = (PZ - 8.0, PZ + 8.0)                          # ears only around the pin axis
BOLT_TOP = PZ - (PIN_R - NOTCH) - 0.1                 # bolt top when locked = upper stop
U_BOLT = (-(LATCH_U + BOLT_T), -LATCH_U)
UB = sum(U_BOLT) / 2
STOP_PIN_Z = BOLT_TOP - BOLT_L + 2.5                  # Ø2 cross pin, bolt upper stop
STOP_PIN_U = (CU1, U_BOLT[0] - 3.0)                   # blind hole from the front face
SCREWS = ((-6.0, PZ - 21.0), (6.0, PZ - 21.0))        # M3 cone -> core, from the front (t, z)
SCREW_TAP_DEPTH = 9.0
T_ZPAD = 5.5                                          # t of the top/bottom pads
# ---- two-piece carrier: lower HX-AL-07 (Z0 .. SPLIT_Z) + upper HX-AL-08 (SPLIT_Z .. CAP_Z1)
CW_IN = CT + FLOAT                                    # carrier inner half width
SLOT = (EAR[0] - FLOAT - POCKET, EAR[1] + FLOAT + POCKET)   # ear slot incl. pad pockets (u)
U_LAT = SLOT[1] + 1.5 + PAD_L[0] / 2                  # u of the t/z float pads
CW_OUT = CT + EAR[2] + FLOAT + 2.5                    # carrier outer half width
CA_U0, CA_U1 = SLOT[0] - 6.0, U_LAT + PAD_L[0] / 2 + 6.0
CAV_U0 = CU0 - FLOAT - 1.0                            # closed rear end of the core cavity
SPLIT_Z = PZ                                          # parting plane of the two halves
CAP_Z0 = SPLIT_Z                                      # legacy name (drawings): bottom of HX-AL-08
FLOOR_Z1 = ZC0 - FLOAT
ROOF_Z0 = ZC1 + FLOAT
CAP_Z1 = ROOF_Z0 + 3.0
CARRIER_SCREWS_U = (CA_U0 + 3.5, CA_U1 - 3.5)         # M4 x 10 from below through the spoke
JOINT_SCREWS = ((SLOT[0] - 3.0, 13.0), (SLOT[0] - 3.0, -13.0), (CA_U1 - 2.7, 13.0), (CA_U1 - 2.7, -13.0))
JOINT_TAP_DEPTH = 11.0                                # M3 x 25 upper -> lower, 8 mm engagement
# ---- printed lead-in cone (HX-PR-09), floats with the core
NOSE_R = MOUTH_R + 1.5
NOSE_FLANGE = (CU1, CU1 + 5.0)
# pull-out force: strain-gauge full bridge on the outer face of the -t lower carrier wall
# beside the ear slot: (u centre, z centre, size, thickness)
GAUGE = ((EAR[1] + FLOAT + SLOT[1]) / 2 + 1.0, PZ - 12.0, 6.0, 0.3)
# anti-roll groove (receptacle housing), open in t
SEC_LAND_H = SEC_D / 2 + FLOAT                        # groove half height behind the lead-in
SEC_LEAD = (SEC_MOUTH - SEC_LAND_H) / math.tan(math.radians(60.0))
SEC_DEPTH = SEC_P - GAP + 1.0
# latch cam HX-PR-10 (over-centre crank on the servo output)
CRANK_R = mm("cad.dock.servo_horn_radius")
SERVO_T1 = -HW - 11.0
# legacy name used by the drawings / mass report
BLOCK_U = (CU0, CU1)


def _ucyl(r, u0, u1, t=0.0, z=0.0):
    return cq.Workplane("YZ").workplane(offset=u0).center(t, z).circle(r).extrude(u1 - u0)


def _ucone(r0, r1, u0, u1, t=0.0, z=0.0):
    """Solid frustum along u: radius r0 at u0, r1 at u1."""
    return cq.Workplane("XY").add(
        cq.Solid.makeCone(r0, r1, abs(u1 - u0), cq.Vector(u0, t, z),
                          cq.Vector(1 if u1 > u0 else -1, 0, 0)))


def _uz_prism(points, t0, t1):
    """Prism from a closed (u, z) polygon, extruded over t0..t1."""
    w = cq.Workplane("XZ").polyline(points).close().extrude(t1 - t0)   # XZ extrudes towards -Y
    return w.translate((0, t1, 0))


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
    body = _ucyl(PIN_R, -EMBED, PROTRUDE - NOSE_LEN, z=PZ)
    nose = _ucone(PIN_R, NOSE_TIP_R, PROTRUDE - NOSE_LEN, PROTRUDE, z=PZ)
    pin = body.union(nose)
    # latch notch: one-sided flat on the underside (the receptacle bolt rises from below)
    u0, u1 = (GAP + x for x in NOTCH_U)
    pin = pin.cut(box(u0, u1, -6, 6, PZ - PIN_R - 1, PZ - (PIN_R - NOTCH)))
    # anti-rotation flat for the set screw (top), lightening bore from the back (ends 2.7 before the notch)
    pin = pin.cut(box(-EMBED - 1, -6, -6, 6, PZ + PIN_R - 0.8, PZ + 6))
    pin = pin.cut(_ucyl(mm("cad.dock.pin_bore_d") / 2, -EMBED - 1, u0 - 2.7, z=PZ))
    return pin


def secondary_dowel(sign=1) -> cq.Workplane:
    """ISO 8734 dowel 6 x 20 (purchased), 8 pressed in, 12 protruding."""
    return _ucyl(SEC_D / 2, SEC_P - 20.0, SEC_P, t=sign * SEC_T, z=PZ)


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
    for u in (-7.0, -17.0):  # M4 tapped 10 deep into the leg from below (M4 x 10: 7 engaged)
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
def _bore_cut():
    """Lead-in cone (35°) from the mouth to the pin radius, then the 10 H8 bore, flat bottom."""
    cone = _ucone(MOUTH_R, PIN_R, 0.01, -CONE_DEPTH, z=PZ)
    return cone.union(_ucyl(PIN_R, -BORE_DEPTH, -CONE_DEPTH + 0.01, z=PZ))


def _bolt_slot():
    """Slot milled from the top with a Ø3 end mill: full-radius ends outside the bolt corners."""
    u0, u1 = U_BOLT
    z0, z1 = BOLT_TOP - BOLT_L - TRAVEL - 0.1, ZC1 + 1.0
    s = box(u0 - 0.1, u1 + 0.1, -BOLT_W / 2 - 0.1, BOLT_W / 2 + 0.1, z0, z1)
    for sg in (-1, 1):
        s = s.union(cyl(SLOT_END_R, z0, z1, UB, sg * (BOLT_W / 2 + 0.1)))
    return s


def latch_core() -> cq.Workplane:
    """HX-AL-05 floating latch core (6061-T6), 4 setups (manufacturing.md): front cone end and
    10 H8 bore, slot open from the top, spring bore from below, ejector bore from the rear."""
    b = box(CU0, CU1, -CT, CT, ZC0, ZC1)
    for sg in (-1, 1):
        b = b.union(box(EAR[0], EAR[1], sg * CT, sg * (CT + EAR[2]), EAR_Z[0], EAR_Z[1]))
    b = b.cut(_bore_cut())                                                     # front
    b = b.cut(_bolt_slot())                                                    # top
    b = b.cut(cyl(2.75, ZC0 - 1, BOLT_TOP - BOLT_L + 0.5, UB, 0))              # bottom: spring bore + M6x0.75 plug
    b = b.cut(box(U_BOLT[0] - 4.0, U_BOLT[0] - 2.0, -1.5, 1.5, ZC0 - 0.1, PZ - 17.0))  # bottom: bolt Hall
    b = b.cut(_ucyl(1.0, STOP_PIN_U[1], CU1 + 0.1, z=STOP_PIN_Z))              # front: Ø2 stop pin
    for t, z in SCREWS:                                                        # front: M3 tapped
        b = b.cut(_ucyl(1.25, CU1 - SCREW_TAP_DEPTH, CU1 + 0.1, t=t, z=z))
    b = b.cut(_ucyl(EJ_HOLE_R, -EJ_WEB[1] - 0.01, -EJ_WEB[0] + 0.01, z=PZ))    # rear: Ø4.2 through the web
    b = b.cut(_ucyl(EJ_BORE_R, CU0 - 0.1, -EJ_WEB[1], z=PZ))                   # rear: Ø5.5 + M6x0.75 plug
    b = b.cut(box(CU0 - 0.1, -EJ_PLUG[0] + 5.5, 4.0, 7.0, PZ - 1.5, PZ + 1.5))  # rear: pin-seated Hall
    for z0, z1 in ((ZC0 - 0.1, ZC0 + POCKET), (ZC1 - POCKET, ZC1 + 0.1)):      # top / bottom: z pad pockets
        b = b.cut(box(U_LAT - PAD_L[0] / 2, U_LAT + PAD_L[0] / 2, T_ZPAD - PAD_L[1] / 2, T_ZPAD + PAD_L[1] / 2, z0, z1))
    return b


def latch_bolt(locked=True) -> cq.Workplane:
    """HX-AL-06 latch bolt (6061-T6, hard anodised): rises from below into the pin notch.
    Its elongated hole rides on the Ø2 stop pin: undocked it rests at the locked height."""
    top = BOLT_TOP - (0 if locked else TRAVEL)
    u0, u1 = U_BOLT
    bolt = box(u0, u1, -BOLT_W / 2, BOLT_W / 2, top - BOLT_L, top)
    # lead-in chamfer on the face side so the arriving pin nose cams the bolt down
    bolt = bolt.edges(">Z and >X").chamfer(BOLT_T * 0.9)
    zs = STOP_PIN_Z - (0 if locked else TRAVEL)       # where the stop pin sits in bolt coordinates
    hole = (cq.Workplane("YZ").workplane(offset=u0 - 1).center(0, zs - 1.05 + (2.1 + TRAVEL + 0.3) / 2)
            .slot2D(2.1 + TRAVEL + 0.3, 2.1, angle=90).extrude(BOLT_T + 2))
    return bolt.cut(hole)


def stop_pin() -> cq.Workplane:
    """ISO 8734 dowel 2 x 8, bolt upper stop, retained by the cone flange."""
    return _ucyl(1.0, CU1 - 8.0, CU1, z=STOP_PIN_Z)


def latch_spring(locked=True) -> cq.Workplane:
    top = BOLT_TOP - BOLT_L - (0 if locked else TRAVEL)
    length = (top - (ZC0 + 4.0))
    return cq.Workplane("XY").workplane(offset=ZC0 + 4.0).center(UB, 0).circle(2.5).circle(2.0).extrude(length)


def ejector_plunger(seated=True) -> cq.Workplane:
    """HX-ST-02 ejector plunger: Ø3.5 stainless stem + Ø5 x 2 magnet head (the pin-seated
    Hall reads it). Extended, its head rests on the web; seated, the pin tip has pushed it 6 mm."""
    d = EJ_STROKE if seated else 0.0
    stem = _ucyl(EJ_STEM_R, -(EJ_WEB[1] + d), -(EJ_TIP_FREE + d), z=PZ)
    head = _ucyl(EJ_HEAD_R, -(EJ_WEB[1] + EJ_HEAD_L + d), -(EJ_WEB[1] + d) + 0.001, z=PZ)
    return stem.union(head)


def ejector_spring(seated=True) -> cq.Workplane:
    """HX-BY-06 ejector compression spring, d 0.5, De 5, L0 11, about 1.33 N/mm."""
    d = EJ_STROKE if seated else 0.0
    u_head = -(EJ_WEB[1] + EJ_HEAD_L + d)
    return cq.Workplane("YZ").workplane(offset=-EJ_PLUG[0]).center(0, PZ).circle(2.5).circle(2.0) \
        .extrude(u_head - (-EJ_PLUG[0]))


def float_nose() -> cq.Workplane:
    """HX-PR-09 lead-in cone (printed PA12-CF), 5 mm flange clamped to the core by 2 M3 x 12
    low-head screws from the front (no inserts); floats with the core."""
    f0, f1 = NOSE_FLANGE
    n = box(f0, f1, -CT, CT, ZC0 + 1.0, ZC1 - 1.0)
    n = n.union(_ucyl(NOSE_R, f1 - 0.01, 0.0, z=PZ))
    n = n.cut(_bore_cut())
    for t, z in SCREWS:
        n = n.cut(_ucyl(1.7, f0 - 1, f1 + 1, t=t, z=z))
    return n


def _carrier_cuts():
    """Features shared by both carrier halves (each half machined from the parting plane)."""
    c = box(CAV_U0, CA_U1 + 1, -CW_IN, CW_IN, FLOOR_Z1, ROOF_Z0)                     # core cavity
    zb, zt = PZ - PAD_A[0] / 2, PZ + PAD_A[0] / 2
    for sg in (-1, 1):
        t_in, t_out = sorted((sg * CW_IN - sg * 0.1, sg * (CT + EAR[2] + FLOAT)))
        c = c.union(box(EAR[0] - FLOAT, EAR[1] + FLOAT, t_in, t_out, EAR_Z[0] - FLOAT, EAR_Z[1] + FLOAT))  # ear slot
        tp0, tp1 = sorted((sg * (CT + EAR[2] / 2 - PAD_A[1] / 2), sg * (CT + EAR[2] / 2 + PAD_A[1] / 2)))
        c = c.union(box(SLOT[0], EAR[0] - FLOAT + 0.01, tp0, tp1, zb, zt))           # axial pads
        c = c.union(box(EAR[1] + FLOAT - 0.01, SLOT[1], tp0, tp1, zb, zt))
        tw0, tw1 = sorted((sg * (CW_IN - 0.01), sg * (CW_IN + POCKET)))
        c = c.union(box(U_LAT - PAD_L[0] / 2, U_LAT + PAD_L[0] / 2, tw0, tw1,
                        PZ - PAD_L[1] / 2, PZ + PAD_L[1] / 2))                       # t pads
    return c


def _carrier_corner_chamfers(z0, z1, c=1.5):
    """1.5 mm chamfers on the two rear vertical corners (u = CA_U0): they clear the adjacent
    pod shell wall (the square corners overlapped it by 0.3 mm)."""
    cuts = []
    for sg in (-1, 1):
        tri = (cq.Workplane("XY").workplane(offset=z0 - 1)
               .polyline([(CA_U0 - 1, sg * (CW_OUT + 1)), (CA_U0 + c + 1, sg * (CW_OUT + 1)),
                          (CA_U0 - 1, sg * (CW_OUT - c - 1))]).close().extrude(z1 - z0 + 2))
        cuts.append(tri)
    return cuts[0].union(cuts[1])


def insert_carrier() -> cq.Workplane:
    """HX-AL-07 lower carrier half (6061-T6, 2 setups): floor, lower walls, lower halves of
    the ear slots and pad pockets, cut from the parting plane; M4 and lightening from below."""
    c = box(CA_U0, CA_U1, -CW_OUT, CW_OUT, Z0, SPLIT_Z).cut(_carrier_cuts())
    c = c.cut(_carrier_corner_chamfers(Z0, SPLIT_Z))
    for u in CARRIER_SCREWS_U:
        c = c.cut(cyl(1.65, Z0 - 1, FLOOR_Z1 + 1, u, 0))                     # M4 tapped through the floor
    for u, t in JOINT_SCREWS:
        c = c.cut(cyl(1.25, SPLIT_Z - JOINT_TAP_DEPTH, SPLIT_Z + 1, u, t))   # M3 tapped
    # bottom relief beside the spoke: clears the exhaust guards (cut in the bottom setup)
    for sg in (-1, 1):
        c = c.cut(box(CA_U0 - 1, CA_U1 + 1, sg * 6.0, sg * (CW_OUT + 1), Z0 - 1, G.z_guard_top + 0.3))
    # lightening: pocket from below between the M4 screws, 2 mm skin under the cavity
    c = c.cut(box(CARRIER_SCREWS_U[0] + 3.5, CARRIER_SCREWS_U[1] - 3.5, -CW_OUT + 2.0, CW_OUT - 2.0,
                  Z0 - 1, FLOOR_Z1 - 2.0))
    return c


def carrier_cap() -> cq.Workplane:
    """HX-AL-08 upper carrier half (6061-T6, 2 setups): roof, upper walls, upper halves of the
    ear slots and pad pockets, cut from the parting plane; 4 M3 x 25 into the lower half."""
    c = box(CA_U0, CA_U1, -CW_OUT, CW_OUT, SPLIT_Z, CAP_Z1).cut(_carrier_cuts())
    c = c.cut(_carrier_corner_chamfers(SPLIT_Z, CAP_Z1))
    for u, t in JOINT_SCREWS:
        c = c.cut(cyl(1.7, SPLIT_Z - 1, CAP_Z1 + 1, u, t))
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
    for z0, z1 in ((FLOOR_Z1, ZC0 + POCKET), (ZC1 - POCKET, ROOF_Z0)):      # bonded in the core pockets
        pads.append(box(U_LAT - PAD_L[0] / 2, U_LAT + PAD_L[0] / 2, T_ZPAD - PAD_L[1] / 2, T_ZPAD + PAD_L[1] / 2, z0, z1))
    out = pads[0]
    for p in pads[1:]:
        out = out.union(p)
    return out


def anti_roll_groove():
    """Receptacle groove for the dowel, open in t: 60° lead-in in z, then +-SEC_LAND_H."""
    pts = [(1.0, PZ + SEC_MOUTH), (0.0, PZ + SEC_MOUTH), (-SEC_LEAD, PZ + SEC_LAND_H),
           (-SEC_DEPTH, PZ + SEC_LAND_H), (-SEC_DEPTH, PZ - SEC_LAND_H), (-SEC_LEAD, PZ - SEC_LAND_H),
           (0.0, PZ - SEC_MOUTH), (1.0, PZ - SEC_MOUTH)]
    return _uz_prism(pts, -HW - 1.0, -(NOSE_R - 1.0))


def receptacle_housing() -> cq.Workplane:
    """HX-PR-08 receptacle housing (printed PA12-CF): pads, window for the floating cone,
    anti-roll groove (roll hard stop, open in t), servo bay."""
    h = _housing_frame(-NOSE_FLANGE[0] - 1.0)
    h = h.union(box(-(SEC_DEPTH + 2.5), -PLATE + 0.01, -HW, -(NOSE_R - 1.0),
                    PZ - SEC_LAND_H - 4.0, PZ + SEC_LAND_H + 4.0))                # groove boss
    h = h.cut(anti_roll_groove())
    h = h.cut(_ucyl(NOSE_R + FLOAT + 0.3, -SEC_DEPTH - 3, 1, z=PZ))               # nose window
    # servo bracket beside the housing (-t side), shallow behind the face
    sx, st, sz = mm("cad.dock.servo_box")
    bracket = box(-sx - 3.5, -PLATE, SERVO_T1 - st - 2, -HW + 0.5, PZ - sz / 2 - 2, PZ - sz / 2)
    return h.union(bracket)


def servo(fitted=True) -> cq.Workplane:
    sx, st, sz = mm("cad.dock.servo_box")
    return box(-sx - 3.5, -3.5, SERVO_T1 - st, SERVO_T1, PZ - sz / 2, PZ + sz / 2)


def servo_shaft_ut():
    sx, st, _ = mm("cad.dock.servo_box")
    return (-3.5 - sx / 2, SERVO_T1 - st + 6.0)


def latch_cam() -> cq.Workplane:
    """HX-PR-10 over-centre latch cam (printed PA12-CF) on the servo spline: the pull wire
    hangs on a crank pin at CRANK_R. 10° -> 190° pulls about 2 r = 4.1 mm; past the dead
    centre (180°) the lug stops it at 190°, so the bolt spring holds the cam there: the bolt
    stays retracted while the ejector pushes the probe out, also with the servo unpowered."""
    _, _, sz = mm("cad.dock.servo_box")
    u, t = servo_shaft_ut()
    z0 = PZ + sz / 2 + 0.5
    disc = cyl(5.5, z0, z0 + 3.0, u, t)
    lug = box(u - 1.0, u + 1.0, t + 3.0, t + 6.5, z0, z0 + 3.0)       # stop lug (over-centre stop)
    return disc.union(lug).cut(cyl(1.0, z0 - 1, z0 + 4, u + CRANK_R, t))   # crank pin hole


def sensor_pack() -> cq.Workplane:
    """On the floating core: Hall at the rear beside the ejector head (pin seated), Hall
    under the bolt. On the carrier: strain-gauge bridge on the -t wall (pull-out load)."""
    hall_bolt = box(U_BOLT[0] - 3.8, U_BOLT[0] - 2.2, -1.3, 1.3, ZC0 + 0.5, PZ - 17.5)
    hall_tip = box(CU0 + 0.5, -EJ_PLUG[0] + 5.0, 4.2, 6.8, PZ - 1.3, PZ + 1.3)
    ug, zg, sg, tg = GAUGE
    gauge = box(ug - sg / 2, ug + sg / 2, -CW_OUT - tg, -CW_OUT, zg - sg / 2, zg + sg / 2)
    return hall_bolt.union(hall_tip).union(gauge)


def place(shape: cq.Workplane, face: int) -> cq.Workplane:
    return shape.translate((G.apothem, 0, 0)).rotate((0, 0, 0), (0, 0, 1), 60.0 * face)


def docked(shape: cq.Workplane, pull_out=0.0, lateral=0.0) -> cq.Workplane:
    """A probe-side part in the receptacle frame of the mating face: the probe frame is turned
    180° about z and its face sits GAP in front. pull_out moves it along +u (out of the
    receptacle), lateral along +t of the receptacle."""
    return shape.rotate((0, 0, 0), (0, 0, 1), 180.0).translate((GAP + pull_out, lateral, 0))
