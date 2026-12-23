"""Core parts (body frame): core shell, battery tray, deck hatch.

The core is the hexagon inside the six ducts. The battery (6S·P: battery.parallel layers of
six cells) sits on the tray, which lies on the hub plate, directly under the hatch: two
quarter-turn latches, lift the hatch, pull the pack by its strap (REQ-MECH-005, no
tools). The bay is sized for 6S3P; a lower pack is held down by hatch posts on foam pads
(pack_hold_down), so it cannot rattle. The ESCs stand on edge in the two +-x corners, FC + rangefinder in the +y
crescent, CM5 carrier + radio in the -y crescent; all reachable once the pack is out. The hatch is PETG, not PA12-CF: the UWB and Wi-Fi antennas sit under it and
carbon fibre attenuates RF.
"""
from __future__ import annotations

import math

import cadquery as cq

from common import COS30, bar, box, cyl
from params import G, mm, val

A_OUT = G.hatch_apothem - G.seam / 2
WALL = mm("cad.core.wall")
TRAY_TOP = mm("cad.core.tray_top_z")
TRAY_T = mm("cad.core.tray_thickness")
RIM_CLR = mm("cad.core.tray_rim_clearance")
LATCH_X = 74.0
CORE_SCREW_R = 84.0  # core shell to hub plate, on the face directions
FOAM_FREE = mm("cad.core.hold_down_foam_free")
FOAM_SET = mm("cad.core.hold_down_foam_compressed")
HOLD_R = mm("cad.core.hold_down_post_diameter") / 2
HOLD_XY = [(sx * 40.0, sy * 20.0) for sx in (-1, 1) for sy in (-1, 1)]  # under the x = +-40 ribs
TRAY_POSTS = [(sx * 58.0, sy * 27.0) for sx in (-1, 1) for sy in (-1, 1)]  # tray screws


def _hex(apothem, z0, z1):
    circ = apothem / math.cos(math.radians(30))
    return cq.Workplane("XY").workplane(offset=z0).polygon(6, 2 * circ).extrude(z1 - z0)


def battery_envelope():
    """(x, y, z) size of the pack in mm: battery.series cells along x, axes along y,
    battery.parallel layers."""
    d = mm("cad.battery_cad.cell_diameter")
    length = mm("cad.battery_cad.cell_length")
    w = mm("cad.battery_cad.holder_wall")
    s, p = int(val("battery.series")), int(val("battery.parallel"))
    return (s * d + 2 * w, length + 2 * w, p * d + 2 * w)


def hatch_rib_bottom() -> float:
    return G.z_deck_bot + 1.5


def pack_hold_down() -> dict:
    """Vertical retention of the pack (mm). The pack lies on the tray; foam pads on its top
    are compressed from FOAM_FREE to FOAM_SET by the hatch, through posts that bridge the
    rest of the gap to the hatch ribs. No posts when the gap is too small for them."""
    pack_top = TRAY_TOP + battery_envelope()[2]
    gap = hatch_rib_bottom() - pack_top
    foam = min(FOAM_SET, gap)
    post = gap - foam if gap - foam >= 1.0 else 0.0
    return {"pack_top": pack_top, "gap": gap, "foam": foam, "post": post,
            "squeeze": FOAM_FREE - foam}


def foam_pads() -> cq.Workplane:
    """HX-BY-28 hold-down foam pads, compressed thickness, on the pack top."""
    h = pack_hold_down()
    z0 = h["pack_top"]
    pads = cyl(HOLD_R, z0, z0 + h["foam"], *HOLD_XY[0])
    for p in HOLD_XY[1:]:
        pads = pads.union(cyl(HOLD_R, z0, z0 + h["foam"], *p))
    return pads


def core_shell() -> cq.Workplane:
    """HX-PR-03 core shell (printed PETG)."""
    z0, z1 = G.z_hub_top, G.z_deck_bot
    s = _hex(A_OUT, z0, z1).cut(_hex(A_OUT - WALL, z0 - 1, z1 + 1))
    # lightening / cooling windows in the six walls, cable slots at the bottom of each wall
    for k in range(6):
        ang = 30.0 + 60.0 * k
        win = (cq.Workplane("XY").box(10, 52, 38).edges("|X").fillet(8)
               .translate((A_OUT, 0, (z0 + z1) / 2 + 4)).rotate((0, 0, 0), (0, 0, 1), ang))
        slot = (cq.Workplane("XY").box(10, 22, 8).translate((A_OUT, 0, z0 + 4))
                .rotate((0, 0, 0), (0, 0, 1), ang))
        s = s.cut(win).cut(slot)
    # top flange tabs under each pod deck (one heat-set insert each)
    for k in range(6):
        ang = 30.0 + 60.0 * k
        tab = (box(A_OUT - 2.0, A_OUT + 5.5, -8, 8, z1 - 2.0, z1)
               .rotate((0, 0, 0), (0, 0, 1), ang))
        hole = cyl(1.9, z1 - 3, z1 + 1, A_OUT + G.seam + 3.0, 0).rotate((0, 0, 0), (0, 0, 1), ang)
        s = s.union(tab).cut(hole)
    # bottom tabs at the face-direction corners (screws into the hub plate)
    for k in range(6):
        ang = 60.0 * k
        tab = cyl(4.5, z0, z0 + 6, CORE_SCREW_R, 0).rotate((0, 0, 0), (0, 0, 1), ang)
        s = s.union(tab.cut(cyl(1.4, z0 - 1, z0 + 7, CORE_SCREW_R, 0).rotate((0, 0, 0), (0, 0, 1), ang)))
    # tray posts and hatch latch receivers
    for p in TRAY_POSTS:
        if TRAY_TOP - TRAY_T - z0 < 1.0:  # tray lies on the hub plate: screwed to it, no posts
            break
        s = s.union(cyl(4.0, z0, TRAY_TOP - TRAY_T, *p)).cut(cyl(1.4, TRAY_TOP - 10, TRAY_TOP, *p))
        # rib from the post to the nearest wall (along the 30-degree flat normal of its quadrant)
        ang = math.degrees(math.atan2(math.copysign(0.5, p[1]), math.copysign(COS30, p[0])))
        n = (math.cos(math.radians(ang)), math.sin(math.radians(ang)))
        reach = A_OUT - (p[0] * n[0] + p[1] * n[1]) - 0.8
        s = s.union(bar(p, (p[0] + n[0] * reach, p[1] + n[1] * reach), 1.6, z0, TRAY_TOP - TRAY_T))
    for sx in (-1, 1):
        s = s.union(cyl(6.0, z1 - 12, z1, sx * LATCH_X, 0))
        s = s.union(box(min(sx * LATCH_X, sx * 89), max(sx * LATCH_X, sx * 89), -1.5, 1.5, z1 - 12, z1))
        s = s.cut(box(sx * LATCH_X - 6.5, sx * LATCH_X + 6.5, -2, 2, z1 - 6, z1 + 1))  # bayonet slot
        s = s.cut(cyl(3.0, z1 - 13, z1 + 1, sx * LATCH_X, 0))
    return s.intersect(_hex(A_OUT + 6.0, z0 - 1, z1 + 1))


def battery_tray() -> cq.Workplane:
    """HX-PR-04 battery tray (printed PETG), screwed flat onto the hub plate (4x M2.5)."""
    bx, by, _ = battery_envelope()
    w, l = bx + 2 * (1.0 + RIM_CLR), by + 2 * (1.0 + RIM_CLR)  # 1 mm rim wall
    z0 = TRAY_TOP - TRAY_T
    t = box(-w / 2, w / 2, -l / 2, l / 2, z0, TRAY_TOP).edges("|Z").fillet(4)
    rim = box(-w / 2, w / 2, -l / 2, l / 2, TRAY_TOP, TRAY_TOP + 4).cut(
        box(-w / 2 + 1.0, w / 2 - 1.0, -l / 2 + 1.0, l / 2 - 1.0, TRAY_TOP - 1, TRAY_TOP + 5))
    t = t.union(rim)
    for p in TRAY_POSTS:
        t = t.cut(cyl(1.45, z0 - 1, TRAY_TOP + 1, *p))  # M2.5 clearance
    # lightening slots
    for sx in (-1, 1):
        for sy in (-1, 1):
            t = t.cut(box(sx * 8 if sx > 0 else -48, 48 if sx > 0 else -8,
                          8 if sy > 0 else -20, 20 if sy > 0 else -8, z0 - 1, TRAY_TOP + 1)
                      .edges("|Z").fillet(3))
    return t


def hatch() -> cq.Workplane:
    """HX-PR-05 deck hatch (printed PETG), flush with the pod decks."""
    z0, z1 = G.z_deck_bot, G.z_top
    skin, lip = mm("cad.pod.deck_skin") + 0.4, mm("cad.pod.deck_lip")
    h = _hex(A_OUT, z1 - skin, z1)
    h = h.union(_hex(A_OUT, z0, z1).cut(_hex(A_OUT - lip, z0 - 1, z1 + 1)))
    for y in (0.0,):
        h = h.union(box(-A_OUT * 1.2, A_OUT * 1.2, y - lip / 2, y + lip / 2, z0 + 1.5, z1))
    for x in (-40.0, 40.0):
        h = h.union(box(x - lip / 2, x + lip / 2, -A_OUT, A_OUT, z0 + 1.5, z1))
    h = h.intersect(_hex(A_OUT, z0 - 1, z1 + 1))
    for sx in (-1, 1):
        h = h.union(cyl(6.5, z0, z1, sx * LATCH_X, 0)).cut(cyl(3.1, z0 - 1, z1 + 1, sx * LATCH_X, 0))
        h = h.cut(cyl(5.8, z1 - 1.1, z1 + 1, sx * LATCH_X, 0))  # counterbore for the flush knob
    hd = pack_hold_down()
    if hd["post"] > 0.0:  # hold-down posts down to the foam pads on the pack
        for p in HOLD_XY:
            h = h.union(cyl(HOLD_R, hd["pack_top"] + hd["foam"], z0 + 2.0, *p))
            h = h.cut(cyl(HOLD_R - 2.0, hd["pack_top"] + hd["foam"] - 1, z0 + 1.0, *p))  # tube
    # finger recess for lifting
    h = h.cut(box(-15, 15, A_OUT - 14, A_OUT - 4, z1 - 1.2, z1 + 1))
    return h


def latch_knob() -> cq.Workplane:
    """HX-PR-06 quarter-turn latch (printed PA12-CF), at +x (mirror at -x)."""
    z1 = G.z_top
    k = cyl(5.5, z1 - 1.0, z1, LATCH_X, 0).cut(box(LATCH_X - 4, LATCH_X + 4, -0.8, 0.8, z1 - 0.8, z1 + 1))
    k = k.union(cyl(2.9, G.z_deck_bot - 7, z1 - 1.0, LATCH_X, 0))
    k = k.union(box(LATCH_X - 5.5, LATCH_X + 5.5, -1.5, 1.5, G.z_deck_bot - 5.5, G.z_deck_bot - 3.5))
    return k
