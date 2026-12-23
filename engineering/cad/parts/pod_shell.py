"""HX-PR-01 rotor pod shell (printed PA12-CF), 6 per module.

One print per rotor: deck petal with integral hex-cell inlet grating over the rotor,
the duct wall down to the exhaust guard, an AprilTag panel on face k and a camera
panel on face k+1. Printed deck-down: every wall is vertical, no support needed.
Built in the pod-local frame (+x towards rotor k), placed by rotating 30 + 60 k deg.
"""
from __future__ import annotations

import math

import cadquery as cq

from common import (COS30, annulus, bar, box, cyl, hex_mesh_face, kite_points,
                    mesh_flat_for_open_ratio, prism, unit)
from params import G, mm, val

ROTOR = (G.rotor_r_pos, 0.0)


class Grating:
    """Inlet grating dimensions (mm), derived so that the plan open area over the
    rotor disk meets deck.open_area_ratio."""

    wall = mm("cad.pod.grating_mesh_wall")
    mesh_depth = mm("cad.pod.grating_mesh_depth")
    rib_w = mm("cad.pod.grating_rib_width")
    rib_depth = mm("cad.pod.grating_rib_depth")
    rib_n = int(val("cad.pod.grating_rib_count"))
    ring_r = mm("cad.pod.grating_ring_radius")
    hub_r = mm("cad.pod.grating_hub_radius")
    target = val("deck.open_area_ratio")

    @classmethod
    def blocked_fraction(cls) -> float:
        r = G.rotor_r
        hub = math.pi * cls.hub_r ** 2
        ring = 2 * math.pi * cls.ring_r * cls.rib_w
        ribs = cls.rib_n * cls.rib_w * (r - cls.hub_r)
        return (hub + ring + ribs) / (math.pi * r * r)

    @classmethod
    def mesh_flat(cls) -> float:
        # +1 % margin for the hub cells left solid and partial cells at the bore (checked by
        # test_cad_geometry against the swept solid)
        need = (cls.target + 0.01) / (1.0 - cls.blocked_fraction())
        return mesh_flat_for_open_ratio(min(need, 0.95), cls.wall)

    @classmethod
    def pitch(cls) -> float:
        return cls.mesh_flat() + cls.wall


def _on_hub(p):
    """Skip mesh holes over the solid hub disk. Holes crossing ribs or the ring stay: the rib
    is unioned over them, so the open area lost is the rib footprint only."""
    return math.hypot(p[0] - ROTOR[0], p[1] - ROTOR[1]) < Grating.hub_r + Grating.mesh_flat() * 0.3


def grating() -> cq.Workplane:
    z_top = G.z_top
    mesh, n = hex_mesh_face(ROTOR, G.bore_r + 0.3, Grating.pitch(), Grating.mesh_flat(),
                            z_top - Grating.mesh_depth, Grating.mesh_depth, extra_cut=_on_hub,
                            partial=True)
    z0 = z_top - Grating.rib_depth
    g = mesh.union(cyl(Grating.hub_r, z0, z_top, *ROTOR))
    g = g.union(annulus(Grating.ring_r - Grating.rib_w / 2, Grating.ring_r + Grating.rib_w / 2,
                        z0, z_top, *ROTOR))
    for k in range(Grating.rib_n):
        d = unit(360.0 * k / Grating.rib_n)
        p0 = (ROTOR[0] + d[0] * (Grating.hub_r - 1), ROTOR[1] + d[1] * (Grating.hub_r - 1))
        p1 = (ROTOR[0] + d[0] * (G.bore_r + 0.3), ROTOR[1] + d[1] * (G.bore_r + 0.3))
        g = g.union(bar(p0, p1, Grating.rib_w, z0, z_top))
    return g


def _seam_band(half_width):
    """Strips along both seam lines (used to cut duct-wall slivers at the pinch)."""
    out = None
    for ang in (30.0, -30.0):
        d = unit(ang)
        b = bar((0, 0), (d[0] * 320, d[1] * 320), 2 * half_width, G.z_bot - 5, G.z_top + 5)
        out = b if out is None else out.union(b)
    return out


def face_frame(local_face_angle):
    """Face midpoint, outward normal and +t (CCW) direction of a face, pod-local."""
    n = unit(local_face_angle)
    t = unit(local_face_angle + 90)
    m = (G.apothem * n[0], G.apothem * n[1])
    return m, n, t


def _face_panel(local_face_angle, t_off, z0, z1, width, thick):
    m, n, t = face_frame(local_face_angle)
    c = (m[0] + t[0] * t_off - n[0] * thick / 2, m[1] + t[1] * t_off - n[1] * thick / 2)
    return (cq.Workplane("XY").box(thick, width, z1 - z0)
            .rotate((0, 0, 0), (0, 0, 1), local_face_angle)
            .translate((c[0], c[1], (z0 + z1) / 2)))


def _face_pocket(local_face_angle, t_off, zc, size, depth, through=False):
    m, n, t = face_frame(local_face_angle)
    dd = 20.0 if through else depth
    c = (m[0] + t[0] * t_off - n[0] * (dd / 2 - (0 if through else 0)),
         m[1] + t[1] * t_off - n[1] * (dd / 2))
    if through:
        w = cq.Workplane("YZ").circle(size / 2).extrude(dd).translate((-dd / 2, 0, 0))
    else:
        w = cq.Workplane("XY").box(dd, size, size)
    return w.rotate((0, 0, 0), (0, 0, 1), local_face_angle).translate((c[0], c[1], zc))


def boss_x():
    """x positions (pod-local) of the duct-foot screw bosses."""
    return (G.rotor_r_pos - G.duct_r_out - 2.2, G.rotor_r_pos + G.duct_r_out + 2.2)


def build() -> cq.Workplane:
    z_top, z_db = G.z_top, G.z_deck_bot
    skin = mm("cad.pod.deck_skin")
    lip = mm("cad.pod.deck_lip")
    inner_x = G.hatch_apothem + G.seam / 2
    kite = kite_points(inner_x)

    kite_prism = prism(kite, G.z_bot - 1, G.z_top + 1)
    bore_cyl = cyl(G.bore_r, G.z_bot - 2, G.z_top + 2, *ROTOR)

    # deck skin and perimeter lip (solid region only)
    deck = prism(kite, z_top - skin, z_top).cut(bore_cyl)
    inner = (cq.Workplane("XY").polyline(kite).close().offset2D(-lip)
             .extrude(G.deck_t + 2).translate((0, 0, z_db - 1)))
    lip_ring = prism(kite, z_db, z_top).cut(inner)
    deck = deck.union(lip_ring.cut(bore_cyl))

    # stiffening ribs in the solid deck region: rotor centre -> outer vertex / face midpoints / inner corners
    a, b, c, v, d = kite
    for target in (v, c, d):
        deck = deck.union(bar(ROTOR, target, lip, z_db, z_top).cut(bore_cyl).intersect(kite_prism))

    # duct wall, full height (inlet ring at the top, guard flange at the bottom)
    duct = annulus(G.bore_r, G.duct_r_out, G.z_duct_bot, z_top, *ROTOR)
    duct = duct.intersect(kite_prism).cut(_seam_band(G.seam / 2 + 1.0))
    # screw bosses at the duct foot on the pod axis (M3 heat-set inserts, screws from below
    # through arm and exhaust guard)
    for x in boss_x():
        duct = duct.union(cyl(3.5, G.z_duct_bot, G.z_duct_bot + 10.0, x, 0.0).intersect(kite_prism))
        duct = duct.cut(cyl(2.0, G.z_duct_bot - 1, G.z_duct_bot + 8.0, x, 0.0))

    shell = deck.union(duct).union(grating().intersect(kite_prism))


    # tag panel on face k (local -30 deg), camera panel on face k+1 (local +30 deg)
    zf = mm("cad.pod.feature_z")
    tag = mm("cad.pod.tag_size")
    t_tag = mm("cad.pod.tag_offset_t")
    t_cam = mm("cad.pod.camera_offset_t")
    panel_w, panel_t = tag + 4.0, 1.6
    pz0 = zf - tag / 2 - 6.0
    shell = shell.union(_face_panel(-30.0, t_tag, pz0, z_db + 0.5, panel_w, panel_t))
    shell = shell.cut(_face_pocket(-30.0, t_tag, zf, tag + 1.0, 0.6))
    shell = shell.union(_face_panel(30.0, t_cam, pz0, z_db + 0.5, panel_w, panel_t))
    shell = shell.cut(_face_pocket(30.0, t_cam, zf, 14.0, 0, through=True))

    # screw holes: two per pod into the core flange, two per dock housing half, two into the arm
    holes = []
    holes.append((inner_x + 3.0, 0.0))
    for ang in (-30.0, 30.0):
        m, n, t = face_frame(ang)
        side = 1.0 if ang < 0 else -1.0  # towards this pod's half of the face
        for u in (-8.0, -34.0):
            holes.append((m[0] + n[0] * u + t[0] * 12.0 * side, m[1] + n[1] * u + t[1] * 12.0 * side))
    for p in holes:
        shell = shell.cut(cyl(1.7, z_db - 1, z_top + 1, *p))
    return shell


if __name__ == "__main__":
    import time
    t0 = time.time()
    s = build()
    print("pitch", Grating.pitch(), "flat", Grating.mesh_flat(), "blocked", Grating.blocked_fraction())
    print("volume cm3", s.val().Volume() / 1000, "time", time.time() - t0)
