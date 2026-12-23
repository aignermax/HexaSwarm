"""Shared 2D/3D helpers (mm). Pod-local frame: +x along the pod's rotor (vertex) direction."""
from __future__ import annotations

import math

import cadquery as cq

from params import G

COS30 = math.cos(math.radians(30))
SIN30 = 0.5


def line_intersect(p1, d1, p2, d2):
    """Intersection of lines p1 + a d1 and p2 + b d2."""
    det = d1[0] * (-d2[1]) - d1[1] * (-d2[0])
    rx, ry = p2[0] - p1[0], p2[1] - p1[1]
    a = (rx * (-d2[1]) - ry * (-d2[0])) / det
    return (p1[0] + a * d1[0], p1[1] + a * d1[1])


def unit(angle_deg):
    a = math.radians(angle_deg)
    return (math.cos(a), math.sin(a))


def kite_points(inner_x: float, seam: float = G.seam):
    """Outline of one pod sector in pod-local coordinates.

    Bounded by the two face-direction seams (local +-30 deg, shifted inward by seam/2),
    the two hexagon faces (normals at local -30 / +30 deg, apothem from the YAML) and
    the core hexagon flat at x = inner_x.
    """
    h = seam / 2.0
    # seam+ : through origin at +30 deg, shifted toward -y side (inward normal (sin30, -cos30))
    sp_p = (h * SIN30, -h * COS30)
    sp_d = unit(30)
    sm_p = (h * SIN30, h * COS30)
    sm_d = unit(-30)
    # faces: points on the face lines and their directions
    fk_n = unit(-30)
    fk_p = (G.apothem * fk_n[0], G.apothem * fk_n[1])
    fk_d = unit(60)
    fk1_n = unit(30)
    fk1_p = (G.apothem * fk1_n[0], G.apothem * fk1_n[1])
    fk1_d = unit(120)
    inner_p, inner_d = (inner_x, 0.0), (0.0, 1.0)
    a = line_intersect(inner_p, inner_d, sm_p, sm_d)
    b = line_intersect(inner_p, inner_d, sp_p, sp_d)
    c = line_intersect(sp_p, sp_d, fk1_p, fk1_d)
    v = (G.circumradius, 0.0)
    d = line_intersect(sm_p, sm_d, fk_p, fk_d)
    return [a, b, c, v, d]


def prism(points, z0, z1):
    return cq.Workplane("XY").workplane(offset=z0).polyline(points).close().extrude(z1 - z0)


def cyl(r, z0, z1, x=0.0, y=0.0):
    return cq.Workplane("XY").workplane(offset=z0).center(x, y).circle(r).extrude(z1 - z0)


def annulus(r_in, r_out, z0, z1, x=0.0, y=0.0):
    return (
        cq.Workplane("XY").workplane(offset=z0).center(x, y)
        .circle(r_out).circle(r_in).extrude(z1 - z0)
    )


def box(x0, x1, y0, y1, z0, z1):
    """Axis-aligned box between two corners (bounds in any order)."""
    x0, x1 = sorted((x0, x1))
    y0, y1 = sorted((y0, y1))
    z0, z1 = sorted((z0, z1))
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def bar(p0, p1, width, z0, z1):
    """Straight rib of given width between two plan points."""
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    length = math.hypot(dx, dy)
    ang = math.degrees(math.atan2(dy, dx))
    return (
        cq.Workplane("XY").box(length, width, z1 - z0, centered=(False, True, False))
        .rotate((0, 0, 0), (0, 0, 1), ang).translate((p0[0], p0[1], z0))
    )


def hex_lattice(centre, radius_limit, pitch, cell_circumradius):
    """Triangular-lattice centres whose hexagon lies inside radius_limit
    (cell_circumradius < 0 keeps partial cells whose centre is inside)."""
    pts = []
    n = int(radius_limit / pitch) + 2
    rowh = pitch * math.sqrt(3) / 2.0
    for j in range(-n * 2, n * 2 + 1):
        for i in range(-n * 2, n * 2 + 1):
            x = i * pitch + (j % 2) * pitch / 2.0
            y = j * rowh
            if math.hypot(x, y) + cell_circumradius <= radius_limit:
                pts.append((centre[0] + x, centre[1] + y))
    return pts


def hex_mesh_face(centre, r_outer, pitch, flat, z0, depth, extra_cut=None, partial=False):
    """Disk of radius r_outer pierced by a honeycomb (hexagon flats facing lattice neighbours)."""
    circ = flat / 2.0 / COS30
    pts = hex_lattice((0, 0), r_outer - 0.6, pitch, -flat * 0.25 if partial else circ)
    if extra_cut is not None:
        pts = [p for p in pts if not extra_cut(p)]
    sk = cq.Sketch().circle(r_outer).push(pts).regularPolygon(circ, 6, angle=0, mode="s")  # angle=0: flats face 0 deg
    wp = cq.Workplane("XY").workplane(offset=z0).center(*centre).placeSketch(sk).extrude(depth)
    return wp, len(pts)


def rotate_z(shape, angle_deg):
    return shape.rotate((0, 0, 0), (0, 0, 1), angle_deg)


def mesh_flat_for_open_ratio(target_open, wall):
    """Flat-to-flat s of a honeycomb with wall thickness `wall` and open ratio (s/(s+w))^2."""
    k = math.sqrt(target_open)
    return wall * k / (1.0 - k)
