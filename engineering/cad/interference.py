"""Pairwise interference check of the module assembly (visual parts).

OCC booleans occasionally return an empty common for shapes that do overlap (seen on the
pod shells). The check therefore also uses BRepExtrema: for every pair that touches
(distance 0) but whose boolean common is empty, points of a tessellation of either shape are
classified against the other; any point strictly inside counts as an overlap.
"""
from __future__ import annotations

import itertools

from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.gp import gp_Pnt
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeVertex
from OCP.TopAbs import TopAbs_IN
from OCP.TopoDS import TopoDS_Iterator

from assembly import module

ALLOWED = {("HX-BY-01", "HX-PR-07")}  # dowel press fit in the probe housing


def placed(inst):
    return inst.part.shape().val().moved(inst.location())


def _points(shape, tol=0.5):
    """Surface sample points: tessellation vertices of every face, plus triangle centroids
    of planar faces (on a curved face a centroid lies off the surface, which would flag
    coincident cylinders such as a pin in its bore)."""
    pts = []
    for face in shape.Faces():
        verts, tris = face.tessellate(tol, 0.3)
        pts += [(v.x, v.y, v.z) for v in verts]
        if face.geomType() == "PLANE":
            for i, j, k in tris:
                pa, pb, pc = verts[i], verts[j], verts[k]
                pts.append(((pa.x + pb.x + pc.x) / 3, (pa.y + pb.y + pc.y) / 3, (pa.z + pb.z + pc.z) / 3))
    return pts


def _inside_count(points, solid, region, tol=0.02):
    """Points (inside the common bounding-box region) strictly inside the solid."""
    (x0, y0, z0), (x1, y1, z1) = region
    cand = [p for p in points if x0 < p[0] < x1 and y0 < p[1] < y1 and z0 < p[2] < z1]
    n = 0
    for s in solid.Solids():
        cls = BRepClass3d_SolidClassifier(s.wrapped)
        for p in cand:
            cls.Perform(gp_Pnt(*p), tol)
            if cls.State() == TopAbs_IN and _depth(p, s) > tol:
                n += 1
    return n


def _depth(p, solid):
    """Distance from a point inside a solid to its boundary (ignores grazing tessellation noise)."""
    v = BRepBuilderAPI_MakeVertex(gp_Pnt(*p)).Vertex()
    shell = TopoDS_Iterator(solid.wrapped).Value()
    return BRepExtrema_DistShapeShape(v, shell).Value()


def overlap(a, b, min_volume_mm3=1.0, cache=None):
    """Common volume, or -n (points inside) when the boolean fails but the shapes overlap."""
    v = a.intersect(b).Volume()
    if v > min_volume_mm3:
        return v
    dist = BRepExtrema_DistShapeShape(a.wrapped, b.wrapped)
    if dist.Value() > 1e-6:
        return 0.0
    cache = {} if cache is None else cache   # keyed by id(): only valid while the shapes live
    pa = cache[id(a)] if id(a) in cache else cache.setdefault(id(a), _points(a))
    pb = cache[id(b)] if id(b) in cache else cache.setdefault(id(b), _points(b))
    ba, bb = a.BoundingBox(), b.BoundingBox()
    region = ((max(ba.xmin, bb.xmin), max(ba.ymin, bb.ymin), max(ba.zmin, bb.zmin)),
              (min(ba.xmax, bb.xmax), min(ba.ymax, bb.ymax), min(ba.zmax, bb.zmax)))
    n = _inside_count(pa, b, region) + _inside_count(pb, a, region)
    return -float(n) if n else 0.0


def check(min_volume_mm3=1.0):
    insts = [i for i in module() if i.part.visual]
    shapes = [placed(i) for i in insts]
    boxes = [s.BoundingBox() for s in shapes]
    hits, cache = [], {}
    for a, b in itertools.combinations(range(len(insts)), 2):
        ba, bb = boxes[a], boxes[b]
        if (ba.xmax < bb.xmin or bb.xmax < ba.xmin or ba.ymax < bb.ymin or bb.ymax < ba.ymin
                or ba.zmax < bb.zmin or bb.zmax < ba.zmin):
            continue
        key = tuple(sorted((insts[a].part.part_no, insts[b].part.part_no)))
        if key in ALLOWED:
            continue
        v = overlap(shapes[a], shapes[b], min_volume_mm3, cache)
        if v != 0.0:
            hits.append((insts[a].name, insts[b].name, round(v, 1)))
    return hits


if __name__ == "__main__":
    import time
    t0 = time.time()
    hits = check()
    for h in hits:
        print(h)
    print(f"{len(hits)} interferences, {time.time() - t0:.0f} s")
