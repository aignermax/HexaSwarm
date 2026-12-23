"""Export the module: STEP (parts + assembly), STL (printed), DXF (2.5D profiles),
GLB (web viewer, metres, body frame), SVG/PNG views, exploded view, 7-module platform."""
from __future__ import annotations

import math
import re
from pathlib import Path

import cadquery as cq
import numpy as np

from assembly import Instance, catalogue, module, to_cq_assembly
from params import G, REPO

OUT = REPO / "engineering" / "cad" / "out"


def slug(part) -> str:
    return part.part_no + "_" + re.sub(r"[^a-z0-9]+", "_", part.name.lower()).strip("_")[:40]


def export_parts(out: Path = OUT):
    (out / "step").mkdir(parents=True, exist_ok=True)
    (out / "stl").mkdir(parents=True, exist_ok=True)
    written = []
    for p in catalogue().values():
        if not p.visual or p.material == "purchased" or p.part_no.startswith("HX-BY"):
            continue
        f = out / "step" / f"{slug(p)}.step"
        cq.exporters.export(p.shape(), str(f))
        written.append(f)
        if p.printed:
            cq.exporters.export(p.shape(), str(out / "stl" / f"{slug(p)}.stl"),
                                tolerance=0.05, angularTolerance=0.2)
    return written


def _planar_section(solid, axis: str, offset: float):
    """Planar face of `solid` cut at axis=offset, moved onto the XY plane (z = 0)."""
    size = 2000.0
    if axis == "z":
        cutter = cq.Solid.makeBox(size, size, 0.01, cq.Vector(-size / 2, -size / 2, offset))
        sec = cq.Workplane("XY").add(solid.intersect(cutter)).faces("<Z").vals()
        return [f.translate(cq.Vector(0, 0, -offset)) for f in sec]
    cutter = cq.Solid.makeBox(0.01, size, size, cq.Vector(offset, -size / 2, -size / 2))
    sec = cq.Workplane("XY").add(solid.intersect(cutter)).faces("<X").vals()
    # (u, t, z) -> drawing (t, z): rotate the YZ-plane face onto XY
    return [f.translate(cq.Vector(-offset, 0, 0)).rotate(cq.Vector(0, 0, 0), cq.Vector(0, 1, 0), 90)
             .rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), 90).mirror("YZ") for f in sec]


def export_dxf(out: Path = OUT):
    """2D profiles for CAM: plates sectioned at mid-thickness, blocks as their (t, z) profile."""
    (out / "dxf").mkdir(parents=True, exist_ok=True)
    c = catalogue()
    written = []
    jobs = {"HX-AL-01": ("z", G.z_bot + G.arm_t / 2), "HX-AL-02": ("z", G.z_bot + G.arm_t / 2),
            "HX-AL-03": ("z", G.z_arm_top + G.hub_t / 2)}
    for pn in ("HX-AL-04", "HX-AL-05", "HX-AL-06"):
        bb = c[pn].shape().val().BoundingBox()
        jobs[pn] = ("u", bb.xmax - 0.6)  # profile just behind the front face
    for pn, (axis, off) in jobs.items():
        faces = _planar_section(c[pn].shape().val(), axis, off)
        f = out / "dxf" / f"{slug(c[pn])}.dxf"
        cq.exporters.exportDXF(cq.Workplane("XY").add(faces), str(f))
        written.append(f)
    return written


def export_assembly_step(out: Path = OUT):
    assy = to_cq_assembly()
    f = out / "hx500_module.step"
    assy.save(str(f))
    return f


def platform_locations():
    """Centre module + six neighbours, face d of the centre meets face d+3 of the neighbour."""
    pitch = 2 * G.apothem + G.dock_gap
    locs = [("m0", (0.0, 0.0))]
    for d in range(6):
        a = math.radians(60.0 * d)
        locs.append((f"m{d + 1}", (pitch * math.cos(a), pitch * math.sin(a))))
    return locs


def export_platform_step(out: Path = OUT):
    mod = to_cq_assembly(name="hx500_module")
    plat = cq.Assembly(name="hx500_platform_7")
    for nm, (x, y) in platform_locations():
        plat.add(mod, name=nm, loc=cq.Location(cq.Vector(x, y, 0)))
    f = out / "hx500_platform_7.step"
    plat.save(str(f))
    return f


# ------------------------------------------------------------------------ tessellation
_tess: dict = {}


def tessellate(part, tol=0.4, ang=0.5):
    if part.part_no not in _tess:
        verts, tris = part.shape().val().tessellate(tol, ang)
        v = np.array([(p.x, p.y, p.z) for p in verts], dtype=float)
        _tess[part.part_no] = (v, np.array(tris, dtype=np.int64))
    return _tess[part.part_no]


def placed_mesh(inst: Instance, explode: float = 0.0):
    v, f = tessellate(inst.part)
    a = math.radians(inst.angle_deg)
    r = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])
    vw = v @ r.T + np.array(inst.offset)
    if explode:
        vw = vw + explode_offset(inst, explode)
    return vw, f


def explode_offset(inst: Instance, scale: float):
    """Exploded view: layers move in z, docking parts move out along their face normal."""
    pn = inst.part.part_no
    dz = {"HX-PR-05": 3.0, "HX-PR-06": 3.4, "HX-BY-20": 2.0, "HX-PR-04": 1.0, "HX-PR-01": 1.5,
          "HX-BY-11": 0.6, "HX-BY-12": 0.6, "HX-BY-10": 0.2, "HX-PR-02": -0.4, "HX-AL-01": -1.2,
          "HX-AL-02": -1.2, "HX-AL-03": -0.9, "HX-PR-03": 0.0}.get(pn, 0.0)
    radial = 0.0
    if pn in ("HX-PR-07", "HX-AL-04", "HX-ST-01", "HX-BY-01", "HX-PR-08", "HX-AL-05", "HX-AL-06",
              "HX-BY-02", "HX-BY-03", "HX-BY-04", "HX-BY-26", "HX-PR-09", "HX-AL-07", "HX-AL-08", "HX-BY-05"):
        radial = {"HX-PR-07": 1.0, "HX-PR-08": 1.0, "HX-ST-01": 1.6, "HX-BY-01": 1.4,
                  "HX-PR-09": 1.3, "HX-AL-07": 0.3, "HX-AL-08": 0.3}.get(pn, 0.6)
        dz += {"HX-AL-08": 0.5, "HX-BY-05": 0.25}.get(pn, 0.0)
    if pn in ("HX-PR-01", "HX-PR-02", "HX-AL-01", "HX-AL-09", "HX-BY-10", "HX-BY-11", "HX-BY-12"):
        radial = 0.35
    # the direction of the part's pod or dock face, not the placement angle: a negatively canted
    # rotor is placed turned by 180 deg about its own axis (rotor_mount.placement)
    a = math.radians(inst.plan_angle_deg)
    return np.array([radial * math.cos(a), radial * math.sin(a), dz]) * scale


def _rotz4(angle_deg, offset_mm):
    a = math.radians(angle_deg)
    t = np.eye(4)
    t[:3, :3] = [[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]]
    t[:3, 3] = np.array(offset_mm) * 1e-3
    return t


def export_glb(path: Path = OUT / "hx500_module.glb", instances=None):
    """Binary glTF in metres, body frame; one mesh per part, one node per instance."""
    import trimesh

    scene = trimesh.Scene()
    total = 0
    for inst in instances or module():
        p = inst.part
        if not p.visual:
            continue
        v, f = tessellate(p)
        if p.part_no not in scene.geometry:
            mesh = trimesh.Trimesh(vertices=v * 1e-3, faces=f, process=False)
            r, g, b, a = p.rgba()
            mesh.visual = trimesh.visual.TextureVisuals(material=trimesh.visual.material.PBRMaterial(
                name=p.material, baseColorFactor=[r, g, b, a], metallicFactor=0.6 if "al" in p.material
                or "stainless" in p.material else 0.0, roughnessFactor=0.5,
                alphaMode="BLEND" if a < 1 else "OPAQUE"))
            scene.geometry[p.part_no] = mesh
        scene.graph.update(frame_to=inst.name, frame_from=scene.graph.base_frame,
                           matrix=_rotz4(inst.angle_deg, inst.offset), geometry=p.part_no)
        total += len(f)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(scene.export(file_type="glb"))
    return total
