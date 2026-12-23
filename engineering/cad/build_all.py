"""Regenerate every CAD output into engineering/cad/out/ and engineering/generated/.

    .venv/Scripts/python engineering/cad/build_all.py [--skip-platform] [--skip-views]
"""
from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import cadquery as cq  # noqa: E402

import dock_geometry  # noqa: E402
import exports  # noqa: E402
import mass_properties  # noqa: E402
import rotor_mount  # noqa: E402
from assembly import module  # noqa: E402


def svg_views(out: Path):
    shapes = [i.part.shape().val().moved(i.location()) for i in module() if i.part.visual]
    comp = cq.Workplane().add(cq.Compound.makeCompound(shapes))
    (out / "views").mkdir(parents=True, exist_ok=True)
    for name, d in (("top", (0, 0, 1)), ("side", (0, -1, 0)), ("iso", (1, -1, 0.8))):
        cq.exporters.export(comp, str(out / "views" / f"hx500_module_{name}.svg"),
                            opt={"projectionDir": d, "showHidden": False, "width": 1200,
                                 "height": 900, "strokeWidth": 0.25})


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--skip-platform", action="store_true")
    ap.add_argument("--skip-views", action="store_true")
    ap.add_argument("--drawings", action="store_true", help="also run SolidCraft drawings + STEP cross-check")
    args = ap.parse_args(argv)
    out = exports.OUT
    out.mkdir(parents=True, exist_ok=True)
    t0 = time.time()

    def step(msg):
        print(f"[{time.time() - t0:6.1f} s] {msg}", flush=True)

    # remove stale per-part outputs (renamed or deleted parts)
    for sub, pat in (("step", "*.step"), ("stl", "*.stl"), ("dxf", "*.dxf")):
        for f in (out / sub).glob(pat):
            f.unlink()
    step("parts: STEP + STL")
    exports.export_parts(out)
    step("DXF profiles")
    exports.export_dxf(out)
    step("module assembly STEP")
    exports.export_assembly_step(out)
    step("GLB")
    tris = exports.export_glb()
    step(f"GLB triangles: {tris}")
    step("mass properties")
    mp = mass_properties.write()
    step(f"module mass {mp['mass_kg']} kg, COM {mp['com_m']}")
    step("dock geometry")
    dock_geometry.write()
    step("rotor mounts (canted seats, tip clearance)")
    cl = rotor_mount.write()["tip_clearance_mm"]
    step(f"tip clearance duct {cl['duct_wall_mm']} / grating {cl['grating_mm']} / guard {cl['exhaust_guard_mm']} mm")
    step("BOM")
    import bom
    bom.write()
    if not args.skip_views:
        import render
        step("PNG views + exploded")
        render.render_all(out)
        step("SVG views")
        svg_views(out)
    if not args.skip_platform:
        step("7-module platform STEP")
        exports.export_platform_step(out)
    if args.drawings:
        sys.path.insert(0, str(Path(__file__).resolve().parent / "solidcraft"))
        for f in (out / "drawings").glob("HX-*.*"):
            f.unlink()
        import drawings
        import verify_steps
        step("SolidCraft drawings")
        drawings.main()
        step("SolidCraft STEP cross-check")
        verify_steps.main()
    step("done")


if __name__ == "__main__":
    main()
