"""Shaded PNG/SVG views of the assembly from its tessellation (painter's algorithm, matplotlib)."""
from __future__ import annotations

import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.collections import PolyCollection  # noqa: E402

from assembly import module  # noqa: E402
from exports import OUT, placed_mesh  # noqa: E402

VIEWS = {
    "top": (90.0, -90.0),      # elevation, azimuth (deg)
    "side": (0.0, -90.0),      # looking along +y
    "iso": (30.0, -60.0),
}


def _camera(elev, azim):
    e, a = math.radians(elev), math.radians(azim)
    view_dir = np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])  # towards eye
    up = np.array([0.0, 0.0, 1.0]) if abs(elev) < 89 else np.array([0.0, 1.0, 0.0])
    right = np.cross(up, view_dir)
    right /= np.linalg.norm(right)
    up2 = np.cross(view_dir, right)
    return view_dir, right, up2


def _subdivide(v, f, max_edge=12.0):
    """Split large triangles so the depth sort of the painter's algorithm stays correct."""
    import trimesh.remesh
    try:
        return trimesh.remesh.subdivide_to_size(v, f, max_edge=max_edge, max_iter=6)
    except ValueError:
        return v, f


def render(path: Path, view="iso", explode=0.0, title=None, instances=None, dpi=160, size=(10, 8)):
    elev, azim = VIEWS[view] if isinstance(view, str) else view
    vd, right, up = _camera(elev, azim)
    light = vd * 0.6 + up * 0.5 + right * 0.3
    light /= np.linalg.norm(light)
    polys, cols, depth = [], [], []
    for inst in instances or module():
        if not inst.part.visual:
            continue
        v, f = placed_mesh(inst, explode)
        v, f = _subdivide(v, f)
        tri = v[f]                                   # (n, 3, 3)
        n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        nn = np.linalg.norm(n, axis=1)
        ok = nn > 1e-9
        tri, n = tri[ok], n[ok] / nn[ok][:, None]
        shade = 0.35 + 0.65 * np.abs(n @ light)
        rgba = np.array(inst.part.rgba())
        c = np.clip(rgba[None, :3] * shade[:, None], 0, 1)
        alpha = np.full((len(tri), 1), rgba[3])
        p2 = np.stack([tri @ right, tri @ up], axis=-1)
        polys.append(p2)
        cols.append(np.hstack([c, alpha]))
        depth.append((tri @ vd).mean(axis=1))
    polys = np.concatenate(polys)
    cols = np.concatenate(cols)
    depth = np.concatenate(depth)
    order = np.argsort(depth)
    fig, ax = plt.subplots(figsize=size)
    pc = PolyCollection(polys[order], facecolors=cols[order], edgecolors=cols[order], linewidths=0.15)
    ax.add_collection(pc)
    allp = polys.reshape(-1, 2)
    ax.set_xlim(allp[:, 0].min() - 10, allp[:, 0].max() + 10)
    ax.set_ylim(allp[:, 1].min() - 10, allp[:, 1].max() + 10)
    ax.set_aspect("equal")
    ax.axis("off")
    ax.set_title(title or f"HX-500 module, {view} view (preliminary, not manufacturing-released)",
                 fontsize=10)
    fig.tight_layout()
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=dpi)
    plt.close(fig)
    return path


def render_all(out: Path = OUT):
    files = []
    for v in ("top", "side", "iso"):
        files.append(render(out / "views" / f"hx500_module_{v}.png", v))
    files.append(render(out / "views" / "hx500_module_exploded.png", (28.0, -60.0), explode=60.0,
                        title="HX-500 module, exploded view (preliminary)", size=(11, 10)))
    return files


if __name__ == "__main__":
    import time
    t = time.time()
    print(render(OUT / "views" / "hx500_module_iso.png", "iso"), time.time() - t)
