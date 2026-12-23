"""Out-of-plane rigidity of a tiled platform of rigid tiles joined at edge mid-points.

Each tile is a rigid plate with DOFs ``(w, theta_x, theta_y)`` at its centroid. A shared
edge carries one dock joint at its mid-point ``m`` with vertical stiffness ``k_w`` and
rotational stiffnesses ``k_fold`` (about the edge line) and ``k_twist`` (about the in-plane
edge normal); the vertical motion of tile ``T`` at ``m`` is
``w_T + theta_x,T (m_y - y_T) - theta_y,T (m_x - x_T)``.

Counting zero-energy modes beyond the three rigid-body modes reveals mechanisms: with
hinged docks (``k_fold = 0``) a tiling whose edges line up into straight lines folds along
them like paper; the staggered hexagon edges cannot fold.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .tiling import Tiling


@dataclass
class Patch:
    centroids: np.ndarray
    polygons: list[np.ndarray]
    edges: list[tuple[int, int, np.ndarray, np.ndarray]]  # (a, b, midpoint, normal a->b)
    tile_area: float


def build_patch(tiling: Tiling, radius: float, exclude_centre: bool = False) -> Patch:
    """Tiles whose centroid lies within ``radius`` of the origin."""
    step = tiling.side / 6.0
    g = np.arange(-radius - 2 * tiling.side, radius + 2 * tiling.side, step)
    xx, yy = np.meshgrid(g, g)
    keys = {tuple(k) for k in tiling.tile_of(xx.ravel(), yy.ravel())}
    polys, cents = [], []
    for k in sorted(keys):
        poly = tiling.polygon(k)
        c = poly.mean(axis=0)
        if math.hypot(*c) <= radius:
            polys.append(poly), cents.append(c)
    cents_a = np.asarray(cents)
    if exclude_centre:
        i0 = int(np.argmin(np.hypot(cents_a[:, 0], cents_a[:, 1])))
        polys.pop(i0)
        cents_a = np.delete(cents_a, i0, axis=0)
    vert_index: dict[tuple[int, int], set[int]] = {}
    for t, poly in enumerate(polys):
        for v in poly:
            vert_index.setdefault((round(v[0] * 1e6), round(v[1] * 1e6)), set()).add(t)
    edges = []
    for a, poly in enumerate(polys):
        for i in range(len(poly)):
            p, q = poly[i], poly[(i + 1) % len(poly)]
            ta = vert_index[(round(p[0] * 1e6), round(p[1] * 1e6))]
            tb = vert_index[(round(q[0] * 1e6), round(q[1] * 1e6))]
            for b in (ta & tb) - {a}:
                if b > a:
                    m = 0.5 * (p + q)
                    d = q - p
                    n = np.array([d[1], -d[0]]) / math.hypot(*d)
                    if n @ (cents_a[b] - cents_a[a]) < 0:
                        n = -n
                    edges.append((a, b, m, n))
    return Patch(cents_a, polys, edges, tiling.area)


def stiffness(patch: Patch, k_w: float, k_fold: float, k_twist: float) -> np.ndarray:
    n = len(patch.centroids)
    k = np.zeros((3 * n, 3 * n))
    for a, b, m, nrm in patch.edges:
        fold = np.array([-nrm[1], nrm[0]])
        row_w = np.zeros(3 * n)
        for t, sgn in ((a, -1.0), (b, 1.0)):
            c = patch.centroids[t]
            row_w[3 * t : 3 * t + 3] += sgn * np.array([1.0, m[1] - c[1], -(m[0] - c[0])])
        row_f = np.zeros(3 * n)
        row_t = np.zeros(3 * n)
        for t, sgn in ((a, -1.0), (b, 1.0)):
            row_f[3 * t + 1 : 3 * t + 3] += sgn * fold
            row_t[3 * t + 1 : 3 * t + 3] += sgn * nrm
        bm = np.vstack([row_w, row_f, row_t])
        k += bm.T @ np.diag([k_w, k_fold, k_twist]) @ bm
    return k


def mechanism_count(patch: Patch, k_w: float, k_fold: float, k_twist: float, rel_tol: float = 1e-10) -> int:
    """Zero-energy modes beyond the three rigid-body modes."""
    k = stiffness(patch, k_w, k_fold, k_twist)
    vals = np.linalg.eigvalsh(k)
    zero = int(np.sum(vals < rel_tol * vals.max()))
    return max(zero - 3, 0)


def centre_load_compliance(patch: Patch, k_w: float, k_fold: float, k_twist: float, force: float = 1.0,
                           at: tuple[float, float] = (0.0, 0.0)) -> float:
    """Max relative deflection under a point force on the tile nearest ``at``, balanced by
    uniform thrust plus a linear trim, relative to the best-fit plane [m per ``force``]."""
    n = len(patch.centroids)
    k = stiffness(patch, k_w, k_fold, k_twist)
    f = np.zeros(3 * n)
    i0 = int(np.argmin(np.hypot(patch.centroids[:, 0] - at[0], patch.centroids[:, 1] - at[1])))
    f[0::3] += force / n
    f[3 * i0] -= force
    # balance moments of the point load with a linear thrust field
    c = patch.centroids
    basis = np.column_stack([np.ones(n), c[:, 0], c[:, 1]])
    res = np.array([f[0::3].sum(), (f[0::3] * c[:, 1]).sum(), -(f[0::3] * c[:, 0]).sum()])
    a_mat = np.vstack([basis.sum(0), (basis * c[:, 1:2]).sum(0), -(basis * c[:, 0:1]).sum(0)])
    f[0::3] += basis @ np.linalg.solve(a_mat, -res)
    u, *_ = np.linalg.lstsq(k, f, rcond=1e-12)
    w = u[0::3]
    coef, *_ = np.linalg.lstsq(basis, w, rcond=None)
    return float(np.abs(w - basis @ coef).max())


def removal_stiffness_ratio(tiling: Tiling, radius: float, k_w: float, k_fold: float, k_twist: float) -> float:
    """Compliance at the neighbour of the centre tile with the centre tile removed, divided by
    the compliance at the same tile with all tiles present."""
    full = build_patch(tiling, radius)
    c = full.centroids
    order = np.argsort(np.hypot(c[:, 0], c[:, 1]))
    nb = tuple(c[order[1]])
    holed = build_patch(tiling, radius, exclude_centre=True)
    return centre_load_compliance(holed, k_w, k_fold, k_twist, at=nb) / centre_load_compliance(full, k_w, k_fold, k_twist, at=nb)
