"""Largest ``k`` equal rotor disks inside a convex tile (numerical, calculated).

Maximise ``r`` subject to: every centre at least ``r`` inside each edge, and centres at least
``2 r`` apart. Solved with SLSQP from several random starts; the best result is kept. This is
a lower bound on the true optimum (non-convex problem), adequate for comparing shapes.
"""

from __future__ import annotations

import math

import numpy as np
from scipy.optimize import minimize


def _edge_normals(poly: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Inward unit normals and offsets: inside iff ``n . p - c >= 0`` for all edges."""
    centroid = poly.mean(axis=0)
    ns, cs = [], []
    for i in range(len(poly)):
        p, q = poly[i], poly[(i + 1) % len(poly)]
        d = q - p
        n = np.array([-d[1], d[0]]) / math.hypot(*d)
        if n @ (centroid - p) < 0:
            n = -n
        ns.append(n)
        cs.append(n @ p)
    return np.asarray(ns), np.asarray(cs)


def max_equal_disks(poly: np.ndarray, k: int, starts: int = 30, seed: int = 1) -> tuple[float, np.ndarray]:
    """Radius and centres of ``k`` equal non-overlapping disks inside ``poly``."""
    ns, cs = _edge_normals(poly)
    rng = np.random.default_rng(seed)
    lo, hi = poly.min(axis=0), poly.max(axis=0)
    best_r, best_c = 0.0, np.zeros((k, 2))

    def cons(z: np.ndarray) -> np.ndarray:
        c = z[:-1].reshape(k, 2)
        r = z[-1]
        inside = (c @ ns.T - cs[None, :] - r).ravel()
        pair = [np.linalg.norm(c[i] - c[j]) - 2 * r for i in range(k) for j in range(i + 1, k)]
        return np.concatenate([inside, np.asarray(pair)])

    for _ in range(starts):
        c0 = []
        while len(c0) < k:
            pt = rng.uniform(lo, hi)
            if np.all(ns @ pt - cs >= 0):
                c0.append(pt)
        z0 = np.concatenate([np.asarray(c0).ravel(), [1e-3]])
        res = minimize(lambda z: -z[-1], z0, constraints=[{"type": "ineq", "fun": cons}], method="SLSQP", options={"maxiter": 500, "ftol": 1e-10})
        if res.success and np.all(cons(res.x) > -1e-7) and res.x[-1] > best_r:
            best_r, best_c = float(res.x[-1]), res.x[:-1].reshape(k, 2)
    return best_r, best_c


def packing_fraction(poly: np.ndarray, area: float, k: int, clearance: float = 0.0, **kw: int) -> float:
    """Disk area fraction for ``k`` rotors, each disk shrunk by a tip clearance."""
    r, _ = max_equal_disks(poly, k, **kw)
    r = max(r - clearance, 0.0)
    return k * math.pi * r**2 / area
