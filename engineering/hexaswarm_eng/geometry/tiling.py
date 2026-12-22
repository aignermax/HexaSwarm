"""Regular and rhombic tilings compared as module shapes (calculated, pure geometry).

Shapes are normalised to equal tile area ``A``. Each tiling provides the tile polygon,
the edge-neighbour offsets and a point-to-tile map used for road-coverage counting.

Per-area metrics for an infinite tiling with ``n`` edges per tile:
``joints per area = (n / 2) / A`` (every edge shared by two tiles),
``perimeter per area = P / A`` (dock hardware scales with perimeter).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Callable

import numpy as np

SQRT3 = math.sqrt(3.0)


@dataclass(frozen=True)
class Tiling:
    name: str
    edges: int
    side: float
    area: float
    tile_of: Callable[[np.ndarray, np.ndarray], np.ndarray]  # (x, y) -> integer keys (N, k)
    polygon: Callable[[tuple[int, ...]], np.ndarray]  # key -> vertices (m, 2)
    straight_edge_lines: bool  # edges line up into straight lines across the tiling

    @property
    def perimeter(self) -> float:
        return self.edges * self.side

    @property
    def joints_per_area(self) -> float:
        return self.edges / 2.0 / self.area

    @property
    def perimeter_per_area(self) -> float:
        return self.perimeter / self.area

    @property
    def inscribed_radius(self) -> float:
        """Radius of the largest circle in the tile."""
        if self.name == "rhombus":
            return self.side * math.sin(math.radians(60)) / 2.0
        return self.side / (2.0 * math.tan(math.pi / self.edges))

    @property
    def single_disk_fraction(self) -> float:
        """Area fraction of the inscribed circle (one rotor per tile)."""
        return math.pi * self.inscribed_radius**2 / self.area


def hexagon(area: float = 1.0) -> Tiling:
    """Hexagons with faces at 0, 60, ... deg (as the HX-500 platform)."""
    s = math.sqrt(2.0 * area / (3.0 * SQRT3))  # side
    pitch = SQRT3 * s  # flat-to-flat

    def tile_of(x: np.ndarray, y: np.ndarray) -> np.ndarray:
        r = y / (pitch * SQRT3 / 2.0)
        q = x / pitch - r / 2.0
        cx, cz = q, r
        cy = -cx - cz
        rx, ry, rz = np.round(cx), np.round(cy), np.round(cz)
        dx, dy, dz = np.abs(rx - cx), np.abs(ry - cy), np.abs(rz - cz)
        fix_x = (dx > dy) & (dx > dz)
        fix_z = ~fix_x & (dz > dy)
        rx = np.where(fix_x, -ry - rz, rx)
        rz = np.where(fix_z, -rx - ry, rz)
        return np.column_stack([rx, rz]).astype(int)

    def polygon(key: tuple[int, ...]) -> np.ndarray:
        q, r = key
        cx, cy = pitch * (q + r / 2.0), pitch * SQRT3 / 2.0 * r
        ang = np.radians(30 + 60 * np.arange(6))
        return np.column_stack([cx + s * np.cos(ang), cy + s * np.sin(ang)])

    return Tiling("hexagon", 6, s, area, tile_of, polygon, False)


def square(area: float = 1.0) -> Tiling:
    a = math.sqrt(area)

    def tile_of(x: np.ndarray, y: np.ndarray) -> np.ndarray:
        return np.column_stack([np.floor(x / a), np.floor(y / a)]).astype(int)

    def polygon(key: tuple[int, ...]) -> np.ndarray:
        i, j = key
        return np.array([[i * a, j * a], [(i + 1) * a, j * a], [(i + 1) * a, (j + 1) * a], [i * a, (j + 1) * a]])

    return Tiling("square", 4, a, area, tile_of, polygon, True)


def _skew(x: np.ndarray, y: np.ndarray, a: float) -> tuple[np.ndarray, np.ndarray]:
    v = 2.0 * y / (a * SQRT3)
    u = x / a - v / 2.0
    return u, v


def triangle(area: float = 1.0) -> Tiling:
    a = math.sqrt(4.0 * area / SQRT3)

    def tile_of(x: np.ndarray, y: np.ndarray) -> np.ndarray:
        u, v = _skew(x, y, a)
        iu, iv = np.floor(u), np.floor(v)
        upper = ((u - iu) + (v - iv)) >= 1.0
        return np.column_stack([iu, iv, upper]).astype(int)

    def polygon(key: tuple[int, ...]) -> np.ndarray:
        i, j, up = key
        pts = [(i, j), (i + 1, j), (i, j + 1)] if not up else [(i + 1, j), (i + 1, j + 1), (i, j + 1)]
        return np.array([[a * (u + v / 2.0), a * SQRT3 / 2.0 * v] for u, v in pts])

    return Tiling("triangle", 3, a, area, tile_of, polygon, True)


def rhombus(area: float = 1.0) -> Tiling:
    """60-degree rhombi in a single orientation (a sheared square lattice)."""
    a = math.sqrt(area / math.sin(math.radians(60)))

    def tile_of(x: np.ndarray, y: np.ndarray) -> np.ndarray:
        u, v = _skew(x, y, a)
        return np.column_stack([np.floor(u), np.floor(v)]).astype(int)

    def polygon(key: tuple[int, ...]) -> np.ndarray:
        i, j = key
        pts = [(i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1)]
        return np.array([[a * (u + v / 2.0), a * SQRT3 / 2.0 * v] for u, v in pts])

    return Tiling("rhombus", 4, a, area, tile_of, polygon, True)


ALL: dict[str, Callable[[float], Tiling]] = {"hexagon": hexagon, "square": square, "triangle": triangle, "rhombus": rhombus}


def tiles_covering(tiling: Tiling, x: np.ndarray, y: np.ndarray) -> int:
    """Number of distinct tiles containing the sample points."""
    keys = tiling.tile_of(x, y)
    return len({tuple(k) for k in keys})


def strip_samples(width: float, length: float, heading_deg: float, spacing: float, offset: tuple[float, float] = (0.0, 0.0)) -> tuple[np.ndarray, np.ndarray]:
    """Grid of points filling a straight strip."""
    s = np.arange(0.0, length + 1e-12, spacing)
    t = np.arange(-width / 2.0, width / 2.0 + 1e-12, spacing)
    ss, tt = np.meshgrid(s, t)
    h = math.radians(heading_deg)
    x = offset[0] + ss * math.cos(h) - tt * math.sin(h)
    y = offset[1] + ss * math.sin(h) + tt * math.cos(h)
    return x.ravel(), y.ravel()


def arc_samples(width: float, radius: float, angle_deg: float, spacing: float, offset: tuple[float, float] = (0.0, 0.0)) -> tuple[np.ndarray, np.ndarray]:
    """Points filling a curved strip of centre-line radius ``radius``."""
    xs, ys = [], []
    for rr in np.arange(radius - width / 2.0, radius + width / 2.0 + 1e-12, spacing):
        n = max(int(math.radians(angle_deg) * rr / spacing), 2)
        ph = np.linspace(0.0, math.radians(angle_deg), n)
        xs.append(offset[0] + rr * np.sin(ph))
        ys.append(offset[1] + radius - rr * np.cos(ph))
    return np.concatenate(xs), np.concatenate(ys)


def coverage_overhead(tiling: Tiling, x: np.ndarray, y: np.ndarray, strip_area: float) -> float:
    """Tile area needed to cover a strip divided by the strip area (1 = no waste)."""
    return tiles_covering(tiling, x, y) * tiling.area / strip_area


def mean_strip_overhead(tiling: Tiling, width: float, length: float, headings: np.ndarray, spacing: float, rng: np.random.Generator, n_offsets: int = 8) -> np.ndarray:
    """Mean coverage overhead per heading, averaged over random lattice offsets."""
    out = []
    for h in headings:
        vals = []
        for _ in range(n_offsets):
            off = (rng.uniform(0, 3), rng.uniform(0, 3))
            x, y = strip_samples(width, length, float(h), spacing, off)
            vals.append(coverage_overhead(tiling, x, y, width * length))
        out.append(np.mean(vals))
    return np.asarray(out)
