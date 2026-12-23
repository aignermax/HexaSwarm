"""Tiling metrics, packing and rigidity."""

import math

import numpy as np
import pytest

from hexaswarm_eng.geometry import packing, rigidity, tiling


@pytest.mark.parametrize("name", list(tiling.ALL))
def test_tile_area_and_point_map(name):
    t = tiling.ALL[name](0.3)
    rng = np.random.default_rng(0)
    x, y = rng.uniform(-2, 2, 400), rng.uniform(-2, 2, 400)
    keys = t.tile_of(x, y)
    for k, (px, py) in zip(keys[:60], zip(x[:60], y[:60])):
        poly = t.polygon(tuple(k))
        a = 0.5 * abs(np.dot(poly[:, 0], np.roll(poly[:, 1], 1)) - np.dot(poly[:, 1], np.roll(poly[:, 0], 1)))
        assert a == pytest.approx(0.3, rel=1e-9)
        # the point lies inside (or on the edge of) its polygon
        c = poly.mean(axis=0)
        for i in range(len(poly)):
            e = poly[(i + 1) % len(poly)] - poly[i]
            n = np.array([-e[1], e[0]])
            assert np.sign(n @ (np.array([px, py]) - poly[i]) + 1e-9) == np.sign(n @ (c - poly[i]))


def test_single_disk_fractions():
    assert tiling.hexagon().single_disk_fraction == pytest.approx(math.pi / (2 * math.sqrt(3)))
    assert tiling.square().single_disk_fraction == pytest.approx(math.pi / 4)
    assert tiling.triangle().single_disk_fraction == pytest.approx(math.pi / (3 * math.sqrt(3)))


def test_packing_three_disks_in_triangle_known_optimum():
    t = tiling.triangle(1.0)
    r, _ = packing.max_equal_disks(t.polygon((0, 0, 0)), 3, starts=20)
    assert r == pytest.approx((math.sqrt(3) - 1) / 4 * t.side, rel=1e-3)


def test_hexagon_has_no_fold_lines_squares_do():
    hexa = rigidity.build_patch(tiling.hexagon(0.2), 1.0)
    sq = rigidity.build_patch(tiling.square(0.2), 1.0)
    assert rigidity.mechanism_count(hexa, 2e5, 0.0, 300.0) <= 1
    assert rigidity.mechanism_count(sq, 2e5, 0.0, 300.0) > 3
    assert rigidity.mechanism_count(hexa, 2e5, 300.0, 300.0) == 0
