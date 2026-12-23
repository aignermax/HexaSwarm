"""The car section's grid: model points only, from CARRY_MIN_KG to the 1 800 kg car, and the
1 800 kg point is the feasibility study's reference design (engineering/generated/results.json)."""
from __future__ import annotations

import pytest

import build


@pytest.fixture(scope="module")
def grid():
    return build.carry_grid(n=3)


def test_grid_spans_the_slider(grid):
    m = [p["mass_kg"] for p in grid["points"]]
    assert m[0] == build.CARRY_MIN_KG == grid["min_kg"]
    assert m[-1] == 1800.0
    assert m == sorted(m)


@pytest.mark.parametrize("mode,key", [("road", "today_reference"), ("static", "today_reference_static")])
def test_full_size_point_is_the_study_reference(grid, mode, key):
    want = build.jload("results.json")["fullscale"][key]
    top = grid["points"][-1][mode]
    assert top["closes"]
    assert top["modules"] == want["layout"]["n_platform"] + want["layout"]["n_transit"]
    assert top["module_size_m"] == want["inputs"]["module_size"]
    assert top["power_W"] == pytest.approx(want["total_power"], rel=2e-3)
    assert top["airborne_kg"] == pytest.approx(want["total_mass"], rel=2e-3)


@pytest.mark.parametrize("mode,key", [("road", "road_best_tmax_min"), ("static", "static_best_tmax_min")])
def test_full_size_longest_hover_is_the_study_value(grid, mode, key):
    want = build.jload("results.json")["fullscale"][key]
    assert grid["points"][-1][mode]["tmax_min"] == pytest.approx(want, abs=0.05)


def test_single_multirotor_matches_the_study(grid):
    want = build.jload("results.json")["fullscale"]["single_multirotor_reference"]
    got = grid["points"][-1]["single"]
    assert got["airborne_kg"] == pytest.approx(want["gross_mass"], rel=2e-3)
    assert got["power_W"] == pytest.approx(want["power"], rel=2e-3)
