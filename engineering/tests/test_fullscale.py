"""Full-scale closure, comparisons and environment helpers."""

import math

import pytest

from hexaswarm_eng.feasibility import comparison, environment, fullscale
from hexaswarm_eng.params import load


def test_beaufort_mapping():
    assert environment.beaufort(0.1) == 0
    assert environment.beaufort(20.0) == 8
    assert environment.beaufort(40.0) == 12


def test_closed_module_satisfies_mass_equation():
    inp = fullscale.Inputs.from_params(load(), module_size=1.5, width_factor=2.0, mission_time=200.0)
    lay = fullscale.layout(inp)
    m = fullscale.close_module(inp, lay, inp.mission_time)
    assert m is not None
    assert fullscale._residual(m, inp, lay, inp.mission_time, inp.deck_mass()) == pytest.approx(0.0, abs=1e-6 * m)


def test_no_closure_beyond_max_endurance():
    inp = fullscale.Inputs.from_params(load(), module_size=2.0)
    lay = fullscale.layout(inp)
    t_max, _ = fullscale.max_endurance(inp, lay)
    assert fullscale.close_module(inp, lay, t_max * 1.05) is None


def test_static_platform_has_no_transit_modules():
    lay = fullscale.layout(fullscale.Inputs.from_params(load(), recycle=False))
    assert lay.n_transit == 0 and lay.n_platform > 0


def test_single_multirotor_closure_linear():
    inp = fullscale.Inputs.from_params(load())
    s = comparison.single_multirotor(inp, 500.0, 0.25)
    assert s.closes and s.gross_mass > inp.payload
    assert s.rotor_area == pytest.approx(s.gross_mass * inp.g / 500.0)


def test_helicopter_disk_loading_from_documented_data():
    h = comparison.helicopter(load(), "ch47f", "CH-47F")
    assert h.disk_loading == pytest.approx(24494 * 9.80665 / 520.0)
    assert math.isfinite(h.wake_velocity)


def test_transit_time_accounts_for_moving_front():
    inp = fullscale.Inputs.from_params(load())
    lay = fullscale.layout(inp)
    t_tr = (inp.dock_time + (lay.length + inp.extra_path) / inp.v_module) / (1.0 - inp.v_car / inp.v_module)
    rate = inp.v_car * lay.n_platform / lay.length
    assert lay.n_transit == math.ceil(rate * t_tr)
    # A slower module cannot catch up with the front at all.
    with pytest.raises(ValueError):
        fullscale.layout(inp.with_(v_module=inp.v_car))
