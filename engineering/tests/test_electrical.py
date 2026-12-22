"""Pack model, mass closure and requirement checks."""

import pytest

from hexaswarm_eng.electrical import cost
from hexaswarm_eng.electrical.closure import battery_for_endurance, evaluate, sweep_parallel
from hexaswarm_eng.electrical.pack import Pack, discharge_constant_power
from hexaswarm_eng.params import load


def test_pack_energy_bookkeeping():
    pk = Pack.from_params(load(), parallel=3)
    assert pk.cells == 18
    assert pk.mission_wh == pytest.approx(pk.energy_wh * pk.usable_fraction * (1 - pk.reserve_fraction))
    assert pk.current_limit == 3 * 45.0


def test_cell_current_delivers_requested_power():
    pk = Pack.from_params(load())
    i = pk.cell_current(900.0, 0.5)
    v = pk.ocv_cell(0.5) - i * pk.cell_resistance
    assert pk.cells * v * i == pytest.approx(900.0)


def test_voltage_collapse_is_reported():
    pk = Pack.from_params(load(), parallel=1)
    assert discharge_constant_power(pk, 1e6).end_reason == "voltage collapse"


def test_discharge_time_close_to_energy_over_power():
    pk = Pack.from_params(load())
    res = discharge_constant_power(pk, 500.0)
    assert res.end_reason == "mission energy"
    # delivered energy = chemical energy minus I^2R loss
    assert res.time_s / 3600 * 500.0 == pytest.approx(res.energy_from_cells_wh - res.loss_wh, rel=0.01)


def test_endurance_has_an_optimum_battery_size():
    rows = sweep_parallel(load(), range(1, 13))
    t = [r.endurance_s for r in rows]
    k = t.index(max(t))
    assert 0 < k < len(t) - 1, "adding battery beyond the optimum must reduce endurance"


def test_continuous_closure_converges_below_0p1_percent():
    c = battery_for_endurance(load(), 300.0)
    assert c.converged
    assert abs(c.history[-1] - c.history[-2]) / c.history[-1] < 1e-3


def test_design_meets_thrust_to_weight_and_endurance():
    p = load()
    row = evaluate(p, int(p("battery.parallel")))
    assert row.thrust_to_weight >= 2.0  # REQ-PROP-002
    assert row.endurance_s >= 300.0  # REQ-ELEC-002
    assert row.hover_current <= row.current_limit  # REQ-ELEC-004, hover part


def test_demonstrator_cost_range_ordered():
    c, items = cost.demonstrator_module(load())
    assert c.low < c.nominal < c.high
    assert c.nominal == pytest.approx(sum(items.values()))
