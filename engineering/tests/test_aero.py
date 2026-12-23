"""Momentum theory, propeller data, deck losses, interference, motor."""

import math

import numpy as np
import pytest

from hexaswarm_eng.aerodynamic import deck, interference, momentum
from hexaswarm_eng.aerodynamic.motor import Motor, max_continuous_thrust, operating_point
from hexaswarm_eng.aerodynamic.propeller import Propeller
from hexaswarm_eng.params import load

LBF = 4.4482216152605


def test_hover_power_matches_thrust_times_induced_velocity():
    t, rho, a = 10.0, 1.225, 0.02
    assert momentum.ideal_power_hover(t, rho, a) == pytest.approx(t * momentum.induced_velocity_hover(t, rho, a))


def test_climb_reduces_to_hover():
    assert momentum.shaft_power_climb(8.0, 1.225, 0.02, 0.0, 0.6) == pytest.approx(momentum.shaft_power_hover(8.0, 1.225, 0.02, 0.6))


def test_thrust_at_power_inverts_climb_power():
    p = momentum.shaft_power_climb(7.0, 1.2, 0.018, 3.0, 0.65)
    assert momentum.thrust_at_power_climb(p, 1.2, 0.018, 3.0, 0.65) == pytest.approx(7.0, rel=1e-8)


def test_far_wake_velocity_is_twice_induced():
    v = momentum.axial_velocity_on_axis(5.0, 1e6, 0.1)
    assert float(v) == pytest.approx(10.0, rel=1e-6)


def test_wake_dynamic_pressure_equals_disk_loading():
    t, rho, a = 6.0, 1.225, 0.018
    w = momentum.wake_velocity(t, rho, a)
    assert 0.5 * rho * w**2 == pytest.approx(t / a)


def test_apc_row_reproduced():
    """APC PER3_6x4E static row at 16 000 rpm: 1.264 lbf (documented)."""
    p = load()
    prop = Propeller.from_params(p, ct_correction=1.0)
    assert prop.thrust(16000, 1.225) == pytest.approx(1.264 * LBF, rel=0.01)


def test_rpm_for_thrust_inverts_thrust():
    prop = Propeller.from_params(load())
    rpm = prop.rpm_for_thrust(6.0, 1.225)
    assert prop.thrust(rpm, 1.225) == pytest.approx(6.0, rel=1e-6)


def test_apc_figure_of_merit_in_documented_band():
    prop = Propeller.from_params(load())
    assert 0.6 < prop.fm_apc(16000) < 0.72


def test_idelchik_known_value_and_bounds():
    assert deck.k_thin_sharp(0.62) == pytest.approx(1.7314, abs=1e-3)
    for f in (0.45, 0.6, 0.75, 0.9):
        assert deck.k_borda_carnot(f) < deck.k_thin_sharp(f)
    assert deck.k_thin_sharp(0.999) < 1e-2


def test_thrust_ratio_consistent_with_power_factor():
    k, fm = 1.2, 0.6
    assert deck.thrust_ratio_at_constant_power(k, fm) ** -1.5 == pytest.approx(deck.hover_power_factor(k, fm))


def test_ground_effect_limits():
    assert float(interference.ground_effect_ratio(100.0)) == pytest.approx(1.0, abs=1e-4)
    assert math.isnan(float(interference.ground_effect_ratio(0.3)))
    assert float(interference.ground_effect_ratio(1.0)) == pytest.approx(16 / 15)


def test_wake_from_above_costs_thrust():
    out = interference.upper_module_wake_loss(6.0, 6.0, 1.225, 0.018, 0.076, 0.6, np.array([0.1, 0.5]))
    assert np.all(out["thrust_ratio"] < 1.0) and np.all(out["power_ratio"] > 1.0)


def test_motor_copper_loss_and_continuous_limit():
    p = load()
    prop, motor = Propeller.from_params(p), Motor.from_params(p, loss_limit=10.0)
    pt = operating_point(motor, prop, 6.0, 1.225, 0.6)
    assert pt.copper_loss == pytest.approx(pt.current**2 * motor.resistance)
    t = max_continuous_thrust(motor, prop, 1.225, 0.6)
    assert operating_point(motor, prop, t, 1.225, 0.6).copper_loss == pytest.approx(10.0, rel=1e-4)


def test_grating_loss_scales_with_square_of_area_ratio():
    k, fm = 0.65, 0.6
    full = deck.hover_power_factor(k, fm) - 1.0
    assert deck.hover_power_factor(k, fm, 0.5) - 1.0 == pytest.approx(full * 0.25)
    assert deck.hover_power_factor(k, fm, 1.0) == pytest.approx(1.0 + k * fm / 4.0)


def test_ground_effect_power_is_inverse_of_thrust_gain():
    # Image-rotor model: equal thrust needs 1 - (R/4z)^2 of the power (z = R -> 15/16).
    assert float(interference.ground_effect_power_ratio(1.0)) == pytest.approx(15 / 16)
    assert float(interference.ground_effect_power_ratio(100.0)) == pytest.approx(1.0, abs=1e-4)
