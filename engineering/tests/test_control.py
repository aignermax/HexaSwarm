"""Canted rotors: lateral authority and rotor-failure tolerance (ADR-0009, calculated)."""

import math

from hexaswarm_eng.control.rotor_cant import (Rotors, full_control_after_failure, lateral_authority, level_thrust_factor,
                                              stray_force_after_failure)

DESIGN_SPIN = (1, 1, -1, 1, -1, -1)
DESIGN_CANT = (10, -10, 10, -10, 10, -10)
UPRIGHT_SPIN = (1, 1, -1, -1, 1, -1)


def rotors(cant, spin=DESIGN_SPIN, thrust_max=12.13, yaw_k=0.0106):
    # Installed rotor thrust and yaw torque ratio of the HX-500 (results.json → propulsion.rotor).
    return Rotors(radius=0.17, spin=spin, cant_deg=tuple(float(c) for c in cant), thrust_max=thrust_max, yaw_k=yaw_k)


def test_upright_rotors_cannot_push_sideways_and_tolerate_four_failures():
    r = rotors([0] * 6, UPRIGHT_SPIN)
    assert lateral_authority(r, 3.52 * 9.81) < 1e-9
    assert full_control_after_failure(r, 3.52 * 9.81) == [0, 1, 2, 3]


def test_design_cant_pushes_sideways_level_and_keeps_four_failures():
    r = rotors(DESIGN_CANT)
    # Both pack options of the HX-500: 6S3P 3.52 kg, 6S2P 3.59 kg with the rev A3 dock.
    for m in (3.52, 3.59):
        w = m * 9.80665
        assert lateral_authority(r, w) > 2.5
        assert full_control_after_failure(r, w) == [0, 1, 4, 5]
        # After a tolerated failure the module must accept a sideways push of about 3 N.
        assert all(stray_force_after_failure(r, w, f) < 3.2 for f in (0, 1, 4, 5))


def test_design_cant_keeps_only_two_failures_at_the_6s3p_cad_mass():
    # ADR-0009 addendum: 6S3P with the CAD rev A3 dock gives a 4.08 kg module (results.json).
    # The chosen set then keeps full control after rotor 0 or 5 failing only (calculated).
    r = rotors(DESIGN_CANT)
    w = 4.08 * 9.80665
    assert 2.4 < lateral_authority(r, w) < 2.5
    assert full_control_after_failure(r, w) == [0, 5]


def test_design_cant_cancels_at_equal_thrust():
    # The level thrust share equals cos 10° only because the cants cancel; this is the check
    # that caught the first pattern (-+-+00 at 15°), which looked like 97.7 % but holds 83 %.
    # The design keeps all but about 1 % of cos 10°: at full thrust the rotors' drag torque,
    # which now acts along tilted axes, has to be trimmed away.
    r = rotors(DESIGN_CANT)
    assert math.cos(math.radians(10)) - 0.015 < level_thrust_factor(r) <= r.vertical_factor + 1e-9
    first = rotors([-15, 15, -15, 15, 0, 0], UPRIGHT_SPIN)
    assert level_thrust_factor(first) < 0.85 < first.vertical_factor


def test_rust_allocator_matches_lp_at_2_4_kg():
    # hexa-flight `canted_rotors_push_sideways_without_tilting` asserts 1.65-1.85 N, and the
    # failed-rotor test at most 2.2 N of stray force, for its test module (2.4 kg, 11 N, 0.012).
    r = rotors(DESIGN_CANT, thrust_max=11.0, yaw_k=0.012)
    assert 1.65 < lateral_authority(r, 2.4 * 9.80665) < 1.85
    assert stray_force_after_failure(r, 2.4 * 9.80665, 0) < 2.2
