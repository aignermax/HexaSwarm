"""Canted rotors: lateral authority and rotor-failure tolerance (ADR-0009, calculated)."""

import math

from hexaswarm_eng.control.rotor_cant import Rotors, full_control_after_failure, lateral_authority

SPIN = (1, 1, -1, -1, 1, -1)
DESIGN = (-15, 15, -15, 15, 0, 0)


def rotors(cant, thrust_max=12.13, yaw_k=0.0106):
    # Installed rotor thrust and yaw torque ratio of the HX-500 (results.json → propulsion.rotor).
    return Rotors(radius=0.17, spin=SPIN, cant_deg=tuple(float(c) for c in cant), thrust_max=thrust_max, yaw_k=yaw_k)


def test_uncanted_rotors_cannot_push_sideways_and_tolerate_four_failures():
    r = rotors([0] * 6)
    assert lateral_authority(r, 2.4 * 9.81) < 1e-9
    assert full_control_after_failure(r, 2.4 * 9.81) == [0, 1, 2, 3]


def test_design_cant_pushes_sideways_and_keeps_four_failures():
    r = rotors(DESIGN)
    # Both pack options of the HX-500: 6S3P 3.52 kg, 6S2P 3.59 kg with the rev A3 dock.
    for m in (3.52, 3.59):
        w = m * 9.80665
        assert lateral_authority(r, w) > 1.35
        assert full_control_after_failure(r, w) == [0, 3, 4, 5]
    assert abs(r.vertical_factor - (2 + 4 * math.cos(math.radians(15))) / 6) < 1e-12


def test_cant_on_every_rotor_costs_failure_tolerance():
    r = rotors([15, -15] * 3)
    assert lateral_authority(r, 3.52 * 9.81) > lateral_authority(rotors(DESIGN), 3.52 * 9.81)
    assert len(full_control_after_failure(r, 3.52 * 9.81)) < 4


def test_rust_allocator_matches_lp_at_2_4_kg():
    # hexa-flight `canted_rotors_push_sideways_without_tilting` asserts 1.30-1.50 N for its test
    # module (2.4 kg, 11 N rotors, yaw ratio 0.012).
    assert 1.30 < lateral_authority(rotors(DESIGN, 11.0, 0.012), 2.4 * 9.80665) < 1.50
