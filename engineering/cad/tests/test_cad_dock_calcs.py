"""Docking hand calculations against REQ-DOCK-001/002/005 (values in docking_concepts.md)."""
import math

import pytest

import dock_calcs as C
from parts import dock as D


def test_capture_meets_req_dock_001():
    c = C.capture()
    assert c["lateral_capture_mm"] >= c["required_mm"]
    assert c["dowel_error_at_5deg_mm"] < c["dowel_capture_mm"]


def test_latch_cams_in_at_the_stop_height_under_the_push_and_holds_400_n():
    l = C.latch()
    assert l["nose_meets_bolt_chamfer"]
    assert l["cam_in_force_N"] < l["push_available_N"]
    assert l["push_needed_N"] < l["push_available_N"]
    assert l["bolt_shear_MPa"] < 276 / 3 and l["notch_bearing_MPa"] < 190 / 2
    # release must be blocked under the retention load: Unload precedes Unlock (REQ-DOCK-004)
    assert l["release_possible_up_to_axial_load_N"] < l["retention_required_N"]
    assert l["latch_spring_solid_mm"] < l["latch_spring_length_retracted_mm"]


def test_ejector_spring_meets_the_simulation_values():
    e = C.ejector()
    assert e["force_at_seat_N"] == 8.0 and e["stroke_mm"] == 6.0      # docking.ejector_* (S09)
    assert e["spring_solid_mm"] < e["spring_length_seated_mm"]
    assert e["spring_shear_MPa"] < e["spring_shear_allow_MPa"]
    assert e["crank_pull_mm"] >= e["bolt_travel_mm"]
    assert e["bolt_retracted_clearance_below_pin_mm"] > 1.0


def test_oblique_withdrawal_rev_a3_stays_inside_the_float():
    r = C.oblique_withdrawal()
    assert r["jam_at_axial_mm"] is None, r
    assert r["min_margin_mm"] > 0.25, r            # at least a quarter of the float left
    assert r["axial_mm"] == pytest.approx(25.0 * math.cos(math.radians(30.0)), abs=0.01)


def test_oblique_withdrawal_check_fails_on_the_rejected_rev_a2_geometry():
    """The same sweep on the rev A2 profiles jams after about 1.7 mm, as the PR #2 review found."""
    r = C.oblique_withdrawal(*C.rev_a2_profiles())
    assert r["jam_at_axial_mm"] == pytest.approx(1.0 / math.tan(math.radians(30.0)), abs=0.1), r
    assert C.dowel_oblique()["rev_a2_jam_at_axial_mm"] < 2.0


def test_oblique_withdrawal_check_detects_a_long_land():
    """Guard of the guard: one more millimetre of full-diameter engagement must fail."""
    pin = C.pin_profile(protrude=D.PROTRUDE + 1.0)
    assert C.oblique_withdrawal(pin=pin)["jam_at_axial_mm"] is not None


def test_dowel_clears_the_floating_cone_while_engaged():
    assert C.dowel_oblique()["margin_mm"] > 0.5


@pytest.mark.parametrize("sign", [-1, 1])
def test_oblique_withdrawal_on_the_solids(sign):
    """Move the probe pin and dowel solids along the 30° path (both sides of the face) and
    check them against the receptacle solids. The floating insert may follow by FLOAT."""
    tan = math.tan(math.radians(C.OBLIQUE_DEG))
    pin, dowel = D.probe_pin(), D.secondary_dowel()
    insert = [D.latch_core(), D.float_nose(), D.latch_bolt(locked=False)]   # the bolt rides in the core
    fixed = [D.receptacle_housing().val()]
    a_max = C.OBLIQUE_PATH * math.cos(math.radians(C.OBLIQUE_DEG))
    for a in (0.3, 0.86, 1.5, 3.0, 6.0, 10.0, 15.0, a_max):
        e = sign * a * tan
        p = D.docked(pin, pull_out=a, lateral=e).val()
        shift = sign * min(D.FLOAT, abs(e))                        # insert follows, up to its stop
        for part in insert:
            assert p.intersect(part.translate((0, shift, 0)).val()).Volume() < 1e-3, (a, part)
        for part in fixed:
            assert p.intersect(part).Volume() < 1e-3, (a, "fixed")
        dw = D.docked(dowel, pull_out=a, lateral=e).val()
        assert dw.intersect(fixed[0]).Volume() < 1e-3, (a, "dowel")
        for part in insert:
            assert dw.intersect(part.translate((0, shift, 0)).val()).Volume() < 1e-3, (a, "dowel/insert")


def test_contact_stress_below_yield():
    c = C.contact_stress()
    assert c["hertz_line_pmax_MPa"] < c["pa12_cf_yield_MPa"]
    assert c["seated_bore_bearing_MPa"] < c["al_yield_MPa"] / 3


def test_fatigue_margins():
    f = C.fatigue()
    assert f["pin_safety_factor"] >= 2.0
    assert f["ear_stress_amplitude_MPa"] < f["al_fatigue_5e8_MPa"] / 3
    assert f["pad_strain_at_stop"] <= 0.30
