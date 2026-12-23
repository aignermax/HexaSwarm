"""Docking hand calculations against REQ-DOCK-001/002/005 (values in docking_concepts.md)."""
import dock_calcs as C


def test_capture_meets_req_dock_001():
    c = C.capture()
    assert c["lateral_capture_mm"] >= c["required_mm"]
    assert c["dowel_error_at_5deg_mm"] < c["dowel_capture_mm"]


def test_latch_cams_in_under_the_push_and_holds_400_n():
    l = C.latch()
    assert l["cam_in_force_N"] < l["push_available_N"]
    assert l["bolt_shear_MPa"] < 276 / 3 and l["notch_bearing_MPa"] < 190 / 2
    # release must be blocked under real load: Unload precedes Unlock (REQ-DOCK-004)
    assert l["release_possible_up_to_axial_load_N"] < l["retention_required_N"]


def test_contact_stress_below_yield():
    c = C.contact_stress()
    assert c["hertz_line_pmax_MPa"] < c["pa12_cf_yield_MPa"]
    assert c["seated_bore_bearing_MPa"] < c["al_yield_MPa"] / 3


def test_fatigue_margins():
    f = C.fatigue()
    assert f["pin_safety_factor"] >= 2.0
    assert f["ear_stress_amplitude_MPa"] < f["al_fatigue_5e8_MPa"] / 3
    assert f["pad_strain_at_stop"] <= 0.30
