"""REQ-MECH-002: wheel load on the deck (hand calculation in deck_calcs.py)."""
import deck_calcs as C


def test_req_mech_002_deck_stress_and_deflection():
    r = C.results()
    lim = r["deflection_limit_mm"]
    for key in ("grating_mesh", "grating_rib"):
        assert r[key]["stress_MPa"] <= r[key]["allow_MPa"], key
        assert r[key]["deflection_mm"] <= lim, key
    h = r["hatch"]
    assert h["skin_stress_MPa"] <= h["allow_MPa"] and h["rib_stress_MPa"] <= h["allow_MPa"]
    assert h["skin_deflection_mm"] <= lim and h["rib_deflection_mm"] <= lim
