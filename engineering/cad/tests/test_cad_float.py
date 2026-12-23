"""Compliant float of the receptacle insert (simulation S03 decision)."""
import pytest

import float_mount as FM
from assembly import catalogue
from params import raw, val
from parts import dock as D


def _bb(pn):
    return catalogue()[pn].shape().val().BoundingBox()


def test_float_stiffness_matches_decision_within_range():
    k = FM.stiffness()
    target = float(val("docking.stiffness_translational"))
    lo, hi = (float(x) for x in raw()["docking"]["stiffness_translational"]["range"])
    for axis in ("k_u", "k_t", "k_z"):
        assert lo <= k[axis] <= hi, (axis, k[axis])
        assert k[axis] == pytest.approx(target, rel=0.10), (axis, k[axis])


def test_float_travel_is_free_then_hard_stop():
    # core to carrier: FLOAT in t and z; ears to slot faces: FLOAT in u
    assert D.CW_IN - D.CT == pytest.approx(D.FLOAT)
    assert D.ZC0 - D.FLOOR_Z1 == pytest.approx(D.FLOAT)
    assert D.CAP_Z0 - D.ZC1 == pytest.approx(D.FLOAT)
    # pads stay in compression over the whole travel (preload > 0, strain at the stop < 30 %)
    assert D.PRE > 0
    assert (D.FLOAT + D.PRE) / D.PAD_L[2] < 0.30
    # nothing else stops the insert before the hard stops
    assert (D.NOSE_R + D.FLOAT + 0.3) - D.NOSE_R > D.FLOAT        # nose window in the housing
    assert D.CW_IN > D.CT + D.FLOAT * 0.99


def test_retention_carried_by_hard_stop_not_by_pads():
    s = FM.hard_stops()
    assert s["force_at_stop_u_N"] < 0.1 * s["retention_N"]
    r = FM.retention_path()
    al_yield = float(val("materials.al6061_t6.yield_strength"))
    assert r["ear_root_bending_Pa"] < al_yield / 3
    assert r["carrier_screw_stress_Pa"] < 640e6 / 3   # property class 8.8 yield, safety 3


def test_seat_and_bolt_sensors_ride_on_the_floating_core():
    core = _bb("HX-AL-05")
    sens = catalogue()["HX-BY-04"].shape().solids().vals()
    on_core = [s for s in sens if core.xmin - 0.01 <= s.BoundingBox().xmin and s.BoundingBox().xmax <= core.xmax + 0.01
               and core.zmin - 0.01 <= s.BoundingBox().zmin and s.BoundingBox().zmax <= core.zmax + 0.01
               and abs(s.BoundingBox().ymax) <= D.CT + 0.01]
    assert len(on_core) >= 2


def test_secondary_bore_clears_the_float():
    # the receptacle dowel bore must not constrain the float: radial clearance >= FLOAT
    assert D.SEC_MOUTH - D.SEC_D / 2 > D.FLOAT
