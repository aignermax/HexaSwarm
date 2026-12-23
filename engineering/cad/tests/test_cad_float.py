"""Compliant float of the receptacle insert (simulation S03 decision), checked on the solids."""
import pytest

import float_mount as FM
from assembly import catalogue
from params import raw, val
from parts import dock as D

AXES = {"u": (1, 0, 0), "t": (0, 1, 0), "z": (0, 0, 1)}


def _bb(pn):
    return catalogue()[pn].shape().val().BoundingBox()


def _shifted(shape, axis, d):
    x, y, z = (c * d for c in AXES[axis])
    return shape.translate((x, y, z)).val()


def _hits(moving, fixed):
    return sum(moving.intersect(f).Volume() for f in fixed)


@pytest.fixture(scope="module")
def carrier():
    return [D.insert_carrier().val(), D.carrier_cap().val()]


def test_float_stiffness_matches_decision_within_range():
    k = FM.stiffness()
    target = float(val("docking.stiffness_translational"))
    lo, hi = (float(x) for x in raw()["docking"]["stiffness_translational"]["range"])
    for axis in ("k_u", "k_t", "k_z"):
        assert lo <= k[axis] <= hi, (axis, k[axis])
        assert k[axis] == pytest.approx(target, rel=0.10), (axis, k[axis])


@pytest.mark.parametrize("axis", ["u", "t", "z"])
@pytest.mark.parametrize("sign", [-1, 1])
def test_core_floats_free_then_meets_a_metal_stop(carrier, axis, sign):
    """Inside the float the core touches no metal; 0.2 mm beyond it, it does."""
    core = D.latch_core()
    assert _hits(_shifted(core, axis, sign * (D.FLOAT - 0.05)), carrier) < 1e-3
    assert _hits(_shifted(core, axis, sign * (D.FLOAT + 0.2)), carrier) > 0.05


@pytest.mark.parametrize("sign", [-1, 1])
def test_axial_stop_is_the_ear_in_its_slot(carrier, sign):
    """Pull-out and push-in end on the ears: the contact lies in the ear u range."""
    moved = _shifted(D.latch_core(), "u", sign * (D.FLOAT + 0.2))
    for part in carrier:
        common = moved.intersect(part)
        if common.Volume() < 1e-6:
            continue
        bb = common.BoundingBox()
        assert D.EAR[0] - D.FLOAT - 0.3 <= bb.xmin and bb.xmax <= D.EAR[1] + D.FLOAT + 0.3, (bb.xmin, bb.xmax)
        assert abs(bb.ymin) >= D.CT - 1e-6 and abs(bb.ymax) >= D.CT - 1e-6     # on the ears, beside the core


@pytest.mark.parametrize("axis", ["u", "t", "z"])
@pytest.mark.parametrize("sign", [-1, 1])
def test_nothing_else_stops_the_insert_before_the_hard_stop(axis, sign):
    """Cone and core inside the float clear the housing; pads stay in compression."""
    housing = [D.receptacle_housing().val()]
    for part in (D.float_nose(), D.latch_core()):
        assert _hits(_shifted(part, axis, sign * (D.FLOAT - 0.05)), housing) < 1e-3
    assert D.PRE > 0 and (D.FLOAT + D.PRE) / D.PAD_L[2] < 0.30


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


def test_dowel_groove_stops_roll_after_the_float_and_is_open_in_t():
    """The receptacle groove is the roll hard stop: the docked dowel is free for +-FLOAT in z,
    blocked 0.2 mm beyond; along t it is free over its whole oblique travel."""
    housing = D.receptacle_housing().val()
    dowel = D.docked(D.secondary_dowel())
    for sign in (-1, 1):
        assert dowel.translate((0, 0, sign * (D.FLOAT - 0.05))).val().intersect(housing).Volume() < 1e-3
        assert dowel.translate((0, 0, sign * (D.FLOAT + 0.2))).val().intersect(housing).Volume() > 0.05
        assert dowel.translate((0, sign * 5.6, 0)).val().intersect(housing).Volume() < 1e-3
