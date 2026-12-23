"""Canted motor mounts (ADR-0009): seat, rotor axes and blade-tip clearances on the CAD."""
import math

import cadquery as cq
import pytest

import rotor_mount as RM
from assembly import catalogue, module
from params import REPO, G, mm, rotor_angle_deg, val
from parts import motor_seat


def placed(inst):
    return inst.part.shape().val().moved(inst.location())


def _inst(name):
    return next(i for i in module() if i.name == name)


def _prop_axis_from_cad(k):
    """Axis of the placed propeller disk: normal of its largest planar face."""
    s = placed(_inst(f"propeller_{k}"))
    face = max((f for f in s.Faces() if f.geomType() == "PLANE"), key=lambda f: f.Area())
    n = face.normalAt()
    return (n.x, n.y, n.z) if n.z > 0 else (-n.x, -n.y, -n.z)


def test_cant_comes_from_the_yaml_and_alternates():
    cants = val("geometry.rotor_cant")
    assert len(cants) == val("geometry.rotor_count")
    assert RM.cant_magnitude_deg() == pytest.approx(abs(cants[0]))
    assert [RM.sign(i) for i in range(6)] == [1 if c >= 0 else -1 for c in cants]


@pytest.mark.parametrize("k", range(6))
def test_propeller_axis_follows_adr_0009(k):
    """axis = (-sin a sin c, cos a sin c, cos c), a = 30 + 60 k, + towards the CCW tangent."""
    a = math.radians(rotor_angle_deg(k))
    c = math.radians(val("geometry.rotor_cant")[k])
    want = (-math.sin(a) * math.sin(c), math.cos(a) * math.sin(c), math.cos(c))
    got = _prop_axis_from_cad(k)
    assert got == pytest.approx(want, abs=1e-6)
    assert RM.axis_body(k) == pytest.approx(want, abs=1e-12)


@pytest.mark.parametrize("k", range(6))
def test_propeller_hub_stays_on_the_duct_axis(k):
    s = placed(_inst(f"propeller_{k}"))
    com = cq.Shape.centerOfMass(s)
    a = math.radians(rotor_angle_deg(k))
    assert math.hypot(com.x - G.rotor_r_pos * math.cos(a), com.y - G.rotor_r_pos * math.sin(a)) < 0.05


def test_tip_clearance_meets_the_documented_margin():
    """Blade tip circle (geometry.rotor_diameter) against duct wall, grating and exhaust guard,
    each >= geometry.rotor_tip_clearance_min (calculated)."""
    cl = RM.clearances()
    need = G.tip_clear
    assert cl["duct_wall_mm"] >= need - 1e-6, cl
    assert cl["grating_mm"] >= need, cl
    assert cl["exhaust_guard_mm"] >= need, cl
    # ADR-0009: the tips move R sin c up and down (about 13 mm at 10 deg)
    assert cl["tip_rise_mm"] == pytest.approx(G.rotor_r * math.sin(math.radians(RM.cant_magnitude_deg())), abs=0.01)
    # without the tangential shift of the motor base the duct-wall margin would be lost
    if RM.cant_magnitude_deg() > 0:
        assert RM.clearance_without_recentring() < need


@pytest.mark.parametrize("k", (0, 1))
def test_tilted_clearance_disk_touches_nothing_but_its_own_rotor(k):
    """A disk of radius r + tip clearance (less 0.05 mm), +-1 mm about the tilted propeller
    plane (blade tip about 2 mm thick, assumed), must not touch any modelled part except the
    rotor's own motor, propeller and seat. Rotors 0 and 1 cover both cant signs and both dock
    face types. (A thicker disk pokes into the duct wall near the radial tips only because its
    tilted rim corners lean outwards: +-3 mm would reach 0.05 mm past the bore.)"""
    prop = _inst(f"propeller_{k}")
    c = RM.prop_centre_local()
    a = RM.axis_local()
    half = 1.0
    base = cq.Vector(*(c[j] - half * a[j] for j in range(3)))
    disk = cq.Solid.makeCylinder(G.rotor_r + G.tip_clear - 0.05, 2 * half, base, cq.Vector(*a))
    disk = disk.moved(prop.location())
    db = disk.BoundingBox()
    own = {f"motor_{k}", f"propeller_{k}", f"motor_seat_{k}"}
    for inst in module():
        if not inst.part.visual or inst.name in own:
            continue
        shape = placed(inst)
        bb = shape.BoundingBox()
        if (bb.xmax < db.xmin or bb.xmin > db.xmax or bb.ymax < db.ymin or bb.ymin > db.ymax
                or bb.zmax < db.zmin or bb.zmin > db.zmax):
            continue
        assert disk.intersect(shape).Volume() < 1e-3, (k, inst.name)


def test_seat_holds_the_motor_on_the_tilted_face_and_sits_on_the_arm():
    from OCP.Bnd import Bnd_Box
    from OCP.BRepBndLib import BRepBndLib
    seat = catalogue()["HX-AL-09"].shape().val()
    box = Bnd_Box()   # exact box: BoundingBox() follows the mesh once a shape is triangulated
    BRepBndLib.AddOptimal_s(seat.wrapped, box, False, False)
    _, _, zmin, _, _, zmax = box.Get()
    assert zmin == pytest.approx(G.z_arm_top, abs=1e-3)
    assert zmax == pytest.approx(G.z_arm_top + RM.SEAT_T_MAX, abs=0.05)
    assert RM.SEAT_T_MAX <= 10.0  # 10 mm plate (manufacturing.md)
    motor = catalogue()["HX-BY-10"].shape().val()
    assert seat.intersect(motor).Volume() < 1e-3
    # the motor touches the seat: moved 0.1 mm down its axis it overlaps
    a = cq.Vector(*RM.axis_local())
    assert seat.intersect(motor.moved(cq.Location(-a * 0.1))).Volume() > 1.0
    assert motor_seat.head_inside_seat_margin() > 0.1


def test_plus_seat_is_high_on_the_cw_side_and_leans_ccw():
    """manufacturing.md (assembly step 2, inspection): on a "+" rotor the seat's high edge is
    towards the CW tangent (-y, pod-local) and the motor axis leans towards the CCW tangent
    (+y). The "-" rotors use the same part turned 180 deg, so both signs follow from this."""
    r = 10.0  # mm either side of the seat centre, along the tangent
    c = RM.seat_plan_centre()
    assert RM.seat_top_z(c[0], c[1] - r) > RM.seat_top_z(c[0], c[1] + r)
    assert RM.axis_local()[1] > 0
    text = (REPO / "engineering" / "manufacturing" / "manufacturing.md").read_text(encoding="utf-8")
    assert "high edge is towards the CW tangent, opposite to the lean" in text
    assert "high edge is on the clockwise side of the arm" in text


def test_arm_and_guard_serve_both_cant_signs():
    """One arm and one guard part: the seat ears and the guard cut-out are symmetric under the
    180 deg turn that makes a negative seat."""
    arm = catalogue()["HX-AL-01"].shape().val()
    guard = catalogue()["HX-PR-02"].shape().val()
    seat = catalogue()["HX-AL-09"].shape()
    turned = seat.rotate((G.rotor_r_pos, 0, 0), (G.rotor_r_pos, 0, 1), 180.0).val()
    for s in (seat.val(), turned):
        assert s.intersect(arm).Volume() < 1e-3
        assert s.intersect(guard).Volume() < 1e-3
    for x, y in motor_seat.ear_points():   # arm holes under the tapped ears
        probe = cq.Solid.makeCylinder(1.5, G.arm_t, cq.Vector(x, y, G.z_bot))
        assert probe.intersect(arm).Volume() < 1e-3


def test_rotor_mount_json_matches_the_model():
    import json
    if not RM.OUT.exists():
        pytest.skip("run build_all.py")
    d = json.loads(RM.OUT.read_text(encoding="utf-8"))
    assert d == json.loads(json.dumps(RM.report()))
    assert d["tip_clearance_mm"]["required_mm"] == pytest.approx(mm("geometry.rotor_tip_clearance_min"))
