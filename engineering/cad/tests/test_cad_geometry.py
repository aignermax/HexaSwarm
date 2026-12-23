"""Geometry checks of the HX-500 CAD model (all values from hx500.yaml)."""
import itertools
import math

import cadquery as cq
import pytest

from assembly import catalogue, module
from common import cyl
from params import G, is_probe_face, mm, rotor_xy_mm, spin, val
from parts import dock


def placed(inst):
    return inst.part.shape().val().moved(inst.location())


def test_all_parts_are_valid_solids():
    for p in catalogue().values():
        s = p.shape().val()
        assert s.isValid(), p.part_no
        assert s.Volume() > 0, p.part_no


def test_every_made_part_is_one_solid():
    for p in catalogue().values():
        if p.material != "purchased" and p.part_no not in ("HX-BY-01", "HX-BY-05"):  # dowel, pad set
            assert len(p.shape().solids().vals()) == 1, p.part_no


def test_hexagon_flat_to_flat():
    assert 2 * G.apothem == pytest.approx(mm("geometry.flat_to_flat"))
    deck = cq.Compound.makeCompound([placed(i) for i in module() if i.part.part_no in ("HX-PR-01", "HX-PR-05")])
    bb = deck.BoundingBox()
    assert bb.xlen == pytest.approx(2 * G.circumradius - 0, abs=1.0) or bb.ylen == pytest.approx(2 * G.circumradius, abs=1.0)
    assert min(bb.xlen, bb.ylen) == pytest.approx(2 * G.apothem, abs=1.0)
    assert bb.zmax == pytest.approx(G.z_top) and bb.zmax - G.z_bot == pytest.approx(G.body_h)


def test_rotor_disks_do_not_overlap_each_other():
    for i, j in itertools.combinations(range(6), 2):
        (xi, yi), (xj, yj) = rotor_xy_mm(i), rotor_xy_mm(j)
        gap = math.hypot(xi - xj, yi - yj) - 2 * G.rotor_r
        assert gap >= G.tip_clear, (i, j, gap)


def test_rotor_tip_clearance_to_every_part():
    """A disk of radius r + tip clearance around each rotor, +-3 mm about the prop plane,
    must not touch any modelled part except its own motor and propeller."""
    insts = [i for i in module() if i.part.visual]
    # rotors 0 and 1 cover every neighbourhood: pods are identical by rotation and the two
    # rotors together see both probe and receptacle faces
    for k in (0, 1):
        x, y = rotor_xy_mm(k)
        probe = cyl(G.rotor_r + G.tip_clear - 0.01, G.z_prop - 3.0, G.z_prop + 3.0, x, y).val()
        pb = probe.BoundingBox()
        for inst in insts:
            if inst.name in (f"motor_{k}", f"propeller_{k}"):
                continue
            shape = placed(inst)
            bb = shape.BoundingBox()
            if (bb.xmax < pb.xmin or bb.xmin > pb.xmax or bb.ymax < pb.ymin or bb.ymin > pb.ymax
                    or bb.zmax < pb.zmin or bb.zmin > pb.zmax):
                continue
            v = probe.intersect(shape).Volume()
            assert v < 1e-3, (k, inst.name, v)


def test_duct_covers_prop_in_side_view():
    assert G.z_duct_bot < G.z_prop - 5.0
    assert G.z_top > G.z_prop + 5.0
    assert G.bore_r - G.rotor_r >= G.tip_clear


def _open_ratio(k=0):
    pod = catalogue()["HX-PR-01"].shape().val()
    x = G.rotor_r_pos
    z = G.z_top - 0.5
    slab = cq.Solid.makeCylinder(G.rotor_r, 0.01, cq.Vector(x, 0, z))
    solid_area = pod.intersect(slab).Volume() / 0.01
    return 1.0 - solid_area / (math.pi * G.rotor_r ** 2)


def test_deck_open_area_over_rotor_meets_req_mech_003():
    ratio = _open_ratio()
    assert ratio >= 0.55, ratio
    assert ratio >= val("deck.open_area_ratio") - 0.01, ratio


def test_aluminium_parts_fit_mill_and_printed_parts_fit_printer():
    mill = sorted(mm("cad.manufacturing.mill_envelope_xy"))
    printer = sorted(mm("cad.manufacturing.printer_envelope"))
    for p in catalogue().values():
        bb = p.shape().val().BoundingBox()
        dims = sorted([bb.xlen, bb.ylen, bb.zlen])
        if p.material in ("al6061_t6",):
            assert dims[2] <= mill[1] and dims[1] <= mill[0], (p.part_no, dims)
        if p.printed:
            assert all(d <= e for d, e in zip(dims, printer)), (p.part_no, dims)


def test_dock_faces_alternate_and_secondary_pins_mirror():
    assert [is_probe_face(i) for i in range(6)] == [True, False] * 3
    for d in range(6):
        assert is_probe_face(d) != is_probe_face((d + 3) % 6)
    # probe secondary at +t meets receptacle hole at -t of the neighbour (t flips across a joint)
    assert dock.SEC_T > 0
    assert dock.MOUTH_R - dock.PIN_R == pytest.approx(mm("docking.capture_radius"))
    # when the dowel tip reaches its mouth, the primary pin has already centred the faces:
    # residual lateral error in the primary cone + 5 deg roll error at the dowel radius must lie
    # inside the dowel's capture radius
    depth_at_dowel_entry = dock.PROTRUDE - dock.SEC_P
    residual = max(0.0, dock.CONE_DEPTH - depth_at_dowel_entry) * math.tan(dock.HALF_ANGLE)
    roll = dock.SEC_T * math.sin(math.radians(5.0))
    assert residual + roll < dock.SEC_MOUTH - dock.SEC_D / 2
    # the latch notch lies in the bolt plane when the faces are dock_gap apart
    assert dock.PIN_TIP_DEPTH < dock.BORE_DEPTH


def test_propeller_handedness_follows_spin_pattern():
    props = {i.name: i.part.part_no for i in module() if i.name.startswith("propeller_")}
    for k in range(6):
        assert props[f"propeller_{k}"] == ("HX-BY-11" if spin(k) > 0 else "HX-BY-12")


@pytest.mark.slow
def test_no_interference_between_parts():
    from interference import check
    assert check() == []
