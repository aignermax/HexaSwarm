"""The battery bay holds the battery.parallel pack without rattling (calculated on the model)."""
import pytest

from assembly import catalogue
from params import mm, val
from parts import core


def _bb(pn):
    return catalogue()[pn].shape().val().BoundingBox()


def test_pack_size_follows_the_yaml():
    bx, by, bz = core.battery_envelope()
    d, w = mm("cad.battery_cad.cell_diameter"), mm("cad.battery_cad.holder_wall")
    assert bx == pytest.approx(val("battery.series") * d + 2 * w)
    assert bz == pytest.approx(val("battery.parallel") * d + 2 * w)


def test_pack_is_held_down_by_preloaded_foam():
    hd = core.pack_hold_down()
    assert hd["gap"] > 0, "pack does not fit under the hatch ribs"
    assert hd["foam"] == pytest.approx(mm("cad.core.hold_down_foam_compressed"))
    assert hd["squeeze"] == pytest.approx(1.0)  # 3 mm free pad at 2 mm
    pads, pack, hatch = _bb("HX-BY-28"), _bb("HX-BY-20"), _bb("HX-PR-05")
    assert pads.zmin == pytest.approx(pack.zmax, abs=1e-3)
    if hd["post"] > 0:  # the posts end on the pads
        assert hatch.zmin == pytest.approx(pads.zmax, abs=1e-3)


def test_tray_rim_locates_the_pack_with_a_small_clearance():
    pack, tray = _bb("HX-BY-20"), _bb("HX-PR-04")
    clr = mm("cad.core.tray_rim_clearance")
    for lo, hi, plo, phi in ((tray.xmin, tray.xmax, pack.xmin, pack.xmax),
                             (tray.ymin, tray.ymax, pack.ymin, pack.ymax)):
        assert (plo - (lo + 1.0)) == pytest.approx(clr, abs=1e-3)
        assert ((hi - 1.0) - phi) == pytest.approx(clr, abs=1e-3)
    assert 6 * 0.2 <= 2 * clr  # 6 cells of 21.7 mm max (assumed) still fit along x
