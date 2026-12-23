"""Mass budget and exported files (run engineering/cad/build_all.py first for the file checks)."""
import json

import cadquery as cq
import pytest

from assembly import catalogue
from exports import OUT, slug
from mass_properties import OUT as MASS_JSON
from mass_properties import compute
from params import REPO, val


@pytest.mark.xfail(strict=True, reason=(
    "REQ-PROP-002 open: the 6S3P module is 4.03 kg from the CAD against the 3.70 kg budget "
    "for T/W 2 (calculated); decision 2026-12-23 keeps 6S3P, module_design.md section 6. "
    "strict: passes again only once the mass is back under the budget, then drop the marker."))
def test_module_mass_within_budget():
    m, _, _, _ = compute()
    assert m <= val("cad.mass_budget"), m


def test_module_mass_properties():
    m, com, inertia, _ = compute()
    assert m == pytest.approx(4.03, abs=0.01)  # the documented open gap (module_design.md section 6)
    assert abs(com[0]) < 0.01 and abs(com[1]) < 0.01  # near the hex centre
    # inertia: symmetric, positive definite, near-axisymmetric about z
    import numpy as np
    assert np.allclose(inertia, inertia.T)
    assert np.all(np.linalg.eigvalsh(inertia) > 0)
    assert inertia[2, 2] > inertia[0, 0]


def test_mass_json_schema():
    if not MASS_JSON.exists():
        pytest.skip("run build_all.py")
    d = json.loads(MASS_JSON.read_text())
    for k in ("source", "mass_kg", "com_m", "inertia_kgm2", "parts"):
        assert k in d
    assert len(d["inertia_kgm2"]) == 3 and len(d["com_m"]) == 3
    assert sum(p["mass_kg"] * p["count"] for p in d["parts"]) == pytest.approx(d["mass_kg"], rel=1e-3)


def test_dock_json():
    f = REPO / "engineering" / "generated" / "dock_geometry.json"
    if not f.exists():
        pytest.skip("run build_all.py")
    d = json.loads(f.read_text())
    assert d["capture_radius_m"] == pytest.approx(val("docking.capture_radius"))
    assert [x["kind"] for x in d["faces"]] == ["probe", "receptacle"] * 3


@pytest.mark.parametrize("part_no", ["HX-PR-01", "HX-AL-01", "HX-AL-03", "HX-AL-05", "HX-AL-07", "HX-PR-09", "HX-ST-01"])
def test_step_files_reimport(part_no):
    p = catalogue()[part_no]
    f = OUT / "step" / f"{slug(p)}.step"
    if not f.exists():
        pytest.skip("run build_all.py")
    s = cq.importers.importStep(str(f)).val()
    assert s.isValid()
    assert s.Volume() == pytest.approx(p.shape().val().Volume(), rel=1e-4)


def test_assembly_step_and_glb_exist():
    for f in ("hx500_module.step", "hx500_platform_7.step", "hx500_module.glb"):
        if not (OUT / f).exists():
            pytest.skip("run build_all.py")
        assert (OUT / f).stat().st_size < 20e6


def test_glb_metres_and_triangle_budget():
    f = OUT / "hx500_module.glb"
    if not f.exists():
        pytest.skip("run build_all.py")
    import trimesh
    s = trimesh.load(f)
    lo, hi = s.bounds
    assert hi[2] == pytest.approx(val("geometry.body_height") / 2, abs=1e-3)
    assert sum(len(g.faces) for g in s.dump()) < 300_000


def test_mass_budget_matches_propulsion_analysis():
    """cad.mass_budget is T/W = 2 with the analysis' maximum rotor thrust (REQ-PROP-002)."""
    f = REPO / "engineering" / "generated" / "propulsion.json"
    t_max = json.loads(f.read_text())["rotor"]["thrust_max_N"]
    rotors = int(val("geometry.rotor_count"))
    assert val("cad.mass_budget") == pytest.approx(rotors * t_max / (2 * 9.80665), rel=0.01)
