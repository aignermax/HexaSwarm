"""The website's 3D model: one mesh per part (named by part number), one node per instance,
small enough for the web, and the same size as the CAD assembly within 1 mm."""
from __future__ import annotations

import pytest

cq = pytest.importorskip("cadquery")
trimesh = pytest.importorskip("trimesh")

import build  # noqa: E402

MAX_BYTES = 5_000_000
TOL_M = 1e-3


@pytest.fixture(scope="module")
def glb(tmp_path_factory):
    path = tmp_path_factory.mktemp("site") / "hx500_module.glb"
    build.export_glb(path)
    return path


@pytest.fixture(scope="module")
def visual():
    import sys
    sys.path.insert(0, str(build.ROOT / "engineering" / "cad"))
    from assembly import module
    return [i for i in module() if i.part.visual]


def test_glb_exists_and_is_small(glb):
    assert glb.exists()
    assert 0 < glb.stat().st_size < MAX_BYTES


def test_one_mesh_per_part_named_by_part_number(glb, visual):
    scene = trimesh.load(glb, force="scene")
    assert set(scene.geometry) == {i.part.part_no for i in visual}
    nodes = {n for n in scene.graph.nodes_geometry}
    assert nodes == {build.node_name(i) for i in visual}
    for n in nodes:
        assert scene.graph[n][1] == n.split(":")[0], n


def test_bounding_box_matches_cad(glb, visual):
    shapes = [i.part.shape().val().moved(i.location()) for i in visual]
    bb = cq.Compound.makeCompound(shapes).BoundingBox()
    cad = [[bb.xmin / 1e3, bb.ymin / 1e3, bb.zmin / 1e3], [bb.xmax / 1e3, bb.ymax / 1e3, bb.zmax / 1e3]]
    got = trimesh.load(glb, force="scene").bounds
    for k in range(2):
        for j in range(3):
            assert abs(got[k][j] - cad[k][j]) < TOL_M, (k, j, got[k][j], cad[k][j])


def test_page_data_covers_every_node(visual):
    data = build.parts_data()
    assert set(data["nodes"]) == {build.node_name(i) for i in visual}
    for pn, p in data["parts"].items():
        assert p["class"] in ("CNC aluminium", "CNC stainless steel", "3D print (FDM)", "cut from sheet", "purchased"), pn
        assert p["unit_eur"]["label"] == "assumed" and p["unit_eur"]["v"] is not None, pn


def test_rotor_axis_arrows_follow_the_cants_in_hx500_yaml():
    """axis_i = (-sin a sin c, cos a sin c, cos c), a = 30 + 60 i deg, c = geometry.rotor_cant[i]."""
    import math

    import yaml

    cants = yaml.safe_load((build.ROOT / "engineering/parameters/hx500.yaml").read_text(encoding="utf-8"))["geometry"]["rotor_cant"]["value"]
    rotors = build.parts_data()["rotors"]
    assert [r["rotor"] for r in rotors] == list(range(6))
    for r in rotors:
        a, c = math.radians(30 + 60 * r["rotor"]), math.radians(cants[r["rotor"]])
        want = (-math.sin(a) * math.sin(c), math.cos(a) * math.sin(c), math.cos(c))
        assert r["cant_deg"] == pytest.approx(cants[r["rotor"]])
        assert r["axis"] == pytest.approx(want, abs=1e-5), r
