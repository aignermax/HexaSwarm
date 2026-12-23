"""Claims of engineering/manufacturing/manufacturing.md checked against the model:
stock and envelopes, setup counts, and cutting tools (manufacturing_data.py)."""
import re

import pytest
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib

import manufacturing_data as MD
from assembly import catalogue
from params import REPO

DOC = (REPO / "engineering" / "manufacturing" / "manufacturing.md").read_text(encoding="utf-8")


def _dims(pn):
    """Exact envelope: BoundingBox() uses the triangulation once a shape is meshed (e.g. by
    the output tests) and then overshoots by up to 0.2 mm."""
    box = Bnd_Box()
    BRepBndLib.AddOptimal_s(catalogue()[pn].shape().val().wrapped, box, False, False)
    x0, y0, z0, x1, y1, z1 = box.Get()
    return sorted([x1 - x0, y1 - y0, z1 - z0])


def _numbers(text):
    return [float(x) for x in re.findall(r"\d+(?:\.\d+)?", text.replace("Ø", ""))]


def _stock_row(pn):
    for line in DOC.splitlines():
        if line.startswith(f"| {pn} "):
            return [c.strip() for c in line.strip("|").split("|")]
    raise AssertionError(f"{pn} missing from the stock table of manufacturing.md")


@pytest.mark.parametrize("pn", sorted(MD.STOCK))
def test_envelope_fits_the_stated_stock(pn):
    stock, _, _ = MD.STOCK[pn]
    dims = _dims(pn)
    assert all(d <= s + 1e-6 for d, s in zip(dims, sorted(stock))), (pn, dims, stock)


@pytest.mark.parametrize("pn", sorted(MD.STOCK))
def test_stock_table_in_the_doc_matches_the_model(pn):
    _, envelope, stock = _stock_row(pn)
    doc_env = sorted(_numbers(envelope)[:3]) if "Ø" not in envelope else None
    if doc_env:
        assert doc_env == pytest.approx(_dims(pn), abs=0.15), (pn, doc_env, _dims(pn))
    assert MD.STOCK[pn][1] in stock, (pn, stock)


@pytest.mark.parametrize("pn", sorted(MD.STOCK))
def test_setup_count_matches_doc_and_catalogue(pn):
    n = MD.STOCK[pn][2]
    word = "setup" if n == 1 else "setups"
    assert f"{n} {word}" in catalogue()[pn].process, (pn, catalogue()[pn].process)
    heading = re.search(rf"\*\*[^*]*{pn}[^*]*, (\d+) setups?\.?\*\*", DOC)
    assert heading, f"no CAM heading with a setup count for {pn}"
    assert int(heading.group(1)) == n, (pn, heading.group(0))


@pytest.mark.parametrize("pn,feature", [(pn, f) for pn, fs in MD.FEATURES.items() for f in fs],
                         ids=lambda x: x if isinstance(x, str) else x[0])
def test_milled_features_fit_their_tools(pn, feature):
    name, width, depth, tool, d, exception = feature
    assert d <= width + 1e-6, (pn, name, d, width)
    if tool == "end mill" and depth > MD.REACH_LIMIT * d:
        assert exception, f"{pn} {name}: {depth:.1f} deep with Ø{d} is {depth / d:.1f} x D"
        assert exception.split(";")[0].strip() in DOC, f"exception of {pn} {name} not stated in the doc"
