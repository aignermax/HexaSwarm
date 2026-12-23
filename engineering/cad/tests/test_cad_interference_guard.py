"""The interference fallback must catch overlaps that the OCC boolean misses."""
import cadquery as cq

import interference as I
from common import box


def test_fallback_detects_overlap_when_boolean_returns_empty(monkeypatch):
    a = box(0, 10, 0, 10, 0, 10).val()
    b = box(9, 20, 0, 10, 0, 10).val()          # 1 mm overlap
    monkeypatch.setattr(cq.Shape, "intersect", lambda self, *o: cq.Compound.makeCompound([]))
    assert I.overlap(a, b) < 0


def test_touching_parts_are_not_reported():
    a = box(0, 10, 0, 10, 0, 10).val()
    b = box(10, 20, 0, 10, 0, 10).val()         # face contact only
    assert I.overlap(a, b) == 0.0
