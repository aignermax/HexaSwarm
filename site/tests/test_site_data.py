"""Every number the page shows carries an evidence label, and none claims more than the repo has."""
from __future__ import annotations

import json

import build

ALLOWED = set(build.LABELS)


def walk(x, path=""):
    if isinstance(x, dict):
        if "label" in x and "v" in x:
            yield path, x
        for k, v in x.items():
            yield from walk(v, f"{path}.{k}")


def test_engineering_values_are_labelled():
    eng = build.engineering()
    vals = list(walk(eng))
    assert len(vals) > 40
    for path, v in vals:
        assert v["label"] in ALLOWED, path
        assert v["src"], path


def test_no_value_claims_measured_or_validated():
    assert not {"measured", "validated"} & ALLOWED
    text = json.dumps(build.engineering()) + json.dumps(build.scenarios(set()))
    assert '"measured"' not in text and '"validated"' not in text


def test_scenario_source_lists_s01_to_s20():
    s = build.scenarios({"S09"})
    assert s["label"] == "simulated" and s["seed"] == 1
    assert [x["id"] for x in s["scenarios"]] == [f"S{i:02d}" for i in range(1, 21)]
    assert [x["id"] for x in s["scenarios"] if x["replay"]] == ["S09"]
