"""Every number the page shows carries an evidence label, and none claims more than the repo has."""
from __future__ import annotations

import json
import re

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


def test_every_data_v_path_in_the_page_resolves():
    """Each `data-v` in index.html names a value build.py writes (common.js shows "?" otherwise)."""
    html = (build.SITE / "index.html").read_text(encoding="utf-8")
    paths = set(re.findall(r'data-v="([^"]+)"', html))
    assert len(paths) > 40
    data = {"engineering": build.engineering(build.scenarios(set())), "carry": build.carry_meta()}
    missing = []
    for path in paths:
        node = data
        for key in path.split("."):
            node = node.get(key) if isinstance(node, dict) else None
        if node is None or (isinstance(node, dict) and "v" in node and node["v"] is None):
            missing.append(path)
    assert not missing, missing


def test_values_never_say_measured_or_validated():
    text = json.dumps(build.engineering(build.scenarios(set())))
    assert '"label": "measured"' not in text and '"label": "validated"' not in text


def test_scenario_source_lists_s01_to_s20():
    s = build.scenarios({"S09"})
    assert s["label"] == "simulated" and s["seed"] == 1
    assert [x["id"] for x in s["scenarios"]] == [f"S{i:02d}" for i in range(1, 21)]
    assert [x["id"] for x in s["scenarios"] if x["replay"]] == ["S09"]
