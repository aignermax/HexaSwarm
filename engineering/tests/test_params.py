"""Parameter loader."""

import numbers

from hexaswarm_eng.params import load

KINDS = {"documented", "assumed", "derived", "decision"}


def _entries(node, path=""):
    if isinstance(node, dict):
        if "value" in node:
            yield path, node
        for k, v in node.items():
            yield from _entries(v, f"{path}.{k}" if path else k)


def test_exponent_without_sign_is_a_number():
    p = load()
    assert p("docking.stiffness_translational") == 2.0e4
    assert p.material("al6061_t6")["youngs_modulus"] == 68.9e9


def test_every_value_has_a_kind():
    p = load()
    for path, node in _entries(p._tree):
        assert node.get("kind") in KINDS, f"{path} has kind {node.get('kind')!r}"


def test_numeric_values_inside_their_range():
    p = load()
    for path, node in _entries(p._tree):
        rng, val = node.get("range"), node["value"]
        if rng is not None and isinstance(val, numbers.Number):
            assert rng[0] <= val <= rng[1], path
