"""The CI freshness check of the generated CAD files (check_generated.py) and the rounding rule."""
from check_generated import same
from rounding import canonical, q


def test_identical_text_passes():
    assert same('{"a": 1.25}\n', '{"a": 1.25}\n') == []


def test_one_unit_of_the_last_digit_passes():
    assert same('"mass_kg": 0.11016,', '"mass_kg": 0.11017,') == []
    assert same('"i": 4.2e-05', '"i": 4.3e-05') == []


def test_a_real_change_fails():
    assert same('"mass_kg": 0.11016,', '"mass_kg": 0.11018,')
    assert same('"mass_kg": 3.4294', '"mass_kg": 3.9264')
    assert same('"part": "HX-AL-08"', '"part": "HX-AL-09"')
    assert same('"count": 6,', '"count": 7,')  # integers exactly
    assert same("a\nb\n", "a\n")


def test_rounding_has_no_negative_zero_and_is_exact():
    assert str(q(-1e-9, 1e-6)) == "0.0"
    assert q(0.123456789, 1e-5) == 0.12346
    assert q(2.5e-5, 1e-5) == 2e-05  # half to even
    assert str(canonical({"x": [-0.0, 1.0]})["x"][0]) == "0.0"
