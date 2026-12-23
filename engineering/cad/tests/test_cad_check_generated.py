"""The CI freshness check of the generated CAD files (check_generated.py) and the rounding rule."""
from check_generated import same
from rounding import canonical, q

M = "module_mass_properties.json"
R = "rotor_mounts.json"
BOM_HEAD = '"# comment"\npart no,name,qty,mass g (each),unit cost EUR\n'


def test_identical_text_passes():
    assert same('{"a": 1.25}\n', '{"a": 1.25}\n', "results.json") == []


def test_one_rounding_step_of_the_field_passes():
    assert same('{"parts": [{"mass_kg": 0.11016}]}', '{"parts": [{"mass_kg": 0.11017}]}', M) == []
    assert same('{"inertia_kgm2": [[4.2e-05]]}', '{"inertia_kgm2": [[4.3e-05]]}', M) == []
    assert same('{"tip_clearance_mm": {"duct_wall_mm": 8.0}}',
                '{"tip_clearance_mm": {"duct_wall_mm": 8.01}}', R) == []
    assert same(BOM_HEAD + "HX-1,a,6,17.8,3.0\n", BOM_HEAD + "HX-1,a,6,17.9,3.0\n", "bom.csv") == []


def test_tolerance_is_the_field_quantum_not_the_last_written_digit():
    # 8.0 is a value rounded to 0.01: the last written digit (0.1) must not set the tolerance
    assert same('{"tip_clearance_mm": {"duct_wall_mm": 8.0}}',
                '{"tip_clearance_mm": {"duct_wall_mm": 8.09}}', R)
    assert same('{"seat": {"tilt_deg": 1.0}}', '{"seat": {"tilt_deg": 1.1}}', R)  # no quantum: exact
    assert same('{"mass_kg": 0.5}', '{"mass_kg": 0.6}', M)
    assert same('{"x": 0.5}', '{"x": 0.50001}', "results.json")  # not rounded: exact


def test_a_real_change_fails():
    assert same('{"parts": [{"mass_kg": 0.11016}]}', '{"parts": [{"mass_kg": 0.11018}]}', M)
    assert same('{"mass_kg": 3.4294}', '{"mass_kg": 3.9264}', M)
    assert same('{"part": "HX-AL-08"}', '{"part": "HX-AL-09"}', M)
    assert same('{"process": "10 mm plate"}', '{"process": "11 mm plate"}', M)
    assert same('{"count": 6}', '{"count": 7}', M)  # integers exactly
    assert same(BOM_HEAD + "HX-1,a,6,17.8,3.0\n", BOM_HEAD + "HX-1,a,6,17.8,3.1\n", "bom.csv")
    assert same(BOM_HEAD + "HX-1,a,6,17.8,3.0\n", BOM_HEAD, "bom.csv")
    assert same("a\nb\n", "a\n", "notes.txt")


def test_rounding_has_no_negative_zero_and_is_exact():
    assert str(q(-1e-9, 1e-6)) == "0.0"
    assert q(0.123456789, 1e-5) == 0.12346
    assert q(2.5e-5, 1e-5) == 2e-05  # half to even
    assert str(canonical({"x": [-0.0, 1.0]})["x"][0]) == "0.0"
