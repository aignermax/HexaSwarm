"""The committed simulation data file has the stable keys and is not stale."""

import json
from pathlib import Path

import pytest

from hexaswarm_eng.params import load
from hexaswarm_eng.reports import electrical, propulsion

GEN = Path(__file__).resolve().parents[1] / "generated" / "propulsion.json"

REQUIRED = {
    "rotor": {"diameter_m", "thrust_max_N", "thrust_max_range_N", "yaw_torque_per_thrust_m", "time_constant_s", "figure_of_merit"},
    "power_model": {"description", "air_density", "disk_area_m2", "deck_loss_factor", "motor_efficiency", "esc_efficiency"},
    "battery": {"series", "parallel", "capacity_Ah", "energy_Wh", "usable_Wh", "reserve_Wh", "internal_resistance_ohm", "voltage_full_V", "voltage_empty_V"},
}


def test_required_keys_present():
    data = json.loads(GEN.read_text(encoding="utf-8"))
    for section, keys in REQUIRED.items():
        assert keys <= set(data[section]), f"missing keys in {section}: {keys - set(data[section])}"


def test_generated_file_matches_parameters(monkeypatch):
    """Regenerate in memory (figures disabled) and compare: fails if hx500.yaml changed without running generate.py."""
    monkeypatch.setattr(propulsion, "_figures", lambda *a, **k: [])
    monkeypatch.setattr(electrical, "_figures", lambda *a, **k: [])
    p = load()
    fresh = propulsion.propulsion_json(p, propulsion.build(p), electrical.build(p))
    data = json.loads(GEN.read_text(encoding="utf-8"))
    for section in ("rotor", "power_model", "battery", "module"):
        for key, val in fresh[section].items():
            if isinstance(val, (int, float)):
                assert data[section][key] == pytest.approx(val, rel=1e-9), f"{section}.{key} stale: run engineering/generate.py"
