"""Mass properties of the assembled module -> engineering/generated/module_mass_properties.json.

Modelled parts: CAD volume x material density. Purchased parts: mass from hx500.yaml spread
uniformly over their envelope. Inertia is about the module COM, in the body frame, SI.
"""
from __future__ import annotations

import json
from collections import OrderedDict
from pathlib import Path

import numpy as np
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps

from assembly import MATERIALS, module
from params import REPO
from rounding import canonical, q

OUT = REPO / "engineering" / "generated" / "module_mass_properties.json"


def unit_props(shape):
    """Volume (mm^3), COM (mm), inertia about COM for unit density (mm^5) of a cq shape."""
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape.val().wrapped if hasattr(shape, "val") else shape.wrapped, props)
    v = props.Mass()
    c = props.CentreOfMass()
    m = props.MatrixOfInertia()
    inertia = np.array([[m.Value(i, j) for j in (1, 2, 3)] for i in (1, 2, 3)])
    return v, np.array([c.X(), c.Y(), c.Z()]), inertia


def rotz(ang_deg):
    a = np.radians(ang_deg)
    return np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])


_cache: dict = {}


def part_props(part):
    """(mass kg, com m, inertia about own COM kg m^2) in the part's local frame."""
    if part.part_no not in _cache:
        v, c, i_unit = unit_props(part.shape())
        v_m3 = v * 1e-9
        if part.mass_kg is not None:
            rho = part.mass_kg / v_m3
        else:
            rho = MATERIALS[part.material][0]
        mass = rho * v_m3
        inertia = rho * i_unit * 1e-15  # mm^5 -> m^5
        _cache[part.part_no] = (mass, c * 1e-3, inertia, v_m3)
    return _cache[part.part_no]


def compute(instances=None):
    instances = instances or module()
    total_m, first = 0.0, np.zeros(3)
    rows = []
    for inst in instances:
        m, c, ic, _ = part_props(inst.part)
        r = rotz(inst.angle_deg)
        cw = r @ c + np.array(inst.offset) * 1e-3
        rows.append((inst, m, cw, r @ ic @ r.T))
        total_m += m
        first += m * cw
    com = first / total_m
    inertia = np.zeros((3, 3))
    for _, m, cw, iw in rows:
        d = cw - com
        inertia += iw + m * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
    return total_m, com, inertia, rows


def write(path: Path = OUT):
    total_m, com, inertia, rows = compute()
    parts = OrderedDict()
    for inst, m, _, _ in rows:
        p = inst.part
        key = p.part_no
        if key not in parts:
            parts[key] = {"name": f"{p.part_no} {p.name}", "material": MATERIALS[p.material][2]
                          if p.material != "purchased" else "purchased",
                          "count": 0, "mass_kg": q(m, 1e-5), "process": p.process,
                          "mass_source": "yaml (purchased)" if p.mass_kg is not None else "CAD volume x density"}
        parts[key]["count"] += 1
    data = {
        "source": "engineering/cad/mass_properties.py (CadQuery model engineering/cad/assembly.py)",
        "status": "preliminary, calculated from CAD; not measured",
        "frame": "module body frame: origin hex centre, z=0 mid-height of body, z up, metres",
        "mass_kg": q(total_m, 1e-4),
        "com_m": [q(x, 1e-5) for x in com],
        "inertia_kgm2": [[q(x, 1e-6) for x in row] for row in inertia],
        "parts": list(parts.values()),
    }
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(canonical(data), indent=2) + "\n", encoding="utf-8", newline="\n")
    return data


if __name__ == "__main__":
    d = write()
    print(d["mass_kg"], d["com_m"])
    for p in d["parts"]:
        print(f'{p["name"][:60]:60s} {p["count"]:2d} x {p["mass_kg"]*1000:8.1f} g')
