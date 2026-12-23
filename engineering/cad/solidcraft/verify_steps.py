"""Cross-check: import every exported STEP in SolidCraft and compare its measured volume,
centre of mass and body count with the CadQuery model. This checks the STEP export and
re-import path; whether SolidCraft uses a different geometry kernel is not documented.

    .venv/Scripts/python engineering/cad/solidcraft/verify_steps.py
"""
from __future__ import annotations

import json
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE))

from assembly import MATERIALS, catalogue, module  # noqa: E402
from exports import OUT, slug  # noqa: E402
from mass_properties import part_props  # noqa: E402
from sc_client import cli_path  # noqa: E402

REPORT = OUT / "solidcraft" / "step_verification.json"


def sc_eval(step: Path) -> dict:
    with tempfile.TemporaryDirectory() as td:
        js = Path(td) / "eval.json"
        r = subprocess.run([str(cli_path()), "eval", str(step), "--json-out", str(js), "--quiet"],
                           capture_output=True, text=True, timeout=600)
        if not js.exists():
            return {"error": (r.stderr or r.stdout)[-500:]}
        return json.loads(js.read_text(encoding="utf-8"))


def main():
    rows = []
    for p in catalogue().values():
        f = OUT / "step" / f"{slug(p)}.step"
        if not f.exists():
            continue
        m_cq, com_cq, _, v_cq = part_props(p)
        d = sc_eval(f)
        if "error" in d:
            rows.append({"part": p.part_no, "error": d["error"]})
            continue
        b = d["bodies"]
        v_sc = sum(x["volume_mm3"] for x in b) * 1e-9
        com_sc = [c * 1e-3 for c in b[0]["center_of_mass"]] if len(b) == 1 else None
        rho = MATERIALS[p.material][0]
        rows.append({
            "part": p.part_no, "bodies": len(b), "closed": all(x["closed"] for x in b),
            "volume_cadquery_cm3": round(v_cq * 1e6, 3), "volume_solidcraft_cm3": round(v_sc * 1e6, 3),
            "volume_rel_diff": round(abs(v_sc - v_cq) / v_cq, 6),
            "mass_cadquery_g": round(m_cq * 1e3, 2), "mass_solidcraft_g": round(v_sc * rho * 1e3, 2),
            "com_diff_mm": None if com_sc is None else round(1e3 * max(abs(a - b) for a, b in zip(com_sc, com_cq)), 4),
        })
    # assembly STEP: body count and total volume against the visual instances
    insts = [i for i in module() if i.part.visual]
    v_inst = sum(part_props(i.part)[3] for i in insts)
    d = sc_eval(OUT / "hx500_module.step")
    asm = {"file": "hx500_module.step"}
    if "error" in d:
        asm["error"] = d["error"]
    else:
        v_sc = sum(x["volume_mm3"] for x in d["bodies"]) * 1e-9
        asm.update({"bodies_solidcraft": len(d["bodies"]), "instances_cadquery": len(insts),
                    "volume_cadquery_cm3": round(v_inst * 1e6, 2), "volume_solidcraft_cm3": round(v_sc * 1e6, 2),
                    "volume_rel_diff": round(abs(v_sc - v_inst) / v_inst, 6)})
    REPORT.parent.mkdir(parents=True, exist_ok=True)
    REPORT.write_text(json.dumps({"solidcraft_cli": str(cli_path().name), "parts": rows, "assembly": asm},
                                 indent=2), encoding="utf-8")
    for r in rows:
        print(r)
    print(asm)
    return rows, asm


if __name__ == "__main__":
    main()
