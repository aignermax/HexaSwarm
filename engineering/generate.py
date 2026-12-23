"""Regenerate all engineering results, figures and the simulation data file.

    .venv/Scripts/python engineering/generate.py            # everything
    .venv/Scripts/python engineering/generate.py --quick    # skip the slow full-scale sweep

Outputs
    engineering/generated/propulsion.json   stable-key data for the simulation (hexa-sim)
    engineering/generated/results.json      every number quoted in the reports
    documentation/figures/*.png             report charts
All values are calculated from engineering/parameters/hx500.yaml; nothing is measured.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path
from typing import Any

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from hexaswarm_eng.params import load  # noqa: E402
from hexaswarm_eng.reports import control, electrical, fullscale, geometry, propulsion, safety, structure  # noqa: E402

OUT = HERE / "generated"


def _clean(obj: Any) -> Any:
    """JSON-safe copy: numpy scalars to float, non-finite to None, arrays to lists."""
    if isinstance(obj, dict):
        return {str(k): _clean(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [_clean(v) for v in obj]
    if isinstance(obj, np.ndarray):
        return _clean(obj.tolist())
    if isinstance(obj, (np.floating, float)):
        f = float(obj)
        return f if math.isfinite(f) else None
    if isinstance(obj, (np.integer,)):
        return int(obj)
    if isinstance(obj, (np.bool_,)):
        return bool(obj)
    return obj


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--quick", action="store_true", help="skip the full-scale sweep")
    args = ap.parse_args(argv)
    p = load()
    OUT.mkdir(exist_ok=True)
    results: dict[str, Any] = {}
    print("propulsion ...", flush=True)
    results["propulsion"] = propulsion.build(p)
    print("electrical ...", flush=True)
    results["electrical"] = electrical.build(p)
    print("structure ...", flush=True)
    results["structure"] = structure.build(p)
    print("geometry ...", flush=True)
    results["geometry"] = geometry.build(p)
    print("control ...", flush=True)
    results["control"] = control.build(p, results["propulsion"])
    print("safety ...", flush=True)
    results["safety"] = safety.build(p)
    if not args.quick:
        print("full scale ...", flush=True)
        results["fullscale"] = fullscale.build(p)
    prop_json = propulsion.propulsion_json(p, results["propulsion"], results["electrical"])
    (OUT / "propulsion.json").write_text(json.dumps(_clean(prop_json), indent=2) + "\n", encoding="utf-8")
    old = {}
    res_file = OUT / "results.json"
    if args.quick and res_file.exists():
        old = json.loads(res_file.read_text(encoding="utf-8"))
        results.setdefault("fullscale", old.get("fullscale"))
    res_file.write_text(json.dumps(_clean(results), indent=1) + "\n", encoding="utf-8")
    print(f"wrote {OUT / 'propulsion.json'} and {res_file}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
