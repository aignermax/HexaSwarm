"""Are the committed CAD outputs current? Run after build_all.py (CI job `cad`).

Compares the rebuilt files in engineering/generated and engineering/manufacturing/bom.csv
with the committed versions (git HEAD). Keys, strings, structure and every integer must be
identical. A CAD value may move by one step of the quantum its generator rounds it to
(rounding.q; QUANTA below): OpenCascade on another platform can move a value that sits on a
rounding boundary by one step. The tolerance is the field's quantum, not the last written
digit (8.0 is written for a value rounded to 0.01, so 8.09 must fail). Fields without a
quantum (results.json, propulsion.json, text) must match exactly. Any added, removed or
renamed file fails.

    python engineering/cad/check_generated.py
"""
from __future__ import annotations

import csv
import io
import json
import re
import subprocess
import sys
from decimal import Decimal
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
PATHS = ("engineering/generated", "engineering/manufacturing/bom.csv")
NUMBER = re.compile(r"-?\d+(?:\.\d+)?(?:[eE][-+]?\d+)?")

# (file, field path pattern with * as wildcard, quantum): the rounding steps of the CAD generators
# (mass_properties.py, rotor_mount.py, dock_geometry.py, bom.py); paths as fields() writes them.
QUANTA = [
    ("module_mass_properties.json", "mass_kg", "1e-4"),
    ("module_mass_properties.json", "parts[].mass_kg", "1e-5"),
    ("module_mass_properties.json", "com_m[]", "1e-5"),
    ("module_mass_properties.json", "inertia_kgm2[][]", "1e-6"),
    ("rotor_mounts.json", "rotors[].*[]", "1e-6"),
    ("rotor_mounts.json", "*_mm*", "0.01"),
    ("dock_geometry.json", "*_m", "1e-6"),
    ("dock_geometry.json", "*_m[]*", "1e-6"),
    ("dock_geometry.json", "faces[].*[]", "1e-6"),
    ("bom.csv", "mass g (each)", "0.1"),
]


def git(*args) -> str:
    return subprocess.run(["git", *args], cwd=REPO, check=True, capture_output=True,
                          text=True, encoding="utf-8").stdout


def quantum(name: str, path: str) -> Decimal:
    """Rounding step of a field; 0 (exact) when its generator does not round it."""
    for f, pattern, qu in QUANTA:
        if f == name and re.fullmatch(re.escape(pattern).replace(r"\*", ".*"), path):
            return Decimal(qu)
    return Decimal(0)


class _Num(str):
    """A JSON number kept as its literal, so numbers and strings stay apart."""


def fields(name: str, text: str):
    """(skeleton, [(field path, number literal)]) of a JSON or CSV file. The skeleton is the
    file with every number replaced by '#'; it must match exactly."""
    nums: list[tuple[str, str]] = []
    if name.endswith(".json"):
        def walk(v, path):
            if isinstance(v, dict):
                return {k: walk(x, f"{path}.{k}" if path else k) for k, x in v.items()}
            if isinstance(v, list):
                return [walk(x, path + "[]") for x in v]
            if isinstance(v, _Num):
                nums.append((path, str(v)))
                return "#"
            return v
        return walk(json.loads(text, parse_float=_Num, parse_int=_Num), ""), nums
    rows = list(csv.reader(io.StringIO(text)))
    head = next((r for r in rows if len(r) > 1), [])
    skel = []
    for r in rows:
        out = []
        for i, c in enumerate(r):
            if r is not head and NUMBER.fullmatch(c):
                nums.append((head[i] if i < len(head) else "", c))
                out.append("#")
            else:
                out.append(c)
        skel.append(out)
    return skel, nums


def same(committed: str, fresh: str, name: str) -> list[str]:
    """Differences between two versions of a generated file (see the module docstring)."""
    if committed == fresh:
        return []
    if not name.endswith((".json", ".csv")):
        return ["text differs"]
    try:
        (sa, na), (sb, nb) = fields(name, committed), fields(name, fresh)
    except ValueError as e:
        return [f"unreadable: {e}"]
    if sa != sb or len(na) != len(nb):
        return ["keys, strings or structure differ (not only numbers)"]
    problems = []
    for (path, xa), (_, xb) in zip(na, nb):
        if xa == xb:
            continue
        if not any(ch in xa + xb for ch in ".eE"):
            problems.append(f"{path}: {xa} -> {xb} (integer)")
            continue
        tol = quantum(name, path)
        if abs(Decimal(xa) - Decimal(xb)) > tol:
            problems.append(f"{path}: {xa} -> {xb} (more than {tol or 'exact'})")
    return problems


def main() -> int:
    changed = git("status", "--porcelain", "--untracked-files=all", "--", *PATHS).splitlines()
    failures = []
    for line in changed:
        status, path = line[:2], line[3:].strip().strip('"')
        if status.strip() != "M":
            failures.append(f"{path}: {status.strip()} (added, removed or untracked: commit it)")
            continue
        committed = git("show", f"HEAD:{path}")
        fresh = (REPO / path).read_text(encoding="utf-8")
        problems = same(committed, fresh, Path(path).name)
        failures += [f"{path}: {p}" for p in problems]
        if not problems:
            print(f"{path}: differs only by one rounding step of its fields (accepted)")
    if failures:
        print("Generated CAD files are not current. Rebuild with engineering/cad/build_all.py "
              "and commit:", file=sys.stderr)
        print("\n".join(failures), file=sys.stderr)
        return 1
    print("generated CAD files are current")
    return 0


if __name__ == "__main__":
    sys.exit(main())
