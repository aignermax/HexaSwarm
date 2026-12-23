"""Are the committed CAD outputs current? Run after build_all.py (CI job `cad`).

Compares the rebuilt files in engineering/generated and engineering/manufacturing/bom.csv
with the committed versions (git HEAD). Text must be identical, except that a number may
differ by one unit of its last committed digit: every value is rounded to a fixed quantum
(rounding.py), and OpenCascade on another platform can move a value that sits on a rounding
boundary by one step. Anything more, and any added, removed or renamed file, fails.

    python engineering/cad/check_generated.py
"""
from __future__ import annotations

import re
import subprocess
import sys
from decimal import Decimal
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
PATHS = ("engineering/generated", "engineering/manufacturing/bom.csv")
# a number on its own (not part of a name such as HX-AL-09); integers must match exactly
NUMBER = re.compile(r"(?<![\w.\-])-?\d+(?:\.\d+)?(?:[eE][-+]?\d+)?(?![\w.])")


def git(*args) -> str:
    return subprocess.run(["git", *args], cwd=REPO, check=True, capture_output=True,
                          text=True, encoding="utf-8").stdout


def _ulp(literal: str) -> Decimal:
    """One unit of the last digit of a number literal, e.g. '0.11016' -> 0.00001."""
    return Decimal(1).scaleb(Decimal(literal).as_tuple().exponent)


def same(committed: str, fresh: str) -> list[str]:
    """Differences between two versions of a text file, numbers compared to one last digit."""
    problems = []
    a, b = committed.splitlines(), fresh.splitlines()
    if len(a) != len(b):
        return [f"line count {len(a)} -> {len(b)}"]
    for n, (la, lb) in enumerate(zip(a, b), 1):
        if la == lb:
            continue
        if NUMBER.sub("#", la) != NUMBER.sub("#", lb):
            problems.append(f"line {n}: {la.strip()!r} -> {lb.strip()!r}")
            continue
        for xa, xb in zip(NUMBER.findall(la), NUMBER.findall(lb)):
            if xa == xb:
                continue
            if not any(ch in xa + xb for ch in ".eE"):
                problems.append(f"line {n}: {xa} -> {xb} (integer)")
                continue
            tol = max(_ulp(xa), _ulp(xb))
            if abs(Decimal(xa) - Decimal(xb)) > tol:
                problems.append(f"line {n}: {xa} -> {xb} (more than {tol})")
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
        for p in same(committed, fresh):
            failures.append(f"{path}: {p}")
        if not same(committed, fresh):
            print(f"{path}: differs only within the last digit of its numbers (accepted)")
    if failures:
        print("Generated CAD files are not current. Rebuild with engineering/cad/build_all.py "
              "and commit:", file=sys.stderr)
        print("\n".join(failures), file=sys.stderr)
        return 1
    print("generated CAD files are current")
    return 0


if __name__ == "__main__":
    sys.exit(main())
