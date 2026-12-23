"""Compact a scenario recording (JSON lines from `hexa-scenarios --out DIR`) into a replay file
for the browser viewer (`visualization/index.html`).

    python visualization/export_replay.py OUT_DIR S09 [S12 ...] [--rate 15] [--dest visualization/replays]

The replay is one JSON object: the header, string tables and frames as arrays of integers.
Positions are in mm and quaternions are scaled by 1e4. Thrust per rotor is in 0.1 N, energy
in per mille and link force in 0.1 N. The scenario's criteria, all of them *simulated*, come
along for the viewer's panel. Rotor axes are not in the recording; they are computed from
`geometry.rotor_cant` in hx500.yaml.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
DOCK_STATES: list[str] = []


def rotor_axes(n: int) -> list[list[float]]:
    p = yaml.safe_load((ROOT / "engineering/parameters/hx500.yaml").read_text(encoding="utf-8"))
    cant = (p["geometry"].get("rotor_cant", {}).get("value") or []) + [0] * n
    out = []
    for i in range(n):
        a, c = math.radians(30 + 60 * i), math.radians(cant[i])
        out.append([round(-math.sin(a) * math.sin(c), 5), round(math.cos(a) * math.sin(c), 5), round(math.cos(c), 5)])
    return out


def rotor_spins(n: int) -> list[int]:
    """Spin of each rotor, +1 counter-clockwise seen from above (geometry.rotor_spin_pattern)."""
    p = yaml.safe_load((ROOT / "engineering/parameters/hx500.yaml").read_text(encoding="utf-8"))
    return [int(x) for x in (p["geometry"]["rotor_spin_pattern"]["value"] + [1] * n)[:n]]


def index(table: list[str], s: str) -> int:
    if s not in table:
        table.append(s)
    return table.index(s)


def export(out_dir: Path, sid: str, rate: float) -> dict:
    lines = (out_dir / "recordings" / f"{sid}.jsonl").read_text(encoding="utf-8").splitlines()
    head = json.loads(lines[0])
    result = json.loads((out_dir / "results" / f"{sid}.json").read_text(encoding="utf-8"))
    tasks: list[str] = []
    roles: list[str] = []
    frames = []
    next_t = -1.0
    for line in lines[1:]:
        f = json.loads(line)
        if f["t"] + 1e-9 < next_t and not f["events"]:
            continue
        next_t = f["t"] + 1.0 / rate
        mods = []
        for m in f["modules"]:
            mask = sum(1 << i for i, x in enumerate(m["failed"]) if x)
            mods.append([m["id"], *[round(v * 1000) for v in m["p"]], *[round(v * 10000) for v in m["q"]],
                         *[round(t * 10) for t in m["thrust"]], mask, round(m["energy"] * 1000),
                         index(roles, m["role"]), index(tasks, m["task"])])
        links = [[l["probe"], l["face"], l["receptacle"], 2 if l["broken"] else (1 if l["latched"] else 0), round(l["force"] * 10)]
                 for l in f["links"]]
        v = f.get("vehicle")
        veh = [*[round(x * 1000) for x in v["p"]], *[round(x * 10000) for x in v["q"]], round(v["speed"] * 100)] if v else 0
        frames.append([round(f["t"], 3), mods, links, veh, f["events"], [[round(x * 1000) for x in b] for b in f.get("payloads", [])]])
    return {
        "v": 1,
        "id": sid,
        "title": result["title"],
        "description": result["description"],
        "seed": head["seed"],
        "passed": result["passed"],
        "criteria": [{"name": c["name"], "req": c["verifies"], "passed": c["passed"], "detail": c["detail"]} for c in result["criteria"]],
        "ftf": head["flat_to_flat"],
        "bh": head["body_height"],
        "rotors": head["rotor_positions"],
        "axes": rotor_axes(len(head["rotor_positions"])),
        "spins": rotor_spins(len(head["rotor_positions"])),
        "rd": head["rotor_diameter"],
        "vehicle": head["vehicle"],
        "statics": head["statics"],
        "roles": roles,
        "tasks": tasks,
        "frames": frames,
    }


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("out_dir", type=Path)
    ap.add_argument("ids", nargs="+")
    ap.add_argument("--rate", type=float, default=15.0)
    ap.add_argument("--dest", type=Path, default=ROOT / "visualization" / "replays")
    a = ap.parse_args()
    a.dest.mkdir(parents=True, exist_ok=True)
    index_file = a.dest / "index.json"
    known = json.loads(index_file.read_text(encoding="utf-8")) if index_file.exists() else []
    for sid in a.ids:
        r = export(a.out_dir, sid, a.rate)
        path = a.dest / f"{sid}.json"
        path.write_text(json.dumps(r, separators=(",", ":")), encoding="utf-8")
        known = [k for k in known if k["id"] != sid] + [{"id": sid, "title": r["title"], "file": path.name, "passed": r["passed"]}]
        print(f"{sid}: {len(r['frames'])} frames, {path.stat().st_size / 1e6:.1f} MB")
    known.sort(key=lambda k: k["id"])
    index_file.write_text(json.dumps(known, indent=1) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
