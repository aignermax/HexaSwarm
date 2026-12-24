"""Build the HexaSwarm project website into site/ (data, 3D model, viewer copy).

    .venv/Scripts/python site/build.py                 # everything (needs CadQuery for the GLB)
    .venv/Scripts/python site/build.py --skip-glb      # data and viewer only (no CadQuery)
    .venv/Scripts/python site/build.py --scenarios-from OUT
        # with `cargo run --release -p hexa-scenarios -- all --seed 1 --out OUT`: refresh
        # site/source/scenarios_seed1.json and export a replay of every scenario into site/viewer/

Every number the page shows is written here, with its evidence label, from the committed
engineering outputs (engineering/generated/*.json, engineering/manufacturing/bom.csv), the
engineering model itself (`hexaswarm_eng.feasibility`, called over a grid of vehicle masses)
and the scenario results (site/source/scenarios_seed1.json). The page's JavaScript only looks
values up; it never computes or extrapolates an engineering number.

Outputs (git-ignored, rebuilt by CI): site/data/*.json, site/data/site-data.js (the same data
for file:// use), site/assets/hx500_module.glb (+ .glb.js), site/assets/hexaswarm.mp4 and its poster
(copied from media/), site/viewer/ (copy of
visualization/ with the vendored three.js).
"""
from __future__ import annotations

import argparse
import base64
import csv
import json
import math
import re
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SITE = ROOT / "site"
DATA = SITE / "data"
ASSETS = SITE / "assets"
GEN = ROOT / "engineering" / "generated"
SCEN_SRC = SITE / "source" / "scenarios_seed1.json"
GLB = ASSETS / "hx500_module.glb"
GLB_TOL_MM, GLB_ANG_RAD = 0.4, 0.5   # tessellation: linear and angular deflection
MEDIA = ROOT / "media"
# rendered by site/film/render.mjs, committed in media/; hero-loop: --from 29 --to 39 --query clean
FILM = ("hexaswarm.mp4", "hexaswarm-poster.jpg", "hero-loop.mp4", "hero-loop.jpg")

sys.path.insert(0, str(ROOT / "engineering"))

# Evidence labels used on the page (CLAUDE.md): nothing is measured or validated.
LABELS = {
    "calculated": "worked out with the engineering model from the parameters",
    "simulated": "tested in the physics simulation, not on hardware",
    "assumed": "a value we picked or took from a data sheet",
    "documented": "published data of an existing product or aircraft",
    "decision": "a design choice, not a result",
}


def jload(name: str):
    return json.loads((GEN / name).read_text(encoding="utf-8"))


def V(value, unit: str, label: str, src: str, digits: int | None = None) -> dict:
    """One labelled number."""
    assert label in LABELS, label
    if digits is not None and isinstance(value, float):
        value = round(value, digits)
    return {"v": value, "unit": unit, "label": label, "src": src}


# ----------------------------------------------------------------------------- engineering
def engineering(scen: dict | None = None) -> dict:
    """Labelled numbers of the page; ``scen`` (scenarios()) adds the scenario tally."""
    prop, res = jload("propulsion.json"), jload("results.json")
    dock, mounts, mp = jload("dock_geometry.json"), jload("rotor_mounts.json"), jload("module_mass_properties.json")
    el, ctl, saf, fs = res["electrical"], res["control"]["design"], res["safety"], res["fullscale"]
    P = "engineering/generated/propulsion.json"
    R = "engineering/generated/results.json"
    D = "engineering/generated/dock_geometry.json"
    s09 = json.loads((ROOT / "visualization" / "replays" / "S09.json").read_text(encoding="utf-8"))
    s09_modules = len({m[0] for f in s09["frames"] for m in f[1]})
    bom = bom_rows()
    cost = sum(r["unit_eur"] * r["qty"] for r in bom)
    ref, ref_s, single = fs["today_reference"], fs["today_reference_static"], fs["single_multirotor_reference"]
    ch47 = fs["helicopters"]["ch47f"]
    return {
        "module": {
            "size_m": V(2 * dock["face_apothem_m"], "m", "decision", D, 3),
            "pitch_m": V(dock["module_pitch_m"], "m", "decision", D, 3),
            "mass_kg": V(prop["module"]["mass_kg"], "kg", "calculated", P, 2),
            "cad_mass_kg": V(mp["mass_kg"], "kg", "calculated", "engineering/generated/module_mass_properties.json", 2),
            "rotors": V(6, "", "decision", "engineering/parameters/hx500.yaml"),
            "rotor_diameter_in": V(round(prop["rotor"]["diameter_m"] / 0.0254, 1), "in", "decision", P),
            "hover_power_W": V(prop["module"]["hover_power_W"], "W", "calculated", P, 0),
            "hover_min": V(prop["module"]["endurance_to_reserve_s"] / 60, "min", "calculated", P, 1),
            "hover_eol_min": V(el["endurance_eol_s"] / 60, "min", "calculated", R, 1),
            "thrust_to_weight": V(prop["module"]["thrust_to_weight"], "", "calculated", P, 2),
            "pack": V(f"{prop['battery']['series']}S{prop['battery']['parallel']}P", "", "decision", P),
            "reserve_pct": V(100 * prop["battery"]["reserve_Wh"] / prop["battery"]["usable_Wh"], "%", "decision", P, 0),
            "pack_Wh": V(prop["battery"]["energy_Wh"], "Wh", "calculated", P, 0),
            "downwash_ms": V(saf["downwash"]["free_module"]["wake_velocity"], "m/s", "calculated", R, 0),
            "cost_eur": V(cost, "EUR", "assumed", "engineering/manufacturing/bom.csv (list-price estimate)", -1),
            "bom_lines": V(len(bom), "", "calculated", "engineering/manufacturing/bom.csv"),
        },
        "cant": {
            "deg": V(abs(mounts["seat"]["tilt_deg"]), "°", "decision", "engineering/generated/rotor_mounts.json (ADR-0009)", 0),
            "lateral_N": V(ctl["lateral_authority_N"], "N", "calculated", R, 1),
            "level_thrust_pct": V(100 * ctl["level_thrust_factor"], "%", "calculated", R, 1),
            "tolerated_failures": V(len(ctl["full_control_after_single_failure"]), "of 6", "calculated", R),
        },
        "dock": {
            "capture_mm": V(1000 * dock["capture_radius_m"], "mm", "calculated", D, 0),
            "gap_mm": V(1000 * dock["dock_gap_m"], "mm", "decision", D, 0),
            "pin_mm": V(1000 * dock["pin_diameter_m"], "mm", "decision", D, 0),
        },
        "demo": {
            "s09_modules": V(s09_modules, "", "simulated", "visualization/replays/S09.json (seed 1)"),
            "vehicle_kg": V(2.5, "kg", "assumed", "engineering/parameters/hx500.yaml payload.vehicle_mass"),
            "scenarios_passed": None if scen is None else V(
                sum(x["passed"] for x in scen["scenarios"]), f"of {len(scen['scenarios'])}", "simulated",
                "site/source/scenarios_seed1.json (seed 1)"),
        },
        "full": {
            "car_kg": V(1800, "kg", "decision", "engineering/parameters/hx500.yaml full_scale.vehicle_mass"),
            "ref_min": V(fs["reference_mission_s"] / 60, "min", "decision", R, 0),
            "road_modules": V(ref["layout"]["n_platform"] + ref["layout"]["n_transit"], "", "calculated", R),
            "road_transit": V(ref["layout"]["n_transit"], "", "calculated", R),
            "road_docked": V(ref["layout"]["n_platform"], "", "calculated", R),
            "road_mass_t": V(ref["total_mass"] / 1000, "t", "calculated", R, 1),
            "road_power_MW": V(ref["total_power"] / 1e6, "MW", "calculated", R, 1),
            "road_wake_ms": V(ref["wake_velocity"], "m/s", "calculated", R, 0),
            "static_modules": V(ref_s["layout"]["n_platform"], "", "calculated", R),
            "static_mass_t": V(ref_s["total_mass"] / 1000, "t", "calculated", R, 1),
            "static_power_MW": V(ref_s["total_power"] / 1e6, "MW", "calculated", R, 1),
            "static_wake_ms": V(ref_s["wake_velocity"], "m/s", "calculated", R, 0),
            "road_tmax_min": V(fs["road_best_tmax_min"], "min", "calculated", R, 1),
            "static_tmax_min": V(fs["static_best_tmax_min"], "min", "calculated", R, 1),
            "ecell_today": V(250, "Wh/kg", "documented", "engineering/parameters/hx500.yaml full_scale_model.cell_specific_energy_today"),
            "ecell_road_10min": V(fs["required_e_cell_road"], "Wh/kg", "calculated", R, -1),
            "ecell_static_10min": V(fs["required_e_cell_static"], "Wh/kg", "calculated", R, -1),
            "single_mass_t": V(single["gross_mass"] / 1000, "t", "calculated", R, 1),
            "single_power_MW": V(single["power"] / 1e6, "MW", "calculated", R, 2),
            "single_wake_ms": V(single["wake_velocity"], "m/s", "calculated", R, 0),
            "single_tmax_min": V(single["max_endurance_s"] / 60, "min", "calculated", R, 0),
            "heli_name": V(ch47["name"], "", "documented", "engineering/parameters/hx500.yaml reference_aircraft"),
            "heli_gross_t": V(ch47["gross_mass"] / 1000, "t", "documented", R, 1),
            "heli_payload_t": V(ch47["payload"] / 1000, "t", "documented", R, 1),
            "heli_power_MW": V(ch47["installed_power"] / 1e6, "MW", "documented", R, 1),
            "heli_wake_ms": V(ch47["wake_velocity"], "m/s", "calculated", R, 0),
            "static_mass_pct": V(100 * ref_s["total_mass"] / ref["total_mass"], "%", "calculated", R, 0),
            "static_power_pct": V(100 * ref_s["total_power"] / ref["total_power"], "%", "calculated", R, 0),
        },
    }


def bom_rows() -> list[dict]:
    lines = (ROOT / "engineering" / "manufacturing" / "bom.csv").read_text(encoding="utf-8").splitlines()
    rows = list(csv.reader(lines[1:]))
    head, body = rows[0], rows[1:]
    out = []
    for r in body:
        d = dict(zip(head, r))
        out.append({"part_no": d["part no"], "name": d["name"], "qty": int(d["qty"]), "material": d["material/spec"],
                    "process": d["process"], "mass_g": float(d["mass g (each)"]) if d["mass g (each)"] else None,
                    "unit_eur": float(d["unit cost EUR"]), "supplier": d["supplier type/example"], "make": d["make/buy"]})
    return out


def process_class(part_no: str, process: str, material: str) -> str:
    if part_no.startswith("HX-AL"):
        return "CNC aluminium"
    if part_no.startswith("HX-ST"):
        return "CNC stainless steel"
    if "print" in process.lower():
        return "3D print (FDM)"
    if "cut" in process.lower():
        return "cut from sheet"
    return "purchased"


# ------------------------------------------------------------------- "could it carry a car?"
CARRY_MIN_KG = 100.0
"""Lightest vehicle on the slider: below it the full-scale assumptions (avionics per module, module
sizes from 0.5 m, crossing speed) no longer describe a sensible design; the 1:10 model car is shown
with the HX-500 demonstrator (simulated) instead."""


def carry_grid(n: int = 16) -> dict:
    """Full-scale model over vehicle masses from CARRY_MIN_KG to the 1 800 kg car.

    The vehicle's dimensions are interpolated on a power law between the two vehicles in
    hx500.yaml (assumed). For each mass and mode the lowest-power closed design over module
    size and platform width is taken for the study's reference hover time, as in
    reports.fullscale; the longest hover time is the best over the same sizes and widths.
    """
    import numpy as np

    from hexaswarm_eng.feasibility import comparison, fullscale
    from hexaswarm_eng.mechanical import deck_grating
    from hexaswarm_eng.params import load
    from hexaswarm_eng.reports.fullscale import REFERENCE_MISSION_S, _best, _min_power

    p = load()
    base = fullscale.Inputs.from_params(p)
    g = float(p("environment.g"))
    m_small, m_big = float(p("payload.vehicle_mass")), float(p("full_scale.vehicle_mass"))
    pairs = {  # (1:10 model car, full-size car)
        "wheelbase": (p("payload.vehicle_wheelbase"), p("full_scale.vehicle_wheelbase")),
        "track": (p("payload.vehicle_track"), p("full_scale.vehicle_track")),
        "tyre_width": (p("vehicle_demo.tyre_width"), p("full_scale_model.tyre_width")),
        "contact": (p("vehicle_demo.contact_length"), p("full_scale_model.tyre_contact_length")),
        "body_length": (p("vehicle_demo.body_length"), p("full_scale_model.vehicle_length")),
        "body_width": (p("vehicle_demo.body_width"), p("full_scale_model.vehicle_width")),
    }
    dyn = float(p("full_scale_model.dynamic_factor"))
    f_s1 = float(p("full_scale_model.structural_fraction_single"))
    dl1 = float(p("full_scale_model.single_multirotor_disk_loading"))

    def inputs(m: float):
        s = math.log(m / m_big) / math.log(m_small / m_big)   # 0 at the car, 1 at the model car
        L = {k: float(b) * (float(a) / float(b)) ** s for k, (a, b) in pairs.items()}
        return base.with_(payload=m, wheelbase=L["wheelbase"], track=L["track"], tyre_width=L["tyre_width"],
                          body_length=L["body_length"], body_width=L["body_width"], wheel_load=m * g / 4.0 * dyn,
                          contact_radius=deck_grating.contact_radius(L["tyre_width"], L["contact"]))

    masses = [float(round(x)) for x in np.geomspace(CARRY_MIN_KG, m_big, n)]
    masses[0], masses[-1] = CARRY_MIN_KG, m_big
    points = []
    for m in masses:
        inp = inputs(m)
        pt = {"mass_kg": m}
        for mode, rec in (("road", True), ("static", False)):
            r = _min_power(inp.with_(recycle=rec), REFERENCE_MISSION_S)
            best, t_best = _best(inp.with_(recycle=rec))
            if r is None:
                pt[mode] = {"closes": False, "tmax_min": t_best / 60}
                continue
            pt[mode] = {
                "closes": True, "module_size_m": r.inputs.module_size, "width_factor": r.inputs.width_factor,
                "modules": r.layout.n_total, "docked": r.layout.n_platform, "transit": r.layout.n_transit,
                "airborne_kg": r.total_mass, "power_W": r.total_power, "wake_ms": r.wake_velocity,
                "beaufort": r.beaufort, "disk_loading": r.disk_loading,
                "tmax_min": t_best / 60, "tmax_module_size_m": best.module_size,
            }
        sm = comparison.single_multirotor(inp.with_(mission_time=REFERENCE_MISSION_S), dl1, f_s1)
        pt["single"] = {"closes": sm.closes, "airborne_kg": sm.gross_mass, "power_W": sm.power,
                        "wake_ms": sm.wake_velocity, "tmax_min": sm.max_endurance_s / 60}
        points.append(pt)
        print(f"  carry {m:7.1f} kg: road {pt['road'].get('modules')} modules, static {pt['static'].get('modules')}", flush=True)

    return {**carry_meta(), "points": points}


def carry_meta() -> dict:
    """What the car section says about the grid, without running the model."""
    from hexaswarm_eng.params import load
    from hexaswarm_eng.reports.fullscale import REFERENCE_MISSION_S, SIZES, WIDTH_FACTORS

    p = load()
    return {
        "label": "calculated",
        "source": "engineering/hexaswarm_eng/feasibility (fullscale.evaluate, comparison.single_multirotor), called by site/build.py",
        "reference_hover_min": REFERENCE_MISSION_S / 60,
        "min_kg": CARRY_MIN_KG,
        "sizes_m": list(SIZES), "width_factors": list(WIDTH_FACTORS),
        "assumptions": [
            "Vehicle dimensions (wheelbase, track, tyres, body) follow a power law between the 1:10 model car "
            "and the 1 800 kg car in hx500.yaml.",
            "Technology inputs are those of the full-scale study for every mass: cells "
            f"{p('full_scale_model.cell_specific_energy_today'):.0f} Wh/kg, figure of merit {p('full_scale_model.figure_of_merit')}, "
            f"{p('full_scale_model.avionics_mass_per_module')} kg avionics per module, modules 0.5-4 m, "
            f"crossing at {p('full_scale_model.crossing_speed')} m/s.",
            "Hover only: forward flight, climb, wind and noise are not in this model.",
        ],
    }


# ---------------------------------------------------------------------------- scenarios
def scenarios_from(out_dir: Path) -> dict:
    items = []
    for f in sorted((out_dir / "results").glob("S*.json")):
        r = json.loads(f.read_text(encoding="utf-8"))
        items.append({"id": r["id"], "title": r["title"], "description": r["description"], "seed": r["seed"],
                      "passed": r["passed"], "criteria_passed": sum(c["passed"] for c in r["criteria"]),
                      "criteria": len(r["criteria"]), "sim_time_s": round(r["metrics"]["sim_time"], 1)})
    commit = subprocess.run(["git", "-C", str(ROOT), "rev-parse", "--short", "HEAD"], capture_output=True, text=True).stdout.strip()
    return {"label": "simulated", "seed": 1, "commit": commit,
            "command": "cargo run --release -p hexa-scenarios -- all --seed 1", "scenarios": items}


def scenarios(replays: set[str]) -> dict:
    src = json.loads(SCEN_SRC.read_text(encoding="utf-8"))
    for s in src["scenarios"]:
        s["replay"] = s["id"] in replays
    return src


# ------------------------------------------------------------------------------- 3D model
def node_name(inst) -> str:
    return f"{inst.part.part_no}:{inst.name}"


def export_glb(path: Path = GLB) -> dict:
    """HX-500 module as binary glTF: metres, module body frame (z up), one mesh per part
    (named by part number) and one node per instance (``<part no>:<instance>``)."""
    sys.path.insert(0, str(ROOT / "engineering" / "cad"))
    import trimesh
    from assembly import module
    from exports import _rotz4, tessellate

    scene = trimesh.Scene()
    tris = 0
    for inst in module():
        p = inst.part
        if not p.visual:
            continue
        if p.part_no not in scene.geometry:
            v, f = tessellate(p, GLB_TOL_MM, GLB_ANG_RAD)
            mesh = trimesh.Trimesh(vertices=v * 1e-3, faces=f, process=False)
            r, g, b, a = p.rgba()
            metal = p.material.startswith(("al", "stainless", "steel"))
            mesh.visual = trimesh.visual.TextureVisuals(material=trimesh.visual.material.PBRMaterial(
                name=p.part_no, baseColorFactor=[r, g, b, a], metallicFactor=0.6 if metal else 0.0,
                roughnessFactor=0.5, alphaMode="BLEND" if a < 1 else "OPAQUE", doubleSided=a < 1))
            scene.geometry[p.part_no] = mesh   # as exports.export_glb: geometry shared by instances
        scene.graph.update(frame_to=node_name(inst), frame_from=scene.graph.base_frame,
                           matrix=_rotz4(inst.angle_deg, inst.offset), geometry=p.part_no)
        tris += len(tessellate(p, GLB_TOL_MM, GLB_ANG_RAD)[1])
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(scene.export(file_type="glb"))
    return {"triangles": tris, "bytes": path.stat().st_size}


def parts_data() -> dict:
    sys.path.insert(0, str(ROOT / "engineering" / "cad"))
    from assembly import module
    from exports import explode_offset

    bom = {r["part_no"]: r for r in bom_rows()}
    mp = {x["name"].split(" ")[0]: x for x in jload("module_mass_properties.json")["parts"]}
    parts, nodes = {}, {}
    for inst in module():
        p = inst.part
        if not p.visual:
            continue
        b = bom.get(p.part_no, {})
        parts.setdefault(p.part_no, {
            "part_no": p.part_no, "name": b.get("name", p.name), "material": b.get("material", p.material),
            "process": p.process, "class": process_class(p.part_no, p.process, p.material),
            "qty": b.get("qty"),
            "unit_eur": V(b.get("unit_eur"), "EUR", "assumed", "engineering/manufacturing/bom.csv"),
            "mass_g": V(1000 * mp[p.part_no]["mass_kg"], "g", "calculated" if mp[p.part_no]["mass_source"].startswith("CAD")
                        else "assumed", "engineering/generated/module_mass_properties.json", 1),
            "supplier": b.get("supplier"),
        })
        nodes[node_name(inst)] = {"part_no": p.part_no, "explode_m": [round(x * 1e-3, 5) for x in explode_offset(inst, 1.0)]}
    mounts = jload("rotor_mounts.json")
    return {
        "frame": "module body frame, metres, z up (three.js: the model group is turned to y up)",
        "explode_max": 60.0,
        "parts": parts, "nodes": nodes,
        "rotors": [{"rotor": r["rotor"], "cant_deg": r["cant_deg"], "axis": r["axis"], "centre_m": r["prop_centre_m"]}
                   for r in mounts["rotors"]],
        "rotor_source": "engineering/generated/rotor_mounts.json (calculated from hx500.yaml, ADR-0009)",
    }


# -------------------------------------------------------------------------------- viewer
def copy_viewer(replays_from: Path | None = None, rate: float = 10.0) -> set[str]:
    """Copy the viewer; with ``replays_from`` (a hexa-scenarios --out directory with recordings)
    also export every scenario the repository has no committed replay for. Returns the ids."""
    src, dst = ROOT / "visualization", SITE / "viewer"
    if dst.exists():
        shutil.rmtree(dst)
    (dst / "replays").mkdir(parents=True)
    for f in ("viewer.js", "viewer.css"):
        shutil.copy2(src / f, dst / f)
    html = (src / "index.html").read_text(encoding="utf-8")
    # local, pinned three.js and system fonts: no network request at runtime
    html = re.sub(r'<link rel="preconnect"[^>]*>\n?', "", html)
    html = re.sub(r'<link href="https://fonts\.googleapis\.com[^>]*>\n?', "", html)
    html = html.replace("https://cdn.jsdelivr.net/npm/three@0.147.0/build/three.min.js", "../vendor/three/three.min.js")
    html = html.replace("https://cdn.jsdelivr.net/npm/three@0.147.0/examples/js/controls/OrbitControls.js",
                        "../vendor/three/OrbitControls.js")
    assert "https://" not in html, "the viewer copy still loads something from the network"
    (dst / "index.html").write_text(html, encoding="utf-8")
    index = json.loads((src / "replays" / "index.json").read_text(encoding="utf-8"))
    texts = {f"{x['id']}.json": (src / "replays" / x["file"]).read_text(encoding="utf-8") for x in index}
    if replays_from:
        sys.path.insert(0, str(src))
        import export_replay
        have = {x["id"] for x in index}
        for rec in sorted((replays_from / "recordings").glob("S*.jsonl")):
            if rec.stem in have:
                continue
            r = export_replay.export(replays_from, rec.stem, rate)
            texts[f"{rec.stem}.json"] = json.dumps(r, separators=(",", ":"))
            index.append({"id": rec.stem, "title": r["title"], "file": f"{rec.stem}.json", "passed": r["passed"]})
        index.sort(key=lambda x: x["id"])
    texts["index.json"] = json.dumps(index, indent=1) + "\n"
    for name, text in texts.items():
        (dst / "replays" / name).write_text(text, encoding="utf-8")
        # file:// cannot fetch(); the viewer falls back to this script (viewer.js, loadScriptJson)
        (dst / "replays" / name.replace(".json", ".js")).write_text(
            f"(window.HX_JSON=window.HX_JSON||{{}})[{json.dumps('replays/' + name)}]={text};\n", encoding="utf-8")
    return {x["id"] for x in index}


# --------------------------------------------------------------------------------- film
def copy_film() -> list[str]:
    """Copy the committed film and its poster frame (media/) into site/assets/ for the page."""
    ASSETS.mkdir(parents=True, exist_ok=True)
    for name in FILM:
        src = MEDIA / name
        if not src.exists():
            raise FileNotFoundError(f"{src.relative_to(ROOT)} is missing: render it with node site/film/render.mjs")
        shutil.copy2(src, ASSETS / name)
    return [f"assets/{n}" for n in FILM]


# --------------------------------------------------------------------------------- main
def write_json(name: str, obj) -> None:
    (DATA / name).write_text(json.dumps(obj, indent=1, ensure_ascii=False) + "\n", encoding="utf-8")


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--skip-glb", action="store_true", help="do not export the 3D model (no CadQuery needed)")
    ap.add_argument("--scenarios-from", type=Path,
                    help="hexa-scenarios --out directory: refresh the scenario source and export the missing replays")
    ap.add_argument("--replays-from", type=Path,
                    help="hexa-scenarios --out directory: export the missing replays only (keeps the scenario source)")
    a = ap.parse_args(argv)
    DATA.mkdir(parents=True, exist_ok=True)
    if a.scenarios_from:
        SCEN_SRC.parent.mkdir(parents=True, exist_ok=True)
        SCEN_SRC.write_text(json.dumps(scenarios_from(a.scenarios_from), indent=1) + "\n", encoding="utf-8")
        print(f"wrote {SCEN_SRC.relative_to(ROOT)}")
    scen = scenarios(copy_viewer(a.replays_from or a.scenarios_from))
    eng = engineering(scen)
    print("carry grid (engineering model)…", flush=True)
    bundle = {"labels": LABELS, "engineering": eng, "scenarios": scen, "carry": carry_grid()}
    if not a.skip_glb:
        print("3D model…", flush=True)
        bundle["parts"] = parts_data()
        info = export_glb()
        bundle["parts"]["glb"] = {"file": "assets/hx500_module.glb", "bytes": info["bytes"], "triangles": info["triangles"],
                                  "tolerance_mm": GLB_TOL_MM}
        (ASSETS / "hx500_module.glb.js").write_text(
            "window.HX_GLB_B64=\"" + base64.b64encode(GLB.read_bytes()).decode("ascii") + "\";\n", encoding="ascii")
        print(f"  GLB {info['bytes'] / 1e6:.2f} MB, {info['triangles']} triangles, {len(bundle['parts']['parts'])} parts")
    elif (DATA / "parts.json").exists():
        bundle["parts"] = json.loads((DATA / "parts.json").read_text(encoding="utf-8"))
    print(f"  film: {', '.join(copy_film())}")
    for k, v in bundle.items():
        write_json(f"{k}.json", v)
    (DATA / "site-data.js").write_text("window.HX=" + json.dumps(bundle, ensure_ascii=False, separators=(",", ":")) + ";\n",
                                       encoding="utf-8")
    print(f"site built: {SITE.relative_to(ROOT)}/index.html")


if __name__ == "__main__":
    main()
