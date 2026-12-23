"""Dimensioned 2D drawings of the main machined parts, made with SolidCraft from the
CadQuery STEP files (CadQuery stays the model; SolidCraft makes the sheets).

    .venv/Scripts/python engineering/cad/solidcraft/drawings.py

Writes out/drawings/<part>.pdf/.svg/.dxf. Dimension picks are points in the part's own
frame (the STEP frame), computed from hx500.yaml through the CadQuery modules.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE))

from assembly import catalogue  # noqa: E402
from exports import OUT, slug  # noqa: E402
from params import G, mm  # noqa: E402
from parts import dock as D  # noqa: E402
from parts import frame as F  # noqa: E402
from parts import motor_seat as S  # noqa: E402
import rotor_mount as RM  # noqa: E402
from parts.pod_shell import boss_x  # noqa: E402
from parts.purchased import LIDAR_POS  # noqa: E402
from sc_client import SolidCraft  # noqa: E402

GENERAL = ("PRELIMINARY - NOT MANUFACTURING-RELEASED - NOT FLIGHT-QUALIFIED\n"
           "General tolerances ISO 2768-m. Break sharp edges 0.2 mm.\n"
           "Generated from engineering/cad (CadQuery) via SolidCraft; values from hx500.yaml")
MATERIALS = {"al6061_t6": ("EN AW-6061-T6", 2.70), "stainless_1_4305": ("X8CrNiS18-9 (1.4305)", 7.90)}


def dim(view, kind, **extra):
    return {"view": view, "kind": kind, **extra}


def arm_spec():
    z = G.z_arm_top
    zm = G.z_bot + G.arm_t / 2
    r0, r1, rp = F.R_IN, F.R_OUT, G.rotor_r_pos
    ears = [x for x, _ in S.ear_points()]
    holes = [F.LAP_R[0], F.LAP_R[1], boss_x()[0], ears[0], rp, ears[1], boss_x()[1]]
    d = [
        dim("top", {"faces": {"a": [r0, 0, zm], "b": [r1, 0, zm], "direction": "horizontal"}}, offset_mm=75),
        dim("top", {"faces": {"a": [100, F.ARM_W / 2, zm], "b": [100, -F.ARM_W / 2, zm], "direction": "vertical"}}),
        dim("top", {"radial": {"edge": [rp, F.PAD_D / 2, z], "diameter": True}}),
        dim("top", {"radial": {"edge": [rp, 4.0, z], "diameter": True}}),
        dim("top", {"radial": {"edge": [ears[1], 1.65, z], "diameter": True}}, override_text="2x Ø3.3 THRU (seat HX-AL-09)"),
        dim("front", {"faces": {"a": [100, 0, G.z_bot], "b": [100, 0, z], "direction": "vertical"}}),
    ]
    for i, x in enumerate(holes):
        d.append(dim("top", {"linear": {"a": [r0, F.ARM_W / 2 - 2.0, z], "b": {"centre": [x, 1.65 if x != rp else 4.0, z]},
                                        "direction": "horizontal"}}, offset_mm=(28 + 8 * i)))
    return {"part": "HX-AL-01", "views": {"top": ("top", "1:1", [190, 150]), "front": "below"},
            "dims": d, "note": ("Lightening slots: full radius, not toleranced. Edge holes Ø3.3 for M3. "
                                "The motor stands on the canted seat HX-AL-09 (ADR-0009): 2x M3x8 from below "
                                "into its tapped ears; one arm for both cant signs.")}


def seat_spec():
    z0 = G.z_arm_top
    cx, cy = S.seat_plan_centre()
    ears = S.ear_points()
    hi = cy - RM.SEAT_R  # high edge of the tilted top face
    # the thickness at the low and high edge and the tilt are in the note: the tilted top face
    # has no corner or parallel face that SolidCraft can dimension against
    d = [
        dim("top", {"radial": {"edge": [cx, hi, z0], "diameter": True}}),
        dim("top", {"linear": {"a": {"centre": [ears[0][0], 1.25, z0]}, "b": {"centre": [ears[1][0], 1.25, z0]},
                               "direction": "horizontal"}}, offset_mm=20),
    ]
    return {"part": "HX-AL-09", "views": {"top": ("top", "2:1", [150, 190]), "front": "right"}, "dims": d,
            "note": (f"Top face {RM.cant_magnitude_deg():g} deg ±0.25 deg about the arm axis (ADR-0009). Thickness "
                     f"{RM.SEAT_T_MIN:.1f} at the low edge, {RM.SEAT_T_MAX:.2f} at the high edge. Motor axis "
                     f"{RM.motor_base_local()[1]:+.2f} mm off the rotor axis (tangential) so the propeller hub "
                     "stays on the duct axis. 4x Ø3.3 on the 16 x 16 motor square and Ø10 shaft bore square to "
                     "the top face; 4x Ø6.2 spot faces from below, 2.2 under the top face (M3x6 DIN 7984). "
                     "2x M3 tapped through in the ears, vertical. 10 mm plate, 3 setups: flat; on a 10 deg "
                     "angle block; upside down on the angle block. Turned 180 deg on the negative-cant rotors.")}


def spoke_spec():
    z, zm = G.z_arm_top, G.z_bot + G.arm_t / 2
    d = [
        dim("top", {"faces": {"a": [F.R_IN, 0, zm], "b": [F.SPOKE_R, 0, zm], "direction": "horizontal"}}, offset_mm=25),
        dim("top", {"faces": {"a": [70, F.SPOKE_W / 2, zm], "b": [70, -F.SPOKE_W / 2, zm], "direction": "vertical"}}),
        dim("front", {"faces": {"a": [100, 0, G.z_bot], "b": [100, 0, z], "direction": "vertical"}}),
    ]
    xs = [F.LAP_R[0], F.LAP_R[1] - 6.0] + sorted(G.apothem + u for u in D.CARRIER_SCREWS_U) + [G.apothem - 17.0, G.apothem - 7.0]
    for i, x in enumerate(xs):
        r = 1.65 if x < 150 else 2.1
        d.append(dim("top", {"linear": {"a": [F.R_IN, F.SPOKE_W / 2 - 1.5, z], "b": {"centre": [x, r, z]},
                                        "direction": "horizontal"}},
                     offset_mm=-(15 + 7 * i)))
    d.append(dim("top", {"radial": {"edge": [xs[0], 1.65, z], "diameter": True}}, override_text="2x Ø3.3 THRU"))
    d.append(dim("top", {"radial": {"edge": [xs[-1], 2.1, z], "diameter": True}}, override_text="4x Ø4.2 THRU"))
    return {"part": "HX-AL-02", "views": {"top": ("top", "1:1", [190, 200]), "front": "below"},
            "dims": d, "note": "Dock spoke, 6 per module. Ø4.2 holes: M4 into the pin block (outer pair, probe faces) or the insert carrier (inner pair, receptacle faces)."}


def hub_spec():
    z0, z1 = G.z_arm_top, G.z_hub_top
    zm = (z0 + z1) / 2
    a = F.HUB_A
    wx, wy = LIDAR_POS[0] + 6.0, LIDAR_POS[1]
    d = [
        dim("top", {"faces": {"a": [0, a, zm], "b": [0, -a, zm], "direction": "vertical"}}, offset_mm=105),
        # rangefinder window 22 x 12 at (LIDAR_POS + (6, 0)), baro vent at (-20, 46)
        dim("top", {"faces": {"a": [wx - 11, wy, zm], "b": [wx + 11, wy, zm], "direction": "horizontal"}}, offset_mm=25),
        dim("top", {"faces": {"a": [wx, wy - 6, zm], "b": [wx, wy + 6, zm], "direction": "vertical"}}, offset_mm=-20),
        dim("top", {"radial": {"edge": [-17.879, 48.121, z1], "diameter": True}}),
        dim("top", {"linear": {"a": {"centre": [F.LAP_R[0], 1.65, z1]}, "b": {"centre": [F.LAP_R[1] - 6, 1.65, z1]},
                               "direction": "horizontal"}}, offset_mm=-12),
        dim("top", {"linear": {"a": [wx - 11, wy + 6, z1], "b": {"centre": [-1.1667, F.LAP_R[1] + 1.1667, z1]}, "direction": "horizontal"}},
            offset_mm=12),
        dim("top", {"linear": {"a": [wx - 11, wy - 6, z1], "b": {"centre": [-1.1667, F.LAP_R[1] + 1.1667, z1]}, "direction": "vertical"}},
            offset_mm=-30),
        dim("front", {"faces": {"a": [0, 0, z0], "b": [0, 0, z1], "direction": "vertical"}}),
    ]
    return {"part": "HX-AL-03", "views": {"top": ("top", "1:1", [180, 190]), "front": "below"},
            "dims": d, "note": ("12 hole pairs Ø3.3 every 30 deg: r = 48/72 mm on the rotor directions, "
                                "r = 48/66 mm on the face directions; Ø2.8 at r = 84 for the core shell; Ø2.1 tapped M2.5 at (±58, ±27) for the battery tray. Rangefinder window 22 x 12 at (20, 63) beside the 90-degree arm, baro vent Ø6 at (-20, 46).")}


def latch_core_spec():
    u0, u1, pz = D.CU0, D.CU1, D.PZ
    te = D.CT + D.EAR[2]
    ub0, ub1 = D.U_BOLT
    d = [
        dim("main", {"faces": {"a": [u0 + 1.5, -te, pz + 6], "b": [u0 + 1.5, te, pz + 6], "direction": "horizontal"}},
            offset_mm=30),
        dim("main", {"faces": {"a": [u1 - 1, 0, D.ZC0], "b": [u1 - 1, 0, D.ZC1], "direction": "vertical"}}, offset_mm=30),
        dim("main", {"radial": {"edge": [u1, 0, pz + D.PIN_R], "diameter": True}}, tolerance={"fit": "H8"}),
        dim("top", {"faces": {"a": [u0, 5, D.ZC1 - 1], "b": [u1, 5, D.ZC1 - 1]}}, offset_mm=-25),
        dim("top", {"faces": {"a": [u0, te - 0.5, pz], "b": [D.EAR[1], te - 0.5, pz]}}, offset_mm=15,
            tolerance={"plus": 0.0, "minus": 0.02}),
        dim("top", {"faces": {"a": [ub0 - 0.1, 0, pz - 8], "b": [ub1 + 0.1, 0, pz - 8]}},
            override_text="3.2 +0.1/0 (bolt slot)", offset_mm=20),
    ]
    return {"part": "HX-AL-05", "views": {"main": ("right", "2:1", [150, 215]), "top": "below"}, "dims": d,
            "note": ("FLOATING insert core. Bore Ø10 H8 for the 1.4305 probe pin (h9). Vertical bolt slot "
                     "3.2 x 10.2, spring bore Ø5.5 from below, M6x0.75 plug. Ears 3.0 -0.02 (u): hard stop "
                     "faces, 1.0 mm float each side in the carrier. 2x M3 through to the PA12-CF cone "
                     "(heat-set inserts). Hard-anodise.")}


def carrier_spec():
    pz = D.PZ
    zt = D.CAP_Z0 - 1.0
    ts = D.CT + D.EAR[2] + D.FLOAT - 0.3
    d = [
        dim("top", {"faces": {"a": [D.CA_U0, D.CW_OUT - 1, zt], "b": [D.CA_U1, D.CW_OUT - 1, zt]}}, offset_mm=25),
        dim("top", {"faces": {"a": [D.CA_U1 - 1, -D.CW_OUT, zt], "b": [D.CA_U1 - 1, D.CW_OUT, zt],
                              "direction": "vertical"}}, offset_mm=25),
        dim("top", {"faces": {"a": [D.CA_U1 - 1, -D.CW_IN, zt], "b": [D.CA_U1 - 1, D.CW_IN, zt],
                              "direction": "vertical"}}, offset_mm=12, tolerance={"plus": 0.05, "minus": 0.0}),
        dim("top", {"faces": {"a": [D.EAR[0] - D.FLOAT, ts, pz + 6], "b": [D.EAR[1] + D.FLOAT, ts, pz + 6]}},
            offset_mm=-18, tolerance={"plus": 0.05, "minus": 0.0}),
        dim("main", {"faces": {"a": [D.CA_U1 - 1, D.CW_OUT - 1, D.Z0], "b": [D.CA_U1 - 1, D.CW_OUT - 1, D.CAP_Z0],
                               "direction": "vertical"}}, offset_mm=20),
        dim("main", {"faces": {"a": [D.CA_U1 - 1, 0, D.FLOOR_Z1], "b": [D.CA_U1 - 1, D.CW_OUT - 1, D.CAP_Z0],
                               "direction": "vertical"}}, offset_mm=-20, tolerance={"plus": 0.05, "minus": 0.0}),
    ]
    return {"part": "HX-AL-07", "views": {"top": ("top", "2:1", [160, 200]), "main": "below"}, "dims": d,
            "note": ("Float cavity = core + 2 x 1.0 mm (hard stops); ear slot = ear + 2 x 1.0 mm. Pad pockets "
                     "2.9 deep (4.0 PU pads, 0.1 preload), milled from the top. Strain-gauge bridge on the -t "
                     "outer wall beside the ear slot. 2x M4 tapped from below into the dock spoke, 4x M2.5 for the cap. "
                     "2 setups: top, bottom.")}


def pin_spec():
    pz = D.PZ
    d = [
        dim("main", {"faces": {"a": [-D.EMBED, 0, pz], "b": [D.PROTRUDE, 0, pz], "direction": "horizontal"}}, offset_mm=25),
        dim("main", {"cylinder": {"face": [0.0, 0.0, pz + D.PIN_R]}}, tolerance={"fit": "h9"}),
        dim("main", {"cone": {"face": [D.PROTRUDE - 2.0, 0, pz + 2.6]}}),
    ]
    return {"part": "HX-ST-01", "views": {"main": ("front", "2:1", [190, 200]), "end": "right"}, "dims": d,
            "note": ("Ø10 h9 bright-drawn 1.4305. Nose 60 deg included (30 deg half angle) by circular "
                     "interpolation with a 60 deg chamfer mill in a collet block. Latch notch 2.5 deep, "
                     "flat for M4 set screw. Ø5 lightening bore 38 deep.")}


TS = r"""
const spec = SPEC;
const out = {dims: 0, errors: []};
material.create({name: spec.material_name, density_g_cm3: spec.density});
material.assign({bodies: spec.body, material: spec.material_name});
document.metadata.set({values: spec.meta});
const d = drawing.create({reply: "short", units: "mm", name: spec.title});
const sheet = d.sheets[0].id;
const ids = {};
for (const [key, v] of Object.entries(spec.views)) {
  if (Array.isArray(v)) {
    ids[key] = drawing.view.base({sheet, view: v[0], scale: v[1], position_mm: v[2]}).view;
  }
}
for (const [key, v] of Object.entries(spec.views)) {
  if (!Array.isArray(v)) {
    const parent = ids[Object.keys(ids)[0]];
    ids[key] = drawing.view.projected({parent, side: v}).view;
  }
}
for (const dm of spec.dims) {
  const {view, kind, ...rest} = dm;
  try { drawing.dimension.add({view: ids[view], kind, ...rest}); out.dims += 1; }
  catch (e) { out.errors.push(JSON.stringify(kind).slice(0, 120) + " -> " + (e.error?.message ?? String(e))); }
}
try { drawing.note.add({anchor: {sheet}, at: [25, 40], content: spec.note, cap_mm: 3.0, wrap_mm: 230}); }
catch (e) { out.errors.push("note -> " + (e.error?.message ?? String(e))); }
out.check = drawing.check({}).findings.length;
for (const fmt of ["pdf", "svg", "dxf"]) {
  drawing.export({format: fmt, sheet, path: spec.out + "." + fmt});
}
out
"""


def make(spec: dict, out_dir: Path) -> dict:
    part = catalogue()[spec["part"]]
    step = OUT / "step" / f"{slug(part)}.step"
    mat_name, rho = MATERIALS[part.material]
    s = {
        "body": step.stem,
        "material_name": mat_name,
        "density": rho,
        "title": f"{part.part_no} {part.name}",
        "meta": {"part_number": part.part_no, "material": mat_name, "revision": "A4 (preliminary)",
                 "organization": "HexaSwarm (private project)", "project": "HexaSwarm HX-500",
                 "description": part.name, "finish": "deburr; Al parts clear or hard anodised"},
        "views": spec["views"],
        "dims": spec["dims"],
        "note": GENERAL + "\n" + spec["note"],
        "out": (out_dir / slug(part)).as_posix(),
    }
    src = TS.replace("SPEC", json.dumps(s))
    with SolidCraft(step, allow=[out_dir.parent]) as sc:
        res, err = sc.script(src)
    r = res.get("result", res) if isinstance(res, dict) else {"raw": res}
    return {"part": part.part_no, "ok": not err and r.get("ok", False),
            "value": r.get("value"), "error": r.get("error")}


def main():
    out_dir = OUT / "drawings"
    out_dir.mkdir(parents=True, exist_ok=True)
    results = [make(f(), out_dir) for f in (arm_spec, seat_spec, spoke_spec, hub_spec, latch_core_spec, carrier_spec, pin_spec)]
    (out_dir / "drawings_report.json").write_text(json.dumps(results, indent=2), encoding="utf-8")
    for r in results:
        v = r["value"] or {}
        print(r["part"], "ok" if r["ok"] else "FAILED", "dims", v.get("dims"), "errors", v.get("errors") or r["error"])
    return results


if __name__ == "__main__":
    main()
