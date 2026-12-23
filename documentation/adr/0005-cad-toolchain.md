# ADR-0005: CAD toolchain: CadQuery as the model, SolidCraft for checks and drawings

Status: accepted (2026-12-22)

## Context

The HX-500 module needs CAD that can:

- be parametric, from `engineering/parameters/hx500.yaml`, so that a parameter change
  regenerates the geometry, mass properties and dock geometry the simulation reads;
- be reviewed in git as text;
- run headless in tests;
- produce manufacturing outputs: STEP, STL, DXF and dimensioned drawings.

Two tools were available: CadQuery 2.8 (Python, OpenCascade kernel) and SolidCraft 0.69.1
(a CAD application with a headless CLI and an MCP server).

## Decision

1. **CadQuery is the single source of the geometry.** Every part is a small Python module in
   `engineering/cad/parts/` that reads the YAML. `build_all.py` regenerates:
   - STEP per part and for the assembly, and the 7-module platform STEP;
   - STL of the printed parts and DXF of the 2.5D aluminium parts;
   - the GLB;
   - PNG and SVG views;
   - `module_mass_properties.json`, `dock_geometry.json` and `bom.csv`.

   `pytest engineering/cad` checks geometry, outputs and hand calculations.
2. **SolidCraft is a downstream consumer of the CadQuery STEP files**, used in two roles:
   - *Independent cross-check.* `solidcraft/verify_steps.py` imports every part STEP and the
     assembly STEP with `solidcraft-cli eval`. It compares volume, mass (with the YAML density)
     and centre of mass with CadQuery and writes `out/solidcraft/step_verification.json`.
   - *Dimensioned drawings.* `solidcraft/drawings.py` drives the MCP server
     (`solidcraft-cli mcp --headless --structured`) through `run_script`. For each main
     machined part it:
     - assigns the material;
     - sets the title-block metadata;
     - places a base view and a projected view and adds dimensions, fits and notes;
     - exports PDF, SVG and DXF to `out/drawings/`.

     Every dimension pick is a 3D point computed from the YAML through the CadQuery modules,
     so a drawing follows parameter changes.
3. SolidCraft is optional: `build_all.py --drawings` runs both scripts. Without SolidCraft
   installed, everything else still builds and the tests pass. The CLI path comes from
   `SOLIDCRAFT_CLI` or the default install location.

## Evaluation of SolidCraft 0.69.1 (honest)

What worked:

- **STEP import and measurement.** All 18 made parts and the assembly imported as closed
  bodies. The volumes and centres of mass agree with CadQuery to the printed precision: a
  relative difference of 0 at 1e-6, and a COM difference of 0.0000 mm. Each part imports as
  exactly one body. This check also found that an earlier core shell was 13 disconnected
  solids, which has since been fixed. The assembly STEP shows up as 120 bodies against 93
  visual instances. The difference comes from multi-solid stand-ins (pad sets, sensor packs);
  the total volume matches to 1e-6. Agreement this exact suggests that SolidCraft reads the
  same B-rep without re-meshing, so it is a check of the export and import path, not of an
  independent geometry kernel.
- **Drawings through MCP `run_script`.** A TypeScript script with `drawing.create`,
  `drawing.view.base` / `projected`, `drawing.dimension.add` (linear, faces, radial, cone,
  cylinder, with ISO 286 fit tolerances such as H8/h9), `drawing.note.add` and
  `drawing.export` produced A3 sheets with a title block in PDF, SVG and DXF.
  `document.metadata.set` fills the title block. `material.create` / `material.assign` set
  the material and the mass shown in the title block.
- **Speed.** About 2 to 4 s per drawing, and 40 s for the full STEP cross-check.

What did not work, or needed workarounds:

- **No drawing guide was shipped with the CLI.** The command schemas had to be read from the
  MCP tool list (`drawing_cmds`) and found by trial.
- **Picks on seam points are ambiguous.** A point on a circle at angle 0 lies on the seam
  edge and fails with "is on 2 edges". Pick circles at 90°. A point on a shared edge of two
  faces fails with "is on 2 faces: give its body and index". Pick interior face points.
  "No corner at …" means a linear dimension endpoint must be a real vertex. Every failed pick
  is collected in `out/drawings/drawings_report.json` instead of aborting the sheet.
- **Argument details:**
  - `scale` must be a string such as "1:2";
  - `drawing.export` needs the `sheet` id;
  - note anchors must be a variant object (`{sheet: id}`).
- **Material default.** Imported bodies get "Default" at 1.29 g/cm³. Without
  `material.assign`, the title block shows a wrong mass.
- **Title block.** The general-tolerance field is fixed text ("linear ±0.2 mm, angles
  ±0.5°"), which does not match ISO 2768-m. The drawings therefore carry an explicit note:
  "General tolerances ISO 2768-m", and that note governs. `drawing.check` reports the empty
  "Approved by" and "Date" fields. They stay empty on purpose: the drawings are preliminary
  and not released.
- **Drawing DXF files are large** (about 3 MB each, text as geometry). The 2D profiles for CAM
  are the CadQuery DXF files in `out/dxf/` (a few kB each), not the drawing DXF files.
- **Generated outputs stay out of git.** Everything under `engineering/cad/out/` (STEP, STL,
  DXF, GLB, PNG/SVG views, drawings, reports) is rebuilt by `python engineering/cad/build_all.py`
  and published by the CI job `cad` as the artifact `hx500-cad` (drawings only from a local
  `--drawings` run). Git keeps the sources, the tests, `engineering/manufacturing/bom.csv` and
  the JSON the simulation reads (`engineering/generated/`). After the build, CI runs
  `git diff --exit-code` on those, so a committed JSON or BOM cannot go stale. (Amended
  2026-12-23 after the review of PR #2: about 7.7 MB of views and GLB per rebuild had been
  committed.)
- **Layout is not automatic.** View positions and dimension offsets are set by hand in the
  spec per part. Dense parts (hub plate) need more hand tuning than was done here; the hub
  plate drawing documents its hole pattern in a note.

## Alternatives

| Option | Verdict |
|---|---|
| SolidCraft as the primary model | No text-diffable parametric source in the repo; a YAML change would need a manual re-model. Rejected for now. |
| FreeCAD (TechDraw) for drawings | Viable and open source, but it needs a GUI-oriented scripting stack and adds a second kernel. Not tried. |
| Drawings from CadQuery SVG projections only | No dimensions, fits or title block. Used only for the overview views. |

## Consequences

- The geometry changes in one place (YAML + `parts/`). Drawings and cross-checks follow
  through `build_all.py --drawings`.
- SolidCraft's measurements give an independent import-and-measure check of the mass properties that the
  flight simulation consumes.
- The drawings are reviewable, but they are **preliminary, not manufacturing-released**. A
  release needs a checked, approved drawing set with complete GD&T; that is not done.
