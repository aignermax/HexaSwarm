# HexaSwarm – rules for agents working in this repository

HexaSwarm is a modular flying platform: hexagonal multirotor modules that dock to each other
and form a load-bearing, continuously reconfiguring aerial road. This repo holds the
engineering models, CAD, flight software, physics simulation, visualization and documentation.

## Layout

| Path | What lives there |
|---|---|
| `engineering/parameters/hx500.yaml` | Single source of truth for shared parameters. CAD, analysis and simulation read it; never copy numbers by hand. |
| `engineering/cad/` | CadQuery parametric CAD → `engineering/cad/out/` (STEP, STL, DXF, SVG, mass properties JSON) |
| `engineering/{aerodynamic,electrical,mechanical,manufacturing}/` | Python analysis (momentum theory, mass closure, structure, cost) with pytest |
| `software/crates/` | Flight software (Rust): runs on the module companion computer |
| `simulation/crates/` | Physics simulation, scenarios, browser (wasm) bindings |
| `visualization/` | Browser 3D app (three.js); renders what the simulation computes, nothing else |
| `documentation/` | Requirements, ADRs, reports, PDF |
| `tools/` | Architecture guard, build scripts, render pipeline |

## Architecture rules (enforced by `tools/arch_guard.mjs`, hook + CI)

1. `hexa-core` is pure domain logic: geometry, structural graph, docking state machine,
   eligibility rules, load model, formation planning. No I/O, no clocks, no threads, no
   physics engine, no other hexa crate.
2. Controllers (`hexa-drone`, `hexa-swarm`) talk to the world only through `hexa-hal`
   traits. They never depend on `hexa-sim`, `rapier3d` or any simulator type.
3. `hexa-sim` implements the HAL for simulation and never depends on the controllers.
   Lift comes from simulated rotor forces only: no kinematic positioning of modules.
4. Only composition roots (`hexa-node`, `hexa-scenarios`, `hexa-wasm`) wire controllers to a HAL.
5. The visualization contains no swarm, docking or control logic; it renders simulation state.
6. A Rust source file stays under 500 lines. Split by responsibility, not by line count alone.
7. Physical quantities are SI. Name non-SI values with a unit suffix (`_deg`, `_mah`).
8. A disconnected or partially docked module is never counted as load-bearing
   (`DockState::is_load_bearing()` is the only authority).

## Evidence labels

Every number in docs and reports is labelled: **calculated**, **assumed**, **simulated**,
**measured** or **validated**. Nothing in this repo is measured or validated yet.
Never present a simulated or calculated capability as demonstrated hardware.

## Commands

```bash
cargo test --workspace                       # all Rust tests
cargo run -p hexa-scenarios -- --all         # all simulation scenarios, headless
.venv/Scripts/python -m pytest engineering   # analysis tests
.venv/Scripts/python engineering/generate.py # regenerate analysis results, figures, generated/propulsion.json
.venv/Scripts/python engineering/cad/build_all.py   # regenerate CAD outputs
node tools/arch_guard.mjs --all              # architecture rules
```

## Workflow

Feature branches + PRs into `main`; a review subagent runs on every PR; merge after CI is green.
Commit prefixes: `(+)` feature, `(!)` breaking, `(-)` removal, `(=)` bugfix, `(*)` fix+feature,
`(~)` refactor, `(c)` cosmetic/docs/chore.
