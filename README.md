# HexaSwarm – a flying road that rebuilds itself

<p align="center">
  <img src="media/road.gif" width="800" alt="Simulated scenario S09: hexagonal modules carry a model car; rear modules lift off, fly round the car and dock ahead of it">
</p>

A 10-year-old asked: *what if a car could drive across a road made of drones, and the drones
behind the car kept flying round to the front, so the road moves with the car?* This repository
takes that question seriously. It is a complete engineering study, built with
[Claude Code](https://claude.com/claude-code) (AI agents) under human direction: requirements,
parametric CAD ready for CNC and 3D printing, flight software in Rust with a PX4 adapter,
swarm consensus and docking logic, a rigid-body physics simulation with 20 test scenarios,
and an honest feasibility study that says where the idea works and where it does not.

> [!IMPORTANT]
> **Status: simulated and calculated, nothing built or flown.** No part of HexaSwarm has been
> manufactured, measured or flight-tested.
> - The 0.5 m **HX-500 demonstrator** closes on paper, with a thin margin: 3.59 kg, 954 W hover,
>   **7.1 min** hover, thrust-to-weight 2.02 against the required 2.0 (calculated).
> - The **full-scale car case does not close** with today's batteries: at most **about 6.5 minutes**
>   of hover per charge, whatever the mass, and a recycling road for an 1 800 kg car would need
>   about **17.7 MW** of hover power, with 255 of its 309 modules in transit (calculated:
>   [feasibility study](documentation/feasibility.md), `engineering/generated/results.json`).

## See it

- **The film** (45 s): [`media/hexaswarm.mp4`](media/hexaswarm.mp4), rendered from the real CAD
  model and the simulation replays by [`site/film/render.mjs`](site/film/render.mjs).
- **The website**: <https://aignermax.github.io/HexaSwarm/> (available once GitHub Pages is
  enabled): the replay viewer, the module in 3D with exploded view, all twenty test missions
  and "could it carry a car?".
- **The replay viewer**: [`visualization/`](visualization/README.md), runs locally in a browser.

| One HX-500 module, from its parts | Six rotors, tilted 10° alternately |
|---|---|
| <img src="media/assemble.gif" width="400" alt="The HX-500 module assembles from its exploded CAD parts"> | <img src="media/axes.gif" width="400" alt="The six rotor axes of the module, canted plus and minus 10 degrees"> |

## What's inside

| Area | Path |
|---|---|
| Requirements, ADRs, reports, feasibility study | [`documentation/`](documentation/) |
| Shared parameters (single source of truth) | [`engineering/parameters/hx500.yaml`](engineering/parameters/hx500.yaml) |
| Parametric CAD (CadQuery) and CNC / 3D-print outputs | [`engineering/cad/`](engineering/cad/) |
| Aerodynamics, energy, structure, cost analysis (Python, pytest) | [`engineering/`](engineering/) |
| Flight and swarm software (Rust; Raspberry Pi CM5 + PX4) | [`software/crates/`](software/crates/) |
| Physics simulation, 20 scenarios, browser build | [`simulation/crates/`](simulation/crates/) |
| Replay viewer (three.js) | [`visualization/`](visualization/) |
| Project website and the film | [`site/`](site/) |
| Architecture guard and build tools | [`tools/`](tools/) |

Start reading here:

- [`documentation/explainer.md`](documentation/explainer.md): the idea, what was built and what was found, in plain words;
- [`documentation/feasibility.md`](documentation/feasibility.md): the feasibility study, demonstrator and full scale;
- [`documentation/roadmap.md`](documentation/roadmap.md): the staged hardware plan (nothing is built yet);
- [`CLAUDE.md`](CLAUDE.md): architecture rules and commands.

## Quick start

Needs Rust (stable) and Python 3.12; the CAD also needs the packages in `engineering/cad/requirements.txt`.

```sh
# simulation: every scenario, headless, with pass/fail per acceptance criterion
cargo run --release -p hexa-scenarios -- all --seed 1 --out OUT
cargo test --workspace

# replay viewer: serve the folder, then open http://127.0.0.1:8765/#s09
python -m http.server -d visualization 8765

# CAD: STEP, STL, DXF, drawings and mass properties into engineering/cad/out/
python -m venv .venv && .venv/Scripts/pip install -r engineering/cad/requirements.txt
.venv/Scripts/python engineering/cad/build_all.py

# engineering analysis, and the website
.venv/Scripts/python -m pytest engineering
.venv/Scripts/python site/build.py && python -m http.server -d site 8765

# the film (needs Chrome and ffmpeg, after site/build.py)
node site/film/render.mjs --out media/hexaswarm.mp4
```

On Linux and macOS use `.venv/bin/` instead of `.venv/Scripts/`.

## How it was built

The repository was written by AI agents (Claude Code) working under human direction, over a
few days in December 2026. What keeps it honest is the process:

- **Pull requests only.** Feature branches go into `main` through PRs (13 merged before this
  one). Each PR is reviewed by independent review agents that did not write the code, and every
  finding is fixed or answered before the merge.
- **No merge without green CI.** CI runs `cargo fmt`, `clippy -D warnings` and the Rust tests
  (183 `#[test]` functions), the Python analysis and site tests (132 test functions), all
  scenarios, the CAD build and the website build.
- **Architecture guards.** [`tools/arch_guard.mjs`](tools/arch_guard.mjs) enforces the layering
  in a hook and in CI: pure domain logic in `hexa-core`, controllers that see the world only
  through HAL traits, a simulation where lift comes from simulated rotor forces only, and a
  viewer that renders simulation state and contains no control logic.
- **Evidence labels.** Every number is labelled *calculated*, *assumed*, *simulated*, *measured*
  or *validated*; nothing is measured or validated yet, and the documents say so.
- **One source of truth.** CAD, analysis and simulation read the same parameter file; no number
  is copied by hand.

Size: about 15 000 lines of Rust and 10 000 lines of Python (tracked files, `wc -l`).

## Safety

HexaSwarm is an **experimental, unbuilt design**. Multirotors of this size are dangerous: the
downwash under a single module reaches strong-gale speed (about 23 m/s, calculated), and
spinning propellers cause serious injuries. Do not fly anything built from this repository
without the approvals your local aviation law requires, outside a safety net, near people, or
with a person or animal on board; within this project nothing flies without the project owner's approval. Nothing here is a certification, and no calculation has been
checked by measurement. See [SAFETY.md](SAFETY.md) and
[`documentation/engineering/safety.md`](documentation/engineering/safety.md).

## License

[MIT](LICENSE) © 2026 Max Aigner. Contributions are welcome: see [CONTRIBUTING.md](CONTRIBUTING.md).
