# HexaSwarm – autonomous reconfigurable aerial infrastructure

Hexagonal flying modules dock to each other, form a load-bearing platform and keep
rebuilding it ahead of a vehicle that drives across: a flying road that recycles itself.

> **Status: preliminary engineering design and simulation.** Nothing here has been built,
> measured or flight-tested. The full-scale (1 800 kg car) case is a hypothesis under study,
> not a capability. Small, unoccupied demonstrators come first.

## What is in this repository

| Area | Path |
|---|---|
| Requirements, ADRs, reports | `documentation/` |
| Shared parameters (single source of truth) | `engineering/parameters/hx500.yaml` |
| Parametric CAD (CadQuery) and CNC / 3D-print outputs | `engineering/cad/` |
| Aerodynamics, energy, structure, cost analysis | `engineering/` |
| Flight & swarm software (Rust, runs on Raspberry Pi CM5 + PX4) | `software/crates/` |
| Physics simulation, scenarios, browser build | `simulation/crates/` |
| Interactive 3D app | `visualization/` |
| Animations rendered from simulation recordings | `animations/` |

Start here:

- `documentation/explainer.md`: the idea, what was built and what was found, in plain words;
- `documentation/feasibility.md`: the feasibility study, demonstrator and full scale;
- `documentation/roadmap.md`: the staged hardware plan (nothing is built yet);
- `visualization/`: the 3D replay viewer for the simulated scenarios.

See `CLAUDE.md` for architecture rules and commands.
