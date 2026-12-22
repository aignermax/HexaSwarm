# ADR-0001: Technology stack

Status: accepted (2026-12-22)

## Context

The swarm controller must run unchanged in software-in-the-loop (SIL), hardware-in-the-loop
(HIL) and on the module's embedded computer. It is safety-relevant, concurrent and
networked. The simulation must be deterministic, headless, faster than real time and also
interactive in a browser. CAD must be scriptable and produce STEP for the CNC mill.

## Decision

| Concern | Choice | Why |
|---|---|---|
| Flight / swarm software | **Rust** (edition 2024) | Memory safety without GC pauses, strong types for units and state machines, cross-compiles to aarch64 Linux (Raspberry Pi CM5) and to `wasm32` for the browser. One code base for SIL, HIL, target and the web app. |
| Low-level stabilisation on hardware | **PX4** on a Pixhawk-class FC | Mature attitude/rate control, ESC protocols, sensor drivers, failsafes. Reimplementing them is risk without benefit. The companion computer talks MAVLink (offboard). See ADR-0002. |
| Physics | **Rapier 3D** (Rust) with own rotor, dock, vehicle and sensor models | See ADR-0004. Deterministic (`enhanced-determinism`), runs in wasm, joints with stiffness/damping and readable impulses. |
| Inter-module messages | `serde` + `postcard` (compact, `no_std`-capable) over UDP | Small frames for 5–50 Hz traffic on Wi-Fi/mesh; same codec in sim network model. |
| Engineering analysis | **Python 3.12** + NumPy/SciPy/Matplotlib, pytest | Fast iteration on equations and plots; results traced to `hx500.yaml`. |
| CAD | **CadQuery 2.8** (OpenCascade) as primary; **SolidCraft** (Rust, MCP) for drawings/inspection | CadQuery is mature, scriptable, exports STEP/STL/DXF and computes mass properties. SolidCraft was evaluated as requested and is used where it adds value; its kernel is young (see ADR-0005). |
| Visualization | **three.js** in the browser, simulation compiled to **wasm** | Portable, shareable as a single link, no install. The visual state comes from the same Rust simulation. Unity was considered (below). |
| Animations | Recorded simulation runs rendered headless in Chrome, encoded with ffmpeg | Every frame derives from a simulation recording. |

## Considered and rejected

- **C++**: equal performance, weaker safety guarantees, more build friction on Windows + aarch64 + wasm.
- **C#/.NET**: good tooling, but GC and a heavier runtime on the CM5, and no clean wasm path for real-time physics.
- **Unity** for the interactive app: not installable/licensable unattended on this machine,
  closed engine, and it would tempt putting behaviour into MonoBehaviours (violates rule 5).
  A Unity front end can still be added later: it would consume the same recording/stream
  format (`hexa-sim::recording`).
- **ROS 2**: valuable on hardware for logging/tools; not used as the core bus because the
  swarm protocol must be deterministic in simulation and small on the radio. A ROS 2 bridge
  is a later option.

## Consequences

Two languages (Rust for running code, Python for engineering analysis). Shared numbers flow
through `engineering/parameters/hx500.yaml` and generated JSON, never by copy.
