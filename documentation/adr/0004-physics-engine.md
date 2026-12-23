# ADR-0004: Physics simulation engine

Status: accepted (2026-12-22)

## Criteria and evaluation

| Criterion | Rapier 3D | MuJoCo | Project Chrono | Gazebo (Harmonic) | Unity PhysX |
|---|---|---|---|---|---|
| Multibody + dynamic constraints at runtime | joints added/removed any step, per-axis stiffness/damping motors | excellent, but model topology is fixed at compile (equality constraints can be toggled) | excellent | via plugins | yes |
| Vehicle / tyre | own raycast suspension model (here) | own | best (Chrono::Vehicle, tyre models) | basic | WheelCollider |
| Force measurement on joints | joint impulses readable (docks use their own force law, ADR-0006) | yes | yes | yes | limited |
| Distributed controller integration | same language, in-process or UDP | C API / Python | C++ / Python | ROS 2 | C# |
| Deterministic, headless, faster than real time | yes (`enhanced-determinism`, cross-platform) | yes | yes | mostly | not guaranteed |
| Runs in the browser | **yes (wasm)** | wasm port exists, immature | no | no | WebGL build, licence |
| Install without admin on Windows, CI on Linux | cargo only | pip | heavy build | heavy | licence + editor |

## Decision

Rapier 3D, with HexaSwarm's own models on top: rotor thrust/torque with motor lag and
saturation, compliant 6-DoF dock joints with force limits and breakage, raycast vehicle
whose wheel contact forces are applied equal-and-opposite to the deck body under each
wheel, sensor noise/latency/quantisation, and a lossy, delayed network.

Chrono is the better tyre-dynamics engine; if tyre fidelity becomes a deciding question at
full scale, the vehicle model can be cross-checked against Chrono::Vehicle offline.
