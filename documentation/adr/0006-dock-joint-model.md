# ADR-0006: Latched dock joint as an explicit spring-damper

Status: accepted (2026-12-23)

## Context

A latched dock was modelled as a Rapier `FixedJoint` with `softness`. Rapier takes a single
natural frequency and damping ratio for all six axes, and this project derived the frequency
from the translational stiffness. Two consequences only became visible once the CAD mass
properties (3.35 kg) and the elastomer damping estimate (ζ ≈ 0.15) went into the scenarios:

- `docking.stiffness_rotational` from `hx500.yaml` was never used. The joint's rotational
  stiffness came out of the solver's effective inertia. In S06 the measured joint moments were
  about 2 N·m at an 11° relative tilt, roughly 10 N·m/rad against the 300 N·m/rad specified.
- The scenario results then depended on ζ in a way the hardware question does not justify:

  | ζ | S06/S07/S14/S16/S17, max module tilt |
  |---|---|
  | 0.15 | 13–22° (fail) |
  | 0.30 | 6–9° (fail) |
  | 0.40 | 5.3° (fail) |
  | 0.50 | pass, except S13 at 5.2° |
  | 0.70 | pass |

  This would have sent the dock design after a high-damping joint for a problem that was in
  the model.

## Decision

A latched link is an explicit 6-DoF spring-damper between the two face anchors:

- force = k_t · e + c_t · Δv
- torque = k_r · θ + c_r · Δω
- k_t and k_r come from `hx500.yaml`.
- c = 2ζ·√(k·m_eff) and 2ζ·√(k_r·I_eff), with the effective mass and inertia of one module
  against its neighbour (half its own).

The cone contact before latching is unchanged. Link loads for sensing and pull-out are the
spring-damper force itself, not a solver impulse. At dt = 1 ms the fastest pair (6 links on
one body, k_t = 5·10⁴ N/m) has ω·dt ≈ 0.4, well inside the explicit integrator's stability.

## Consequences

Sensitivity with the CAD mass, all 12 scenarios (S01–S07, S13–S17), seed 1:

| k_r (N·m/rad) | ζ | Result |
|---|---|---|
| 50 | 0.05 | 12/12 |
| 50 | 0.15 | 12/12 |
| 100 | 0.05 | 12/12 |
| 100 | 0.15 | 12/12 |
| 300 | 0.05 | 12/12 |
| 300 | 0.15 | 12/12 |

k_t = 1·10⁴ and 5·10⁴ N/m (the range in `hx500.yaml`) at k_r = 300, ζ = 0.15: 12/12.

S06 at the nominal values (k_t 2·10⁴, k_r 300, ζ 0.15):
- max module tilt 0.78°;
- height error 14 mm;
- link force ≤ 16.5 N;
- link moment ≤ 1.4 N·m.

These results are *simulated* with *assumed* joint properties. No joint stiffness or damping
has been measured yet. The bench test of a two-module joint (stiffness about all axes,
damping from a ring-down) stays on the hardware plan; its results replace the assumed values.
