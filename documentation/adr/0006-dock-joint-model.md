# ADR-0006: Latched dock joint as an explicit spring-damper

Status: accepted (2026-12-23)

All numbers in this ADR are *simulated*. The joint properties they use are *assumed*: nothing
here has been measured.

## Context

A latched dock was modelled as a Rapier `FixedJoint` with `softness`. Rapier takes a single
natural frequency and damping ratio for all six axes and scales them by the solver's projected
inertia. This project derived the frequency from the translational stiffness, so
`docking.stiffness_rotational` from `hx500.yaml` was never read.

In a probe on the old model (one module with its rotors off, hanging from its neighbour), the
joint's bending stiffness M/θ fell from about 580 N·m/rad at 0.01° to 49 N·m/rad at 3.6°, with
the moment saturating near 3 N·m. The yaml specifies 300 N·m/rad.

The error only showed once the CAD mass properties went into the scenarios:
- the mass properties (3.35 kg) and ζ = 0.15 come from `feat/cad-module`, commit 6a5685f;
- on the old joint, every loaded crossing (S06, S07, S14, S16, S17) tilted beyond the 5° limit;
- where the pass line sat depended strongly on ζ:

| ζ | max module tilt (old joint, CAD mass, seeds 1–2) |
|---|---|
| 0.15 | 13–22° (fail) |
| 0.30 | 6–9° (fail) |
| 0.40 | 5.3° (fail) |
| 0.50 | pass, except S13 at 5.2° |
| 0.70 | pass |

Left unchanged, this would have sent the dock design after a high-damping joint for a problem
that lay in the model.

## Decision

A latched link is an explicit 6-DoF spring-damper between the two face anchors:

- force on the probe: k_t · e + c_t · Δv
- torque on the probe: k_r · θ + c_r · Δω
- the receptacle gets the opposite force and torque;
- k_t and k_r come from `hx500.yaml`;
- c_t = 2ζ·√(k_t·m/2) and c_r = 2ζ·√(k_r·I/2).

The cone contact before latching is unchanged. The link loads used for sensing and pull-out are
this force law, no longer a solver impulse.

**Stability limit.** The forces are applied once per physics step (semi-implicit Euler, dt =
1 ms), with up to 6 links on one body. The translational damper acts at the face anchor, half a
pitch from the centre, so it also damps tilt. Its mode mass is therefore
1 / (2/m + 2·h²/I), not m/2.

- The damping is clamped to n · c · dt / m_mode ≤ 1 (`explicit_lock_damping` in `world.rs`).
- Without the clamp, ζ = 0.7 at k_t = 5·10⁴ N/m or k_r = 2·10³ N·m/rad explodes: S04 breaks
  12 links and crashes 5 modules.
- `hexa-scenarios/tests/dock_parameter_corners.rs` runs S04 at those two corners. It fails
  without the clamp and passes with it.
- Springs that are unstable on their own (n · k · dt² / m_mode ≥ 2) panic with a message to
  reduce dt.

Consequence: above the limit, the joint is less damped than `damping_ratio` asks. At the nominal
values this does not happen at ζ = 0.15. At ζ = 0.7 the clamp is active, and the effective tilt
damping is about half the nominal value.

## Consequences

All 12 scenarios (S01–S07, S13–S17), seed 1, on this branch. For the CAD rows,
`module_mass_properties.json` is taken from 6a5685f; otherwise each row uses the yaml of this
branch with the values shown.

| Mass | k_t (N/m) | k_r (N·m/rad) | ζ | Result |
|---|---|---|---|---|
| fallback 2.4 kg | 2·10⁴ | 300 | 0.70 (repo nominal) | 12/12 |
| CAD 3.35 kg | 2·10⁴ | 50 | 0.05, 0.15, 0.25, 0.70 | 12/12 each |
| CAD 3.35 kg | 2·10⁴ | 300 | 0.05, 0.15, 0.25, 0.70 | 12/12 each |
| CAD 3.35 kg | 2·10⁴ | 2000 | 0.05 | **2/12** (S03–S07, S13–S17 fail) |
| CAD 3.35 kg | 2·10⁴ | 2000 | 0.15, 0.25, 0.70 | 12/12 each |
| CAD 3.35 kg | 1·10⁴, 5·10⁴ | 300 | 0.15 | 12/12 each |

S06 at the repo nominal values:
- tilt 1.06°;
- height error 24 mm;
- link force ≤ 23.9 N;
- link moment ≤ 1.28 N·m.

S06 with the CAD mass at k_t 2·10⁴, k_r 300, ζ 0.15:
- tilt 0.78°;
- height error 14 mm;
- link force ≤ 17.3 N;
- link moment ≤ 1.41 N·m.

Design constraint from the table: a stiff rotational joint (k_r near 2000 N·m/rad) needs ζ ≥
0.15. The elastomer float's damping estimate (0.15) meets that only just. Below that stiffness
the result does not depend on ζ.

The bench test of a two-module joint stays on the hardware plan:
- stiffness about all axes;
- damping from a ring-down.

Its results replace the assumed values and this table.

Rapier's readable joint impulses (ADR-0001, ADR-0004) no longer matter for the docks: their
loads come from the force law above.
