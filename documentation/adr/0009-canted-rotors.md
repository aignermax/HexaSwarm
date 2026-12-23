# ADR-0009: Canted rotors give the docked deck horizontal stiffness

Status: accepted (2026-12-23)

## Context

A docked module holds its height. The height loops keep the deck level, and a level deck of
upright rotors cannot push sideways. Only gravity, the vehicle's tyres and the wind move the
deck horizontally, and nothing pushes it back. The consequences, all *simulated*:

- In S10 a braked 2.5 kg vehicle shoves the deck by up to 0.13 m and creeps along with it at
  0.04 m/s (ADR-0008).
- A slow crossing pushes it by up to 0.2 m (S09, ADR-0007).
- In S12, a 2 m/s crosswind with 0.7 m/s gusts made the deck drift 1.2 m on seed 5, and the
  vehicle fell. At 3 m/s with 1 m/s gusts the deck ran away by 6.5 m on seed 1.

A multirotor normally moves sideways by tilting. A docked module cannot: tilting one module
tilts the deck, and a tilted deck under a vehicle is what the height loops are there to prevent.
Two earlier attempts to tilt the whole deck on purpose, with a structure-level translation loop,
coupled into the height loops and were dropped.

## Options

1. **Deck tilt translation loop.** Tilt the deck a little, as one body, to push it. It was
   tried twice and rejected, because it couples into the height loops and the vehicle.
2. **Moorings to the abutments.** These are passive and stiff, but they only work next to an
   abutment. A long road, or a road that moves, would still float in the middle.
3. **Canted rotors (partly fully actuated hexarotor).** Tilt some rotor axes sideways so that
   the module produces a horizontal force while staying level. This costs some vertical
   thrust, and the rotor-failure tolerance has to be checked again.

## Decision

Option 3. Rotors 0 to 3 are canted by 15° towards the tangent of the rotor circle, with signs
−, +, −, +. Rotors 4 and 5 stay upright, and the PPNNPN spin pattern is unchanged.

The pattern comes from a search over all balanced spin patterns × cant patterns (−1, 0, +1 per
rotor) at 20°, done with linear programmes and then checked at 12° to 20°. It runs in
`engineering/hexaswarm_eng/control/rotor_cant.py` (`search`), and its results are in
`results.json → control`. The search ranks the patterns by the number of single-rotor failures
after which the module keeps full roll, pitch and yaw control, and then by the smallest
sideways force the module can hold level in any direction:

| rotor set | sideways force, level, at hover (3.52 kg) | vertical thrust | full control after the failure of rotor … |
|---|---|---|---|
| upright | 0 N | 100 % | 0, 1, 2, 3 |
| **canted −+−+00 at 15° (chosen)** | **1.43 N** (0.41 m/s²) | **97.7 %** | **0, 3, 4, 5** |
| canted −+−+00 at 20° | 1.70 N | 96.0 % | 0, 3, 4, 5 |
| all six canted, alternating, 15° | 4.07 N | 96.6 % | 4, 5 |

Every value in the table is *calculated*. Alternating cant on all six rotors pushes harder but
keeps only two of the six single failures. The chosen set keeps four, the same number as the
upright set.

The cant angle is set by thrust-to-weight. 20° was simulated first and also passes every
scenario. With the 6S2P pack and the heavier rev A3 dock proposed in the CAD rework (3.59 kg,
T/W 2.07 upright), though, 20° drops T/W to 1.99, below REQ-PROP-002. At 15° it is 2.02 there,
and 2.06 with the present 6S3P pack. Below 14°, the module keeps full control after only two
single failures (12°: rotors 4 and 5).

The loads the deck has to resist are small against this. These estimates are *calculated*:

- the 2.5 kg vehicle braking at about 2.7 m/s² puts about 7 N into a deck of 8 to 16 modules,
  that is 0.5 to 0.8 N per module;
- a 3 m/s crosswind puts about 0.25 N on an edge module.

### Control

- **Allocation.** `hexa-flight` now allocates the full body wrench `[Fx, Fy, Fz, τx, τy, τz]`.
  When the request cannot be met, it gives up the sideways force first. If even zero sideways
  force cannot be held together with the torques (a canted rotor has failed), it drops the
  sideways rows and lets the module drift, so that the attitude is not lost.
- **Docked modules.** Docked modules (`FlightProfile::lateral_thrust`) keep a level attitude
  setpoint. They turn the horizontal output of the position loop into a sideways push, capped
  at their lateral authority, and the velocity integrator is capped at the same value.
- **Free modules.** Free modules push level up to the same limit and tilt only for the rest of
  the demand. Large moves still tilt, which gives far more acceleration than 0.41 m/s². Small
  corrections, such as the last centimetres of a docking approach, no longer wait for the
  attitude loop. The first version tilted free modules as before, and S02 then failed on seed 5
  (14.6 mm of misalignment at first contact, against 12 mm allowed; main had 6.6 mm). The hybrid
  version fixed that.
- **Decentralised.** Every module pushes its own share, m·a, so the structure accelerates as one
  body without a structure-level loop.

## Consequences

- **Thrust.** The module gives up 2.3 % of its vertical thrust (*calculated*):
  - thrust-to-weight falls from 2.11 to **2.06**. That still meets REQ-PROP-002 (≥ 2.0), and at
    the low end of the C_T range it drops to 1.83;
  - hover endurance falls from 11.7 to **11.3 min**;
  - the 2 g manoeuvre current at the reserve rises from 148 to **155 A**, against the 135 A
    rating. That widens the REQ-ELEC-004 violation, and the load-factor cap at the reserve
    falls from 1.91 to 1.87 g.

  `engineering/generated` and the engineering documents are updated.
- **Rotor-failure tolerance.** The set of tolerated single failures changes from {0, 1, 2, 3}
  to {0, 3, 4, 5}. S16 fails rotor 0, which is tolerated by both sets.
- **CAD.** The motor mounts of rotors 0 to 3 must be tilted by 15°. The tilt is tangential, so
  the rotor disk stays inside its duct, but tip clearance and the cut-out in the grating must
  be checked. This is open in the CAD model.
- **PX4 is *assumed*, not tried.** PX4's control allocation takes arbitrary rotor axes
  (`CA_ROTORn_AX/AY/AZ`) and computes a 6-row effectiveness matrix. Using the lateral rows
  needs a thrust setpoint with x and y components while the attitude is held. That is the
  fully actuated path; it has to be tried in SIH or SITL before the flight hardware relies on
  it.

## Results (simulated)

All 20 scenarios pass on seeds 1–5 at 15°. Deck drift, the largest mean offset of the docked
deck from its lattice:

| scenario | upright rotors (main) | canted 20° | canted 15° (chosen) |
|---|---|---|---|
| S10 stop-and-go, braked vehicle | 0.12–0.13 m, vehicle creeps 0.04 m/s | 0.013 m | 0.013 m, vehicle stands (≤ 0.013 m in 1 s) |
| S12 3 m/s crosswind, 1 m/s gusts | ran away (6.5 m, seed 1); 2 m/s failed on seed 5 (1.2 m) | 0.028–0.063 m | 0.059–0.126 m |
| S07 1 m/s and hard braking | – | 0.015 m | 0.015–0.016 m |

S12 returns to the catalogue at 3 m/s with 1 m/s gusts and a criterion of at most 0.15 m of deck
drift. At 15° the margin is small: seed 4 reached 0.126 m. At 20°, 4 m/s already failed
(0.21–0.37 m) and 5 m/s drifted 0.9–1.35 m, so the wind limit of the demonstrator deck is about
3 m/s. That is light air. A real road needs moorings or more lateral authority, and this ADR
does not claim more.

Capture accuracy improved as a side effect. In S02 the misalignment at first contact is at most
5.2 mm on seeds 1–5 (main: up to 7.1 mm, and 11.9 mm on seed 7), because free modules make the
final corrections level.
