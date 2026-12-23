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
3. **Canted rotors (fully actuated hexarotor).** Tilt the rotor axes sideways so that
   the module produces a horizontal force while staying level. This costs some vertical
   thrust, and the rotor-failure tolerance has to be checked again.

## Decision

Option 3. **All six rotors are canted by 10° towards the tangent of the rotor circle,
alternating + − + − + −, and the spin pattern changes from PPNNPN to PPNPNN.**

### How it was chosen

Every value in this section is *calculated* with linear programmes over the rotor
effectiveness matrix. The code is `engineering/hexaswarm_eng/control/rotor_cant.py`, and the
results are in `results.json → control`. A pattern has to pass four checks:

1. **It cancels at equal thrust.** The sideways parts of the canted rotors add up to zero. Then
   hover costs only cos c of the thrust. `level_thrust_factor` checks this: it is the largest
   vertical thrust the module can make level, with zero sideways force and zero torque.
2. **It pushes sideways in every direction**, level and at hover (`lateral_authority`).
3. **It keeps full roll, pitch and yaw control after as many single rotor failures as
   possible.** With only five rotors left, no pattern can also hold the two sideways rows, so
   the module then has to accept a stray sideways push, and `stray_force_after_failure` gives
   its smallest value.
4. **It keeps thrust-to-weight ≥ 2.0** (REQ-PROP-002) with both pack options considered at the
   time: 6S3P at 3.52 kg, and 6S2P at 3.59 kg with the rev A3 dock that the CAD rework proposed.
   With the rev A3 dock, 6S3P would make the module 4.08 kg; the pack became 6S2P (3.59 kg).
   See the addendum under Consequences.

| rotor set | sideways force, level (3.52 kg) | max. vertical thrust, level | full control after failure of rotor … | stray push after such a failure (\|Fx\| + \|Fy\|) |
|---|---|---|---|---|
| upright, PPNNPN (main) | 0 N | 100 % | 0, 1, 2, 3 | 0 N |
| first try: −+−+00 at 15°, PPNNPN | 1.43 N | **81 %** | 0, 3, 4, 5 | 2.1–2.9 N |
| **alternating 10°, PPNPNN (chosen)** | **2.62 N** (0.74 m/s²) | **97.4 %** (hover 98.5 %) | **0, 1, 4, 5** | **2.9–3.0 N** |
| alternating 12°, PPNPNN | 3.2 N | 96.9 % | 0, 1, 4, 5 at 3.52 kg; only 0, 5 at 3.59 kg | – |

The first try had passed review in the simulation, but it was wrong. Its four canted rotors do
not cancel at equal thrust. Held level, two of them must run at half thrust, and the module
keeps only 81 % of its thrust, against the 97.7 % (the mean cosine) first written here. The PR
review caught it, and check 1 now guards against it. Four-rotor patterns that do cancel (canted
in opposite pairs) cannot push sideways at all at zero torque. Only a cant on all six rotors
both cancels and pushes. With PPNPNN it keeps four of the six single failures, as many as the
upright set, up to 10° at both masses. At 12°, the heavier module keeps only two.

The loads the deck has to resist are small against 2.6 N per module. These estimates are
*calculated*:

- the 2.5 kg vehicle braking at about 2.7 m/s² puts about 7 N into a deck of 8 to 16 modules,
  that is 0.5 to 0.8 N per module;
- a 3 m/s crosswind puts about 0.25 N on an edge module.

### Control

- **Allocation.** `hexa-flight` now allocates the full body wrench `[Fx, Fy, Fz, τx, τy, τz]`.
  It works through the tiers below in order:
  1. it meets all six rows, scaling down the requested sideways force as far as needed;
  2. it holds zero sideways force and scales down yaw;
  3. only when that fails too, which happens after any single rotor failure, it meets thrust
     and the torques exactly and *minimises* the sideways force in the null space that is left.
     This works for the tolerated failures (rotors 0, 1, 4, 5);
  4. when not even zero yaw torque fits together with thrust, roll and pitch, it lets yaw go and
     keeps thrust, then roll and pitch, as far as they fit. Yaw is only steered towards its
     request, and the module may spin. This happens after a failure that is not tolerated
     (rotors 2, 3), and after a tolerated one near full thrust (above about 1.8 × hover).
     With rotor 2 or 3 out, zero yaw torque fits only up to about 92 % of the hover thrust.

  The allocator never delivers more thrust than requested. Earlier versions did, by up to
  50 % after a rotor 2 or 3 failure, and gave up roll and pitch before yaw; the PR reviews
  found both. The tests compare it with the LP optimum: roll and pitch match it within
  2.4·10⁻⁴.

  With one rotor out, that null space is one-dimensional, and the allocator solves it exactly:
  it takes the interval of the line that keeps every rotor in bounds. The bound-pinning
  heuristic alone missed feasible solutions there. The tests compare the allocator with the LP
  results.
- **Docked modules.** Docked modules (`FlightProfile::lateral_thrust`) keep a level attitude
  setpoint. They turn the horizontal output of the position loop into a sideways push, capped
  at their lateral authority, and the velocity integrator is capped at the same value.
- **Free modules.** Free modules push level up to the same limit and tilt only for the rest of
  the demand. Small corrections, such as the last centimetres of a docking approach, therefore
  no longer wait for the attitude loop.

  The first version tilted free modules as before. S02 then failed on seed 5, with 14.6 mm of
  misalignment at first contact against 12 mm allowed (main had 6.6 mm). The hybrid version
  fixed that.
- **After a rotor failure.** The lateral authority is recomputed when a rotor fails. It drops to
  zero, so a free module tilts again and can lean against the stray push of about 3 N, a tilt
  of about 5°. A docked module is held by its neighbours.
- **Decentralised.** Every module pushes its own share, m·a, so the structure accelerates as one
  body without a structure-level loop.

## Consequences

- **Thrust** (*calculated*). The module gives up 1.5 % of its hover thrust and 2.6 % of its
  maximum thrust. At the 3.52 kg of this decision:
  - thrust-to-weight falls from 2.11 to 2.05; at the low end of the C_T range it drops to 1.82;
  - hover endurance falls from 11.7 to 11.4 min;
  - the 2 g manoeuvre current at the reserve rises from 148 to 152 A, against the 135 A
    rating, and the load-factor cap at the reserve falls from 1.91 to 1.88 g.

  With the 3.59 kg 6S2P module of the addendum below: T/W **2.02** (REQ-PROP-002 met), 7.1 min
  to the reserve; the 2 g manoeuvre would draw 142 A at full charge against the 90 A rating, so
  the load factor is capped at 1.40 (the pack allows 1.41 g at the reserve).
  `engineering/generated` and the engineering documents carry these values.
- **Rotor-failure tolerance.** The set of tolerated single failures changes from {0, 1, 2, 3}
  to {0, 1, 4, 5} at 3.52 kg and at the 3.59 kg of the 6S2P design (a 4.08 kg 6S3P module would
  keep only {0, 5}, addendum below). After a tolerated failure the module must accept a stray sideways push of
  2.6–3.0 N (the vector the allocator minimises; the table gives the |Fx| + |Fy| optimum). S16 fails rotor 0, which is
  tolerated by both sets.
- **The spin pattern changes** (PPNNPN to PPNPNN). This replaces the choice in the ADR-0003
  addendum. On the hardware it means swapping the propeller handedness and motor direction of
  rotors 3 and 4.
- **CAD.** Every motor stands on a canted seat HX-AL-09, tilted by 10° about its arm axis,
  alternating, built from `geometry.rotor_cant` (`engineering/cad/rotor_mount.py`,
  `parts/motor_seat.py`). One seat part serves all six rotors: on the "−" rotors it is turned by
  180° about the rotor axis. The seat shifts the motor base 4.08 mm tangentially, so that the
  propeller hub stays on the duct axis. Blade-tip clearances (*calculated*,
  `engineering/generated/rotor_mounts.json`, tested in `test_cad_rotor_mount.py`): 8.0 mm to the
  duct wall at the radial tips (the documented minimum, `geometry.rotor_tip_clearance_min`;
  9.2 mm at the tangential tips), 33.3 mm to the underside of the grating, 14.2 mm to the
  exhaust guard; the tips move ±13.2 mm up and down. Without the tangential shift the duct-wall
  clearance would drop to 5.1 mm. The seats add 0.087 kg to the CAD module.
- **PX4 is *assumed*, not tried.** PX4's control allocation takes arbitrary rotor axes
  (`CA_ROTORn_AX/AY/AZ`) and computes a 6-row effectiveness matrix. Using the lateral rows
  needs a thrust setpoint with x and y components while the attitude is held. That is the
  fully actuated path; it has to be tried in SIH or SITL before the flight hardware relies on
  it.

### Addendum 2026-12-23: the pack and the module mass

The CAD rev A3 dock weighs 0.118 kg per face, against the 0.025 kg the analysis had assumed.
With 6S3P the module would be 4.08 kg, with 6S2P it is 3.59 kg (analysis). The checks above
then give (*calculated*, `results.json → control` for 3.59 kg; 4.08 kg from the same LP):

| alternating 10°, PPNPNN | 6S2P, 3.59 kg (chosen) | 6S3P, 4.08 kg |
|---|---|---|
| thrust-to-weight | **2.02** | 1.77 |
| sideways force, level | 2.66 N (0.74 m/s²) | 2.46 N (0.60 m/s²) |
| full control after failure of rotor … | **0, 1, 4, 5** | 0, 5 |
| stray push after such a failure | 2.9–3.1 N | 3.7 N |

At 4.08 kg the chosen set would keep full roll, pitch and yaw control after only two of the six
single rotor failures, no more than the upright set keeps at that mass ({0, 3}; at 3.59 kg the
upright set keeps {0, 1, 2, 3}). This, with T/W 1.77, decided the pack: 6S2P
(`documentation/engineering/electrical.md` section 1), which keeps the four tolerated failures
of this ADR. S16 fails rotor 0, which is tolerated with either pack.

## Results (simulated)

All 20 scenarios pass on seeds 1–5 with the chosen set. Deck drift is the largest mean offset of
the docked deck from its lattice:

| scenario | upright rotors (main) | first try −+−+00, 15° | alternating 10° (chosen) |
|---|---|---|---|
| S10 stop-and-go, braked vehicle | 0.12–0.13 m, vehicle creeps 0.04 m/s | 0.013 m | vehicle stands (1.86 m at 7 s, 1.85 m at 8 s) |
| S12 3 m/s crosswind, 1 m/s gusts | ran away (6.5 m, seed 1); 2 m/s failed on seed 5 (1.2 m) | 0.059–0.126 m | **0.020–0.029 m** |
| S12 at 4 m/s | – | – | 0.026–0.072 m |
| S12 at 5 m/s | – | – | runs away (1.0–7.6 m) |

S12 is in the catalogue at 3 m/s with 1 m/s gusts and a limit of 0.15 m of deck drift. The
simulated wind limit of the demonstrator deck is about 4 m/s. That is still light air; a real
road needs moorings or more lateral authority, and this ADR does not claim more.

### Capture accuracy and the paused stroke

S02 showed that the docking capture was sensitive to the rotor set for a reason that has little
to do with it. During the insertion stroke the module follows the pocket only slowly. When a gust
moves the partner by a centimetre, the module can meet the cone up to 18 mm off, against a
capture range of 12 mm. That happened on 2 or 3 of 16 seeds with every variant tried, the
upright rotors included (11.9 mm on seed 7 on main).

The stroke now pauses before contact while the measured misalignment is above 1.5 × the
alignment threshold, that is 9 mm (`hexa-drone/src/insertion.rs`). It goes on once the module
has caught up. With the pause, S02 passes on all 16 seeds tried: at most 11.0 mm, and 1.0–7.4 mm
on seeds 1–5.

A free module (and a module alone in its slot, which nothing stops from tilting) pushes level up
to its lateral authority and tilts for the rest of the demand. Tilt only, without the push, was
tried as well and gave the same S02 spread (at most 11.6 mm).
