# ADR-0007: Recycling road: ejector, withdrawal, movement authority

Status: accepted (2026-12-23)

All results in this ADR are *simulated* (S09, seeds 1–5). The ejector force and stroke, the
probe float and the lip are *assumed* design values; none of them is measured.

## Context

S09 is the road that lets the vehicle drive further than the platform is long. Modules behind
the vehicle leave, fly forward and dock ahead of it. Three things stopped the first version of
S09:

1. **A module could not back out of the structure.** A seated probe has about 0.3 mm of play.
   A multirotor has to tilt to push sideways, and that tilt jams the probe in its bore, so the
   leaving module dragged its neighbour along. A withdraw setpoint fixed in the world then fed
   back through the structure, which moved with it.
2. **The vehicle drove onto cells that were still being rebuilt.** At about 14 s per recycle
   and two modules per 0.504 m section, the road advances by about 0.04 m/s. A vehicle at
   cruise speed outruns it.
3. **The swarm worked in the nominal lattice, but the deck had drifted.** Under a braked
   vehicle the deck crept forward by several centimetres. Planning on nominal positions then
   misread the wheel positions and raised false emergencies.

## Decision

- **Ejector on every receptacle.** A spring plunger, 8 N over 6 mm, pushes the probe out
  whenever the owner's bolt is retracted. The withdraw stage ends once every engaged face
  shows a gap of 30 mm, or after 8 s.
- **The bolt stays back while a face is released.** In `Free` with intent `Release`, the latch
  output stays at Release, so the spring bolt cannot catch the probe again on its way out.
- **Angular play in the dock model.** An unlatched probe tilts freely within
  `PROBE_FLOAT / PROBE_LENGTH`. The play grows by `tan(cone half angle)` per metre of
  withdrawal. The cone resists only beyond the play, in proportion to how deep the probe still
  sits.
- **Withdrawal relative to the neighbours.** A leaving module withdraws along the negated sum
  of its engaged face normals. Its setpoint moves with the face-camera anchor of the
  neighbours, so the module follows a drifting structure instead of pulling against it.
  Aborted dockings back out the same way. A neighbour whose partner reports `Failed` releases
  its bolt even if the faces never latched.
- **The insertion stroke tracks the pocket** with a 0.5 s time constant. Without this, a
  structure that drifted 3 cm during the stroke made the insertion time out and align again.
- **Seated whenever every target face bears load**, in any insertion phase.
- **Movement authority.** The coordinator publishes the station up to which every cell is
  ready. A cell is ready when a module is present, no face is unloading, unlocking or
  departing, and the module has enough load-bearing neighbours. A module that has not been heard from counts
  only by its heard neighbours' faces that report a load-bearing link to it. That covers a
  radio loss (S14, S15), but not a module that dropped out: once that happens, those
  neighbours' faces fault. The vehicle proceeds only while
  `front + v²/2a + margin` stays below that station, and only while the grant is fresh (1 s).
  How the message reaches the vehicle is not modelled yet; the runner reads it from telemetry.
- **Deck offset.** Wheel positions, eligibility and the authority are shifted by the deck's
  measured offset from the lattice: the mean over modules that hold a slot and bear load. The
  load feed-forward stays on lattice positions. Shifting it too made the feed-forward late, and
  the vehicle stuck at the deck entry.
- **A latched failure holds the slot it is caught in.** If a recycle fails while the module is
  still engaged, it holds whichever of its two slots (from, to) its engaged partners surround.
- **Abutment gap per scenario.** The first row leaves along its bisector, towards the
  abutment, so S09 keeps 40 mm between the abutment and the first row. The wheels cross that
  gap on a flush lip that reaches 80 mm onto the modules: on the demonstrator, a flap hinged at
  the abutment. Static crossings keep the 4 mm dock gap.

## Results (simulated)

| seed | travel (needed 4.11 m) | recycles (needed 3) | max tilt |
|---|---|---|---|
| 1 | 4.32 m | 5 | 2.03° |
| 2 | 4.50 m | 6 | 2.59° |
| 3 | 4.66 m | 8 | 2.73° |
| 4 | 4.91 m | 6 | 2.46° |
| 5 | 4.78 m | 7 | 2.25° |

Seeds 2 and 3 run in `tests/recycling.rs`; CI's scenario job runs seed 1.

## Rejected

- **A horizontal loop through the structure's lever arms.** Tried twice. S02 failed and the
  slow crossing tilted 5.4°.
- **Resetting only the flight controller's horizontal integrator on undocking.** This alone
  made withdrawals worse. It is kept, because a wound-up integrator would tilt a free module,
  but the ejector is what fixed the withdrawal.

## Open finding: a floating deck has almost no horizontal stiffness

A level deck cannot push sideways. Every module's height loop keeps the deck level, so the
deck's horizontal position is held only by the small roll and pitch torques of each module.
A vehicle crawling onto the deck (S06 at 0.02 m/s) shoved the platform forward by up to
0.2 m. This happens on main as well: 0.18 m. There the abutment is 4 mm away and acts as a
backstop. Behind a 40 mm gap, the same surge opened a hole for a wheel.

Candidate remedies, not yet evaluated:
- canted rotors, which give direct horizontal force;
- a deck-tilt translation loop with its own stability analysis;
- moorings that latch the first row to the abutment while the vehicle is near the entry.

Until one of them is validated, the abutment gap and the lip are a simulation-only
arrangement, not a design claim.

## Follow-ups

- CAD: an ejector cam on the latch actuator (`feat/cad-module`).
- A radio message for the movement authority, with loss and latency.
- Throughput: the first recycle starts late (about 47 s), and each recycle takes about 14 s.
