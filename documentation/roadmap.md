# Hardware roadmap: from the simulation to a flying demonstrator

Status: proposal (2026-12-23). **Nothing in this repository has been built, measured or flown.**
Every capability below is *calculated* or *simulated* today. This roadmap says what to build,
in which order, and which measurement turns each model into a *measured* or *validated* one.

**Approval rule.** No step on this page orders parts, starts manufacturing or powers hardware
without explicit approval from the project owner. Each stage ends at a gate, and a gate is
passed only when its measurements are recorded in the repository.

Safety rules for every stage (REQ-SAFE-001, REQ-SAFE-002):

- Unoccupied only. Nobody stands on the platform, and nobody stands under it.
- The stages follow REQ-SAFE-002: bench, then a tethered single module, then a tethered pair,
  then 7 modules in a netted cage, then a payload.
- Every powered test has a hardware kill switch on the battery side, a second person as safety
  observer, eye protection, and propellers off for all software tests.
- The downwash of one module reaches about 23 m/s (calculated, `documentation/engineering/safety.md`).
  Stand at least 3 m away from a running module, and further from a group of them
  (a decision, not a calculated distance).

## Stage 0: parts and bench (one module, propellers off, then on a thrust stand)

What to build:

- one motor + ESC + propeller set on a thrust stand;
- the Pixhawk 6C Mini and the CM5 carrier on the bench;
- one aluminium arm and the motor mount with its 10° cant (CAD, ADR-0009), milled in-house;
- one printed duct segment.

What to measure, and which model it checks:

| measurement | model it checks | today's value |
|---|---|---|
| thrust and electrical power against RPM, with and without the deck grating | propeller model and grating loss (`documentation/engineering/propulsion.md`) | calculated: 5.95 N per rotor at 954 W per module in hover |
| ESC current at full throttle; pack voltage sag | electrical model (`documentation/engineering/electrical.md`) and REQ-ELEC-004 | calculated: 142 A for a 2 g manoeuvre against the 90 A pack rating, violated; capped in software at 1.40 g |
| reaction torque per newton of thrust | yaw authority, `yaw_k` | calculated: 0.0106 m |
| motor and ESC temperature after 10 min at hover thrust | thermal margin | not modelled |
| the HAL against PX4 in SITL, then against the real Pixhawk on the bench, propellers off | `hexa-hal-px4`: arming, offboard, setpoints, failsafe timeout | in development: unit tests against a fake PX4 (PX4 adapter PR) |

Gate 0:

- measured thrust and power are within ±15 % of the model, or the model is updated and
  every downstream number is regenerated;
- the current problem of REQ-ELEC-004 is closed on the bench: the load-factor cap of 1.40 g
  (`battery_model.load_factor_cap`, calculated limit 1.41 g at the reserve) is implemented in
  the flight software and keeps the measured pack current under 90 A.

## Stage 1: one module, tethered

What to build: one complete HX-500 module (BOM in `engineering/cad/`) with 6S2P pack, flight
controller, companion computer and one dock face with a latch.

Tests, each on a short tether in a netted area:

1. Hover with PX4's own controller. Check the attitude tuning against the inertia from CAD.
2. Fully actuated mode. Hold the attitude level and push sideways with the canted rotors.
   This path is *assumed* for PX4 and has never been tried (ADR-0009).
   Measure the sideways force at hover against the calculated 2.6 N (ADR-0009, at 3.52 kg).
3. Rotor failure. Stop one tolerated rotor (0, 1, 4 or 5) in flight on the tether.
   Measure the attitude excursion and the stray sideways push against the calculated
   2.6–3.0 N.
4. Hover endurance to the 20 % reserve against the calculated 7.1 min (5.7 min at end of life).

Gate 1:

- the module hovers stably on the tether with the HexaSwarm software in the loop (offboard);
- the lateral push works on PX4, or the docked-deck design falls back to moorings
  (ADR-0009 option 2), and the scenarios are re-run with that change;
- a single tolerated rotor failure does not drop the module.

## Stage 2: two modules, docking

What to build: a second module and a docking test stand. The stand holds one module rigidly at
hover height, so the other can dock to a fixed target first.

Tests:

1. Docking by hand on the bench. Measure the cone capture range (REQ-DOCK-001: 12 mm, 5°,
   calculated), the latch holding force (REQ-DOCK-002: ≥ 400 N) and the release force.
2. Docking in flight to the fixed stand: first in still air, then with a fan. Compare the
   misalignment at first contact with S02 (simulated 1.0–7.4 mm, at most 11.0 mm over
   16 seeds).
3. Two flying modules, both on tethers. The second docks to the first, then they undock again.
4. Fiducial camera and UWB ranging against ground truth, using a tape measure and the
   motion-capture or camera rig available. These sensors only exist as models in the
   simulation today.

Gate 2: ten consecutive dockings without a missed capture, and dock loads within REQ-DOCK-005
(≤ 300 N, ≤ 8 N·m) as read from the load cells.

## Stage 3: seven modules in a netted cage

What to build: five more modules, a netted cage at least 6 × 6 × 4 m, and a ground station
that records the telemetry that `hexa-node` already produces.

Tests:

1. Assembly from the ground (S03): coordinator election, slot assignment, docking one by one.
2. Radio loss and coordinator failover on a hovering platform without a vehicle. Measure the
   failover time against REQ-SW-004 (≤ 1.0 s). S14 and S15 simulate this with a vehicle on the
   road; a vehicle-free variant has to be added to the catalogue first.
3. Platform level and height under a static weight moved by hand on a pole (REQ-SYS-003).
4. Elastic modes: tap the docked platform and measure the first mode against the calculated
   2.9 Hz for 19 modules (7 modules: higher). This mode lies inside the attitude-control
   bandwidth, which is a known open risk.
5. Crosswind with a fan wall on the empty platform. S12 simulates 3 m/s with the vehicle
   crossing (deck drift 0.02–0.03 m); an empty-platform variant has to be added first.

Gate 3: S03 and the vehicle-free failover and crosswind variants reproduced in the cage, with
measured values recorded next to the simulated ones, and no module lost.

## Stage 4: payload, the 1:10 vehicle

What to build: the 2.5 kg remote-controlled vehicle (`engineering/parameters/hx500.yaml`, vehicle
section), an abutment and a bridging plate, as in the simulation.

Tests, inside the cage:

1. The vehicle drives across a static platform of 12 modules, a 3 m road (S06, S07).
2. Stop-and-go with braking (S10).
3. Rotor failure under the vehicle (S16).
4. Radio loss and coordinator failover with the vehicle on the road (S14, S15), and the
   crosswind crossing (S12).
5. Only after all of these pass: the recycling road (S09), with rear modules leaving and
   re-docking ahead. This is the hardest test and the last one.

Gate 4: S06, S07, S10, S12, S14, S15 and S16 pass on hardware with measured values. S09 is attempted only
after that.

## What this roadmap does not include

- **A full-scale (1 800 kg car) system.** The feasibility study shows it does not close with
  today's cells for any useful hover time (`documentation/feasibility.md`, calculated). Any
  person-carrying or vehicle-carrying operation at full scale would need independent safety
  verification and certification, which is out of scope here.
- **Outdoor flight.** Outdoor flight needs the local aviation authority's rules (in the EU, the
  open or specific category under EASA rules) and a separate risk assessment.

## Rough cost and effort (assumed)

| stage | modules | hardware (assumed) | effort (assumed) |
|---|---|---|---|
| 0 bench | parts of 1 | about 600 EUR | 2–3 weeks |
| 1 tethered module | 1 | one module, see the CAD BOM | 3–4 weeks |
| 2 docking | 2 + stand | + one module, stand material | 4–6 weeks |
| 3 cage, 7 modules | 7 | + five modules, net and frame | 6–8 weeks |
| 4 vehicle | 8–16 | + up to nine modules, the vehicle | 6–10 weeks |

The module price comes from the CAD BOM (`engineering/cad/`), which is a list-price estimate.
Prices change; the BOM is the source.
