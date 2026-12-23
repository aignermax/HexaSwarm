# HexaSwarm system requirements

Status: preliminary, revision A. Each requirement has an ID, a measurable criterion and the
artefact that verifies it (V: test, A: analysis, S: simulation scenario, I: inspection).
Two configurations are distinguished:

- **HX-500 demonstrator**: 500 mm modules, payload a 1:10 RC car (≈2.5 kg). Manufacturable
  with a 3-axis aluminium CNC mill and an FDM printer. Unoccupied, tethered/netted test area only.
- **Full scale**: 1 800 kg passenger car. Treated as a hypothesis; the feasibility study
  (`documentation/feasibility.md`) decides what would be needed.

## Mission / system

| ID | Requirement | Criterion | Verify |
|---|---|---|---|
| REQ-SYS-001 | A vehicle can drive across a platform formed by docked modules | S06/S07 pass: vehicle reaches far edge, no wheel leaves a load-bearing module; also under a dropped load (S08), stop-and-go (S10) and on a 60° bend (S11) | S |
| REQ-SYS-002 | Platform reconfigures while loaded: rear modules leave, fly round, re-dock ahead | S09: ≥ 3 recycle cycles, vehicle travel ≥ 3 module pitches beyond initial platform | S |
| REQ-SYS-003 | Platform stays level under moving load | roll/pitch of platform ≤ 5° (demonstrator), deck height error ≤ 0.10 m; deck stays within 0.15 m of its lattice in a 3 m/s crosswind with 1 m/s gusts (S12, canted rotors, ADR-0009) | S |
| REQ-SYS-004 | Single-fault tolerance | any one rotor, one dock joint or one module radio may fail without vehicle drop | S16/S17/S14 |
| REQ-SYS-005 | Depleted module is replaced in flight | S19: module below reserve SOC leaves and a charged module takes its slot. Edge modules only: with fixed probes an interior module is trapped (ADR-0008) | S |
| REQ-SYS-006 | Controlled emergency behaviour | S20: on unrecoverable fault, platform descends ≤ 1.0 m/s, vehicle brakes, no module leaves | S |

## Mechanical (MECH)

| ID | Requirement | Criterion | Verify |
|---|---|---|---|
| REQ-MECH-001 | Hexagonal module, flat-to-flat 0.50 m (demonstrator) | CAD dimension | I |
| REQ-MECH-002 | Continuous load-bearing deck | wheel load of 1/4 vehicle weight × dynamic factor 2.0 on any deck point: stress ≤ yield/1.5, deflection ≤ 2 mm | A |
| REQ-MECH-003 | Deck open area for rotor inflow | open-area ratio ≥ 0.55 above every rotor disk; thrust loss reported | A |
| REQ-MECH-004 | Manufacturable in-house | every aluminium part 2.5D-millable from plate (≤ 3 setups), every plastic part printable without support > 10 % volume | I |
| REQ-MECH-005 | Maintenance access | battery exchange without tools in ≤ 60 s; electronics bay opens with ≤ 4 screws | I |
| REQ-MECH-006 | Rotor protection | no rotor disk exposed in plan view or side view (guard + duct) | I |

## Docking (DOCK)

| ID | Requirement | Criterion | Verify |
|---|---|---|---|
| REQ-DOCK-001 | Self-aligning capture | lateral misalignment ≤ 12 mm, angular ≤ 5° captured | A; S02 measures the misalignment actually captured in a gusty crosswind (a few mm), not the 12 mm / 5° extremes |
| REQ-DOCK-002 | Passive retention | latch holds without power, ≥ 400 N axial per face | A |
| REQ-DOCK-003 | Load verification before use | module counted load-bearing only after latch sensors + force check pass | V (unit tests) |
| REQ-DOCK-004 | Explicit state machine | states Approach, Align, Capture, Lock, Verify, LoadBearing, Unload, Unlock, Depart, Fault; illegal transitions rejected | V |
| REQ-DOCK-005 | Joint loads within limits | per face |F| ≤ 300 N, |M| ≤ 8 N·m in all nominal scenarios | S |

## Propulsion & energy (PROP, ELEC)

| ID | Requirement | Criterion | Verify |
|---|---|---|---|
| REQ-PROP-001 | Hover by simulated rotor thrust only | no kinematic constraint on module poses in the sim | I (arch guard), S01 |
| REQ-PROP-002 | Thrust-to-weight ≥ 2.0 per module (empty) | analysis + sim parameter | A |
| REQ-PROP-003 | Rotor-out tolerance | hexarotor hovers with any one rotor failed (alone or docked). Calculated: a free module keeps full control after 4 of the 6 single failures (rotors 0, 1, 4, 5 with the canted set, ADR-0009), accepting a stray sideways push of about 3 N; docked, its neighbours carry it | A, S16 (rotor 0) |
| REQ-ELEC-001 | Mass closure | battery, structure, propulsion masses mutually consistent (iteration converged < 0.1 %) | A |
| REQ-ELEC-002 | Hover endurance | demonstrator module ≥ 5 min hover to reserve (calculated) | A |
| REQ-ELEC-003 | Emergency reserve | 20 % of usable energy reserved; module departs for exchange before reaching it | V, S18, S19 |
| REQ-ELEC-004 | Current within cell limits | hover and manoeuvre current ≤ cell continuous rating × parallel count. Status 2026-12-23, calculated for 6S2P: hover 49 A against 90 A is met; a 2 g manoeuvre (142 A at full charge) is not, so the flight software caps the load factor at `battery_model.load_factor_cap` = 1.40 (the pack model allows 1.41 g at the reserve). Open: the cap is not yet in `hexa-flight` | A |

## Software (SW)

| ID | Requirement | Criterion | Verify |
|---|---|---|---|
| REQ-SW-001 | Same controller binary logic in SIL, HIL and target | controllers compile without sim dependency; `hexa-node` runs with sim-UDP or MAVLink HAL | I, V |
| REQ-SW-002 | Fully distributed agents | each module runs its own agent; no shared memory between agents in the sim | I |
| REQ-SW-003 | Discovery, heartbeat, health | a silent module is declared lost within 0.6 s (3 missed 5 Hz heartbeats) | V, S14 |
| REQ-SW-004 | Coordinator election and failover | new coordinator within 1.0 s after coordinator loss; terms strictly increase; ≤ 1 coordinator per partition | V, S15 |
| REQ-SW-005 | Partition detection | partitioned minority stops issuing reconfiguration commands | V |
| REQ-SW-006 | Comm vs. physical graph | structural graph keeps communication links and dock links separate | V |
| REQ-SW-007 | Departure eligibility | module may undock only if remaining structure is connected, carries no wheel, and margins hold (see `hexa-core::eligibility`) | V |
| REQ-SW-008 | Robust to network impairment | scenarios pass with 50 ms latency, 10 % packet loss | S13 |
| REQ-SW-009 | Deterministic simulation | same seed → bit-identical recording | V |
| REQ-SW-010 | Faster than real time | headless scenario runs ≥ 5× real time on the dev machine | V |

## Safety & staging

| ID | Requirement | Criterion | Verify |
|---|---|---|---|
| REQ-SAFE-001 | Unoccupied only | no person on or under the platform in any test stage | I (test plan) |
| REQ-SAFE-002 | Staged hardware plan | bench → tethered single module → tethered pair → netted cage 7 modules → payload | I |
| REQ-SAFE-003 | Labelling | full-scale results labelled as calculated/simulated hypotheses | I |
