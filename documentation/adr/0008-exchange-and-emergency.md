# ADR-0008: Who may leave the structure, and how it lands in an emergency

Status: accepted (2026-12-23)

All results here are *simulated*. Scenarios S08, S10, S11 and S18–S20 run on seeds 1–5.

## Context

The new scenarios exposed three gaps:

1. **A module between two neighbours cannot leave.** S19 first depleted a module in the middle
   of a two-row road. A fixed probe only slides out along its own axis. A module docked on two
   opposite faces therefore has no direction that pulls every probe out, so any withdrawal drags
   a neighbour along. The module pulled for 8 s without moving, then tried to fly away still
   latched.
2. **Exchanges left holes in the road.** S18 crossed with weak batteries and no spares. The
   planner sent every module below the exchange threshold out, even with no spare to take its
   slot. The vehicle stopped at the hole, because the movement authority (ADR-0007) held it.
3. **Docked modules sank too fast in an emergency.** S20 found two causes:
   - the emergency stage commanded a plain land, which drops the load feed-forward, so the
     modules under the car sank at up to 1.12 m/s, against REQ-SYS-006's limit of 1.0;
   - modules that touched down first disarmed and jerked the rest of the structure.

## Decision

- **Withdrawal geometry is a departure rule.** A module may leave only if its engaged faces lie
  within three adjacent faces, i.e. within an open half-plane. `Face::can_back_out_of` checks
  this. Otherwise the planner refuses the move with `Ineligible::Trapped` and records a note.
  Recycling at the rear edge and exchanging end modules meet the rule; interior modules do not.
- **A low module in a road slot waits for a spare.** A module below `exchange_energy` but still
  healthy stays in its slot until a spare can take it. A faulty or empty module still leaves.
- **Emergency descent in position mode.** A docked module follows a carrot down at 0.5 m/s,
  keeping its load feed-forward, and flares over the last 0.15 m at 0.15 m/s. Free modules still
  use the plain land command.

## Results (simulated, seeds 1–5)

| scenario | result |
|---|---|
| S08 0.5 kg dropped ahead of the vehicle | crossing passes |
| S10 0 → 0.8 m/s → stop → 0.8 m/s → stop | passes |
| S11 road with a 60° bend in two 30° kinks | passes at 0.6 pitch road half width; at 0.5 the bend left a hole and a wheel dropped in |
| S18 45 % charge, three packs at 60 % of it, no spares | passes; the weak modules hold |
| S19 front module's pack drops to 30 %, two spares | exchanged, platform complete again |
| S20 every joint of the loaded module opens | emergency after 0.02 s; sink rate ≤ 0.86 m/s; vehicle stopped after 0.08 s; no module strays more than 0.03 m |

## Consequences and open points

- With fixed probes, an **interior module cannot be exchanged** until its neighbours on one
  side have left. Two candidate remedies:
  - retractable probe pins (the latch actuator draws the pin into its housing), which would
    also remove the abutment gap S09 needs;
  - an exchange choreography that opens a path from the nearest edge.

  Neither is designed yet. Until then, REQ-SYS-005 holds for edge modules only.
- **S21** (full-scale passenger-vehicle load) remains a *calculated* investigation
  (`documentation/feasibility.md`). The simulator models the demonstrator only.
- **S12** (crossing in a crosswind) is not in the catalogue yet:
  - at 2 m/s with 0.7 m/s gusts, the floating deck drifted up to 1.2 m on seed 5, and the
    vehicle fell;
  - at 3 m/s with 1 m/s gusts, it ran away by 6.5 m on seed 1.

  This is the deck's missing horizontal stiffness (ADR-0007), and it is the next decision.
