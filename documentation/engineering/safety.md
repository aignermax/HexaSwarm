# HX-500 demonstrator: downwash, noise, safety notes and cost

Status: preliminary, revision A. Numbers from `engineering/generated/results.json`
(`safety`). Labels as in `propulsion.md`.

## Downwash (calculated, ideal momentum theory)

Fully developed wake velocity `w = 2 v_h`; its dynamic pressure equals the disk loading,
`ρ w²/2 = T/A`. Mixing lowers `w` with distance below a single small rotor; under a docked
platform the wakes merge and decay more slowly.

| case | disk loading | wake velocity | Beaufort (WMO) |
|---|---|---|---|
| free module, 3.59 kg (6S2P, CAD dock mass) | 326 N/m² | 23.1 m/s | 9, strong gale |
| 7-module platform with the 2.5 kg car | 359 N/m² | 24.2 m/s | 9, strong gale |
| 19-module platform with the car | 338 N/m² | 23.5 m/s | 9, strong gale |

Six 6" rotors lifting 3.6 kg work at a high disk loading; directly below a module the air moves
at strong-gale speed. Consequences for the test plan (REQ-SAFE-002): loose objects, dust and
netting below the platform must be secured; nobody under or beside the platform
(REQ-SAFE-001); safety netting has to take the wake load (~360 Pa over the platform footprint,
~0.5 kN for 7 modules).

## Noise

No absolute sound level is given: a defensible prediction needs either a measured spectrum of
the installed rotor (duct + grating, which adds broadband noise) or a validated aeroacoustic
model, and this repository has neither. Only exact relative scalings are stated:

* N equal, incoherent sources add `10 log₁₀ N` dB: a 7-module platform is **+8.5 dB** above one
  module, a 19-module platform **+12.8 dB**.
* Free-field spreading: moving from 5 m to 20 m lowers the level by 12 dB.

Action: measure one installed module (A-weighted level and spectrum at 1, 5 and 10 m) on the
bench before the 7-module cage test; plan hearing protection for the team in the meantime.

## Other safety notes

* The car body over the deck blocks the inflow of the rotors below it and is sucked onto the
  deck with about 1.3× its weight (`propulsion.md` §4, order-of-magnitude model). Bench-test
  before the first loaded flight; prefer an open, high-clearance chassis for the demonstrator.
* Re-docking from above costs the lower rotors ~30 % thrust (`propulsion.md` §5): approach
  from the side.
* A 7-module platform with the car has almost no thrust margin after losing one module: the
  remaining rotors need 11.8 N of 12.1 N (`structure.md` §3); loaded tests should start with 19
  modules or a lighter payload.
* The first platform elastic mode (2.7 Hz for 19 modules) lies within the attitude-control
  bandwidth (`structure.md` §5): tethered tests must include structural-mode identification.

## Cost (assumed retail prices, Dec 2026, EUR; labour excluded)

| item per module | nominal |
|---|---|
| 6 motors, 6 props, 2 ESC | 150 + 18 + 120 |
| flight controller, companion, UWB, camera, radio | 180 + 110 + 30 + 60 + 20 |
| load sensing, latch actuators, BMS | 45 + 45 + 25 |
| 12 cells | 72 |
| aluminium, filament, hardware, charger share | 25 + 15 + 30 + 40 |
| **module** | **985 (707–1 458)** |
| **7-module swarm** | **6 900 (4 900–10 200)** |
| **19-module swarm** | **18 700 (13 400–27 700)** |
