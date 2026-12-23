# HX-500 electrical analysis: pack, mass closure, endurance, cost

Status: preliminary, revision B. Code: `engineering/hexaswarm_eng/electrical/`; numbers from
`engineering/generated/results.json` (`electrical`). Labels as in `propulsion.md`.

## 1. Pack model

6S·P Molicel INR-21700-P45B. Documented (Molicel P45B datasheet as reproduced by distributors):
4.5 Ah, 3.6 V nominal, 16.2 Wh, 70 g max, 45 A continuous, 4.20 V charge, 2.5 V cut-off.
Assumed: cell DC resistance 15 mΩ (10–22 mΩ, no datasheet value found), pack overhead 18 %,
generic NMC/NCA open-circuit curve, operational cut-off 3.0 V/cell (decision).

Rint model (Plett, *Battery Management Systems* vol. 1, ch. 2): `V = OCV(SOC) − I R`; at
constant pack power the cell current solves `R I² − OCV I + P_cell = 0`. Energy accounting
(REQ-ELEC-003): `E_usable = 0.80 E_nominal`, reserve = 20 % of usable, mission energy =
usable − reserve. The usable fraction covers depth-of-discharge; end-of-life fade is applied
separately (capacity 0.80 at end of life, assumed).

> **Decision 2026-12-23: the pack stays 6S3P, and REQ-PROP-002 is open.** `docking.dock_mass`
> is now 0.118 kg per face, taken from the CAD rev A3 (the first analysis assumed 0.025 kg). It
> adds 0.56 kg, so the module is 4.08 kg with 6S3P and its thrust-to-weight is **1.77**,
> below the 2.0 of REQ-PROP-002 (calculated). 6S2P would restore T/W 2.02 at 3.59 kg, but it cuts
> the hover time from 9.0 to 7.1 min and drops the continuous current limit from 135 A to
> 90 A, so the pack was kept at 6S3P. The CAD core holds the three-layer 6S3P pack
> (`documentation/mechanical/module_design.md` section 3). Closing REQ-PROP-002 needs mass
> off the module or a requirement change (section 3). Every number in this document is
> calculated, in `engineering/generated/results.json`.

**Decision: `battery.parallel` = 3** (6S3P, 18 cells), kept on 2026-12-23 against the 6S2P of
the CAD branch.

| Pack 6S3P | value | label |
|---|---|---|
| capacity / energy | 13.5 Ah / 292 Wh | calculated from documented cell data |
| usable / reserve / mission | 233 / 47 / 187 Wh | calculated (assumed fractions) |
| DC resistance | 30 mΩ | assumed cell value |
| voltage full / operational empty | 25.2 V / 18.0 V | documented / decision |
| continuous current limit | 135 A | documented (3 × 45 A) |
| mass | 1.49 kg | calculated |

## 2. Mass budget (bottom-up, calculated from `hx500.yaml`)

| item | mass [kg] | label |
|---|---|---|
| 6 motors + 6 propellers | 0.198 + 0.036 | assumed |
| ESC, avionics, wiring | 0.040 + 0.120 + 0.060 | assumed |
| 6 dock faces | 0.708 | derived from the CAD rev A3 (0.118 kg per face, `module_mass_properties.json`) |
| arms (6061 tube 15×15×1) | 0.154 | calculated, assumed section |
| rim (6061 tube 8×20×1) | 0.225 | calculated, assumed section |
| deck grating (PA12-CF, 12 mm, f = 0.75, over the ducts) | 0.461 | calculated |
| deck skin (1 mm Al 5083) | 0.220 | calculated |
| ducts (PETG) | 0.242 | calculated |
| guard, fasteners | 0.080 + 0.050 | assumed |
| battery 6S3P | 1.487 | calculated |
| **module** | **4.08** | calculated |

The arm and rim sections were reduced from 20×20×1.5 and 10×30×1.5 mm (first estimate) because
the frame stresses are below 5 % of yield (`structure.md`).

## 3. Mass closure and the endurance optimum (REQ-ELEC-001)

Hover power grows with mass as `m^1.5`, battery energy only linearly, so endurance
`t ∝ m_b / (m_0 + m_b)^1.5` has a maximum at `m_b = 2 m_0`. The discrete sweep over P shows it:

| P | module mass | T/W | hover power | hover time to reserve |
|---|---|---|---|---|
| 1 | 3.09 kg | 2.34 | 766 W | 4.1 min |
| 2 | 3.59 kg | 2.02 | 954 W | 7.1 min |
| **3** | **4.08 kg** | **1.77** | **1 155 W** | **9.0 min** |
| 4 | 4.58 kg | 1.58 | 1 369 W | 10.2 min |
| 8 | 6.56 kg | 1.10 | 2 338 W | 12.1 min |
| 11 | 8.05 kg | 0.90 | 3 171 W | 12.3 min (maximum) |
| 12 | 8.54 kg | 0.85 | 3 467 W | 12.3 min |

Adding battery beyond P ≈ 11 reduces endurance, and from P = 10 the module cannot lift itself.
With the CAD dock mass, REQ-PROP-002 (T/W ≥ 2) allows only P ≤ 2. **The design is P = 3
anyway** (decision 2026-12-23): it gives 9.0 min instead of 7.1 min and 135 A instead of 90 A
of continuous current, and the CAD bay holds it. Its T/W of 1.77 misses REQ-PROP-002 by 11 %,
an open issue. It closes with about 0.47 kg off the module (T/W 2 needs at most 3.61 kg with
the analysis thrust, calculated), with a measured rotor thrust about 13 % above the analysis
value, or with a requirement change (T/W ≥ 1.75 for the free module). All values include
what the canted rotors give up (ADR-0009): 1.5 % of the hover thrust, 2.6 % of the maximum
thrust.

Continuous closure (battery mass for a target hover time, fixed-point iteration until the
change is below 0.1 %): 5 min → 0.51 kg battery, 3.11 kg module (converged in 7 iterations);
10 min → 1.59 kg, 4.19 kg; 20 min → **no closure** (above the 12.3 min maximum).

![endurance vs parallel count](../figures/endurance_vs_parallel.png)

## 4. Endurance, voltage sag, degradation (REQ-ELEC-002)

| case | hover time to 20 % reserve |
|---|---|
| free module, new pack | **9.0 min** |
| same, end of life (80 % capacity) | 7.2 min |
| cell resistance 10 / 22 mΩ | 9.3 / 8.7 min |
| docked, carrying 1/7 of the car (T/W 1.58) | 7.5 min |

REQ-ELEC-002 (≥ 5 min) is met in every case (calculated).

## 5. Currents, peak and continuous power (REQ-ELEC-004)

| condition | battery power | pack current at reserve SOC | limit |
|---|---|---|---|
| hover | 1 155 W | 58 A | 135 A |
| 2 g manoeuvre | 3 240 W | not flyable: T/W 1.77 < 2 (power model: 212 A) | 135 A |
| 2 g manoeuvre, full charge | 3 240 W | not flyable (power model: **158 A**) | 135 A |
| full throttle (all rotors at T_max) | – | 160 A | 135 A |

**REQ-ELEC-004 is violated.** The module cannot reach 2 g at all, because its maximum thrust
is 1.77 times its weight; the power the 2 g case would need draws 158 A at full charge and
212 A at the reserve, against the 135 A continuous rating. No parallel count fixes both
requirements: P = 2 restores T/W 2.02 but halves the margin to 90 A, P = 4 gives 180 A but T/W
1.58. Mitigation adopted as a recommendation for the flight software: limit the commanded
collective so the pack current stays ≤ P × 45 A; at reserve SOC this allows **1.62 g**
(calculated), at full charge the thrust limit of 1.77 g comes first. The requirement change
proposed for the 3.52 kg module ("2 g at SOC ≥ 50 %, ≥ 1.8 g down to reserve") no longer holds
either; REQ-ELEC-004 has to be revisited together with REQ-PROP-002. Full throttle exceeds the
continuous rating at any SOC and is a transient only.

![current check and discharge](../figures/current_and_discharge.png)

## 6. Energy per km and operating cost

A docked platform hovers the whole time the car crosses, so energy per km of road is platform
power divided by vehicle speed (1.5 m/s, software limit):

| platform | power | energy per km of road advanced |
|---|---|---|
| 7 modules + car | 9.6 kW | 1.77 kWh/km |
| 19 modules + car | 24.1 kW | 4.46 kWh/km |

Operating cost per module flight (assumed: 0.30 EUR/kWh, charger 90 %, cell 6 EUR, 500 cycles):
electricity 0.06 EUR, battery wear 0.22 EUR (78 % of the total), 1.85 EUR per module flight hour.
For the 7-module platform: about 2.5 EUR per km of road. Battery wear, not electricity,
dominates the running cost.

## 7. Open issues

1. Measured P45B resistance and OCV curve (replace assumed curve).
2. Pulse current rating of the P45B for the 2 g transient.
3. Thermal behaviour of an 18-cell pack at 45 A continuous in an enclosed module.
4. REQ-PROP-002 with 6S3P: T/W 1.77 against 2.0 (section 3). Mass reduction (docks), a measured
   thrust, or a requirement change; decide together with REQ-ELEC-004.
