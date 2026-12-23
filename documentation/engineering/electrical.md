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

> **Update 2026-12-23 (CAD reconciliation, PR feat/cad-module).** `docking.dock_mass` is now 0.105 kg per face, taken from the CAD (was 0.025 kg), which adds 0.48 kg to the module. With it, 6S3P gives T/W 1.85 and fails REQ-PROP-002, so the closure rule picks **6S2P** again: 3.51 kg, T/W 2.12, hover power 903 W, 7.6 min hover to the reserve (6.1 min at end of life). The current numbers are in `engineering/generated/results.json`; the tables in this section still show the 0.025 kg dock assumption. Mass and options: `documentation/mechanical/module_design.md` section 6.

**Decision changed: `battery.parallel` 2 → 3** (6S3P, 18 cells).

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
| 6 dock faces | 0.150 | assumed |
| arms (6061 tube 15×15×1) | 0.154 | calculated, assumed section |
| rim (6061 tube 8×20×1) | 0.225 | calculated, assumed section |
| deck grating (PA12-CF, 12 mm, f = 0.75, over the ducts) | 0.461 | calculated |
| deck skin (1 mm Al 5083) | 0.220 | calculated |
| ducts (PETG) | 0.242 | calculated |
| guard, fasteners | 0.080 + 0.050 | assumed |
| battery 6S3P | 1.487 | calculated |
| **module** | **3.52** | calculated |

The arm and rim sections were reduced from 20×20×1.5 and 10×30×1.5 mm (first estimate) because
the frame stresses are below 5 % of yield (`structure.md`).

## 3. Mass closure and the endurance optimum (REQ-ELEC-001)

> **Update 2026-12-23 (CAD reconciliation, PR feat/cad-module).** `docking.dock_mass` is now 0.105 kg per face, taken from the CAD (was 0.025 kg), which adds 0.48 kg to the module. With it, 6S3P gives T/W 1.85 and fails REQ-PROP-002, so the closure rule picks **6S2P** again: 3.51 kg, T/W 2.12, hover power 903 W, 7.6 min hover to the reserve (6.1 min at end of life). The current numbers are in `engineering/generated/results.json`; the tables in this section still show the 0.025 kg dock assumption. Mass and options: `documentation/mechanical/module_design.md` section 6.

Hover power grows with mass as `m^1.5`, battery energy only linearly, so endurance
`t ∝ m_b / (m_0 + m_b)^1.5` has a maximum at `m_b = 2 m_0`. The discrete sweep over P shows it:

| P | module mass | T/W | hover power | hover time to reserve |
|---|---|---|---|---|
| 1 | 2.53 kg | 2.85 | 572 W | 5.8 min |
| 2 | 3.03 kg | 2.39 | 743 W | 9.4 min |
| **3** | **3.52 kg** | **2.05** | **929 W** | **11.4 min** |
| 4 | 4.02 kg | 1.80 | 1 129 W | 12.6 min |
| 8 | 6.00 kg | 1.20 | 2 048 W | 13.9 min (maximum) |
| 12 | 7.98 kg | 0.91 | 3 134 W | 13.6 min |

Adding battery beyond P ≈ 8 reduces endurance, and from P = 11 the module cannot lift itself.
REQ-PROP-002 (T/W ≥ 2) caps P at 3, which is therefore the design. All values include what the
canted rotors give up (ADR-0009): 1.5 % of the hover thrust, 2.6 % of the maximum thrust; T/W at P = 3 was 2.11 before.

Continuous closure (battery mass for a target hover time, fixed-point iteration until the
change is below 0.1 %): 5 min → 0.35 kg battery, 2.38 kg module (converged in 7 iterations);
10 min → 0.98 kg, 3.02 kg; 20 min → **no closure** (above the 13.9 min maximum).

![endurance vs parallel count](../figures/endurance_vs_parallel.png)

## 4. Endurance, voltage sag, degradation (REQ-ELEC-002)

| case | hover time to 20 % reserve |
|---|---|
| free module, new pack | **11.4 min** |
| same, end of life (80 % capacity) | 9.1 min |
| cell resistance 10 / 22 mΩ | 11.6 / 11.1 min |
| docked, carrying 1/7 of the car (T/W 1.81) | 9.3 min |

REQ-ELEC-002 (≥ 5 min) is met with margin in every case (calculated).

## 5. Currents, peak and continuous power (REQ-ELEC-004)

| condition | battery power | pack current at reserve SOC | limit |
|---|---|---|---|
| hover | 929 W | 46 A | 135 A |
| 2 g manoeuvre | 2 602 W | **152 A** | 135 A |
| 2 g manoeuvre, full charge | 2 602 W | 121 A | 135 A |
| full throttle (all rotors at T_max) | – | 164 A | 135 A |

**REQ-ELEC-004 is violated by 13 % for a 2 g manoeuvre near the reserve** (sag lowers the
voltage). No parallel count fixes both requirements: P = 4 just meets the current (180 A against
180 A, no margin) but drops T/W to 1.80, below REQ-PROP-002. Mitigation adopted as a recommendation for the flight software: limit
the commanded collective so the pack current stays ≤ P × 45 A; at reserve SOC this allows
**1.88 g** (calculated), at full charge the full 2 g. Requirement change proposed: REQ-ELEC-004
"2 g at SOC ≥ 50 %, ≥ 1.8 g down to reserve". Full throttle exceeds the continuous rating at
any SOC and is a transient only.

![current check and discharge](../figures/current_and_discharge.png)

## 6. Energy per km and operating cost

A docked platform hovers the whole time the car crosses, so energy per km of road is platform
power divided by vehicle speed (1.5 m/s, software limit):

| platform | power | energy per km of road advanced |
|---|---|---|
| 7 modules + car | 7.7 kW | 1.42 kWh/km |
| 19 modules + car | 19.1 kW | 3.53 kWh/km |

Operating cost per module flight (assumed: 0.30 EUR/kWh, charger 90 %, cell 6 EUR, 500 cycles):
electricity 0.06 EUR, battery wear 0.22 EUR (78 % of the total), 1.43 EUR per module flight hour.
For the 7-module platform: about 1.9 EUR per km of road. Battery wear, not electricity,
dominates the running cost.

## 7. Open issues

1. Measured P45B resistance and OCV curve (replace assumed curve).
2. Pulse current rating of the P45B for the 2 g transient.
3. Thermal behaviour of an 18-cell pack at 45 A continuous in an enclosed module.
