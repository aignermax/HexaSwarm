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

> **Decision 2026-12-23 (revised the same day): 6S2P.** `docking.dock_mass` is now 0.118 kg
> per face, taken from the CAD rev A3 (the first analysis assumed 0.025 kg). With 6S3P the
> module would be 4.08 kg, its thrust-to-weight 1.77 (REQ-PROP-002 asks for 2.0), and it would
> keep full control after only 2 of the 6 single rotor failures (ADR-0009). 6S2P gives
> **3.59 kg, T/W 2.02 and 7.1 min** to the reserve, and full control after the failure of
> rotor 0, 1, 4 or 5 (all calculated). Thrust margin and rotor-out tolerance (REQ-PROP-002,
> REQ-PROP-003, REQ-SYS-004) outweigh the 1.9 min of hover time that 6S3P would add. The
> lower current limit (90 A) is held by a load-factor cap in the flight software (section 5).
> The CAD core still holds a three-layer pack; the two-layer pack is held down by hatch posts
> on foam pads (`documentation/mechanical/module_design.md` section 3). The simulation flies
> the CAD mass (3.539 kg, `module_mass_properties.json`); this analysis uses 3.59 kg. Every number in this
> document is calculated, in `engineering/generated/results.json`.

**Decision: `battery.parallel` = 2** (6S2P, 12 cells).

| Pack 6S2P | value | label |
|---|---|---|
| capacity / energy | 9.0 Ah / 194 Wh | calculated from documented cell data |
| usable / reserve / mission | 156 / 31 / 124 Wh | calculated (assumed fractions) |
| DC resistance | 45 mΩ | assumed cell value |
| voltage full / operational empty | 25.2 V / 18.0 V | documented / decision |
| continuous current limit | 90 A | documented (2 × 45 A) |
| mass | 0.99 kg | calculated |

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
| battery 6S2P | 0.991 | calculated |
| **module** | **3.59** | calculated |

The arm and rim sections were reduced from 20×20×1.5 and 10×30×1.5 mm (first estimate) because
the frame stresses are below 5 % of yield (`structure.md`).

## 3. Mass closure and the endurance optimum (REQ-ELEC-001)

Hover power grows with mass as `m^1.5`, battery energy only linearly, so endurance
`t ∝ m_b / (m_0 + m_b)^1.5` has a maximum at `m_b = 2 m_0`. The discrete sweep over P shows it:

| P | module mass | T/W | hover power | hover time to reserve |
|---|---|---|---|---|
| 1 | 3.09 kg | 2.34 | 766 W | 4.1 min |
| **2** | **3.59 kg** | **2.02** | **954 W** | **7.1 min** |
| 3 | 4.08 kg | 1.77 | 1 155 W | 9.0 min |
| 4 | 4.58 kg | 1.58 | 1 369 W | 10.2 min |
| 8 | 6.56 kg | 1.10 | 2 338 W | 12.1 min |
| 11 | 8.05 kg | 0.90 | 3 171 W | 12.3 min (maximum) |
| 12 | 8.54 kg | 0.85 | 3 467 W | 12.3 min |

Adding battery beyond P ≈ 11 reduces endurance, and from P = 10 the module cannot lift itself.
With the CAD dock mass, REQ-PROP-002 (T/W ≥ 2) allows only P ≤ 2, so **the design is P = 2**,
the longest hover time that keeps T/W ≥ 2 (decision 2026-12-23). Its margin is small: T/W 2.02
holds up to 3.61 kg with the analysis thrust (calculated), so the module may gain at most
about 0.03 kg. P = 3 would give 9.0 min, but T/W 1.77. All values include what the canted
rotors give up (ADR-0009): 1.5 % of the hover thrust, 2.6 % of the maximum thrust.

Continuous closure (battery mass for a target hover time, fixed-point iteration until the
change is below 0.1 %): 5 min → 0.51 kg battery, 3.11 kg module (converged in 6 iterations);
10 min → 1.59 kg, 4.19 kg; 20 min → **no closure** (above the 12.3 min maximum).

![endurance vs parallel count](../figures/endurance_vs_parallel.png)

## 4. Endurance, voltage sag, degradation (REQ-ELEC-002)

| case | hover time to 20 % reserve |
|---|---|
| free module, new pack | **7.1 min** |
| same, end of life (80 % capacity) | 5.7 min |
| cell resistance 10 / 22 mΩ | 7.4 / 6.8 min |
| docked, carrying 1/7 of the car (T/W 1.78) | 5.8 min |

REQ-ELEC-002 (≥ 5 min) is met in every case (calculated).

## 5. Currents, peak and continuous power (REQ-ELEC-004)

| condition | battery power | pack current at reserve SOC | limit |
|---|---|---|---|
| hover | 954 W | 49 A | 90 A |
| 1.41 g (the load-factor cap at the reserve) | 1 584 W | 90 A | 90 A |
| 2 g manoeuvre | 2 671 W | not deliverable: the pack voltage collapses | 90 A |
| 2 g manoeuvre, full charge | 2 671 W | **142 A** | 90 A |
| full throttle (all rotors at T_max, 2.02 g) | 2 701 W | 145 A at full charge | 90 A |

**REQ-ELEC-004 is not met by the pack alone.** The 2 g manoeuvre draws 142 A at full charge
and cannot be delivered at the reserve, against the 90 A continuous rating of 6S2P. The
requirement is held in software instead: the flight software caps the commanded load factor
so the pack current stays ≤ 90 A. The pack model allows **1.41 g at the reserve** and 1.59 g
at full charge (calculated, `electrical.max_load_factor_at_reserve`); the cap is
`battery_model.load_factor_cap` = **1.40** for every state of charge, checked against the
model by `engineering/tests/test_electrical.py`. The cap is not yet wired into `hexa-flight`
(open). REQ-ELEC-004 should be restated as "pack current ≤ the continuous rating, with the
load factor capped at 1.4 g", which this design meets. Full throttle exceeds the continuous
rating at any SOC and is a transient only.

![current check and discharge](../figures/current_and_discharge.png)

## 6. Energy per km and operating cost

A docked platform hovers the whole time the car crosses, so energy per km of road is platform
power divided by vehicle speed (1.5 m/s, software limit):

| platform | power | energy per km of road advanced |
|---|---|---|
| 7 modules + car | 8.0 kW | 1.49 kWh/km |
| 19 modules + car | 20.0 kW | 3.70 kWh/km |

Operating cost per module flight (assumed: 0.30 EUR/kWh, charger 90 %, cell 6 EUR, 500 cycles):
electricity 0.04 EUR, battery wear 0.14 EUR (78 % of the total), 1.56 EUR per module flight hour.
For the 7-module platform: about 2.1 EUR per km of road. Battery wear, not electricity,
dominates the running cost.

## 7. Open issues

1. Measured P45B resistance and OCV curve (replace assumed curve).
2. Pulse current rating of the P45B for the 2 g transient.
3. Thermal behaviour of a 12-cell pack at 45 A continuous in an enclosed module.
4. The load-factor cap of 1.40 (section 5) is a parameter, not yet a limit in `hexa-flight`.
5. T/W 2.02 leaves about 0.03 kg of mass margin (section 3); any mass growth breaks REQ-PROP-002.
