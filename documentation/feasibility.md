# HexaSwarm feasibility study

Status: preliminary, revision B, 2026-12-22 (review fixes: transit time, grating area ratio, motor
load, ground-effect power, cost count). All numbers are **calculated** from documented
and **assumed** inputs in `engineering/parameters/hx500.yaml` by the Python package
`engineering/hexaswarm_eng/` and regenerated with `engineering/generate.py`
(`engineering/generated/results.json`). Documented values carry their source; assumed values
carry a range. **Nothing in this study is measured or validated.** Discipline details:
[propulsion](engineering/propulsion.md), [electrical](engineering/electrical.md),
[structure](engineering/structure.md), [geometry](engineering/geometry.md) and
[ADR-0003](adr/0003-module-geometry.md), [demonstrator safety and cost](engineering/safety.md).

## Executive summary

**Does the 1 800 kg car case close with today's technology? No, not for any useful hover
time.** With today's cells (250 Wh/kg at cell level, documented range 230–300 Wh/kg) and nominal
assumptions, a loaded full-scale module cannot hover longer than **about 6.5 minutes per charge,
even with unlimited mass** (best of 24 module-size/platform-width combinations, 0.5–4 m modules).
A 10-minute hover needs cells of about **390 Wh/kg** (continuously recycling road) or
**410 Wh/kg** (static flying platform), or today's cells *plus* every other input at the
optimistic end of its range at the same time (figure of merit 0.8, rotor area fraction 0.75,
motors 8 kW/kg, deck open area 0.8, pack overhead 0.2, drive efficiency 0.94, T/W 1.3).

What a design that does close costs, for a short **4-minute hover** with today's cells
(lowest-power design over module size and platform width, calculated):

| | swarm, recycling road | swarm, static platform | single electric multirotor (DL 500 N/m²) | CH-47F (documented) |
|---|---|---|---|---|
| modules / rotors | 309 modules of 1.5 m (54 docked, **255 in transit**) | 58 modules of 1.5 m | 1 airframe | 2 rotors |
| airborne mass | **44 t** | 9.3 t | 3.2 t | 24.5 t gross for 10.9 t payload |
| electrical hover power | **17.7 MW** (4.2 MW docked + 13.6 MW in transit) | 4.1 MW | 0.72 MW | 7.1 MW installed |
| disk loading | 1 800 N/m² | 1 700 N/m² | 500 N/m² | 460 N/m² |
| wake velocity (ideal) | **55 m/s ≈ 200 km/h**, Beaufort 12 | 53 m/s, Beaufort 12 | 29 m/s, Beaufort 11 | 27 m/s, Beaufort 10 |
| energy per km of road (car at 2 m/s) | 2 500 kWh/km | 580 kWh/km | – | – |
| hardware cost (ROM) | 11.5 M EUR (4.5–30 M) | 2.0 M EUR (0.8–5.4 M) | – | – |

Noise cannot be predicted reliably here (no measured rotor spectrum, no validated model); the
road's 1 854 rotors are +33 dB above a single rotor of the same kind (incoherent sum, exact),
each of them working at four times a helicopter's disk loading.

**Why it fails, in order of weight (calculated):**

1. *The deck.* Every module must carry a dynamic wheel load of 8.8 kN anywhere on its
   surface; the grating alone needs ~19–23 kg/m² of platform (1.5–3 m modules), the module
   structure ~31–39 kg/m². This, not the structural-fraction assumption, sets the structural mass.
2. *Disk loading.* Rotor area is capped at about half the platform area (HX-500 layout 0.51),
   and the car body covers rotors whose inflow it blocks (gap-flow model: suction 1.8× the disk
   loading, the car is pulled down with 1.5× its weight). Disk loadings of ~1.8 kN/m² follow,
   4× a helicopter's, and hover power grows with `sqrt(DL)`.
3. *Recycling.* At 2 m/s vehicle speed the road needs about **4.7 modules in transit for every
   docked one** (each returning module must also catch up with a front that moves at the car's
   speed); the road costs 4–5× the mass and power of a static platform carrying the same car.
4. *Joints.* With platform-wide load sharing, 3 m modules see ~6 kN·m per dock face and 0.5 m
   deflection under the car; local load handling instead needs 4.6× thrust reserve under a wheel.

**Where does the modular swarm have a genuine advantage?** Not in carrying a car: a single
electric multirotor of the same technology closes with 3× less mass and 6× less power than
the static swarm (25× less power than the road), and a helicopter does the job with documented
hardware. The swarm's real properties are graceful degradation (any single module, rotor or
joint may fail, REQ-SYS-004, shown structurally below), reconfigurable shape and transportable
units. These matter for **light, temporary, reconfigurable platforms** at demonstrator scale,
and as a research vehicle for distributed docking and control, not for heavy-lift transport.

> **Update 2026-12-23 (CAD reconciliation, PR feat/cad-module).** `docking.dock_mass` is now 0.105 kg per face, taken from the CAD (was 0.025 kg), which adds 0.48 kg to the module. With it, 6S3P gives T/W 1.85 and fails REQ-PROP-002, so the closure rule picks **6S2P** again: 3.51 kg, T/W 2.12, hover power 903 W, 7.6 min hover to the reserve (6.1 min at end of life). The current numbers are in `engineering/generated/results.json`; the tables in this section still show the 0.025 kg dock assumption. Mass and options: `documentation/mechanical/module_design.md` section 6.

**The HX-500 demonstrator closes** (calculated): 3.52 kg module (6S3P Molicel P45B), hover
power **929 W**, **11.4 min** hover to the 20 % reserve (9.1 min at end of life, 9.3 min docked
with 1/7 of the car), thrust-to-weight **2.05** (1.81 docked with 1/7 of the car; both include what the canted rotors give up, ADR-0009), joint loads at 4 % (force) and 27 % (moment)
of the dock limits under a moving 1:10 car with load factor 2. Open problems found: a 2 g
manoeuvre near the reserve draws 152 A against a 135 A continuous rating (REQ-ELEC-004
violated by 13 %); the car body blocks the inflow of the rotors beneath it; re-docking from
above costs the lower rotors ~30 % thrust; platform elastic modes (2.9 Hz for 19 modules) sit
inside the attitude-control bandwidth; the downwash reaches strong-gale speed (23 m/s).

## 1. Demonstrator propulsion (details: engineering/propulsion.md)

Momentum theory (Leishman 2nd ed. ch. 2): `v_h = sqrt(T/(2ρA))`, `P = T^1.5/(sqrt(2ρA) FM)`.
APC 6x4E static coefficients (documented, manufacturer simulation) scaled by an assumed
C_T correction 0.9 (0.8–1.0) give a maximum thrust at the 25 000 rpm limit of 12.6 N per open
rotor (11.2–14.1 N) and **12.1 N installed** under the grating (10.8–13.5 N).

Deck grating loss (Idelchik thin plate `K = (0.707 sqrt(1−f) + 1 − f)²/f²`, lower bound
Borda–Carnot `(1/f − 1)²`), hover power factor `1 + K FM a²/4` with `a = A_disk/A_duct = 0.82`
(the grating spans the duct mouth, so the through-flow is slower than the induced velocity):
1.17 at the previous open-area ratio 0.62, **1.07 at the new decision 0.75**. Tyre blockage: the rotor under a tyre keeps
0.90–0.99 of its thrust. Ground effect (Cheeseman–Bennett) is negligible above ~0.2 m per
rotor. A module hovering above a docked one cuts the lower rotors' thrust to 0.69 at equal
power (ideal, no mixing). Motor copper loss at 25 000 rpm 43 W per motor including the grating
load (R = 55 mΩ, documented range 47–60 mΩ), just above the assumed 40 W continuous limit:
the maximum continuous thrust is 12.2 N per rotor (9.1 N in the worst corner), so full
thrust is a short-time rating.

| demonstrator hover (calculated) | free, empty | docked, 1/7 car |
|---|---|---|
| mass | 3.52 kg | 3.88 kg |
| thrust per rotor / rpm | 5.85 N / 17 190 | 6.44 N / 18 290 |
| disk loading / induced velocity | 321 N/m² / 11.4 m/s | 353 N/m² / 12.0 m/s |
| battery power | **929 W** | 1 121 W |
| thrust-to-weight | 2.05 | 1.81 |

## 2. Demonstrator energy (details: engineering/electrical.md)

> **Update 2026-12-23 (CAD reconciliation, PR feat/cad-module).** `docking.dock_mass` is now 0.105 kg per face, taken from the CAD (was 0.025 kg), which adds 0.48 kg to the module. With it, 6S3P gives T/W 1.85 and fails REQ-PROP-002, so the closure rule picks **6S2P** again: 3.51 kg, T/W 2.12, hover power 903 W, 7.6 min hover to the reserve (6.1 min at end of life). The current numbers are in `engineering/generated/results.json`; the tables in this section still show the 0.025 kg dock assumption. Mass and options: `documentation/mechanical/module_design.md` section 6.

Mass closure over the parallel count of 6S·P Molicel P45B (documented cell: 4.5 Ah, 16.2 Wh,
70 g, 45 A): endurance rises to a maximum of 13.9 min at P = 8 and then falls; T/W ≥ 2 allows
P ≤ 3. **Decision: 6S3P** (was 6S2P): 292 Wh, 1.49 kg, 11.4 min. Continuous closure converges
below 0.1 % (REQ-ELEC-001); 20 min has no closure. Rint model with assumed 15 mΩ cells:
hover current 46 A at the reserve SOC. REQ-ELEC-004: the 2 g manoeuvre draws 152 A at the
reserve (121 A full), above 135 A; the flight software should cap the load factor at 1.88 g
near the reserve, and the requirement should be reworded. Energy per km of road: 1.45 kWh/km
(7 modules) and 3.61 kWh/km (19 modules) at 1.5 m/s. Running cost ~1.4 EUR per module flight
hour, 78 % of it battery wear.

## 3. Structure (details: engineering/structure.md)

Grillage FE with Euler–Bernoulli/St-Venant beams and compliant dock springs (2·10⁵ N/m,
300 N·m/rad per face, assumed), validated against the beam formula; 7- and 19-module platforms,
moving 1:10 car with load factor 2, all modules lifting.

| | 7 modules | 19 modules | limit |
|---|---|---|---|
| max joint shear, rigid allocation | 10.8 N | 11.4 N | 300 N |
| max joint moment | 1.69 N·m | 2.14 N·m | 8 N·m |
| max deflection (relative) | 2.0 mm | 10.7 mm | 0.10 m (REQ-SYS-003) |
| worst module without thrust: joint shear / max rotor thrust | 18.5 N / 11.6 N | 15.2 N / 7.7 N | 300 N / 12.1 N |
| worst joint failed: shear | 11.4 N | 12.9 N | 300 N |
| first elastic mode | 7.5 Hz (4.0–10.3) | 2.9 Hz (1.5–3.9) | control 5–20 Hz |

Purely local thrust allocation would unload the joints but needs 23 N per rotor under a wheel
(12.1 N available): load sharing through the joints is necessary, and the joints have ample
capacity. Deck grating (PA12-CF, 12 mm): 4 % of the allowable stress, 0.08 mm deflection
(REQ-MECH-002 met; 4.1 mm would suffice). Arm root stress 8 MPa. Dock pin Goodman factor 37 at
the demonstrator loads, 3.0 at the joint limits.

## 4. Module geometry (details: engineering/geometry.md, ADR-0003)

At equal module area the hexagon has no straight joint lines, so a platform with hinged docks
keeps one size-independent mode while squares, triangles and rhombi gain fold mechanisms with
size (14, 34, 18 at ~60 modules); it is 2.2× stiffer than the square tiling, has the least
perimeter per area (8.0/m) and the best single-rotor packing (0.91), and covers a straight road
with the least module area and heading sensitivity. Squares are better on tight curves (1.65 vs
1.78 area ratio at r = 1.5 m) and need fewer dock units. **Decision: hexagon.**

## 5. Full-scale feasibility (1 800 kg car)

### Model (`engineering/hexaswarm_eng/feasibility/fullscale.py`)

* **Layout.** Wheels (wheelbase 2.70 m, track 1.55 m, documented/assumed car) stand only on
  non-edge modules (REQ-SW-007): the docked platform covers the wheel rectangle plus one module
  pitch all round, plus two rows ahead for the recycling front (road only); width multiplied by
  a width factor 1–3 to lower disk loading. Module count = fewest hexagons covering the rectangle.
* **Lift.** `A_rot = φ (N A_hex − A_body)`; φ = 0.51 (HX-500 layout), the car body area
  (4.6 × 1.8 m) is removed because its rotors cannot draw air (section 1, gap-flow ratio 1.8).
  `P = W^1.5/(sqrt(2ρA_rot) FM) · (1 + K FM a²/4)/η` with FM 0.70 (0.6–0.8), η 0.90.
* **Recycling.** Modules leave at the rear and re-dock at the front at `v_car N/L` per second;
  each is in transit for `(10 s + (L + 4 m)/v_m) / (1 − v_car/v_m)`, v_m = 5 m/s (assumed): the
  landing slot moves ahead with the car, so the return leg closes at `v_m − v_car`. Transit
  modules hover-fly.
* **Module closure.** `m = max(f_s m, m_deck/0.6) + m_batt + m_prop + m_av` with the deck
  grating sized for the dynamic wheel load (8.8 kN, 6061-T6, deflection ≤ span/200) and applied
  over the whole module area (decision: the area between the ducts must carry the same wheel
  load, and a grating of equal depth is taken as its mass proxy; grating over the duct mouths
  only would raise the best road hover time from 6.5 to 8.6 min, still short of 10 min),
  `m_batt = P t / (e_cell/(1+0.3) · 0.8 · 0.8)`, `m_prop = P_shaft (T/W)^1.5 / (5 kW/kg)`,
  T/W 1.5, avionics 2 kg. Smallest root, or no closure (mass spiral).

### Results

Maximum hover time of a loaded module (at unbounded mass), base width:

| cell specific energy | 1 m modules | 2 m | 3 m | 4 m |
|---|---|---|---|---|
| 250 Wh/kg (today) | 1.4 min | 4.4 min | 5.5 min | 5.8 min |
| 300 Wh/kg (best production cells) | 1.7 | 5.3 | 6.6 | 7.0 |
| 400 Wh/kg (scenario) | 2.3 | 7.1 | 8.8 | 9.3 |
| 500 Wh/kg (scenario, announced cells) | 2.8 | 8.8 | 11.0 | 11.6 |

0.5 m modules (HX-500 size) never close for the full-scale car: the deck needed for an 8.8 kN
wheel load is too heavy for their lift. Widening the platform to 3× lowers disk loading and
raises the best value at 250 Wh/kg to 6.5 min (road) and 6.1 min (static).

![endurance vs size](figures/fullscale_endurance.png)
![mass vs hover time](figures/fullscale_mass_vs_time.png)

The airborne mass grows without bound as the required hover time approaches the maximum
(figure above): the classic mass spiral. The single multirotor's curve stays finite to well
beyond 15 min.

### Comparison of concepts (4-minute hover, today's cells)

![concepts](figures/fullscale_concepts.png)

See the table in the executive summary. Helicopter data are documented (Wikipedia
specifications citing Boeing and Jane's): CH-47F 24 494 kg gross, 10 886 kg payload, 520 m²
rotor area, 2 × 3 529 kW; Mi-26 56 000 kg, 20 000 kg cargo, 804 m², 2 × 8 500 kW. Their disk
loadings (460 and 680 N/m²) and wake velocities (27 and 33 m/s) are calculated from those data.
The single electric multirotor (assumed disk loading 500 N/m², structure 25 %) closes for a
10-minute hover at 4.8 t and 1.07 MW and reaches 22 min at most.

### Environmental implications

* **Downwash.** The wake dynamic pressure equals the disk loading: ~1.8 kPa, a wake of
  ~55 m/s (Beaufort 12 begins at 32.7 m/s, WMO). Under and around a car-carrying swarm the
  outwash would exceed hurricane force; anything loose on the ground, people and vehicles nearby
  would be at risk. This follows from disk loading, i.e. from the platform footprint, not from
  battery technology, and it does not improve with better cells.
* **Noise.** Not predictable with a defensible model here. Relative: +33 dB for 1 854 rotors
  over one rotor; each rotor at ~4× a helicopter's disk loading.
* **Energy.** 580–2 500 kWh per km of road advanced at 2 m/s, compared with roughly 0.2 kWh/km
  for driving the same electric car on a road (order of magnitude, assumed).

### Sensitivity (tornado, best road configuration, max hover time, base 6.5 min)

| input (range) | max hover time at low / high end |
|---|---|
| deck open area (0.45–0.80) | 2.1 / 7.3 min |
| rotor area fraction (0.40–0.75) | 5.5 / 8.4 min |
| deck share of structure (0.4–0.8) | 5.0 / 7.7 min |
| motor specific power (3–8 kW/kg) | 4.8 / 7.4 min |
| figure of merit (0.6–0.8) | 5.3 / 7.6 min |
| deck deflection limit (span/400–span/100) | 5.6 / 7.4 min |
| cell specific energy (230–300 Wh/kg) | 6.0 / 7.8 min |
| thrust-to-weight (1.3–2.0) | 6.9 / 5.2 min |

No single input inside its range reaches 10 minutes. The deck (its open area and its mass)
dominates, ahead of cell energy.

![tornado](figures/fullscale_tornado.png)

### Technology needed

* **Cells ≥ ~390–410 Wh/kg** at cell level for a 10-minute hover with nominal other inputs;
  about 500 Wh/kg gives 11.0–11.6 min at 3–4 m modules and the minimum platform width. Even then the
  closed designs weigh tens of tonnes and draw tens of megawatts.
* **Lower disk loading** is the only lever on downwash and power: more rotor area than the
  platform footprint provides (rotors outboard of the deck, or a much wider platform) – which
  removes the reason for a compact flying road.
* **A lighter load-bearing deck** (the largest structural item): e.g. wheel tracks instead of a
  full deck, carried by a few modules – a different concept.
* **No recycling**: a static platform needs ~1/4–1/5 of the road's mass and power for the same car.

### Cost (rough order of magnitude, assumed unit costs)

Per full-scale module: 150 EUR/kW propulsion, 500 EUR/kWh pack, 150 EUR/kg structure,
3 000 EUR avionics (ranges in `hx500.yaml`). 4-minute designs: road 309 × 37 k EUR =
**11.5 M EUR** (4.5–30.4 M), static 58 × 35 k EUR = **2.0 M EUR** (0.8–5.4 M). Demonstrator
(BOM, assumed retail prices): **1 021 EUR per module** (731–1 512), 7.1 k EUR for 7 modules,
19.4 k EUR for 19.

## 6. Demonstrator downwash, noise and safety (details: engineering/safety.md)

Wake velocity 23 m/s (Beaufort 9) under every module; netting and test area must take
~350 Pa. No absolute noise level is stated (no measurement or validated model): 7 modules
+8.5 dB, 19 modules +12.8 dB relative to one module. Bench-measure one installed module first.

## 7. Decisions changed in hx500.yaml

| parameter | old | new | reason |
|---|---|---|---|
| `deck.open_area_ratio` | 0.62 | 0.75 | grating hover-power penalty 17 % → 7 %; grating mass −34 % |
| `battery.parallel` | 2 | 3 | longest endurance that keeps T/W ≥ 2 when free (11.4 min) |
| `battery.parallel` (2026-12-23) | 3 | 2 | CAD dock mass 0.105 kg per face: 6S3P gives T/W 1.85; 6S2P gives 2.12 and 7.6 min |
| `docking.dock_mass` (2026-12-23) | 0.025 | 0.105 | mean of the CAD probe and receptacle faces |
| `structure.arm_section`, `rim_section` (new, assumed) | – | 15×15×1, 8×20×1 mm 6061 | frame stress < 5 % of yield |

## 8. Open issues

1. Bench test of one installed rotor + motor + grating (thrust, power, temperature, noise).
2. Car body over a powered module: suction and thrust loss.
3. Measured dock stiffness; structure-aware platform control for 3–8 Hz modes.
4. REQ-ELEC-004 rewording (2 g near the reserve) or a documented P45B pulse rating.
5. Low-Reynolds grating loss; side-approach docking procedure in the simulation.
6. Full-scale: independent check of the deck sizing (the dominant result), and of the
   assumed structural/propulsion specific values.

## References

* Leishman, J. G., *Principles of Helicopter Aerodynamics*, 2nd ed., Cambridge University Press, 2006.
* Idelchik, I. E., *Handbook of Hydraulic Resistance*, 3rd ed., Begell House, 1996 (Diagram 8-1).
* Cheeseman, I. C., Bennett, W. E., *The effect of the ground on a helicopter rotor in forward flight*, ARC R&M 3021, 1955.
* Young, W. C., Budynas, R. G., Sadegh, A., *Roark's Formulas for Stress and Strain*, 8th ed., 2012 (Table 11.2).
* Budynas, R. G., Nisbett, J. K., *Shigley's Mechanical Engineering Design*, 10th ed., 2015 (ch. 6).
* Przemieniecki, J. S., *Theory of Matrix Structural Analysis*, McGraw-Hill, 1968.
* Plett, G. L., *Battery Management Systems*, vol. 1, Artech House, 2015.
* Drela, M., *First-Order DC Electric Motor Model*, MIT, 2007.
* APC Propellers, performance file PER3_6x4E.dat (v2022-0915) and RPM limits, apcprop.com.
* Molicel INR-21700-P45B datasheet (values as published by distributors, e.g. nkon.nl, imrbatteries.com).
* 2207 motor specifications as published by resellers for T-Motor F50 2207 and VCI 2207 (rcdrone.top), and Mini Quad Test Bench (miniquadtestbench.com).
* ASM Aerospace Specification Metals, Aluminum 6061-T6 data sheet.
* Wikipedia, *Boeing CH-47 Chinook* (Specifications CH-47F) and *Mil Mi-26* (Specifications, Jane's 2003–2004).
* WMO, *Guide to Meteorological Instruments and Methods of Observation* (WMO-No. 8), Beaufort scale.
