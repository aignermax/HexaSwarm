# HX-500 module: mechanical design

Status: preliminary, not manufacturing-released, not flight-qualified (rev A2, 2026-12-22).
Model: `engineering/cad/` (CadQuery). Run `python engineering/cad/build_all.py` to regenerate
every output, and `pytest engineering/cad` to check it. All dimensions come from
`engineering/parameters/hx500.yaml`. Shared values are in the top sections; CAD-only values
are in the `cad:` section. Value labels: **[D]** decision, **[A]** assumed, **[C]** calculated,
**[Doc]** documented.

## 1. Frame convention (interface, fixed)

- Body frame: origin at the hex centre in plan, z = 0 at mid-height of the body (85 mm tall), z up.
- Face i has its outward normal at 60°·i, and its vertex at 30° + 60°·i.
- Rotor i sits on the vertex direction i at r = 170 mm. Its spin is PPNNPN, `[+1, +1, −1, −1, +1, −1]`
  (CCW seen from above = +1), set by `geometry.rotor_spin_pattern`. CCW rotors carry the
  HX-BY-11 propeller and CW rotors the HX-BY-12 propeller, so the module has 3 of each.
- Faces 0, 2, 4 carry probes and faces 1, 3, 5 carry receptacles. Face d meets the neighbour's face d+3.

## 2. Architecture and load path

```
            deck petals + inlet grating + duct  (6 x PA12-CF "rotor pod" shells)
                 |  screwed down through duct bosses
  motor -> Al motor arm (3 mm, 6061) -----+---- Al hub plate (2 mm) ---- core shell / battery / hatch
                                          |
  dock spoke (3 mm, 6061) ----------------+  (arms and spokes lap under the hub plate, M3)
      |                                    
  probe: Al pin block + 1.4305 pin     receptacle: Al carrier + floating Al latch core (elastomer float)
```

- **Flight loads.** Thrust goes from the motor into the Al arm, then to the hub plate. The
  arms are 2.5D plates, 20 mm wide and 3 mm thick, stretching from r = 40 to r = 262 mm. They
  lap under the hub plate with 2× M3 each.
- **Docking loads.** The pin block (probe) or the insert carrier (receptacle) passes them to
  the Al dock spoke (10 × 3 mm), and from there to the hub plate. The printed housings carry
  no primary load.
- **Deck loads (vehicle).**
  - Over the rotors the load path is: grating, ring and radial ribs, duct wall, then the arm
    via duct bosses.
  - Over the core, the hatch carries the load to the core shell.
  - The printed pod shells transfer deck loads only over short spans (section 4).
- **Ducts.** Every rotor sits in a 1.0 mm PA12-CF duct with bore radius 84.2 mm, i.e. 8 mm tip
  clearance [D]. Adjacent bores are only 1.6 mm apart at the pinch, on the face directions.
  The ducts are therefore part of six kite-shaped pod shells, separated by 0.5 mm seams on
  the face directions. Each shell fits the 256³ mm printer envelope.
- **Exhaust guard.** PETG hex mesh under each rotor. The duct (side view) and the guard plus
  the grating (plan view) cover every rotor disk (REQ-MECH-006).

## 3. Layout

| Item | Where | Note |
|---|---|---|
| Battery 6S·P: 131 × 72.5 × 45 (6S2P) or × 66.5 (6S3P), from `battery.parallel` | core, on the tray, which lies on the hub plate (top of tray at z = −36) | Tool-less exchange: lift the hatch after two quarter-turn latches. REQ-MECH-005 asks for ≤ 60 s, which still has to be demonstrated. |
| ESCs (2× 4-in-1) | on edge in the ±x corners of the core, x = ±70.8 | short motor leads along the arms |
| Flight controller | on edge in the +y crescent of the core, (0, 47) | |
| CM5 + carrier | on edge at (0, −46) | |
| Downward rangefinder | +y crescent at (14, 63), optics over a 22 × 12 window in the hub plate beside the 90° arm | baro vent Ø6 in the hub plate under the FC |
| UWB | (0, 66, 26) under the PETG hatch | PETG hatch, RF-transparent |
| Camera | face 0 at t = −58, looking along the face normal | board plus lens behind the panel |
| AprilTags | every face at t = +58 (36 mm tag) | pocket in the pod shell panel |
| Dock Hall sensors | on the floating latch core: pin-seated and bolt | they ride with the float |
| Dock load sensor | strain-gauge bridge on the −t wall of the insert carrier | 1-axis, pull-out (see docking_concepts.md, open issue) |
| Wiring | motor leads beside each arm; core harness and XT60 | |

## 4. Deck: REQ-MECH-002 and REQ-MECH-003

Wheel load (REQ-MECH-002): F = m_vehicle · g / 4 · 2.0 = 2.5 · 9.81 / 4 · 2.0 = **12.3 N** [C].
The vehicle mass of 2.5 kg is [A]. The tyre patch is 20 × 10 mm [A]. Criteria: stress
≤ yield/1.5 and deflection ≤ 2 mm. Calculation: `engineering/cad/deck_calcs.py`, checked by
`tests/test_cad_deck_calcs.py`.

| Member | Model | Stress [MPa] | Allow [MPa] | Deflection [mm] |
|---|---|---:|---:|---:|
| Grating mesh between ribs (1 wall 1.2 × 4.5 under the patch at 18.8 mm pitch, 34 mm span, simply supported) | beam | 25.9 | 33.3 (PA12-CF) | 0.28 |
| Radial grating rib (2.4 × 6, hub to ring, 34 mm, fixed-fixed) | beam | 3.6 | 33.3 | 0.01 |
| Hatch skin between ribs (1.6 PETG, 40 mm panel) | Roark point load on a plate | 5.3 | 23.3 (PETG) | 0.04 |
| Hatch rib with 40 mm of skin (T-beam, 156 mm span) | beam | 7.5 | 23.3 | 0.84 |

All pass. The assumptions are conservative: no load sharing between ribs and the mesh, and
the printed material yields are [A]. The most critical case is the mesh between ribs, at a
stress ratio of 0.78: at open area 0.75 the cells are 17.6 mm across, so only one wall sits under
the 20 mm patch. The mesh is 4.5 mm deep for that reason (4.0 mm would be at 0.98). FDM layers are weakest in z; the mesh walls carry this load in their
plane (x-y), which is the strong direction of printing.

Open area (REQ-MECH-003): the hex-mesh cell size is derived from the target open ratio
`deck.open_area_ratio` = 0.75 [D] (raised from 0.62 by the propulsion analysis). Cells that cross
a rib or the ring stay open, and cells cut by the duct bore are kept as partial cells, so the
open area lost is the footprint of the hub disk, the ring and the six radial ribs only; the cell
size carries a 1 % margin. The plan-view open ratio over every rotor disk is measured on the CAD
in `tests/test_cad_geometry.py`: 0.758, test limit ≥ 0.75 − 0.01. The pressure loss of the
grating is in the propulsion analysis (`documentation/engineering/propulsion.md`); it is not
tested.

## 5. Manufacturing summary

See `engineering/manufacturing/manufacturing.md` and `bom.csv`:

- every Al part is 2.5D from plate or block, needs ≤ 3 setups and fits the 300 × 300 mill envelope;
- every printed part fits the 256³ mm printer envelope;
- the probe pin is made on the mill in a collet block; there is no lathe.

## 6. Mass

Calculated from the CAD volumes and the YAML densities, plus the masses of purchased parts
from the YAML. The full table is in `engineering/generated/module_mass_properties.json`.

Budget: `cad.mass_budget` = **3.70 kg** [derived]. It is T/W = 2 (REQ-PROP-002) with the
propulsion analysis' maximum static thrust of 12.13 N per rotor (`propulsion.json`), so
6 × 12.13 / (2 g). The earlier 3.5 kg came from an assumed 1.2 kgf per rotor.

| | 6S2P (this branch) | 6S3P (PR #1 decision) |
|---|---:|---:|
| Module total from the CAD, rev A3 | **3.430 kg** | **3.926 kg** |
| Budget for T/W 2 | 3.70 kg | 3.70 kg |
| Margin | +0.27 kg | **−0.226 kg (over)** |
| T/W, CAD mass | 2.16 | **1.89** |
| Analysis mass budget (`results.json`, dock mass reconciled) | 3.59 kg, T/W 2.07 | 4.08 kg, T/W 1.82 |

All values calculated. **With the 6S3P pack from PR #1 the module is over budget.** The CAD
module is 3.926 kg against 3.70 kg, so T/W is 1.89 and REQ-PROP-002 fails. The cause is the
docking hardware. The analysis budgeted 0.025 kg per face; the CAD rev A3 has 0.075 kg per probe
face and 0.160 kg per receptacle face, which is 0.71 kg for six faces plus 0.07 kg of dock
spokes. Rev A3 added 0.079 kg against rev A2: the corner-withdrawal redesign, the ejector, the
latch cam and the two-piece carrier (`docking_concepts.md` section 3). The rest of the CAD module
is lighter than the analysis budget, which is why the CAD total is lower than the analysis total.

`docking.dock_mass` is now 0.118 kg per face (mean of the two face types). The mass closure in
`engineering/hexaswarm_eng` then selects 6S2P by its own rule (longest endurance with T/W ≥ 2),
so `battery.parallel` is 2 in this branch: 7.3 min hover to the reserve (calculated)
(REQ-ELEC-002 asks for ≥ 5 min). The core is laid out for the three-layer 6S3P pack (tray on
the hub plate, ESCs on edge in the corners, FC and rangefinder in the +y crescent), and the
interference check is clean with it, so going back to 6S3P is a parameter change.

To keep 6S3P, one of these has to move:

- **mass, −0.23 kg or more on the CAD module**, most of it from the docks: lightening pockets in
  the two-piece carrier and the latch core (they are solid blocks in rev A3, 0.12 kg for one
  receptacle), a hollow or titanium probe pin (about −0.03 kg for three),
  lighter housings; or thinner pod-shell decks;
- **REQ-PROP-002**: accept T/W 1.89 for the free module;
- **rotor thrust**: a measured static thrust of at least 12.6 N per rotor (the analysis value
  is 12.13 N, [C] from APC data with an assumed 0.90 correction).

The thrust per rotor behind the budget has to be measured on the motor/propeller test stand.
Until then both margins carry that uncertainty.

## 7. Verification in the repository

- `pytest engineering/cad`:
  - geometry: flat-to-flat 500 mm, tip clearance, duct coverage, open area, envelopes,
    dock alternation and mirror, prop handedness, one solid per made part; the docked pin,
    bolt, stop pin and ejector on the solids (`test_cad_geometry.py`);
  - corner withdrawal: profile sweep and solid sweep along the 30° path, and the same sweep
    failing on the rejected rev A2 profiles (`test_cad_dock_calcs.py`);
  - float hard stops on the solids, including the ear-slot axial stop (`test_cad_float.py`);
  - manufacturing claims: stock, setup counts, tool diameter and reach against
    `manufacturing.md` (`test_cad_manufacturing.py`);
  - outputs: JSON schemas, STEP re-import, file sizes, GLB triangle count and units;
  - docking calculations (`test_cad_dock_calcs.py`); deck calculation (`test_cad_deck_calcs.py`);
  - pairwise interference (marked slow).
- `python engineering/cad/interference.py`: pairwise interference. It uses booleans plus a
  point-classification fallback, because OpenCascade's boolean common returned an empty result
  for one real overlap.
- `python engineering/cad/solidcraft/verify_steps.py`: an independent STEP import and mass
  check in SolidCraft (ADR-0005).
