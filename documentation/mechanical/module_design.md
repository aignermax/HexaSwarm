# HX-500 module: mechanical design

Status: preliminary, not manufacturing-released, not flight-qualified (rev A4, 2026-12-23: dock
rev A3 plus the canted motor seats of ADR-0009).
Model: `engineering/cad/` (CadQuery). Run `python engineering/cad/build_all.py` to regenerate
every output, and `pytest engineering/cad` to check it. All dimensions come from
`engineering/parameters/hx500.yaml`. Shared values are in the top sections; CAD-only values
are in the `cad:` section. Value labels: **[D]** decision, **[A]** assumed, **[C]** calculated,
**[Doc]** documented.

## 1. Frame convention (interface, fixed)

- Body frame: origin at the hex centre in plan, z = 0 at mid-height of the body (85 mm tall), z up.
- Face i has its outward normal at 60°·i, and its vertex at 30° + 60°·i.
- Rotor i sits on the vertex direction i at r = 170 mm. Its spin is PPNPNN, `[+1, +1, −1, +1, −1, −1]`
  (CCW seen from above = +1), set by `geometry.rotor_spin_pattern` (ADR-0009). CCW rotors carry the
  HX-BY-11 propeller and CW rotors the HX-BY-12 propeller, so the module has 3 of each.
- Rotor i is canted by `geometry.rotor_cant` = [+10, −10, +10, −10, +10, −10]° about its arm axis;
  "+" tilts the thrust axis towards the counter-clockwise tangent:
  axis = (−sin a·sin c, cos a·sin c, cos c), a = 30° + 60°·i (ADR-0009, section 2a).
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

- **Flight loads.** Thrust goes from the motor through its canted seat (HX-AL-09) into the Al
  arm, then to the hub plate. The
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

## 2a. Canted motor mounts (ADR-0009)

Every motor stands on a seat HX-AL-09 (6061-T6, 14.5 g [C]) whose top face is tilted by
|`geometry.rotor_cant`| = 10° [D] about the arm axis. Model: `engineering/cad/rotor_mount.py`
(geometry and clearances), `engineering/cad/parts/motor_seat.py` (solid); results in
`engineering/generated/rotor_mounts.json`.

- **One seat, one arm, both signs.** The seat is built for "+"; on the "−" rotors (1, 3, 5) the
  same part is turned by 180° about the rotor axis. Its two ears lie on the arm axis at the rotor
  ±22 mm and take 2× M3×8 from below the arm, so one arm part serves every rotor. The motor
  bolts to the seat with 4× M3×6 DIN 7984 from below, heads in spot faces square to the motor
  axis; the arm under the seat is a solid Ø44 pad.
- **Propeller on the duct axis.** The seat moves the motor base 4.08 mm [C] towards its high
  edge, (motor height + half hub) · sin 10°, so the tilted propeller hub stays on the duct axis
  (`cad.frame.motor_seat_keep_prop_on_axis` [D]). The blade circle then reaches the duct wall
  only at its radial tips, at the untilted clearance.
- **Seat thickness** 3.5 mm at the low edge [D], 9.14 mm at the high edge, 6.32 mm on the motor
  axis [C]. The low edge is set by the screw heads: they stay 0.3 mm inside their spot faces.

Blade-tip clearance, tip circle of Ø152.4 mm (`geometry.rotor_diameter`), required
`geometry.rotor_tip_clearance_min` = 8 mm [A]; all values calculated, checked on the solids by
`tests/test_cad_rotor_mount.py`:

| to | clearance | note |
|---|---:|---|
| duct wall, radial tips | **8.0 mm** | = the minimum; 9.2 mm at the tangential tips |
| duct wall without the 4.08 mm shift | 5.1 mm | rejected layout, below the minimum |
| underside of the grating (ribs, ring, hub disk) | 33.3 mm | tips rise 13.2 mm |
| exhaust guard | 14.2 mm | tips drop 13.2 mm |

The table is for the blade-tip circle. A blade tip 2 mm thick [A] comes 0.01 mm closer to the
duct wall near the radial tips, because its tilted edges lean outwards (7.99 mm). The test also
sweeps a disk of r + 7.95 mm, ±1 mm about each tilted propeller plane, against every other part
of the module (rotors 0 and 1, both cant signs), and checks every propeller axis against the
ADR-0009 formula. The exhaust guards are cut around the seat outline of both signs
(0.5 mm gap). The grating needs no change: the propeller sits 33 mm below it.

## 3. Layout

| Item | Where | Note |
|---|---|---|
| Battery 6S3P (`battery.parallel` = 3): 131 × 72.5 × 66.5 envelope (21.5 mm cells [A], 1 mm holder wall [A]) | core, on the tray, which lies on the hub plate (top of tray at z = −36); pack top at z = 30.5, 1.5 mm under the hatch ribs; in plan 1.3 mm inside the core-shell wall and the ESCs | Tool-less exchange: lift the hatch after two quarter-turn latches. REQ-MECH-005 asks for ≤ 60 s, which still has to be demonstrated. The bay height is tight: with 21.7 mm cells (check the P45B maximum diameter on the datasheet) the clearance to the hatch ribs falls to 0.9 mm and to the ESCs to 0.7 mm. The slow interference test checks the nominal pack against every part. |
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
6 × 12.13 / (2 g), without the 2.6 % that the canted rotors give up at full thrust. The earlier
3.5 kg came from an assumed 1.2 kgf per rotor.

| | 6S3P (decision) | 6S2P (rejected) |
|---|---:|---:|
| Module total from the CAD, rev A4 | **4.028 kg** | 3.532 kg |
| Budget for T/W 2 | 3.70 kg | 3.70 kg |
| Margin | **−0.33 kg (over)** | +0.17 kg |
| T/W, CAD mass (6 × 12.13 N, upright) | 1.84 | 2.10 |
| T/W, CAD mass, canted (70.9 N level) | 1.79 | 2.05 |
| Analysis (`results.json`, dock mass 0.118 kg per face) | 4.08 kg, T/W 1.77, 9.0 min | 3.59 kg, T/W 2.02, 7.1 min |

All values calculated. **Decision 2026-12-23: the pack stays 6S3P, and the module is over
budget.** The CAD bay holds the three-layer pack (section 3), so nothing physical forces 6S2P,
and 6S3P gives 9.0 min against 7.1 min and 135 A against 90 A of continuous current. The
price is REQ-PROP-002: T/W 1.84 from the CAD mass (1.79 with the canted rotors), against 2.0.
The CAD test `test_module_mass_within_budget` is marked as an expected failure (strict) until
this is closed. The cause is the docking hardware: the analysis budgeted 0.025 kg per face, and
the CAD rev A3 has 0.075 kg per probe face and 0.160 kg per receptacle face, 0.71 kg for six
faces plus 0.07 kg of dock spokes; rev A3 added 0.079 kg against rev A2 (the corner-withdrawal
redesign, the ejector, the latch cam and the two-piece carrier, `docking_concepts.md` section 3).
Rev A4 adds the six canted motor seats (0.087 kg) and the
larger arm pads (0.021 kg).

To close REQ-PROP-002 with 6S3P, one of these has to move:

- **mass, −0.33 kg or more on the CAD module**, most of it from the docks: lightening pockets in
  the two-piece carrier and the latch core (they are solid blocks, 0.12 kg for one receptacle),
  a hollow or titanium probe pin (about −0.03 kg for three), lighter housings; thinner pod-shell
  decks; printed PA12-CF motor seats instead of aluminium (about −0.05 kg, needs a heat and
  creep test under the motor);
- **REQ-PROP-002**: accept T/W 1.8 for the free module;
- **rotor thrust**: a measured static thrust of at least 13.5 N per rotor with the CAD mass and the canted rotors
  (the analysis value is 12.13 N, [C] from APC data with an assumed 0.90 correction).

The thrust per rotor behind the budget has to be measured on the motor/propeller test stand.
Until then both margins carry that uncertainty.

## 7. Verification in the repository

- `pytest engineering/cad`:
  - canted rotor mounts: axes against ADR-0009, hub on the duct axis, blade-tip clearance to
    duct, grating and guard, tilted clearance disk against every part (`test_cad_rotor_mount.py`);
  - geometry: flat-to-flat 500 mm, duct coverage, open area, envelopes,
    dock alternation and mirror, prop handedness, one solid per made part; the docked pin,
    bolt, stop pin and ejector on the solids (`test_cad_geometry.py`);
  - corner withdrawal: profile sweep and solid sweep along the 30° path, and the same sweep
    failing on the rejected rev A2 profiles (`test_cad_dock_calcs.py`);
  - float hard stops on the solids, including the ear-slot axial stop (`test_cad_float.py`);
  - manufacturing claims: stock, setup counts, tool diameter and reach against
    `manufacturing.md` (`test_cad_manufacturing.py`);
  - outputs: JSON schemas, STEP re-import, file sizes, GLB triangle count and units; the CI
    freshness check of the committed generated files (`check_generated.py`);
  - docking calculations (`test_cad_dock_calcs.py`); deck calculation (`test_cad_deck_calcs.py`);
  - pairwise interference (marked slow).
- `python engineering/cad/interference.py`: pairwise interference. It uses booleans plus a
  point-classification fallback, because OpenCascade's boolean common returned an empty result
  for one real overlap.
- `python engineering/cad/solidcraft/verify_steps.py`: an independent STEP import and mass
  check in SolidCraft (ADR-0005).
