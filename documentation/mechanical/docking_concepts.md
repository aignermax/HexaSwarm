# HX-500 docking: concepts, decision, chosen design, calculations

Status: preliminary, not manufacturing-released, not flight-qualified (rev A3, 2026-12-23).
Nothing here is measured: values are decisions, assumptions or calculations. Ordering or
manufacturing any part needs the owner's explicit approval.
Model: `engineering/cad/parts/dock.py`. Calculations: `engineering/cad/dock_calcs.py` and
`engineering/cad/float_mount.py`, checked by `engineering/cad/tests/test_cad_dock_calcs.py`,
`test_cad_float.py` and `test_cad_geometry.py`. Interface for the simulation:
`engineering/generated/dock_geometry.json`.

Value labels used below: **[D]** decision (hx500.yaml `kind: decision`), **[A]** assumed,
**[C]** calculated here, **[Doc]** documented source (standard or datasheet class, cited).

## 1. Requirements and boundary conditions

| Item | Value | Source |
|---|---|---|
| Faces, roles | 6 faces; 0, 2, 4 probe, 1, 3, 5 receptacle; face d meets the neighbour's face d+3 | [D] geometry convention |
| Capture | lateral ≤ 12 mm, angular ≤ 5° (REQ-DOCK-001) | [D] |
| Retention | passive, ≥ 400 N axial per face (REQ-DOCK-002) | [D] |
| Joint loads | \|F\| ≤ 300 N, \|M\| ≤ 8 N·m per face (REQ-DOCK-005) | [D] |
| Verification | latch sensors + force check before the module counts as load-bearing (REQ-DOCK-003) | [D] |
| Compliance | 2.0e4 N/m translational per face (range 1e4 to 5e4) [D] simulation S03; damping ratio 0.15 (range 0.05 to 0.25) | [A] elastomer estimate, section 4 |
| Corner withdrawal | a module docked on two faces 60° apart leaves along their bisector, 30° off each pin axis; 25 mm along that path without contact beyond the float | [D] review of PR #2, ADR-0007 (S09, simulated) |
| Ejector | 8 N at the seat, 0 N after 6 mm (`docking.ejector_force`, `ejector_stroke`) | [D] ADR-0007 (S09, simulated) |
| Docking push | 20 N axial during capture | [A] `cad.dock.docking_push_force` |
| Friction | μ = 0.2 (steel on anodised Al / PA12-CF, dry), range 0.1 to 0.35 | [A] |

The compliance line is new in rev A2. Simulation S03 showed that rigid locks over-constrain
closed hexagon loops: a 1 mm misfit pulled locks open at more than 3 kN. The receptacle
insert therefore floats ±1 mm in all three axes on elastomer pads (section 4).

## 2. Concepts considered

| | Concept | How it works |
|---|---|---|
| A | **Tapered pin + spring-held latch bolt** (chosen) | Probe pin with a 35° nose enters a 35° cone on the opposite face and locates on a short H8 land. A spring pushes a sliding bolt into a notch on the pin: passive lock. A micro servo pulls the bolt back to release. One anti-roll dowel, four contact pads, an ejector. |
| B | Electro-permanent magnet (EPM) faces | Magnetic steel pole pieces on every face. A current pulse switches the magnet on or off, and it holds without power. Alignment comes from shallow cones. |
| C | Rotating hook / claw (androgynous) | Every face has a hook plate that rotates behind a lip on the neighbour. Gendered roles are not needed. |
| D | Ball-lock pin (quick-release style) | Pin with spring-loaded balls that snap into a groove in the receptacle bore. Release by an inner plunger. |

Concept D is the rigid lock that was simulated in S03. Concept A with rigid mounting has the
same over-constraint problem. Any of the concepts can carry the compliant float of section 4.
The float is scored separately as "misfit tolerance".

### Weighted decision matrix

Scores 1 (poor) to 5 (good). The scores are engineering judgement [A], not measurements.

| Criterion | Weight | A pin + bolt | B EPM | C hook | D ball-lock |
|---|---:|---:|---:|---:|---:|
| Passive retention ≥ 400 N, defined failure mode | 0.20 | 5 | 2 | 4 | 5 |
| Capture range (12 mm, 5°) without precise flight | 0.15 | 5 | 3 | 2 | 4 |
| Mass per face pair | 0.15 | 4 | 2 | 3 | 4 |
| In-house manufacture (2.5D mill, FDM) | 0.15 | 4 | 2 | 3 | 2 |
| Lock verification by sensors | 0.10 | 5 | 3 | 3 | 3 |
| Release power and reliability | 0.10 | 4 | 4 | 3 | 3 |
| Misfit tolerance in closed loops (float can be added) | 0.10 | 4 | 4 | 2 | 3 |
| Contamination / wear | 0.05 | 3 | 4 | 3 | 2 |
| **Weighted sum** | 1.00 | **4.40** | **2.75** | **2.95** | **3.50** |

Why the other concepts lost:

- **B, EPM.** A holding force of 400 N needs pole area and mass of the order of the whole
  dock budget. It is also very sensitive to the air gap: the ±1 mm float would cut the force
  sharply. Shear is carried only by friction, unless cones are added.
- **C, hook.** The capture range is small: the hook needs the faces to be near-aligned before
  it rotates. The 3D parts (hooks) are not 2.5D, and lock detection is indirect.
- **D, ball-lock.** It is strong and compact, but the balls and hardened groove need a lathe and
  heat treatment. Sensing the ball position is hard. The rigid version is the S03 failure case.

## 3. Chosen design (concept A), rev A3

Dock-local frame: u along the outward face normal (u = 0 on the face plane), t = CCW tangent,
z = body z; d = −u is the depth into the receptacle. All dimensions in mm; values from
hx500.yaml `docking` and `cad.dock`.

Rev A3 answers the review of PR #2: the rev A2 pin (40 mm long, Ø10 H8 bore 11 mm long behind a
straight nose bore) and the anti-roll dowel (16 mm deep in a Ø8 bore) jam when a corner module
withdraws (section 3.6). Rev A3 also adds the ejector, the bolt upper stop and the latch cam.

### 3.1 Probe side (faces 0, 2, 4)

- **Probe pin HX-ST-01.** 1.4305 stainless, Ø10 h9, protrudes **27** from the face. Its nose
  has the cone's **35°** half angle and ends in r 1.5 after 5.0 mm. Seated, the tip is 23.0 deep
  and the full diameter reaches 18.0 deep, i.e. only **0.86 mm** into the 10 H8 land.
  - Latch notch: a 2.5 deep flat on the **underside**, 13.7 to 17.5 deep when seated.
  - Anti-rotation flat on top for an M4 set screw; Ø5 lightening bore that ends 2.7 before
    the notch.
  - Held in the Al pin block HX-AL-04 (bore 10 H7), bolted to the dock spoke with 2× M4×10.
- **Anti-roll dowel.** ISO 8734 6×20 at t = +30, protruding 12 (8 into the receptacle).
- **Housing HX-PR-07.** Printed PA12-CF; carries the four contact pads and the dowel boss.

### 3.2 Receptacle side (faces 1, 3, 5): floating insert

- **Lead-in.** One 35° cone, mouth r 17 (12 mm capture), reaches r 5 at 17.1 deep. The first
  11.8 mm are the printed cone HX-PR-09, the rest is cut in the Al latch core. Behind the cone
  comes the **10 H8 land**, flat-bottomed at 23.5 (0.5 tip clearance). Only its first 0.86 mm
  carry the pin's full diameter; the 35° nose lies in the rest.
- **Latch core HX-AL-05** (6061-T6, hard anodised). It carries:
  - the cone end and the land (front);
  - the latch bolt HX-AL-06 (3 × 10 × 10, 4 travel) in a 3.2 slot **open from the top**,
    with full-radius ends outside the bolt corners; the compression spring (preload 6 N [D],
    rate 1000 N/m [A]) in a Ø5.5 bore from below with an M6×0.75 plug;
  - the **bolt upper stop**: an ISO 8734 2×8 pin across the slot, in an elongated hole of the
    bolt. Undocked, the spring lifts the bolt only to the locked height (top 2.6 below the pin
    axis), so the pin nose meets the bolt's chamfered edge, never its vertical face;
  - the **ejector** (section 3.3) in a Ø5.5 bore from the rear behind a 2 mm web;
  - the **pin-seated Hall sensor** beside the ejector head and the **bolt Hall sensor** under
    the bolt. Both ride on the insert, so a latched probe always reads "seated", whatever the
    float position;
  - two ears, 3 (u) × 4 (t) × 16 (z), around the pin axis: the axial hard stops.
- **Cone HX-PR-09.** Printed PA12-CF; its 5 mm flange is clamped to the core front by 2× M3×12
  DIN 7984 from the front into the Al (7 mm engaged). No heat-set inserts: the rev A2 3 mm
  flange was too thin for them. The flange also retains the stop pin.
- **Carrier HX-AL-07 (lower half) + HX-AL-08 (upper half).** 6061-T6, split at the pin axis,
  joined by 4× M3×25 (8 mm engaged), bolted to the spoke with 2× M4×10 from below (7 mm
  engaged, tapped through the 8.5 mm floor). Outer width 33. The cavity is the core plus
  1.0 mm in t and z; the ear slots give the ears 1.0 mm in u. These are the **hard stops**.
  Each half is cut from the parting plane, so no pocket is deeper than 4 × its tool diameter
  (`manufacturing.md`).
- **Float pads HX-BY-05.** 8 bonded polyurethane pads, about 25 Shore A [A]: 2 with normal t
  (carrier walls), 2 with normal z (bonded in pockets in the core top and bottom), each 5×5×4;
  4 with normal u, two on each ear, 3.5×3.5×4. Pockets 2.9 deep give a 0.1 mm preload.
- **Housing HX-PR-08.** Printed PA12-CF, not load-bearing. It carries the face pads, a window
  around the floating cone (r 18.5 + 1.0 + 0.3), the anti-roll groove (section 3.4) and the
  release servo with the latch cam (section 3.3).
- **Load sensing.** A strain-gauge full bridge on the outer face of the −t wall of the lower
  carrier half, beside the ear slot, read by an HX711-class ADC. It sees the pull-out load
  once the insert reaches its axial stop (above about 20 N). At 400 N the wall strain is only
  of the order of 1e-4, so this needs a thinned flexure web and a bench calibration.
  **Open:** ADR-0002 asks for a 3-axis load cell; rev A3 measures one axis.

### 3.3 Ejector and latch cam

- **Ejector.** A plunger HX-ST-02 (Ø3.5 stainless stem, Ø5×2 NdFeB disc magnet as its head)
  pushes the pin tip. Spring HX-BY-06: a stock compression spring d 0.5, De 5, L0 11, rate
  1.33 N/mm [C] (catalogue part to be picked against its datasheet). Seated it gives 8 N; it
  reaches its free length, and 0 N, after 6 mm, when its head lands on the web. These are the
  simulation's `docking.ejector_force` and `ejector_stroke` (ADR-0007). The magnet head is
  also the target of the pin-seated Hall sensor. While latched, the ejector loads the notch with
  8 N inside the insert (pin → bolt → core → plunger), so the float does not see it.
- **Latch cam HX-PR-10.** An over-centre crank on the servo spline; the pull wire hangs on a
  crank pin at r 2.05. Turning it from 10° to 190° pulls 4.04 mm ≥ the 4 mm bolt travel.
  Past the dead centre at 180° a lug stops it, and the bolt spring then holds the crank there:
  **the bolt stays retracted during ejection even with the servo unpowered.** Turning back
  past the dead centre releases the bolt. The stop lug's counterpart on the servo bracket is
  not modelled yet.
- **Consequence for REQ-DOCK-004.** The crank's short lever lets the servo pull up to 73 N
  [C, servo torque assumed], so the bolt can be released against up to 308 N of axial pin load
  (rev A2: 44 N). That is still below the 400 N retention, but below 308 N "Unload precedes
  Unlock" now relies on the state machine, not on the hardware.

### 3.4 Anti-roll dowel and groove

The receptacle has a horizontal groove instead of a dowel bore: open in t over the whole
housing width, ±4.0 in z (dowel radius + float) behind a 60° lead-in from a ±11 mouth. The
dowel therefore stops roll (z at t = 30) at ±1.9° after the 1 mm float, but it puts no
constraint on u or t, so the oblique withdrawal never loads it. While it is engaged (8 mm),
the dowel moves up to 8 tan 30° + 1.0 = 5.6 sideways; its clearance to the floating cone is 7.5
(margin 1.9 [C]). The 60° lead-in is steeper than the cone on purpose: z is not on the
oblique path, so the 35° rule does not apply to it.

### 3.5 Contact pads, load paths, sequence

The four pads per face sit at t = ±18, z = −34 and +26. Each stands off (gap − float)/2 = 1.5
from its face plane, so 1.0 mm stays between opposing pads when docked at the nominal 4 mm
gap. The pads are the compressive (push-in) hard stop of the float.

| Load | Within the float (≤ 1 mm) | Beyond the float |
|---|---|---|
| Pull-out (u+) | pin → bolt → core → u pads → carrier → spoke (≈ 20 N at 1 mm) | core ears on the slot faces of both carrier halves (lower half gauged) → 2× M4 → spoke |
| Push-in (u−) | pads as above | face pads (1.0 mm clearance closes) and the core ears |
| Lateral (t, z) | t/z pads (2.1e4 N/m) | core on the carrier walls / roof / floor |
| Roll about u | pads (≈ 1.1 N·m/rad) | dowel in its groove at ±1.9° |
| Pitch / yaw | u pads (≈ 1.5 N·m/rad) | core corners in the cavity, face pads |

Inside the float the joint is soft in rotation as well; `stiffness_rotational` (300 N·m/rad,
assumed) applies once the hard stops are reached.

Docking sequence:

1. Approach; the pin nose enters the cone (capture ±12 mm).
2. The pin centres. The dowel reaches its groove 8 mm before the seat; the pin play there
   (5.0) plus a 5° roll error at r 30 (2.6) gives 7.6 against 8.0 of groove capture.
3. 7.4 to 4.0 mm before the seat the nose cams the bolt down from its stop: 8.8 N.
4. 6.0 mm before the seat the pin tip meets the ejector; at the seat it pushes back 8 N. The
   largest push needed is 11.5 N against 20 N available [A].
5. The bolt snaps into the notch; both Hall sensors switch. Verify with the strain gauge
   (REQ-DOCK-003).

Undocking: the state machine unloads the joint, turns the cam over-centre (bolt retracted),
and the ejector pushes the probe 6 mm out; the module then leaves, along the bisector if it is
docked on two faces.

### 3.6 Corner withdrawal (oblique path) [C]

A module docked on two faces 60° apart cannot move along either pin axis; it leaves along their
bisector, 30° off each axis. Per mm of axial travel the pin must move tan 30° = 0.577 mm sideways
relative to its receptacle. Every cross section stays perpendicular to the common axis, so a
pin section of radius r offset by e fits a bore section of radius R if e + r ≤ R. The floating
insert can follow the pin by up to the float (1.0 mm) before it meets its hard stop.

`dock_calcs.oblique_withdrawal()` sweeps the seated pin profile along the path (25 mm, i.e.
21.65 mm axial) against the bore profile and returns the smallest margin
R + float − r − e. Rules that follow from it:

- A cone lets the pin out if its half angle exceeds 30°: it opens by tan 35° = 0.70 mm per mm,
  more than the 0.577 the path needs (35° leaves 21 % margin, the simulation's value).
- A cylinder of length L in a bore with clearance c needs L tan 30° ≤ c + float, so L ≤ 1.7 mm
  for c = 0 and a 1 mm float. A 3 to 4 mm H8 land in contact with the full pin diameter does not
  pass. Rev A3 therefore keeps the land in the bore but lets only **0.86 mm** of the pin's full
  diameter reach into it; the 35° nose behind it opens faster than the path. This was chosen over
  a barrel (crowned) pin, which would need a profile ground on a lathe; the short land needs only
  the existing bright bar and the milled nose.
- The pin must not reach deeper than the cone allows: its full diameter may end at most about
  1.7 mm into the land, so the pin got shorter (27 instead of 40 protrusion), and the bolt plane
  moved to 14 deep.

| Geometry | Contact beyond the float | Smallest margin | Float used |
|---|---|---|---|
| rev A3 (35°, 0.86 mm land engagement) | none over 25 mm | 0.50 mm at 0.9 mm axial | 0.50 of 1.0 mm |
| rev A2 (30°, 40 mm pin, 11 mm H8 bore) | jams after 1.73 mm axial (2.0 mm along the path) | −4.2 mm | — |
| rev A2 anti-roll dowel (Ø6 in Ø8, 16 deep) | jams after 1.73 mm axial | — | — |
| rev A3 dowel in the groove (open in t) | none: z only | 1.9 mm to the floating cone | — |

Tests: `test_cad_dock_calcs.py` runs the profile sweep on rev A3 (passes), on the rev A2
profiles (must jam after 1.7 mm: it does), and on a pin 1 mm longer (must jam: it does, so the
check is not blind). It also moves the pin and dowel solids along the path on both sides of the
face against the core, cone, retracted bolt and housing, with the insert shifted by at most the
float.

## 4. Compliant float (simulation S03 decision)

### Stiffness [C]

The pad modulus comes from Gent's empirical Shore-A relation:

E = 0.0981 (56 + 7.62 S) / (0.1375 (254 − 2.54 S)) MPa, which gives E = 0.92 MPa at 25 Shore A.

Further assumptions: G = E/3; compression modulus of a bonded pad E_c = E (1 + 1.5 S²) with
shape factor S = ab / (2 (a+b) h).

Along an axis, the pads whose normal lies on that axis act in compression; all others act in shear:

| Axis | Pads in compression | Pads in shear | k [N/m] |
|---|---|---|---:|
| t | 2 lateral | 2 lateral + 4 axial | 2.09e4 |
| z | 2 lateral | 2 lateral + 4 axial | 2.09e4 |
| u | 4 axial | 4 lateral | 1.98e4 |

The axial pads have half the area of the lateral ones, which makes the three axes nearly
equal. The target is 2.0e4 N/m [D]; the result is within 5 %. The test checks ±10 % and the range 1e4 to 5e4.

Uncertainty: such modulus estimates scatter by about ±30 %, and the Shore hardness of pad
stock is ±5 A. Pads have to be measured on a test rig before the float values go into the
simulation as anything but "calculated". The tolerated hardness band is 20 to 30 A.

### Hard stops and retention [C]

- At 1.0 mm the pads carry only about 20 N. All loads above that, including the 400 N
  retention and the 300 N joint limit, go through metal contact.
- The ear root is 3 mm (u) × 16 mm (z), 4 mm deep. At 400 N it sees 16.7 MPa bending and 3.1 MPa bearing,
  against 276 MPa yield for 6061-T6.
- The 2× M4×10 carrier screws: the 400 N pull acts 35.5 mm above the spoke, and the screws are
  22.3 mm apart. That gives 0.64 kN tension on one screw, 73 MPa in an 8.8 screw (A_s 8.78 mm²).
  The screws pass the 3 mm spoke and engage 7 mm of the 8.5 mm floor (tapped through), so they
  do not bottom out (rev A2: M4×12 in 6 mm deep holes did).
- The pad strain at the stop is (1.0 + 0.1)/4 = 27.5 %. That is acceptable for PU in
  occasional compression, but it is a fatigue item (section 5).

### Damping

A hysteretic elastomer gives an equivalent damping ratio of about η/2 at resonance. η is about
0.1 to 0.2 for general-purpose PU, and up to about 0.5 for high-damping visco-elastic grades.
Those are typical literature values; no supplier value has been verified, and nothing is
measured. The float therefore gives **ζ ≈ 0.05 to 0.25** [A]. `docking.damping_ratio` is set
to **0.15 [A]**, the middle of that band; it replaces the 0.7 the simulation used before.

Simulation evidence (simulated, not measured): ADR-0006 replaced the latched joint model by an
explicit spring-damper and ran all 12 scenarios with the CAD mass. The latched joint passes at
k_r 50 to 300 N·m/rad for ζ 0.05 to 0.15 (and up to 0.7); a stiff joint (k_r 2000 N·m/rad) needs
ζ ≥ 0.15. The capture phase (cone contact before latching) is not run at ζ = 0.15: the
simulator clamps its damping to ζ ≥ 0.3. If 0.15 proves too low on the rig, the options are a
high-damping grade, active damping by the flight controller, or a squeeze film between core and
carrier; none is designed yet.

## 5. Calculations [C]

`python engineering/cad/dock_calcs.py` prints all values. Results for rev A3 (all calculated):

| Check | Result | Limit | Status |
|---|---|---|---|
| Lateral capture | 12.0 mm (+1.0 mm float) | ≥ 12 mm | met, no margin without the float |
| Corner withdrawal, 25 mm at 30° | 0.50 mm margin, 0.50 of 1.0 mm float used | > 0 | met |
| Dowel error at 5° roll | 7.6 mm | 8.0 mm groove capture | met, small margin |
| Cam-in force on the bolt at its stop (35° nose, μ 0.2) | 8.8 N | 20 N push [A] | met |
| Largest docking push (cam-in + ejector, or seat) | 11.5 N | 20 N push [A] | met |
| Bolt shear at 400 N (10 × 3) | 13.3 MPa | 92 MPa (yield/3) | met |
| Notch bearing at 400 N (15.4 mm² segment) | 26.1 MPa | 95 MPa (1.4305 yield/2) | met |
| Release possible up to (crank r 2.05, servo 73 N [A]) | 308 N axial | must be < 400 N | met; see section 3.3 |
| Ejector spring: solid length / shear stress | 3.6 < 5.0 mm / 852 MPa | seated length / 1080 MPa [A] | met |
| Latch spring: solid length | 4.5 mm | 5.4 mm retracted | met |
| Hertz line contact, nose on PA12-CF cone at mid-capture | 36.8 MPa | 50 MPa (PA12-CF yield [A]) | met, margin 1.36 |
| Seated pin bearing on the 0.86 mm land at 300 N | 34.7 MPa | 92 MPa | met |
| Pin bending fatigue, ±150 N, 1e6 cycles, Kt 1.3 [A] | 48.8 MPa amplitude | 180 MPa [A] | SF 3.7 |
| Ear fatigue at the same amplitude | 6.3 MPa | 96.5 MPa (6061-T6, 5e8 [Doc]) | met |

Contact-stress method:

- The nose and the cone share the 35° half angle, so an off-centre pin touches along a
  generator line of 6.1 mm.
- In the normal section the radii are r/cos 35°. The capture normal force is push/sin 35° =
  35 N (frictionless bound). Result: p_max = √(F E* / (π L R)) = 37 MPa.

Assessment: PA12-CF will wear here and may creep. If cone wear shows in tests, the fallback is
an Al or hard-anodised cone; the cone is a separate part (HX-PR-09) for that reason. The land
contact is an edge (0.86 mm): break the pin's body-to-nose edge with R0.5 (not modelled).

Fatigue method and limits:

- The spectrum is an assumption (±F_limit/2, fully reversed, 1e6 cycles). The flight and
  platform simulations have to supply a real load spectrum.
- The lever runs to the middle of the land engagement (24.6 mm; rev A2: 36.9 mm).
- The 1.4305 fatigue value is assumed (0.35·Rm).
- The pads are not fatigue-rated here. Test pads at 27.5 % strain for 1e5 cycles before flight.

## 6. Pogo pins for power or data through the dock: investigated, not in rev A

| Option | For | Against |
|---|---|---|
| Power sharing (6S bus between modules) | Could balance batteries across the platform | Hover current per module is tens of amperes, far beyond spring contacts of this size. Arcing on undock under load. A fault could short two packs. Adds a power-path safety case. |
| Wired data (CAN or RS-485, 2 to 4 contacts) | Deterministic link, no RF; could carry the "docked" status | Wi-Fi mesh and UWB already link every module (ADR-0002). Lock status comes from the Hall sensors. Contacts must tolerate ±1 mm float plus capture scatter, so the spring stroke must be ≥ 3 mm. Dirt on an exposed face. |
| No contacts (chosen for rev A) | No arcing, no contamination path, no mass; the float stays free | No wired fallback if RF fails |

**Decision:** no power and no data through the dock in rev A. The probe and receptacle housings
keep a free zone at t = 0, z = +14 to +26 between the upper pads. A 4-pole spring-contact
block could be added there later for CAN + docked-detect + GND, without changing the load path.
Revisit this if RF links prove unreliable inside a docked platform; the metal hub plates and
arms form partial shields.

## 7. Open issues

1. Pad stiffness and damping have to be measured on a rig. ζ = 0.15 is an estimate from
   literature loss factors (section 4).
2. Only one load axis (strain-gauge bridge on the carrier, pull-out); ADR-0002 asks for 3-axis.
   The signal level is unverified.
3. `docking.dock_mass` is now 0.118 kg per face [derived from the CAD rev A3]: the mean of a
   probe face (0.075 kg) and a receptacle face (0.160 kg). The dock spokes count as frame. Rev A3
   added 0.079 kg per module against rev A2 (module_design.md section 6). The core and both
   carrier halves are solid blocks; lightening them is the main lever on the mass.
4. PA12-CF cone wear and creep (Hertz margin 1.36).
5. The lateral capture equals the requirement exactly (12 mm); the float adds 1 mm in practice.
6. The release servo torque (0.15 N·m) is assumed; confirm it on the chosen part. With the
   crank the servo can release up to 308 N of axial load (section 3.3).
7. The bolt slot (3.2 wide, 27.7 deep from the top) exceeds the 4 × D rule for end mills; it
   needs a long-neck Ø3 end mill or wire EDM (manufacturing.md).
8. The latch cam's stop lug counterpart on the servo bracket and the cam follower path of the
   pull wire are not modelled.
9. The corner withdrawal is checked geometrically, without friction or the flight dynamics of
   the leaving module; S09 (ADR-0007) covers the dynamics in simulation.
