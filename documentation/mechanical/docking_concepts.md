# HX-500 docking: concepts, decision, chosen design, calculations

Status: preliminary, not manufacturing-released, not flight-qualified (rev A2, 2026-12-22).
Model: `engineering/cad/parts/dock.py`. Calculations: `engineering/cad/dock_calcs.py` and
`engineering/cad/float_mount.py`, checked by `engineering/cad/tests/test_dock_calcs.py` and
`test_float.py`. Interface for the simulation: `engineering/generated/dock_geometry.json`.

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
| Docking push | 20 N axial during capture | [A] `cad.dock.docking_push_force` |
| Friction | μ = 0.2 (steel on anodised Al / PA12-CF, dry), range 0.1 to 0.35 | [A] |

The compliance line is new in rev A2. Simulation S03 showed that rigid locks over-constrain
closed hexagon loops: a 1 mm misfit pulled locks open at more than 3 kN. The receptacle
insert therefore floats ±1 mm in all three axes on elastomer pads (section 4).

## 2. Concepts considered

| | Concept | How it works |
|---|---|---|
| A | **Tapered pin + spring-held latch bolt** (chosen) | Probe pin with a 30° nose enters a 30° cone on the opposite face, seats in an H8 bore. A spring pushes a sliding bolt into a notch on the pin: passive lock. A micro servo pulls the bolt back to release. One anti-roll dowel, four contact pads. |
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

## 3. Chosen design (concept A), rev A2

Dock-local frame: u along the outward face normal (u = 0 on the face plane), t = CCW tangent,
z = body z. All dimensions in mm; values from hx500.yaml `docking` and `cad.dock`.

### Probe side (faces 0, 2, 4)

- **Probe pin HX-ST-01.** 1.4305 stainless, Ø10 h9, protrudes 40 from the face, 30° half-angle
  nose ending in r 1.5. It has a latch notch: a 2.5 deep flat on the **underside**, because
  the bolt rises from below in rev A2. It also has an anti-rotation flat on top for an M4 set
  screw and a Ø5 lightening bore. It is held in the Al pin block HX-AL-04 (bore 10 H7), which
  is bolted to the dock spoke with 2× M4.
- **Anti-roll dowel.** ISO 8734 6×30 at t = +28, protruding 20.
- **Housing HX-PR-07.** Printed PA12-CF; carries the four contact pads and the dowel boss.

### Receptacle side (faces 1, 3, 5): floating insert

- **Floating insert.** It consists of:
  - the Al latch core HX-AL-05;
  - the printed lead-in cone HX-PR-09 (PA12-CF; mouth r 17, i.e. 12 mm capture, 30° half-angle, cone depth 20.8);
  - 2× M3×25 joining the two from the rear into heat-set inserts.

  The core carries:
  - the Ø10 H8 bore, 39 deep from the face;
  - the vertical latch bolt HX-AL-06 (3 × 10 × 10, 4 travel) and its compression spring
    (preload 6 N [D], rate 1000 N/m [A]);
  - an M6×0.75 plug;
  - the **pin-seated Hall sensor** at the bore bottom;
  - the **bolt Hall sensor** beside the bolt tail.

  Both sensors ride on the insert, so a latched probe always reads "seated", whatever the
  float position.
- **Carrier HX-AL-07 + cap HX-AL-08.** 6061-T6, bolted to the dock spoke with 2× M4 from below.
  The cavity is the core plus 1.0 mm on each side in t and z. Two ear slots take the core's 3 mm (u) × 4 mm (t)
  ears with 1.0 mm clearance in u. These clearances are the **hard stops**.
- **Float pads HX-BY-05.** 8 bonded polyurethane pads, about 25 Shore A [A]:
  - 2 with normal t and 2 with normal z, each 5×5×4;
  - 4 with normal u, two on each ear, each 3.5×3.5×4.

  The pads sit in 2.9 deep pockets that are milled from the top (2.5D), which gives a 0.1 mm
  preload.
- **Housing HX-PR-08.** Printed PA12-CF, and no longer load-bearing. It carries:
  - the face pads;
  - a window around the floating cone (radius 18.5 + 1.0 + 0.3);
  - the secondary (dowel) cone, mouth r 7, with a bore of Ø6 + 2×1.0. The dowel therefore
    does not constrain the float; it acts as the **roll hard stop** at ±2.0°;
  - the release servo.
- **Load sensing.** A strain-gauge full bridge is bonded on the outer face of the −t carrier
  wall beside the ear slot; the wall is the flexure, read by an HX711-class ADC. A button load
  cell was tried first, but it does not fit: the ear face is only 4 mm deep. The bridge sees
  the pull-out load once the insert reaches its axial stop, i.e. above about 20 N. Below
  that, the float force is k·x, which can be estimated from the commanded thrust. Estimated
  signal: at 400 N the wall strain is only of the order of 1e-4 (stress of a few MPa in
  6061). The bridge may need a thinned flexure web, so this needs a bench calibration.
  **Open:** ADR-0002 asks for a 3-axis load cell. Rev A2 measures one axis (pull-out).

### Contact pads

The four pads per face sit at t = ±18, z = −34 and +26. Each stands off (gap − float)/2 = 1.5
from its face plane. Docked at the nominal 4 mm face gap, 1.0 mm stays between opposing pads.
The pads are therefore the compressive (push-in) hard stop of the float, and they do not
over-constrain the joint at nominal.

### Load paths

| Load | Within the float (≤ 1 mm) | Beyond the float |
|---|---|---|
| Pull-out (u+) | pin → bolt → core → u pads → carrier → spoke (≈ 20 N at 1 mm) | core ears on the carrier slot faces → carrier (gauged wall) → 2× M4 → spoke |
| Push-in (u−) | pads as above | face pads (1.0 mm clearance closes) and the core ears |
| Lateral (t, z) | t/z pads (2.1e4 N/m) | core on the carrier walls / cap / floor |
| Roll about u | pads (≈ 1.1 N·m/rad) | dowel in its clearance bore at ±2.0° |
| Pitch / yaw | u pads (≈ 1.5 N·m/rad) | core corners in the cavity, face pads |

Consequence for the simulation: inside the float, the joint is soft in rotation as well. The
`stiffness_rotational` of 300 N·m/rad in hx500.yaml (kind: assumed) only applies once the
hard stops are reached. A platform made of several modules stays rigid through the
translational coupling of several joints, but the simulation has to model the stops (section 6).

### Sequence

1. Approach.
2. The pin nose enters the cone; capture is ±12 mm.
3. The pin is centred. The dowel enters its cone; its residual error is 2.9 mm against the 4 mm capture.
4. The nose cams the bolt down: 8.8 N against the 20 N push.
5. The bolt snaps into the notch. The seated Hall and the bolt Hall both switch.
6. Verify: strain-gauge bridge plus Hall sensors (REQ-DOCK-003).
7. Release: the state machine unloads the joint first. The servo can only pull the bolt
   while the axial pin load is below 44 N, so release under load is impossible by design.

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
- The ear root is 3 mm (u) × 38 mm (z), 4 mm deep. At 400 N it sees 7.0 MPa bending and 1.3 MPa bearing,
  against 276 MPa yield for 6061-T6.
- The 2× M4 carrier screws: the 400 N pull acts 35.5 mm above the spoke, and the screws are
  13.9 mm apart. That gives 1.0 kN tension on one screw, 116 MPa in an 8.8 screw (A_s 8.78 mm²).
  The thread engagement in the 9.5 mm floor is about 6 mm.
- The pad strain at the stop is (1.0 + 0.1)/4 = 27.5 %. That is acceptable for PU in
  occasional compression, but it is a fatigue item (section 5).

### Damping

A hysteretic elastomer gives an equivalent damping ratio of about η/2 at resonance. η is about
0.1 to 0.2 for general-purpose PU, and up to about 0.5 for high-damping visco-elastic grades.
Those are typical values from the literature; no specific supplier value has been verified.
The float therefore gives **ζ ≈ 0.05 to 0.25**. `docking.damping_ratio` is set to **0.15
[A]** (range 0.05 to 0.25), the middle of that band; it replaces the 0.7 that the simulation
used before. **The simulation (S03 and the platform scenarios) will be checked at ζ = 0.15**,
and the end points of the range show how sensitive the result is. If 0.15 is not enough, the
options are a high-damping grade, the flight controller damping the module modes actively, or
a small viscous element (a silicone-oil squeeze film between the core and the carrier). None
of them is designed yet.

## 5. Calculations [C]

`python engineering/cad/dock_calcs.py` prints all values. Results for rev A2:

| Check | Result | Limit | Status |
|---|---|---|---|
| Lateral capture | 12.0 mm (+1.0 mm float) | ≥ 12 mm | met, no margin without the float |
| Dowel error at 5° yaw | 2.9 mm | 4.0 mm dowel capture | met |
| Cam-in force on the bolt (30° nose, μ 0.2) | 8.8 N | 20 N push [A] | met |
| Bolt shear at 400 N (10 × 3) | 13.3 MPa | 92 MPa (yield/3) | met |
| Notch bearing at 400 N (15.4 mm² segment) | 26.1 MPa | 95 MPa (1.4305 yield/2) | met |
| Release possible up to (servo 18.8 N [A]) | 44 N axial | must be < 400 N | met, by design |
| Hertz line contact, nose on PA12-CF cone at mid-capture | 37.9 MPa | 50 MPa (PA12-CF yield [A]) | met, margin 1.3 |
| Seated pin bearing in the Al bore at 300 N | 1.6 MPa | 92 MPa | met |
| Pin bending fatigue, ±150 N, 1e6 cycles, Kt 1.3 [A] | 73 MPa amplitude | 180 MPa [A] | SF 2.5 |
| Ear fatigue at the same amplitude | 2.6 MPa | 96.5 MPa (6061-T6, 5e8 [Doc]) | met |

Contact-stress method:

- The nose and the cone share the 30° half-angle. An off-centre pin therefore touches along a
  generator line of 7 mm.
- In the normal section the radii are r/cos 30°. The effective radius at 6 mm offset is 5.8 mm.
- The capture normal force is push/sin 30° = 40 N (frictionless bound).
- Result: p_max = √(F E* / (π L R)) = 38 MPa.

Assessment: PA12-CF will wear here and may creep. If cone wear shows in tests, the fallback
is an Al or hard-anodised cone; the nose is a separate part (HX-PR-09) for that reason.

Fatigue method and limits:

- The spectrum is an assumption (±F_limit/2, fully reversed, 1e6 cycles). The flight and
  platform simulations have to supply a real load spectrum.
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
2. Only one load axis (strain-gauge bridge on the carrier, pull-out); ADR-0002 asks for 3-axis. The signal level is unverified.
3. `docking.dock_mass` is now 0.105 kg per face [derived from the CAD]: the mean of a probe
   face (0.085 kg: pin, pin block, housing, dowel) and a receptacle face (0.125 kg: floating
   latch core, cone, carrier and cap, pads, bolt, spring, housing, servo, sensors). The dock
   spokes count as frame. It was 0.025 kg; the difference costs 0.48 kg per module, see
   module_design.md section 6. Lighter docks are the main lever on the mass.
4. PA12-CF cone wear and creep (Hertz margin 1.3).
5. The lateral capture equals the requirement exactly (12 mm). The float adds 1 mm in
   practice, but the requirement has no margin.
6. The release servo torque (0.15 N·m) is assumed for the 9 g class; confirm it on the chosen part.
