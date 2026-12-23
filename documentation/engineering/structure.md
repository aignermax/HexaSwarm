# HX-500 structural analysis: deck, frame, docked platform, fatigue, vibration

Status: preliminary, revision B. Code: `engineering/hexaswarm_eng/mechanical/`; numbers from
`engineering/generated/results.json` (`structure`). All results **calculated**; material data
**documented** (ASM 6061-T6: E = 68.9 GPa, G = 26 GPa, R_p0.2 = 276 MPa, R_m = 310 MPa,
fatigue strength 96.5 MPa at 5·10⁸ cycles) or **assumed** (printed polymers, sections, joint
stiffness).

## 1. Deck grating under a wheel (REQ-MECH-002)

Load: `W = m_car g / 4 × 2.0 = 12.3 N` on any deck point. Model: the grating over one duct is a
simply supported circular plate of radius 84 mm (duct), centre load on the contact patch
(Roark, *Formulas for Stress and Strain* 8th ed., Table 11.2 case 16). Homogenised stiffness of
a hex rib grid of depth h and solidity ρ* = 1 − f: `D = (3/8) ρ* E h³/12` (ribs in all
directions, rib torsion neglected); rib stress `σ = 6M/((3/8) ρ* h²)`.

| grating material, 12 mm, f = 0.75 | stress / allowable (yield/1.5) | deflection / 2 mm | areal mass | minimum depth for REQ-MECH-002 |
|---|---|---|---|---|
| PA12-CF printed (decision) | 1.43 MPa / 33 MPa = 0.04 | 0.08 mm → 0.04 | 3.5 kg/m² | 4.1 mm |
| PETG printed | 0.06 | 0.09 | 3.8 kg/m² | 5.4 mm |
| 6061-T6 | 0.01 | 0.00 | 8.1 kg/m² | 1.6 mm |

REQ-MECH-002 is met with a factor of ~25. **Recommendation (not changed here, CAD decision):**
deck depth 12 → 6 mm would still give a utilisation of about 0.33 (deflection governs, ∝ 1/h³) and save ~0.23 kg per module.

## 2. Module frame

Arm (6061 tube 15×15×1 mm) as a cantilever at the installed maximum rotor thrust, 11.8 N
along the 10° canted axis (ADR-0009): root moment 2.0 N·m, stress 8.2 MPa (4.5 % of yield),
tip deflection 0.15 mm. In the platform FE below, the largest von Mises stress in any arm or
rim member under the dynamic vehicle load is 4.2 MPa (7 modules) and 5.3 MPa (19 modules),
3 % of the allowable. All structure results use the 3.59 kg module (6S2P, CAD dock mass).
Bending and torsion of the frame do not limit the demonstrator; stiffness does (section 6).

## 3. Platform model: grillage FE with compliant dock joints

`engineering/hexaswarm_eng/mechanical/fe.py` is a small plane-grillage FE: 3 DOFs per node
(w, θx, θy), Euler–Bernoulli bending plus St-Venant torsion beams (Przemieniecki ch. 5), and
dock-joint springs with vertical stiffness 2·10⁵ N/m and rotational stiffness 300 N·m/rad
(fold and twist) per face (assumed, `docking.*`). Each module has a centre node, six rotor
nodes and six face nodes; arms join centre and rotors, rim members join rotors and faces;
the deck is not counted as stiffness (conservative). The platform flies, so the stiffness
matrix has exactly three rigid-body modes (tested); loads are self-equilibrated (rotor thrust
balances weight) and solved with the minimum-norm solution; deflections are relative to the
best-fit plane. Validated against the simply-supported beam formula in the tests.

Thrust allocation strategies:

* **rigid**: thrusts `T_i = a + b x_i + c y_i` over all rotors; the controller treats the
  platform as rigid, the joints redistribute the wheel loads.
* **local**: every module balances its own weight and the wheel loads on it.

### Moving vehicle (1:10 car, 2.5 kg, quasi-static, 41 positions along the centre line)

| platform | strategy, load factor | max joint shear | max joint moment | max deflection | max rotor thrust (12.1 N available) |
|---|---|---|---|---|---|
| 7 modules | rigid, ×1 | 5.2 N | 0.85 N·m | 1.0 mm | 7.5 N |
| 7 modules | rigid, ×2 | 10.3 N | 1.70 N·m | 1.9 mm | 9.2 N |
| 7 modules | local, ×2 | 0.05 N | 0.04 N·m | 0.03 mm | **22.9 N (infeasible)** |
| 19 modules | rigid, ×1 | 5.3 N | 1.10 N·m | 5.6 mm | 6.7 N |
| 19 modules | rigid, ×2 | 10.6 N | 2.19 N·m | 11.3 mm | 7.6 N |
| 19 modules | local, ×2 | 0.06 N | 0.04 N·m | 0.08 mm | **23.8 N (infeasible)** |

Joint limits (REQ-DOCK-005): 300 N and 8 N·m per face. The worst nominal case uses **4 % of
the force limit and 27 % of the moment limit**. Purely local allocation would unload the
joints but needs twice the available rotor thrust under a wheel, so the platform controller
must share wheel loads across modules (rigid or mixed allocation); the joints are strong enough
for that.

![joint loads](../figures/platform_joint_loads.png)

### Failures (vehicle at the centre, load ×2, rigid allocation of the remaining rotors)

| case | 7 modules: shear / moment / deflection / max rotor | 19 modules |
|---|---|---|
| nominal | 7.0 N / 0.98 N·m / 1.5 mm / 7.0 N | 7.7 N / 1.49 N·m / 4.3 mm / 6.3 N |
| worst single module without thrust | 17.1 N / 3.06 N·m / 6.1 mm / **11.8 N** | 14.3 N / 3.18 N·m / 15 mm / 7.9 N |
| worst single joint failed | 10.8 N / 1.35 N·m / 2.4 mm | 12.1 N / 1.89 N·m / 5.6 mm |
| modules under the car body without thrust (inflow blocked, `propulsion.md` §4) | 14.0 N / 1.94 N·m / 3.0 mm / 8.2 N | 14.0 N / 2.68 N·m / 7.8 mm / 6.6 N |

REQ-SYS-004 single-fault tolerance holds structurally in every case. In the 7-module platform
a lost module drives the remaining rotors to 11.8 N of 12.1 N available (97 %): **a 7-module
platform with a car holds its height after a module failure, but with essentially no thrust
margin left** (3.59 kg module); 19 modules keep 35 % margin (7.9 N).

## 4. Dock pin fatigue

Pin 6061-T6, Ø 10 mm, 15 mm engagement (assumed), moment carried as a couple over the 0.12 m
pin–latch spacing (assumed). Per vehicle pass the joint load cycles 0 → peak (R = 0); rotor
vibration and gusts add an assumed ±20 % of the peak at blade-pass frequency. Modified
Goodman (Shigley 10th ed. eq. 6-46), Marin factor 0.7 (assumed):

| load | pin force | Goodman factor | static factor |
|---|---|---|---|
| demonstrator worst (10.6 N, 2.19 N·m) | 35 N | 38 | 97 |
| at the joint limits (300 N, 8 N·m) | 440 N | 3.0 | 7.7 |

Fatigue does not limit the pin. A steel pin is still recommended for wear in the aluminium
receptacle (galling), not for strength.

## 5. Vibration

Lumped masses (battery and electronics at the centre, motors/ducts/grating at the rotors,
docks/rim at the faces), Guyan condensation of the rotations, three rigid-body modes removed.

| platform | first elastic mode (k_rot 50–2 000 N·m/rad) | nominal |
|---|---|---|
| 7 modules | 3.7–9.2 Hz | 6.9 Hz |
| 19 modules | 1.5–3.7 Hz | 2.7 Hz |

Nominal: the first elastic mode of the platform FE (k_rot 300 N·m/rad); module mass 3.59 kg
(6S2P, CAD dock mass).

Rotor 1P (289 Hz) and blade-pass (578 Hz) are two orders of magnitude above the platform
modes: no resonance with rotor excitation. The risk is the other way round: **the first platform
modes sit inside or below the attitude-control bandwidth (5–20 Hz, assumed)**, and they drop
with platform size. Stiffer docks help little for 19 modules (the module frame then limits).
Consequences: the platform controller must be structure-aware (modal filtering, notch on the
first modes, load-sharing allocation), and the simulation must model joint compliance
(it does: hexa-sim compliant joints). Measure k_rot on the first dock prototype.

![first mode](../figures/platform_first_mode.png)

## 6. Full-scale joint loads (geometric similarity, assumed)

A 19-module platform scaled to 3.0 m modules (joint stiffness scaled with s and s³, module mass
with s³ = 774 kg) carrying the 1 800 kg car with load factor 2:

* rigid allocation: joint shear **5.6 kN**, joint moment **6.4 kN·m** per face, deflection 0.51 m;
* local allocation: joints nearly unloaded, but a rotor under a wheel must give 7.1 kN instead
  of 1.58 kN (4.5× thrust headroom).

Full-scale docks would have to transmit several kN·m in fatigue at every vehicle pass, or the
modules need a large local thrust reserve. See `feasibility.md`.

## 7. Open issues

1. Measured dock stiffness (translational, fold, twist) and latch preload behaviour.
2. Deck stiffness contribution in the FE (would raise the platform modes).
3. Dynamic (not quasi-static) vehicle crossing; the hexa-sim scenarios S06/S07 cover it.
