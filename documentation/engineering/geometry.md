# Module geometry comparison: hexagon, square, triangle, rhombus

Status: preliminary, revision A. Code: `engineering/hexaswarm_eng/geometry/`; numbers from
`engineering/generated/results.json` (`geometry`). All values **calculated** (pure geometry
and a rigid-tile FE), compared at **equal module area** (0.2165 m², the HX-500 hexagon).
Dock joints use the HX-500 stiffness (2·10⁵ N/m, 300 N·m/rad per face, assumed).

## Metrics and method

* **Perimeter per area** P/A: dock hardware and edge structure scale with it.
* **Joints per area** (n/2)/A and edge neighbours n: load paths vs. dock count.
* **Rotor packing**: inscribed-circle fraction (one rotor per module) and the largest six equal
  disks inside the tile with 8 mm tip clearance (numerical SLSQP, multistart; a lower bound).
* **Fold mechanisms**: rigid tiles joined at edge mid-points; count zero-energy modes beyond
  the three rigid-body modes when the docks carry no fold moment (hinged edges). Edges that line
  up into straight lines let the platform fold like paper.
* **Stiffness**: maximum relative deflection under a unit load at the centre of a ~1.3 m radius
  patch, joints with nominal stiffness; and the ratio with the neighbouring module removed.
* **Road following**: tile area needed to cover a straight strip 1.40 m wide (3 module widths)
  and 5.6 m long, per heading 0–90° in 7.5° steps, averaged over 10 random lattice offsets;
  curved strips with centre-line radius 1.5 m and 3 m over 90°.

## Results

| metric | hexagon | square | triangle | rhombus (60°) |
|---|---|---|---|---|
| edge neighbours | 6 | 4 | 3 | 4 |
| perimeter / area [1/m] | **8.00** | 8.60 | 9.80 | 9.24 |
| joints / area [1/m²] | 13.9 | 9.2 | 6.9 | 9.2 |
| one-rotor disk fraction | **0.907** | 0.785 | 0.605 | 0.680 |
| six-rotor disk fraction (8 mm clearance) | 0.607 | 0.548 | **0.655** | 0.607 |
| fold mechanisms, hinged docks (≈7 / 19–26 / 52–61 modules) | **1 / 1 / 1** | 6 / 10 / 14 | 4 / 16 / 34 | 6 / 10 / 18 |
| fold mechanisms, nominal docks | 0 | 0 | 0 | 0 |
| deflection per N at the centre [m/N] | **4.5·10⁻⁵** | 1.0·10⁻⁴ | 1.35·10⁻⁴ | 1.67·10⁻⁴ |
| compliance ratio with a neighbour removed | 1.48 | 1.48 | 2.20 | 1.50 |
| straight road: module area / road area, mean (max − min over heading) | **1.52** (0.09) | 1.54 (0.17) | 1.62 (0.10) | 1.53 (0.21) |
| curved road r = 1.5 m / 3 m | 1.78 / 1.58 | **1.65 / 1.45** | 1.97 / 1.58 | 1.71 / 1.48 |

The single remaining hexagon mode with hinged docks is one global mode that does not grow
with platform size; the square, triangle and rhombus mechanisms grow with every new straight
edge line. The HX-500 rotor layout (six 6" rotors on the vertex directions) uses 0.506 of the
module area, below the 0.607 optimum for six disks, because of the arms, dock faces and the
central battery bay.

![comparison](../figures/geometry_comparison.png)
![road heading](../figures/geometry_road_heading.png)
![mechanisms](../figures/geometry_mechanisms.png)

## Reading

* **Structure decides first.** Hexagon edges never line up, so the platform cannot fold even if
  a dock loses its moment capacity (latch slack, worn pins): the joint *moment* becomes a
  secondary load path, not a stability condition. With any of the other shapes a hinged or soft
  row of docks is a mechanism. The hexagon platform is also 2.2× stiffer than the square one at
  equal area and joint properties.
* **Rotor area**: one large rotor per tile favours the hexagon (0.91); for six rotors per tile
  the triangle packs best (0.66 vs 0.61) but a triangle has three neighbours, the largest
  perimeter per area and the worst redundancy (compliance ×2.2 when a neighbour leaves).
* **Road following**: on straight roads the hexagon needs the least module area and is the least
  sensitive to heading (spread 0.09 vs 0.17 for squares). **On tight curves squares are better**
  (1.65 vs 1.78 at r = 1.5 m); the advantage disappears for gentle curves.
* **Dock count**: the hexagon has the most joints per area (13.9/m² vs 9.2/m²), i.e. more dock
  hardware *count*, but the least perimeter per area (8.0 vs 8.6/m), i.e. less dock *length*.
  Each module also has six potential neighbours to hand load to when one leaves, which the
  recycling road needs.

Decision: see ADR-0003.
