# ADR-0003: Module geometry

Status: accepted (2026-12-22)

## Context

A HexaSwarm platform is a tiling of identical flying modules joined edge to edge by docks. The
module shape fixes the number of neighbours, the dock count and length per area, how many rotor
disks fit, whether the platform can fold along joint lines, how well it follows a road strip,
and how it tolerates a module leaving. The name of the project assumed hexagons; this ADR lets
the numbers decide. Candidates: regular hexagon, square, equilateral triangle, 60° rhombus.

## Evidence (calculated, `documentation/engineering/geometry.md`, equal module area)

| criterion | hexagon | square | triangle | rhombus |
|---|---|---|---|---|
| fold mechanisms with hinged docks (≈60 modules) | **1, size-independent** | 14 | 34 | 18 |
| centre-load deflection [10⁻⁵ m/N] | **4.5** | 10.0 | 13.5 | 16.7 |
| compliance ×, neighbour removed | 1.48 | 1.48 | 2.20 | 1.50 |
| perimeter / area [1/m] | **8.0** | 8.6 | 9.8 | 9.2 |
| one-rotor / six-rotor disk fraction | **0.91** / 0.61 | 0.79 / 0.55 | 0.60 / **0.66** | 0.68 / 0.61 |
| straight-road module overhead (heading spread) | **1.52** (0.09) | 1.54 (0.17) | 1.62 (0.10) | 1.53 (0.21) |
| curved road r = 1.5 m | 1.78 | **1.65** | 1.97 | 1.71 |
| joints / area [1/m²] | 13.9 (most) | 9.2 | 6.9 | 9.2 |

## Decision

**Hexagonal modules, flat-to-flat 0.50 m for the HX-500 demonstrator (REQ-MECH-001), six
rotors on the vertex directions.**

The deciding criteria are structural: a hexagon tiling has no straight joint lines, so a soft or
slack dock row cannot turn into a folding mechanism, and at equal area and joint stiffness the
platform is 2.2× stiffer than with squares. The hexagon also has the least perimeter per area,
the best single-rotor packing, the least heading-dependent road coverage and six neighbours to
redistribute load when a module leaves.

## Consequences and accepted costs

* Most dock *units* per area (13.9/m² vs 9.2/m² for squares): more latches and sensors per
  square metre, partly offset by the shortest total dock length.
* Tight curves (radius ≲ 3 module widths) need ~8 % more module area than with squares.
* Six-rotor packing is 7 % below the triangle optimum; the HX-500 layout reaches 0.51 of the
  module area because of arms, docks and the battery bay.
* The geometry engine (`hexa-core::geometry`) uses axial hex coordinates; faces 0, 2, 4 carry
  probes, 1, 3, 5 receptacles (hx500.yaml `docking.faces`).

## Rejected

* **Square**: folds along straight joint lines with hinged docks (mechanism count grows with
  size), 2.2× more compliant; better only on tight curves and in dock count.
* **Triangle**: three neighbours, the worst perimeter per area and redundancy; best only for
  packing six small rotors.
* **Rhombus**: the most compliant and most heading-sensitive; no compensating advantage.
