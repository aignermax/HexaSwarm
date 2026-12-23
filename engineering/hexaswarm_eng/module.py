"""HX-500 module: geometry helpers and the bottom-up mass budget.

Mass items are computed from ``hx500.yaml`` (component masses, section dimensions,
material densities). Every item carries the evidence label of its inputs: an item is
``assumed`` if any input is assumed, ``documented`` only if all inputs are documented.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from .params import Params


def hex_area(flat_to_flat: float) -> float:
    """Area of a regular hexagon from its flat-to-flat width: ``sqrt(3)/2 s^2``."""
    return math.sqrt(3.0) / 2.0 * flat_to_flat**2


def tube_area(width: float, height: float, wall: float) -> float:
    """Cross-section area of a thin rectangular tube [m^2]."""
    return width * height - (width - 2 * wall) * (height - 2 * wall)


@dataclass(frozen=True)
class ModuleLayout:
    """Plan geometry of one module (centre at the origin, face 0 normal along +x)."""

    flat_to_flat: float
    rotor_count: int
    rotor_diameter: float
    rotor_radius_position: float
    tip_clearance: float

    @classmethod
    def from_params(cls, p: Params) -> "ModuleLayout":
        return cls(
            flat_to_flat=float(p("geometry.flat_to_flat")),
            rotor_count=int(p("geometry.rotor_count")),
            rotor_diameter=float(p("geometry.rotor_diameter")),
            rotor_radius_position=float(p("geometry.rotor_radius_position")),
            tip_clearance=float(p("geometry.rotor_tip_clearance_min")),
        )

    @property
    def apothem(self) -> float:
        return self.flat_to_flat / 2.0

    @property
    def area(self) -> float:
        return hex_area(self.flat_to_flat)

    def face_points(self) -> list[tuple[float, float]]:
        """Face mid-points (dock locations), faces at 0, 60, ... deg."""
        a = self.apothem
        return [(a * math.cos(math.radians(60 * k)), a * math.sin(math.radians(60 * k))) for k in range(6)]

    def rotor_points(self) -> list[tuple[float, float]]:
        """Rotor axes on the vertex directions 30, 90, ... deg."""
        r = self.rotor_radius_position
        return [(r * math.cos(math.radians(30 + 60 * k)), r * math.sin(math.radians(30 + 60 * k))) for k in range(6)]

    @property
    def rotor_area_total(self) -> float:
        return self.rotor_count * math.pi * self.rotor_diameter**2 / 4.0

    @property
    def rotor_area_fraction(self) -> float:
        return self.rotor_area_total / self.area

    @property
    def duct_radius(self) -> float:
        return self.rotor_diameter / 2.0 + self.tip_clearance

    @property
    def disk_to_duct_area_ratio(self) -> float:
        """Rotor disk area over duct-mouth area; the grating spans the duct mouth."""
        return (self.rotor_diameter / 2.0 / self.duct_radius) ** 2

    def rim_segment_length(self) -> float:
        """Distance rotor node to adjacent face node (30 deg apart)."""
        r, a = self.rotor_radius_position, self.apothem
        return math.sqrt(r**2 + a**2 - 2 * r * a * math.cos(math.radians(30)))

    def check_clearances(self) -> dict[str, float]:
        """Geometric clearances [m]: rotor-rotor gap, rotor-to-face margin (positive = ok)."""
        r = self.rotor_radius_position
        chord = 2 * r * math.sin(math.radians(30))
        gap = chord - self.rotor_diameter
        to_face = self.apothem - r * math.cos(math.radians(30)) - self.rotor_diameter / 2.0
        return {"rotor_gap": gap, "rotor_to_face": to_face}


@dataclass
class MassItem:
    name: str
    mass: float
    label: str


@dataclass
class MassBudget:
    """Mass budget of one module."""

    items: list[MassItem] = field(default_factory=list)

    def add(self, name: str, mass: float, label: str) -> None:
        self.items.append(MassItem(name, mass, label))

    @property
    def total(self) -> float:
        return sum(i.mass for i in self.items)

    def get(self, name: str) -> float:
        return sum(i.mass for i in self.items if i.name == name)

    def group(self, prefix: str) -> float:
        return sum(i.mass for i in self.items if i.name.startswith(prefix))


def battery_mass(p: Params, parallel: int, series: int | None = None) -> float:
    """Pack mass: cells x (1 + overhead fraction) [kg]."""
    s = int(p("battery.series")) if series is None else series
    return s * parallel * float(p("battery.cell_mass")) * (1.0 + float(p("battery.pack_overhead_fraction")))


def structure_items(p: Params, layout: ModuleLayout, open_area: float | None = None) -> list[MassItem]:
    """Frame, deck, ducts, guard and fasteners [kg]."""
    frame = p.material(p("structure.frame_material"))
    arm, rim = p.raw("structure.arm_section"), p.raw("structure.rim_section")
    a_arm = tube_area(arm["width"], arm["height"], arm["wall"])
    a_rim = tube_area(rim["width"], rim["height"], rim["wall"])
    n = layout.rotor_count
    m_arms = n * layout.rotor_radius_position * a_arm * frame["density"]
    m_rim = 2 * n * layout.rim_segment_length() * a_rim * frame["density"]
    f_open = float(p("deck.open_area_ratio") if open_area is None else open_area)
    deck_mat = p.material(p("structure.deck_material"))
    zone = n * math.pi * layout.duct_radius**2
    m_grating = zone * float(p("geometry.deck_thickness")) * (1.0 - f_open) * deck_mat["density"]
    skin = p.material("al5083_h111")
    m_skin = (layout.area - zone) * float(p("structure.deck_skin_thickness")) * skin["density"]
    petg = p.material("petg_printed")
    m_ducts = n * 2 * math.pi * layout.duct_radius * float(p("structure.duct_height")) * float(p("structure.duct_wall")) * petg["density"]
    return [
        MassItem("structure.arms", m_arms, "calculated (assumed section)"),
        MassItem("structure.rim", m_rim, "calculated (assumed section)"),
        MassItem("structure.deck_grating", m_grating, "calculated (assumed wall)"),
        MassItem("structure.deck_skin", m_skin, "calculated (assumed thickness)"),
        MassItem("structure.ducts", m_ducts, "calculated (assumed wall)"),
        MassItem("structure.guard", float(p("structure.guard_mass")), "assumed"),
        MassItem("structure.fasteners", float(p("structure.fastener_mass")), "assumed"),
    ]


def module_mass_budget(p: Params, parallel: int | None = None, open_area: float | None = None) -> MassBudget:
    """Bottom-up module mass with a given battery parallel count."""
    layout = ModuleLayout.from_params(p)
    par = int(p("battery.parallel")) if parallel is None else parallel
    b = MassBudget()
    n = layout.rotor_count
    b.add("propulsion.motors", n * float(p("propulsion.motor_mass")), "assumed")
    b.add("propulsion.propellers", n * float(p("propulsion.propeller_mass")), "assumed")
    b.add("electronics.esc", float(p("avionics.esc_mass")), "assumed")
    b.add("electronics.avionics", float(p("avionics.avionics_mass")), "assumed")
    b.add("electronics.wiring", float(p("avionics.wiring_mass")), "assumed")
    b.add("docking.faces", int(p("docking.faces")) * float(p("docking.dock_mass")), "assumed")
    for item in structure_items(p, layout, open_area):
        b.items.append(item)
    b.add("battery.pack", battery_mass(p, par), "calculated (documented cell mass, assumed overhead)")
    return b
