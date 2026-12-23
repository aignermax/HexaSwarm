"""HX-500 module assembly: part catalogue, materials, placements (body frame, mm).

Every unique part is built once in its own local frame; instances carry a rotation
about z and a translation applied after it. Mass properties, STEP/GLB exports and the
platform assembly all come from `module()`.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from functools import lru_cache

import cadquery as cq

from params import G, density, is_probe_face, mm, spin, val
from parts import core, dock, exhaust_guard, frame, motor_seat, pod_shell, purchased
from rotor_mount import placement

# material key -> (density kg/m3 or None for purchased-by-mass, RGBA colour, label)
MATERIALS = {
    "al6061_t6": (density("al6061_t6"), (0.78, 0.80, 0.83, 1.0), "EN AW-6061-T6 (plate or bar, see process)"),
    "pa12_cf_printed": (density("pa12_cf_printed"), (0.22, 0.23, 0.25, 1.0), "PA12-CF, FDM"),
    "petg_printed": (density("petg_printed"), (0.95, 0.55, 0.12, 1.0), "PETG, FDM"),
    "stainless_1_4305": (density("stainless_1_4305"), (0.60, 0.60, 0.63, 1.0), "1.4305 bar"),
    "steel_dowel": (density("steel_dowel"), (0.45, 0.45, 0.48, 1.0), "ISO 8734 dowel"),
    "elastomer_pu": (density("elastomer_pu"), (0.85, 0.20, 0.55, 1.0), "PU sheet ~25 Shore A"),
    "purchased": (None, (0.15, 0.45, 0.25, 1.0), "purchased component"),
}
PROP_COLOURS = {1: (0.35, 0.65, 0.95, 0.55), -1: (0.95, 0.35, 0.30, 0.55)}


@dataclass
class Part:
    part_no: str
    name: str
    builder: object
    material: str
    process: str
    mass_kg: float | None = None      # purchased: fixed mass from hx500.yaml
    visual: bool = True               # False: mass-only stand-in, not exported to STEP/GLB
    colour: tuple | None = None
    printed: bool = False
    plate_2d: bool = False            # aluminium 2.5D plate profile -> DXF
    _shape: object = field(default=None, repr=False)

    def shape(self) -> cq.Workplane:
        if self._shape is None:
            self._shape = self.builder()
        return self._shape

    def rgba(self):
        return self.colour or MATERIALS[self.material][1]


@dataclass
class Instance:
    part: Part
    name: str
    angle_deg: float = 0.0
    offset: tuple = (0.0, 0.0, 0.0)   # applied after the rotation
    pod_angle_deg: float | None = None  # plan direction of the rotor pod, if it differs from angle_deg

    @property
    def plan_angle_deg(self) -> float:
        """Plan direction from the module axis to the part's pod or dock face."""
        return self.angle_deg if self.pod_angle_deg is None else self.pod_angle_deg

    def location(self) -> cq.Location:
        return cq.Location(cq.Vector(*self.offset), cq.Vector(0, 0, 1), self.angle_deg)


def _rot(v, ang):
    a = math.radians(ang)
    return (v[0] * math.cos(a) - v[1] * math.sin(a), v[0] * math.sin(a) + v[1] * math.cos(a), v[2])


AV = val("avionics.avionics_mass")
SPLIT = val("cad.avionics_cad.mass_split")
PACK_S, PACK_P = int(val("battery.series")), int(val("battery.parallel"))
PACK_MASS = (val("battery.cell_mass") * PACK_S * PACK_P
             * (1.0 + val("battery.pack_overhead_fraction")))


@lru_cache(maxsize=1)
def catalogue() -> dict[str, Part]:
    P = Part
    parts = [
        P("HX-PR-01", "Rotor pod shell (deck petal, inlet grating, duct)", pod_shell.build,
          "pa12_cf_printed", "FDM print", printed=True),
        P("HX-PR-02", "Exhaust guard", exhaust_guard.build, "petg_printed", "FDM print", printed=True),
        P("HX-PR-03", "Core shell", core.core_shell, "petg_printed", "FDM print", printed=True),
        P("HX-PR-04", "Battery tray", core.battery_tray, "petg_printed",
          "FDM print", printed=True),
        P("HX-PR-05", "Deck hatch", core.hatch, "petg_printed", "FDM print", printed=True),
        P("HX-PR-06", "Quarter-turn hatch latch", core.latch_knob, "pa12_cf_printed", "FDM print",
          printed=True),
        P("HX-PR-07", "Probe housing", dock.probe_housing, "pa12_cf_printed", "FDM print", printed=True),
        P("HX-PR-08", "Receptacle housing", dock.receptacle_housing, "pa12_cf_printed", "FDM print",
          printed=True),
        P("HX-PR-09", "Floating lead-in cone", dock.float_nose, "pa12_cf_printed", "FDM print",
          printed=True),
        P("HX-AL-01", "Motor arm", frame.arm, "al6061_t6", "CNC mill, 3 mm plate, 2 setups",
          plate_2d=True),
        P("HX-AL-09", "Canted motor seat (10 deg, ADR-0009)", motor_seat.build, "al6061_t6",
          "CNC mill, 10 mm plate, 3 setups (1 on a 10 deg angle block)"),
        P("HX-AL-02", "Dock spoke", frame.spoke, "al6061_t6", "CNC mill, 3 mm plate, 1 setup",
          plate_2d=True),
        P("HX-AL-03", "Hub plate", frame.hub_plate, "al6061_t6", "CNC mill, 2 mm plate, 1 setup",
          plate_2d=True),
        P("HX-AL-04", "Pin block", dock.pin_block, "al6061_t6", "CNC mill, block, 3 setups"),
        P("HX-AL-05", "Floating latch core", dock.latch_core, "al6061_t6", "CNC mill, block, 4 setups"),
        P("HX-AL-06", "Latch bolt", dock.latch_bolt, "al6061_t6", "CNC mill, 3 mm plate, 2 setups"),
        P("HX-AL-07", "Insert carrier, lower half", dock.insert_carrier, "al6061_t6", "CNC mill, block, 2 setups"),
        P("HX-AL-08", "Insert carrier, upper half", dock.carrier_cap, "al6061_t6", "CNC mill, block, 2 setups"),
        P("HX-ST-01", "Probe pin", dock.probe_pin, "stainless_1_4305",
          "CNC mill in collet block, 3 setups (no lathe)"),
        P("HX-ST-02", "Ejector plunger (stem + magnet head)", dock.ejector_plunger, "stainless_1_4305",
          "CNC mill in collet block, 1 setup; magnet bonded"),
        P("HX-PR-10", "Latch cam (over-centre crank)", dock.latch_cam, "pa12_cf_printed", "FDM print",
          printed=True),
        P("HX-BY-01", "Dowel pin ISO 8734 6x20", dock.secondary_dowel, "steel_dowel", "purchased"),
        P("HX-BY-07", "Bolt stop pin ISO 8734 2x8", dock.stop_pin, "steel_dowel", "purchased"),
        P("HX-BY-06", "Ejector spring (compression, d 0.5, De 5, L0 11)", dock.ejector_spring, "purchased",
          "purchased", mass_kg=0.0003, colour=(0.7, 0.7, 0.2, 1)),
        P("HX-BY-02", "Latch spring (compression)", dock.latch_spring, "purchased", "purchased",
          mass_kg=0.0005, colour=(0.7, 0.7, 0.2, 1)),
        P("HX-BY-05", "Float pad set: 8 PU pads ~25 Shore A, bonded (per receptacle)", dock.float_pads, "elastomer_pu",
          "cut from sheet, bonded"),
        P("HX-BY-03", "Latch servo, 9 g micro class", dock.servo, "purchased", "purchased",
          mass_kg=val("cad.dock.servo_mass"), colour=(0.1, 0.1, 0.12, 1)),
        P("HX-BY-04", "Dock sensors (2 Hall, magnet, strain-gauge bridge)", dock.sensor_pack,
          "purchased", "purchased", mass_kg=val("cad.dock.sensor_mass"), colour=(0.1, 0.5, 0.3, 1)),
        P("HX-BY-10", "Motor 2207-class", motor_seat.motor, "purchased", "purchased",
          mass_kg=val("propulsion.motor_mass"), colour=(0.12, 0.12, 0.14, 1)),
        P("HX-BY-11", "Propeller 6 in, CCW", motor_seat.propeller, "purchased", "purchased",
          mass_kg=val("propulsion.propeller_mass"), colour=PROP_COLOURS[1]),
        P("HX-BY-12", "Propeller 6 in, CW", motor_seat.propeller, "purchased", "purchased",
          mass_kg=val("propulsion.propeller_mass"), colour=PROP_COLOURS[-1]),
        P("HX-BY-20", f"Battery {PACK_S}S{PACK_P}P Molicel P45B", purchased.battery, "purchased", "purchased",
          mass_kg=PACK_MASS, colour=(0.15, 0.30, 0.75, 1)),
        P("HX-BY-21", "Flight controller Pixhawk 6C Mini", purchased.flight_controller, "purchased",
          "purchased", mass_kg=AV * SPLIT["fc"] / 0.12),
        P("HX-BY-22", "Raspberry Pi CM5 + carrier", purchased.cm5_carrier, "purchased", "purchased",
          mass_kg=AV * SPLIT["cm5"] / 0.12),
        P("HX-BY-23", "4-in-1 ESC", purchased.esc, "purchased", "purchased",
          mass_kg=val("avionics.esc_mass") / 2),
        P("HX-BY-24", "Downward rangefinder", purchased.lidar, "purchased", "purchased",
          mass_kg=AV * SPLIT["lidar"] / 0.12),
        P("HX-BY-25", "UWB module DW3000", purchased.uwb, "purchased", "purchased",
          mass_kg=AV * SPLIT["uwb"] / 0.12),
        P("HX-BY-26", "Global-shutter camera", purchased.camera, "purchased", "purchased",
          mass_kg=AV * SPLIT["camera"] / 0.12),
        P("HX-BY-27", "Radio module", purchased.radio, "purchased", "purchased",
          mass_kg=AV * SPLIT["radio"] / 0.12),
        P("HX-BY-28", "Battery hold-down foam pads, EPDM, 4 x d10 x 3 mm", core.foam_pads, "purchased",
          "purchased", mass_kg=val("cad.core.hold_down_foam_mass"), colour=(0.1, 0.1, 0.1, 1)),
        P("HX-BY-30", "Wiring, core (PDB, XT60, harness)", purchased.wiring_core, "purchased",
          "purchased", mass_kg=val("avionics.wiring_mass") * 0.5, visual=False),
        P("HX-BY-31", "Wiring, motor leads per arm", purchased.wiring_arm, "purchased", "purchased",
          mass_kg=val("avionics.wiring_mass") * 0.5 / 6, visual=False),
        P("HX-BY-40", "Fasteners and inserts (per pod share)", purchased.fasteners, "purchased",
          "purchased", mass_kg=val("cad.frame.fastener_mass") / 6, visual=False),
    ]
    return {p.part_no: p for p in parts}


def module() -> list[Instance]:
    c = catalogue()
    out: list[Instance] = []
    for k in range(6):
        ang = 30.0 + 60.0 * k
        for pn, nm in (("HX-PR-01", "pod_shell"), ("HX-PR-02", "exhaust_guard"), ("HX-AL-01", "arm"),
                       ("HX-BY-31", "wiring_arm"), ("HX-BY-40", "fasteners")):
            out.append(Instance(c[pn], f"{nm}_{k}", ang))
        # seat, motor and propeller are built for a positive cant; a negative cant turns them
        # by 180 deg about the rotor axis (geometry.rotor_cant, ADR-0009)
        cant_ang, cant_off = placement(k, ang)
        prop = "HX-BY-11" if spin(k) > 0 else "HX-BY-12"
        for pn, nm in (("HX-AL-09", "motor_seat"), ("HX-BY-10", "motor"), (prop, "propeller")):
            out.append(Instance(c[pn], f"{nm}_{k}", cant_ang, cant_off, pod_angle_deg=ang))
    for i in range(6):
        ang = 60.0 * i
        off = _rot((G.apothem, 0.0, 0.0), ang)
        out.append(Instance(c["HX-AL-02"], f"spoke_{i}", ang))
        if is_probe_face(i):
            for pn, nm in (("HX-PR-07", "probe_housing"), ("HX-AL-04", "pin_block"),
                           ("HX-ST-01", "probe_pin"), ("HX-BY-01", "dowel")):
                out.append(Instance(c[pn], f"{nm}_f{i}", ang, off))
        else:
            for pn, nm in (("HX-PR-08", "receptacle_housing"), ("HX-AL-05", "latch_core"),
                           ("HX-PR-09", "float_cone"), ("HX-AL-07", "insert_carrier"),
                           ("HX-AL-08", "carrier_cap"), ("HX-BY-05", "float_pads"),
                           ("HX-AL-06", "latch_bolt"), ("HX-BY-02", "latch_spring"),
                           ("HX-BY-07", "stop_pin"), ("HX-ST-02", "ejector_plunger"),
                           ("HX-BY-06", "ejector_spring"), ("HX-PR-10", "latch_cam"),
                           ("HX-BY-03", "servo"), ("HX-BY-04", "dock_sensors")):
                out.append(Instance(c[pn], f"{nm}_f{i}", ang, off))
    out.append(Instance(c["HX-BY-26"], "camera_f0", 0.0, (G.apothem, 0.0, 0.0)))
    for pn, nm in (("HX-AL-03", "hub_plate"), ("HX-PR-03", "core_shell"), ("HX-PR-04", "battery_tray"),
                   ("HX-PR-05", "hatch"), ("HX-BY-20", "battery"), ("HX-BY-21", "flight_controller"),
                   ("HX-BY-22", "cm5_carrier"), ("HX-BY-24", "rangefinder"), ("HX-BY-25", "uwb"),
                   ("HX-BY-27", "radio"), ("HX-BY-30", "wiring_core"), ("HX-BY-28", "hold_down_foam")):
        out.append(Instance(c[pn], nm))
    out.append(Instance(c["HX-PR-06"], "hatch_latch_px"))
    out.append(Instance(c["HX-PR-06"], "hatch_latch_mx", 180.0))
    out.append(Instance(c["HX-BY-23"], "esc_px"))
    out.append(Instance(c["HX-BY-23"], "esc_mx", 180.0))
    return out


def to_cq_assembly(instances=None, name="hx500_module") -> cq.Assembly:
    instances = instances or module()
    assy = cq.Assembly(name=name)
    for inst in instances:
        if not inst.part.visual:
            continue
        r, g, b, a = inst.part.rgba()
        assy.add(inst.part.shape(), name=inst.name, loc=inst.location(), color=cq.Color(r, g, b, a))
    return assy
