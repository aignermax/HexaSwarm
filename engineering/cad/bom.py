"""Bill of materials: engineering/manufacturing/bom.csv, generated from the CAD catalogue.

Quantities come from assembly.module(); masses from mass_properties; costs and supplier
types are estimates for a prototype batch of 1-10 modules (kind: assumed), not quotes.
"""
from __future__ import annotations

import csv
from collections import Counter

from assembly import MATERIALS, PACK_P, PACK_S, catalogue, module
from mass_properties import part_props
from params import REPO, spin, val
from rounding import q

OUT = REPO / "engineering" / "manufacturing" / "bom.csv"
STATUS = "PRELIMINARY - not manufacturing-released - not flight-qualified"

# unit cost EUR (estimate) and supplier type / example category. No supplier quotes.
# Purchased electronics and propulsion prices come from hx500.yaml cost_demo (one source with
# the analysis cost model); the rest are CAD-only estimates.
COST = {
    "HX-PR-01": (28.0, "in-house FDM (PA12-CF filament, hardened nozzle)"),
    "HX-PR-02": (4.0, "in-house FDM (PETG)"),
    "HX-PR-03": (6.0, "in-house FDM (PETG)"),
    "HX-PR-04": (3.0, "in-house FDM (PETG)"),
    "HX-PR-05": (6.0, "in-house FDM (PETG)"),
    "HX-PR-06": (0.5, "in-house FDM (PA12-CF)"),
    "HX-PR-07": (5.0, "in-house FDM (PA12-CF)"),
    "HX-PR-08": (5.0, "in-house FDM (PA12-CF)"),
    "HX-PR-09": (3.0, "in-house FDM (PA12-CF)"),
    "HX-PR-10": (0.5, "in-house FDM (PA12-CF)"),
    "HX-AL-01": (14.0, "in-house CNC or online CNC service; 6061-T6 plate from a metals stockist"),
    "HX-AL-09": (12.0, "in-house CNC; 6061-T6 10 mm plate, 10 deg angle block (sine plate) for setup 2"),
    "HX-AL-02": (8.0, "in-house CNC; 6061-T6 plate"),
    "HX-AL-03": (22.0, "in-house CNC; 6061-T6 plate"),
    "HX-AL-04": (18.0, "in-house CNC; 6061-T6 block"),
    "HX-AL-05": (28.0, "in-house CNC; 6061-T6 block, hard anodise by a finishing shop"),
    "HX-AL-06": (4.0, "in-house CNC; 6061-T6 plate, hard anodise"),
    "HX-AL-07": (26.0, "in-house CNC; 6061-T6 square bar 40 x 40"),
    "HX-AL-08": (14.0, "in-house CNC; 6061-T6 flat bar 40 x 20"),
    "HX-ST-01": (18.0, "in-house CNC (collet block); 1.4305 bright bar h9 from a metals stockist"),
    "HX-ST-02": (3.0, "in-house; 1.4305 bright bar Ø3.5 h9 cut and chamfered, magnet bonded"),
    "HX-BY-01": (0.3, "fastener distributor, ISO 8734"),
    "HX-BY-02": (0.8, "spring catalogue distributor (stock compression spring)"),
    "HX-BY-06": (0.8, "spring catalogue distributor: stock compression spring d 0.5, De 5, L0 about 11, "
                      "R about 1.3 N/mm (pick the catalogue number against the datasheet)"),
    "HX-BY-07": (0.1, "fastener distributor, ISO 8734 2 x 8"),
    "HX-BY-03": (12.0, "RC hobby retailer, 9 g metal-gear micro servo"),
    "HX-BY-04": (15.0, "electronics distributor (Hall ICs, magnet, strain gauges + HX711-class ADC)"),
    "HX-BY-05": (1.0, "PU sheet ~25 Shore A from a rubber stockist, cut in-house"),
    "HX-BY-10": (val("cost_demo.motors"), "FPV retailer, 2207-class motor"),
    "HX-BY-11": (val("cost_demo.propellers"), "FPV retailer, 6 in propeller, CCW"),
    "HX-BY-12": (val("cost_demo.propellers"), "FPV retailer, 6 in propeller, CW"),
    "HX-BY-20": (68.0 + PACK_S * PACK_P * val("battery_model.cell_cost"),  # assembly + cells
                 "pack built from Molicel P45B cells by a battery assembler"),
    "HX-BY-21": (val("cost_demo.flight_controller"), "Holybro distributor"),
    "HX-BY-22": (val("cost_demo.companion"), "Raspberry Pi distributor + carrier board"),
    "HX-BY-23": (val("cost_demo.esc"), "FPV retailer, 4-in-1 ESC"),
    "HX-BY-24": (25.0, "electronics distributor"),
    "HX-BY-25": (val("cost_demo.uwb"), "electronics distributor, DW3000 module"),
    "HX-BY-26": (val("cost_demo.camera"), "Raspberry Pi distributor, global-shutter camera"),
    "HX-BY-27": (val("cost_demo.radio"), "electronics distributor"),
    "HX-BY-28": (2.0, "foam supplier, adhesive-backed closed-cell EPDM, cut to d10"),
    "HX-BY-30": (15.0, "in-house harness"),
    "HX-BY-31": (3.0, "in-house harness"),
    "HX-BY-40": (5.0, "fastener distributor, ISO 4762 / heat-set inserts"),
}
# loose items without CAD geometry (mass inside the HX-BY-40 fastener allowance)
EXTRA = [
    ("HX-BY-41", "Low-head cap screw M3x12 DIN 7984 A2 (cone flange to latch core, from the front, 7 mm engaged)",
     6, "A2-70", "purchased", 0.15),
    ("HX-BY-42", "Socket head screw M3x25 ISO 4762 8.8 (upper to lower carrier half, 8 mm engaged)",
     12, "8.8 zinc", "purchased", 0.1),
    ("HX-BY-43", "Socket head screw M4x10 ISO 4762 8.8 (carrier/pin block to spoke, 7 mm engaged)",
     12, "8.8 zinc", "purchased", 0.1),
    ("HX-BY-44", "Disc magnet NdFeB Ø5x2 (ejector plunger head, pin-seated Hall)", 3, "NdFeB N42, Ni", "purchased", 0.3),
    ("HX-BY-45", "Set screw M6x0.75 (latch spring plug), drilled 1.5 for the pull wire", 3, "A2", "purchased", 0.5),
    ("HX-BY-48", "Set screw M6x0.75 (ejector spring plug)", 3, "A2", "purchased", 0.5),
    ("HX-BY-46", "Pull wire 0.5 mm stainless + PTFE Bowden sleeve, 150 mm", 3, "stainless / PTFE", "purchased", 1.0),
    ("HX-BY-47", "Set screw M4x6 (probe pin anti-rotation)", 3, "A2", "purchased", 0.1),
    ("HX-BY-49", "Low-head cap screw M3x6 DIN 7984 (motor to canted seat, head in the seat spot face)",
     24, "8.8 zinc", "purchased", 0.1),
    ("HX-BY-50", "Socket head screw M3x8 ISO 4762 (canted seat to arm, from below, 5 mm engaged)",
     12, "8.8 zinc", "purchased", 0.1),
]


def rows():
    counts = Counter(i.part.part_no for i in module())
    out = []
    for pn, p in catalogue().items():
        n = counts.get(pn, 0)
        if not n:
            continue
        mass = part_props(p)[0]
        cost, supplier = COST.get(pn, (0.0, "tbd"))
        spec = MATERIALS[p.material][2] if p.material in MATERIALS else p.material
        make = "buy" if p.process == "purchased" else "make"
        name = p.name
        if pn in ("HX-BY-11", "HX-BY-12"):  # geometry.rotor_spin_pattern
            rotors = [i for i in range(6) if spin(i) == (1 if pn == "HX-BY-11" else -1)]
            name += " on rotors " + ", ".join(map(str, rotors)) + " (rotor_spin_pattern)"
        out.append([pn, name, n, spec, p.process, q(mass * 1e3, 0.1), cost, supplier, make])
    for pn, name, n, spec, proc, cost in EXTRA:
        out.append([pn, name, n, spec, proc, "", cost, "fastener / hardware distributor", "buy"])
    return out


def write(path=OUT):
    path.parent.mkdir(parents=True, exist_ok=True)
    r = rows()
    with path.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow([f"# {STATUS}. Generated by engineering/cad/bom.py. Costs: estimates (assumed), EUR, prototype batch."])
        w.writerow(["part no", "name", "qty", "material/spec", "process", "mass g (each)", "unit cost EUR",
                    "supplier type/example", "make/buy"])
        w.writerows(r)
    total = sum(float(x[6]) * x[2] for x in r)
    return r, total


if __name__ == "__main__":
    r, total = write()
    print(len(r), "lines, cost per module EUR", round(total, 0))
