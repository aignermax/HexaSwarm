"""REQ-MECH-002 deck hand calculation (documentation/mechanical/module_design.md).

Load: wheel load = vehicle weight / 4 x dynamic factor 2.0 on any deck point.
Criteria: stress <= yield / 1.5, deflection <= 2 mm.
Tyre patch 20 x 10 mm (assumed, 1:10 RC car). Simple beam / plate models, conservative:
no load sharing with neighbouring members except where stated.
"""
from __future__ import annotations

import json
import math

from params import G, mm, val
from parts.pod_shell import Grating

F = val("payload.vehicle_mass") * 9.81 / 4 * 2.0
PATCH = (20.0, 10.0)                                      # mm, assumed
E_PA = float(val("materials.pa12_cf_printed.youngs_modulus")) / 1e6   # MPa
Y_PA = float(val("materials.pa12_cf_printed.yield_strength")) / 1e6
E_PE = float(val("materials.petg_printed.youngs_modulus")) / 1e6
Y_PE = float(val("materials.petg_printed.yield_strength")) / 1e6


def _beam(b, h):
    return b * h ** 3 / 12, b * h ** 2 / 6


def grating_mesh() -> dict:
    """Wheel between two radial ribs on the hex mesh: walls under the patch carry the load as
    straight beams across the ring-rib to duct span, simply supported."""
    span = G.bore_r - Grating.ring_r
    n = max(1, math.floor(PATCH[0] / Grating.pitch()))      # walls under the patch
    i, w = _beam(Grating.wall, Grating.mesh_depth)
    m = F * span / 4
    return {"span_mm": span, "walls": n, "stress_MPa": m / (n * w),
            "deflection_mm": F * span ** 3 / (48 * E_PA * n * i), "allow_MPa": Y_PA / 1.5}


def grating_rib() -> dict:
    """Wheel at mid-span of one radial rib (hub disk to ring rib), fixed-fixed, rib alone."""
    span = Grating.ring_r - Grating.hub_r
    i, w = _beam(Grating.rib_w, Grating.rib_depth)
    return {"span_mm": span, "stress_MPa": F * span / 8 / w,
            "deflection_mm": F * span ** 3 / (192 * E_PA * i), "allow_MPa": Y_PA / 1.5}


def hatch() -> dict:
    """PETG hatch: (a) skin panel between ribs, Roark point load on a simply supported plate;
    (b) one rib with 40 mm of skin as a T-beam across the full hatch, simply supported."""
    t = mm("cad.pod.deck_skin") + 0.4
    b = 40.0
    r0 = math.sqrt(PATCH[0] * PATCH[1] / math.pi)
    nu = 0.38                                                   # assumed
    beta1, alpha = 0.70, 0.0165                                 # Roark table 11.4, a/b ~ 1.75
    s_plate = 3 * F / (2 * math.pi * t ** 2) * ((1 + nu) * math.log(2 * b / (math.pi * r0)) + beta1)
    d_plate = alpha * F * b ** 2 / (E_PE * t ** 3)
    lip, depth = mm("cad.pod.deck_lip"), G.z_top - G.z_deck_bot
    span = 2 * mm("cad.core.hatch_apothem")
    af, yf = b * t, depth - t / 2
    aw, yw = lip * (depth - t), (depth - t) / 2
    yb = (af * yf + aw * yw) / (af + aw)
    inertia = b * t ** 3 / 12 + af * (yf - yb) ** 2 + lip * (depth - t) ** 3 / 12 + aw * (yw - yb) ** 2
    m = F * span / 4
    return {"skin_stress_MPa": s_plate, "skin_deflection_mm": d_plate,
            "rib_span_mm": span, "rib_stress_MPa": m * yb / inertia,
            "rib_deflection_mm": F * span ** 3 / (48 * E_PE * inertia), "allow_MPa": Y_PE / 1.5}


def results() -> dict:
    return {"wheel_load_N": F, "patch_mm": PATCH, "grating_mesh": grating_mesh(),
            "grating_rib": grating_rib(), "hatch": hatch(), "deflection_limit_mm": 2.0}


if __name__ == "__main__":
    print(json.dumps(results(), indent=2))
