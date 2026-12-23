"""Docking hand calculations (documentation/mechanical/docking_concepts.md).

Every input comes from hx500.yaml or parts/dock.py. Assumed inputs are marked where they
enter. Run: python dock_calcs.py  (prints JSON; tests in tests/test_dock_calcs.py).
"""
from __future__ import annotations

import json
import math

import float_mount as FM
from params import val
from parts import dock as D

MU = val("cad.dock.friction_coefficient")           # assumed
PUSH = val("cad.dock.docking_push_force")           # assumed
F_RET = val("docking.latch_retention_force")        # decision (REQ-DOCK-002)
F_LIM = val("docking.force_limit")                  # decision (REQ-DOCK-005)
E_PA12 = float(val("materials.pa12_cf_printed.youngs_modulus"))
Y_PA12 = float(val("materials.pa12_cf_printed.yield_strength"))
Y_AL = float(val("materials.al6061_t6.yield_strength"))
FAT_AL = float(val("materials.al6061_t6.fatigue_strength_5e8"))
FAT_SS = float(val("cad.extra_materials.stainless_1_4305.fatigue_strength"))


def capture() -> dict:
    lateral = D.MOUTH_R - D.PIN_R
    # angular: a 5 deg yaw at the pin tip shifts the dowel by SEC_T sin(5 deg); the dowel must
    # still land in its mouth when the primary pin has centred the faces
    ang = math.radians(5.0)
    residual = max(0.0, D.CONE_DEPTH - (D.PROTRUDE - D.SEC_P)) * math.tan(D.HALF_ANGLE)
    dowel_err = D.SEC_T * math.sin(ang) + residual
    return {"lateral_capture_mm": lateral, "required_mm": val("docking.capture_radius") * 1e3,
            "dowel_error_at_5deg_mm": round(dowel_err, 2),
            "dowel_capture_mm": D.SEC_MOUTH - D.SEC_D / 2,
            "float_adds_mm": D.FLOAT}


def latch() -> dict:
    k = val("cad.dock.spring_rate")
    f_spring_max = val("cad.dock.spring_preload") + k * D.TRAVEL * 1e-3
    a = D.HALF_ANGLE  # the 30 deg pin nose cams the bolt down
    f_cam = f_spring_max * (math.tan(a) + MU) / (1 - MU * math.tan(a))
    # release: the servo pulls the bolt against spring + friction of the pin load on the bolt
    f_release_unloaded = f_spring_max + 0.0
    f_servo = val("cad.dock.servo_torque") / val("cad.dock.servo_horn_radius")
    f_release_max_load = (f_servo - f_spring_max) / MU   # axial pin load at which release still works
    # notch bearing: circular segment of the Ø10 pin cut by the 2.5 mm flat
    r, dd = D.PIN_R, D.PIN_R - D.NOTCH
    seg = r * r * math.acos(dd / r) - dd * math.sqrt(r * r - dd * dd)
    return {"spring_force_max_N": f_spring_max, "cam_in_force_N": round(f_cam, 1), "push_available_N": PUSH,
            "servo_pull_N": f_servo, "release_possible_up_to_axial_load_N": round(f_release_max_load, 0),
            "bolt_shear_MPa": round(F_RET / (D.BOLT_W * D.BOLT_T), 1),
            "notch_bearing_MPa": round(F_RET / seg, 1), "notch_area_mm2": round(seg, 2),
            "retention_required_N": F_RET}


def contact_stress() -> dict:
    """Hertz line contact of the pin nose on the PA12-CF cone during capture.

    Nose and cone share the 30 deg half angle, so an off-centre pin touches along a generator.
    Normal-section radii: r / cos(half angle); effective radius 1/R = 1/R_nose - 1/R_cone.
    """
    a = D.HALF_ANGLE
    f_n = PUSH / math.sin(a)               # normal force from the axial push (frictionless bound)
    offset = D.CAPTURE / 2                 # mid-capture
    r_n = (D.PIN_R + D.NOSE_TIP_R) / 2 / math.cos(a)
    r_c = (r_n * math.cos(a) + offset) / math.cos(a)
    r_eff = 1 / (1 / r_n - 1 / r_c) * 1e-3
    length = (D.PIN_R - D.NOSE_TIP_R) / math.sin(a) * 1e-3
    e_star = E_PA12 / (1 - 0.35 ** 2)      # steel much stiffer than PA12-CF (nu 0.35 assumed)
    p_max = math.sqrt(f_n * e_star / (math.pi * length * r_eff))
    # seated: pin in the Al bore (H8/h9) under the joint force limit, projected bearing
    p_bore = F_LIM / (D.PIN_D * 1e-3 * (D.BORE_DEPTH - D.CONE_DEPTH) * 1e-3)
    return {"capture_normal_force_N": round(f_n, 1), "hertz_line_pmax_MPa": round(p_max / 1e6, 1),
            "pa12_cf_yield_MPa": Y_PA12 / 1e6, "seated_bore_bearing_MPa": round(p_bore / 1e6, 1),
            "al_yield_MPa": Y_AL / 1e6}


def fatigue() -> dict:
    """Pin bending at the probe face under a fluctuating lateral joint force.

    Load spectrum (assumed): +-F_LIM/2 fully reversed, 1e6 cycles (about 50 flight hours at a
    few Hz of structural load reversal). Lever: from the pin block face to the middle of the
    receptacle bore engagement. Kt 1.3 assumed for the pin block exit (fillet-free bore edge).
    """
    lever = (D.PLATE + D.GAP + D.CONE_DEPTH + (D.BORE_DEPTH - D.CONE_DEPTH) / 2) * 1e-3
    f_a = F_LIM / 2
    m = f_a * lever
    sigma_a = 32 * m / (math.pi * (D.PIN_D * 1e-3) ** 3) * 1.3
    # latch core ear root under the same amplitude (axial)
    ear = FM.retention_path()["ear_root_bending_Pa"] * (f_a / F_RET)
    return {"pin_lever_mm": round(lever * 1e3, 1), "pin_stress_amplitude_MPa": round(sigma_a / 1e6, 1),
            "pin_fatigue_strength_MPa": FAT_SS / 1e6, "pin_safety_factor": round(FAT_SS / sigma_a, 2),
            "ear_stress_amplitude_MPa": round(ear / 1e6, 2), "al_fatigue_5e8_MPa": FAT_AL / 1e6,
            "pad_strain_at_stop": round((D.FLOAT + D.PRE) / D.PAD_L[2], 3)}


def all_results() -> dict:
    return {"capture": capture(), "latch": latch(), "contact": contact_stress(), "fatigue": fatigue(),
            "float": {"stiffness": FM.stiffness(), "stops": FM.hard_stops(),
                      "retention_path": FM.retention_path(), "damping": FM.damping()}}


if __name__ == "__main__":
    print(json.dumps(all_results(), indent=2))
