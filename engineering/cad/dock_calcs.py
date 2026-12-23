"""Docking hand calculations (documentation/mechanical/docking_concepts.md).

Every input comes from hx500.yaml or parts/dock.py. Assumed inputs are marked where they
enter. All results are calculated, none is measured. Run: python dock_calcs.py (prints
JSON; tests in tests/test_cad_dock_calcs.py).
"""
from __future__ import annotations

import json
import math

import numpy as np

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
G_SPRING = 81.5e3        # N/mm^2, spring steel EN 10270-1 [documented class value]
RM_SPRING_05 = 2400.0    # N/mm^2, EN 10270-1 grade SH/DH, d 0.5 mm, lower bound [assumed]

# corner withdrawal: two faces 60° apart, the module leaves along the bisector
OBLIQUE_DEG = 30.0       # derived: half of the 60° between adjacent face normals
OBLIQUE_PATH = 25.0      # mm along the path, decision (review of PR #2)


# ------------------------------------------------------------------ oblique withdrawal
def pin_profile(protrude=None, half_angle=None, pin_r=None, tip_r=None, gap=None):
    """Seated pin as [(receptacle depth, radius)]: body, then the nose to the tip."""
    protrude = D.PROTRUDE if protrude is None else protrude
    a = D.HALF_ANGLE if half_angle is None else half_angle
    r = D.PIN_R if pin_r is None else pin_r
    tip_r = D.NOSE_TIP_R if tip_r is None else tip_r
    gap = D.GAP if gap is None else gap
    tip = protrude - gap
    body = tip - (r - tip_r) / math.tan(a)
    return [(-gap, r), (body, r), (tip, tip_r)]


def bore_profile():
    """Receptacle radius over depth: lead-in cone, then the 10 H8 bore to the flat bottom."""
    return [(0.0, D.MOUTH_R), (D.CONE_DEPTH, D.PIN_R), (D.BORE_DEPTH, D.PIN_R)]


def rev_a2_profiles():
    """The rev A2 geometry the PR #2 review rejected (values as committed in rev A2):
    30° cone and nose, pin 40 mm out of the face, straight Ø10.6 nose bore from the cone end
    to the core front at 27.8 mm, then the Ø10 H8 bore to 39 mm."""
    a = math.radians(30.0)
    cone_depth = 12.0 / math.tan(a)
    pin = pin_profile(protrude=40.0, half_angle=a, pin_r=5.0, tip_r=1.5, gap=4.0)
    bore = [(0.0, 17.0), (cone_depth, 5.3), (27.8, 5.3), (27.8, 5.0), (39.0, 5.0)]
    return pin, bore


def _radius(profile, depth):
    xs, ys = zip(*profile)
    return np.interp(depth, xs, ys, left=np.inf, right=np.nan)   # in front of the face: free


def oblique_withdrawal(pin=None, bore=None, angle_deg=OBLIQUE_DEG, path=OBLIQUE_PATH,
                       float_mm=None, steps=600):
    """Sweep the pin along a straight path angle_deg off its axis, path mm long.

    At axial withdrawal a the pin is shifted a tan(angle) sideways. Cross sections stay
    perpendicular to the common axis, so a circle of radius r_pin offset by e stays inside
    a circle of radius R iff e + r_pin <= R; the floating insert can follow by float_mm before
    it meets its hard stop. margin = min over a and depth of R + float - r_pin - e.
    Returns the minimum margin, where it occurs, the first jam travel (None if none) and the
    largest share of the float used.
    """
    pin = pin_profile() if pin is None else pin
    bore = bore_profile() if bore is None else bore
    f = D.FLOAT if float_mm is None else float_mm
    tan = math.tan(math.radians(angle_deg))
    a_max = path * math.cos(math.radians(angle_deg))
    tip = pin[-1][0]
    worst, at, jam, used = math.inf, 0.0, None, 0.0
    for a in np.linspace(0.0, a_max, steps):
        s = np.linspace(pin[0][0], tip, 800)            # seated depth of each pin section
        d = s - a                                       # its depth now
        inside = d >= 0.0
        if not inside.any():
            break
        rp = _radius(pin, s[inside])
        rb = _radius(bore, d[inside])
        need = rp + a * tan - rb                        # lateral float the insert must give
        m = float(np.nanmin(f - need))
        used = max(used, float(np.nanmax(need)))
        if m < worst:
            worst, at = m, float(a)
        if jam is None and m < 0:
            jam = float(a)
    return {"angle_deg": angle_deg, "path_mm": path, "axial_mm": round(a_max, 2),
            "min_margin_mm": round(worst, 3), "at_axial_mm": round(at, 2),
            "jam_at_axial_mm": None if jam is None else round(jam, 2),
            "float_used_mm": round(max(used, 0.0), 3), "float_mm": f}


def dowel_oblique():
    """Anti-roll dowel in the groove (open in t): it only constrains z, so the oblique path
    (u, t) never loads it. While it is engaged it moves sideways by up to (SEC_P - GAP) tan 30°
    plus the float; it must not reach the floating cone before it is out."""
    engaged = D.SEC_P - D.GAP
    t_move = engaged * math.tan(math.radians(OBLIQUE_DEG)) + D.FLOAT
    to_cone = (D.SEC_T - D.SEC_D / 2) - (D.NOSE_R + D.FLOAT)
    # rev A2: Ø6 dowel 16 mm deep in a Ø8 bore of the fixed housing: jams at 1 mm / tan 30°
    a2_jam = 1.0 / math.tan(math.radians(OBLIQUE_DEG))
    return {"engaged_depth_mm": engaged, "lateral_travel_while_engaged_mm": round(t_move, 2),
            "clearance_to_floating_cone_mm": round(to_cone, 2),
            "margin_mm": round(to_cone - t_move, 2), "rev_a2_jam_at_axial_mm": round(a2_jam, 2)}


# ---------------------------------------------------------------------------- capture
def _play_at(withdrawal):
    """Lateral play of the pin in the receptacle at a given axial distance from the seat."""
    pin, bore = pin_profile(), bore_profile()
    s = np.linspace(pin[0][0], pin[-1][0], 800)
    d = s - withdrawal
    ok = d >= 0
    return float(np.nanmin(_radius(bore, d[ok]) - _radius(pin, s[ok])))


def capture() -> dict:
    lateral = D.MOUTH_R - D.PIN_R
    # the dowel reaches the groove mouth when the pin is SEC_P - GAP from its seat; the pin
    # play there plus a 5° roll error at the dowel radius must lie inside the mouth
    play = _play_at(D.SEC_P - D.GAP)
    dowel_err = D.SEC_T * math.sin(math.radians(5.0)) + play
    return {"lateral_capture_mm": lateral, "required_mm": val("docking.capture_radius") * 1e3,
            "pin_play_at_dowel_entry_mm": round(play, 2),
            "dowel_error_at_5deg_mm": round(dowel_err, 2),
            "dowel_capture_mm": round(D.SEC_MOUTH - D.SEC_D / 2, 2),
            "float_adds_mm": D.FLOAT}


# ------------------------------------------------------------------------------ latch
def latch() -> dict:
    """Bolt at its upper stop (= locked height); the 35° nose cams it below the pin body."""
    k = val("cad.dock.spring_rate")                       # N/m
    pre = val("cad.dock.spring_preload")
    cam_stroke = D.BOLT_TOP - (D.PZ - D.PIN_R)            # stop height -> under the pin body
    f_cam_spring = pre + k * cam_stroke * 1e-3
    a = D.HALF_ANGLE
    f_cam = f_cam_spring * (math.tan(a) + MU) / (1 - MU * math.tan(a))
    # the nose meets the bolt edge where its radius equals PZ - BOLT_TOP: the 35° nose, not
    # the vertical bolt face, takes the first contact if that radius lies between tip and body
    r_contact = D.PZ - D.BOLT_TOP
    nose_meets_chamfer = D.NOSE_TIP_R < r_contact < D.PIN_R
    f_spring_max = pre + k * D.TRAVEL * 1e-3              # servo fully retracted
    # release: the servo pulls the bolt against spring + friction of the pin load on the bolt;
    # the ejector loads the notch with EJ_F while seated
    f_servo = val("cad.dock.servo_torque") / val("cad.dock.servo_horn_radius")
    f_release_max_load = (f_servo - f_spring_max) / MU - D.EJ_F
    # notch bearing: circular segment of the Ø10 pin cut by the 2.5 mm flat
    r, dd = D.PIN_R, D.PIN_R - D.NOTCH
    seg = r * r * math.acos(dd / r) - dd * math.sqrt(r * r - dd * dd)
    # docking push: cam-in plus the ejector where they overlap, and the seat (ejector + bolt drag).
    # Distances before the seat: first nose contact, end of cam-in (body reaches the bolt)
    cam_end = D.PIN_TIP_DEPTH - D.NOSE_LEN - D.LATCH_U
    cam_start = cam_end + (D.PIN_R - r_contact) / math.tan(a)
    ej_at_cam = max(0.0, D.EJ_STROKE - cam_end) / D.EJ_STROKE * D.EJ_F
    push_needed = max(f_cam + ej_at_cam, D.EJ_F + MU * f_cam_spring)
    # latch spring HX-BY-02: d 0.5, Dm 4.5, k 1 N/mm -> active coils, solid length vs the stroke
    d, dm = 0.5, 4.5
    n = G_SPRING * d ** 4 / (8 * dm ** 3 * k * 1e-3)
    l_locked = (D.BOLT_TOP - D.BOLT_L) - (D.ZC0 + 4.0)
    return {"bolt_rest_top_below_axis_mm": round(D.PZ - D.BOLT_TOP, 2),
            "cam_stroke_mm": round(cam_stroke, 2), "spring_force_at_cam_N": round(f_cam_spring, 2),
            "nose_meets_bolt_chamfer": nose_meets_chamfer,
            "cam_in_from_to_mm_before_seat": [round(cam_start, 2), round(cam_end, 2)],
            "cam_in_force_N": round(f_cam, 1), "ejector_at_cam_N": round(ej_at_cam, 1),
            "push_needed_N": round(push_needed, 1), "push_available_N": PUSH,
            "spring_force_max_N": f_spring_max, "servo_pull_N": round(f_servo, 1),
            "release_possible_up_to_axial_load_N": round(f_release_max_load, 0),
            "bolt_shear_MPa": round(F_RET / (D.BOLT_W * D.BOLT_T), 1),
            "notch_bearing_MPa": round(F_RET / seg, 1), "notch_area_mm2": round(seg, 2),
            "retention_required_N": F_RET,
            "latch_spring_active_coils": round(n, 1), "latch_spring_solid_mm": round((n + 2) * d, 2),
            "latch_spring_length_retracted_mm": round(l_locked - D.TRAVEL, 2)}


def ejector() -> dict:
    """HX-BY-06 spring behind the HX-ST-02 plunger: EJ_F at the seat, 0 N after EJ_STROKE."""
    k = D.EJ_F / D.EJ_STROKE                              # N/mm
    d, de = 0.5, 5.0
    dm = de - d
    n = G_SPRING * d ** 4 / (8 * dm ** 3 * k)
    c = dm / d
    wahl = (4 * c - 1) / (4 * c - 4) + 0.615 / c
    tau = wahl * 8 * D.EJ_F * dm / (math.pi * d ** 3)
    l_seated = D.EJ_SPRING_L0 - D.EJ_STROKE
    energy = 0.5 * D.EJ_F * D.EJ_STROKE * 1e-3            # J
    mass = val("cad.mass_budget")                         # upper bound of the module mass
    # crank: bolt pulled by about 2 r from 10° to 190°; past the dead centre the spring holds it
    pull = 2 * D.CRANK_R * math.cos(math.radians(10.0))
    return {"force_at_seat_N": D.EJ_F, "stroke_mm": D.EJ_STROKE, "rate_N_per_mm": round(k, 3),
            "spring_free_length_mm": D.EJ_SPRING_L0, "spring_length_seated_mm": l_seated,
            "spring_active_coils": round(n, 1), "spring_solid_mm": round((n + 2) * d, 2),
            "spring_shear_MPa": round(tau, 0), "spring_shear_allow_MPa": round(0.45 * RM_SPRING_05, 0),
            "energy_mJ": round(energy * 1e3, 1),
            "exit_speed_one_face_m_per_s_frictionless": round(math.sqrt(2 * energy / mass), 3),
            "crank_pull_mm": round(pull, 2), "bolt_travel_mm": D.TRAVEL,
            "bolt_retracted_clearance_below_pin_mm": round((D.PZ - D.PIN_R) - (D.BOLT_TOP - D.TRAVEL), 2)}


# ----------------------------------------------------------------------- contact, fatigue
def contact_stress() -> dict:
    """Hertz line contact of the pin nose on the PA12-CF cone during capture.

    Nose and cone share the half angle, so an off-centre pin touches along a generator.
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
    # seated: the pin locates on the LAND_ENGAGE long full-diameter band in the Al land
    p_bore = F_LIM / (D.PIN_D * 1e-3 * D.LAND_ENGAGE * 1e-3)
    return {"capture_normal_force_N": round(f_n, 1), "hertz_line_pmax_MPa": round(p_max / 1e6, 1),
            "pa12_cf_yield_MPa": Y_PA12 / 1e6, "land_engagement_mm": round(D.LAND_ENGAGE, 2),
            "seated_bore_bearing_MPa": round(p_bore / 1e6, 1), "al_yield_MPa": Y_AL / 1e6}


def fatigue() -> dict:
    """Pin bending at the probe face under a fluctuating lateral joint force.

    Load spectrum (assumed): +-F_LIM/2 fully reversed, 1e6 cycles (about 50 flight hours at a
    few Hz of structural load reversal). Lever: from the pin block face to the middle of the
    land engagement. Kt 1.3 assumed for the pin block exit (fillet-free bore edge).
    """
    lever = (D.PLATE + D.GAP + D.CONE_DEPTH + D.LAND_ENGAGE / 2) * 1e-3
    f_a = F_LIM / 2
    m = f_a * lever
    sigma_a = 32 * m / (math.pi * (D.PIN_D * 1e-3) ** 3) * 1.3
    ear = FM.retention_path()["ear_root_bending_Pa"] * (f_a / F_RET)
    return {"pin_lever_mm": round(lever * 1e3, 1), "pin_stress_amplitude_MPa": round(sigma_a / 1e6, 1),
            "pin_fatigue_strength_MPa": FAT_SS / 1e6, "pin_safety_factor": round(FAT_SS / sigma_a, 2),
            "ear_stress_amplitude_MPa": round(ear / 1e6, 2), "al_fatigue_5e8_MPa": FAT_AL / 1e6,
            "pad_strain_at_stop": round((D.FLOAT + D.PRE) / D.PAD_L[2], 3)}


def all_results() -> dict:
    pin_a2, bore_a2 = rev_a2_profiles()
    return {"oblique_withdrawal": {"rev_a3": oblique_withdrawal(),
                                   "rev_a2_rejected": oblique_withdrawal(pin_a2, bore_a2),
                                   "dowel": dowel_oblique()},
            "capture": capture(), "latch": latch(), "ejector": ejector(),
            "contact": contact_stress(), "fatigue": fatigue(),
            "float": {"stiffness": FM.stiffness(), "stops": FM.hard_stops(),
                      "retention_path": FM.retention_path(), "damping": FM.damping()}}


if __name__ == "__main__":
    print(json.dumps(all_results(), indent=2))
