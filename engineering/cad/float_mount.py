"""Compliant float of the receptacle insert: stiffness, hard stops, damping (hand calc).

Values: pad geometry and float travel are decisions (hx500.yaml cad.dock.float_*); the pad
modulus is assumed (Shore A -> modulus by Gent's relation, an empirical fit); the
compression-modulus correction for bonded pads uses the shape-factor approximation
E_c = E (1 + 2 k S^2), k ~ 0.75 for soft rubbers (Gent, "Engineering with Rubber").
Accuracy of such estimates is about +-30 %: the pads must be measured (open issue).
"""
from __future__ import annotations

import math

from params import mm, val
from parts import dock as D


def youngs_from_shore_a(shore: float) -> float:
    """Gent (1958): E [MPa] = 0.0981 (56 + 7.62336 S) / (0.137505 (254 - 2.54 S)); returns Pa."""
    return 1e6 * 0.0981 * (56 + 7.62336 * shore) / (0.137505 * (254 - 2.54 * shore))


def pad_rates(a_mm: float, b_mm: float, h_mm: float, shore: float) -> tuple[float, float]:
    """(compression rate, shear rate) of one bonded pad in N/m."""
    e = youngs_from_shore_a(shore)
    g = e / 3.0
    s = a_mm * b_mm / (2 * (a_mm + b_mm) * h_mm)
    e_c = e * (1 + 2 * 0.75 * s ** 2)
    area, h = a_mm * b_mm * 1e-6, h_mm * 1e-3
    return e_c * area / h, g * area / h


def stiffness() -> dict:
    """Per-axis translational stiffness of the floating insert (N/m), receptacle frame.

    Pads: 2 with normal t, 2 with normal z (lateral size), 4 with normal u (axial size).
    Along an axis, pads normal to it act in compression, all others in shear.
    """
    shore = val("cad.dock.float_pad_shore_a")
    kc_l, ks_l = pad_rates(*D.PAD_L, shore)
    kc_a, ks_a = pad_rates(*D.PAD_A, shore)
    k_t = 2 * kc_l + 2 * ks_l + 4 * ks_a
    k_z = k_t
    k_u = 4 * kc_a + 4 * ks_l
    # roll about u: shear of the t/z pads and of the axial pads at their lever arms
    r_tz = D.CT * 1e-3
    r_ax = (D.CT + D.EAR[2] / 2) * 1e-3
    k_roll = 4 * ks_l * r_tz ** 2 + 4 * ks_a * r_ax ** 2
    # pitch/yaw: axial pads in compression at +-r_ax
    k_yaw = 4 * kc_a * r_ax ** 2
    return {"k_t": k_t, "k_z": k_z, "k_u": k_u, "k_roll_Nm_per_rad": k_roll,
            "k_yaw_Nm_per_rad": k_yaw, "pad_E_Pa": youngs_from_shore_a(shore)}


def hard_stops() -> dict:
    f = D.FLOAT * 1e-3
    k = stiffness()
    return {
        "float_m": f,
        "force_at_stop_t_N": k["k_t"] * f,
        "force_at_stop_u_N": k["k_u"] * f,
        # roll stop: secondary dowel in its float-clearance bore at r = SEC_T
        "roll_stop_rad": math.atan(D.FLOAT / D.SEC_T),
        "retention_N": val("docking.latch_retention_force"),
    }


def retention_path() -> dict:
    """Stresses at the pull-out hard stop under the required retention (calculated)."""
    f = val("docking.latch_retention_force")
    ear_h = (D.EAR_Z[1] - D.EAR_Z[0]) * 1e-3
    ear_u = (D.EAR[1] - D.EAR[0]) * 1e-3
    ear_d = D.EAR[2] * 1e-3
    # two ears bearing on the slot faces; root shear and bending of each ear
    shear = (f / 2) / (ear_h * ear_u)
    bending = (f / 2) * (ear_d / 2) / (ear_h * ear_u ** 2 / 6)
    bearing = (f / 2) / (ear_h * ear_d)
    # carrier floor screws: 2 x M4 (A_s = 8.78 mm^2, ISO 898) in tension from the moment
    # of the pull at the pin axis height above the spoke
    arm = (D.PZ - D.Z0) * 1e-3
    pitch = abs(D.CARRIER_SCREWS_U[1] - D.CARRIER_SCREWS_U[0]) * 1e-3
    screw_tension = f * arm / pitch
    return {"ear_root_shear_Pa": shear, "ear_root_bending_Pa": bending, "ear_bearing_Pa": bearing,
            "carrier_screw_tension_N": screw_tension,
            "carrier_screw_stress_Pa": screw_tension / 8.78e-6}


def damping() -> dict:
    """Equivalent damping ratio of a hysteretic elastomer: zeta ~ eta / 2 at resonance."""
    return {"loss_factor_range": [0.1, 0.5], "zeta_equivalent_range": [0.05, 0.25],
            "zeta_model": float(val("docking.damping_ratio"))}  # value the simulation runs with


if __name__ == "__main__":
    import json
    print(json.dumps({"stiffness": stiffness(), "stops": hard_stops(), "retention": retention_path(),
                      "damping": damping()}, indent=2))
