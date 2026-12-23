"""Docking interface geometry -> engineering/generated/dock_geometry.json (SI, body frame)."""
from __future__ import annotations

import json
import math

from params import G, REPO, is_probe_face, mm, val
from rounding import canonical
from parts import dock as D
import dock_calcs as C
import float_mount as FM

OUT = REPO / "engineering" / "generated" / "dock_geometry.json"


def _m(x):
    return round(x / 1000.0, 6)


def face_point(face: int, u: float, t: float, z: float):
    """Dock-local (u, t, z) in mm -> body frame point in metres."""
    a = math.radians(60.0 * face)
    n = (math.cos(a), math.sin(a))
    tv = (-math.sin(a), math.cos(a))
    x = (G.apothem + u) * n[0] + t * tv[0]
    y = (G.apothem + u) * n[1] + t * tv[1]
    return [_m(x), _m(y), _m(z)]


def build() -> dict:
    faces = []
    for i in range(6):
        a = math.radians(60.0 * i)
        probe = is_probe_face(i)
        f = {
            "index": i,
            "kind": "probe" if probe else "receptacle",
            "mates_with_neighbour_face": (i + 3) % 6,
            "normal": [round(math.cos(a), 6), round(math.sin(a), 6), 0.0],
            "tangent_t": [round(-math.sin(a), 6), round(math.cos(a), 6), 0.0],
            "face_centre_m": face_point(i, 0, 0, 0),
            "primary_axis_point_m": face_point(i, 0, 0, D.PZ),
            "secondary_axis_point_m": face_point(i, 0, (1 if probe else -1) * D.SEC_T, D.PZ),
            "pads_m": [face_point(i, (D.GAP - D.FLOAT) / 2, t, z) for t in (-D.PAD_T, D.PAD_T) for z in D.PAD_Z],
            "apriltag_centre_m": face_point(i, -0.6, mm("cad.pod.tag_offset_t"), mm("cad.pod.feature_z")),
        }
        if probe:
            f["pin_tip_m"] = face_point(i, D.PROTRUDE, 0, D.PZ)
            f["latch_notch_m"] = face_point(i, D.GAP + D.LATCH_U + D.BOLT_T / 2, 0, D.PZ - (D.PIN_R - D.NOTCH))
        else:
            ub = sum(D.U_BOLT) / 2
            f["latch_bolt_m"] = face_point(i, ub, 0, D.BOLT_TOP)
            f["hall_latch_m"] = face_point(i, D.U_BOLT[0] - 3.0, 0, D.PZ - 18.0)
            f["hall_pin_seated_m"] = face_point(i, -D.EJ_PLUG[0] + 4.5, 5.5, D.PZ)
            f["ejector_axis_point_m"] = face_point(i, -D.EJ_TIP_FREE, 0, D.PZ)
            f["load_sensor_m"] = face_point(i, D.GAUGE[0], -D.CW_OUT, D.GAUGE[1])
            f["load_sensor_type"] = "strain-gauge full bridge on the insert carrier wall (pull-out load beyond the float)"
            f["float_insert_centre_m"] = face_point(i, (D.CU0 + D.CU1) / 2, 0, D.PZ)
            f["sensors_on_floating_insert"] = ["hall_latch", "hall_pin_seated"]
            f["servo_m"] = face_point(i, -9.5, -D.HW - 11.0 - 11.5, D.PZ)
        if i == 0:
            f["camera_m"] = face_point(i, -0.3, mm("cad.pod.camera_offset_t"), mm("cad.pod.feature_z"))
            f["camera_axis"] = f["normal"]
        faces.append(f)
    return {
        "source": "engineering/cad/dock_geometry.py (parts/dock.py, hx500.yaml docking + cad.dock)",
        "status": "preliminary design values (decision/calculated), not measured",
        "frame": "module body frame, metres; u = along the face normal, t = CCW tangent",
        "concept": f"probe pin with a {val('docking.cone_half_angle_deg'):g} deg nose in a matching lead-in cone and a "
                   "short 10 H8 land, spring-held latch bolt in a pin notch (passive, servo release, "
                   "over-centre cam), ejector plunger, anti-roll dowel in a groove open in t, four contact pads",
        "face_apothem_m": _m(G.apothem),
        "dock_gap_m": _m(G.dock_gap),
        "module_pitch_m": _m(2 * G.apothem + G.dock_gap),
        "pin_diameter_m": _m(D.PIN_D),
        "pin_protrusion_m": _m(D.PROTRUDE),
        "pin_nose_half_angle_deg": val("docking.cone_half_angle_deg"),
        "cone_half_angle_deg": val("docking.cone_half_angle_deg"),
        "cone_mouth_radius_m": _m(D.MOUTH_R),
        "cone_depth_m": _m(D.CONE_DEPTH),
        "capture_radius_m": _m(D.CAPTURE),
        "bore_depth_m": _m(D.BORE_DEPTH),
        "bore_fit": "10 H8 bore / 10 h9 pin (ISO 286): clearance 0 .. 0.058 mm",
        "land_engagement_m": _m(D.LAND_ENGAGE),
        "oblique_withdrawal": {
            "angle_deg": C.OBLIQUE_DEG, "path_m": _m(C.OBLIQUE_PATH),
            "min_margin_m": _m(C.oblique_withdrawal()["min_margin_mm"]),
            "float_used_m": _m(C.oblique_withdrawal()["float_used_mm"]),
            "kind": "calculated (profile sweep, dock_calcs.oblique_withdrawal)"},
        "ejector": {"force_at_seat_N": val("docking.ejector_force"), "stroke_m": val("docking.ejector_stroke"),
                    "type": "spring plunger at the bore bottom on the pin tip; bolt held retracted by an over-centre cam",
                    "kind": "decision values; spring sized by calculation, not measured"},
        "secondary": {"diameter_m": _m(D.SEC_D), "protrusion_m": _m(D.SEC_P),
                      "type": "dowel in a horizontal groove open in t: roll stop (z) only",
                      "groove_mouth_half_height_m": _m(D.SEC_MOUTH),
                      "groove_half_height_m": _m(D.SEC_LAND_H), "t_offset_probe_m": _m(D.SEC_T),
                      "t_offset_receptacle_m": _m(-D.SEC_T)},
        "latch": {"type": "spring-held sliding bolt rising from below into a notch on the pin underside, normally locked",
                  "depth_from_receptacle_face_m": _m(D.LATCH_U),
                  "bolt_thickness_m": _m(D.BOLT_T), "bolt_travel_m": _m(D.TRAVEL),
                  "spring_preload_N": val("cad.dock.spring_preload"),
                  "spring_rate_N_per_m": val("cad.dock.spring_rate"),
                  "retention_force_required_N": val("docking.latch_retention_force"),
                  "release_actuator": "9 g-class micro servo (assumed) via pull wire"},
        "pad_size_m": _m(D.PAD),
        "pad_standoff_m": _m((D.GAP - D.FLOAT) / 2),
        "pad_clearance_docked_m": _m(D.FLOAT),
        "float": {
            "type": "receptacle insert (latch core + lead-in cone) on 8 bonded PU pads, metal hard stops",
            "travel_each_axis_m": _m(D.FLOAT),
            "stiffness_N_per_m": {"u": round(FM.stiffness()["k_u"]), "t": round(FM.stiffness()["k_t"]),
                                  "z": round(FM.stiffness()["k_z"])},
            "stiffness_kind": "calculated (Gent Shore-A relation, shape factor), +-30 %, to be measured",
            "rotational_stiffness_within_float_Nm_per_rad": {
                "roll": round(FM.stiffness()["k_roll_Nm_per_rad"], 2),
                "pitch_yaw": round(FM.stiffness()["k_yaw_Nm_per_rad"], 2)},
            "roll_stop_rad": round(FM.hard_stops()["roll_stop_rad"], 4),
            "force_at_hard_stop_N": round(FM.hard_stops()["force_at_stop_t_N"], 1),
            "beyond_hard_stop": "metal contact: ears in carrier slots (u), core in carrier (t, z); retention 400 N carried there",
            "damping_ratio_elastomer_estimate": FM.damping()["zeta_equivalent_range"],
            "damping_ratio_model": float(val("docking.damping_ratio")),
            "yaml_stiffness_translational_N_per_m": float(val("docking.stiffness_translational")),  # PyYAML reads 2.0e4 as str
        },
        "faces": faces,
    }


def write(path=OUT):
    d = build()
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(canonical(d), indent=2) + "\n", encoding="utf-8", newline="\n")
    return d


if __name__ == "__main__":
    print(json.dumps(write()["faces"][1], indent=1))
