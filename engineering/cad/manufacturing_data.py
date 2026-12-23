"""Stock, setups and cutting tools of the machined parts, as stated in
engineering/manufacturing/manufacturing.md. tests/test_cad_manufacturing.py checks them
against the model: envelope inside the stock, every milled feature at least as wide as its
tool and no deeper than 4 x D (rule of thumb for end mills), unless the feature is listed
as an exception with the tool that actually cuts it.

Feature dimensions are taken from parts/dock.py, so a design change that breaks a claim
fails the test instead of leaving the plan stale.
"""
from __future__ import annotations

from parts import dock as D
from parts import motor_seat as S
import rotor_mount as RM

REACH_LIMIT = 4.0   # depth / tool diameter for end mills (rule of thumb)

# part no: (stock dims mm, stock text, setups)
STOCK = {
    "HX-AL-04": ((20.0, 20.0, 46.0), "20 × 20 square bar, cut to 46", 3),
    "HX-AL-05": ((30.0, 33.0, 40.0), "40 × 30 flat bar, cut to 33", 4),
    "HX-AL-06": ((3.0, 12.0, 12.0), "3 mm plate, nested", 2),
    "HX-AL-07": ((32.0, 40.0, 40.0), "40 × 40 square bar, cut to 32", 2),
    "HX-AL-09": ((10.0, 36.0, 56.0), "10 mm 6061-T6 plate, 56 × 36 per seat", 3),
    "HX-AL-08": ((20.0, 32.0, 40.0), "40 × 20 flat bar, cut to 32", 2),
    "HX-ST-01": ((10.0, 10.0, 47.0), "1.4305 bright-drawn bar Ø10 h9, cut to 47", 3),
    "HX-ST-02": ((5.0, 5.0, 12.0), "1.4305 bright-drawn bar Ø3.5 h9, cut to 9; Ø5 × 2 magnet bought", 1),
}


def _ear_slot_width():
    return min(D.EAR[1] - D.EAR[0] + 2 * D.FLOAT, (D.CT + D.EAR[2] + D.FLOAT) - (D.CW_IN - 0.1))


# part no: [(feature, narrowest width, depth, tool, tool diameter, exception note or None)]
FEATURES = {
    "HX-AL-05": [
        ("bolt slot from the top", D.SLOT_W, D.ZC1 - (D.BOLT_TOP - D.BOLT_L - D.TRAVEL - 0.1),
         "end mill", 3.0,
         "long-neck Ø3 end mill, reach >= 29 mm, light radial steps; or wire EDM from a start hole"),
        ("10 H8 bore flat bottom, from the front", 2 * D.PIN_R, D.BORE_DEPTH + D.CU1, "end mill", 8.0, None),
        ("ejector bore Ø5.5, flat bottom, from the rear", 2 * D.EJ_BORE_R, -D.EJ_WEB[1] - D.CU0,
         "end mill", 5.0, None),
        ("pin-seated Hall pocket, from the rear", 3.0, -D.EJ_PLUG[0] + 5.5 - D.CU0, "end mill", 3.0, None),
        ("bolt Hall pocket, from the bottom", 2.0 + 0.0 + 1.0, (D.PZ - 17.0) - D.ZC0, "end mill", 3.0, None),
        ("z pad pockets, top and bottom", D.PAD_L[0], D.POCKET, "end mill", 4.0, None),
        ("ear steps above / below the ears (open shoulder)", 4.0 + 6.0, D.EAR_Z[0] - D.ZC0, "end mill", 10.0, None),
    ],
    "HX-AL-07": [
        ("core cavity (lower half), from the parting plane", 2 * D.CW_IN, D.SPLIT_Z - D.FLOOR_Z1, "end mill", 8.0, None),
        ("ear slot (lower half)", _ear_slot_width(), D.SPLIT_Z - (D.EAR_Z[0] - D.FLOAT), "end mill", 3.0, None),
        ("axial pad pockets (lower half)", D.POCKET, D.PAD_A[0] / 2, "end mill", 2.0, None),
        ("t pad pockets (lower half)", D.POCKET, D.PAD_L[1] / 2, "end mill", 2.0, None),
        ("lightening pocket from below", 2 * (D.CW_OUT - 2.0), D.FLOOR_Z1 - 2.0 - D.Z0, "end mill", 6.0, None),
    ],
    "HX-AL-08": [
        ("core cavity (upper half), from the parting plane", 2 * D.CW_IN, D.ROOF_Z0 - D.SPLIT_Z, "end mill", 8.0, None),
        ("ear slot (upper half)", _ear_slot_width(), (D.EAR_Z[1] + D.FLOAT) - D.SPLIT_Z, "end mill", 3.0, None),
        ("axial pad pockets (upper half)", D.POCKET, D.PAD_A[0] / 2, "end mill", 2.0, None),
        ("t pad pockets (upper half)", D.POCKET, D.PAD_L[1] / 2, "end mill", 2.0, None),
    ],
    "HX-AL-09": [
        ("spot faces for the M3 heads, from below, square to the motor axis", 2 * S.SPOT_R,
         RM.SEAT_T_MAX - S.CLAMP, "end mill", 6.0, None),
        ("shaft bore Ø10 through, square to the top face", 2 * S.SHAFT_BORE_R, RM.SEAT_T_MAX, "end mill", 8.0, None),
    ],
    "HX-AL-06": [
        ("stop-pin slot through the bolt", 2.1, D.BOLT_T, "end mill", 2.0, None),
    ],
}
