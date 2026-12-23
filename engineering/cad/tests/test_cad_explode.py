"""Exploded view: every part moves away from the module centre in plan, never inwards.

Rotors with a negative cant are placed turned by 180 deg about their axis (rotor_mount.placement),
so the instance angle does not point to the part; the explode direction must come from where
the part actually sits.
"""
from __future__ import annotations

import math

import numpy as np

from assembly import module
from exports import explode_offset

CENTRE_MM = 5.0   # parts closer to the module axis than this have no outward direction


def plan_centre(inst) -> np.ndarray:
    c = inst.part.shape().val().BoundingBox().center
    a = math.radians(inst.angle_deg)
    x = c.x * math.cos(a) - c.y * math.sin(a) + inst.offset[0]
    y = c.x * math.sin(a) + c.y * math.cos(a) + inst.offset[1]
    return np.array([x, y])


def test_explode_points_outward_in_plan():
    inward = []
    for inst in module():
        if not inst.part.visual:
            continue
        pos = plan_centre(inst)
        d = explode_offset(inst, 1.0)[:2]
        if np.linalg.norm(pos) < CENTRE_MM or np.linalg.norm(d) == 0:
            continue
        if float(np.dot(pos, d)) < 0:
            inward.append(inst.name)
    assert not inward, f"explode moves these parts towards the centre: {inward}"


def test_rotor_parts_explode_together():
    """Seat, motor and propeller of one rotor move in the same plan direction as its pod shell."""
    by = {i.name: i for i in module()}
    for k in range(6):
        ref = explode_offset(by[f"pod_shell_{k}"], 1.0)[:2]
        for nm in ("motor_seat", "motor", "propeller"):
            d = explode_offset(by[f"{nm}_{k}"], 1.0)[:2]
            assert np.allclose(d / np.linalg.norm(d), ref / np.linalg.norm(ref), atol=1e-6), (nm, k)
