"""Grillage FE, platform model, grating and fatigue."""

import math

import numpy as np
import pytest

from hexaswarm_eng.mechanical import deck_grating, fatigue, fe
from hexaswarm_eng.mechanical import platform as plat
from hexaswarm_eng.params import load

G = 9.80665


def _three_point(angle_deg: float) -> tuple[fe.Frame, float, float, float]:
    """Free beam of span 2L at an angle, centre load 2F balanced by F at each end."""
    c, s = math.cos(math.radians(angle_deg)), math.sin(math.radians(angle_deg))
    length, ei, f = 0.4, 50.0, 3.0
    fr = fe.Frame()
    nodes = [fr.add_node(k * length * c, k * length * s, 1.0) for k in range(3)]
    fr.beams += [fe.Beam(nodes[0], nodes[1], ei, 10.0, "arm"), fe.Beam(nodes[1], nodes[2], ei, 10.0, "arm")]
    load_vec = np.zeros(fr.ndof)
    load_vec[[0, 6]] = f
    load_vec[3] = -2 * f
    return fr, load_vec, f * (2 * length) ** 3 * 2 / (48 * ei), f * length


@pytest.mark.parametrize("angle", [0.0, 30.0, 90.0, 135.0])
def test_beam_matches_simply_supported_formula(angle):
    fr, f, delta, m_centre = _three_point(angle)
    assert np.allclose(fe.equilibrium_residual(fr, f), 0.0)
    u = fe.solve(fr, f)
    w = u[0::3]
    assert w[1] - 0.5 * (w[0] + w[2]) == pytest.approx(-delta, rel=1e-9)
    moments = [b.moment for b in fe.beam_forces(fr, u)]
    assert max(moments) == pytest.approx(m_centre, rel=1e-9)


def test_joint_spring_carries_the_shear():
    fr = fe.Frame()
    a, b = fr.add_node(0, 0), fr.add_node(0.01, 0)
    fr.joints.append(fe.Joint(a, b, (1.0, 0.0), 1000.0, 50.0, 50.0))
    # the pair of nodes is a 3-DOF-per-node free body: equal and opposite vertical forces only
    f = np.zeros(6)
    f[0], f[3] = 2.0, -2.0
    # force pair at 1 cm spacing has a moment; balance it with nodal moments
    f[2] += 0.02
    u = fe.solve(fr, f)
    jl = fe.joint_loads(fr, u)[0]
    assert abs(jl.shear) == pytest.approx(2.0, rel=1e-6)


@pytest.mark.parametrize("rings,modules,joints", [(1, 7, 12), (2, 19, 42)])
def test_platform_topology_and_rigid_modes(rings, modules, joints):
    pl = plat.build_platform(load(), rings)
    assert len(pl.cells) == modules and len(pl.frame.joints) == joints
    assert fe.zero_energy_modes(pl.frame.stiffness()) == 3


def test_allocations_balance_the_platform():
    p = load()
    pl = plat.build_platform(p, 1)
    wheels = plat.vehicle_wheels(0.1, 0.05, 0.26, 0.2, 2.5, G)
    for strat in ("rigid", "local"):
        res, _ = plat.run_case(pl, wheels, G, strat)
        assert res.residual < 1e-9


def test_local_allocation_without_vehicle_unloads_joints():
    pl = plat.build_platform(load(), 1)
    res, _ = plat.run_case(pl, [], G, "local")
    assert res.max_shear < 1e-6


def test_module_failure_raises_joint_loads():
    pl = plat.build_platform(load(), 1)
    wheels = plat.vehicle_wheels(0.0, 0.0, 0.26, 0.2, 2.5, G)
    nominal, _ = plat.run_case(pl, wheels, G, "rigid")
    failed, _ = plat.run_case(pl, wheels, G, "rigid", failed_modules={0})
    assert failed.max_shear > nominal.max_shear


def test_point_in_module_and_gap():
    pl = plat.build_platform(load(), 1)
    k = pl.module_of_point(0.0, 0.0)
    assert pl.centres[k] == pytest.approx((0.0, 0.0))
    assert pl.module_of_point(0.252, 0.0, pl.gap) is not None
    assert pl.module_of_point(5.0, 5.0, pl.gap) is None


def test_grating_deflection_matches_roark():
    r = deck_grating.grating_check(10.0, 0.08, 0.01, 0.7, 4e9, 50e6, 1150, 0.02)
    d = 0.375 * 0.3 * 4e9 * 0.01**3 / 12
    assert r.deflection == pytest.approx(10.0 * 0.08**2 * 3.3 / (16 * math.pi * d * 1.3))


def test_minimum_depth_meets_requirement():
    h = deck_grating.minimum_depth(12.0, 0.084, 0.75, 4e9, 50e6, 0.014)
    r = deck_grating.grating_check(12.0, 0.084, h, 0.75, 4e9, 50e6, 1150, 0.014)
    assert max(r.utilisation_stress, r.utilisation_deflection) <= 1.0 + 1e-9


def test_goodman_and_pin_stress():
    assert fatigue.goodman(0.0, 50.0, 100.0, 300.0) == pytest.approx(2.0)
    f_pin, sigma, _ = fatigue.pin_stress(100.0, 0.0, 0.01, 0.02, 0.1)
    assert sigma == pytest.approx(32 * 100 * 0.01 / (math.pi * 1e-6))


def test_first_mode_rises_with_joint_stiffness():
    p = load()
    soft = fe.natural_frequencies(plat.build_platform(p, 1, k_rot=50.0).frame, 1)[0]
    stiff = fe.natural_frequencies(plat.build_platform(p, 1, k_rot=2000.0).frame, 1)[0]
    assert 0 < soft < stiff
