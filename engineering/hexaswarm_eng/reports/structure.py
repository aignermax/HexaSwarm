"""Structural results: deck grating, frame, platform FE, failures, fatigue, vibration."""

from __future__ import annotations

import math
from typing import Any

import numpy as np

from ..aerodynamic.propeller import Propeller
from ..aerodynamic.system import PropulsionConfig, hover_point, max_thrust_installed
from ..electrical.closure import evaluate
from ..mechanical import deck_grating, fatigue, fe
from ..mechanical import platform as plat
from ..module import ModuleLayout
from ..params import Params
from ..plots import style


def _grating(p: Params) -> dict[str, Any]:
    g = float(p("environment.g"))
    lay = ModuleLayout.from_params(p)
    w = float(p("payload.vehicle_mass")) * g / 4 * float(p("vehicle_demo.dynamic_factor"))
    r0 = deck_grating.contact_radius(float(p("vehicle_demo.tyre_width")), float(p("vehicle_demo.contact_length")))
    out = {}
    for name in ("pa12_cf_printed", "petg_printed", "al6061_t6"):
        m = p.material(name)
        res = deck_grating.grating_check(w, lay.duct_radius, float(p("geometry.deck_thickness")), float(p("deck.open_area_ratio")),
                                         m["youngs_modulus"], m["yield_strength"], m["density"], r0)
        h_min = deck_grating.minimum_depth(w, lay.duct_radius, float(p("deck.open_area_ratio")), m["youngs_modulus"], m["yield_strength"], r0)
        out[name] = {**res.__dict__, "minimum_depth_m": h_min}
    return out


def _arm(p: Params) -> dict[str, float]:
    """Arm root bending at the installed maximum rotor thrust (cantilever, calculated)."""
    cfg = PropulsionConfig.from_params(p)
    prop = Propeller.from_params(p)
    lay = ModuleLayout.from_params(p)
    t = max_thrust_installed(cfg, prop) / cfg.rotor_count
    arm = p.raw("structure.arm_section")
    z, zt = fatigue.tube_section_moduli(arm["width"], arm["height"], arm["wall"])
    mat = p.material(p("structure.frame_material"))
    m_root = t * lay.rotor_radius_position
    ei, _ = plat.tube_bending(mat["youngs_modulus"], mat["shear_modulus"], arm["width"], arm["height"], arm["wall"])
    defl = t * lay.rotor_radius_position**3 / (3 * ei)
    return {"thrust_N": t, "root_moment_Nm": m_root, "stress_Pa": m_root / z, "yield_Pa": mat["yield_strength"],
            "utilisation": m_root / z / (mat["yield_strength"] / 1.5), "tip_deflection_m": defl}


def _frame_stress(p: Params, frame: fe.Frame, u: np.ndarray) -> dict[str, float]:
    mat = p.material(p("structure.frame_material"))
    secs = {"arm": p.raw("structure.arm_section"), "rim": p.raw("structure.rim_section")}
    worst = 0.0
    for bf in fe.beam_forces(frame, u):
        s = secs[bf.beam.group]
        z, zt = fatigue.tube_section_moduli(s["width"], s["height"], s["wall"])
        vm = math.sqrt((bf.moment / z) ** 2 + 3 * (bf.torque / zt) ** 2)
        worst = max(worst, vm)
    return {"max_von_mises_Pa": worst, "utilisation": worst / (mat["yield_strength"] / 1.5)}


def _platform_cases(p: Params, rings: int) -> dict[str, Any]:
    g = float(p("environment.g"))
    pl = plat.build_platform(p, rings)
    wb, tr = float(p("payload.vehicle_wheelbase")), float(p("payload.vehicle_track"))
    m_car = float(p("payload.vehicle_mass"))
    dyn = float(p("vehicle_demo.dynamic_factor"))
    span = max(c[0] for c in pl.centres) - wb / 2 - 0.02
    xs = np.linspace(-span, span, 41)
    sweeps = {}
    for strat in ("rigid", "local"):
        for fac in (1.0, dyn):
            sw = plat.moving_vehicle_sweep(pl, wb, tr, m_car, g, fac, strat, xs)
            sweeps[f"{strat}_x{fac:g}"] = {
                "x": xs.tolist(), "shear": [r.max_shear for r in sw], "moment": [r.max_moment for r in sw],
                "deflection": [r.max_deflection for r in sw], "max_rotor_thrust": [r.max_rotor_thrust for r in sw],
                "peak_shear": max(r.max_shear for r in sw), "peak_moment": max(r.max_moment for r in sw),
                "peak_deflection": max(r.max_deflection for r in sw), "peak_rotor_thrust": max(r.max_rotor_thrust for r in sw),
            }
    wheels = plat.vehicle_wheels(0.0, 0.0, wb, tr, m_car, g, dyn)
    nominal, jl = plat.run_case(pl, wheels, g, "rigid")
    # frame stress in the nominal dynamic case
    f_down = plat.gravity_and_wheels(pl, wheels, g)
    u = fe.solve(pl.frame, f_down + plat.allocate_rigid(pl, f_down))
    frame_stress = _frame_stress(p, pl.frame, u)
    # one module loses all thrust: worst over all modules
    fail_mod = max((plat.run_case(pl, wheels, g, "rigid", failed_modules={k})[0] for k in range(len(pl.cells))), key=lambda r: r.max_shear)
    fail_joint = max((plat.run_case(pl, wheels, g, "rigid", failed_joints={j.tag})[0] for j in pl.frame.joints), key=lambda r: r.max_shear)
    # modules under the car body lose their inflow (aerodynamic.deck.vehicle_cover)
    bl, bw = float(p("vehicle_demo.body_length")), float(p("vehicle_demo.body_width"))
    covered = {k for k, (cx, cy) in enumerate(pl.centres) if abs(cx) <= bl / 2 and abs(cy) <= bw / 2}
    cover_case = plat.run_case(pl, wheels, g, "rigid", failed_modules=covered)[0]
    return {"modules": len(pl.cells), "joints": len(pl.frame.joints), "sweeps": sweeps, "nominal_dynamic": nominal.__dict__,
            "frame_stress_dynamic": frame_stress, "module_failure_worst": fail_mod.__dict__,
            "joint_failure_worst": fail_joint.__dict__, "covered_modules": sorted(covered), "covered_case": cover_case.__dict__,
            "frequencies_hz": fe.natural_frequencies(pl.frame, 4).tolist()}


def _fatigue(p: Params, peak_shear: float, peak_moment: float) -> dict[str, Any]:
    mat = p.material("al6061_t6")
    vib = float(p("structure.vibration_load_fraction"))
    d, eng, e = float(p("docking.pin_diameter")), float(p("structure.pin_engagement")), float(p("structure.pin_latch_spacing"))
    k = float(p("structure.marin_factor"))
    out = {}
    for name, f, m in (("demonstrator_peak", peak_shear, peak_moment), ("joint_limit", float(p("docking.force_limit")), float(p("docking.moment_limit")))):
        # per vehicle pass 0 -> peak (R = 0): mean = alt = peak/2; vibration adds vib x peak alternating
        res = fatigue.pin_fatigue(f / 2, m / 2, f / 2 + vib * f, m / 2 + vib * m, d, eng, e,
                                  mat["fatigue_strength_5e8"], mat["ultimate_strength"], mat["yield_strength"], k)
        out[name] = res.__dict__
    return out


def _vibration(p: Params, rings: int) -> dict[str, Any]:
    lo, hi = p.range("docking.stiffness_rotational")
    ks = np.geomspace(lo, hi, 9)
    f1 = [fe.natural_frequencies(plat.build_platform(p, rings, k_rot=k).frame, 1)[0] for k in ks]
    return {"k_rot": ks.tolist(), "f1_hz": f1}


def _full_scale_joints(p: Params, module_size: float) -> dict[str, Any]:
    """Joint loads of a 19-module platform scaled to ``module_size`` carrying the full-scale car."""
    g = float(p("environment.g"))
    scale = module_size / float(p("geometry.flat_to_flat"))
    pl = plat.build_platform(p, 2, scale=scale, joint_scale=(scale, scale**3))
    wheels = plat.vehicle_wheels(0.0, 0.0, float(p("full_scale.vehicle_wheelbase")), float(p("full_scale.vehicle_track")),
                                 float(p("full_scale.vehicle_mass")), g, float(p("full_scale_model.dynamic_factor")))
    res = plat.run_case(pl, wheels, g, "rigid")[0]
    res_local = plat.run_case(pl, wheels, g, "local")[0]
    return {"module_size_m": module_size, "module_mass_kg": pl.module_mass, "rigid": res.__dict__, "local": res_local.__dict__}


def build(p: Params) -> dict[str, Any]:
    cases = {str(n): _platform_cases(p, r) for r, n in ((1, 7), (2, 19))}
    peak_s = max(cases[n]["sweeps"]["rigid_x2"]["peak_shear"] for n in cases)
    peak_m = max(cases[n]["sweeps"]["rigid_x2"]["peak_moment"] for n in cases)
    cfg = PropulsionConfig.from_params(p)
    prop = Propeller.from_params(p)
    m = evaluate(p, int(p("battery.parallel"))).module_mass
    rpm = hover_point(cfg, prop, m).rpm
    out = {
        "grating": _grating(p),
        "arm": _arm(p),
        "platforms": cases,
        "fatigue": _fatigue(p, peak_s, peak_m),
        "vibration_7": _vibration(p, 1),
        "vibration_19": _vibration(p, 2),
        "rotor_1p_hz": rpm / 60, "blade_pass_hz": prop.blade_pass_frequency(rpm),
        "control_bandwidth_hz": float(p("structure.control_bandwidth")),
        "full_scale_joints": _full_scale_joints(p, 3.0),
        "limits": {"force_N": float(p("docking.force_limit")), "moment_Nm": float(p("docking.moment_limit"))},
    }
    out["figures"] = _figures(p, out)
    return out


def _figures(p: Params, r: dict[str, Any]) -> list[str]:
    figs = []
    lim = r["limits"]
    fig, axs = style.figure(10, 6.5, nrows=2, ncols=2)
    for col, n in enumerate(("7", "19")):
        sw = r["platforms"][n]["sweeps"]
        for k, key in enumerate(("rigid_x1", "rigid_x2", "local_x2")):
            axs[0][col].plot(sw[key]["x"], sw[key]["shear"], color=style.SERIES[k], label=key.replace("_x", ", load x"))
            axs[1][col].plot(sw[key]["x"], sw[key]["moment"], color=style.SERIES[k], label=key.replace("_x", ", load x"))
        axs[0][col].set_title(f"{n}-module platform: max joint shear")
        axs[1][col].set_title(f"{n}-module platform: max joint moment")
        axs[0][col].set_ylabel("|F| per face [N]")
        axs[1][col].set_ylabel("|M| per face [N m]")
        axs[1][col].set_xlabel("vehicle position along drive line [m]")
        axs[0][col].legend(fontsize=8)
    peak_f = max(max(r["platforms"][n]["sweeps"][k]["shear"]) for n in ("7", "19") for k in ("rigid_x2", "local_x2"))
    peak_m = max(max(r["platforms"][n]["sweeps"][k]["moment"]) for n in ("7", "19") for k in ("rigid_x2", "local_x2"))
    verdict = "all curves below them" if peak_f < lim["force_N"] and peak_m < lim["moment_Nm"] else "LIMIT EXCEEDED"
    fig.suptitle(f"Joint loads under a moving 1:10 car; limits (REQ-DOCK-005) {lim['force_N']:.0f} N, {lim['moment_Nm']:.0f} N m: {verdict}",
                 fontsize=10, color=style.TEXT)
    figs.append(style.save(fig, "platform_joint_loads", "calculated (grillage FE, assumed joint stiffness)", top=0.95))

    fig, ax = style.figure(7, 4)
    for k, n in enumerate(("7", "19")):
        v = r[f"vibration_{n}"]
        ax.semilogx(v["k_rot"], v["f1_hz"], "o-", ms=4, color=style.SERIES[k], label=f"{n}-module platform, first elastic mode")
    bw_lo, bw_hi = p.range("structure.control_bandwidth")
    ax.axhspan(bw_lo, bw_hi, color=style.SERIES[7], alpha=0.12, lw=0, label="assumed attitude-control bandwidth")
    ax.axvline(float(p("docking.stiffness_rotational")), color=style.LIMIT, lw=1, ls=":")
    ax.set_xlabel("dock rotational stiffness per face [N m/rad]")
    ax.set_ylabel("frequency [Hz]")
    ax.set_title(f"Platform first mode vs dock stiffness (blade pass {r['blade_pass_hz']:.0f} Hz, far above)")
    ax.legend(fontsize=8)
    figs.append(style.save(fig, "platform_first_mode", "calculated (grillage FE, lumped masses)"))
    return figs
