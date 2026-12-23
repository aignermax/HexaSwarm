"""Propulsion results and figures for the HX-500 module."""

from __future__ import annotations

from typing import Any

import numpy as np

from ..aerodynamic import deck, interference
from ..aerodynamic.motor import Motor, max_continuous_thrust, operating_point
from ..aerodynamic.propeller import Propeller
from ..aerodynamic.system import PropulsionConfig, hover_point, max_thrust_installed
from ..module import ModuleLayout, module_mass_budget
from ..params import Params
from ..plots import style


def build(p: Params) -> dict[str, Any]:
    cfg = PropulsionConfig.from_params(p)
    prop = Propeller.from_params(p)
    lay = ModuleLayout.from_params(p)
    motor = Motor.from_params(p)
    rho = cfg.rho
    m_empty = module_mass_budget(p).total
    m_car = float(p("payload.vehicle_mass"))
    share7 = m_car / 7.0
    hp_empty = hover_point(cfg, prop, m_empty)
    cfg_docked = PropulsionConfig.from_params(p, neighbour_ratio=float(p("aero_interference.neighbour_thrust_ratio")))
    hp_loaded = hover_point(cfg_docked, prop, m_empty + share7)

    lo_c, hi_c = p.range("propeller.ct_correction")
    t_open = prop.thrust_max(rho)
    t_open_rng = (Propeller.from_params(p, lo_c).thrust_max(rho), Propeller.from_params(p, hi_c).thrust_max(rho))
    inst_ratio = deck.thrust_ratio_at_constant_power(cfg.deck_k, cfg.fm, cfg.grating_area_ratio)
    t_inst = t_open * inst_ratio
    t_inst_rng = (t_open_rng[0] * inst_ratio, t_open_rng[1] * inst_ratio)

    mp_hover = operating_point(motor, prop, hp_empty.thrust_per_rotor, rho, cfg.fm, cfg.deck_factor)
    mp_max = operating_point(motor, prop, t_open, rho, cfg.fm, cfg.deck_factor)
    r_lo, r_hi = p.range("motor.winding_resistance")
    l_lo, l_hi = p.range("motor.copper_loss_limit_continuous")
    t_cont = max_continuous_thrust(motor, prop, rho, cfg.fm, cfg.deck_factor)
    t_cont_rng = (max_continuous_thrust(Motor.from_params(p, r_hi, l_lo), prop, rho, cfg.fm, cfg.deck_factor),
                  max_continuous_thrust(Motor.from_params(p, r_lo, l_hi), prop, rho, cfg.fm, cfg.deck_factor))
    v_sag = float(p("battery.series")) * float(p("battery_model.cell_voltage_empty_operational"))

    tyre = deck.tyre_blockage(prop.area, cfg.open_area, cfg.fm, float(p("vehicle_demo.tyre_width")),
                              float(p("vehicle_demo.contact_length")), float(p("vehicle_demo.tyre_diameter")))
    cover_demo = deck.vehicle_cover(float(p("vehicle_demo.body_length")), float(p("vehicle_demo.body_width")),
                                    float(p("vehicle_demo.ground_clearance")), lay.rotor_area_fraction,
                                    hp_loaded.disk_loading, rho)
    heights = np.linspace(0.05, 1.0, 40)
    wake = interference.upper_module_wake_loss(hp_loaded.thrust_per_rotor, hp_empty.thrust_per_rotor, rho, prop.area,
                                               prop.diameter / 2, cfg.fm, heights)
    zr = np.linspace(0.5, 4.0, 50)
    ge = interference.ground_effect_ratio(zr)

    out = {
        "rotor": {
            "diameter_m": prop.diameter,
            "area_m2": prop.area,
            "max_rpm": prop.max_rpm,
            "thrust_max_open_N": t_open,
            "thrust_max_open_range_N": list(t_open_rng),
            "thrust_max_installed_N": t_inst,
            "thrust_max_installed_range_N": list(t_inst_rng),
            "fm_assumed": cfg.fm,
            "fm_apc_at_hover": prop.fm_apc(hp_empty.rpm),
            "yaw_torque_per_thrust_m": prop.yaw_torque_per_thrust(rho, cfg.fm, hp_empty.thrust_per_rotor),
            "blade_pass_hz_hover": prop.blade_pass_frequency(hp_empty.rpm),
        },
        "hover_empty": hp_empty.__dict__,
        "hover_loaded_7": hp_loaded.__dict__,
        "module_thrust_max_N": max_thrust_installed(cfg, prop),
        "thrust_to_weight_empty": max_thrust_installed(cfg, prop) / (m_empty * cfg.g),
        "deck": {"at_0.62": deck.deck_loss_summary(0.62, cfg.fm, cfg.grating_area_ratio), "at_design": deck.deck_loss_summary(cfg.open_area, cfg.fm, cfg.grating_area_ratio)},
        "tyre_blockage": tyre.__dict__,
        "vehicle_cover_demo": cover_demo.__dict__,
        "motor": {
            "hover": mp_hover.__dict__,
            "max": mp_max.__dict__,
            "max_continuous_thrust_N": t_cont,
            "max_continuous_thrust_range_N": list(t_cont_rng),
            "voltage_headroom_at_max_rpm_empty_pack": v_sag / mp_max.voltage,
        },
        "upper_module": {"h_m": heights.tolist(), "thrust_ratio": wake["thrust_ratio"].tolist(),
                         "power_ratio": wake["power_ratio"].tolist(), "inflow": wake["inflow"].tolist()},
        "ground_effect_ratio_at_zR_1": float(interference.ground_effect_ratio(1.0)),
        "ground_effect_ratio_at_zR_2": float(interference.ground_effect_ratio(2.0)),
    }
    out["figures"] = _figures(p, prop, cfg, motor, hp_empty, wake, zr, ge)
    return out


def _figures(p: Params, prop: Propeller, cfg: PropulsionConfig, motor: Motor, hp: Any, wake: dict, zr: np.ndarray, ge: np.ndarray) -> list[str]:
    figs = []
    rho = cfg.rho
    rpm = np.linspace(5000, prop.max_rpm, 60)
    lo_c, hi_c = p.range("propeller.ct_correction")
    fig, ax = style.figure(7, 4)
    t_nom = [prop.thrust(r, rho) for r in rpm]
    t_lo = [Propeller.from_params(p, lo_c).thrust(r, rho) for r in rpm]
    t_hi = [Propeller.from_params(p, hi_c).thrust(r, rho) for r in rpm]
    ax.fill_between(rpm, t_lo, t_hi, color=style.SERIES[0], alpha=0.15, lw=0, label="C_T correction range")
    ax.plot(rpm, t_nom, color=style.SERIES[0], label="static thrust, APC 6x4E x C_T correction")
    ax.axhline(hp.thrust_per_rotor, color=style.SERIES[1], lw=1.5, ls="--", label=f"hover, empty module ({hp.thrust_per_rotor:.1f} N)")
    ax.axvline(prop.max_rpm, color=style.LIMIT, lw=1, ls=":")
    ax.text(prop.max_rpm, 0.5, " APC RPM limit", rotation=90, va="bottom", ha="right", fontsize=8, color=style.TEXT_2)
    ax.set_xlabel("rotor speed [rpm]")
    ax.set_ylabel("thrust per rotor [N]")
    ax.set_title("HX-500 rotor: static thrust vs speed")
    ax.legend(loc="upper left")
    figs.append(style.save(fig, "prop_thrust_rpm", "calculated from documented APC simulation data"))

    f = np.linspace(0.45, 0.85, 60)
    fig, ax = style.figure(7, 4)
    ax.plot(f, [deck.hover_power_factor(deck.k_thin_sharp(x), cfg.fm, cfg.grating_area_ratio) for x in f], color=style.SERIES[0], label="thin sharp-edged plate (Idelchik), design")
    ax.plot(f, [deck.hover_power_factor(deck.k_borda_carnot(x), cfg.fm, cfg.grating_area_ratio) for x in f], color=style.SERIES[1], label="jet expansion only (Borda-Carnot), lower bound")
    for x, name in ((0.62, "previous 0.62"), (cfg.open_area, f"decision {cfg.open_area:.2f}")):
        ax.axvline(x, color=style.LIMIT, lw=1, ls=":")
        ax.text(x, 1.02, f" {name}", fontsize=8, color=style.TEXT_2, rotation=90, va="bottom")
    ax.set_xlabel("deck open-area ratio f [-]")
    ax.set_ylabel("hover power factor 1 + K FM/4 [-]")
    ax.set_title("Deck grating: hover power penalty")
    ax.legend()
    figs.append(style.save(fig, "deck_power_factor"))

    fig, (a1, a2) = style.figure(9, 3.8, ncols=2)
    a1.plot(zr, ge, color=style.SERIES[0])
    a1.set_xlabel("rotor height above ground z/R [-]")
    a1.set_ylabel("T_IGE / T_OGE at equal power [-]")
    a1.set_title("Ground effect (Cheeseman-Bennett)")
    a2.plot(wake["heights"], wake["thrust_ratio"], color=style.SERIES[0], label="thrust ratio at equal power")
    a2.plot(wake["heights"], wake["power_ratio"], color=style.SERIES[1], label="power ratio at equal thrust")
    a2.set_xlabel("height of re-docking module above deck [m]")
    a2.set_ylabel("ratio [-]")
    a2.set_title("Lower rotor in the wake of a module above")
    a2.legend()
    figs.append(style.save(fig, "ground_effect_and_redock_wake", "calculated (ideal momentum theory, no mixing)"))

    t = np.linspace(1.0, prop.thrust_max(rho), 60)
    fig, ax = style.figure(7, 4)
    for k, (r, lab) in enumerate(((p.range("motor.winding_resistance")[0], "R min"), (motor.resistance, "R nominal"), (p.range("motor.winding_resistance")[1], "R max"))):
        m = Motor.from_params(p, r)
        ax.plot(t, [operating_point(m, prop, x, rho, cfg.fm, cfg.deck_factor).copper_loss for x in t], color=style.SERIES[k], label=f"{lab} = {r * 1000:.0f} mOhm")
    lo, hi = p.range("motor.copper_loss_limit_continuous")
    ax.axhspan(lo, hi, color=style.SERIES[7], alpha=0.12, lw=0, label="assumed continuous loss limit")
    ax.axvline(hp.thrust_per_rotor, color=style.LIMIT, lw=1, ls=":")
    ax.text(hp.thrust_per_rotor, ax.get_ylim()[1] * 0.9, " hover", fontsize=8, color=style.TEXT_2)
    ax.set_xlabel("thrust per rotor [N]")
    ax.set_ylabel("winding copper loss I^2 R [W]")
    ax.set_title("2207-class motor: copper loss vs thrust")
    ax.legend(loc="upper left")
    figs.append(style.save(fig, "motor_copper_loss"))
    return figs


def propulsion_json(p: Params, res: dict[str, Any], elec: dict[str, Any]) -> dict[str, Any]:
    """Stable-key data for the simulation (``engineering/generated/propulsion.json``)."""
    cfg = PropulsionConfig.from_params(p)
    r = res["rotor"]
    b = elec["pack"]
    return {
        "_meta": {"generator": "engineering/generate.py", "labels": "calculated from hx500.yaml; nothing measured",
                  "params": "engineering/parameters/hx500.yaml"},
        "rotor": {
            "diameter_m": r["diameter_m"],
            "thrust_max_N": r["thrust_max_installed_N"],
            "thrust_max_range_N": r["thrust_max_installed_range_N"],
            "thrust_max_open_N": r["thrust_max_open_N"],
            "yaw_torque_per_thrust_m": r["yaw_torque_per_thrust_m"],
            "time_constant_s": float(p("propulsion.motor_time_constant")),
            "figure_of_merit": cfg.fm,
            "max_rpm": r["max_rpm"],
            "blade_count": int(p("propeller.blade_count")),
            "thrust_max_continuous_N": res["motor"]["max_continuous_thrust_N"],
        },
        "power_model": {
            "description": "P_batt = n_rotor * (T^1.5 / sqrt(2 rho A) / FM) * deck_loss_factor / (motor_efficiency * esc_efficiency) + avionics_power",
            "air_density": cfg.rho,
            "disk_area_m2": r["area_m2"],
            "deck_loss_factor": cfg.deck_factor,
            "deck_open_area": cfg.open_area,
            "motor_efficiency": cfg.eta_motor,
            "esc_efficiency": cfg.eta_esc,
            "avionics_power_W": cfg.avionics_power,
            "neighbour_thrust_ratio": float(p("aero_interference.neighbour_thrust_ratio")),
        },
        "battery": {
            "series": b["series"],
            "parallel": b["parallel"],
            "capacity_Ah": b["capacity_Ah"],
            "energy_Wh": b["energy_Wh"],
            "usable_Wh": b["usable_Wh"],
            "reserve_Wh": b["reserve_Wh"],
            "internal_resistance_ohm": b["internal_resistance_ohm"],
            "voltage_full_V": b["voltage_full_V"],
            "voltage_empty_V": b["voltage_empty_V"],
            "current_limit_A": b["current_limit_A"],
        },
        "module": {
            "mass_kg": elec["design"]["module_mass"],
            "hover_power_W": elec["design"]["hover_power"],
            "endurance_to_reserve_s": elec["design"]["endurance_s"],
            "thrust_to_weight": elec["design"]["thrust_to_weight"],
        },
    }

