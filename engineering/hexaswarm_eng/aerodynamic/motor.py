"""Brushless DC motor operating point and winding (copper) losses.

Simple DC-equivalent motor model (e.g. Drela, *First-order DC electric motor model*, MIT 2007):

* torque constant ``K_t = 60 / (2 pi KV)`` [N m/A]
* current ``I = Q / K_t + I_0``
* terminal voltage ``V = omega / K_v,rad + I R``
* copper loss ``P_cu = I^2 R`` (iron and ESC switching losses are not in this model; they
  sit in the assumed overall motor/ESC efficiencies used for the energy budget)
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from scipy.optimize import brentq

from ..params import Params
from . import momentum
from .propeller import Propeller


@dataclass(frozen=True)
class Motor:
    """DC-equivalent BLDC motor."""

    kv: float
    resistance: float
    no_load_current: float
    copper_loss_limit: float
    peak_current: float

    @classmethod
    def from_params(cls, p: Params, resistance: float | None = None, loss_limit: float | None = None) -> "Motor":
        """Build from ``motor.*``."""
        return cls(
            kv=float(p("motor.kv")),
            resistance=float(p("motor.winding_resistance") if resistance is None else resistance),
            no_load_current=float(p("motor.no_load_current")),
            copper_loss_limit=float(p("motor.copper_loss_limit_continuous") if loss_limit is None else loss_limit),
            peak_current=float(p("motor.peak_current")),
        )

    @property
    def kt(self) -> float:
        """Torque constant [N m/A]."""
        return 60.0 / (2.0 * math.pi * self.kv)


@dataclass(frozen=True)
class MotorPoint:
    """Motor operating point at a given rotor thrust."""

    thrust: float
    rpm: float
    torque: float
    shaft_power: float
    current: float
    voltage: float
    copper_loss: float
    electrical_power: float


def operating_point(motor: Motor, prop: Propeller, thrust: float, rho: float, fm: float,
                    power_factor: float = 1.0) -> MotorPoint:
    """Motor state for a static rotor thrust.

    Shaft power from momentum theory and FM, times ``power_factor`` (deck grating loss). The RPM
    is the open-propeller RPM for that thrust; the small RPM rise behind the grating is neglected,
    which slightly overstates torque and therefore copper loss (conservative).
    """
    rpm = prop.rpm_for_thrust(thrust, rho)
    shaft = momentum.shaft_power_hover(thrust, rho, prop.area, fm) * power_factor
    omega = rpm * 2.0 * math.pi / 60.0
    torque = shaft / omega
    current = torque / motor.kt + motor.no_load_current
    voltage = rpm / motor.kv + current * motor.resistance
    p_cu = current**2 * motor.resistance
    return MotorPoint(thrust, rpm, torque, shaft, current, voltage, p_cu, voltage * current)


def max_continuous_thrust(motor: Motor, prop: Propeller, rho: float, fm: float, power_factor: float = 1.0) -> float:
    """Thrust at which the copper loss reaches the continuous dissipation limit [N]."""
    t_hi = prop.thrust_max(rho)

    def excess(t: float) -> float:
        return operating_point(motor, prop, t, rho, fm, power_factor).copper_loss - motor.copper_loss_limit

    if excess(t_hi) <= 0.0:
        return t_hi
    return brentq(excess, 0.05, t_hi)
