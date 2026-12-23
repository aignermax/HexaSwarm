"""Static propeller model of the HX-500 rotor from documented APC 6x4E coefficients.

Propeller convention (APC, UIUC Propeller Database):
``T = C_T rho n^2 D^4`` and ``P = C_P rho n^3 D^5`` with ``n`` in rev/s; torque
``Q = P / (2 pi n) = C_Q rho n^2 D^5`` with ``C_Q = C_P / (2 pi)``.

Sources: APC PER3_6x4E.dat (manufacturer vortex-theory simulation, static rows) and the
APC RPM limit ``rpm_max = 150000 / D[in]``. Both are cited in ``hx500.yaml``. Because the
APC file is itself a simulation, the thrust coefficient is scaled by an assumed
``ct_correction`` (0.80-1.00) and the power uses the assumed figure of merit, not ``C_P``.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from ..params import Params
from . import momentum


@dataclass(frozen=True)
class Propeller:
    """Static propeller characteristics."""

    diameter: float
    rpm_table: np.ndarray
    ct_table: np.ndarray
    cp_table: np.ndarray
    ct_correction: float
    max_rpm: float
    blade_count: int

    @classmethod
    def from_params(cls, p: Params, ct_correction: float | None = None) -> "Propeller":
        """Build from ``propeller.*`` and ``geometry.rotor_diameter``."""
        return cls(
            diameter=float(p("geometry.rotor_diameter")),
            rpm_table=np.asarray(p("propeller.apc_static_rpm"), dtype=float),
            ct_table=np.asarray(p("propeller.apc_static_ct"), dtype=float),
            cp_table=np.asarray(p("propeller.apc_static_cp"), dtype=float),
            ct_correction=float(p("propeller.ct_correction") if ct_correction is None else ct_correction),
            max_rpm=float(p("propeller.max_rpm")),
            blade_count=int(p("propeller.blade_count")),
        )

    @property
    def area(self) -> float:
        """Disk area [m^2]."""
        return momentum.disk_area(self.diameter)

    def ct(self, rpm: float) -> float:
        """Corrected static thrust coefficient at ``rpm`` (linear interpolation)."""
        return float(np.interp(rpm, self.rpm_table, self.ct_table)) * self.ct_correction

    def cp_apc(self, rpm: float) -> float:
        """APC (uncorrected) static power coefficient at ``rpm``."""
        return float(np.interp(rpm, self.rpm_table, self.cp_table))

    def thrust(self, rpm: float, rho: float) -> float:
        """Static thrust ``C_T rho n^2 D^4`` [N]."""
        n = rpm / 60.0
        return self.ct(rpm) * rho * n**2 * self.diameter**4

    def rpm_for_thrust(self, thrust: float, rho: float) -> float:
        """Rotor speed for a static thrust (fixed-point on the weakly varying C_T) [rpm]."""
        rpm = 15000.0
        for _ in range(30):
            n = math.sqrt(max(thrust, 0.0) / (self.ct(rpm) * rho * self.diameter**4))
            rpm_new = 60.0 * n
            if abs(rpm_new - rpm) < 1e-6:
                break
            rpm = rpm_new
        return rpm

    def thrust_max(self, rho: float) -> float:
        """Thrust at the documented RPM limit [N] (motor checked separately)."""
        return self.thrust(self.max_rpm, rho)

    def fm_apc(self, rpm: float) -> float:
        """Figure of merit implied by the APC simulation at ``rpm`` (optimistic bound)."""
        return momentum.figure_of_merit_from_coefficients(
            float(np.interp(rpm, self.rpm_table, self.ct_table)), self.cp_apc(rpm)
        )

    def torque(self, thrust: float, rho: float, fm: float) -> float:
        """Shaft torque at a static thrust, ``Q = P/omega`` with ``P = P_ideal/FM`` [N m]."""
        rpm = self.rpm_for_thrust(thrust, rho)
        power = momentum.shaft_power_hover(thrust, rho, self.area, fm)
        return power / (rpm * 2.0 * math.pi / 60.0)

    def yaw_torque_per_thrust(self, rho: float, fm: float, thrust: float) -> float:
        """Reaction torque per unit thrust ``Q/T`` [m] at the given operating point."""
        return self.torque(thrust, rho, fm) / thrust

    def blade_pass_frequency(self, rpm: float) -> float:
        """Blade-passing frequency ``B n`` [Hz]."""
        return self.blade_count * rpm / 60.0
