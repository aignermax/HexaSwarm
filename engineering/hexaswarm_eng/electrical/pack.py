"""Battery pack model: ``S`` series x ``P`` parallel Molicel P45B cells, Rint model.

Cell terminal voltage ``V = OCV(SOC) - I R_cell`` (Thevenin model without RC branch;
Plett, *Battery Management Systems* vol. 1, ch. 2). At a constant pack power demand
``P_pack = S P V I_cell`` the cell current solves ``R I^2 - OCV I + P_cell = 0``:

``I = (OCV - sqrt(OCV^2 - 4 R P_cell)) / (2 R)``

The discriminant becoming negative means the pack cannot deliver the power (voltage
collapse); this is reported, not hidden.

Energy accounting (REQ-ELEC-003):
``E_usable = E_nominal x usable_fraction``; ``E_reserve = reserve_fraction x E_usable``;
mission energy ``= E_usable - E_reserve``.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from ..params import Params


@dataclass(frozen=True)
class Pack:
    """Series/parallel pack of identical cells."""

    series: int
    parallel: int
    cell_capacity_ah: float
    cell_energy_wh: float
    cell_resistance: float
    cell_current_cont: float
    v_max: float
    v_empty: float
    usable_fraction: float
    reserve_fraction: float
    soc_points: np.ndarray
    ocv_points: np.ndarray

    @classmethod
    def from_params(cls, p: Params, parallel: int | None = None, cell_resistance: float | None = None) -> "Pack":
        return cls(
            series=int(p("battery.series")),
            parallel=int(p("battery.parallel") if parallel is None else parallel),
            cell_capacity_ah=float(p("battery.cell_capacity")),
            cell_energy_wh=float(p("battery_model.cell_energy_nominal")),
            cell_resistance=float(p("battery_model.cell_internal_resistance") if cell_resistance is None else cell_resistance),
            cell_current_cont=float(p("battery.cell_current_continuous")),
            v_max=float(p("battery_model.cell_voltage_max")),
            v_empty=float(p("battery_model.cell_voltage_empty_operational")),
            usable_fraction=float(p("battery.usable_fraction")),
            reserve_fraction=float(p("battery.reserve_fraction")),
            soc_points=np.asarray(p("battery_model.ocv_soc_points"), float),
            ocv_points=np.asarray(p("battery_model.ocv_voltage_points"), float),
        )

    @property
    def cells(self) -> int:
        return self.series * self.parallel

    @property
    def capacity_ah(self) -> float:
        return self.parallel * self.cell_capacity_ah

    @property
    def energy_wh(self) -> float:
        return self.cells * self.cell_energy_wh

    @property
    def usable_wh(self) -> float:
        return self.energy_wh * self.usable_fraction

    @property
    def reserve_wh(self) -> float:
        return self.usable_wh * self.reserve_fraction

    @property
    def mission_wh(self) -> float:
        return self.usable_wh - self.reserve_wh

    @property
    def resistance(self) -> float:
        """Pack DC resistance ``S R / P`` [ohm]."""
        return self.series * self.cell_resistance / self.parallel

    @property
    def current_limit(self) -> float:
        """Continuous current rating ``P x I_cell,cont`` [A] (REQ-ELEC-004)."""
        return self.parallel * self.cell_current_cont

    def ocv_cell(self, soc: float) -> float:
        return float(np.interp(soc, self.soc_points, self.ocv_points))

    def cell_current(self, pack_power: float, soc: float) -> float:
        """Cell current at a pack power demand; NaN if the pack cannot deliver it."""
        p_cell = pack_power / self.cells
        ocv = self.ocv_cell(soc)
        disc = ocv**2 - 4.0 * self.cell_resistance * p_cell
        if disc < 0.0:
            return math.nan
        return (ocv - math.sqrt(disc)) / (2.0 * self.cell_resistance)

    def terminal_voltage(self, pack_power: float, soc: float) -> float:
        i = self.cell_current(pack_power, soc)
        return self.series * (self.ocv_cell(soc) - i * self.cell_resistance)

    def pack_current(self, pack_power: float, soc: float) -> float:
        return self.parallel * self.cell_current(pack_power, soc)


@dataclass(frozen=True)
class DischargeResult:
    """Constant-power discharge to the mission limit (reserve) or voltage cut-off."""

    time_s: float
    energy_from_cells_wh: float
    loss_wh: float
    end_reason: str
    t: np.ndarray
    soc: np.ndarray
    voltage: np.ndarray
    current: np.ndarray


def discharge_constant_power(pack: Pack, pack_power: float, dt: float = 1.0, soc0: float = 1.0) -> DischargeResult:
    """Integrate a constant-power discharge until the energy drawn from the cells reaches
    the mission energy (the reserve stays in the pack) or the loaded cell voltage falls
    below the operational empty voltage.

    SOC is charge-based: ``dSOC/dt = -I_cell / (3600 C_cell)``. The chemical energy drawn
    is ``OCV I dt`` per cell; ``I^2 R dt`` of it is lost as heat.
    """
    soc, t, e_cells, e_loss = soc0, 0.0, 0.0, 0.0
    ts, socs, vs, cs = [], [], [], []
    reason = "mission energy"
    limit_wh = pack.mission_wh
    while True:
        i = pack.cell_current(pack_power, soc)
        if math.isnan(i):
            reason = "voltage collapse"
            break
        v_cell = pack.ocv_cell(soc) - i * pack.cell_resistance
        if v_cell < pack.v_empty:
            reason = "voltage cut-off"
            break
        ts.append(t), socs.append(soc), vs.append(pack.series * v_cell), cs.append(i * pack.parallel)
        de = pack.cells * pack.ocv_cell(soc) * i * dt / 3600.0
        if e_cells + de > limit_wh:
            frac = (limit_wh - e_cells) / de
            t += frac * dt
            e_loss += frac * pack.cells * i**2 * pack.cell_resistance * dt / 3600.0
            e_cells = limit_wh
            break
        e_cells += de
        e_loss += pack.cells * i**2 * pack.cell_resistance * dt / 3600.0
        soc -= i * dt / (3600.0 * pack.cell_capacity_ah)
        t += dt
    return DischargeResult(t, e_cells, e_loss, reason, np.array(ts), np.array(socs), np.array(vs), np.array(cs))
