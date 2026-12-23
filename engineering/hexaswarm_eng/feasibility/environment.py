"""Downwash, Beaufort classification and relative noise scaling.

* Fully developed ideal wake velocity ``w = 2 v_h`` and wake dynamic pressure
  ``q = rho w^2 / 2 = T/A`` (disk loading). Mixing lowers ``w`` with distance from a single
  small rotor; under a platform much wider than its height above the ground the individual
  wakes merge into one column, so ``w`` is a fair estimate of the ground outwash speed scale.
* Beaufort scale upper limits (10 m wind speed): WMO, *Manual on Codes* (WMO-No. 306) /
  *Guide to Meteorological Instruments* (WMO-No. 8), table of Beaufort numbers.
* Noise: absolute rotor noise levels need measurement or a validated aeroacoustic model
  that this repository does not have; only physically exact *relative* scalings are given:
  ``N`` equal incoherent sources add ``10 log10 N`` dB; free-field spherical spreading gives
  ``-20 log10 (r2/r1)`` dB.
"""

from __future__ import annotations

import math

import numpy as np

BEAUFORT_UPPER_MS: tuple[float, ...] = (0.2, 1.5, 3.3, 5.4, 7.9, 10.7, 13.8, 17.1, 20.7, 24.4, 28.4, 32.6)
"""Upper wind-speed limit [m/s] of Beaufort 0..11 (WMO); above 32.6 m/s is Beaufort 12."""

BEAUFORT_NAMES: tuple[str, ...] = (
    "calm", "light air", "light breeze", "gentle breeze", "moderate breeze", "fresh breeze",
    "strong breeze", "near gale", "gale", "strong gale", "storm", "violent storm", "hurricane force",
)


def beaufort(speed: float) -> int:
    """Beaufort number of a wind speed [m/s]."""
    for b, lim in enumerate(BEAUFORT_UPPER_MS):
        if speed <= lim:
            return b
    return 12


def wake_velocity_from_disk_loading(disk_loading: float, rho: float) -> float:
    """``w = 2 sqrt(DL / (2 rho))`` [m/s]."""
    return 2.0 * math.sqrt(disk_loading / (2.0 * rho))


def incoherent_sum_db(n_sources: int | np.ndarray) -> np.ndarray:
    """Level increase of ``N`` equal incoherent sources over one source [dB]."""
    return 10.0 * np.log10(np.asarray(n_sources, dtype=float))


def spreading_db(r1: float, r2: float) -> float:
    """Free-field level change from distance ``r1`` to ``r2`` [dB]."""
    return -20.0 * math.log10(r2 / r1)
