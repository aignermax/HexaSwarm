"""Ground effect and rotor-rotor / module-module interference.

* Ground effect, Cheeseman & Bennett (1955), ARC R&M 3021:
  ``T_IGE / T_OGE = 1 / (1 - (R / 4z)^2)`` at constant power, valid for ``z/R >~ 0.5``.
* Module re-docking above the platform: the lower rotors ingest the wake of the module
  hovering above. The wake velocity on the axis follows the ideal actuator-disk relation
  (:func:`momentum.axial_velocity_on_axis`); for the lower rotor this downward inflow acts
  like a climb velocity, so at constant shaft power its thrust drops
  (:func:`momentum.thrust_at_power_climb`). No mixing decay: an upper bound on the loss.
* Side-by-side rotors of docked modules share the plenum above the deck. Published small-
  rotor tests show changes of a few percent; here an assumed band is carried, not a model.
"""

from __future__ import annotations

import numpy as np

from . import momentum


def ground_effect_ratio(z_over_r: np.ndarray | float) -> np.ndarray:
    """Cheeseman-Bennett thrust ratio at constant power; NaN below ``z/R = 0.5``."""
    zr = np.asarray(z_over_r, dtype=float)
    ratio = 1.0 / (1.0 - (1.0 / (4.0 * zr)) ** 2)
    return np.where(zr >= 0.5, ratio, np.nan)


def ground_effect_power_ratio(z_over_r: np.ndarray | float) -> np.ndarray:
    """Power ratio at constant thrust, ``P_IGE/P_OGE = 1 - (R/4z)^2 = T_OGE/T_IGE``.

    The image-rotor model behind Cheeseman-Bennett lowers the induced velocity by the factor
    ``1 - (R/4z)^2`` at the same thrust; induced power ``T v_i`` falls by the same factor.
    """
    return 1.0 / ground_effect_ratio(z_over_r)


def upper_module_wake_loss(
    thrust_lower: float,
    thrust_upper: float,
    rho: float,
    area: float,
    radius: float,
    fm: float,
    heights: np.ndarray,
) -> dict[str, np.ndarray]:
    """Effect of a module hovering ``heights`` above a lower rotor, rotor axes aligned.

    Returns the downward inflow at the lower rotor, its thrust ratio at the shaft power it
    used in clean hover, and the power ratio needed to keep its thrust.
    """
    vh_up = momentum.induced_velocity_hover(thrust_upper, rho, area)
    v_in = momentum.axial_velocity_on_axis(vh_up, heights, radius)
    p0 = momentum.shaft_power_hover(thrust_lower, rho, area, fm)
    t_ratio = np.array([momentum.thrust_at_power_climb(p0, rho, area, v, fm) / thrust_lower for v in v_in])
    p_ratio = np.array([momentum.shaft_power_climb(thrust_lower, rho, area, v, fm) / p0 for v in v_in])
    return {"heights": np.asarray(heights, float), "inflow": v_in, "thrust_ratio": t_ratio, "power_ratio": p_ratio}

