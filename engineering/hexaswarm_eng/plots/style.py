"""Shared matplotlib style for report figures (light surface, fixed categorical order)."""

from __future__ import annotations

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

SERIES = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647"]
TEXT = "#191919"
TEXT_2 = "#666666"
GRID = "#e5e5e5"
LIMIT = "#191919"

FIG_DIR = Path(__file__).resolve().parents[3] / "documentation" / "figures"


def apply() -> None:
    plt.rcParams.update(
        {
            "figure.dpi": 110,
            "savefig.dpi": 140,
            "font.size": 10,
            "axes.titlesize": 11,
            "axes.labelsize": 10,
            "axes.edgecolor": TEXT_2,
            "axes.labelcolor": TEXT,
            "axes.grid": True,
            "grid.color": GRID,
            "grid.linewidth": 0.8,
            "axes.spines.top": False,
            "axes.spines.right": False,
            "xtick.color": TEXT_2,
            "ytick.color": TEXT_2,
            "lines.linewidth": 2.0,
            "legend.frameon": False,
            "axes.prop_cycle": matplotlib.cycler(color=SERIES),
        }
    )


def figure(w: float = 7.0, h: float = 4.2, **kw: object):  # type: ignore[no-untyped-def]
    apply()
    return plt.subplots(figsize=(w, h), **kw)  # type: ignore[arg-type]


def save(fig, name: str, label: str = "calculated", top: float = 1.0) -> str:  # type: ignore[no-untyped-def]
    """Save as PNG with an evidence-label footnote; return the repo-relative path."""
    FIG_DIR.mkdir(parents=True, exist_ok=True)
    fig.text(0.995, 0.005, f"{label} - HexaSwarm engineering/generate.py", ha="right", va="bottom", fontsize=7, color=TEXT_2)
    fig.tight_layout(rect=(0, 0.03, 1, top))
    path = FIG_DIR / f"{name}.png"
    fig.savefig(path)
    plt.close(fig)
    return f"documentation/figures/{name}.png"
