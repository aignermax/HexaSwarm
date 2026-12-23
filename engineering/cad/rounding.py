"""One rounding rule for every committed CAD output (engineering/generated, bom.csv).

CI rebuilds these files on Linux and compares them with the committed ones
(check_generated.py). OpenCascade volumes differ between platforms in the last digits, so
every value is rounded to a fixed quantum, far coarser than that noise, and -0.0 becomes 0.0.
check_generated.py then accepts a difference of one quantum (a value that sat on a rounding
boundary) and nothing more.
"""
from __future__ import annotations

from decimal import ROUND_HALF_EVEN, Decimal


def q(x: float, quantum: float) -> float:
    """x rounded to a multiple of quantum (a power of ten), without a negative zero."""
    step = Decimal(repr(quantum))
    v = float(Decimal(repr(float(x))).quantize(step, rounding=ROUND_HALF_EVEN))
    return 0.0 if v == 0.0 else v


def canonical(obj):
    """Copy of a JSON-like structure with every -0.0 replaced by 0.0."""
    if isinstance(obj, dict):
        return {k: canonical(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [canonical(v) for v in obj]
    if isinstance(obj, float) and obj == 0.0:
        return 0.0
    return obj
