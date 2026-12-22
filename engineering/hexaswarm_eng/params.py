"""Single loader for ``engineering/parameters/hx500.yaml``.

Every analysis module reads shared numbers through :func:`load` and the accessors here;
no module copies a number from the YAML by hand. Entries have the form
``{value: ..., unit: ..., kind: documented|assumed|derived|decision, range: [lo, hi]}``;
some grouped entries (materials, sections, reference aircraft) are plain mappings.
"""

from __future__ import annotations

import re
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path
from typing import Any

import yaml

PARAM_FILE = Path(__file__).resolve().parents[1] / "parameters" / "hx500.yaml"


@dataclass(frozen=True)
class Param:
    """One parameter with its evidence kind and uncertainty band."""

    value: Any
    unit: str
    kind: str
    lo: float | None
    hi: float | None
    source: str

    @property
    def range(self) -> tuple[float, float]:
        """Uncertainty band; a parameter without a range returns (value, value)."""
        lo = self.value if self.lo is None else self.lo
        hi = self.value if self.hi is None else self.hi
        return float(lo), float(hi)


class Params:
    """Read-only view of the parameter tree with dotted-path access."""

    def __init__(self, tree: dict[str, Any]) -> None:
        self._tree = tree

    def raw(self, path: str) -> Any:
        """Return the raw YAML node at ``path`` (``"battery.series"``)."""
        node: Any = self._tree
        for key in path.split("."):
            if not isinstance(node, dict) or key not in node:
                raise KeyError(f"parameter '{path}' not found in {PARAM_FILE.name}")
            node = node[key]
        return node

    def param(self, path: str) -> Param:
        """Return a :class:`Param` for an entry that has a ``value`` key."""
        node = self.raw(path)
        if not isinstance(node, dict) or "value" not in node:
            raise KeyError(f"parameter '{path}' has no 'value'")
        rng = node.get("range")
        lo, hi = (rng if rng is not None else (None, None))
        return Param(
            value=node["value"],
            unit=str(node.get("unit", "")),
            kind=str(node.get("kind", "")),
            lo=lo,
            hi=hi,
            source=str(node.get("source", node.get("note", ""))),
        )

    def __call__(self, path: str) -> Any:
        """Shorthand for ``param(path).value``."""
        return self.param(path).value

    def range(self, path: str) -> tuple[float, float]:
        """Uncertainty band of ``path``."""
        return self.param(path).range

    def material(self, name: str) -> dict[str, Any]:
        """Material property mapping (``materials.<name>``)."""
        return dict(self.raw(f"materials.{name}"))


_NUMBER = re.compile(r"^[-+]?(\d+\.?\d*|\.\d+)([eE][-+]?\d+)?$")


def _coerce(node: Any) -> Any:
    """Turn numeric strings into floats.

    PyYAML follows YAML 1.1, which reads ``2.0e5`` (exponent without sign) as a string.
    """
    if isinstance(node, dict):
        return {k: _coerce(v) for k, v in node.items()}
    if isinstance(node, list):
        return [_coerce(v) for v in node]
    if isinstance(node, str) and _NUMBER.match(node.strip()):
        return float(node)
    return node


@lru_cache(maxsize=1)
def load(path: str | None = None) -> Params:
    """Load and cache the parameter file."""
    file = Path(path) if path else PARAM_FILE
    with file.open(encoding="utf-8") as fh:
        return Params(_coerce(yaml.safe_load(fh)))
