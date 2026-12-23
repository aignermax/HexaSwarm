"""Small grillage finite-element solver: plane beam network loaded out of plane.

Each node has three DOFs ``[w, theta_x, theta_y]`` (vertical displacement, rotations about
the global x and y axes). Elements:

* **Beam** (Euler-Bernoulli bending + St-Venant torsion), local axis ``e = (c, s)``.
  Local DOFs ``(w, theta_t, w')`` with ``theta_t = c theta_x + s theta_y`` (torsion) and
  ``w' = dw/dxi = s theta_x - c theta_y``. Bending matrix ``EI/L^3 [[12, 6L, -12, 6L], ...]``,
  torsion ``GJ/L [[1, -1], [-1, 1]]`` (Przemieniecki, *Theory of Matrix Structural Analysis*, ch. 5).
* **Joint spring** between two nodes (dock face): vertical stiffness ``k_w`` on ``w_b - w_a``,
  rotational stiffness ``k_f`` about the face line ``t`` (fold) and ``k_n`` about the in-plane
  face normal ``n`` (twist).

The structure flies: it has three rigid-body modes (heave, roll, pitch). Loads are
self-equilibrated (thrust balances weight), and the minimum-norm least-squares solution of
``K u = f`` removes the rigid motion; reported deflections are relative to the best-fit plane.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np
from scipy.linalg import eigh


@dataclass(frozen=True)
class Beam:
    i: int
    j: int
    ei: float
    gj: float
    group: str = ""


@dataclass(frozen=True)
class Joint:
    """Dock joint between node ``a`` and ``b``; ``normal`` is the face normal (a -> b)."""

    a: int
    b: int
    normal: tuple[float, float]
    k_w: float
    k_fold: float
    k_twist: float
    tag: tuple[int, int] = (-1, -1)


@dataclass
class Frame:
    """Grillage model."""

    xy: list[tuple[float, float]] = field(default_factory=list)
    beams: list[Beam] = field(default_factory=list)
    joints: list[Joint] = field(default_factory=list)
    mass: list[float] = field(default_factory=list)

    def add_node(self, x: float, y: float, mass: float = 0.0) -> int:
        self.xy.append((x, y))
        self.mass.append(mass)
        return len(self.xy) - 1

    @property
    def ndof(self) -> int:
        return 3 * len(self.xy)

    def stiffness(self) -> np.ndarray:
        k = np.zeros((self.ndof, self.ndof))
        for b in self.beams:
            ke, dofs = _beam_matrix(self.xy[b.i], self.xy[b.j], b.ei, b.gj, b.i, b.j)
            k[np.ix_(dofs, dofs)] += ke
        for jt in self.joints:
            ke, dofs = _joint_matrix(jt)
            k[np.ix_(dofs, dofs)] += ke
        return k


def _beam_matrix(p1: tuple[float, float], p2: tuple[float, float], ei: float, gj: float, i: int, j: int) -> tuple[np.ndarray, list[int]]:
    dx, dy = p2[0] - p1[0], p2[1] - p1[1]
    length = math.hypot(dx, dy)
    c, s = dx / length, dy / length
    el = length
    kb = ei / el**3 * np.array(
        [[12, 6 * el, -12, 6 * el], [6 * el, 4 * el**2, -6 * el, 2 * el**2], [-12, -6 * el, 12, -6 * el], [6 * el, 2 * el**2, -6 * el, 4 * el**2]]
    )
    kt = gj / el * np.array([[1.0, -1.0], [-1.0, 1.0]])
    # local order: w1, wp1, w2, wp2 (bending) ; t1, t2 (torsion)
    k_loc = np.zeros((6, 6))
    bi = [0, 2, 3, 5]  # w1, wp1, w2, wp2 in local vector [w1, t1, wp1, w2, t2, wp2]
    k_loc[np.ix_(bi, bi)] += kb
    ti = [1, 4]
    k_loc[np.ix_(ti, ti)] += kt
    t_node = np.array([[1.0, 0.0, 0.0], [0.0, c, s], [0.0, s, -c]])
    tm = np.zeros((6, 6))
    tm[:3, :3] = t_node
    tm[3:, 3:] = t_node
    return tm.T @ k_loc @ tm, [3 * i, 3 * i + 1, 3 * i + 2, 3 * j, 3 * j + 1, 3 * j + 2]


def _joint_rotation_axes(normal: tuple[float, float]) -> tuple[np.ndarray, np.ndarray]:
    nx, ny = normal
    fold_axis = np.array([-ny, nx])  # along the face line
    twist_axis = np.array([nx, ny])
    return fold_axis, twist_axis


def _joint_matrix(jt: Joint) -> tuple[np.ndarray, list[int]]:
    fold, twist = _joint_rotation_axes(jt.normal)
    # relative quantities r = B u, u = [w_a, tx_a, ty_a, w_b, tx_b, ty_b]
    bmat = np.array(
        [
            [-1, 0, 0, 1, 0, 0],
            [0, -fold[0], -fold[1], 0, fold[0], fold[1]],
            [0, -twist[0], -twist[1], 0, twist[0], twist[1]],
        ],
        dtype=float,
    )
    d = np.diag([jt.k_w, jt.k_fold, jt.k_twist])
    return bmat.T @ d @ bmat, [3 * jt.a, 3 * jt.a + 1, 3 * jt.a + 2, 3 * jt.b, 3 * jt.b + 1, 3 * jt.b + 2]


@dataclass(frozen=True)
class JointLoad:
    joint: Joint
    shear: float
    fold_moment: float
    twist_moment: float

    @property
    def moment(self) -> float:
        return math.hypot(self.fold_moment, self.twist_moment)


def solve(frame: Frame, f: np.ndarray) -> np.ndarray:
    """Displacements for self-equilibrated loads (minimum-norm solution)."""
    k = frame.stiffness()
    u, *_ = np.linalg.lstsq(k, f, rcond=1e-12)
    return u


def equilibrium_residual(frame: Frame, f: np.ndarray) -> np.ndarray:
    """Net vertical force and moments about x, y of a load vector (should be ~0)."""
    xy = np.asarray(frame.xy)
    fz = f[0::3]
    mx = f[1::3]
    my = f[2::3]
    return np.array([fz.sum(), (fz * xy[:, 1]).sum() + mx.sum(), (-fz * xy[:, 0]).sum() + my.sum()])


def joint_loads(frame: Frame, u: np.ndarray) -> list[JointLoad]:
    out = []
    for jt in frame.joints:
        fold, twist = _joint_rotation_axes(jt.normal)
        ua, ub = u[3 * jt.a : 3 * jt.a + 3], u[3 * jt.b : 3 * jt.b + 3]
        dw = ub[0] - ua[0]
        dth = ub[1:] - ua[1:]
        out.append(JointLoad(jt, jt.k_w * dw, jt.k_fold * float(dth @ fold), jt.k_twist * float(dth @ twist)))
    return out


def relative_deflection(frame: Frame, u: np.ndarray) -> np.ndarray:
    """Vertical displacement minus the least-squares plane through all nodes."""
    xy = np.asarray(frame.xy)
    w = u[0::3]
    a = np.column_stack([np.ones(len(w)), xy[:, 0], xy[:, 1]])
    coef, *_ = np.linalg.lstsq(a, w, rcond=None)
    return w - a @ coef


def natural_frequencies(frame: Frame, n_modes: int = 6) -> np.ndarray:
    """Elastic natural frequencies [Hz] with lumped translational masses (Guyan condensation
    of the massless rotations); the three rigid-body modes are dropped."""
    k = frame.stiffness()
    w_dofs = np.arange(0, frame.ndof, 3)
    r_dofs = np.setdiff1d(np.arange(frame.ndof), w_dofs)
    kww = k[np.ix_(w_dofs, w_dofs)]
    kwr = k[np.ix_(w_dofs, r_dofs)]
    krr = k[np.ix_(r_dofs, r_dofs)]
    kc = kww - kwr @ np.linalg.solve(krr, kwr.T)
    kc = 0.5 * (kc + kc.T)
    m = np.diag(np.asarray(frame.mass))
    vals = eigh(kc, m, eigvals_only=True)
    vals = np.sort(np.clip(vals, 0.0, None))
    freqs = np.sqrt(vals) / (2 * math.pi)
    return freqs[3 : 3 + n_modes]


def zero_energy_modes(k: np.ndarray, rel_tol: float = 1e-9) -> int:
    """Number of (near-)zero eigenvalues of a stiffness matrix (rigid + mechanism modes)."""
    vals = np.linalg.eigvalsh(0.5 * (k + k.T))
    return int(np.sum(vals < rel_tol * vals.max()))


@dataclass(frozen=True)
class BeamForces:
    beam: Beam
    moment: float  # max |bending moment| of the two ends [N m]
    torque: float  # |torque| [N m]
    shear: float  # |shear force| [N]


def beam_forces(frame: Frame, u: np.ndarray) -> list[BeamForces]:
    """End forces of every beam from ``k_local @ u_local``."""
    out = []
    for b in frame.beams:
        p1, p2 = frame.xy[b.i], frame.xy[b.j]
        dx, dy = p2[0] - p1[0], p2[1] - p1[1]
        length = math.hypot(dx, dy)
        c, s = dx / length, dy / length
        t_node = np.array([[1.0, 0.0, 0.0], [0.0, c, s], [0.0, s, -c]])
        ul = np.concatenate([t_node @ u[3 * b.i : 3 * b.i + 3], t_node @ u[3 * b.j : 3 * b.j + 3]])
        el = length
        kb = b.ei / el**3 * np.array(
            [[12, 6 * el, -12, 6 * el], [6 * el, 4 * el**2, -6 * el, 2 * el**2], [-12, -6 * el, 12, -6 * el], [6 * el, 2 * el**2, -6 * el, 4 * el**2]]
        )
        fb = kb @ ul[[0, 2, 3, 5]]
        torque = b.gj / el * (ul[4] - ul[1])
        out.append(BeamForces(b, float(max(abs(fb[1]), abs(fb[3]))), float(abs(torque)), float(abs(fb[0]))))
    return out
