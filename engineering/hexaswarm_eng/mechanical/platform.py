"""Docked-platform model: hexagonal modules as grillages joined by compliant dock springs.

Per module: one centre node, six rotor nodes (vertex directions, radius ``r_rotor``) and six
face nodes (face mid-points). Beams: centre-rotor arms, rotor-face rim segments. The deck
grating is not counted as stiffness (conservative). Neighbouring face nodes are joined by a
:class:`fe.Joint` with the dock stiffness of ``hx500.yaml``.

Thrust allocation strategies (what the platform controller does with 6 N rotors):

* ``rigid``: rotor thrusts ``T_i = a + b x_i + c y_i`` over all working rotors, the
  minimum-norm deviation from uniform thrust that balances weight and moments. The
  controller treats the platform as one rigid body; the structure redistributes local loads.
* ``local``: each module's rotors carry the module's own weight plus the wheel loads standing
  on it, balanced about the module centre. Joint loads then vanish up to the offset of the
  load inside the module; this needs wheel-load sensing and thrust headroom per module.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from ..module import ModuleLayout, module_mass_budget
from ..params import Params
from . import fe

AXIAL_NEIGHBOURS = [(1, 0), (0, 1), (-1, 1), (-1, 0), (0, -1), (1, -1)]


def hex_cells(rings: int) -> list[tuple[int, int]]:
    """Axial coordinates of a hexagonal patch with ``rings`` rings (1 + 3r(r+1) cells)."""
    cells = []
    for q in range(-rings, rings + 1):
        for r in range(-rings, rings + 1):
            if abs(q + r) <= rings:
                cells.append((q, r))
    return cells


def cell_centre(q: int, r: int, pitch: float) -> tuple[float, float]:
    """Centre of axial cell (q, r) for flat-sided modules with faces at 0, 60, ... deg.

    Neighbour (1, 0) lies along +x at distance ``pitch`` (= flat-to-flat + dock gap).
    """
    x = pitch * (q + r / 2.0)
    y = pitch * (math.sqrt(3) / 2.0) * r
    return x, y


def tube_bending(e: float, g: float, width: float, height: float, wall: float) -> tuple[float, float]:
    """EI about the horizontal axis and GJ (Bredt) of a thin rectangular tube."""
    b, h, t = width, height, wall
    i = (b * h**3 - (b - 2 * t) * (h - 2 * t) ** 3) / 12.0
    am = (b - t) * (h - t)
    j = 4 * am**2 * t / (2 * (b - t) + 2 * (h - t))
    return e * i, g * j


@dataclass
class Platform:
    """Assembled platform with node bookkeeping."""

    frame: fe.Frame
    cells: list[tuple[int, int]]
    centres: list[tuple[float, float]]
    centre_node: list[int]
    rotor_nodes: list[list[int]]
    face_nodes: list[list[int]]
    module_mass: float
    apothem: float
    gap: float = 0.0

    def module_of_point(self, x: float, y: float, gap: float = 0.0) -> int | None:
        """Index of the module whose hexagon (grown by half the dock gap, so a wheel on the
        gap belongs to the nearer module) contains (x, y), else None."""
        best, best_d = None, math.inf
        for k, (cx, cy) in enumerate(self.centres):
            dx, dy = x - cx, y - cy
            d = max(dx * math.cos(math.radians(60 * f)) + dy * math.sin(math.radians(60 * f)) for f in range(6))
            if d <= self.apothem + gap / 2 + 1e-12 and d < best_d:
                best, best_d = k, d
        return best

    def module_nodes(self, k: int) -> list[int]:
        return [self.centre_node[k], *self.rotor_nodes[k], *self.face_nodes[k]]

    def all_rotor_nodes(self) -> list[int]:
        return [n for rn in self.rotor_nodes for n in rn]


def build_platform(p: Params, rings: int = 1, scale: float = 1.0, joint_scale: tuple[float, float] = (1.0, 1.0),
                   cells: list[tuple[int, int]] | None = None, k_rot: float | None = None) -> Platform:
    """Assemble a hexagonal platform from HX-500 modules.

    ``scale`` multiplies all lengths (geometric similarity); section EI/GJ scale with
    ``scale^4``, masses with ``scale^3``. ``joint_scale`` multiplies (translational,
    rotational) joint stiffness, for full-scale studies.
    """
    lay = ModuleLayout.from_params(p)
    mat = p.material(p("structure.frame_material"))
    arm, rim = p.raw("structure.arm_section"), p.raw("structure.rim_section")
    ei_arm, gj_arm = tube_bending(mat["youngs_modulus"], mat["shear_modulus"], arm["width"], arm["height"], arm["wall"])
    ei_rim, gj_rim = tube_bending(mat["youngs_modulus"], mat["shear_modulus"], rim["width"], rim["height"], rim["wall"])
    s4, s3 = scale**4, scale**3
    k_w = float(p("docking.stiffness_translational")) * joint_scale[0]
    k_r = (float(p("docking.stiffness_rotational")) if k_rot is None else k_rot) * joint_scale[1]
    budget = module_mass_budget(p)
    m_mod = budget.total * s3
    # lumped masses: centre = battery + electronics + guard + fasteners + skin; rotor nodes =
    # motors, props, ducts, grating, half arms; face nodes = docks + rim.
    m_centre = (budget.group("battery") + budget.group("electronics") + budget.get("structure.guard")
                + budget.get("structure.fasteners") + budget.get("structure.deck_skin") + 0.5 * budget.get("structure.arms")) * s3
    m_rotor = (budget.group("propulsion") + budget.get("structure.ducts") + budget.get("structure.deck_grating")
               + 0.5 * budget.get("structure.arms")) * s3 / 6.0
    m_face = (budget.group("docking") + budget.get("structure.rim")) * s3 / 6.0

    pitch = (lay.flat_to_flat + float(p("geometry.dock_gap"))) * scale
    cells = cells if cells is not None else hex_cells(rings)
    fr = fe.Frame()
    centres, cn, rn, fn = [], [], [], []
    for q, r in cells:
        cx, cy = cell_centre(q, r, pitch)
        centres.append((cx, cy))
        c = fr.add_node(cx, cy, m_centre)
        rots = [fr.add_node(cx + scale * x, cy + scale * y, m_rotor) for x, y in lay.rotor_points()]
        faces = [fr.add_node(cx + scale * x, cy + scale * y, m_face) for x, y in lay.face_points()]
        for k in range(6):
            fr.beams.append(fe.Beam(c, rots[k], ei_arm * s4, gj_arm * s4, "arm"))
            # rotor k sits at 30 + 60k deg, between faces k and k+1
            fr.beams.append(fe.Beam(rots[k], faces[k], ei_rim * s4, gj_rim * s4, "rim"))
            fr.beams.append(fe.Beam(rots[k], faces[(k + 1) % 6], ei_rim * s4, gj_rim * s4, "rim"))
        cn.append(c), rn.append(rots), fn.append(faces)
    index = {cell: k for k, cell in enumerate(cells)}
    for k, (q, r) in enumerate(cells):
        for face, (dq, dr) in enumerate(AXIAL_NEIGHBOURS[:3]):
            nb = index.get((q + dq, r + dr))
            if nb is None:
                continue
            normal = (math.cos(math.radians(60 * face)), math.sin(math.radians(60 * face)))
            fr.joints.append(fe.Joint(fn[k][face], fn[nb][face + 3], normal, k_w, k_r, k_r, (k, nb)))
    return Platform(fr, cells, centres, cn, rn, fn, m_mod, lay.apothem * scale, pitch - lay.flat_to_flat * scale)


@dataclass(frozen=True)
class Wheel:
    x: float
    y: float
    force: float  # downward [N]


def vehicle_wheels(x: float, y: float, wheelbase: float, track: float, mass: float, g: float, factor: float = 1.0) -> list[Wheel]:
    """Four equal wheel loads of a vehicle centred at (x, y), heading +x."""
    f = mass * g * factor / 4.0
    return [Wheel(x + sx * wheelbase / 2, y + sy * track / 2, f) for sx in (-1, 1) for sy in (-1, 1)]


def _distribute(frame: fe.Frame, nodes: list[int], x: float, y: float, force: float) -> np.ndarray:
    """Minimum-norm nodal weights that reproduce a point force and its moments."""
    xy = np.asarray([frame.xy[n] for n in nodes])
    a = np.vstack([np.ones(len(nodes)), xy[:, 0], xy[:, 1]])
    w, *_ = np.linalg.lstsq(a, np.array([1.0, x, y]), rcond=None)
    return w * force


def gravity_and_wheels(pl: Platform, wheels: list[Wheel], g: float) -> np.ndarray:
    """Downward nodal loads (as negative w-forces): structure weight plus wheel loads."""
    f = np.zeros(pl.frame.ndof)
    f[0::3] -= np.asarray(pl.frame.mass) * g
    for wh in wheels:
        k = pl.module_of_point(wh.x, wh.y, pl.gap)
        if k is None:
            raise ValueError(f"wheel at ({wh.x:.3f}, {wh.y:.3f}) is not on the platform")
        nodes = pl.module_nodes(k)
        f[np.asarray(nodes) * 3] -= _distribute(pl.frame, nodes, wh.x, wh.y, wh.force)
    return f


def allocate_rigid(pl: Platform, f_down: np.ndarray, failed_modules: set[int] | None = None,
                   thrust_scale: dict[int, float] | None = None) -> np.ndarray:
    """Rotor thrusts ``a + b x + c y`` (weighted by ``thrust_scale``) balancing the loads."""
    failed = failed_modules or set()
    scale = thrust_scale or {}
    rows, nodes = [], []
    for k, rotors in enumerate(pl.rotor_nodes):
        if k in failed:
            continue
        for n in rotors:
            nodes.append(n)
            rows.append(scale.get(k, 1.0))
    wts = np.asarray(rows)
    xy = np.asarray([pl.frame.xy[n] for n in nodes])
    res = fe.equilibrium_residual(pl.frame, f_down)
    # thrust t_i = wts_i (a + b x_i + c y_i); require sum t = -Fz, sum t y = -Mx, sum -t x = -My
    basis = np.column_stack([wts, wts * xy[:, 0], wts * xy[:, 1]])
    a_mat = np.vstack([basis.sum(0), (basis * xy[:, 1:2]).sum(0), -(basis * xy[:, 0:1]).sum(0)])
    coef = np.linalg.solve(a_mat, -res)
    t = basis @ coef
    out = np.zeros(pl.frame.ndof)
    out[np.asarray(nodes) * 3] = t
    return out


def allocate_local(pl: Platform, f_down: np.ndarray) -> np.ndarray:
    """Each module balances its own nodal loads with its six rotors."""
    out = np.zeros(pl.frame.ndof)
    for k in range(len(pl.cells)):
        nodes = pl.module_nodes(k)
        sub = np.zeros(pl.frame.ndof)
        sub[np.asarray(nodes) * 3] = f_down[np.asarray(nodes) * 3]
        res = fe.equilibrium_residual(pl.frame, sub)
        rot = pl.rotor_nodes[k]
        xy = np.asarray([pl.frame.xy[n] for n in rot])
        basis = np.column_stack([np.ones(6), xy[:, 0], xy[:, 1]])
        a_mat = np.vstack([basis.sum(0), (basis * xy[:, 1:2]).sum(0), -(basis * xy[:, 0:1]).sum(0)])
        coef = np.linalg.solve(a_mat, -res)
        out[np.asarray(rot) * 3] += basis @ coef
    return out


@dataclass(frozen=True)
class CaseResult:
    max_shear: float
    max_moment: float
    max_deflection: float
    max_rotor_thrust: float
    min_rotor_thrust: float
    worst_joint: tuple[int, int]
    residual: float


def run_case(pl: Platform, wheels: list[Wheel], g: float, strategy: str = "rigid",
             failed_modules: set[int] | None = None, failed_joints: set[tuple[int, int]] | None = None,
             thrust_scale: dict[int, float] | None = None) -> tuple[CaseResult, list[fe.JointLoad]]:
    """Solve one static load case."""
    frame = pl.frame
    if failed_joints:
        frame = fe.Frame(frame.xy, frame.beams, [j for j in frame.joints if j.tag not in failed_joints], frame.mass)
    f_down = gravity_and_wheels(pl, wheels, g)
    if strategy == "local" and not failed_modules:
        thrust = allocate_local(pl, f_down)
    else:
        thrust = allocate_rigid(pl, f_down, failed_modules, thrust_scale)
    f = f_down + thrust
    res = float(np.abs(fe.equilibrium_residual(frame, f)).max())
    u = fe.solve(frame, f)
    jl = fe.joint_loads(frame, u)
    w_rel = fe.relative_deflection(frame, u)
    rot_t = thrust[np.asarray(pl.all_rotor_nodes()) * 3]
    worst = max(jl, key=lambda j: abs(j.shear)) if jl else None
    return CaseResult(
        max_shear=max((abs(j.shear) for j in jl), default=0.0),
        max_moment=max((j.moment for j in jl), default=0.0),
        max_deflection=float(np.abs(w_rel).max()),
        max_rotor_thrust=float(rot_t.max()),
        min_rotor_thrust=float(rot_t.min()),
        worst_joint=worst.joint.tag if worst else (-1, -1),
        residual=res,
    ), jl


def moving_vehicle_sweep(pl: Platform, wheelbase: float, track: float, mass: float, g: float, factor: float,
                         strategy: str, xs: np.ndarray, y: float = 0.0, **kw: object) -> list[CaseResult]:
    """Static cases along a straight drive line (quasi-static moving load)."""
    out = []
    for x in xs:
        wh = vehicle_wheels(float(x), y, wheelbase, track, mass, g, factor)
        out.append(run_case(pl, wh, g, strategy, **kw)[0])  # type: ignore[arg-type]
    return out
