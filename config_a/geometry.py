"""Point-plane and anchor kinematics. No contact response or state transitions."""
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Geometry:
    point: np.ndarray
    center: np.ndarray
    guide: np.ndarray
    normal: np.ndarray
    gap: float
    offset: np.ndarray
    vn: float
    vt: np.ndarray
    anchor_robot: np.ndarray
    anchor_target: np.ndarray
    anchor_offset: np.ndarray
    anchor_rate: np.ndarray


def evaluate(case, state, s=0., q=0., u=0.):
    """s and q are metres, u = ds/dt + dq/dt. Anchor quantities use target axes."""
    r, t = state.robot, state.target
    R, T = r.rotation(), t.rotation()
    guide, n = R @ case.guide_axis, T @ case.target_normal
    p = r.position + R @ case.robot.contact + (s + q) * guide
    c = t.position + T @ case.target.contact
    gap = float(n @ (p - c))
    wr, wt = R @ r.omega, T @ t.omega

    def relative(at):
        return (np.subtract(r.velocity, t.velocity) + np.cross(wr, at - r.position)
                - np.cross(wt, at - t.position))

    v = relative(p) + u * guide
    vn = float(n @ v)
    ar = r.position + R @ case.robot.anchor
    at = t.position + T @ case.target.anchor
    return Geometry(p, c, guide, n, gap, p - c - gap*n, vn, v - vn*n,
                    ar, at, T.T @ (ar - at), T.T @ relative(ar))


def aim(case, gap, offset=(0., 0., 0.), s=0., q=0.):
    """Set robot position for a prescribed normal gap and world tangential offset."""
    from dataclasses import replace
    from .bodies import State, Snapshot
    from .scenarios import vector
    def initial(b):
        return State(b.position, b.velocity, b.quaternion, b.omega)
    g = evaluate(case, Snapshot(0., initial(case.robot), initial(case.target)), s, q)
    shift = vector(offset)
    if abs(shift @ g.normal) > 1e-12:
        raise ValueError("Offset must be tangential to target")
    pos = case.robot.position + (gap - g.gap)*g.normal + shift - g.offset
    return replace(case, robot=replace(case.robot, position=tuple(pos)))
