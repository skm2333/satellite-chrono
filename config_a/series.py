"""Massless pad and guide. All public evaluations are side-effect free."""
from dataclasses import dataclass, asdict
from math import isfinite
from typing import NamedTuple

from .interface import normal


@dataclass(frozen=True)
class Material:
    normal_stiffness: float
    normal_damping: float
    pad_stiffness: float
    pad_base: float
    pad_damping: float
    max_pad: float
    buffer_stiffness: float
    buffer_damping: float
    max_stroke: float

    def __post_init__(self):
        for key, value in asdict(self).items():
            allow_zero = key in ("normal_damping", "buffer_stiffness", "pad_damping")
            if not isfinite(value) or value < 0 or (value == 0 and not allow_zero):
                raise ValueError(key)


class Buffer(NamedTuple):
    s: float = 0.
    q: float = 0.
    locked: bool = False


class Rate(NamedTuple):
    speed: float
    drive: float
    viscosity: float
    reaction: float

    @property
    def loss(self):
        return self.drive*self.speed


def rate(x, upper, drive, viscosity, fixed=False):
    """(2-27)–(2-32) with B=0. At an active stop no dashpot work is done."""
    distance = upper-x if drive > 0 else x
    if fixed or distance == 0 or drive == 0:
        return Rate(0., drive, viscosity, drive)
    return Rate((distance/upper)**(2/3)*drive/viscosity, drive, viscosity, 0.)


class Solution(NamedTuple):
    force: float
    axial: float
    vn: float
    stroke: Rate
    pad: Rate
    residual: float


def stroke_rate(m, s, drive, valve):
    if drive < 0 and valve > 0:
        fraction = max(s, 0.)/m.max_stroke
        mobility = valve+(1-valve)*fraction**(2/3)
        return Rate(mobility*drive/m.buffer_damping, drive, m.buffer_damping, 0.)
    return rate(max(s, 0.), m.max_stroke, drive, m.buffer_damping)


def solve(m, b, gap, rigid_vn, projection=1., *, bonded=False, valve=0., secant=False):
    """Solve r(u)=0 (2-35), projection=a_n in the frictionless branch. rigid_vn excludes s' + q'."""
    s, q, locked = b
    if not ((s >= 0 or bonded) and s <= m.max_stroke and
            0 <= valve <= int(bonded) and 0 <= q <= m.max_pad and
            locked == (q == m.max_pad) and abs(projection) <= 1+1e-12):
        raise ValueError(f"Invalid internal state or projection: {b}")
    F_se = m.buffer_stiffness*s
    F_qe = m.pad_stiffness*q**1.35
    eta_q = m.pad_base+m.pad_damping*q**1.35

    def trial(u):
        vn = rigid_vn+projection*u
        F_n = normal(gap, vn, m, bonded)
        Q = projection*F_n
        a = stroke_rate(m, s, Q-F_se, valve)
        d = rate(q, m.max_pad, Q-F_qe, eta_q, locked)
        return Solution(F_n, Q, vn, a, d, u-a.speed-d.speed)

    # The RHS is nonincreasing in u: dQ/du <= 0 for either sign of projection.
    # Consequently 0 and RHS(0) always bracket the unique root.
    zero = trial(0.)
    bound = -zero.residual
    end = trial(bound)
    if abs(end.residual) <= 1e-14:
        return end
    # A single affine segment is common once the pad has locked.
    # Accept its secant only after checking the complete constitutive law.
    if bonded or secant:
        candidate = trial(bound*bound/(end.residual+bound))
        if abs(candidate.residual) <= 1e-13:
            return candidate
    lo, hi = sorted((0., bound))
    for _ in range(64):
        u = .5*(lo+hi)
        ans = trial(u)
        if abs(ans.residual) <= 1e-13:
            return ans
        if ans.residual > 0:
            hi = u
        else:
            lo = u
    raise ArithmeticError(f"Series solve failed at gap={gap} m, residual={ans.residual}")


def stored(m, b):
    return .5*m.buffer_stiffness*b.s**2 + m.pad_stiffness*b.q**2.35/2.35
