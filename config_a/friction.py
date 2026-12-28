"""Spatial interface. History is stored in target axes (objective transport)."""
from dataclasses import dataclass
from math import isfinite, sqrt
from typing import NamedTuple

import numpy as np

from .series import rate, stroke_rate


@dataclass(frozen=True)
class Friction:
    tangent_stiffness: float
    tangent_damping: float
    friction: float
    tangent_decay: float

    def __post_init__(self):
        vals = (self.tangent_stiffness,self.tangent_damping,self.tangent_decay)
        if not all(isfinite(x) and x>0 for x in vals) or not 0<=self.friction<float("inf"):
            raise ValueError("Invalid tangential material")


def norm(v):
    return sqrt(v@v)


def cross(a,b):
    return np.array((a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]))


class Branch(NamedTuple):
    u: float
    vn: float
    vt: np.ndarray
    pressure: float  # N_plus, (2-21)
    normal: float    # F_n, (2-20)
    friction: np.ndarray
    contact: np.ndarray  # F_Rc
    axial: float
    stroke: tuple
    pad: tuple
    slip: np.ndarray
    elastic_rate: np.ndarray
    regime: str
    margin: float
    residual: float
    tangent_loss: float
    slip_loss: float
    decay_loss: float


def solve(g,b,m,f,xi,bonded,valve,weight):
    """Equations (2-19)–(2-35), (3-2). weight is lambda, w=1-lambda.

    g excludes internal rates. xi is in world axes. Branch returns F_n,
    N_plus and F_f separately. Its three tangential losses already include w.
    """
    s,q,locked=b
    if not (0<=q<=m.max_pad and locked==(q==m.max_pad) and s<=m.max_stroke and
            (bonded or s>=0) and 0<=valve<=1 and 0<=weight<=1):
        raise ValueError("Illegal internal state")
    n=g.normal
    a_n=float(n@g.guide)
    a_t=g.guide-a_n*n
    w=1-weight
    xi=xi-n*(xi@n)
    F_tr_zero=-f.tangent_stiffness*xi-f.tangent_damping*g.vt
    slope=-f.tangent_damping*a_t
    delta_pow=max(-g.gap,0.)**1.5
    epsilon_pow=max(g.gap,0.)**1.5 if bonded else 0.
    F_se=m.buffer_stiffness*s
    F_qe=m.pad_stiffness*q**1.35
    eta_q=m.pad_base+m.pad_damping*q**1.35
    # All directional mobilities are <= 1. This conservative sufficient
    # bound certifies monotonicity before using a single bracket.
    # C_n = normal_damping * delta_pow. Keep multiplication order.
    bound=(1/m.buffer_damping+(0. if locked else 1/eta_q))*m.normal_damping*delta_pow*abs(a_n)
    if bound*max(w*f.friction*norm(a_t)-abs(a_n),0.)>=1:
        raise ArithmeticError("Uncertified spatial branch: check angle and load")
    def trial(u,full=False):
        vn=g.vn+a_n*u
        N_plus=delta_pow*(m.normal_stiffness+m.normal_damping*max(0.,-vn))
        F_n=N_plus-epsilon_pow*(m.normal_stiffness+m.normal_damping*vn)
        cap=f.friction*N_plus
        F_tr=F_tr_zero+slope*u
        mag=norm(F_tr)
        F_t=F_tr if mag<=cap else F_tr*(cap/mag)
        Q=a_n*F_n+w*float(a_t@F_t)
        a=stroke_rate(m,s,Q-F_se,valve)
        p=rate(q,m.max_pad,Q-F_qe,eta_q,locked)
        residual=u-a.speed-p.speed
        if not full:
            return residual
        if abs(residual)>1e-10:
            raise ArithmeticError(f"Series residual {residual} m/s")
        vt=g.vt+a_t*u
        active=N_plus>0 and w>0
        slip=(F_t-F_tr)/f.tangent_damping if active else np.zeros(3)
        ve=vt-slip if active else -xi/f.tangent_decay
        regime=("stick" if mag<=cap else "slip") if active else "off"
        F_f=w*F_t
        return Branch(u,vn,vt,N_plus,F_n,F_f,F_n*n+F_f,Q,a,p,slip,ve,regime,cap-mag,residual,
                      w*f.tangent_damping*(ve@ve) if active else 0.,
                      w*cap*norm(slip),0. if active else w*f.tangent_stiffness*(xi@xi)/f.tangent_decay)

    # The friction cap can move with u. Bracket both signs and use a
    # safeguarded secant, falling back to bisection a_t a branch kink.
    r0=trial(0.)
    if abs(r0)<1e-14:
        return trial(0.,True)
    if not (delta_pow or epsilon_pow):
        return trial(-r0,True)
    x0,x1=0.,-r0
    for _ in range(40):
        r1=trial(x1)
        if r0*r1<=0:
            break
        x1*=2
    else:
        raise ArithmeticError("No bracket for internal rates")
    for i in range(64):
        if abs(r1)<1e-13:
            return trial(x1,True)
        u=x0-r0*(x1-x0)/(r1-r0) if i<6 else (x0+x1)/2
        r=trial(u)
        if abs(r)<1e-13:
            return trial(u,True)
        if r*r0>0:
            x0,r0=u,r
        else:
            x1,r1=u,r
    raise ArithmeticError("Spatial series solve did not converge")
