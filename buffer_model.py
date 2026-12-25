"""Chrono stage 3: four free-space bodies, two prismatic links and two TSDAs."""

from dataclasses import dataclass
from math import pi

import pychrono as ch

from cases import V, body, system, material, ROBOT_INERTIA, TARGET_INERTIA, RADIUS
from geometry import (
    M_R, M_T, R_X0, T_FACE, PLATE, Part, robot_hull, target_hull, contact_foot, attach,
)

Q_MAX, S_MAX = 0.005, 0.05
KQ, EXP, ETA0, CQ = 120.0, 1.35, 5.0, 30.0
KS, CS = 100.0, 20.0
RESTITUTION = 0.9901517152786256  # stage 2, frozen
SLIDE_X = -0.060
MOUNT_X = -0.150
END_TOL = 1e-11


@dataclass(frozen=True)
class Config:
    key: str
    speed: float
    limit: float = S_MAX
    floor: float = 0.025
    mass_scale: float = 1.0
    lock_pad: bool = True

    def __post_init__(self):
        if not (
            0 < self.limit <= S_MAX
            and 0 < self.floor <= 1
            and 0 < self.mass_scale <= 3
            and self.speed >= 0
        ):
            raise ValueError("Invalid stroke, mobility floor, component mass or speed")


def mass_properties(cfg, moving_masses=None):
    """Match initial total mass, COM and inertia in the uncompressed configuration."""
    ms, mh = moving_masses if moving_masses is not None else (0.2 * cfg.mass_scale, 0.1 * cfg.mass_scale)
    if not (ms > 0 and mh > 0 and ms + mh < M_R):
        raise ValueError("Each physical body must have positive mass")
    mr = M_R - ms - mh
    xr = -ms * SLIDE_X / mr
    # Cylinder along X (r=40 mm, length 16 mm) and 50 mm solid sphere.
    js = (ms * 0.04**2 / 2,) + (ms * (3 * 0.04**2 + 0.016**2) / 12,) * 2
    jh = (0.4 * mh * RADIUS**2,) * 3
    shift = ms * SLIDE_X**2 + mr * xr**2
    jr = tuple(ROBOT_INERTIA[i] - js[i] - jh[i] - (shift if i else 0) for i in range(3))
    if min(jr) <= 0 or max(jr) * 2 >= sum(jr):
        raise ValueError("Unphysical base inertia")
    return ((mr, xr, jr), (ms, SLIDE_X, js), (mh, 0.0, jh))


def elastic(x, pad):
    return KQ * max(x, 0.0) ** EXP if pad else KS * x


def viscosity(x, v, pad, cfg):
    """Positive compression; regularize the mobility, not the hard travel limit."""
    top = Q_MAX if pad else cfg.limit
    fraction = min(1.0, max(0.0, x / top))
    remaining = 1.0 - fraction if v >= 0 else fraction
    mobility = max(cfg.floor, remaining ** (2.0 / 3.0))
    eta = ETA0 + CQ * max(x, 0.0) ** EXP if pad else CS
    return eta / mobility


class BufferLaw(ch.ForceFunctor):
    def __init__(self, pad, cfg):
        super().__init__()
        self.pad, self.cfg = pad, cfg

    def evaluate(self, time, rest_length, length, vel, link):
        # A compressing TSDA shortens. No irreversible state changes in callbacks.
        x, v = rest_length - length, -vel
        return elastic(x, self.pad) + viscosity(x, v, self.pad, self.cfg) * v


def add_stage(sim, left, right, travel, anchor_offset, pad, cfg):
    guide = ch.ChLinkLockPrismatic()
    guide.Initialize(left, right, ch.ChFramed(right.GetPos(), ch.QuatFromAngleY(pi / 2)))
    limit = guide.LimitZ()
    limit.SetMin(0.0)
    limit.SetMax(travel)
    limit.SetActive(True)
    sim.AddLink(guide)
    spring = ch.ChLinkTSDA()
    spring.Initialize(left, right, True, V(anchor_offset, 0, 0), V())
    spring.SetRestLength(right.GetPos().x - left.GetPos().x - anchor_offset)
    force = BufferLaw(pad, cfg)
    spring.RegisterForceFunctor(force)
    sim.AddLink(spring)
    return guide, spring, force


class Assembly:
    def __init__(self, cfg, visuals=False, *, moving_masses=None, restitution=RESTITUTION):
        self.cfg = cfg
        self.sim = sim = system()
        self.solver = ch.ChSolverPSOR()
        self.solver.SetMaxIterations(120)
        self.solver.SetTolerance(1e-12)
        sim.SetSolver(self.solver)
        mat = material()
        mat.SetRestitution(restitution)
        self.props = mass_properties(cfg, moving_masses)
        (mr, xr, jr), (ms, xs, js), (mh, xh, jh) = self.props
        self.base = body(sim, R_X0 + xr, mr, jr)
        self.slider = body(sim, R_X0 + xs, ms, js)
        self.head = body(sim, R_X0 + xh, mh, jh, shape=ch.ChCollisionShapeSphere(mat, RADIUS))
        self.target = body(
            sim,
            0,
            M_T,
            TARGET_INERTIA,
            shape=ch.ChCollisionShapeBox(mat, *PLATE),
            offset=T_FACE + PLATE[0] / 2,
        )
        self.bodies = (self.base, self.slider, self.head, self.target)
        self.masses = (mr, ms, mh, M_T)
        for i, (b, name) in enumerate(zip(self.bodies, ("base", "slider", "pad", "target"))):
            b.SetName(name)
            if i < 3:
                b.SetPosDt(V(cfg.speed, 0, 0))
        self.s0 = xr - xs
        self.q0 = xs - xh
        self.gs, self.ts, self.laws = add_stage(
            sim, self.base, self.slider, cfg.limit, MOUNT_X - xr, False, cfg
        )
        self.gq, self.tq, self.lawq = add_stage(sim, self.slider, self.head, Q_MAX, 0.0, True, cfg)
        self.locked = False
        if visuals:
            parts = part_list(cfg)
            for b in self.bodies:
                attach(b, parts[b.GetName()])

    def step(self, dt):
        self.sim.DoStepDynamics(dt)
        # Only change the admissible interval after an accepted step at q_max.
        if self.cfg.lock_pad and not self.locked:
            q = self.slider.GetPos().x - self.head.GetPos().x - self.q0
            if q >= Q_MAX - END_TOL:
                self.gq.LimitZ().SetMin(Q_MAX)
                self.locked = True

    def state(self):
        r, s, h, t = self.bodies
        x, y, z, w = r.GetPos().x, s.GetPos().x, h.GetPos().x, t.GetPos().x
        return (
            x,
            y,
            z,
            w,
            x - y - self.s0,
            y - z - self.q0,
            w + T_FACE - z - RADIUS,
            r.GetPosDt().x,
            s.GetPosDt().x,
            h.GetPosDt().x,
            t.GetPosDt().x,
        )


def part_list(cfg):
    """Local coordinates. Only the head sphere and the target face collide."""
    xr = mass_properties(cfg)[0][1]
    bus = robot_hull(xr)
    for side in (-1, 1):
        bus.append(Part("cylinder", (-0.098 - xr, 0.056 * side, 0), (0.004, 0.106), "bfced9"))
        bus.append(Part("cylinder", (-0.046 - xr, 0.056 * side, 0), (0.008, 0.004), "ba8844"))
    bus.append(Part("cylinder", (-0.156 - xr, 0, 0), (0.066, 0.012), "e0ad62"))
    carriage = [
        Part("cylinder", (0, 0, 0), (0.047, 0.014), "198f94"),
        Part("cylinder", (-0.051, 0, 0), (0.01, 0.088), "98afc5"),
    ]
    for side in (-1, 1):
        carriage.append(Part("box", (0, 0.049 * side, 0), (0.014, 0.03, 0.018), "1c898d"))
    return dict(base=bus, slider=carriage, pad=contact_foot(), target=target_hull())
