"""Stage 4. Chrono bodies and SMC compression plus two independent capture loads."""

from dataclasses import dataclass
from buffer_model import Assembly, Config, V, ch, RADIUS, T_FACE, Q_MAX, END_TOL, KS, CS, RESTITUTION
from cases import K_HERTZ
from geometry import R_TIP, PLATE
from impact import C_REF

TV, TA = 0.010, 3.0
KA, CA = 4000.0, 1000.0
VT_CAP = 0.010
X = V(1, 0, 0)
AT = V(T_FACE, 0, 0)


@dataclass(frozen=True)
class Trial:
    key: str
    duration: float = 4.2
    limit: float = 0.050
    enable: bool = True
    fixture: bool = True
    tension: bool = True
    vy: float = 0.0
    vz: float = 0.0
    speed: float = 0.30


def eligible(gap, vt):
    return gap <= 0 and vt < VT_CAP


def ramp(elapsed, duration):
    return min(1.0, max(0.0, elapsed / duration))


def stroke_damping(s, ds, cfg, B):
    # Match stage 3 at B=0. With massive slides the direction is set by velocity.
    r = max(0.0, min(1.0, s / cfg.limit))
    mobility = (1 - r) ** (2 / 3) if ds >= 0 else (1 - B) * r ** (2 / 3) + B
    return CS / max(cfg.floor, mobility)


class StrokeLaw(ch.ForceFunctor):
    def __init__(self, cfg):
        super().__init__()
        self.cfg = cfg
        self.B = 0.0

    def evaluate(self, time, rest_length, length, vel, link):
        s = rest_length - length
        return KS * s - stroke_damping(s, -vel, self.cfg, self.B) * vel


def anchor_state(base, target, local):
    """Relative coordinates in T. Point velocities at a common position include
    -omega_T cross (ar-at), i.e. the transport term of (2-41)."""
    ar = base.TransformPointLocalToParent(local)
    at = target.TransformPointLocalToParent(AT)
    offset = target.TransformDirectionParentToLocal(ar - at)
    v = (
        base.PointSpeedLocalToParent(local)
        - target.GetPosDt()
        - target.GetAngVelParent().Cross(ar - target.GetPos())
    )
    return ar, offset, target.TransformDirectionParentToLocal(v)


def fixture_load(target, error, rate, weight):
    return target.TransformDirectionLocalToParent(error * KA + rate * CA) * (-weight)


def tension_load(stretch, vn):
    """Magnitude in the pull direction. The damping term is signed on return."""
    return (K_HERTZ + C_REF * vn) * stretch**1.5


def pair(a, ia, b, ib, point, force):
    a.AccumulateForce(ia, force, point, False)
    b.AccumulateForce(ib, -force, point, False)


class CaptureSystem(Assembly):
    def __init__(self, trial, *, moving_masses=None, restitution=RESTITUTION, floor=0.025):
        super().__init__(
            Config(trial.key, trial.speed, trial.limit, floor=floor),
            moving_masses=moving_masses,
            restitution=restitution,
        )
        self.trial = trial
        self.stroke = StrokeLaw(self.cfg)
        self.ts.RegisterForceFunctor(self.stroke)
        for body in self.bodies[:3]:
            body.SetPosDt(V(trial.speed, trial.vy, trial.vz))
        # Base COM is offset from the initial robot COM by xr.
        self.local = V(R_TIP - self.props[0][1], 0, 0)
        self.ib, self.ih, self.it = [
            b.AddAccumulator() for b in (self.base, self.head, self.target)
        ]
        self.tc = None
        self.rest = None
        self.released = False

    def interface(self):
        t, h = self.target, self.head
        n = t.TransformDirectionLocalToParent(-X)
        p = h.GetPos() - n * RADIUS
        delta = t.TransformDirectionParentToLocal(p - t.GetPos()) - AT
        if abs(delta.y) >= PLATE[1] / 2 or abs(delta.z) >= PLATE[2] / 2:
            raise RuntimeError("Outside the flat contact patch")
        dv = (
            h.GetPosDt()
            + h.GetAngVelParent().Cross(p - h.GetPos())
            - t.GetPosDt()
            - t.GetAngVelParent().Cross(p - t.GetPos())
        )
        vn = dv.Dot(n)
        return -delta.x, vn, (dv - n * vn).Length(), p, n

    def travel(self):
        u = self.base.TransformDirectionLocalToParent(X)
        s = (self.base.GetPos() - self.slider.GetPos()).Dot(u) - self.s0
        q = (self.slider.GetPos() - self.head.GetPos()).Dot(u) - self.q0
        ds = (self.base.GetPosDt() - self.slider.GetPosDt()).Dot(u)
        dq = (self.slider.GetPosDt() - self.head.GetPosDt()).Dot(u)
        return s, q, ds, dq

    def capture(self, time):
        if self.tc is not None or not self.trial.enable:
            raise RuntimeError("Invalid state transition")
        self.tc = time
        self.rest = anchor_state(self.base, self.target, self.local)[1]

    def loads(self, time, surface):
        b, h, t = self.base, self.head, self.target
        for body, idx in ((b, self.ib), (h, self.ih), (t, self.it)):
            body.EmptyAccumulator(idx)
        dt = 0.0 if self.tc is None else time - self.tc
        self.stroke.B = ramp(dt, TV)
        lam = ramp(dt, TA) if self.trial.fixture else 0.0
        if self.stroke.B > 0 and not self.released:
            # Drop the return stop only. The upper stop is never disabled.
            self.gs.LimitZ().SetMin(-1e20)
            self.released = True
        if self.tc is None:
            return 0.0, 0.0, 0.0, V(), V(), V()
        g, vn, vt, p, n = surface
        eps = max(0.0, g) if self.trial.tension else 0.0
        pull = tension_load(eps, vn)
        if eps > 0:
            pair(h, self.ih, t, self.it, p, n * (-pull))
        ar, offset, rate = anchor_state(b, t, self.local)
        err = offset - self.rest
        fa = fixture_load(t, err, rate, lam)
        if lam > 0:
            # Apply both forces at ar. This includes the target couple of (2-43).
            pair(b, self.ib, t, self.it, ar, fa)
        return lam, eps, pull, fa, err, rate

    def step(self, dt):
        # Accumulators and the TSDA weight changed after Chrono's previous
        # end-of-step update. Invalidate its cached RHS before advancing.
        if self.tc is not None:
            self.sim.ForceUpdate()
        self.sim.DoStepDynamics(dt)
        if not self.locked:
            q = (self.slider.GetPos() - self.head.GetPos()).Dot(
                self.base.TransformDirectionLocalToParent(X)
            ) - self.q0
            if q >= Q_MAX - END_TOL:
                self.gq.LimitZ().SetMin(Q_MAX)
                self.locked = True


def locate(trial, h):
    """Bracket on the native trajectory. The actual run replays from t=0,
    splits the bracket at its secant root and verifies the accepted state."""
    if not trial.enable:
        return None
    a = CaptureSystem(trial)
    old = a.interface()
    for i in range(round(trial.duration / h)):
        a.step(h)
        new = a.interface()
        if old[1] < 0 <= new[1]:
            f = -old[1] / (new[1] - old[1])
            g, _, vt = [u + (v - u) * f for u, v in zip(old[:3], new[:3])]
            if eligible(g, vt):
                return i * h + f * h
        old = new
    return None
