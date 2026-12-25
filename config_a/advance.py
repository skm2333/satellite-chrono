"""Chrono-driven axial motion with pre-capture event splitting."""
from math import isfinite
from typing import NamedTuple

from .bodies import TwoBodies, pair
from .events import time_to_limit, travel
from .geometry import evaluate
from .interface import dissipation, stored as surface_energy
from .series import Buffer, Solution, solve, stored as buffer_energy


class Sample(NamedTuple):
    time: float
    rx: float
    tx: float
    vr: float
    vt: float
    point: float
    gap: float
    b: Buffer
    sol: Solution


def sample(case, state, b):
    # Axial specialization of geometry.evaluate. Confirmed against the full vector
    # geometry periodically. The bodies supply both positions and both velocities.
    r, t = state.robot, state.target
    p = r.position[0]+float(case.robot.contact[0])-b.s-b.q
    gap = t.position[0]+float(case.target.contact[0])-p
    return (state.time, r.position[0], t.position[0], r.velocity[0], t.velocity[0], p, gap)


def validate_axis(case):
    for obj in (case.robot, case.target):
        if (obj.quaternion != (1.,0.,0.,0.) or any(obj.omega) or any(obj.velocity[1:])
                or any(obj.contact[1:]) or any(obj.position[1:])):
            raise ValueError("Phase 2 accepts only axial motion through the mass centres")
    if case.guide_axis != (-1.,0.,0.) or case.target_normal != case.guide_axis:
        raise ValueError("Phase 2 requires the standard -X axes")


def evaluate_step(case, mat, state, b):
    values = sample(case, state, b)
    return Sample(*values, b, solve(mat, b, values[-1], values[4]-values[3]))


class Motion:
    def __init__(self, case, mat):
        validate_axis(case)
        self.case, self.mat = case, mat
        self.solver = TwoBodies(case)
        self.state = self.solver.snapshot()
        q = case.load.get("initial_pad", 0.)
        b = Buffer(case.load.get("initial_stroke", 0.), q, q == mat.max_pad)
        self.x = evaluate_step(case, mat, self.state, b)
        self.contact = self.x.gap <= 0.
        self.events = []
        self.loss = [0., 0., 0.]
        self.impulse = self.energy_error = self.dp = 0.
        self.root_error = self.constraint_power = self.force_error = 0.
        self.geometry_error = self.max_energy_error = 0.
        self.mass = case.robot.mass, case.target.mass
        self.initial_energy = self.energy(self.x)
        self.p0 = self.momentum(self.x)
        self.counter = 0

    def momentum(self, x):
        return self.mass[0]*x.vr + self.mass[1]*x.vt

    def energy(self, x):
        return (.5*(self.mass[0]*x.vr**2+self.mass[1]*x.vt**2)
                + buffer_energy(self.mat, x.b)+surface_energy(x.gap, self.mat))

    def log(self, key):
        x = self.x
        self.events.append(dict(event=key, time_s=x.time, gap_m=x.gap,
                                normal_speed_mps=x.sol.vn, stroke_m=x.b.s, pad_m=x.b.q,
                                pressure_N=x.sol.force, locked=int(x.b.locked)))

    def advance(self, dt):
        old, m, saved = self.x, self.mat, self.state
        sol = old.sol
        a, d = sol.stroke, sol.pad
        hs = time_to_limit(old.b.s, m.max_stroke, a)
        hq = time_to_limit(old.b.q, m.max_pad, d)
        dt = min(dt, hs, hq)
        loads = pair((old.point,0.,0.), (-sol.force,0.,0.)) if sol.force else ()

        def trial(h, restart):
            if restart:
                self.solver = TwoBodies(self.case, saved)
            s = travel(old.b.s, m.max_stroke, a, hs, h)
            q = travel(old.b.q, m.max_pad, d, hq, h)
            b = Buffer(s, q, old.b.locked or q == m.max_pad)
            state = self.solver.step(h, loads)
            return state, evaluate_step(self.case, m, state, b)

        def crossings(x):
            if self.contact and x.gap > 0:
                yield "contact_end"
            if not self.contact and x.gap <= 0:
                yield "contact_start"
            for name, pre, post in (("stroke",a,x.sol.stroke), ("pad",d,x.sol.pad)):
                if (name == "pad" and old.b.locked) or pre.drive == 0:
                    continue
                if pre.drive*post.drive <= 0:
                    yield name+"_reverse" if pre.speed else name+"_release"

        state, x = trial(dt, False)
        signals = list(crossings(x))
        if signals and dt > 1e-10:
            # Re-integrate from the same checkpoint. Only accepted substeps can lock
            # the pad or contribute impulse and work.
            left, right = 0., dt
            while right-left > 1e-10:
                mid = .5*(left+right)
                _, probe = trial(mid, True)
                if list(crossings(probe)):
                    right = mid
                else:
                    left = mid
            dt = right
            state, x = trial(dt, True)
            signals = list(crossings(x))
        if x.time <= old.time or not all(isfinite(y) for y in (x.gap,x.sol.force,x.sol.vn)):
            raise ArithmeticError(f"Invalid step at {old.time}: {x}")
        self.x, self.state = x, state
        if dt == hq:
            self.log("pad_locked" if x.b.locked else "pad_lower")
        if dt == hs:
            self.log("stroke_upper" if a.speed > 0 else "stroke_lower")
        for event in signals:
            if event.startswith("contact"):
                self.contact = event == "contact_start"
            self.log(event)
        self.counter += 1
        if self.counter % 200 == 1 or signals:
            g = evaluate(self.case, state, x.b.s, x.b.q, x.sol.stroke.speed+x.sol.pad.speed)
            self.geometry_error = max(self.geometry_error, abs(g.gap-x.gap), abs(g.vn-x.sol.vn))
        self.impulse += sol.force*dt
        for i, power in enumerate((dissipation(old.gap,sol.vn,m), a.loss, d.loss)):
            if power < 0:
                raise ArithmeticError("Negative dissipation")
            self.loss[i] += dt*power
        self.dp = max(self.dp, abs(self.momentum(x)-self.p0))
        self.energy_error = self.energy(x)+sum(self.loss)-self.initial_energy
        self.max_energy_error = max(self.max_energy_error,abs(self.energy_error))
        self.root_error = max(self.root_error, abs(x.sol.residual))
        self.constraint_power = max(self.constraint_power, abs(a.speed*a.reaction), abs(d.speed*d.reaction))
        self.force_error = max(self.force_error, abs(self.mass[0]*(x.vr-old.vr)+sol.force*dt),
                               abs(self.mass[1]*(x.vt-old.vt)-sol.force*dt))
        if old.b.locked and (not x.b.locked or x.b.q != m.max_pad or x.sol.pad.speed):
            raise ArithmeticError("Irreversible compression violated")

    def row(self):
        x, f = self.x, self.x.sol
        return dict(time_s=x.time, robot_x_m=x.rx, target_x_m=x.tx,
                    robot_v_mps=x.vr, target_v_mps=x.vt, gap_m=x.gap, normal_speed_mps=f.vn,
                    pressure_N=f.force, axial_N=f.axial, stroke_m=x.b.s, pad_m=x.b.q,
                    ds_mps=f.stroke.speed, dq_mps=f.pad.speed, locked=int(x.b.locked),
                    stroke_stop_N=f.stroke.reaction, pad_stop_N=f.pad.reaction,
                    impulse_Ns=self.impulse, surface_loss_J=self.loss[0],
                    stroke_loss_J=self.loss[1], pad_loss_J=self.loss[2],
                    energy_error_J=self.energy_error, root_error_mps=f.residual)

    def run(self):
        case = self.case
        rows = [self.row()]
        maxima = {"pressure_N":0., "stroke_m":0., "pad_m":self.x.b.q, "stop_N":0., "depth_m":0.}
        peak_rows = {}
        event_times = {}
        while self.x.time < case.duration-1e-12:
            # Coarsen only the late, contact-free tail of the A2 reference run.
            step = case.step
            if self.x.time >= 1.2 and not self.contact and self.x.sol.vn > 0:
                step *= 20
            end = min(case.duration,self.x.time+step)
            for _ in range(16):
                if end-self.x.time < 1e-13:
                    break
                count = len(self.events)
                self.advance(end-self.x.time)
                x = self.x
                keep = len(self.events) != count or x.time-rows[-1]["time_s"] >= (
                    0.00005 if self.contact else .0005 if x.time<1.2 else .005)-1e-12
                row = self.row() if keep else None
                if keep:
                    rows.append(row)
                for k, value in zip(maxima,(x.sol.force,x.b.s,x.b.q,x.sol.stroke.reaction,-x.gap)):
                    if value > maxima[k]:
                        maxima[k] = value
                        peak_rows[k] = row or self.row()
            else:
                raise ArithmeticError(f"Excessive event splitting at {end}")
        for event in self.events:
            event_times.setdefault(event["event"]+"_s",event["time_s"])
        final = self.row()
        rows = sorted({r["time_s"]:r for r in [*rows,*peak_rows.values(),final]}.values(),
                      key=lambda r:r["time_s"])
        metrics = dict(case=case.case_id, step_s=case.step, steps=self.counter,
                       **event_times, **maxima, impulse_Ns=self.impulse,
                       max_energy_error_J=self.max_energy_error, momentum_error_Ns=self.dp,
                       step_impulse_error_Ns=self.force_error, root_error_mps=self.root_error,
                       geometry_error=self.geometry_error, constraint_W=self.constraint_power,
                       stroke_peak_s=peak_rows.get("stroke_m",{}).get("time_s"),
                       pressure_peak_s=peak_rows.get("pressure_N",{}).get("time_s"),
                       final=final)
        return rows,self.events,metrics
