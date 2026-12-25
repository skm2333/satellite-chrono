"""Counterfactual, centre-on, pre-capture experiments. SI units throughout.

Use the same four bodies as stage 4. Only the two diagnostic force-law modes
turn off native contact. They apply one pair of forces at the actual pole.
"""

import csv
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, asdict
from math import sqrt, log, pi, hypot, exp, isfinite
from pathlib import Path

from buffer_model import RESTITUTION, viscosity, elastic
from capture_model import Trial, CaptureSystem, eligible, pair
from cases import K_HERTZ, ROBOT_INERTIA
from impact import contact_radius, force_interface
from geometry import M_T, M_R, GAP

OUT = Path(__file__).resolve().parent / "results" / "timing"
TOUCH = GAP / 0.30


@dataclass(frozen=True)
class Test:
    name: str
    slider: float = 0.2
    head: float = 0.1
    law: str = "native"
    restitution: float = RESTITUTION
    floor: float = 0.025
    limit: float = 0.05
    stops: bool = True
    dt_us: float = 5.0
    keep: bool = False
    full_approach: bool = False


def save(name, rows):
    with (OUT / name).open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)


def mu(m):
    return m * M_T / (m + M_T)


def beta(e):
    return -log(e) / hypot(log(e), pi)


def equal_damping(m):
    # Hold beta * sqrt(m_eff) fixed while changing the head mass.
    b = beta(RESTITUTION) * sqrt(mu(0.1) / mu(m))
    return exp(-pi * b / sqrt(1 - b * b))


def native_force(depth, vn, test):
    d = max(0.0, depth)
    c = 2 * sqrt(5 / 6) * beta(test.restitution) * sqrt(1.5 * K_HERTZ * sqrt(d) * mu(test.head))
    return max(0.0, K_HERTZ * d**1.5 - c * vn)


def plan():
    yield Test("stage4", dt_us=25, full_approach=True)
    for h in [10.0, 5.0, 2.5, 1.25]:
        yield Test("base", dt_us=h, keep=h == 5)
    for name, mh, ms in [
        ("half", 0.05, 0.1),
        ("joint10", 0.01, 0.02),
        ("joint1", 0.001, 0.002),
        ("joint05", 0.0005, 0.001),
        ("joint02", 0.0002, 0.0004),
        ("double", 0.2, 0.4),
        ("head10", 0.01, 0.2),
        ("head300", 0.30, 0.2),
        ("slider20", 0.1, 0.02),
        ("slider600", 0.1, 0.6),
    ]:
        step = 1.0 if mh <= 0.001 else 5.0
        yield Test(name, ms, mh, dt_us=step, keep=name in ("joint10", "joint05", "joint02"))
        if mh != 0.1:
            yield Test(name + "_fixedD", ms, mh, restitution=equal_damping(mh), dt_us=step)
    for name, e in [("none", 1.0), ("d95", 0.95), ("d80", 0.80), ("d50", 0.50)]:
        yield Test(name, restitution=e)
    yield Test("formula", law="eq19", keep=True)
    yield Test("smooth", law="hertz")
    yield Test("no_stops", stops=False)
    yield Test("floor05", floor=0.05)
    yield Test("floor_low", floor=1e-8)
    yield Test("short10", limit=0.010)
    yield Test("constant", floor=1.0)
    yield Test("formula_floor_low", law="eq19", floor=1e-8)
    for h in [1.0, 0.5]:
        yield Test("formula", law="eq19", dt_us=h)
        yield Test("head02_eq19", 0.200, 0.0002, law="eq19", dt_us=h, keep=h == 1.0)
        yield Test("slider04_eq19", 0.0004, 0.100, law="eq19", dt_us=h)
        yield Test("light03_eq19", 0.0006, 0.0003, law="eq19", dt_us=h, keep=h == 1.0)
        if h == 0.5:
            yield Test("joint02", 0.0004, 0.0002, dt_us=h)
        yield Test("light_eq19", 0.0004, 0.0002, law="eq19", dt_us=h, keep=h == 1.0)
        yield Test("light_smooth", 0.0004, 0.0002, law="hertz", dt_us=h, keep=h == 1.0)
        yield Test("light05_eq19", 0.001, 0.0005, law="eq19", dt_us=h)
    yield Test("head02_floor05", 0.200, 0.0002, law="eq19", floor=0.05, dt_us=0.5)
    for name in ["none", "formula", "short10", "no_stops", "constant", "head10", "slider20"]:
        settings = {
            "none": dict(restitution=1.0),
            "formula": dict(law="eq19"),
            "short10": dict(limit=0.01),
            "no_stops": dict(stops=False),
            "constant": dict(floor=1.0),
            "head10": dict(head=0.01),
            "slider20": dict(slider=0.02),
        }
        yield Test(name, dt_us=2.5, **settings[name])


def run(test):
    with contact_radius():
        a = CaptureSystem(
            Trial(test.name, limit=test.limit),
            moving_masses=(test.slider, test.head),
            restitution=test.restitution,
            floor=test.floor,
        )
        if test.law != "native":
            a.head.EnableCollision(False)
        if not test.stops:
            a.gq.LimitZ().SetActive(False)
            a.gs.LimitZ().SetActive(False)
        result = advance(a, test)
    print(test.name, test.dt_us, round(result["tc_s"], 9), result["crossings"], flush=True)
    return result


def advance(a, test):
    # Free approach is force free. The first fractional coast ends on the
    # original grid before touch. A full 25-us approach is kept as a control.
    h = test.dt_us * 1e-6
    start = 0 if test.full_approach else max(0, int(TOUCH / h) - 5)
    if start:
        a.step(start * h)
    surface = a.interface()
    mr, ms, mh, mt = a.masses
    assert abs(sum(a.masses[:3]) - M_R) < 1e-12
    assert abs(sum(m * x for m, x, j in a.props)) < 1e-12
    for i, j in enumerate(ROBOT_INERTIA):
        assert abs(sum(I[i] + (m * x * x if i else 0.0) for m, x, I in a.props) - j) < 1e-12
    record = dict(
        **asdict(test),
        touch_s=None,
        tc_s=None,
        lock_s=None,
        first_stable_s=None,
        crossings=0,
        positive_us=None,
        max_vn_early_window=-1.0,
        min_vn_after=1.0,
        force_error=0.0,
        head_balance=0.0,
        pre_s_stop=0.0,
        pre_q_stop=0.0,
        max_momentum_error=0.0,
        max_vt=0.0,
        step_f_swing=0.0,
        first_open=None,
    )
    trace = []
    candidate = None
    zero = None
    last_f = 0.0
    last_row = -1.0
    n = round(0.43 / h)
    # Stop at least 400 us after first upward zero. Slow cases extend to 389 ms.
    for i in range(start, n):
        t = i * h
        g, vn, vt, p, normal = surface
        z = a.state()
        vr, vs, vh, vtarget = z[7:]
        s, q = z[4:6]
        u = vr - vs
        v = vs - vh
        held = a.locked
        expected = native_force(-g, vn, test)
        if test.law != "native":
            a.head.EmptyAccumulator(a.ih)
            a.target.EmptyAccumulator(a.it)
            F = force_interface(-g, -vn, None) if test.law == "eq19" else expected
            pair(a.head, a.ih, a.target, a.it, p, normal * F)
            a.sim.ForceUpdate()
        a.step(h)
        after = a.interface()
        gap1, vn1, vt1 = after[:3]
        if test.law == "native":
            F = -a.target.GetContactForce().Dot(normal)
            record["force_error"] = max(record["force_error"], abs(F - expected))
        elif a.target.GetContactForce().Length() > 1e-12:
            raise RuntimeError("Second contact source")
        if not isfinite(vn1) or abs(vn1) > 2.0:
            raise RuntimeError(f"Unstable {test.name} at {t}")
        if g > 0 >= gap1 and record["touch_s"] is None:
            record["touch_s"] = t + h * g / (g - gap1)
        if g <= 0 < gap1 and record["first_open"] is None:
            record["first_open"] = t + h * g / (g - gap1)
        if not held and a.locked and not test.stops:
            raise RuntimeError("A disabled stop reached the pad locking event")
        if not held and a.locked:
            record["lock_s"] = t + h
        rs = a.gs.GetReaction2().force.z
        rq = a.gq.GetReaction2().force.z
        fq = elastic(q, True) + viscosity(q, v, True, a.cfg) * v + rq
        fs = elastic(s, False) + viscosity(s, u, False, a.cfg) * u + rs
        if zero is None:
            record["pre_s_stop"] = max(record["pre_s_stop"], abs(rs))
            record["pre_q_stop"] = max(record["pre_q_stop"], abs(rq))
        record["head_balance"] = max(
            record["head_balance"], abs(mh * (a.head.GetPosDt().x - vh) / h - fq + F)
        )
        record["max_vt"] = max(record["max_vt"], vt)
        record["max_momentum_error"] = max(
            record["max_momentum_error"], abs(mr * vr + ms * vs + mh * vh + mt * vtarget - 3)
        )
        if TOUCH < t < TOUCH + 0.010:
            record["max_vn_early_window"] = max(record["max_vn_early_window"], vn)
        if 0.37 < t < 0.39:
            record["step_f_swing"] = max(record["step_f_swing"], abs(F - last_f))
        last_f = F
        rising = vn < 0 <= vn1
        if rising:
            frac = -vn / (vn1 - vn)
            when = t + frac * h
            gap = g + frac * (gap1 - g)
            if eligible(gap, vt + frac * (vt1 - vt)):
                record["crossings"] += 1
                candidate = when
                if zero is None:
                    zero = when
                    s1, q1, u1, v1 = a.travel()
                    base_speed = vr + frac * (a.base.GetPosDt().x - vr)
                    target_speed = vtarget + frac * (a.target.GetPosDt().x - vtarget)
                    qs = q + frac * (q1 - q)
                    ss = s + frac * (s1 - s)
                    dqs = v + frac * (v1 - v)
                    dss = u + frac * (u1 - u)
                    record.update(
                        tc_s=zero,
                        depth_m=-gap,
                        s_m=ss,
                        q_m=qs,
                        ds=dss,
                        dq=dqs,
                        closing=base_speed - target_speed,
                        before_vn=vn,
                        after_vn=vn1,
                        slope=(vn1 - vn) / h,
                        step_pressure=F,
                        step_pad_force=fq,
                        step_stroke_force=fs,
                        pad_locked=int(held),
                        kinematic_error=abs(base_speed - target_speed - dss - dqs),
                    )
        if candidate is not None:
            if vn1 < 0:
                if record["positive_us"] is None:
                    record["positive_us"] = (t + h - candidate) * 1e6
                candidate = None
            elif t + h - candidate >= 0.0002 and record["first_stable_s"] is None:
                record["first_stable_s"] = candidate
        if zero is not None and t > zero + 0.0001:
            record["min_vn_after"] = min(record["min_vn_after"], vn)
        if test.keep and (
            t - last_row >= (4.99e-6 if t < 0.173 else 9.99e-5)
            or rising
            or (0.37 < t < 0.388 and i % 5 == 0)
            or (test.name == "head02_eq19" and 0.186 < t < 0.193 and i % 4 == 0)
        ):
            trace.append(
                dict(
                    time_s=t,
                    vn=vn,
                    gap_m=g,
                    s_m=s,
                    q_m=q,
                    ds=u,
                    dq=v,
                    closing=vr - vtarget,
                    pressure=F,
                    pad_force=fq,
                    stroke_force=fs,
                    analytical_hertz=expected,
                    locked=int(held),
                )
            )
            last_row = t
        surface = after
        if zero is not None and t >= zero + 0.0004 and (zero < 0.30 or t > 0.389):
            break
    record["end_s"] = t + h
    if zero is None:
        raise RuntimeError(f"No crossing for {test}")
    if trace:
        save(test.name + ".csv", trace)
    return record


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    cases = list(plan())
    with ProcessPoolExecutor(max_workers=4) as pool:
        result = list(pool.map(run, cases))
    save("chrono.csv", result)


if __name__ == "__main__":
    main()
