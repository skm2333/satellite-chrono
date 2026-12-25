"""Run capture experiments in SI. Forces in a row act over the following time step."""

import csv
from dataclasses import asdict
from math import isfinite
from pathlib import Path

from buffer_model import KQ, EXP, KS, Q_MAX, END_TOL, viscosity
from cases import TARGET_INERTIA, K_HERTZ, V
from capture_model import (
    Trial,
    CaptureSystem,
    TV,
    TA,
    KA,
    CA,
    C_REF,
    eligible,
    locate,
    ramp,
    stroke_damping,
)
from impact import contact_radius

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "results" / "capture"
TRIALS = (
    Trial("center"),
    Trial("short", limit=0.010),
    Trial("off", duration=1.2, enable=False),
    Trial("adhesive", fixture=False),
    Trial("fixture", tension=False),
    Trial("slow_side", vy=0.003, vz=0.004),
    Trial("miss", duration=1.2, vy=0.012, vz=0.009),
)
STEPS = (1e-4, 5e-5, 2.5e-5)
FINE = STEPS[-1]


def save(filename, rows):
    with (OUT / filename).open("w", newline="", encoding="utf-8-sig") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def times(h, duration, tc):
    extra = [] if tc is None else [tc, tc + TV, tc + TA]
    for i in range(round(duration / h) + 1):
        t = i * h
        while extra and extra[0] < t - 1e-12:
            yield extra.pop(0)
        if extra and abs(extra[0] - t) < 1e-12:
            t = extra.pop(0)
        yield t


def invariants(a):
    """Unconstrained 3-D kinetic energy and inertial-frame momenta."""
    p, L, E = V(), V(), 0.0
    for b, m, J in zip(a.bodies, a.masses, a.inertias):
        v, w = b.GetPosDt(), b.GetAngVelLocal()
        jw = V(w.x * J[0], w.y * J[1], w.z * J[2])
        p += v * m
        L += b.GetPos().Cross(v * m) + b.TransformDirectionLocalToParent(jw)
        E += 0.5 * (m * v.Dot(v) + w.Dot(jw))
    return p, L, E


def pose(b):
    x, r = b.GetPos(), b.GetRot()
    return (x.x, x.y, x.z, r.e0, r.e1, r.e2, r.e3)


def run(trial, h, keep):
    with contact_radius():
        return integrate(trial, h, keep, locate(trial, h))


def integrate(trial, h, keep, tc):
    a = CaptureSystem(trial)
    a.inertias = [p[2] for p in a.props] + [TARGET_INERTIA]
    mr, ms, mh, mt = a.masses
    p0, L0, E0 = invariants(a)
    m = dict(
        **asdict(trial),
        h_s=h,
        touch_s=None,
        capture_s=tc,
        valve_s=None,
        full_s=None,
        lock_s=None,
        stop_s=None,
        open_s=None,
        capture_vn=None,
        capture_vt=None,
        capture_gap=None,
        capture_q=None,
        rest_x=None,
        rest_y=None,
        rest_z=None,
        first_vt=None,
        candidates=0,
    )
    events, rows = [], []
    maxima = {
        k: 0.0
        for k in ("pressure", "pull", "fixture_force", "stretch", "stroke", "return", "anchor")
    }
    at = {k: None for k in maxima}
    max_dp = max_dL = balance = max_energy = over = overlap = peak_y = peak_z = 0.0
    lock_drift = impulse = fixture_loss = tension_loss = switch_work = loss = 0.0
    full_anchor = 0.0
    target_residual = 0.0
    peak_rows = {}
    prev_vn = -1.0
    surface = a.interface()
    travel = a.travel()
    t = 0.0
    schedule = times(h, trial.duration, tc)
    next(schedule)
    prev_samp = -1.0
    for end in schedule:
        dt = end - t
        g, vn, vt, _, n = surface
        s, q, ds, dq = travel
        locked = a.locked
        if tc is not None and t == tc:
            if not (prev_vn < 0 and abs(vn) < 1e-7 and eligible(g, vt)):
                raise RuntimeError(f"Replayed crossing is invalid: {t}, {g}, {vn}, {vt}")
            a.capture(t)
            m.update(
                capture_vn=vn,
                capture_vt=vt,
                capture_gap=g,
                capture_q=q,
                rest_x=a.rest.x,
                rest_y=a.rest.y,
                rest_z=a.rest.z,
            )
            events.append((t, "capture", g, vn, vt))
        if tc is not None and t == tc + TV:
            m["valve_s"] = t
            events.append((t, "return_complete", g, vn, vt))
        if tc is not None and t == tc + TA and trial.fixture:
            m["full_s"] = t
            events.append((t, "hold", g, vn, vt))
        lam, eps, pull, fa, err, rate = a.loads(t, surface)
        B = a.stroke.B
        beta = a.tc is not None
        if (not beta and (lam or B or pull or fa.Length())) or (g <= 0 and pull):
            raise RuntimeError("Unexpected additional load")
        if beta and t == tc and (err.Length() > 1e-14 or lam or B or fa.Length()):
            raise RuntimeError("Nonzero initial fixture deformation or load")
        if lam >= 1 - 1e-12:
            full_anchor = max(full_anchor, err.Length())
        if locked:
            lock_drift = max(lock_drift, abs(q - Q_MAX))
        over = max(over, s - trial.limit, -s if not B else 0.0, q - Q_MAX, -q)
        pos, ang, kinetic = invariants(a)
        max_dp = max(max_dp, (pos - p0).Length())
        max_dL = max(max_dL, (ang - L0).Length())
        va = 0.5 * KA * err.Dot(err)
        mech = (
            kinetic
            + 0.5 * KS * s * s
            + KQ * max(q, 0.0) ** (1 + EXP) / (1 + EXP)
            + 0.4 * K_HERTZ * (max(0.0, -g) ** 2.5 + eps**2.5)
            + lam * va
        )
        residual = mech + loss - switch_work - E0
        max_energy = max(max_energy, abs(residual))
        if not isfinite(residual):
            raise RuntimeError("Nonfinite energy")
        peak_y = max(peak_y, abs(fa.y))
        peak_z = max(peak_z, abs(fa.z))
        target_v = V(a.target.GetPosDt())
        velocities = [b.GetPosDt().x for b in a.bodies]
        featured = keep and (
            t - prev_samp > 0.0009999
            or (0.166 < t < 0.25 and t - prev_samp > 0.00007499)
            or (events and abs(events[-1][0] - t) < 1.01 * h)
        )
        if keep:
            # Collect poses before stepping, including any new extreme.
            positions = [pose(b) for b in a.bodies]
        a.step(dt)
        nxt = a.interface()
        next_travel = a.travel()
        native = a.target.GetContactForce()
        pressure = -native.Dot(n)
        target_residual = max(
            target_residual,
            ((a.target.GetPosDt() - target_v) * (mt / dt) - native - n * pull + fa).Length(),
        )
        overlap = max(overlap, min(abs(pressure), abs(pull)))
        rs = a.gs.GetReaction2().force.z
        rq = a.gq.GetReaction2().force.z
        cs = stroke_damping(s, ds, a.cfg, B)
        cq = viscosity(q, dq, True, a.cfg)
        if not trial.vy and not trial.vz:
            fs = KS * s + cs * ds + rs
            fq = KQ * max(q, 0.0) ** EXP + cq * dq + rq
            forces = (-fs + fa.x, fs - fq, fq - pressure + pull, pressure - pull - fa.x)
            balance = max(
                balance,
                *(
                    abs(mass * (body.GetPosDt().x - v) / dt - force)
                    for mass, body, v, force in zip(a.masses, a.bodies, velocities, forces)
                ),
            )
        if not beta and vn < 0 <= nxt[1]:
            f = -vn / (nxt[1] - vn)
            vtc = vt + f * (nxt[2] - vt)
            gc = g + f * (nxt[0] - g)
            if m["first_vt"] is None:
                m["first_vt"] = vtc
            m["candidates"] += 1
            if trial.enable and not eligible(gc, vtc):
                events.append((t + dt * f, "rejected", gc, 0.0, vtc))
        if beta and t == tc:
            if nxt[1] <= 0:
                raise RuntimeError("Missing unloading after capture")
            m.update(
                first_vt=m["first_vt"] if m["first_vt"] is not None else vt,
                candidates=max(1, m["candidates"]),
            )
        if (g > 0 >= nxt[0]) or (g <= 0 < nxt[0]):
            frac = g / (g - nxt[0])
            name = "touch" if g > 0 else "open"
            when = t + dt * frac
            if m[name + "_s"] is None:
                m[name + "_s"] = when
            events.append((when, name, 0.0, vn + frac * (nxt[1] - vn), vt + frac * (nxt[2] - vt)))
        if not locked and a.locked:
            m["lock_s"] = end
            events.append((end, "pad_lock", *nxt[:3]))
        if m["stop_s"] is None and next_travel[0] >= trial.limit - END_TOL:
            m["stop_s"] = end
            events.append((end, "compression_stop", *nxt[:3]))
        improving = []
        for key, x in zip(maxima, (pressure, pull, fa.Length(), eps, s, -s, err.Length())):
            if x > maxima[key]:
                maxima[key], at[key] = x, t
                improving.append(key)
        if keep and (featured or improving or end == trial.duration):
            row = sample(
                t,
                positions,
                surface,
                travel,
                locked,
                beta,
                B,
                lam,
                eps,
                pressure,
                pull,
                fa,
                err,
                rate,
                residual,
                dt,
            )
            if featured or end == trial.duration:
                rows.append(row)
                prev_samp = t
            for key in improving:
                peak_rows[key] = row
        impulse += (pressure - pull - fa.x) * dt
        da = lam * CA * rate.Dot(rate) * dt
        de = C_REF * eps**1.5 * vn**2 * dt
        fixture_loss += da
        tension_loss += de
        if beta and trial.fixture:
            switch_work += va * (ramp(end - tc, TA) - lam)
        loss += (
            da
            + de
            + dt
            * (
                cs * ds * ds
                + cq * dq * dq
                - (pressure - K_HERTZ * max(0.0, -g) ** 1.5) * vn
                + 0.5 * (rs * (ds + next_travel[2]) + rq * (dq + next_travel[3]))
            )
        )
        prev_vn = vn
        surface, travel, t = nxt, next_travel, end
    lam, eps, pull, fa, err, rate = a.loads(t, surface)
    pos, ang, kinetic = invariants(a)
    s, q, ds, dq = travel
    residual = (
        kinetic
        + 0.5 * KS * s * s
        + KQ * max(0.0, q) ** (1 + EXP) / (1 + EXP)
        + 0.4 * K_HERTZ * (max(0.0, -surface[0]) ** 2.5 + eps**2.5)
        + lam * 0.5 * KA * err.Dot(err)
        + loss
        - switch_work
        - E0
    )
    if keep:
        rows.append(
            sample(
                t,
                [pose(b) for b in a.bodies],
                surface,
                travel,
                a.locked,
                a.tc is not None,
                a.stroke.B,
                lam,
                eps,
                None,
                pull,
                fa,
                err,
                rate,
                residual,
                0.0,
            )
        )
    if -s > maxima["return"]:
        maxima["return"], at["return"] = -s, t
    m.update(
        end_s=s,
        end_q=q,
        end_gap=surface[0],
        end_vn=surface[1],
        end_anchor=err.Length(),
        end_rate=rate.Length(),
        end_lambda=lam,
        end_pull=pull,
        end_fax=fa.x,
        peak_fay=peak_y,
        peak_faz=peak_z,
        max_hold_error=full_anchor,
        max_violation=over,
        lock_drift=lock_drift,
        linear_residual=max(max_dp, (pos - p0).Length()),
        angular_residual=max(max_dL, (ang - L0).Length()),
        force_residual=balance if not trial.vy and not trial.vz else None,
        target_residual=target_residual,
        mixed_load=overlap,
        impulse_x=impulse,
        initial_J=E0,
        max_energy_error=max(max_energy, abs(residual)),
        end_energy_error=residual,
        fixture_loss_J=fixture_loss,
        tension_loss_J=tension_loss,
        switch_work_J=switch_work,
    )
    for k, val in maxima.items():
        m["max_" + k] = val
        m[k + "_s"] = at[k]
    if keep:
        by_time = {r["time_s"]: r for r in [*rows, *peak_rows.values()]}
        rows = [by_time[k] for k in sorted(by_time)]
    events.sort()
    return (
        m,
        rows,
        [
            dict(case=trial.key, time_s=x, event=e, gap_m=g, vn=vn, vt=vt)
            for x, e, g, vn, vt in events
        ],
    )


def sample(
    t,
    positions,
    surface,
    travel,
    locked,
    beta,
    B,
    lam,
    eps,
    pressure,
    pull,
    fa,
    err,
    rate,
    residual,
    dt,
):
    g, vn, vt = surface[:3]
    s, q, ds, dq = travel
    row = dict(
        time_s=t,
        dt_s=dt,
        beta=int(beta),
        locked=int(locked),
        B=B,
        weight=lam,
        gap_m=g,
        vn=vn,
        vt=vt,
        s_m=s,
        q_m=q,
        ds=ds,
        dq=dq,
        stretch_m=eps,
        pressure_N=pressure,
        pull_N=pull,
        fixture_N=fa.Length(),
        fa_x=fa.x,
        fa_y=fa.y,
        fa_z=fa.z,
        error_m=err.Length(),
        rate=rate.Length(),
        residual_J=residual,
    )
    for name, coords in zip(("base", "slider", "head", "target"), positions):
        for axis, value in zip(("x", "y", "z", "qw", "qx", "qy", "qz"), coords):
            row[name + "_" + axis] = value
    return row


def compute(task):
    trial, h = task
    m, rows, events = run(trial, h, h == FINE)
    if rows:
        for row in rows:
            if not row["beta"]:
                phase = (
                    "approach"
                    if row["time_s"] < m["touch_s"]
                    else "compression" if row["gap_m"] <= 0 else "open"
                )
            elif not trial.fixture:
                phase = "adhesive_only"
            else:
                phase = "hold" if row["time_s"] >= m["full_s"] else "engaging"
            row["phase"] = phase
        save(trial.key + ".csv", rows)
    print(
        f"{trial.key:10} {h*1e6:3.0f} us  capture {m['capture_s']}  "
        f"pull {m['max_pull']:.5f}  fixture {m['max_fixture_force']:.5f} N",
        flush=True,
    )
    return m, events if h == FINE else []
