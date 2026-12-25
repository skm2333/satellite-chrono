"""Read-only v3.5 reruns and a local massless, pre-capture diagnostic.

Run this file with the Python v3.5 venv. The reduction is valid only for
centre-line compression up to the first reversal, not a replacement solver.
"""

import csv
from math import sqrt, pi, log, hypot
from pathlib import Path
import sys
from scipy.integrate import solve_ivp

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "results" / "timing"
sys.path.insert(0, str(ROOT.parent / "satellite-collision-simulator"))
from satellite_collision.integration import integrate
from satellite_collision.reference_config import ReferenceConfig, MODEL_REVISION


def save(name, rows):
    with (OUT / name).open("w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=rows[0])
        w.writeheader()
        w.writerows(rows)


def reference(key, **params):
    cfg = ReferenceConfig(**params)
    rows = []
    for v, events, model in integrate(cfg):
        rows.append(
            dict(
                time_s=v.time,
                vn=v.b.vn,
                gap_m=v.g.gap,
                s_m=v.x[26],
                q_m=v.x[27],
                ds=v.b.ds,
                dq=v.b.dq,
                closing=v.x[7] - v.x[20],
                pressure=v.b.N,
                locked=int(v.locked),
            )
        )
        if model.tc is not None:
            break
    if key == "v35":
        save("v35.csv", rows)
    ev = {e.name: e.time for e in events}
    return dict(
        name=key,
        revision=MODEL_REVISION,
        method=cfg.method,
        max_step=cfg.max_step,
        normal_damping=cfg.normal_damping,
        max_stroke=cfg.max_stroke,
        touch_s=ev.get("contact_start"),
        lock_s=ev.get("pad_locked"),
        tc_s=ev.get("capture"),
        **rows[-1]
    )


def massless(law, floor):
    """F=F0+D*closing_surface. Eliminate the algebraic unknown on the
    compressive branch of the two massless internal coordinates (eq. 2-34).
    Verify that neither internal element switches direction before capture.
    """
    c = ReferenceConfig()
    t0 = c.initial_gap / c.robot_velocity[0]
    Q, S = c.max_pad, c.max_stroke
    e = 0.9901517152786256
    M = 0.1 * 1000 / (1000 + 0.1)
    pref = -2 * sqrt(5 / 6) * log(e) / hypot(log(e), pi) * sqrt(1.5 * c.normal_stiffness * M)
    transformed = floor == 0
    locked = False

    def rates(y):
        depth, U, s, z = y
        q = Q if locked else Q * (1 - max(z, 0.0) ** 3) if transformed else min(z, Q)
        q = max(0.0, q)
        d = max(0.0, depth)
        F0 = c.normal_stiffness * d**1.5
        D = {"eq19": c.normal_damping * d**1.5, "hertz": pref * d**0.25, "none": 0.0}[law]
        Ks = c.buffer_stiffness * s
        Kq = c.pad_stiffness * q**c.pad_exponent
        eta = c.pad_base + c.pad_damping * q**c.pad_exponent
        As = max(floor, max(1 - s / S, 0.0) ** c.mobility) / c.buffer_damping
        Aq = 0.0 if locked else max(floor, max(1 - q / Q, 0.0) ** c.mobility) / eta
        closing = (U - As * (F0 - Ks) - Aq * (F0 - Kq)) / (1 + (As + Aq) * D)
        F = F0 + D * closing
        ds = As * (F - Ks)
        dq = Aq * (F - Kq)
        dz = -(F - Kq) / (3 * Q * eta) if transformed and not locked else dq
        return closing, F, ds, dq, dz, q

    def rhs(t, y):
        u, F, ds, dq, dz, _ = rates(y)
        return u, -F * (1 / c.robot_mass + 1 / c.target_mass), ds, dz

    def pad(t, y):
        return y[3] if transformed else Q - y[3]

    def reversal(t, y):
        return rates(y)[0]

    reversal.terminal = pad.terminal = True
    reversal.direction = pad.direction = -1

    def solve(a, y):
        result = solve_ivp(
            rhs,
            (a, 0.45),
            y,
            method="Radau",
            rtol=1e-10,
            atol=1e-13,
            max_step=0.0005,
            events=reversal if locked else (pad, reversal),
        )
        if result.status != 1:
            raise RuntimeError(result.message)
        for state in result.y.T:
            _, _, ds, dq, _, _ = rates(state)
            if ds < -1e-10 or dq < -1e-10 or state[2] >= S:
                raise RuntimeError("Out of range of the massless reduction")
        return result

    a = solve(t0, [0, 0.30, 0, 1.0 if transformed else 0.0])
    if len(a.t_events[0]) != 1:
        raise RuntimeError("Unexpected pre-lock zero")
    when = a.t[-1]
    pre = rates(a.y[:, -1])[0]
    locked = True
    post = rates(a.y[:, -1])[0]
    if min(pre, post) <= 0:
        raise RuntimeError("Reversal at lock")
    b = solve(when, a.y[:, -1])
    d, U, s, z = b.y[:, -1]
    u, F, ds, dq, dz, q = rates(b.y[:, -1])
    return dict(
        law=law,
        floor=floor,
        lock_s=when,
        tc_s=b.t[-1],
        depth_m=d,
        s_m=s,
        q_m=q,
        closing=U,
        vn=-u,
        force_N=F,
        ds=ds,
        dq=dq,
        pre_lock_vn=-pre,
        post_lock_vn=-post,
    )


def main():
    OUT.mkdir(exist_ok=True, parents=True)
    with (ROOT / "results" / "capture" / "metrics.csv").open(encoding="utf-8-sig") as f:
        t = float(
            next(
                row
                for row in csv.DictReader(f)
                if row["key"] == "center" and float(row["h_s"]) == 25e-6
            )["capture_s"]
        )
    records = [
        reference("v35"),
        reference("at_chrono", end=t),
        reference("at_5us", end=first_time()),
        reference("none", normal_damping=0.0),
        reference("short10", max_stroke=0.010),
        reference("refined", max_step=0.0005, rtol=1e-8, atol=1e-10),
        reference("refined_none", normal_damping=0.0, max_step=0.0005, rtol=1e-8, atol=1e-10),
    ]
    save("python.csv", records)
    rows = [massless(law, floor) for floor in (0.0, 0.025) for law in ("eq19", "hertz", "none")]
    save("massless.csv", rows)
    for r in records + rows:
        print(r.get("name", r.get("law")), r.get("floor"), r["tc_s"], r["vn"])


def first_time():
    with (OUT / "chrono.csv").open(encoding="utf-8-sig") as f:
        return float(
            next(r for r in csv.DictReader(f) if r["name"] == "base" and float(r["dt_us"]) == 5.0)[
                "tc_s"
            ]
        )


if __name__ == "__main__":
    main()
