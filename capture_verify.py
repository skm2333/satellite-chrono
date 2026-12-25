"""Independent checks of capture switching, load paths and numerical convergence."""

import csv
import json
from math import nextafter, isfinite
from capture_model import (
    CaptureSystem,
    V,
    ch,
    eligible,
    anchor_state,
    fixture_load,
    pair,
    stroke_damping,
    tension_load,
    TA,
    TV,
    KA,
    CA,
    VT_CAP,
    K_HERTZ,
    C_REF,
    AT,
)
from capture_motion import OUT, ROOT, TRIALS, STEPS, FINE, save


def read(name):
    def numeric(value):
        if not value:
            return None
        if value in ("True", "False"):
            return value == "True"
        try:
            return float(value)
        except ValueError:
            return value

    with (OUT / name).open(encoding="utf-8-sig") as f:
        return [{k: numeric(v) for k, v in row.items()} for row in csv.DictReader(f)]


def unit(check):
    # Test the strict tangential boundary independently of integrator noise.
    for g, v, expected in [
        (0.0, nextafter(0.01, 0.0), True),
        (0.0, 0.01, False),
        (-1e-4, 0.011, False),
        (1e-9, 0.0, False),
        (-1e-4, 0.004, True),
    ]:
        check(f"gate g={g} vt={v}", eligible(g, v) != expected)
    for vn in [-0.1, 0.0, 0.1]:
        check(
            f"pull at 1 mm vn={vn}",
            abs(tension_load(0.001, vn) - (0.001**1.5) * (2e6 + 2e5 * vn)),
            1e-11,
        )
    a = CaptureSystem(TRIALS[0])
    for B in [0.0, 0.25, 0.5, 1.0]:
        check(
            f"return at s/limit=1/8 B={B}",
            abs(stroke_damping(0.00625, -0.1, a.cfg, B) - 20 / (0.25 + 0.75 * B)),
            1e-10,
        )
    check("compression from negative travel", abs(stroke_damping(-0.001, 0.02, a.cfg, 0.7) - 20))
    check("return below zero", abs(stroke_damping(-0.001, -0.02, a.cfg, 0.5) - 40))
    # Rigid co-rotation with nonzero anchor offset must not damp.
    b, t = a.base, a.target
    b.SetRot(ch.QuatFromAngleY(0.34))
    t.SetRot(ch.QuatFromAngleZ(0.567))
    w = V(0.13, 0.87, -0.6)
    for body in (b, t):
        body.SetPosDt(w.Cross(body.GetPos()))
        body.SetAngVelParent(w)
    ar, offset, rate = anchor_state(b, t, a.local)
    check("co-rotation rate", rate.Length(), 1e-12)
    at = t.TransformPointLocalToParent(AT)
    for j, u in enumerate((V(1, 0, 0), V(0, 1, 0), V(0, 0, 1))):
        for idx, body in ((a.ib, b), (a.it, t)):
            body.EmptyAccumulator(idx)
        fa = fixture_load(t, u * 0.001, u * 0.002, 0.5)
        check(
            f"axis {j} 1 mm + 2 mm/s at half weight",
            (t.TransformDirectionParentToLocal(fa) + u * 3).Length(),
            1e-12,
        )
        pair(b, a.ib, t, a.it, ar, fa)
        check(
            f"axis {j} action reaction",
            (b.GetAccumulatedForce(a.ib) + t.GetAccumulatedForce(a.it)).Length(),
            1e-12,
        )
        torque = t.TransformDirectionLocalToParent(t.GetAccumulatedTorque(a.it))
        ref = (at - t.GetPos()).Cross(-fa) + fa.Cross(ar - at)
        check(f"axis {j} target torque eq. 2-43", (torque - ref).Length(), 1e-12)
    # Native return limit must still block pulling before capture. After capture
    # recheck that motion through s=0 is allowed while s_max is unchanged.
    for release in (False, True):
        a = CaptureSystem(TRIALS[3])
        if release:
            a.capture(0.0)
        for i in range(200):
            a.loads(i * 5e-5, a.interface())
            a.head.AccumulateForce(a.ih, V(0.1, 0, 0), a.head.GetPos(), False)
            a.sim.ForceUpdate()
            a.step(5e-5)
        s = a.travel()[0]
        check(
            f"return stop released={release}", int(not (s < -1e-6 if release else abs(s) < 1e-11))
        )
        check(f"upper stop retained released={release}", abs(a.gs.LimitZ().GetMax() - 0.05))


def verify():
    checks = []

    def add(name, error, limit=0):
        error = abs(float(error))
        checks.append(
            dict(
                case=key,
                h_s=h,
                check=name,
                error=error,
                limit=limit,
                passed=isfinite(error) and error <= limit,
            )
        )

    key, h = "unit", 0.0
    unit(add)
    table = read("metrics.csv")
    fine = {r["key"]: r for r in table if r["h_s"] == FINE}
    add("scenario set", set(fine) != {c.key for c in TRIALS})
    for m in table:
        key, h = m["key"], m["h_s"]
        tc = m["capture_s"]
        expected = key not in ("off", "miss")
        add("classification", (tc is not None) != expected)
        add("touch", m["touch_s"] - 0.05 / 0.30, 1e-8)
        add("travel bounds", m["max_violation"], 1e-8)
        add("pad stays locked", m["lock_drift"], 1e-8)
        add("final pad compression", m["end_q"] - 0.005, 1e-8)
        add("linear momentum", m["linear_residual"], 1e-8)
        add("angular momentum", m["angular_residual"], 1e-6)
        add("energy / initial energy", m["max_energy_error"] / m["initial_J"], 0.01)
        add("target vector force balance", m["target_residual"], 1e-6)
        if m["force_residual"] is not None:
            add("four-body axial balance", m["force_residual"], 1e-6)
        add("compression and tension overlap N", m["mixed_load"], 1e-4)
        if tc is not None:
            add("velocity at crossing", m["capture_vn"], 1e-7)
            add("gap and lateral speed", not eligible(m["capture_gap"], m["capture_vt"]))
            add("valve timing", m["valve_s"] - tc - TV, 1e-12)
            add("subsequent lock and stroke", not (tc < m["lock_s"] < m["stroke_s"]))
            if m["fixture"]:
                add("engagement timing", m["full_s"] - tc - TA, 1e-12)
                add("fully engaged", m["end_lambda"] - 1, 1e-14)
                add("finite fixture response", m["max_fixture_force"] <= 0)
                add("fixture dissipation", m["fixture_loss_J"] <= 0)
                add("hold anchor bound, m", m["max_hold_error"], 0.0002)
                add("final anchor rate, m/s", m["end_rate"], 1e-5)
            if m["tension"]:
                add("pull on opening", m["max_pull"] <= 0 or m["max_stretch"] <= 0)
                add("positive tensile damping loss", m["tension_loss_J"] <= 0)
                add("negative travel allowed", m["max_return"] <= 0)
        else:
            add("noncapture separation", m["end_gap"] <= 0.001)
            add("no negative travel", m["max_return"], 1e-10)
            add("no valve switch", m["valve_s"] is not None)
        if tc is None or not m["fixture"]:
            add("no parallel load", m["max_fixture_force"] + m["end_lambda"])
            add("no holding phase", m["full_s"] is not None)
        if tc is None or not m["tension"]:
            add("no tension", m["max_pull"] + m["max_stretch"])
        if key == "short":
            add("hard stop", m["max_stroke"] - 0.010, 1e-9)
        if key == "slow_side":
            add("transverse load transmitted", min(m["peak_fay"], m["peak_faz"]) < 0.01)
        if key == "miss":
            add("repeated rejection", m["first_vt"] <= 0.01 or m["candidates"] < 2)
        if h == FINE:
            rows = read(key + ".csv")
            add(
                "increasing sample time",
                any(b["time_s"] <= a["time_s"] for a, b in zip(rows, rows[1:])),
            )
            add(
                "phase flag",
                any(r["beta"] != int(tc is not None and r["time_s"] >= tc) for r in rows),
            )
            for field, dur, enabled in [("weight", TA, m["fixture"]), ("B", TV, True)]:
                add(
                    field + " linear schedule",
                    max(
                        abs(
                            r[field]
                            - (
                                min(1.0, max(0.0, (r["time_s"] - tc) / dur))
                                if tc is not None and enabled
                                else 0.0
                            )
                        )
                        for r in rows
                    ),
                    1e-12,
                )
            add(
                "pull law",
                max(
                    abs(
                        r["pull_N"]
                        - (
                            (2e6 + 2e5 * r["vn"]) * max(r["gap_m"], 0.0) ** 1.5
                            if r["beta"] and m["tension"]
                            else 0.0
                        )
                    )
                    for r in rows
                ),
                1e-10,
            )
            if tc is not None:
                i = next(j for j, r in enumerate(rows) if r["time_s"] == tc)
                add("sign change", not (rows[i - 1]["vn"] < 0 < rows[i + 1]["vn"]))
                add("rest at capture", abs(rows[i]["error_m"]) + abs(rows[i]["fixture_N"]), 1e-12)
    for key in ("center", "short", "slow_side"):
        series = sorted([m for m in table if m["key"] == key], key=lambda m: m["h_s"])
        a, b, c = series
        h = FINE
        add("step set", tuple(m["h_s"] for m in series) != STEPS[::-1])
        for field, tol in [
            ("capture_s", 2e-5),
            ("max_stroke", 1e-5),
            ("max_pull", 0.05),
            ("max_fixture_force", 0.01),
            ("max_stretch", 5e-6),
        ]:
            add("last step difference " + field, a[field] - b[field], tol)
        add(
            "energy refinement",
            not (a["max_energy_error"] < b["max_energy_error"] < c["max_energy_error"]),
        )
    key = "cross_case"
    add(
        "fixture reduces anchor motion",
        fine["center"]["end_anchor"] >= fine["adhesive"]["end_anchor"],
    )
    add("center opposing end loads", fine["center"]["end_pull"] + fine["center"]["end_fax"], 0.001)
    previous = ROOT / "results" / "buffer" / "metrics.csv"
    if previous.exists():
        with previous.open(encoding="utf-8-sig") as stream:
            ref = next(
                r
                for r in csv.DictReader(stream)
                if r["key"] == "normal" and float(r["h_s"]) == FINE
            )
        for field, base, tol in [
            ("max_pressure", "peak_N", 1e-5),
            ("max_stroke", "max_s_m", 1e-9),
            ("end_gap", "end_gap_m", 1e-8),
        ]:
            add("stage 3 " + field, fine["off"][field] - float(ref[base]), tol)
    save("checks.csv", checks)
    fails = [c for c in checks if not c["passed"]]
    summary = dict(
        runs=len(table),
        checks=len(checks),
        failures=fails,
        steps_s=STEPS,
        pychrono=ch.GetChronoVersion() if hasattr(ch, "GetChronoVersion") else "10.0.0",
        model="SMC Hertz + two-stage buffer + post-capture interface tension and 3D fixture",
        friction=0,
        kt_N_m=KA,
        ct_Ns_m=CA,
        TV_s=TV,
        TA_s=TA,
        vt_cap_m_s=VT_CAP,
        k_e=K_HERTZ,
        c_e=C_REF,
    )
    (OUT / "summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )
    print(f"{len(checks)-len(fails)}/{len(checks)} checks passed")
    for c in fails:
        print(c)
    return not fails


if __name__ == "__main__":
    raise SystemExit(0 if verify() else 1)
