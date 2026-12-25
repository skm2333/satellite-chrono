"""Numerical regression tests and replay export for the two-stage mechanism."""

import csv
from dataclasses import asdict
import json
from pathlib import Path
import platform
import sys

from buffer_model import (
    Assembly,
    Config,
    END_TOL,
    Q_MAX,
    KS,
    CS,
    KQ,
    CQ,
    ETA0,
    EXP,
    RESTITUTION,
    MOUNT_X,
    V,
    mass_properties,
    part_list,
)
from buffer_motion import CASES, STEPS, FINE, simulate
from cases import ROBOT_INERTIA
from geometry import GAP, M_R, M_T, T_FACE, FOOT_BACK, RADIUS

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "results" / "buffer"
SENSITIVITY = (Config("half_mass", 0.30, mass_scale=0.5), Config("floor_05", 0.30, floor=0.05))
FIELDS = (
    "time_s",
    "base_x",
    "slider_x",
    "head_x",
    "target_x",
    "s_m",
    "q_m",
    "gap_m",
    "contact_N",
    "locked",
    "base_v",
    "slider_v",
    "head_v",
    "target_v",
)


def save(name, rows):
    with (OUT / (name + ".csv")).open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


def check(checks, cfg, h):
    def record(label, error, limit=0):
        value = abs(error)
        checks.append(
            dict(
                case=cfg.key,
                step_s=h,
                quantity=label,
                error=value,
                tolerance=limit,
                passed=value <= limit,
            )
        )

    return record


def lower_stop(h, checks):
    """Apply a known 0.1 N pull to the head at both zero strokes."""
    cfg = Config("pull", 0.0)
    rig = Assembly(cfg)
    index = rig.head.AddAccumulator()
    rig.head.AccumulateForce(index, V(0.1, 0, 0), rig.head.GetPos(), False)
    excursion = 0.0
    for _ in range(round(0.01 / h)):
        rig.step(h)
        state = rig.state()
        excursion = max(excursion, abs(state[4]), abs(state[5]))
    rs = rig.gs.GetReaction2().force.z
    rq = rig.gq.GetReaction2().force.z
    mr, ms, _ = rig.masses[:3]
    test = check(checks, cfg, h)
    test("零位行程 / m", excursion, 1e-9)
    test("整体速度 / (m/s)", max(abs(v - 0.1 * 0.01 / M_R) for v in state[7:10]), 1e-9)
    test("机构零位反力 / N", rs + mr * 0.1 / M_R, 1e-6)
    test("垫零位反力 / N", rq + (mr + ms) * 0.1 / M_R, 1e-6)
    return dict(
        h_s=h,
        pull_N=0.1,
        max_excursion_m=excursion,
        s_reaction_N=rs,
        q_reaction_N=rq,
        base_v=state[7],
        slider_v=state[8],
        head_v=state[9],
    )


def validate(cfg, m, checks):
    h = m["h_s"]
    test = check(checks, cfg, h)
    props = mass_properties(cfg)
    test("总质量 / kg", sum(p[0] for p in props) - M_R, 1e-12)
    test("组合质心 / m", sum(p[0] * p[1] for p in props) / M_R, 1e-12)
    for axis in range(3):
        inertia = sum(j[axis] + (mass * x * x if axis else 0.0) for mass, x, j in props)
        test("初始惯量 " + "XYZ"[axis] + " / (kg m²)", inertia - ROBOT_INERTIA[axis], 1e-12)
    for key, tol in (
        ("s_violation_m", 1e-8),
        ("q_violation_m", 1e-8),
        ("bal_error_N", 1e-6),
        ("pair_error_N", 1e-8),
        ("momentum_error_Ns", 1e-8),
        ("spin_rad_s", 1e-6),
        ("lateral_m_s", 1e-6),
    ):
        test(key, m[key], tol)
    test("能量残差峰值占初始机械能比例", m["max_residual_J"] / m["initial_energy_J"], 0.01)
    test("接触冲量与目标星动量增量 / (N s)", m["impulse_Ns"] - M_T * m["end_target_v"], 1e-8)
    test("两级阻尼均耗能", int(min(m["s_damping_J"], m["q_damping_J"]) <= 0))
    if cfg.speed == 0:
        test("无外部接触", m["geo_episodes"])
        test("未触顶可卸载", int(not (0 <= m["end_q_m"] < m["initial_q_m"] < Q_MAX)))
        test("未提前锁止", int(m["end_locked"] or m["q_limit_s"] is not None))
        return
    test("初触 / s", m["geo_touch_s"] - GAP / cfg.speed, 1e-8)
    test("离开目标面", int(not (m["geo_last_end_s"] > m["geo_touch_s"] and m["end_gap_m"] > 0)))
    test("达到垫上限 / m", m["max_q_m"] - Q_MAX, 1e-8)
    test("到达上限后才锁止", int(m["end_locked"] != cfg.lock_pad))
    if cfg.lock_pad:
        test("锁止与首次触顶同时", m["lock_s"] - m["q_limit_s"])
        test("全过程锁止漂移 / m", m["lock_drift_m"], 1e-8)
        test("卸载后保留压缩 / m", m["end_q_m"] - Q_MAX, 1e-8)
        test("锁止后机构继续运动", int(m["max_s_time_s"] <= m["lock_s"]))
    else:
        test("可逆对照垫卸载", int(m["end_q_m"] >= Q_MAX - 1e-4))
    test("机构实际回程", int(m["max_s_m"] - m["end_s_m"] < 0.001))
    if cfg.key in ("short", "fast"):
        test("机构触限 / m", m["max_s_m"] - cfg.limit, 1e-8)
        test(
            "止挡建立并释放",
            int(
                not (m["stop_s"] < m["release_s"] < m["duration_s"] and m["s_stop_impulse_Ns"] > 0)
            ),
        )
    else:
        test("保留机构行程余量", int(m["stop_s"] is not None or m["max_s_m"] >= cfg.limit))


def verify_steps(cfg, group, checks):
    test = check(checks, cfg, FINE)
    prev, fine = group[-2:]
    for key, tol in (("peak_N", 0.02), ("max_s_m", 0.002), ("impulse_Ns", 0.005)):
        test("末两档相对差 " + key, fine[key] / prev[key] - 1, tol)
    for key in ("lock_s", "stop_s", "release_s", "geo_last_end_s"):
        if fine[key] is not None:
            test("末两档时差 / s " + key, fine[key] - prev[key], 0.001)
    if fine["stop_s"] is not None:
        test(
            "止挡冲量末两档相对差", fine["s_stop_impulse_Ns"] / prev["s_stop_impulse_Ns"] - 1, 0.01
        )


def write_results():
    OUT.mkdir(parents=True, exist_ok=True)
    checks, metrics, all_events = [], [], []
    save("zero_stop", [lower_stop(h, checks) for h in STEPS])
    for cfg in (*CASES, *SENSITIVITY, Config("partial", 0)):
        group = []
        for h in STEPS:
            m, series, events = simulate(
                cfg, h, keep=h == FINE, preload=0.003 if not cfg.speed else 0.0
            )
            validate(cfg, m, checks)
            metrics.append(m)
            group.append(m)
            if h == FINE:
                save(cfg.key, series)
                all_events.extend(
                    dict(case=cfg.key, time_s=t, event=name, sequence=n) for t, name, n in events
                )
        if cfg.speed:
            verify_steps(cfg, group, checks)
        print(
            f"{cfg.key:12}  peak {m['peak_N']:.4f} N   max s {1000*m['max_s_m']:.6f} mm"
            f"   end q {1000*m['end_q_m']:.6f} mm",
            flush=True,
        )
    normal, rev = [
        next(r for r in metrics if r["key"] == key and r["h_s"] == FINE)
        for key in ("normal", "reversible")
    ]
    check(checks, CASES[0], FINE)(
        "锁止开关对照的末态差超过 1 mm", int(normal["end_q_m"] - rev["end_q_m"] <= 0.001)
    )
    save("metrics", metrics)
    save("events", all_events)
    save("checks", checks)
    meta = json.loads(
        next((Path(sys.prefix) / "conda-meta").glob("pychrono-*.json")).read_text(encoding="utf-8")
    )
    summary = dict(
        pychrono=meta["version"],
        build=meta["build"],
        python=platform.python_version(),
        method="Bullet, SMC Hertz, Euler implicit linearized, PSOR (120 iterations max)",
        model="normal contact only, two-stage buffer, capture disabled",
        restitution=RESTITUTION,
        stroke_spring=KS,
        stroke_damping=CS,
        q_limit=Q_MAX,
        q_spring=KQ,
        q_damping_base=ETA0,
        q_damping_coeff=CQ,
        exponent=EXP,
        limit_tol=END_TOL,
        steps_s=STEPS,
        duration_s=normal["duration_s"],
        runs=len(metrics) + len(STEPS),
        checks=len(checks),
        failures=[c for c in checks if not c["passed"]],
        baseline_mass_offset_inertia=mass_properties(CASES[0]),
    )
    (OUT / "summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, allow_nan=False, indent=2) + "\n", encoding="utf-8"
    )
    print(len(checks) - len(summary["failures"]), "/", len(checks), "checks passed")
    for failure in summary["failures"]:
        print(failure)
    return not summary["failures"]


def publish():
    """Build a standalone HTML file; decimation never drives performance metrics."""
    summary = json.loads((OUT / "summary.json").read_text(encoding="utf-8"))

    def read(name):
        with (OUT / (name + ".csv")).open(encoding="utf-8-sig") as f:
            return list(csv.DictReader(f))

    def numeric(v):
        if not v:
            return None
        if v in ("True", "False"):
            return v == "True"
        try:
            return float(v)
        except ValueError:
            return v

    metrics = [{k: numeric(v) for k, v in row.items()} for row in read("metrics")]
    scenes = []
    for cfg in CASES:
        series = read(cfg.key)
        values = [[round(float(row[key] or 0), 11) for key in FIELDS] for row in series]
        group = [m for m in metrics if m["key"] == cfg.key]
        scenes.append(dict(stats=group[-1], steps=group, series=values))
    parts = {name: [asdict(p) for p in items] for name, items in part_list(CASES[0]).items()}
    data = dict(
        summary=summary,
        parts=parts,
        scenes=scenes,
        face=T_FACE,
        foot_back=FOOT_BACK,
        radius=RADIUS,
        mount=MOUNT_X - mass_properties(CASES[0])[0][1],
    )
    page = (ROOT / "buffer_replay.html").read_text(encoding="utf-8")
    library = (ROOT / "vendor/three.min.js").read_text(encoding="utf-8")
    license_text = (ROOT / "vendor/LICENSE").read_text(encoding="utf-8")
    page = page.replace("/*VISUALS*/", (ROOT / "satellites.js").read_text(encoding="utf-8"))
    page = page.replace("/*LIBRARY*/", "/*\n" + license_text + "\n*/\n" + library)
    page = page.replace(
        "/*DATA*/", json.dumps(data, allow_nan=False, ensure_ascii=False, separators=(",", ":"))
    )
    (OUT / "index.html").write_text(page, encoding="utf-8")
    print(OUT / "index.html")


if __name__ == "__main__":
    ok = write_results()
    publish()
    sys.exit(0 if ok else 1)
