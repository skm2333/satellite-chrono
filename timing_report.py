"""Regression checks, pairwise effects and an offline timing diagnostic."""

import csv
import json
from pathlib import Path
from math import isfinite, hypot, log, pi, sqrt

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "results" / "timing"


def read(name):
    def number(value):
        if not value:
            return None
        try:
            return float(value)
        except ValueError:
            return value

    with (OUT / name).open(encoding="utf-8-sig") as f:
        return [{k: number(v) for k, v in row.items()} for row in csv.DictReader(f)]


def save(name, rows):
    with (OUT / name).open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, fieldnames=rows[0])
        w.writeheader()
        w.writerows(rows)


def main():
    c = read("chrono.csv")
    py = {r["name"]: r for r in read("python.csv")}
    ml = {(r["law"], r["floor"]): r for r in read("massless.csv")}
    lookup = {(r["name"], r["dt_us"]): r for r in c}
    p = py["v35"]
    stage = next(
        r for r in read("../capture/metrics.csv") if r["key"] == "center" and r["h_s"] == 25e-6
    )
    tests = []

    def check(case, test, value, limit):
        tests.append(
            dict(
                case=case,
                test=test,
                value=value,
                max_abs=limit,
                passed=isfinite(value) and abs(value) <= limit,
            )
        )

    def at(k, h=5):
        return lookup[k, h]

    def tc(k, h=5):
        return at(k, h)["tc_s"]

    def scale(r):
        m = r["head"]
        e = r["restitution"]
        return -log(e) / hypot(log(e), pi) * sqrt(m * 1000 / (1000 + m))

    for row in c:
        label = row["name"] + " @ " + str(row["dt_us"]) + " us"
        for field, limit in [
            ("max_vt", 1e-8),
            ("max_momentum_error", 1e-8),
            ("head_balance", 1e-7),
            ("kinematic_error", 1e-10),
        ]:
            check(label, field, row[field], limit)
        check(label, "first contact time", row["touch_s"] - 0.05 / 0.30, 1e-9)
        check(
            label,
            "upward zero in compression",
            int(
                not (
                    row["before_vn"] < 0 <= row["after_vn"]
                    and row["depth_m"] > 0
                    and row["tc_s"] > row["touch_s"]
                )
            ),
            0,
        )
        if row["name"].endswith("_fixedD"):
            check(label, "fixed damping coefficient", scale(row) - scale(at("base")), 1e-12)
    check("coverage", "unique rows", len(c) - len(lookup), 0)
    check("baseline", "stage 4 replay", tc("stage4", 25) - stage["capture_s"], 1e-10)
    check("baseline", "reported Python capture", p["tc_s"] - 0.38369533772708103, 1e-7)
    check("baseline", "fine step delta", tc("base", 2.5) - tc("base", 1.25), 1e-6)
    check(
        "baseline",
        "upper and lower stops",
        max(at("base")["pre_s_stop"], at("base")["pre_q_stop"]),
        1e-8,
    )
    check("baseline", "native force vs analytical control", tc("base") - tc("smooth"), 1e-6)
    check("baseline", "turning at original v3.5 material", tc("formula") - tc("base"), 2e-5)
    check(
        "baseline",
        "phase sequence",
        int(not (at("base")["pad_locked"] == 0 and p["lock_s"] < p["tc_s"])),
        0,
    )
    for name in ("no_stops", "floor05", "floor_low", "short10"):
        check(name, "vs 5 us baseline", tc(name) - tc("base"), 1e-9)
    for name in (
        "head02_eq19",
        "slider04_eq19",
        "light03_eq19",
        "light05_eq19",
        "light_eq19",
        "light_smooth",
        "formula",
    ):
        check(name, "step halving 1 to 0.5 us", tc(name, 1) - tc(name, 0.5), 2e-6)
    check("massless", "refined Python", ml["eq19", 0]["tc_s"] - py["refined"]["tc_s"], 1e-6)
    check(
        "massless",
        "refined Python zero damping",
        ml["none", 0]["tc_s"] - py["refined_none"]["tc_s"],
        1e-6,
    )
    check("massless", "pad locking", ml["eq19", 0]["lock_s"] - py["refined"]["lock_s"], 1e-7)
    check(
        "light",
        "same pressure law, small masses",
        tc("light_eq19", 0.5) - ml["eq19", 0.025]["tc_s"],
        5e-5,
    )
    check(
        "light", "multiple native candidates diagnosed", int(at("joint02", 0.5)["crossings"] < 2), 0
    )
    check("light", "single smooth candidate", at("light_smooth", 0.5)["crossings"] - 1, 0)
    save("checks.csv", tests)
    effects = []

    def compare(group, label, ref, sample, step):
        effects.append(
            dict(
                group=group,
                change=label,
                step_us=step,
                reference_s=ref,
                trial_s=sample,
                delta_ms=(sample - ref) * 1000,
            )
        )

    compare("跨模型", "第 4 阶段减 v3.5", p["tc_s"], tc("stage4", 25), 25)
    for group, items in [
        (
            "运动件质量",
            [
                ("head10", "只改变接触头至 10 g"),
                ("head300", "只改变接触头至 300 g"),
                ("slider20", "只改变滑块至 20 g"),
                ("slider600", "只改变滑块至 600 g"),
                ("half", "运动件均减半"),
                ("half_fixedD", "运动件均减半且保持有效阻尼系数"),
                ("double", "运动件均加倍"),
                ("joint10", "运动件均为原值的十分之一"),
            ],
        ),
        (
            "接触阻尼",
            [
                ("none", "关闭原生接触阻尼"),
                ("d95", "恢复系数 0.95"),
                ("d80", "恢复系数 0.80"),
                ("d50", "恢复系数 0.50"),
                ("smooth", "解析 Hertz 对照"),
                ("formula", "改用 v3.5 压入力"),
            ],
        ),
        (
            "限位处理",
            [
                ("no_stops", "禁用两级移动副止挡"),
                ("short10", "机构压缩上限 10 mm"),
                ("floor_low", "速率系数下限 1e-8"),
                ("floor05", "速率系数下限 0.05"),
                ("constant", "速率系数恒为 1"),
            ],
        ),
    ]:
        for name, label in items:
            compare(group, label, tc("base"), tc(name), 5)
    for name, label in [
        ("slider04_eq19", "滑块 0.4 g、接触头 100 g"),
        ("head02_eq19", "滑块 200 g、接触头 0.2 g"),
        ("light05_eq19", "滑块 1 g、接触头 0.5 g"),
        ("light03_eq19", "滑块 0.6 g、接触头 0.3 g"),
        ("light_eq19", "滑块 0.4 g、接触头 0.2 g"),
    ]:
        compare("同一压入力", label, tc("formula", 0.5), tc(name, 0.5), 0.5)
    for name, label, ref in [
        ("refined_none", "关闭接触阻尼，收紧容差", "refined"),
        ("short10", "机构压缩上限 10 mm", "v35"),
    ]:
        compare("原版 Python", label, py[ref]["tc_s"], py[name]["tc_s"], None)
    for law, floor, label in [
        ("hertz", 0, "保持基准有效阻尼的 Hertz 公式"),
        ("eq19", 0.025, "速率系数下限 0.025"),
    ]:
        compare("无惯性单轴对照", label, ml["eq19", 0]["tc_s"], ml[law, floor]["tc_s"], None)
    save("effects.csv", effects)
    trace = {}
    for key in (
        "v35",
        "base",
        "formula",
        "joint02",
        "light_smooth",
        "light_eq19",
        "head02_eq19",
        "light03_eq19",
    ):
        trace[key] = [
            [
                round(r["time_s"] * 1000, 7),
                round(r["vn"] * 1000, 8),
                round(r["pressure"], 7),
                round(r.get("pad_force", r["pressure"]), 7),
            ]
            for r in read(key + ".csv")
        ]
    failures = [r for r in tests if not r["passed"]]
    data = dict(
        checks=len(tests),
        failed=len(failures),
        chrono=len(c),
        references=len(py),
        reductions=len(ml),
        gap_ms=(p["tc_s"] - stage["capture_s"]) * 1000,
        stage_s=stage["capture_s"],
        v35_s=p["tc_s"],
        refined_s=py["refined"]["tc_s"],
        at_stage_vn=py["at_chrono"]["vn"],
        at_stage_F=py["at_chrono"]["pressure"],
    )
    print(len(tests) - len(failures), "/", len(tests), "passed")
    if failures:
        raise RuntimeError(failures)
    (OUT / "summary.json").write_text(
        json.dumps(data, indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )
    page = (ROOT / "timing_view.html").read_text(encoding="utf-8")
    bundle = dict(summary=data, series=trace, effects=effects)
    (OUT / "index.html").write_text(
        page.replace(
            "/*DATA*/",
            json.dumps(bundle, ensure_ascii=False, separators=(",", ":"), allow_nan=False),
        ),
        encoding="utf-8",
    )
    print(OUT / "index.html")


if __name__ == "__main__":
    main()
