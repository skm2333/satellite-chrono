"""Run the four benchmarks headlessly. Exit status 1 means a failed numerical check."""
import csv
import json
import math
import platform
import sys
from pathlib import Path

import cases
from report import write_report

HERE = Path(__file__).resolve().parent
OUT = HERE / "results"


def maximum(rows, key):
    return max(abs(r[key]) for r in rows)


def save_csv(name, rows):
    with (OUT / (name + ".csv")).open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


def evaluate(free, forces, springs, contacts):
    checks = []

    def check(case, quantity, error, limit, unit=""):
        checks.append(dict(case=case, quantity=quantity, value=error, limit=limit,
                           unit=unit, passed=bool(math.isfinite(error) and 0 <= error <= limit)))

    check("自由运动", "终止时间偏差", abs(free[-1]["t_s"] - 10), 1e-9, "s")
    check("自由运动", "最大位置误差", maximum(free, "position_error_m"), 1e-9, "m")
    check("自由运动", "最大速度误差", maximum(free, "velocity_error_m_s"), 1e-10, "m/s")
    check("自由运动", "目标星最大漂移", maximum(free, "target_drift_m"), 1e-10, "m")
    check("自由运动", "最大接触数", maximum(free, "contacts"), 0)
    check("自由运动", "最大接触力", maximum(free, "force_N"), 1e-10, "N")

    check("已知力与力矩", "平动加速度误差", maximum(forces, "a_error_m_s2"), 1e-8, "m/s²")
    check("已知力与力矩", "力矩误差", maximum(forces, "torque_error_Nm"), 1e-10, "N·m")
    check("已知力与力矩", "角加速度误差", maximum(forces, "alpha_error_rad_s2"), 1e-7, "rad/s²")

    fine = springs[-1]
    check("弹簧阻尼", "最细步长下最大位移误差", maximum(fine, "x_error_m"), 5e-5, "m")
    check("弹簧阻尼", "最细步长下最大速度误差", maximum(fine, "v_error_m_s"), 5e-4, "m/s")
    check("弹簧阻尼", "各步长最大横向漂移", max(maximum(g, "transverse_m") for g in springs), 1e-9, "m")
    check("弹簧阻尼", "最细步长下最大机械能误差",
          max(abs(r["energy_J"]-r["energy_ref_J"]) for r in fine), 5e-5, "J")
    for key, label in [("x_error_m", "位移"), ("v_error_m_s", "速度")]:
        errors = [maximum(g, key) for g in springs]
        check("弹簧阻尼", label+"误差未随步长减半而下降的次数",
              sum(b >= a for a, b in zip(errors, errors[1:])), 0)

    check("Hertz 压入", "有间隙时接触力", abs(contacts[0]["force_x_N"]), 1e-10, "N")
    check("Hertz 压入", "检测深度误差",
          max(abs(r["indent_m"]-r["measured_m"]) for r in contacts), 1e-7, "m")
    check("Hertz 压入", "有效半径误差",
          max(abs(r["radius_m"]-cases.RADIUS) for r in contacts[1:]), 1e-8, "m")
    check("Hertz 压入", "指令压入量对应的法向力相对误差", maximum(contacts, "relative_error"), 1e-3)
    check("Hertz 压入", "实测深度对应的力律误差", maximum(contacts, "law_error_N"), 1e-4, "N")
    check("Hertz 压入", "球受力方向及幅值误差",
          max(abs(r["force_x_N"]-r["force_N"]) for r in contacts), 1e-6, "N")
    check("Hertz 压入", "作用反作用残差", maximum(contacts, "reaction_error_N"), 1e-8, "N")
    check("Hertz 压入", "切向力峰值", maximum(contacts, "tangent_N"), 1e-8, "N")
    check("Hertz 压入", "取样时球速", maximum(contacts, "speed_m_s"), 1e-12, "m/s")
    return checks


def main():
    OUT.mkdir(exist_ok=True)
    meta = next((Path(sys.prefix) / "conda-meta").glob("pychrono-*.json"))
    package = json.loads(meta.read_text(encoding="utf-8"))
    print("PyChrono", package["version"], package["build"], "Python", platform.python_version())
    free = cases.free_motion()
    forces = cases.known_forces()
    springs = [cases.spring_damper(h) for h in cases.STEPS]
    contacts = cases.hertz()
    tables = dict(free_motion=free, known_forces=forces,
                  spring_damper=[r for g in springs for r in g], hertz=contacts)
    for name, rows in tables.items():
        if not all(math.isfinite(x) for row in rows for x in row.values()):
            raise ValueError(f"Non-finite value in {name}")
        save_csv(name, rows)
    checks = evaluate(free, forces, springs, contacts)
    save_csv("checks", checks)
    convergence = [dict(h_s=g[0]["h_s"], max_x_error_m=maximum(g, "x_error_m"),
                        max_v_error_m_s=maximum(g, "v_error_m_s")) for g in springs]
    save_csv("convergence", convergence)
    run = dict(python=platform.python_version(), platform=platform.system(),
               pychrono=package["version"], build=package["build"], sha256=package.get("sha256"),
               engine="ChSystemSMC", collision="Bullet", integrator="EULER_IMPLICIT_LINEARIZED",
               threads=1, model_reference="20261209-eq37-v2", young_modulus_Pa=cases.YOUNG,
               poisson_ratio=cases.POISSON, sphere_radius_m=cases.RADIUS,
               convergence=convergence, checks=checks, passed=all(c["passed"] for c in checks))
    (OUT / "summary.json").write_text(json.dumps(run, ensure_ascii=False, indent=2,
                                                allow_nan=False)+"\n", encoding="utf-8")
    write_report(OUT, run, free, forces, springs, contacts)
    for name in dict.fromkeys(c["case"] for c in checks):
        items = [c for c in checks if c["case"] == name]
        print(f"{name}  {sum(c['passed'] for c in items)}/{len(items)}")
        for c in items:
            if not c["passed"]:
                print("  FAIL", c["quantity"], c["value"], ">", c["limit"])
    print(OUT / "report.html")
    return 0 if run["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
