"""Phase-one benchmarks for configuration A. No reference solver or trajectory imports."""
import csv
import hashlib
import json
import platform
import sys
from dataclasses import asdict, replace
from pathlib import Path

import numpy as np
from numpy.linalg import norm

from .bodies import TwoBodies, pair
from .diagnostics import attitude_error, invariants, position_error, row
from .geometry import evaluate
from .scenarios import DEFAULT, REVISION, ROOT, load_cases


def load_law(case):
    data = case.load
    if data == {"type": "free"}:
        return ()
    if data["type"] == "pair":
        return pair(data["point"], data["force"])
    raise ValueError("Unsupported benchmark force")


def simulate(case):
    """The analytical benchmark uses a constant world point and axial force."""
    solver = TwoBodies(case)
    loads = load_law(case)
    start = state = solver.snapshot()
    p0, l0, e0 = invariants(case, start)
    spin = case.case_id == "spin"
    history, checks = [], []
    maxima = {}

    def check(key, value, limit, unit):
        checks.append(dict(case=case.case_id, step_s=case.step, quantity=key,
                           error=float(value), limit=float(limit), unit=unit,
                           passed=bool(np.isfinite(value) and abs(value) <= limit)))

    def record(key, value):
        if not np.isfinite(value):
            raise ValueError(f"Non-finite diagnostic {key}")
        maxima[key] = max(maxima.get(key, 0.), abs(float(value)))

    system = solver.system
    check("bodies", abs(system.GetNumBodies()-2), 0, "count")
    check("links", system.GetNumLinks(), 0, "count")
    check("fixed_or_collision", sum(b.IsFixed() or b.IsCollisionEnabled()
                                    for b in (solver.robot, solver.target)), 0, "count")
    if not spin:
        g0 = evaluate(case, start)
        check("initial_gap", abs(g0.gap-.05), 1e-12, "m")
        check("initial_offset", norm(g0.offset), 1e-12, "m")
        check("initial_vn", abs(g0.vn+case.robot.velocity[0]), 1e-12, "m/s")
    n = int(np.ceil(case.duration/case.step - 1e-12))
    for i in range(n+1):
        t = min(i * case.step, case.duration)
        if i:
            state = solver.step(t - (i-1)*case.step, loads)
        geo = evaluate(case, state)
        p, l, e = invariants(case, state)
        work = 0.
        record("time", t-state.time)
        record("contacts", system.GetNumContacts())
        record("linear", norm(p-p0))
        record("angular", norm(l-l0))
        for j, role in enumerate(("robot", "target")):
            b, spec = getattr(state, role), getattr(case, role)
            record("quaternion", norm(b.quaternion)-1.)
            force = np.array(loads[j].force) if loads else np.zeros(3)
            acc = force/spec.mass
            velocity = spec.velocity + acc*t
            position = spec.position + np.asarray(spec.velocity)*t + 0.5*acc*t*t
            record("velocity", position_error(b.velocity, velocity))
            record("position", position_error(b.position, position))
            if not spin:
                # Constant X forces keep each Y lever arm fixed. Initial axes are aligned.
                torque = -(loads[j].point[1] - spec.position[1])*force[0] if loads else 0.
                alpha = torque/spec.inertia[2]
                angle = 0.5*alpha*t*t
                expected = (np.cos(angle/2), 0., 0., np.sin(angle/2))
                record("orientation", attitude_error(b.quaternion, expected))
                record("omega", position_error(b.omega, (0., 0., alpha*t)))
                work += (force @ (np.asarray(spec.velocity)*t + .5*acc*t*t) + torque*angle)
                if i == 1 and loads:
                    record(role+"_accel", position_error(np.asarray(b.velocity)/t, acc))
                    record(role+"_alpha", position_error(np.asarray(b.omega)/t, (0, 0, alpha)))
            else:
                # Per-body spin invariants prevent drift of the lighter body being hidden.
                h0 = spec.tensor @ spec.omega
                h = spec.tensor @ b.omega
                record(role+"_spin_energy", abs(b.omega @ h - spec.omega @ h0)/(spec.omega @ h0))
                record(role+"_spin_L", norm(b.rotation() @ h - getattr(start, role).rotation() @ h0)/norm(h0))
        residual = e-e0-work
        record("work", residual)
        history.append(row(state, geo, norm(p-p0), norm(l-l0), e, residual))
    if case.case_id == "A1":
        check("end_x", abs(state.robot.position[0]+2.9), 1e-10, "m")
    if case.case_id == "approach":
        check("touch_time", abs(state.time-0.05/0.30), 1e-12, "s")
        check("touch_gap", abs(geo.gap), 1e-10, "m")
        check("early_penetration", max(0.,-min(r["gap_m"] for r in history)), 1e-10, "m")
    tolerances = {
        "time": (1e-10, "s"), "contacts": (0, "count"), "linear": (1e-9, "N s"),
        "angular": (0.001 if spin else 1e-9, "N m s"), "quaternion": (1e-10, "1"),
        "velocity": (1e-10, "m/s"), "omega": (1e-10, "rad/s"),
        "work": (1e-4 if spin else 1e-10, "J"),
        # First-order semi-implicit Euler has +a*t*h/2 position error for constant a.
        "position": (0.13*case.duration*case.step+1e-10 if loads else 1e-10, "m"),
        "orientation": (0.5*case.duration*case.step+1e-10 if loads else 1e-10, "rad"),
    }
    for role in ("robot","target"):
        tolerances[role+"_accel"] = (1e-9, "m/s2")
        tolerances[role+"_alpha"] = (1e-9, "rad/s2")
        tolerances[role+"_spin_energy"] = (5e-4, "1")
        tolerances[role+"_spin_L"] = (1e-3, "1")
    for key, value in maxima.items():
        check(key, value, *tolerances[key])
    return history, checks, maxima


def json_file(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False)+"\n", encoding="utf8")


def csv_file(path, rows):
    with path.open("w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def run():
    from .replay import publish
    out = ROOT / "results" / "config_a"
    out.mkdir(parents=True, exist_ok=True)
    engine = json.loads(next((Path(sys.prefix)/"conda-meta").glob("pychrono-*.json")).read_text())
    source = {p.relative_to(ROOT).as_posix(): digest(p)
              for directory in ("config_a", "config_a/view", "tests/config_a", "vendor")
              for p in sorted((ROOT/directory).iterdir()) if p.is_file()}
    manifest = dict(configuration="A", model_revision=REVISION, scenario_sha256=digest(DEFAULT),
                    source_sha256=source, python=platform.python_version(), numpy=np.__version__,
                    chrono=engine["version"], build=engine["build"], native_contacts=False,
                    integrator="EULER_IMPLICIT_LINEARIZED", units="SI")
    checks, convergence, samples, runs = [], [], {}, {}
    for key, case in load_cases().items():
        folder = out / key / "baseline"
        folder.mkdir(parents=True, exist_ok=True)
        series = []
        levels = (1, 2, 4) if key in ("central", "eccentric", "spin") else (1,)
        for div in levels:
            cfg = replace(case, step=case.step/div)
            h, tests, peaks = simulate(cfg)
            series.append(dict(step_s=cfg.step, **peaks))
            checks.extend(tests)
            runs.setdefault(key, []).append(dict(step_s=cfg.step, end=h[-1], maxima=peaks))
            print(key, cfg.step, "OK" if all(c["passed"] for c in tests) else "FAIL", flush=True)
        if len(series) > 1:
            for field in {"central":["position"], "eccentric":["position","orientation"],
                          "spin":["robot_spin_energy","robot_spin_L","target_spin_energy","target_spin_L"]}[key]:
                errors = [s[field] for s in series]
                ratio = max(y/x for x,y in zip(errors,errors[1:])) if min(errors[:-1])>0 else float("inf")
                convergence.append(dict(case=key, quantity=field, coarse=errors[0], middle=errors[1],
                                        fine=errors[2], max_ratio=ratio))
                checks.append(dict(case=key, step_s=cfg.step, quantity=field+"_ratio",
                                   error=ratio, limit=.6, unit="1", passed=ratio<=.6))
        csv_file(folder/"history.csv", h)
        csv_file(folder/"checks.csv", [c for c in checks if c["case"]==key])
        json_file(folder/"case.json", dict(configuration="A", model_revision=REVISION, units="SI", **asdict(cfg)))
        json_file(folder/"manifest.json", dict(**manifest, steps_s=[s["step_s"] for s in series],
                                               history_step_s=cfg.step))
        json_file(folder/"metrics.json", runs[key])
        stride = max(1, round(case.duration/600/cfg.step))
        samples[key] = (cfg, h[:-1:stride]+[h[-1]])
    csv_file(out/"checks.csv", checks)
    csv_file(out/"convergence.csv", convergence)
    failed = [c for c in checks if not c["passed"]]
    json_file(out/"summary.json", dict(**manifest, cases=len(samples), runs=sum(map(len,runs.values())),
                                        checks=len(checks), failures=failed))
    publish(out, samples, checks, convergence)
    print(f"{len(checks)-len(failed)}/{len(checks)} passed", out)
    for c in failed:
        print(c)
    if failed:
        raise SystemExit(1)


if __name__ == "__main__":
    run()
