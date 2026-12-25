"""Create the standalone offline viewer exclusively from measured poses."""
from pathlib import Path
import json
from .scenarios import ROOT
from .visuals import visual_spec


def publish(out, samples, checks, convergence):
    view = Path(__file__).parent / "view"
    cases = {}
    axes = ("rx", "ry", "rz", "qw", "qx", "qy", "qz")
    fields = ["time_s","gap_m","vn_mps","robot_vx","target_vx",
              "robot_w_bodyz","angular_error_Nms","work_error_J"]
    fields += [f"{role}_{axis}" for role in ("robot","target") for axis in axes]
    for key, (case, rows) in samples.items():
        cases[key] = dict(name=case.name, duration=case.duration, load=case.load, step=case.step,
                          frames=[[float(f"{r[k]:.13g}") for k in fields] for r in rows])
    data = dict(cases=cases, checks=checks, convergence=convergence, shapes=visual_spec())
    page = (view/"phase1.html").read_text(encoding="utf8")
    page = page.replace("/*SHAPES*/", (view/"satellites.js").read_text(encoding="utf8"))
    page = page.replace("/*DATA*/", json.dumps(data, ensure_ascii=False, allow_nan=False, separators=(",",":")))
    page = page.replace("/*THREE*/", (ROOT/"vendor"/"three.min.js").read_text(encoding="utf8"))
    (out/"index.html").write_text(page, encoding="utf8")
