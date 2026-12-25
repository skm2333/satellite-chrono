"""Stage two: run independent Chrono calculations before any reference is read."""
from dataclasses import asdict, replace
from pathlib import Path
import json
import sys
from .advance import Motion
from .series import Material
from .scenarios import ROOT, REVISION, load_cases
from .phase1 import digest, csv_file, json_file

INPUT = ROOT/"cases/phase2.json"
OUT = ROOT/"results/config_a/phase2"
EVENT_FIELDS = "event time_s gap_m normal_speed_mps stroke_m pad_m pressure_N locked".split()


def scenarios():
    raw = json.loads(INPUT.read_text(encoding="utf8"))
    if raw["enable_capture"] is not False:
        raise ValueError("Stage 2 requires capture disabled")
    for key, c in load_cases(INPUT).items():
        if c.load["type"] != "series_normal":
            raise ValueError(c.load)
        material = Material(**{**raw["material"], **{k:v for k,v in c.load.items()
                                                   if k in raw["material"]}})
        yield key,c,material


def run():
    import csv
    engine = json.loads(next((Path(sys.prefix)/"conda-meta").glob("pychrono-*.json")).read_text())
    runs = {}
    for key, case, mat in scenarios():
        path = OUT/key
        path.mkdir(exist_ok=True, parents=True)
        runs[key] = []
        for div in ((1,2,4) if key in ("A2","short") else (1,)):
            c = replace(case, step=case.step/div)
            rows, events, metrics = Motion(c,mat).run()
            runs[key].append(metrics)
            print(key, c.step, "s", metrics["pressure_N"], "N",metrics["stroke_m"]*1e3,
                  "mm",len(events),"events",flush=True)
        json_file(path/"case.json",dict(configuration="A",model_revision=REVISION,
                                        units="SI",enable_capture=False,material=asdict(mat),**asdict(c)))
        csv_file(path/"history.csv", rows)
        with (path/"events.csv").open("w",newline="",encoding="utf-8-sig") as f:
            w = csv.DictWriter(f,fieldnames=EVENT_FIELDS)
            w.writeheader()
            w.writerows(events)
        json_file(path/"metrics.json", runs[key])
    keys = "case step_s steps contact_start_s pad_locked_s stroke_upper_s stroke_release_s stroke_reverse_s contact_end_s pressure_N pressure_peak_s stroke_m pad_m depth_m impulse_Ns stop_N max_energy_error_J momentum_error_Ns".split()
    csv_file(OUT/"convergence.csv", [{k:r.get(k) for k in keys} for seq in runs.values() for r in seq])
    source = {p.relative_to(ROOT).as_posix(): digest(p)
              for folder in ("config_a", "config_a/view", "tests/config_a", "tools", "vendor")
              for p in sorted((ROOT/folder).iterdir()) if p.is_file()}
    json_file(OUT/"manifest.json", dict(configuration="A",phase=2,model_revision=REVISION,
              pychrono=engine["version"],build=engine["build"],python=sys.version.split()[0],
              input_sha256=digest(INPUT),source_sha256=source,capture=False,native_contact=False,
              solver="EULER_IMPLICIT_LINEARIZED",tail_start_s=1.2,free_tail_step_factor=20,
              steps={k:[r["step_s"] for r in seq] for k,seq in runs.items()}))


if __name__ == "__main__":
    run()
