"""Independent Chrono simulations, including a finer capture-only window."""
from dataclasses import replace, asdict
import json
from pathlib import Path
import sys
from time import perf_counter

from .scenarios import ROOT, REVISION, load_cases
from .phase1 import digest, csv_file, json_file
from .capture import CaptureMotion, TAIL_FACTOR, TAIL_START, TIME_TOL
from .series import Material
from .attachment import Connection

INPUT=ROOT/"cases/phase3.json"
OUT=ROOT/"results/config_a/phase3"


def scenarios():
    doc=json.loads(INPUT.read_text(encoding="utf8"))
    if doc["enable_capture"] is not True:
        raise ValueError("Capture must be enabled")
    for key,c in load_cases(INPUT).items():
        if c.load["type"]!="capture":
            raise ValueError(c.load)
        mat=Material(**{**doc["material"],**{k:v for k,v in c.load.items() if k!="type"}})
        yield key,c,mat,Connection(**doc["connection"])


def run():
    engine=json.loads(next((Path(sys.prefix)/"conda-meta").glob("pychrono-*.json")).read_text())
    convergence=[]
    baseline=[]
    for key,case,mat,link in scenarios():
        folder=OUT/key
        folder.mkdir(parents=True,exist_ok=True)
        runs=[]
        # Keep the phase-two stepping strategy as a short-window control.
        for div in (1,2,4):
            ctrl=replace(case,step=case.step/div,duration=.42)
            _,_,r=CaptureMotion(ctrl,mat,link,midpoint=False).run()
            baseline.append(dict(case=key,step_us=ctrl.step*1e6,capture_s=r["capture_s"]))
        for div in (1,2,4,8):
            c=replace(case,step=case.step/div,duration=.42 if div==8 else case.duration)
            start=perf_counter()
            rows,events,m=CaptureMotion(c,mat,link).run()
            print(key,c.step,round(perf_counter()-start,1),m["capture_s"],m["pressure_N"],
                  m["tension_N"],m["final_error_m"],m["energy_error_J"],
                  [(e["event"],round(e["time_s"],9)) for e in events][:20],flush=True)
            m["duration_s"]=c.duration
            runs.append(m)
            if div==4:
                json_file(folder/"case.json",dict(configuration="A",model_revision=REVISION,
                          units="SI",enable_capture=True,material=asdict(mat),connection=asdict(link),**asdict(c)))
                csv_file(folder/"history.csv",rows)
                csv_file(folder/"events.csv",events)
            fields=("case step_s duration_s steps contact_start_s pad_locked_s stroke_upper_s "
                    "capture_s capture_vn_mps valve_complete_s attachment_complete_s pressure_N "
                    "energy_error_J momentum_error_Ns").split()
            record={k:m.get(k) for k in fields}
            for k in "stroke_m tension_N extension_m connection_N final_error_m stable".split():
                record[k]=m[k] if div!=8 else None
            convergence.append(record)
        json_file(folder/"metrics.json",runs)
    csv_file(OUT/"convergence.csv",convergence)
    csv_file(OUT/"start_load.csv",baseline)
    sources={p.relative_to(ROOT).as_posix():digest(p)
             for d in ("config_a","config_a/view","tools","vendor","tests/config_a")
             for p in sorted((ROOT/d).iterdir()) if p.is_file()}
    json_file(OUT/"manifest.json",dict(configuration="A",phase=3,model_revision=REVISION,
              input_sha256=digest(INPUT),source_sha256=sources,pychrono=engine["version"],
              build=engine["build"],python=sys.version.split()[0],native_contact=False,
              solver="HEUN",loads="midpoint",tail_start_s=TAIL_START,
              tail_step_factor=TAIL_FACTOR,event_time_tol_s=TIME_TOL))


if __name__=="__main__":
    run()
