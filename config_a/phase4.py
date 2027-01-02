"""Spatial A4/A5 and independent controls, without imports from the reference."""
from dataclasses import asdict, replace
from pathlib import Path
import sys
import json
from time import perf_counter
import numpy as np

from .scenarios import ROOT, REVISION, load_cases
from .phase1 import digest,csv_file,json_file
from .geometry import aim, aim_axial
from .attachment import Connection
from .series import Material
from .friction import Friction,norm
from .spatial import Spatial
from .spatial_checks import Monitor

INPUT=ROOT/"cases/phase4.json"
OUT=ROOT/"results/config_a/phase4"


def scenarios():
    doc=json.loads(INPUT.read_text(encoding="utf8"))
    if not doc["aim"] or not doc["enable_capture"]:
        raise ValueError("Requires aimed initial conditions and capture")
    for key,c in load_cases(INPUT).items():
        if c.load["type"]!="spatial":
            raise ValueError(c.load)
        yield (key,aim_axial(c,doc["initial_gap"],doc["robot_yaw_deg"].get(key,0)),Material(**doc["material"]),
               Friction(**doc["tangent"]),Connection(**doc["connection"]))

def simulate(c,m,f,L):
    sim=Spatial(c,m,f,L)
    log=Monitor(sim)
    while sim.x.time<c.duration-1e-12:
        t=sim.x.time
        h=c.step if t<.55 else 2*c.step if t<1.5 else min(.0004,6*c.step)
        end=min(c.duration,t+h)
        for _ in range(20):
            if end-sim.x.time<1e-14:
                break
            log.accept(*sim.advance(end))
        else:
            raise ArithmeticError(f"Repeated split at {t}")
    return log.finish()


def run():
    engine=json.loads(next((Path(sys.prefix)/"conda-meta").glob("pychrono-*.json")).read_text())
    convergence=[]
    for key,case,m,f,L in scenarios():
        folder=OUT/key
        folder.mkdir(parents=True,exist_ok=True)
        runs=[]
        for div in (1,2,4):
            c=replace(case,step=case.step/div)
            start=perf_counter()
            rows,events,r=simulate(c,m,f,L)
            runs.append(r)
            print(key,c.step,round(perf_counter()-start,2),len(events),r.get("capture_s"),
                  r["slip_m"],r["final_spin_radps"],r["stable"],r["checks"],flush=True)
            fields=("case step_s steps end_s contact_start_s pad_locked_s capture_s capture_vt_mps "
                    "attachment_complete_s pressure_N friction_N pre_moment_Nm target_moment_Nm "
                    "extra_moment_Nm slip_m pre_slip_m slip_J angle_rad final_normal_m final_spin_radps stable").split()
            convergence.append({**{k:r.get(k) for k in fields},**r["checks"]})
            json_file(folder/"metrics.json",runs)
        json_file(folder/"case.json",dict(configuration="A",model_revision=REVISION,units="SI",
                  enable_capture=True,material=asdict(m),tangent=asdict(f),connection=asdict(L),**asdict(c)))
        csv_file(folder/"history.csv",rows)
        csv_file(folder/"events.csv",events)
    csv_file(OUT/"convergence.csv",convergence)
    controls=[]
    _,case,m,f,L=next(scenarios())
    for mu in (f.friction,0.):
        target=replace(case.target,contact=(-1.8,0.,0.),anchor=(-1.8,0.,0.))
        robot=replace(case.robot,velocity=(.3,.015,0.))
        c=aim(replace(case,case_id="lateral",name="切速门限对照",robot=robot,target=target,duration=.55,step=5e-5),.05,(0.,-.0025,0.))
        _,events,r=simulate(c,m,replace(f,friction=mu),L)
        controls.append(dict(mu=mu,case=asdict(c),metrics=r,events=events))
        print("15 mm/s",mu,[(e["event"],e["time_s"]) for e in events][:12],flush=True)
    json_file(OUT/"controls.json",controls)
    # Formal A4 and A5 both have planar symmetry. Excite all three axes too.
    t=replace(case.target,contact=(-1.8,.35,.19),anchor=(-1.8,.35,.19))
    c=aim_axial(replace(case,case_id="three_axis",name="三轴补充验证",target=t,
                  duration=3.6),.05,-8.5,4.)
    rows,events,r=simulate(c,m,f,L)
    axes={p:[max(abs(row[p+j]) for row in rows) for j in "xyz"]
          for p in ("extra_Nm_","target_spin","robot_spin")}
    json_file(OUT/"three_axis.json",dict(case=asdict(c),metrics=r,events=events,peak_abs=axes))
    sources={p.relative_to(ROOT).as_posix():digest(p) for d in ("config_a","config_a/view","tools",
             "vendor","tests/config_a") for p in sorted((ROOT/d).iterdir()) if p.is_file()}
    json_file(OUT/"manifest.json",dict(configuration="A",phase=4,model_revision=REVISION,
              input_sha256=digest(INPUT),source_sha256=sources,pychrono=engine["version"],
              build=engine["build"],python=sys.version.split()[0],native_contact=False,
              solver="HEUN",loads="midpoint wrenches",event_time_tol_s=1e-11,
              step_schedule="base to 0.55 s, 2x to 1.5 s, then min(6x,400 us)"))


if __name__=="__main__":
    run()
