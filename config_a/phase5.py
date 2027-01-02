"""Spatial B4/B5/B6 and independent controls, without imports from the reference."""
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace
from pathlib import Path
import sys
import json
from time import perf_counter

from .scenarios import ROOT, REVISION, load_cases
from .phase1 import digest,csv_file,json_file
from .geometry import aim, aim_axial
from .attachment import Connection
from .series import Material
from .friction import Friction,norm
from .spatial import Spatial
from .spatial_checks import Monitor

INPUT=ROOT/"cases/phase5.json"
OUT=ROOT/"results/config_a/phase5"


def scenarios():
    doc=json.loads(INPUT.read_text(encoding="utf8"))
    if not doc["aim"] or not doc["enable_capture"]:
        raise ValueError("Requires aimed initial conditions and capture")
    for key,c in load_cases(INPUT).items():
        if c.load["type"]!="spatial":
            raise ValueError(c.load)
        yield (key,aim_axial(c,doc["initial_gap"],doc["robot_yaw_deg"].get(key,0)),Material(**doc["material"]),
               Friction(**doc["tangent"]),Connection(**doc["connection"]))


class LimitMonitor(Monitor):
    """Keep every encounter and distinguish release from loss of contact."""
    def row(self,x):
        return dict(super().row(x),stop_N=x.f.stroke.reaction,
                    extension_m=max(0.,x.g.gap) if x.bonded else 0.,
                    bonded=int(x.bonded), contact_index=self.encounter)

    def __init__(self,sim):
        self.encounter=int(sim.contact)
        self.episodes=[]
        self.decisions=[]
        super().__init__(sim)

    def accept(self,old,mid,x,events):
        if "contact_start" in events:
            self.encounter+=1
            self.episodes.append(dict(index=self.encounter,start_s=x.time,end_s=None))
        if "contact_end" in events:
            self.episodes[-1]["end_s"]=x.time
        if "normal_zero" in events:
            vt=norm(x.f.vt)
            self.decisions.append(dict(index=self.encounter,time_s=x.time,prior_vn=old.f.vn,
                vn=x.f.vn,vt_mps=vt,gap_m=x.g.gap,margin_mps=self.sim.link.capture_tangent_speed-vt,
                decision="capture" if x.bonded else "reject",
                reason="eligible" if x.bonded else ("open" if x.g.gap>0 else "tangent_speed")))
        if not x.bonded and (x.weight or x.valve or norm(x.fa) or x.f.normal<0):
            raise ArithmeticError("Unbonded link or tensile load")
        if not x.bonded and x.g.gap>0 and norm(x.f.contact):
            raise ArithmeticError("Contact load in free flight")
        super().accept(old,mid,x,events)
        for k,v in (("stop_N",x.f.stroke.reaction),("extension_m",max(x.g.gap,0.) if x.bonded else 0.)):
            if v>self.maxima.get(k,-1.):
                self.maxima[k]=v
                self.peak_times[k]=x.time
                self.extrema[k]=self.row(x)
        if .095<x.time<.31 and x.time-self.rows[-1]["time_s"]>=5e-5-1e-12:
            self.rows.append(self.row(x))

    def finish(self):
        rows,events,r=super().finish()
        names=[e["event"] for e in events]
        zero=self.decisions[0] if self.decisions else {}
        r.update(stroke_hits=names.count("stroke_upper"),releases=names.count("stroke_release"),
                 zero_count=len(self.decisions),recontacts=max(0,self.encounter-1),
                 episodes=self.episodes,crossings=self.decisions,
                 zero_vt_mps=zero.get("vt_mps"),zero_gap_m=zero.get("gap_m"),
                 margin_mps=zero.get("margin_mps"),final_gap_m=self.sim.x.g.gap,
                 final_vn_mps=self.sim.x.f.vn,
                 outcome="captured" if self.sim.x.bonded else
                         ("contact" if self.sim.contact else "separated" if self.encounter else "free"))
        if not self.sim.x.bonded:
            # No capture or anchor frame. Keep the zero-crossing data separately.
            for field in ("capture_vt_mps","final_rate_mps","final_normal_m","final_tangent_m",
                          "pre_slip_m","pre_path_m","pre_friction_N","pre_moment_Nm"):
                r[field]=None
        return rows,events,r


def simulate(c,m,f,L):
    sim=Spatial(c,m,f,L)
    log=LimitMonitor(sim)
    start=perf_counter()
    while sim.x.time<c.duration-1e-12:
        t=sim.x.time
        h=c.step if t<.55 else 2*c.step if t<1.5 else min(.0004,6*c.step)
        end=min(c.duration,t+h)
        for _ in range(24):
            if end-sim.x.time<1e-14:
                break
            log.accept(*sim.advance(end))
        else:
            raise ArithmeticError(f"Repeated split at {t}")
    rows,events,r=log.finish()
    r["runtime_s"]=perf_counter()-start
    return rows,events,r


def compute(item):
    key,case,m,f,L=item
    folder=OUT/key
    folder.mkdir(parents=True,exist_ok=True)
    runs=[]
    for div in (1,2,4):
        c=replace(case,step=case.step/div)
        rows,events,r=simulate(c,m,f,L)
        runs.append(r)
        print(key,c.step,r["outcome"],r["normal_zero_s"],r["margin_mps"],
              r["stroke_hits"],r["stable"],r["checks"]["energy_J"],flush=True)
        json_file(folder/"metrics.json",runs)
    json_file(folder/"case.json",dict(configuration="A",model_revision=REVISION,units="SI",
              enable_capture=True,material=asdict(m),tangent=asdict(f),connection=asdict(L),**asdict(c)))
    csv_file(folder/"history.csv",rows)
    csv_file(folder/"events.csv",events)
    return runs


def run():
    engine=json.loads(next((Path(sys.prefix)/"conda-meta").glob("pychrono-*.json")).read_text())
    convergence=[]
    with ProcessPoolExecutor(max_workers=3) as pool:
        for runs in pool.map(compute,scenarios()):
            for r in runs:
                fields=("case step_s steps runtime_s contact_start_s pad_locked_s stroke_upper_s "
                        "normal_zero_s zero_vt_mps margin_mps capture_s contact_end_s outcome "
                        "attachment_complete_s pressure_N tension_N stop_N stroke_m stroke_hits releases "
                        "recontacts final_gap_m final_spin_radps stable").split()
                convergence.append({**{k:r.get(k) for k in fields},**r["checks"]})
    csv_file(OUT/"convergence.csv",convergence)
    from .boundary_probes import controls
    controls()
    sources={p.relative_to(ROOT).as_posix():digest(p) for d in ("config_a","config_a/view","tools",
             "vendor","tests/config_a") for p in sorted((ROOT/d).iterdir()) if p.is_file()}
    json_file(OUT/"manifest.json",dict(configuration="A",phase=5,model_revision=REVISION,
              input_sha256=digest(INPUT),source_sha256=sources,pychrono=engine["version"],
              build=engine["build"],python=sys.version.split()[0],native_contact=False,
              solver="HEUN",loads="midpoint wrenches",event_time_tol_s=1e-11,
              step_schedule="base to 0.55 s, 2x to 1.5 s, then min(6x,400 us)"))


if __name__=="__main__":
    run()
