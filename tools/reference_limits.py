"""Only run inside the original v3.5 environment, separately from Chrono."""
from dataclasses import asdict, replace
from pathlib import Path
from hashlib import sha256
import sys
import json
import scipy
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
REF = ROOT.parent/"satellite-collision-simulator"
sys.path.insert(0,str(REF))
from satellite_collision.reference import ReferenceConfig, run_reference, MODEL_REVISION
import csv
from time import perf_counter

INPUT = ROOT/"cases/phase5.json"
OUT = ROOT/"results/config_a/phase5/reference"


def digest(p):
    return sha256(p.read_bytes()).hexdigest()


def summarize(result):
    h = result.history
    events = [(e.name,e.time) for e in result.events]
    ev = dict(reversed(events))
    i = (h.time_s-ev["normal_zero"]).abs().idxmin()
    before = h.iloc[:i+1]
    def vector(name):
        return h[[name+"_"+j for j in "xyz"]].to_numpy()
    def magnitude(name):
        return np.linalg.norm(vector(name),axis=1)
    # Exclude trapezoids across state jumps. In particular the accepted
    # contact_start sample may already have nonzero (right-limit) slip.
    j=(h.time_s-ev["contact_start"]).abs().idxmin()
    k=(h.time_s-ev.get("attachment_complete",ev.get("contact_end",result.config.end))).abs().idxmin()
    active=h.iloc[j:k+1]
    pre=h.iloc[j:i+1]
    slip=np.trapezoid(active.slip_mps,active.time_s)
    extra = np.cross(vector("connection_force_n"),vector("robot_anchor_m")-vector("target_anchor_m"))
    values = dict(contact_start_s=ev["contact_start"],pad_locked_s=ev["pad_locked"],
        capture_s=ev.get("capture"),valve_complete_s=ev.get("valve_complete"),
        attachment_complete_s=ev.get("attachment_complete"),normal_zero_s=ev["normal_zero"],
        contact_end_s=ev.get("contact_end"),stroke_upper_s=ev.get("stroke_upper"),
        zero_vt_mps=h.tangent_speed_mps[i],zero_gap_m=h.gap_m[i],
        margin_mps=result.config.capture_tangent_speed-h.tangent_speed_mps[i],
        stroke_hits=sum(k=="stroke_upper" for k,t in events),
        zero_count=sum(k=="normal_zero" for k,t in events),
        recontacts=sum(k=="contact_start" for k,t in events)-1,
        final_gap_m=h.gap_m.iloc[-1],final_vn_mps=h.normal_speed_mps.iloc[-1],
        stop_N=h.stroke_reaction_n.max(),extension_m=h.extension_m.max(),
        outcome="captured" if "capture" in ev else ("separated" if h.phase.iloc[-1]=="A" else "contact"),
        pressure_N=h.compression_n.max(),tension_N=max(0.,-h.normal_force_n.min()),
        stroke_m=h.stroke_m.max(),friction_N=h.tangent_force_n.max(),
        pre_friction_N=before.tangent_force_n.max(),pre_moment_Nm=before.target_moment_nm.max(),
        robot_moment_Nm=h.robot_moment_nm.max(),target_moment_Nm=h.target_moment_nm.max(),
        extra_moment_Nm=np.linalg.norm(extra,axis=1).max(),connection_N=h.connection_force_n.max(),
        target_spin_radps=magnitude("target_spin_radps").max(),angle_rad=h.relative_angle_rad.max(),
        slip_m=slip,pre_slip_m=np.trapezoid(pre.slip_mps,pre.time_s),
        raw_slip_m=np.trapezoid(h.slip_mps,h.time_s),
        raw_pre_slip_m=np.trapezoid(before.slip_mps,before.time_s),
        pre_path_m=np.trapezoid(pre.tangent_speed_mps,pre.time_s),
        slip_J=h.slip_integral_j.iloc[-1],tangent_J=h.tangent_integral_j.iloc[-1],
        impulse_Ns=magnitude("total_impulse_ns")[-1],final_normal_m=h.normal_error_m.iloc[-1],
        final_tangent_m=h.tangent_error_m.iloc[-1],final_rate_mps=h.error_rate_mps.iloc[-1],
        final_spin_radps=h.relative_spin_radps.iloc[-1], **asdict(result.stability))
    # The unbonded model has no attachment rest frame. Its error rate is NaN.
    # Keep all anchor-only fields absent from the physical comparison.
    if "capture" not in ev:
        for name in ("final_rate_mps","final_normal_m","final_tangent_m"):
            values[name]=None
    crossings=[]
    for name,time in events:
        if name!="normal_zero":
            continue
        row=h.iloc[(h.time_s-time).abs().argmin()]
        crossings.append(dict(time_s=time,gap_m=row.gap_m,vt_mps=row.tangent_speed_mps,
                              margin_mps=result.config.capture_tangent_speed-row.tangent_speed_mps))
    return dict(events=events,crossings=crossings,metrics=values,inputs=asdict(result.config))


def export():
    doc=json.loads(INPUT.read_text(encoding="utf8"))
    if doc["model_revision"]!=MODEL_REVISION or not doc["enable_capture"] or not doc["aim"]:
        raise ValueError("Expected official B4/B5/B6")
    OUT.mkdir(exist_ok=True,parents=True)
    archive=ROOT.parent/"毕设论文/v3.5仿真报告-20261220/data"
    batch=archive/(doc["archive"]["batch"]+".json")
    table=archive/"全工况指标.csv"
    rows=json.loads(batch.read_text(encoding="utf-8-sig"))["rows"]
    with table.open(encoding="utf-8-sig",newline="") as file:
        summary=list(csv.DictReader(file))
    cases={}
    for key,item in doc["cases"].items():
        ix=doc["archive"]["row"][key]-1
        rec=rows[ix]
        if (rec["label"]!=summary[ix]["工况"] or rec["key"]!=summary[ix]["索引"] or
                summary[ix]["批次"]!=batch.stem or
                rec["label"]!=("D1 速度与倾角 022" if key=="B6" else item["name"])):
            raise ValueError("Archived row mismatch")
        c=ReferenceConfig(**{k:tuple(v) if isinstance(v,list) else v for k,v in rec["config"].items()})
        if c.robot_position is not None or not c.enable_capture:
            raise ValueError("Invalid archived initial conditions")
        from reference_aim import axial
        c=axial(c,doc["robot_yaw_deg"].get(key,0))
        a=asdict(c)
        common=doc["common"]
        for role in ("target","robot"):
            for k,v in {**common[role],**item.get(role,{})}.items():
                if role=="robot" and k=="velocity":
                    np.testing.assert_allclose(np.linalg.norm(c.robot_velocity),np.linalg.norm(v))
                    continue
                if role=="robot" and k in ("position","quaternion"):
                    continue
                np.testing.assert_allclose(a[role+"_"+k],v,atol=1e-15,rtol=0)
        parameters={**doc["material"],**doc["connection"],**doc["tangent"],"initial_gap":doc["initial_gap"],
                    "guide_axis":common["guide_axis"],"target_normal":item.get("target_normal",common["target_normal"]),
                    "end":common["duration"]}
        for k,v in parameters.items():
            np.testing.assert_allclose(a[k],v,atol=1e-15,rtol=0)
        start=perf_counter()
        result=run_reference(c)
        info=summarize(result)
        info.update(runtime_s=perf_counter()-start,label=rec["label"],archive_key=rec["key"],row=ix+1)
        path=OUT/(key+".csv")
        cols=("time_s phase gap_m normal_speed_mps tangent_speed_mps stroke_m pad_m normal_force_n "
              "tangent_force_n slip_mps connection_force_n target_moment_nm robot_moment_nm "
              "relative_angle_rad normal_error_m tangent_error_m relative_spin_radps connection_weight stroke_reaction_n").split()
        for body in ("robot","target"):
            cols += [body+"_q"+j for j in "wxyz"]+[body+"_spin_radps_"+j for j in "xyz"]
        result.history[cols].to_csv(path,index=False,encoding="utf-8-sig")
        info["sha256"]=digest(path)
        print(key,info["crossings"],info["metrics"]["outcome"],flush=True)
        fine=replace(c,max_step=.0005,rtol=1e-9,atol=1e-11)
        start=perf_counter()
        info["refined"]=summarize(run_reference(fine))
        info["refined"]["runtime_s"]=perf_counter()-start
        print(key,"refined",info["refined"]["crossings"],flush=True)
        if key=="B6":
            cfg=replace(fine,method="Radau",end=.32,max_step=.00025)
            start=perf_counter()
            info["radau"]=summarize(run_reference(cfg))
            info["radau"]["runtime_s"]=perf_counter()-start
        cases[key]=info
        (OUT/(key+".json")).write_text(json.dumps(info,indent=2,allow_nan=False)+"\n",encoding="utf8")
    sources=[*sorted((REF/"satellite_collision").glob("*.py")),]
    manifest=dict(revision=MODEL_REVISION,input_sha256=digest(INPUT),scipy=scipy.__version__,
                  archive={p.name:digest(p) for p in (batch,table)},
                  sources={p.relative_to(REF).as_posix():digest(p) for p in sources},
                  results={k:digest(OUT/(k+".json")) for k in cases})
    (OUT/"manifest.json").write_text(json.dumps(manifest,indent=2)+"\n",encoding="utf8")


if __name__=="__main__":
    export()
