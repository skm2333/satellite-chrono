"""Export an independent v3.5 reference in the original simulator environment."""
from dataclasses import asdict, replace
from hashlib import sha256
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT.parent/"satellite-collision-simulator"
sys.path.insert(0, str(BASE))
from satellite_collision.reference import ReferenceConfig, MODEL_REVISION, run_reference
import scipy

INPUT = ROOT/"cases/phase3.json"
OUT = ROOT/"results/config_a/phase3/reference"


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def export():
    OUT.mkdir(parents=True, exist_ok=True)
    doc = json.loads(INPUT.read_text("utf8"))
    assert doc["model_revision"] == MODEL_REVISION and doc["enable_capture"] is True
    results = {}
    for key, item in doc["cases"].items():
        common = doc["common"]
        params = dict(**doc["material"], **doc["connection"], end=common["duration"])
        for role in ("robot", "target"):
            for k,v in common[role].items():
                params[role+"_"+k] = tuple(v) if isinstance(v,list) else v
        for k in ("guide_axis","target_normal"):
            params[k] = tuple(common[k])
        params.update({k:v for k,v in item.get("load",{}).items() if k!="type"})
        config = ReferenceConfig(**params)
        if config != ReferenceConfig(max_stroke={"A3":.05,"A6":.01}[key]):
            raise ValueError("Unexpected formal case")
        result = run_reference(config)
        h = result.history
        ev = [(e.name,e.time) for e in result.events]
        cap = dict(ev)["capture"]
        ix = (h.time_s-cap).abs().idxmin()
        m = dict(contact_start_s=dict(ev)["contact_start"], pad_locked_s=dict(ev)["pad_locked"],
                 capture_s=cap, valve_complete_s=dict(ev)["valve_complete"],
                 attachment_complete_s=dict(ev)["attachment_complete"],
                 capture_gap_m=h.gap_m[ix], capture_vn_mps=h.normal_speed_mps[ix],
                 capture_stroke_m=h.stroke_m[ix], pressure_N=h.compression_n.max(),
                 tension_N=max(0.,-h.normal_force_n.min()), stroke_m=h.stroke_m.max(),
                 extension_m=h.extension_m.max(), connection_N=h.connection_force_n.max(),
                 stop_N=h.stroke_reaction_n.max(), final_error_m=h.normal_error_m.iloc[-1],
                 final_rate_mps=h.error_rate_mps.iloc[-1], final_stroke_m=h.stroke_m.iloc[-1],
                 final_robot_v_mps=h.robot_velocity_mps_x.iloc[-1],
                 final_target_v_mps=h.target_velocity_mps_x.iloc[-1],
                 impulse_Ns=-h.total_impulse_ns_x.iloc[-1], **asdict(result.stability))
        for event in ("stroke_upper","stroke_reverse"):
            if event in dict(ev):
                m[event+"_s"]=next(t for e,t in ev if e==event)
        print(key,ev,m,flush=True)
        path = OUT/(key+".csv")
        cols = ("time_s phase bonded locked B connection_weight gap_m normal_speed_mps "
                "stroke_m pad_m compression_n normal_force_n connection_force_n connection_force_n_x "
                "normal_error_m robot_velocity_mps_x target_velocity_mps_x").split()
        h[cols].to_csv(path,index=False,encoding="utf-8-sig")
        fine = replace(config,end=.42,max_step=.0001,rtol=1e-10,atol=1e-12)
        r = run_reference(fine)
        fine_events = [(e.name,e.time) for e in r.events]
        print(key,"refined",fine_events,flush=True)
        long_cfg=replace(config,max_step=.0005,rtol=1e-10,atol=1e-12)
        long_run=run_reference(long_cfg)
        long_tc=next(e.time for e in long_run.events if e.name=="capture")
        j=(long_run.history.time_s-long_tc).abs().idxmin()
        refined=dict(capture_s=long_tc,capture_stroke_m=long_run.history.stroke_m[j],
                     final_stroke_m=long_run.history.stroke_m.iloc[-1],
                     final_error_m=long_run.history.normal_error_m.iloc[-1],
                     **asdict(long_run.stability))
        print(key,"full refined",refined,flush=True)
        results[key] = dict(full_inputs=asdict(long_cfg),full_refined=refined,inputs=asdict(config),events=ev,metrics=m,sha256=digest(path),
                            refined_inputs=asdict(fine),refined_events=fine_events)
    info=dict(revision=MODEL_REVISION,scipy=scipy.__version__,input_sha256=digest(INPUT),
              solver_sha256={p.name:digest(p) for p in sorted((BASE/"satellite_collision").glob("*.py"))},
              cases=results)
    (OUT/"reference.json").write_text(json.dumps(info,indent=2,allow_nan=False)+"\n",encoding="utf8")


if __name__=="__main__":
    export()
