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
from experiments.catalog import configure, SINGLES

INPUT = ROOT/"cases/phase4.json"
OUT = ROOT/"results/config_a/phase4/reference"


def digest(p):
    return sha256(p.read_bytes()).hexdigest()


def summarize(result):
    h = result.history
    events = [(e.name,e.time) for e in result.events]
    ev = dict(events)
    i = (h.time_s-ev["capture"]).abs().idxmin()
    before = h.iloc[:i+1]
    def vector(name):
        return h[[name+"_"+j for j in "xyz"]].to_numpy()
    def magnitude(name):
        return np.linalg.norm(vector(name),axis=1)
    # Exclude trapezoids across state jumps. In particular the accepted
    # contact_start sample may already have nonzero (right-limit) slip.
    j=(h.time_s-ev["contact_start"]).abs().idxmin()
    k=(h.time_s-ev["attachment_complete"]).abs().idxmin()
    active=h.iloc[j:k+1]
    pre=h.iloc[j:i+1]
    slip=np.trapezoid(active.slip_mps,active.time_s)
    extra = np.cross(vector("connection_force_n"),vector("robot_anchor_m")-vector("target_anchor_m"))
    values = dict(contact_start_s=ev["contact_start"],pad_locked_s=ev["pad_locked"],
        capture_s=ev["capture"],valve_complete_s=ev["valve_complete"],
        attachment_complete_s=ev["attachment_complete"],capture_vt_mps=h.tangent_speed_mps[i],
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
    return dict(events=events,metrics=values,inputs=asdict(result.config))


def export():
    doc=json.loads(INPUT.read_text(encoding="utf8"))
    if doc["model_revision"]!=MODEL_REVISION or not doc["enable_capture"] or not doc["aim"]:
        raise ValueError("Expected official A4/A5")
    OUT.mkdir(exist_ok=True,parents=True)
    cases={}
    for key,item in doc["cases"].items():
        c=configure(asdict(ReferenceConfig(robot_position=None)),SINGLES[item["name"]])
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
        result=run_reference(c)
        info=summarize(result)
        path=OUT/(key+".csv")
        cols=("time_s phase gap_m normal_speed_mps tangent_speed_mps stroke_m pad_m normal_force_n "
              "tangent_force_n slip_mps connection_force_n target_moment_nm robot_moment_nm "
              "relative_angle_rad normal_error_m tangent_error_m relative_spin_radps connection_weight").split()
        for body in ("robot","target"):
            cols += [body+"_q"+j for j in "wxyz"]+[body+"_spin_radps_"+j for j in "xyz"]
        result.history[cols].to_csv(path,index=False,encoding="utf-8-sig")
        info["sha256"]=digest(path)
        print(key,info["events"][:8],info["metrics"],flush=True)
        fine=replace(c,max_step=.0005,rtol=1e-10,atol=1e-12)
        info["refined"]=summarize(run_reference(fine))
        print(key,"refined",info["refined"]["metrics"],flush=True)
        cases[key]=info
        (OUT/(key+".json")).write_text(json.dumps(info,indent=2,allow_nan=False)+"\n",encoding="utf8")
    sources=[*sorted((REF/"satellite_collision").glob("*.py")),REF/"case_inputs.py",REF/"experiments/catalog.py"]
    manifest=dict(revision=MODEL_REVISION,input_sha256=digest(INPUT),scipy=scipy.__version__,
                  sources={p.relative_to(REF).as_posix():digest(p) for p in sources},
                  results={k:digest(OUT/(k+".json")) for k in cases})
    (OUT/"manifest.json").write_text(json.dumps(manifest,indent=2)+"\n",encoding="utf8")


if __name__=="__main__":
    export()
