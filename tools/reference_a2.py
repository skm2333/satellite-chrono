"""Run only under the independent v3.5 environment. Does not import PyChrono."""
from dataclasses import asdict
from pathlib import Path
import json
import sys
import hashlib

HERE = Path(__file__).resolve().parents[1]
REF = HERE.parent / "satellite-collision-simulator"
sys.path.insert(0, str(REF))
from satellite_collision.reference import ReferenceConfig, MODEL_REVISION, run_reference
import scipy


def export():
    source = HERE / "cases/phase2.json"
    data = json.loads(source.read_text("utf8"))
    if data["model_revision"] != MODEL_REVISION or data["enable_capture"] is not False:
        raise RuntimeError("Expected the v3.5 non-capture suite")
    out = HERE / "results/config_a/phase2/reference"
    out.mkdir(parents=True, exist_ok=True)
    cases = {}
    for name, key in (("A2","A2"), ("short","short"), ("relax","relax"), ("A2_refined","A2")):
        raw = data["cases"][key]
        params = dict(data["material"])
        for role in ("robot","target"):
            spec = {**data["common"][role], **raw.get(role,{})}
            params.update({role+"_"+k:tuple(v) if isinstance(v,list) else v for k,v in spec.items()})
        for field in ("guide_axis","target_normal"):
            params[field] = tuple(data["common"][field])
        params.update({k:v for k,v in raw.get("load",{}).items() if k!="type"})
        params.update(enable_capture=False, end=raw.get("duration", data["common"]["duration"]))
        if name.endswith("_refined"):
            params.update(max_step=.0005,rtol=1e-8,atol=1e-10)
        c = ReferenceConfig(**params)
        if name == "A2" and c != ReferenceConfig(enable_capture=False):
            raise ValueError("Input differs from default Python A2")
        result = run_reference(c)
        h = result.history
        if h.bonded.any() or h.connection_force_n.max() or h.tangent_force_n.max():
            raise ValueError("Unexpected non-normal load or capture")
        ev = [(e.name,e.time) for e in result.events]
        m = {k+"_s":t for k,t in ev}
        m.update(pressure_N=h.compression_n.max(), depth_m=h.penetration_m.max(),
                 pressure_peak_s=h.time_s[h.compression_n.idxmax()], pad_m=h.pad_m.max(),
                 stroke_m=h.stroke_m.max(), stroke_peak_s=h.time_s[h.stroke_m.idxmax()],
                 stop_N=h.stroke_reaction_n.max(), impulse_Ns=abs(h.total_impulse_ns_x.iloc[-1]),
                 final_robot_v_mps=h.robot_velocity_mps_x.iloc[-1],
                 final_target_v_mps=h.target_velocity_mps_x.iloc[-1],
                 final_pad_m=h.pad_m.iloc[-1], final_stroke_m=h.stroke_m.iloc[-1],
                 max_energy_error_J=h.energy_balance_j.abs().max())
        cases[name]=dict(inputs=asdict(c),events=ev,metrics=m)
        if name=="A2":
            h[["time_s","gap_m","normal_speed_mps","compression_n","stroke_m","pad_m",
               "robot_velocity_mps_x","target_velocity_mps_x","locked"]].to_csv(
                out/"A2.csv",index=False,encoding="utf-8-sig")
        print(name,ev,m,flush=True)
    def sha(path):
        return hashlib.sha256(path.read_bytes()).hexdigest()
    info = dict(revision=MODEL_REVISION,scipy=scipy.__version__,input_sha256=sha(source),
                solver_sha256={p.name:sha(p) for p in sorted((REF/"satellite_collision").glob("*.py"))},
                history_sha256=sha(out/"A2.csv"),cases=cases)
    (out/"reference.json").write_text(json.dumps(info,indent=2,allow_nan=False)+"\n",encoding="utf8")


if __name__ == "__main__":
    export()
