"""Post-processing only. No reference data is read by the time integrator."""
import csv
import json
import numpy as np

from .phase1 import csv_file, digest, json_file
from .phase2 import OUT, INPUT, REVISION, scenarios

TITLES = {
    "contact_start_s":"初触", "pad_locked_s":"垫锁止", "stroke_upper_s":"机构触限",
    "stroke_reverse_s":"机构换向", "contact_end_s":"分离", "pressure_N":"压力峰值",
    "pressure_peak_s":"压力峰值采样时刻","stroke_m":"最大行程","pad_m":"最大垫压缩",
    "depth_m":"最大压入","impulse_Ns":"接触冲量","stop_N":"机构止挡反力峰值",
    "final_robot_v_mps":"末态机器人速度","final_target_v_mps":"末态目标星速度",
    "final_stroke_m":"末态行程","final_pad_m":"末态垫压缩"
}


def read(path):
    return json.loads(path.read_text(encoding="utf8"))


def records(path):
    with path.open(encoding="utf-8-sig",newline="") as f:
        return list(csv.DictReader(f))


def timeseries(a, b):
    grid = np.arange(10001)*.001
    result = []
    def sample(rows, field):
        t = [float(r["time_s"]) for r in rows]
        if t[0] != 0 or abs(t[-1]-10)>1e-9 or min(np.diff(t))<=0:
            raise ValueError("Wrong A2 time axis")
        values = [float(r[field]) for r in rows]
        if not (np.isfinite(t).all() and np.isfinite(values).all()):
            raise ValueError(f"Non-finite data in A2 {field}")
        return np.interp(grid,t,values)

    fields = {"pressure_N":"compression_n", "pad_m":"pad_m","stroke_m":"stroke_m",
              "gap_m":"gap_m","robot_v_mps":"robot_velocity_mps_x","target_v_mps":"target_velocity_mps_x"}
    for key, ref in fields.items():
        diff = sample(a,key)-sample(b,ref)
        result.append(dict(field=key, max_abs=float(abs(diff).max()), at_s=grid[abs(diff).argmax()],
                           rmse=float(np.sqrt(np.mean(diff**2)))))
    return result


def run():
    manifest = read(OUT/"manifest.json")
    if manifest["input_sha256"] != digest(INPUT):
        raise ValueError("Stale Chrono inputs")
    ref_dir = OUT/"reference"
    reference = read(ref_dir/"reference.json") if (ref_dir/"reference.json").is_file() else None
    if reference and (reference["revision"]!=REVISION or reference["input_sha256"]!=digest(INPUT)
                      or reference["history_sha256"]!=digest(ref_dir/"A2.csv")):
        raise ValueError("Stale reference. Run with -RefreshReference")
    checks, comparisons, series_errors = [], [], []
    for key, case, mat in scenarios():
        path = OUT/key
        history, events = records(path/"history.csv"), records(path/"events.csv")
        seq = read(path/"metrics.json")
        fine = seq[-1]
        def check(name,value,limit=0.):
            checks.append(dict(case=key, step_us=r["step_s"]*1e6, check=name, error=float(value),
                               limit=limit, passed=bool(abs(value)<=limit)))
        for r in seq:
            for col, tol in (("momentum_error_Ns",1e-9), ("step_impulse_error_Ns",1e-11),
                             ("constraint_W",1e-12),("root_error_mps",1e-10),("geometry_error",1e-10)):
                check(col,r[col],tol)
            check("end_s",r["final"]["time_s"]-case.duration,1e-9)
            check("energy_J",r["max_energy_error_J"],
                  {"A2":.0002,"short":.003,"relax":1e-7,"idle":1e-14}[key])
            check("stroke_over_m",max(0,r["stroke_m"]-mat.max_stroke))
            if key in ("A2","short"):
                check("touch_s",r["contact_start_s"]-1/6,1e-9)
                check("permanent_set_m",r["final"]["pad_m"]-mat.max_pad)
                check("unloaded_N",r["final"]["pressure_N"])
                check("rebound",int(r["final"]["robot_v_mps"]>=0))
        check("stroke_under_m",min(0.,min(float(v["stroke_m"]) for v in history)))
        check("tension_N",min(0.,min(float(v["pressure_N"]) for v in history)))
        check("outside_N",max(abs(float(v["pressure_N"])) for v in history if float(v["gap_m"])>=0))
        check("pad_over_m",max(0.,max(float(v["pad_m"]) for v in history)-mat.max_pad))
        expected = {"A2":["contact_start","pad_locked","stroke_reverse","contact_end"],
                    "short":["contact_start","pad_locked","stroke_upper","stroke_release","contact_end"]}
        check("event_order",int([e["event"] for e in events]!=expected.get(key,[])))
        if key in expected:
            check("lock_drift_m",max(abs(float(v["pad_m"])-mat.max_pad) for v in history
                                    if float(v["time_s"])>=fine["pad_locked_s"]))
            for field in ("pressure_N","impulse_Ns","contact_end_s","max_energy_error_J"):
                v0,v1,v2=(x[field] for x in seq)
                check(field+"_refinement",abs(v2-v1)/abs(v1-v0),.7)
            if key=="short":
                check("hit_m",fine["stroke_m"]-mat.max_stroke)
                check("stop_load",int(fine["stop_N"]<=0 or fine["final"]["stroke_m"]>=mat.max_stroke))
            else:
                check("spare_stroke",int(fine["stroke_m"]>=mat.max_stroke or fine["stop_N"]!=0))
        else:
            check("no_pressure_N",fine["pressure_N"])
            check("unlocked",fine["final"]["locked"])
            if key=="relax":
                check("partial_unload",int(not 0<fine["final"]["pad_m"]<case.load["initial_pad"]))
            else:
                check("stationary_m",fine["pad_m"]+fine["stroke_m"])

        if reference and key!="idle":
            ref=reference["cases"][key]["metrics"]
            results={**fine, **{"final_"+k:v for k,v in fine["final"].items()}}
            for field,title in TITLES.items():
                if field not in results or field not in ref or results[field] is None:
                    continue
                x, y = results[field],ref[field]
                diff = x-y
                comparisons.append(dict(case=key,field=field,title=title,chrono=x,python=y,
                                        delta=diff,relative_pct=diff/abs(y)*100 if abs(y)>1e-12 else None,
                                        python_refined=reference["cases"]["A2_refined"]["metrics"].get(field)
                                        if key=="A2" else None))
                if field in ("pressure_N","stroke_m","impulse_Ns","final_robot_v_mps","final_target_v_mps"):
                    check("relative_"+field,diff/abs(y) if y else diff,1e-3 if y else 1e-12)
                elif field.endswith("_s") and field!="pressure_peak_s":
                    check("delta_"+field,diff,.0001)
                elif field in ("final_pad_m","final_stroke_m"):
                    check("delta_"+field,diff,1e-6)
            if key=="A2":
                series_errors=timeseries(history,records(ref_dir/"A2.csv"))
                csv_file(OUT/"history_errors.csv",series_errors)
    csv_file(OUT/"checks.csv",checks)
    if comparisons:
        csv_file(OUT/"comparison.csv",comparisons)
    failed=[c for c in checks if not c["passed"]]
    summary=dict(checks=len(checks),failed=failed,compared=bool(comparisons))
    json_file(OUT/"summary.json",summary)
    print("Phase 2",summary,flush=True)
    if failed:
        raise SystemExit(1)
    from .buffer_replay import publish
    publish(summary,comparisons)


if __name__=="__main__":
    run()
