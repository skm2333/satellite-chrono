"""Compare two independently completed runs; no fitting or time shifting."""
import numpy as np
from .compare import read, records
from .phase1 import csv_file, json_file, digest
from .phase3 import OUT, INPUT, REVISION, scenarios

LABELS = dict(contact_start_s="初触",pad_locked_s="垫锁止",stroke_upper_s="首次触限",
              capture_s="捕获",valve_complete_s="回程过渡完成",attachment_complete_s="固定装置完全接入",
              capture_gap_m="捕获间隙",capture_stroke_m="捕获行程",pressure_N="压力峰值",
              tension_N="拉力峰值",extension_m="最大界面拉伸",stroke_m="最大行程",
              connection_N="固定装置力峰值",stop_N="止挡反力峰值",impulse_Ns="合冲量",
              final_stroke_m="末态行程",final_error_m="末态法向锚点误差",
              final_robot_v_mps="末态机器人速度",final_target_v_mps="末态目标星速度",
              stable_time_s="稳定起始",final_duration_s="末段连续达标时长")
FIELDS = dict(normal_speed_mps="normal_speed_mps",gap_m="gap_m",stroke_m="stroke_m",
              normal_N="normal_force_n",connection_x_N="connection_force_n_x",
              normal_error_m="normal_error_m",B="B",connection_weight="connection_weight",
              robot_v_mps="robot_velocity_mps_x",target_v_mps="target_velocity_mps_x")


def difference(key,a,b):
    grid=np.arange(10001)*.001

    def interpolate(rows,field):
        t=np.array([float(r["time_s"]) for r in rows])
        y=np.array([float(r[field]) for r in rows])
        if (not np.isfinite(y).all() or not np.all(np.diff(t)>0) or
                t[0]!=0 or abs(t[-1]-10)>1e-9):
            raise ValueError(field)
        return np.interp(grid,t,y)

    for name,field in FIELDS.items():
        d=interpolate(a,name)-interpolate(b,field)
        yield dict(case=key,field=name,max_abs=float(abs(d).max()),
                   at_s=grid[abs(d).argmax()],rmse=float(np.sqrt(np.mean(d*d))))


def run():
    manifest=read(OUT/"manifest.json")
    folder=OUT/"reference"
    ref=read(folder/"reference.json") if (folder/"reference.json").exists() else None
    if manifest["input_sha256"]!=digest(INPUT):
        raise ValueError("Chrono output is stale")
    if ref and (ref["revision"]!=REVISION or ref["input_sha256"]!=digest(INPUT)):
        raise ValueError("Refresh the reference with -RefreshReference")
    checks,comparison,timing,errors=[],[],[],[]
    for key,c,m,link in scenarios():
        path=OUT/key
        history=records(path/"history.csv")
        events=records(path/"events.csv")
        names=[e["event"] for e in events]
        runs=read(path/"metrics.json")
        fine=runs[2]

        def check(name,value,limit=0.):
            checks.append(dict(case=key,step_us=step,check=name,error=float(value),
                               limit=limit,passed=bool(abs(value)<=limit)))

        for r in runs:
            step=r["step_s"]*1e6
            z=r["zero"]
            check("upward_zero",int(not z["left_vn_mps"]<0<=z["right_vn_mps"]))
            check("capture_eligible",int(not link.eligible(r["capture_gap_m"],z["tangent_mps"])))
            check("contact_start",r["contact_start_s"]-1/6,1e-9)
            check("normal_zero_mps",r["capture_vn_mps"],1e-8)
            check("normal_decomposition",z["rigid_vn_mps"]+z["internal_mps"]-r["capture_vn_mps"],1e-10)
            check("valve_duration",r["valve_complete_s"]-r["capture_s"]-link.valve_time,1e-10)
            check("end_time",r["final"]["time_s"]-r["duration_s"],1e-10)
            check("pad_locked",r["final"]["pad_m"]-m.max_pad)
            check("stroke_limit",max(0,r["stroke_m"]-m.max_stroke))
            check("energy_J",r["energy_error_J"],.0002 if key=="A3" else .003)
            for k,tol in dict(momentum_error_Ns=1e-9,step_error_Ns=1e-11,root_error_mps=1e-10,
                              constraint_W=1e-12,geometry_error=1e-10,link_error_N=1e-9).items():
                check(k,r[k],tol)
            if r["duration_s"]==c.duration:
                check("attachment_duration",r["attachment_complete_s"]-r["capture_s"]-link.attachment_time,1e-10)
                check("locked_H",int(r["final"]["phase"]!="H" or not r["final"]["locked"]))
                check("stable",int(r["stable"]!=(key=="A3")))
                check("impulses",r["impulse_Ns"]-r["connection_impulse_Ns"]-r["contact_impulse_Ns"],1e-9)
                check("tension",int((r["tension_N"]>0)!=(key=="A6")))
        step=fine["step_s"]*1e6
        for k in ("contact_start","pad_locked","normal_zero","capture","valve_complete","attachment_complete"):
            check(k+"_count",names.count(k)-1)
        cap=events[names.index("capture")]
        for k in ("connection_x_N","normal_error_m","B","connection_weight"):
            check("capture_zero_"+k,float(cap[k]),1e-13)
        check("no_detachment",int(any(v["bonded"]!="1" for v in history
                                      if float(v["time_s"])>=fine["capture_s"])))
        check("valve_profile",max(abs(float(v["B"])-link.weights(float(v["time_s"]),fine["capture_s"])[0])
                                  for v in history),1e-12)
        check("attachment_profile",max(abs(float(v["connection_weight"])-
              link.weights(float(v["time_s"]),fine["capture_s"])[1]) for v in history),1e-12)
        check("capture_refinement_s",fine["capture_s"]-runs[-1]["capture_s"],5e-6)
        if key=="A6":
            wanted=["stroke_upper","capture","valve_complete","stroke_release","extension_start",
                    "stroke_zero","extension_end","stroke_zero","stroke_upper","attachment_complete"]
            check("stop_release_and_extension",int([n for n in names if n in wanted]!=wanted))
            check("negative_stroke",int(fine["min_stroke_m"]>=0))
        else:
            check("no_stop_or_tension",int(fine["stop_N"]!=0 or fine["extension_m"]!=0))
        if not ref:
            continue
        source=ref["cases"][key]
        if source["sha256"]!=digest(folder/(key+".csv")):
            raise ValueError("Changed reference history")
        b=source["metrics"]
        tc=dict(source["refined_events"])["capture"]
        for r in runs:
            timing.append(dict(case=key,step_us=r["step_s"]*1e6,chrono_s=r["capture_s"],
                        python_s=b["capture_s"],python_refined_s=tc,
                        delta_us=(r["capture_s"]-b["capture_s"])*1e6,
                        refined_delta_us=(r["capture_s"]-tc)*1e6))
        check("capture_vs_refined_s",fine["capture_s"]-tc,5e-6)
        check("same_stability",int(b["stable"]!=fine["stable"]))
        full=source["full_refined"]
        check("full_refined_stability",int(full["stable"]!=fine["stable"]))
        check("full_refined_capture_s",fine["capture_s"]-full["capture_s"],5e-6)
        for metric in ("capture_stroke_m","final_stroke_m","final_error_m"):
            check("full_refined_"+metric,fine[metric]-full[metric],1e-6)
        for field,title in LABELS.items():
            if field not in b or b[field] is None:
                continue
            x,y=fine[field],b[field]
            d=x-y
            comparison.append(dict(case=key,field=field,title=title,chrono=x,python=y,
                                   delta=d,python_full_refined=full.get(field),
                                   refined_delta=x-full[field] if full.get(field) is not None else None,
                                   relative_pct=100*d/abs(y) if abs(y)>1e-12 else None))
            if field.endswith("_s"):
                check("diff_"+field,d,.0001)
            elif field.endswith("_m"):
                check("diff_"+field,d,1e-6)
            else:
                check("relative_"+field,d/abs(y) if y else d,1e-3 if y else 1e-12)
        errors.extend(difference(key,history,records(folder/(key+".csv"))))
    for name,table in (("checks",checks),("comparison",comparison),
                       ("capture_timing",timing),("history_errors",errors)):
        if table:
            csv_file(OUT/(name+".csv"),table)
    failed=[r for r in checks if not r["passed"]]
    # Preserve default-solver discrepancies. A stroke warning can only be
    # isolated if the same metric passes against the tightened full run.
    alerts=[v for v in failed if v["check"] in ("diff_capture_stroke_m","diff_final_stroke_m")
            and any(r["case"]==v["case"] and r["check"]=="full_refined_"+v["check"][5:]
                    and r["passed"] for r in checks)]
    summary=dict(checks=len(checks),failed=failed,alerts=alerts,compared=bool(comparison))
    json_file(OUT/"summary.json",summary)
    print(summary,flush=True)
    if alerts:
        print("WARNING: default BDF stroke tolerance exceeded. See the full refined comparison.",flush=True)
    from .capture_replay import publish
    publish(summary,comparison)
    if len(failed)>len(alerts):
        raise SystemExit(1)


if __name__=="__main__":
    run()
