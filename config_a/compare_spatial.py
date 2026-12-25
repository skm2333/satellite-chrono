"""Compare independently saved A4/A5 runs, without aligning event times."""
import numpy as np

from .compare import records, read
from .phase1 import digest, csv_file, json_file
from .phase4 import INPUT, OUT, REVISION, scenarios

LABELS=dict(contact_start_s="初触",pad_locked_s="垫锁止",capture_s="捕获",
    capture_vt_mps="过零切速",valve_complete_s="回程过渡完成",attachment_complete_s="完全接入",
    pressure_N="压力峰值",stroke_m="最大行程",pre_friction_N="捕获前切向力峰值",
    friction_N="全程切向力峰值",pre_moment_Nm="捕获前目标力矩峰值",
    robot_moment_Nm="机器人力矩峰值",target_moment_Nm="目标星力矩峰值",
    extra_moment_Nm="目标端附加力矩峰值",connection_N="固定力峰值",
    target_spin_radps="目标星角速率峰值",angle_rad="相对姿态变化峰值",
    pre_path_m="捕获前切向运动",pre_slip_m="捕获前实际滑移",slip_m="累计实际滑移",
    tangent_J="切向黏性耗散",slip_J="滑移耗散",impulse_Ns="合冲量模",
    final_normal_m="末态法向误差",final_tangent_m="末态切向误差",
    final_rate_mps="末态锚点误差速率",final_spin_radps="末态相对角速率",
    final_duration_s="末段连续达标时长")
COLUMNS=dict(normal_N="normal_force_n",friction_N="tangent_force_n",tangent_speed_mps="tangent_speed_mps",
    target_moment_Nm="target_moment_nm",robot_moment_Nm="robot_moment_nm",angle_rad="relative_angle_rad",
    relative_spin_radps="relative_spin_radps",stroke_m="stroke_m",normal_error_m="normal_error_m",
    tangent_error_m="tangent_error_m",connection_N="connection_force_n",connection_weight="connection_weight")


def history_errors(key,a,b):
    grid=np.arange(10001)*.001
    def table(rows):
        t=np.array([float(r["time_s"]) for r in rows])
        if t[0]!=0 or abs(t[-1]-10)>1e-9 or not np.all(np.diff(t)>0):
            raise ValueError("Invalid time axis")
        def sample(col):
            y=np.array([float(r[col]) for r in rows])
            if not np.isfinite(y).all():
                raise ValueError(col)
            return np.interp(grid,t,y)
        return sample
    s,t=table(a),table(b)
    def metric(name,d):
        return dict(case=key,field=name,max_abs=float(abs(d).max()),at_s=grid[abs(d).argmax()],
                    rmse=float(np.sqrt(np.mean(d*d))))
    for x,y in COLUMNS.items():
        yield metric(x,s(x)-t(y))
    for body in ("robot","target"):
        def q(sample):
            v=np.column_stack([sample(body+"_q"+k) for k in "wxyz"])
            return v/np.linalg.norm(v,axis=1)[:,None]
        p,r=q(s),q(t)
        r[(p*r).sum(axis=1)<0]*=-1
        yield metric(body+"_attitude_rad",4*np.arctan2(np.linalg.norm(p-r,axis=1),np.linalg.norm(p+r,axis=1)))


def budget(field,y):
    if field.endswith("_s"):
        return 5e-6
    if field.endswith("_m"):
        return 1e-6
    if field.endswith(("_mps","_radps")):
        return 1e-6
    return max(abs(y)*.001,1e-10)


def run():
    if read(OUT/"manifest.json")["input_sha256"]!=digest(INPUT):
        raise ValueError("Stale simulation")
    ref=OUT/"reference"
    index=read(ref/"manifest.json") if (ref/"manifest.json").exists() else None
    if index and (index["revision"]!=REVISION or index["input_sha256"]!=digest(INPUT)):
        raise ValueError("Rerun with -RefreshReference")
    checks,comparison,errors,timing=[],[],[],[]
    def check(name,value,tol=0.):
        checks.append(dict(case=key,step_us=step,check=name,error=float(value),
                           limit=tol,passed=bool(abs(value)<=tol)))

    for key,c,m,f,L in scenarios():
        folder=OUT/key
        runs=read(folder/"metrics.json")
        events=records(folder/"events.csv")
        history=records(folder/"history.csv")
        names=[e["event"] for e in events]
        for r in runs:
            step=r["step_s"]*1e6
            for field,limit in dict(momentum_Ns=1e-9,angular_Nms=1e-6,energy_J=1e-5,
                    root_mps=1e-10,couple_Nm=1e-11,power_W=1e-10,cap_N=1e-11,
                    normal_xi_m=1e-12,normal_ft_N=1e-10,off_N=0.,constraint_W=1e-12).items():
                check(field,r["checks"][field],limit)
            check("end_s",r["end_s"]-10,1e-10)
            check("valve_s",r["valve_complete_s"]-r["capture_s"]-L.valve_time,1e-10)
            check("attachment_s",r["attachment_complete_s"]-r["capture_s"]-L.attachment_time,1e-10)
            check("stroke",max(0.,r["stroke_m"]-m.max_stroke))
            check("nonnegative_dissipation",min(0.,min(r["losses_J"].values())))
            check("gate",int(r["capture_vt_mps"]>=L.capture_tangent_speed))
            check("stable",int(r["stable"]!=(key=="A4")))
            check("slide",int((r["slip_m"]>0)!=(key=="A5")))
        for name in ("contact_start","pad_locked","normal_zero","capture","valve_complete","attachment_complete"):
            check(name+"_count",names.count(name)-1)
        cap=events[names.index("capture")]
        check("velocity_crossing",int(not float(cap["prior_vn_mps"])<0<=float(cap["normal_speed_mps"])))
        check("capture_vn",float(cap["normal_speed_mps"]),1e-8)
        check("capture_force",float(cap["connection_N"]),1e-12)
        check("capture_gap",max(0.,float(cap["gap_m"])))
        check("regime_order",int([n for n in names if n.startswith("to_")]!=
                                 (["to_stick","to_slip"] if key=="A5" else [])))
        check("locked",int(any(v["locked"]!="1" for v in history if v["phase"] in ("E","H"))))
        check("friction_envelope",max(abs(float(v["cap_N"])-(1-float(v["connection_weight"]))*
              f.friction*max(float(v["normal_N"]),0.)) for v in history),1e-11)
        check("decay",int(any(v["regime"]!="off" for v in history if v["phase"]=="H")))
        check("slip_cap",max([abs(float(v["friction_N"])-float(v["cap_N"])) for v in history
                               if v["regime"]=="slip"] or [0.]),1e-10)
        check("sticking",max(float(v["slip_mps"]) for v in history if v["regime"]=="stick"))
        a=runs[-1]
        check("capture_refinement",a["capture_s"]-runs[-2]["capture_s"],5e-6)
        check("energy_refinement",int(not all(p["checks"]["energy_J"]>q["checks"]["energy_J"]
                                             for p,q in zip(runs,runs[1:]))))
        if not index:
            continue
        spec=read(ref/(key+".json"))
        if digest(ref/(key+".json"))!=index["results"][key] or digest(ref/(key+".csv"))!=spec["sha256"]:
            raise ValueError("Stale reference")
        b,high=spec["metrics"],spec["refined"]["metrics"]
        for label,source in (("default",b),("refined",high)):
            check(label+"_stability",int(a["stable"]!=source["stable"]))
        for r in runs:
            timing.append(dict(case=key,step_us=r["step_s"]*1e6,chrono_s=r["capture_s"],python_s=b["capture_s"],
                refined_s=high["capture_s"],delta_us=1e6*(r["capture_s"]-b["capture_s"]),
                refined_delta_us=1e6*(r["capture_s"]-high["capture_s"])))
        for field,title in LABELS.items():
            x,y,z=a[field],b[field],high[field]
            comparison.append(dict(case=key,field=field,title=title,chrono=x,python=y,delta=x-y,
                relative_pct=100*(x-y)/abs(y) if abs(y)>1e-10 else None,
                python_refined=z,refined_delta=x-z))
            check("default_"+field,x-y,budget(field,y))
            check("refined_"+field,x-z,budget(field,z))
        errors.extend(history_errors(key,history,records(ref/(key+".csv"))))
    for control in read(OUT/"controls.json"):
        active=control["mu"]>0
        key="lateral_mu_"+str(control["mu"])
        step=control["metrics"]["step_s"]*1e6
        ev={r["event"]:r for r in control["events"]}
        check("control_capture",int(("capture" in ev)!=active))
        check("control_rejection",int(("capture_rejected" in ev)==active))
        check("control_margin",int((ev["normal_zero"]["gate_margin_mps"]>0)!=active))
    extra=read(OUT/"three_axis.json")
    key="three_axis"
    step=extra["case"]["step"]*1e6
    m=extra["metrics"]
    check("fully_connected",int("attachment_complete_s" not in m))
    for name,peaks in extra["peak_abs"].items():
        check(name+"_all_axes",int(min(peaks)<=1e-8))
    for name,limit in dict(couple_Nm=1e-11,power_W=1e-10,angular_Nms=1e-6,energy_J=1e-5).items():
        check(name,m["checks"][name],limit)
    for file,table in (("checks",checks),("comparison",comparison),("capture_timing",timing),("history_errors",errors)):
        if table:
            csv_file(OUT/(file+".csv"),table)
    failed=[row for row in checks if not row["passed"]]
    summary=dict(checks=len(checks),failed=failed,compared=bool(comparison))
    json_file(OUT/"summary.json",summary)
    print(summary,flush=True)
    from .spatial_replay import publish
    publish(summary,comparison)
    if failed:
        raise SystemExit(1)


if __name__=="__main__":
    run()
