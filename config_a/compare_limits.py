"""Validate event order before comparing SI metrics on the original time axes."""
from .compare import read, records
from .compare_spatial import LABELS, history_errors, budget
from .phase1 import csv_file, json_file, digest
from .phase5 import INPUT, OUT, REVISION, scenarios

FIELDS={**LABELS, "normal_zero_s":"法速过零", "zero_vt_mps":"过零切速",
        "margin_mps":"切速余量", "zero_gap_m":"过零间隙", "contact_end_s":"分离",
        "stroke_upper_s":"首次触限", "stop_N":"限位反力峰值", "extension_m":"最大拉伸",
        "final_gap_m":"末态间隙", "final_vn_mps":"末态法向速度"}
FIELDS.pop("capture_vt_mps")
EVENTS=("contact_start","pad_locked","stroke_upper","normal_zero","capture","capture_rejected",
        "contact_end","valve_complete","attachment_complete")
LIMITS=dict(momentum_Ns=1e-9,angular_Nms=1e-6,energy_J=1e-5,root_mps=1e-10,
            couple_Nm=1e-11,power_W=1e-10,cap_N=1e-10,normal_xi_m=1e-10,
            normal_ft_N=1e-10,off_N=0,constraint_W=0)


def run():
    if read(OUT/"manifest.json")["input_sha256"]!=digest(INPUT):
        raise ValueError("Stale simulation")
    ref=OUT/"reference"
    index=read(ref/"manifest.json") if (ref/"manifest.json").exists() else None
    if index and (index["revision"]!=REVISION or index["input_sha256"]!=digest(INPUT)):
        raise ValueError("Rerun with -RefreshReference")
    checks,comparison,errors,timing,boundary=[],[],[],[],[]

    def check(name,value,tol=0.):
        checks.append(dict(case=key,step_us=step,check=name,error=float(value),
                           limit=tol,passed=bool(abs(value)<=tol)))

    for key,case,material,_,link in scenarios():
        folder=OUT/key
        runs=read(folder/"metrics.json")
        events=records(folder/"events.csv")
        history=records(folder/"history.csv")
        # Regression expectations, independent of the simulated gate decision.
        captured,hits={"B4":(True,0),"B5":(True,2),"B6":(False,1)}[key]
        info=None
        if index:
            info=read(ref/(key+".json"))
            if (digest(ref/(key+".json"))!=index["results"][key] or
                    digest(ref/(key+".csv"))!=info["sha256"]):
                raise ValueError("Reference mismatch: "+key)
        for r in runs:
            step=r["step_s"]*1e6
            for field,limit in LIMITS.items():
                check(field,r["checks"][field],limit)
            check("full_duration",r["end_s"]-case.duration,1e-9)
            check("outcome",r["outcome"]!=("captured" if captured else "separated"))
            check("stroke_hits",r["stroke_hits"]-hits)
            check("zero_count",r["zero_count"]-1)
            check("recontacts",r["recontacts"])
            z=r["crossings"][0]
            check("closed_crossing",z["gap_m"]>0 or z["prior_vn"]>=0 or abs(z["vn"])>1e-8)
            check("gate",(z["vt_mps"]<link.capture_tangent_speed)!=captured)
            check("decision",z["decision"]!=("capture" if captured else "reject"))
            check("attachment",("attachment_complete_s" in r)!=captured)
            check("stroke_range",max(0.,-r["min_stroke_m"],r["stroke_m"]-material.max_stroke),1e-10)
            check("stable",r["stable"])
            if not captured:
                check("no_capture","capture_s" in r or z["reason"]!="tangent_speed")
                check("release_order",not z["time_s"]<r["stroke_release_s"]<r["contact_end_s"])
                for field in ("connection_N","tension_N","extension_m","extra_moment_Nm"):
                    check("inactive_"+field,r[field])
                check("separated",min(r["final_gap_m"],r["final_vn_mps"])<=0)
            for field in ("normal_zero_s","capture_s","contact_end_s"):
                if field not in r:
                    continue
                row=dict(case=key,step_us=step,event=field,chrono_s=r[field])
                for label in ("default","refined","radau"):
                    source=info if label=="default" else (info or {}).get(label)
                    t=source["metrics"][field] if source else None
                    row[label+"_s"]=t
                    row[label+"_delta_us"]=(r[field]-t)*1e6 if t is not None else None
                timing.append(row)
        check("converging_zero",abs(runs[2]["normal_zero_s"]-runs[1]["normal_zero_s"])>=
              abs(runs[1]["normal_zero_s"]-runs[0]["normal_zero_s"]))
        if not captured:
            tail=[p for p in history if float(p["time_s"])>r["contact_end_s"]]
            for field in ("normal_N","friction_N","connection_N","stop_N","bonded"):
                check("free_"+field,max(abs(float(p[field])) for p in tail))
        if not info:
            continue
        if not captured:
            check("no_anchor_metrics",any(r[k] is not None for k in
                  ("capture_vt_mps","final_normal_m","final_tangent_m","final_rate_mps")))
        seq=[(p["event"],float(p["time_s"])) for p in events if p["event"] in EVENTS]
        for label,source in [("default",info),("refined",info["refined"])]+(
                [("radau",info["radau"])] if "radau" in info else []):
            expected=[(n,t) for n,t in source["events"] if n in EVENTS]
            observed=seq
            if label=="radau":
                # Radau covers only the first .32 s, including B6 separation.
                observed=[e for e in seq if e[1]<=.32]
            check(label+"_event_order",[n for n,t in observed]!=[n for n,t in expected])
            for i,((n,t),(_,u)) in enumerate(zip(observed,expected)):
                tol=5e-5 if n=="contact_end" else 5e-4 if n=="stroke_upper" and t>1 else 5e-6
                check(f"{label}_{i}_{n}",t-u,tol)
            for name in (("outcome","zero_count") if label=="radau" else ("outcome","recontacts","stroke_hits","zero_count","stable")):
                check(label+"_"+name,r[name]!=source["metrics"][name])
            check(label+"_zero_vt",r["zero_vt_mps"]-source["metrics"]["zero_vt_mps"],1e-6)
        for field,title in FIELDS.items():
            y=info["metrics"][field]
            if y is None or (not captured and (field.startswith("pre_") or field=="final_duration_s")):
                continue
            x=r[field]
            fine=info["refined"]["metrics"][field]
            comparison.append(dict(case=key,field=field,title=title,chrono=x,python=y,delta=x-y,
                relative_pct=(x-y)/abs(y)*100 if y else None,python_refined=fine,refined_delta=x-fine))
            limit={"contact_end_s":5e-5,"final_gap_m":5e-4 if not captured else 1e-6}.get(field,budget(field,y))
            check("default_"+field,x-y,limit)
        errors.extend(e for e in history_errors(key,history,records(ref/(key+".csv")))
                      if captured or e["field"] not in ("normal_error_m","tangent_error_m"))

    refs={p["yaw_deg"]:p["events"] for p in read(ref/"probes.json")} if index else {}
    for p in read(OUT/"probes.json"):
        yaw=p["yaw_deg"]
        r=p["metrics"]
        step=r["step_s"]*1e6
        key="repeat" if yaw is None else f"yaw_{yaw}"
        expected=2 if yaw is None else 1
        check("encounters",len(r["episodes"])-expected)
        check("decisions",r["zero_count"]-expected)
        check("recontacts",r["recontacts"]+1-expected)
        prior=0
        for i,(ep,z) in enumerate(zip(r["episodes"],r["crossings"])):
            captured=yaw==5.167
            check("fresh_crossing",z["index"]!=i+1 or not prior<ep["start_s"]<z["time_s"])
            check("classification",(z["decision"]=="capture")!=captured or (z["margin_mps"]>0)!=captured)
            check("separation",(ep["end_s"] is None)!=captured)
            prior=ep["end_s"]
            row=dict(case=key,step_us=step,encounter=i+1,start_s=ep["start_s"],zero_s=z["time_s"],
                     vt_mps=z["vt_mps"],margin_mps=z["margin_mps"],decision=z["decision"],end_s=prior)
            if index:
                def event(name):
                    return [v for v in refs[yaw] if v["event"]==name][i]
                b=event("normal_zero")
                check("python_gate",b["margin_mps"]*z["margin_mps"]<=0)
                decision=event("capture" if captured else "capture_rejected")
                check("python_decision",decision["time_s"]-b["time_s"],1e-10)
                check("start",ep["start_s"]-event("contact_start")["time_s"],5e-6)
                check("zero",z["time_s"]-b["time_s"],5e-5 if yaw is None else 5e-6)
                check("vt",z["vt_mps"]-b["vt_mps"],1e-4 if yaw is None else 1e-7)
                end=None if captured else event("contact_end")["time_s"]
                if not captured:
                    check("end",prior-end,5e-5)
                row.update(python_start_s=event("contact_start")["time_s"],python_zero_s=b["time_s"],
                           python_margin_mps=b["margin_mps"],python_end_s=end)
            boundary.append(row)
    for file,table in (("checks",checks),("comparison",comparison),("event_timing",timing),
                       ("history_errors",errors),("boundary",boundary)):
        if table:
            csv_file(OUT/(file+".csv"),table)
    failed=[row for row in checks if not row["passed"]]
    summary=dict(checks=len(checks),failed=failed,compared=bool(comparison))
    json_file(OUT/"summary.json",summary)
    print(summary,flush=True)
    from .limits_replay import publish
    publish(summary,comparison)
    if failed:
        raise SystemExit(1)


if __name__=="__main__":
    run()
