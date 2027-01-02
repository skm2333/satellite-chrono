"""Assemble the five saved verification runs without running or changing their solvers."""
from dataclasses import asdict, replace
from math import dist, degrees, atan2, isfinite
import csv
import json

from .paper_figures import create
from .incidence import angles
from .scenarios import Case, BodySpec
from .phase1 import digest, csv_file, json_file
from .scenarios import ROOT, REVISION
from .visuals import robot_hull, target_hull, cyl, box

BASE = ROOT / "results/config_a"
OUT = BASE / "phase6"
VIEW = ROOT / "config_a/view"
CASES = dict(A2=2, A3=3, A4=4, A5=4, A6=3, B4=5, B5=5, B6=5)
STAGES = ["自由刚体与载荷", "两级缓冲", "捕获与并联连接", "偏心碰撞与摩擦", "触限与捕获边界"]


def require(ok, message):
    if not ok:
        raise ValueError(message)


def read(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def rows(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        yield from csv.DictReader(stream)


def phase(n):
    return BASE if n==1 else BASE / f"phase{n}"


def audit(n):
    path = phase(n)
    summary = read(path/"summary.json")
    meta = summary if n==1 else read(path/"manifest.json")
    fingerprint = meta["scenario_sha256" if n==1 else "input_sha256"]
    require(meta["model_revision"] == REVISION and meta["configuration"]=="A" and
            fingerprint == digest(ROOT/f"cases/phase{n}.json"), f"Stale phase {n} inputs")
    checks = list(rows(path/"checks.csv"))
    failed = [r for r in checks if r["passed"]!="True"]
    recorded = summary["failures" if n==1 else "failed"]
    require(len(checks)==summary["checks"] and len(failed)==len(recorded)
            and (n==1 or summary["compared"]), f"Incomplete phase {n}")
    for r in checks:
        require((abs(float(r["error"])) <= float(r["limit"])) == (r["passed"]=="True"),
                f"Inconsistent check {r}")
    return dict(phase=n,topic=STAGES[n-1],checks=len(checks),passed=len(checks)-len(failed),
                failed=len(failed)), [dict(phase=n,**v) for v in failed]


def pose(row, name):
    if name+"_x_m" in row:  # Phases 2/3 have only axial motion.
        return [float(row[name+"_x_m"]),0,0,1,0,0,0]
    return [float(row[name+"_"+k]) for k in ("rx","ry","rz","qw","qx","qy","qz")]


def frames(path, keep):
    result = []
    prev = -1.
    for row in rows(path):
        t = float(row["time_s"])
        require(t>prev, f"Non-monotonic history in {path}")
        prev = t
        dt = .00015 if .09<t<.55 else .001 if t<1 else .005
        if result and t-result[-1][0]<dt-1e-10 and t not in keep and t<9.999999999:
            continue
        values = [t,*pose(row,"robot"),*pose(row,"target")]
        for field in ("stroke_m","pad_m","normal_N","tangent_speed_mps","connection_weight",
                      "gap_m","normal_speed_mps","friction_N","connection_N","relative_spin_radps"):
            fallback = {"normal_N":"pressure_N","connection_N":"connection_x_N"}.get(field)
            val = float(row.get(field,row.get(fallback,0)))
            values.append(abs(val) if field=="connection_N" else val)
        require(all(map(isfinite,values)),f"Invalid samples in {path}")
        result.append([round(x,12) for x in values])
    require(result[0][0]==0 and abs(result[-1][0]-10)<1e-8, f"Incomplete {path}")
    return result


def case_data(key,n):
    path=phase(n)
    d=path/key
    c=read(d/"case.json")
    m=next(v for v in read(d/"metrics.json") if abs(v["step_s"]-25e-6)<1e-12)
    require(c["case_id"]==key and c["model_revision"]==REVISION and c["step"]==m["step_s"]
            and c["enable_capture"]==(key!="A2"), "Case mismatch "+key)
    ref=path/"reference"
    if n<4:
        index=read(ref/"reference.json")
        source=index["cases"][key]
        sha=index["history_sha256"] if n==2 else source["sha256"]
    else:
        index=read(ref/"manifest.json")
        source=read(ref/(key+".json"))
        sha=source["sha256"]
        require(digest(ref/(key+".json"))==index["results"][key],"Reference hash "+key)
    require(sha==digest(ref/(key+".csv")) and index["revision"]==REVISION and
            index["input_sha256"]==digest(ROOT/f"cases/phase{n}.json"),"Reference mismatch "+key)
    refm=source["metrics"]
    ev=list(rows(d/"events.csv"))
    times={}
    for r in ev:
        name=r["event"]
        if name=="stroke_upper" and name in times:
            name="second_upper"
        times.setdefault(name,float(r["time_s"]))
    captured="capture" in times
    stable=m.get("stable",False)
    require(captured==("capture" in dict(source["events"])) and stable==refm.get("stable",False)
            and (captured or "contact_end" in times), "Classification mismatch "+key)
    event="capture" if captured else "normal_zero" if c["enable_capture"] else "contact_end"
    table={v["field"]:v for v in rows(path/"comparison.csv") if v["case"]==key}
    t=times[event]
    field=event+"_s"
    ref_t=refm[field]
    fine_t=(source["full_refined"][field] if n==3 else
            index["cases"]["A2_refined"]["metrics"][field] if n==2 else source["refined"]["metrics"][field])
    for k in (field,"pressure_N","stroke_m"):
        require(abs(float(table[k]["chrono"])-m[k])<1e-10 and
                abs(float(table[k]["python"])-refm[k])<1e-10, "Stale comparison "+key+" "+k)
    require(abs(t-m[field])<1e-10,"Event mismatch "+key)
    z=next((r for r in ev if r["event"]=="normal_zero"),None)
    vt=float(z.get("tangent_speed_mps",0))*1000 if z else None
    gate=c.get("connection",{}).get("capture_tangent_speed",0)*1000
    if c["enable_capture"]:
        require(vt is not None and (vt<gate)==captured, "Gate mismatch "+key)
    outcome=("已达稳" if stable else "已捕获，未达稳") if captured else (
              "拒绝捕获后分离" if c["enable_capture"] else "关闭捕获后分离")
    title={"contact_end":"分离","capture":"捕获","normal_zero":"过零拒绝"}[event]
    normal=c["target_normal"]
    cfg=Case(**{k:c[k] for k in Case.__annotations__ if k not in ("robot","target")},
             robot=BodySpec(**c["robot"]),target=BodySpec(**c["target"]))
    alpha,beta,gamma=angles(cfg)
    velocity=[a-b for a,b in zip(cfg.robot.velocity,cfg.target.velocity)]
    meta=dict(case=key,phase=n,name=c["name"],speed_mps=dist(cfg.robot.velocity,cfg.target.velocity),
              robot_yaw_deg=round(degrees(2*atan2(cfg.robot.quaternion[3],cfg.robot.quaternion[0])),6),
              alpha_deg=alpha,beta_deg=beta,gamma_deg=gamma,
              offset_m=c["target"]["contact"][1],yaw_deg=round(degrees(atan2(-normal[1],-normal[0])),6),
              limit_mm=c["material"]["max_stroke"]*1000,event=title,chrono_ms=t*1000,python_ms=ref_t*1000,
              refined_ms=fine_t*1000,delta_us=(t-ref_t)*1e6,refined_delta_us=(t-fine_t)*1e6,
              captured=captured,stable=stable if captured else None,outcome=outcome,
              zero_vt_mmps=vt,margin_mmps=gate-vt if vt is not None else None,
              stroke_mm=m["stroke_m"]*1000,python_stroke_mm=refm["stroke_m"]*1000,
              pressure_N=m["pressure_N"],python_pressure_N=refm["pressure_N"],
              pressure_delta_pct=100*(m["pressure_N"]/refm["pressure_N"]-1),
              stroke_hits=sum(e["event"]=="stroke_upper" for e in ev),
              separation_ms=times["contact_end"]*1000 if "contact_end" in times else None,
              final_error_mm=1000*(m["final_error_m"] if n==3 else m["final_normal_m"]) if captured else None,
              spin_degps=degrees(m.get("final_spin_radps",0)) if captured else None)
    if m.get("tension_N",0)>0:
        times["pull_peak"]=m["peak_times"]["tension_N"]
    data=dict(meta=meta,events=times,velocity=velocity,point=c["target"]["contact"],normal=normal,gate=gate,
              frames=frames(d/"history.csv",set(times.values())|set(m.get("peak_times",{}).values())))
    return data


def geometry():
    # The contact point stays at the recorded x=0.05 m. Move only the housing
    # artwork aft, keeping the physical origin, inertia and travel unchanged.
    # Mount ends at -16 mm; spring spans -16..34, plate 34..45, pad 45..50 mm.
    base=[replace(p,cover=False) for p in robot_hull(offset=.009)]
    base.append(cyl(-.027,.082,.022,"a2b6ca"))
    support=[cyl(.0395,.059,.011,"b8c9db")]
    # Extend the actual front bus section to x=-1.8. No separate strike plate.
    hull=[p for p in target_hull() if p.center[0]>-1.65]
    hull=[replace(p,center=(-1.225,0,0),size=(1.15,1.96,1.48)) if
          p.center==(-1.15,0,0) and p.surface=="foil" else p for p in hull]
    for sign in (-1,1):
        hull.append(box(-1.785,sign*.96,0,.03,.04,1.48,"536780"))
        hull.append(box(-1.785,0,sign*.721,.03,1.89,.038,"536780"))
        for y in (-.86,-.43,0,.43,.86):
            hull.append(cyl(-1.799,.009,.002,"c1d1dc",y,sign*.721))
    shapes=dict(base=base,support=support,target=hull)
    return {k:[asdict(s) for s in ss] for k,ss in shapes.items()}


def study(metrics):
    """Report the same event on three full-length runs, keeping A2 out of capture statistics."""
    result=[]
    for meta in metrics:
        k=meta["case"]
        d=phase(meta["phase"])/k
        field="capture_s" if meta["captured"] else "contact_end_s" if k=="A2" else "normal_zero_s"
        previous=None
        runs=read(d/"metrics.json")
        for step in (100,50,25):
            r=next(v for v in runs if abs(v["step_s"]*1e6-step)<1e-8)
            t=r[field]
            require(("capture_s" in r)==meta["captured"] and
                    (not meta["captured"] or r["stable"]==meta["stable"]), f"Classification changed: {k}")
            result.append(dict(case=k,step_us=step,event=meta["event"],time_ms=t*1e3,
                adjacent_us=None if previous is None else (t-previous)*1e6,
                default_delta_us=(t*1e3-meta["python_ms"])*1e3,
                refined_delta_us=(t*1e3-meta["refined_ms"])*1e3,
                stroke_mm=r["stroke_m"]*1e3,pressure_N=r["pressure_N"],
                energy_error_J=r["checks"]["energy_J"] if "checks" in r else
                    r["max_energy_error_J"] if k=="A2" else r["energy_error_J"]))
            previous=t
    return result


def evidence():
    files=[ROOT/"cases"/"oblique_d9c0431.csv",ROOT/"cases/B6_python_20270102.csv"]+[ROOT/"cases"/f"phase{n}.json" for n in range(1,6)]
    for n in range(1,6):
        root=phase(n)
        files.extend([root/"checks.csv",root/"summary.json"])
        if n>1:
            files.extend([root/"manifest.json",root/"comparison.csv"])
            files.extend((root/"reference").glob("*.json"))
    for k,n in CASES.items():
        files.append(phase(n)/"reference"/(k+".csv"))
        files.extend(phase(n)/k/name for name in ("metrics.json","events.csv","history.csv","case.json"))
    files.extend([ROOT/"cases/symbols.csv",VIEW/"defense.html",VIEW/"exposed.js",VIEW/"report.html",VIEW/"satellites.js",ROOT/"config_a/phase6.py",ROOT/"config_a/incidence.py",
                  ROOT/"config_a/visuals.py",ROOT/"config_a/paper_figures.py",ROOT/"vendor/three.min.js",
                  ROOT/"tools/render_defense.cjs"])
    return {p.relative_to(ROOT).as_posix():digest(p) for p in sorted(files)}


def write_replay(cases):
    payload=dict(cases=cases,shapes=geometry())
    html=(VIEW/"defense.html").read_text(encoding="utf8")
    for tag,value in [("THREE",(ROOT/"vendor/three.min.js").read_text(encoding="utf8")),
                      ("SHAPES",(VIEW/"satellites.js").read_text(encoding="utf8")),
                      ("EXPOSED",(VIEW/"exposed.js").read_text(encoding="utf8")),
                      ("DATA",json.dumps(payload,ensure_ascii=False,allow_nan=False,separators=(",",":")))]:
        html=html.replace("/*"+tag+"*/",value)
    (OUT/"index.html").write_text(html,encoding="utf8")


def b6_review(point,error,c):
    """Compare the full 10 s runs from the handoff, separately from refined diagnostics."""
    runs=read(phase(5)/"B6"/"metrics.json")
    source=list(rows(ROOT/"cases/B6_python_20270102.csv"))
    require(len(source)==3 and len(runs)==3 and abs(c["robot"]["velocity"][1]-.08682408883346517)<1e-12,
            "B6 must match D1-22")
    fields={"contact_start_s":"开始接触 s","pad_locked_s":"垫锁止 s",
            "stroke_upper_s":"首次触限 s","normal_zero_s":"过零时刻 s","contact_end_s":"首次分离 s",
            "zero_gap_mm":"过零间隙 mm","zero_vt_mmps":"过零切速 mm/s","pressure_N":"碰撞压力峰值 N",
            "target_moment_Nm":"碰撞力矩峰值 N·m","slip_mm":"累计实际滑移 mm","stroke_hits":"上限触发次数"}
    reference=[]
    for row in source:
        require(float(row["机器人偏航 °"])==10 and row["接触结果"]=="已分离","Wrong B6 reference")
        reference.append(dict(method=row["积分器"]+" "+row["最大步长 ms"]+" ms",
                              **{k:float(row[col]) for k,col in fields.items()}))
    values=[]
    for run in runs:
        require(run["outcome"]=="separated" and run["stroke_hits"]==1 and not run["recontacts"]
                and run["crossings"][0]["reason"]=="tangent_speed" and "capture_s" not in run,
                "B6 rejection or separation mismatch")
        r=dict(run,zero_gap_mm=1000*run["zero_gap_m"],zero_vt_mmps=1000*run["zero_vt_mps"],
               slip_mm=1000*run["slip_m"])
        values.append(dict(method=f'Chrono {run["step_s"]*1e6:g} us',**{k:r[k] for k in fields}))
    csv_file(OUT/"B6_validation.csv",values+reference)
    csv_file(OUT/"B6_deltas.csv",[dict(chrono=v["method"],python=p["method"],**{
        (k[:-2]+"_us" if k.endswith("_s") else k):(v[k]-p[k])*(1e6 if k.endswith("_s") else 1)
        for k in fields}) for v in values for p in reference])
    json_file(OUT/"B6_contact.json",dict(case="B6",step_s=c["step"],xyz_target_m=point.tolist(),
              requested_m=c["target"]["contact"],error_3d_m=error,robot_initial=c["robot"]))


def oblique_review(metrics):
    """Reconstruct the contacting point from the accepted first-contact poses."""
    from .bodies import State
    import numpy as np
    baseline = {r["case"]:r for r in rows(ROOT/"cases/oblique_d9c0431.csv")}
    comparison=[]
    for m in metrics:
        k=m["case"]
        if k not in baseline:
            continue
        folder=phase(m["phase"])/k
        c=read(folder/"case.json")
        event=next(r for r in rows(folder/"events.csv") if r["event"]=="contact_start")
        def transform(name):
            p=pose(event,name)
            return np.array(p[:3]), State(p[:3],(0,0,0),p[3:],(0,0,0)).rotation()
        x,R=transform("robot")
        y,T=transform("target")
        travel=float(event["stroke_m"])+float(event["pad_m"])
        point=T.T@(x-y+R@(c["robot"]["contact"]+travel*np.array(c["guide_axis"])))
        error=dist(point,c["target"]["contact"])
        require(error<1e-8 and m["beta_deg"]==0 and c["target_normal"]==[-1,0,0],"Aim mismatch "+k)
        if k=="B6":
            # +5 degrees belongs to D1-24. Do not pair it with the new D1-22.
            b6_review(point,error,c)
            continue
        old=baseline[k]
        current=dict(m,target_moment_Nm=read(folder/"metrics.json")[-1]["target_moment_Nm"])
        record=dict(case=k,old_normal_deg=old["yaw_deg"],robot_yaw_deg=m["robot_yaw_deg"],
                    requested_y_m=m["offset_m"],contact_x_m=point[0],contact_y_m=point[1],contact_z_m=point[2],
                    error_3d_m=error,contact_s=event["time_s"])
        for key in ("chrono_ms","zero_vt_mmps","stroke_mm","pressure_N","target_moment_Nm","stroke_hits","outcome"):
            record["old_"+key]=old[key]
            record["new_"+key]=current[key]
        comparison.append(record)
    csv_file(OUT/"oblique_revision.csv",comparison)


def run():
    OUT.mkdir(exist_ok=True)
    stages,issues=[],[]
    for n in range(1,6):
        stage,alerts=audit(n)
        stages.append(stage)
        issues.extend(alerts)
    cases={k:case_data(k,n) for k,n in CASES.items()}
    metrics=[c["meta"] for c in cases.values()]
    print(stages,flush=True)
    csv_file(OUT/"outcomes.csv",[{
        "工况":r["name"],"接近速度 (m/s)":round(r["speed_mps"],9),"初始α (°)":r["alpha_deg"],"初始β (°)":r["beta_deg"],"初始γ (°)":r["gamma_deg"],"机器人偏航 (°)":r["robot_yaw_deg"],"局部法线偏航 (°)":int(r["yaw_deg"]),
        "偏心距 (m)":r["offset_m"],"行程上限 (mm)":r["limit_mm"],"最大行程 (mm)":round(r["stroke_mm"],1),
        "压力峰值 (N)":round(r["pressure_N"],1),"触限次数":r["stroke_hits"],
        "关键事件":r["event"],"事件时刻 (ms)":round(r["chrono_ms"]),
        "10 s 末态":r["outcome"],"与 Python 的事件及末态判定":"一致"} for r in metrics])
    # Keep the legacy angle columns and comparison keys stable. Ship notation separately.
    (OUT/"symbols.csv").write_bytes((ROOT/"cases/symbols.csv").read_bytes())
    csv_file(OUT/"validation.csv",metrics)
    csv_file(OUT/"stages.csv",stages)
    csv_file(OUT/"step_study.csv",study(metrics))
    oblique_review(metrics)
    create(OUT,metrics)
    json_file(OUT/"summary.json",dict(stages=stages,exceptions=issues,metrics=metrics))
    write_replay(cases)
    (OUT/"report.html").write_bytes((VIEW/"report.html").read_bytes())
    json_file(OUT/"manifest.json",dict(configuration="A",model_revision=REVISION,input_sha256=evidence()))
    unexpected=[r for r in issues if r["case"]!="A3" or r["check"] not in
                ("diff_capture_stroke_m","diff_final_stroke_m")]
    if unexpected:
        raise ValueError(f"Unexpected failed checks: {unexpected}")
    print("Review retained alerts:",issues)
    print(OUT/"report.html")


if __name__=="__main__":
    run()
