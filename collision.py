"""Rebuild all native impact tests and the standalone 3D playback."""
import csv
import json
import math
import platform
import sys
from pathlib import Path

from geometry import visual_spec, GAP, M_R, M_T, RADIUS, R_TIP, T_FACE
from cases import K_HERTZ, POISSON, YOUNG
from impact import (run, force_native, force_interface, scalar_solution,
                    restitution_reference, calibrate, STEPS, FINE, CAL_SPEED, SPEEDS, C_REF)

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "results" / "impact"


def save(name, rows):
    with (OUT / (name+".csv")).open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f,fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def pack(trace):
    keys = ["time_s","gap_m","depth_m","closing_m_s","force_N","robot_vx","target_vx"]
    keys.extend(prefix+"_"+q for prefix in ("r","t") for q in ("x","y","z","qw","qx","qy","qz"))
    return [[round(row[k],11) for k in keys] for row in trace]


def publish(data):
    template = (ROOT/"replay.html").read_text(encoding="utf-8")
    template = template.replace("/*VISUALS*/", (ROOT/"satellites.js").read_text(encoding="utf-8"))
    three = (ROOT/"vendor/three.min.js").read_text(encoding="utf-8")
    license_text = (ROOT/"vendor/LICENSE").read_text(encoding="utf-8")
    doc = template.replace("/*LIBRARY*/","/*\n"+license_text+"\n*/\n"+three)
    doc = doc.replace("/*DATA*/",json.dumps(data,ensure_ascii=False,allow_nan=False,
                                            separators=(",",":")))
    (OUT/"index.html").write_text(doc,encoding="utf-8")


def validate(m, ref, checks):
    """Per-run diagnostic tolerances, not acceptance limits for a real device."""
    v,h = m["speed_m_s"],m["h_s"]
    def test(name,value,bound):
        if not math.isfinite(value):
            raise ArithmeticError(name)
        checks.append(dict(speed=v,h=h,setting=m["setting"],quantity=name,
                           error=abs(value),limit=bound,passed=abs(value)<=bound))
    test("初触时差 / s",m["touch_s"]-GAP/v,1e-8)
    test("初次非零力与几何初触时差 / s",m["onset_s"]-m["touch_s"],1.1*h)
    test("自由段位置误差 / m",m["drift_m"],1e-8)
    test("自由段速度误差 / (m/s)",m["drift_m_s"],1e-9)
    test("动量误差 / (N s)",m["momentum_error_Ns"],1e-8)
    test("冲量误差 / (N s)",m["impulse_error_Ns"],1e-8)
    test("反力误差 / N",m["action_reaction_error_N"],1e-8)
    test("中心正碰的横向速度 / (m/s)",m["lateral_m_s"],1e-7)
    test("中心正碰的角速度 / (rad/s)",m["spin_rad_s"],1e-7)
    test("有效半径误差 / m",m["radius_error_m"],1e-8)
    test("几何压入误差 / m",m["geometry_max_error_m"],3e-7)
    test("SMC 逐步力律残差 / N",m["law_max_error_N"],1e-4)
    test("能量残差占入射动能比例",m["energy_residual_J"]/(.5*M_R*v*v),5e-5)
    test("同规律回弹系数误差",m["rebound"]-ref["rebound"],5e-5)
    test("同规律峰值力相对误差",m["peak_N"]/ref["peak_N"]-1,5e-4)
    test("同规律最大压入相对误差",m["max_depth_m"]/ref["max_depth_m"]-1,5e-4)
    test("同规律接触时长差 / s",m["duration_s"]-ref["duration_s"],h)
    test("同规律冲量相对误差",m["impulse_Ns"]/ref["impulse_Ns"]-1,5e-5)
    if m["setting"]==1:
        test("无阻尼回弹系数误差",m["rebound"]-1,5e-5)
    else:
        test("阻尼耗能为正",int(m["loss_J"]<=0 or m["damping_work_J"]<=0),0)
        if v==CAL_SPEED and h==FINE:
            test("标定工况回弹系数误差",m["rebound"]-restitution_reference(v),5e-5)


def main():
    OUT.mkdir(exist_ok=True,parents=True)
    meta=json.loads(next((Path(sys.prefix)/"conda-meta").glob("pychrono-*.json")).read_text(encoding="utf-8"))
    setting=calibrate()
    print("PyChrono",meta["version"],meta["build"],"calibrated input",setting)
    checks,rows,comparison,scenes=[],[],[],[]
    for v in SPEEDS:
        tag=f"{v:.2f}".replace(".","_")
        interface,it=scalar_solution(v,1,force_interface)
        if abs(interface["rebound"]-restitution_reference(v))>1e-7:
            raise ArithmeticError("Interface RK4 and analytical rebound ratio disagree")
        save(f"reference_interface_{tag}",it)
        for control in (False,True):
            option=1. if control else setting
            group=[]
            for h in STEPS:
                m,trace=run(v,option,h,keep=h==FINE)
                group.append(m)
                rows.append(m)
            ref,rt=scalar_solution(v,m["setting"],force_native)
            for metrics in group:
                validate(metrics,ref,checks)
            if not control:
                for k,tol in (("peak_N",2e-4),("max_depth_m",2e-4),("impulse_Ns",2e-5),
                              ("duration_s",2e-4),("rebound",2e-5)):
                    err=abs(m[k]/group[-2][k]-1)
                    checks.append(dict(speed=v,h=FINE,setting=m["setting"],quantity=k+" 末两档相对差",
                                       error=err,limit=tol,passed=err<=tol))
            kind="elastic" if control else "damped"
            save(f"{kind}_{tag}",trace)
            save(f"reference_{kind}_{tag}",rt)
            scenes.append(dict(v=v,control=control,stats=m,series=pack(trace),steps=group,
                               native=ref,interface=interface,
                               curve=[[round(r["time_s"],9),round(r["force_N"],7)] for r in it]))
            if not control:
                out=dict(speed_m_s=v,role="标定" if v==CAL_SPEED else "留出检验")
                for k in ("rebound","peak_N","max_depth_m","duration_s","impulse_Ns","loss_J"):
                    out["chrono_"+k],out["native_RK4_"+k],out["interface_"+k]=m[k],ref[k],interface[k]
                    out["relative_difference_"+k]=m[k]/interface[k]-1
                comparison.append(out)
            print(f"{v:.2f} m/s  {kind:8}  e={m['rebound']:.8f}  "
                  f"peak={m['peak_N']:.4f} N  loss={m['loss_J']*1000:.5f} mJ")
    save("metrics",rows)
    save("comparison",comparison)
    save("checks",checks)
    failures=[c for c in checks if not c["passed"]]
    summary=dict(python=platform.python_version(),pychrono=meta["version"],build=meta["build"],
                 platform=platform.system(),solver="SMC / Bullet / Euler implicit linearized",
                 model="two free rigid bodies, central impact, no buffer or capture",
                 reference="20261209-eq37-v2, interface only",mass_kg=[M_R,M_T],
                 gap_m=GAP,tip_x_m=R_TIP,face_x_m=T_FACE,radius_m=RADIUS,k=K_HERTZ,c_ref=C_REF,
                 young_Pa=YOUNG,poisson=POISSON,calibration_speed=CAL_SPEED,requested=setting,
                 actual=rows[0]["setting"],checks=len(checks),failures=failures,runs=len(rows))
    (OUT/"summary.json").write_text(json.dumps(dict(**summary,comparison=comparison),
                                  ensure_ascii=False,indent=2,allow_nan=False)+"\n",encoding="utf-8")
    publish(dict(summary=summary,parts=visual_spec(),scenes=scenes,comparison=comparison))
    print(f"{len(checks)-len(failures)}/{len(checks)} checks passed", OUT/"index.html")
    for item in failures:
        print("FAIL",item)
    return int(bool(failures))


if __name__=="__main__":
    sys.exit(main())
