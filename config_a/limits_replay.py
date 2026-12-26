"""Build the standalone B4/B5/B6 view from accepted samples and reference exports."""
from dataclasses import asdict
from pathlib import Path
import json

from .compare import read, records
from .phase5 import ROOT,OUT
from dataclasses import replace
from .visuals import robot_hull,contact_foot,target_hull,cyl


def publish(summary,comparison):
    view=Path(__file__).parent/"view"
    cases={}
    for key in ("B4","B5","B6"):
        folder=OUT/key
        config=read(folder/"case.json")
        m=read(folder/"metrics.json")[-1]
        events={}
        for e in records(folder/"events.csv"):
            if e["event"]=="stroke_upper" and "stroke_upper" in events:
                events["second_upper"]=float(e["time_s"])
            events.setdefault(e["event"],float(e["time_s"]))
        for label,col in (("moment_peak","target_moment_Nm"),("friction_peak","friction_N"),
                          ("pressure_peak","pressure_N")):
            events[label]=m["peak_times"][col]
        events["end"]=config["duration"]
        fields=("time_s robot_rx robot_ry robot_rz robot_qw robot_qx robot_qy robot_qz "
                "target_rx target_ry target_rz target_qw target_qx target_qy target_qz "
                "stroke_m pad_m normal_N friction_N target_moment_Nm robot_moment_Nm "
                "angle_rad relative_spin_radps slip_mps tangent_speed_mps connection_weight "
                "normal_speed_mps connection_N normal_error_m").split()
        frames=[]
        for row in records(folder/"history.csv"):
            t=float(row["time_s"])
            interval=.00005 if .095<t<.31 else .00025 if t<.6 else .002
            if frames and t-frames[-1][0]<interval-1e-8 and t not in events.values():
                continue
            regime={"off":0,"stick":1,"slip":2}[row["regime"]]
            frames.append([float(row[k]) for k in fields]+[regime,float(row["slip_m"]),
                           float(row["extra_moment_Nm"])]+[float(row["friction_N_"+j]) for j in "xyz"]+
                           [float(row["gap_m"]),float(row["stop_N"])])
        data=dict(name=config["name"],frames=frames,events=events,stable=m["stable"],ref=[],
                  vt=m["zero_vt_mps"],margin=m["margin_mps"],gate=config["connection"]["capture_tangent_speed"],
                  point=config["target"]["contact"],normal=config["target_normal"])
        if comparison:
            source=read(OUT/"reference"/(key+".json"))
            data["refStart"]=source["metrics"]["contact_start_s"]
            data["refEnd"]=source["metrics"]["attachment_complete_s"] or source["metrics"]["contact_end_s"]
            data["python"]=source["metrics"]["normal_zero_s"]
            data["fine"]=source["refined"]["metrics"]["normal_zero_s"]
            ref_fields=("time_s tangent_force_n target_moment_nm robot_moment_nm relative_angle_rad "
                        "relative_spin_radps slip_mps tangent_speed_mps connection_weight "
                        "normal_speed_mps connection_force_n normal_error_m normal_force_n stroke_m gap_m stroke_reaction_n").split()
            data["ref"]=[[float(row[k]) for k in ref_fields] for row in records(OUT/"reference"/(key+".csv"))]
        cases[key]=data
    target=target_hull()
    face=[p for p in target if p.center[0]<-1.66]
    shapes=dict(base=robot_hull()+[cyl(-.146,.065,.012,"778fa3")],
                support=[cyl(-.041,.062,.008,"5c94be")],foot=contact_foot(),
                target=[p for p in target if p not in face],
                plate=[replace(p,center=(p.center[0]+1.8,*p.center[1:])) for p in face])
    payload=dict(cases=cases,comparison=comparison,summary=summary,
                 shapes={k:[asdict(s) for s in ss] for k,ss in shapes.items()})
    text=(view/"limits.html").read_text(encoding="utf8")
    text=text.replace("/*SHAPES*/",(view/"satellites.js").read_text(encoding="utf8"))
    text=text.replace("/*DATA*/",json.dumps(payload,ensure_ascii=False,allow_nan=False,separators=(",",":")))
    text=text.replace("/*THREE*/",(ROOT/"vendor/three.min.js").read_text(encoding="utf8"))
    (OUT/"index.html").write_text(text,encoding="utf8")
