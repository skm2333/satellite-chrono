"""Build the standalone A3/A6 view from accepted samples and reference exports."""
from dataclasses import asdict
from pathlib import Path
import json

from .compare import read, records
from .phase3 import ROOT,OUT
from .visuals import robot_hull,contact_foot,target_hull,cyl


def publish(summary,comparison):
    view=Path(__file__).parent/"view"
    cases={}
    sources=read(OUT/"reference/reference.json")["cases"] if comparison else {}
    for key in ("A3","A6"):
        folder=OUT/key
        config=read(folder/"case.json")
        m=read(folder/"metrics.json")[2]
        events={}
        for e in records(folder/"events.csv"):
            events.setdefault(e["event"],float(e["time_s"]))
        if key=="A3":
            events["stroke_peak"]=m["peak_times"]["stroke_m"]
        else:
            events["tension_peak"]=m["peak_times"]["tension_N"]
        events["end"]=config["duration"]
        frames=[]
        fields=("time_s robot_x_m target_x_m stroke_m pad_m gap_m normal_N locked stop_N "
                "normal_speed_mps connection_x_N B connection_weight normal_error_m").split()
        for row in records(folder/"history.csv"):
            t=float(row["time_s"])
            interval=.00005 if .166<t<.55 else .0005 if t<1.5 else .004
            if frames and t-frames[-1][0]<interval-1e-8 and t not in events.values():
                continue
            frames.append([float(row[k]) for k in fields])
        data=dict(name=config["name"],frames=frames,events=events,stable=m["stable"],ref=[])
        if comparison:
            source=sources[key]
            data["python"]=source["metrics"]["capture_s"]
            data["fine"]=dict(source["refined_events"])["capture"]
            ref_fields=("time_s normal_speed_mps normal_force_n stroke_m gap_m connection_force_n_x "
                        "B connection_weight normal_error_m").split()
            data["ref"]=[[float(row[k]) for k in ref_fields] for row in records(OUT/"reference"/(key+".csv"))]
        cases[key]=data
    shapes=dict(base=robot_hull()+[cyl(-.146,.065,.012,"778fa3")],
                support=[cyl(-.041,.062,.008,"5c94be")],foot=contact_foot(),target=target_hull())
    payload=dict(cases=cases,comparison=comparison,summary=summary,
                 shapes={k:[asdict(s) for s in ss] for k,ss in shapes.items()})
    text=(view/"capture.html").read_text(encoding="utf8")
    text=text.replace("/*SHAPES*/",(view/"satellites.js").read_text(encoding="utf8"))
    text=text.replace("/*DATA*/",json.dumps(payload,ensure_ascii=False,allow_nan=False,separators=(",",":")))
    text=text.replace("/*THREE*/",(ROOT/"vendor/three.min.js").read_text(encoding="utf8"))
    (OUT/"index.html").write_text(text,encoding="utf8")
