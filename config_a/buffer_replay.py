"""Offline side-by-side view, populated from accepted-step exports only."""
from dataclasses import asdict
from pathlib import Path
import json

from .compare import read, records
from .phase2 import OUT, ROOT
from .visuals import robot_hull, contact_foot, target_hull, cyl


def publish(summary, comparisons):
    view=Path(__file__).parent/"view"
    cases={}
    for key in ("A2","short","relax","idle"):
        folder=OUT/key
        config=read(folder/"case.json")
        metrics=read(folder/"metrics.json")[-1]
        rows=records(folder/"history.csv")
        events={e["event"]:float(e["time_s"]) for e in records(folder/"events.csv")}
        for field in ("pressure_peak_s","stroke_peak_s"):
            if metrics[field] is not None:
                events[field]=metrics[field]
        frames=[]
        fields="time_s robot_x_m target_x_m stroke_m pad_m gap_m pressure_N locked stroke_stop_N".split()
        for row in rows:
            t=float(row["time_s"])
            interval=.0001 if .166<t<.265 else .0005 if t<1.2 else .005
            if frames and t-frames[-1][0]<interval-.00000001 and t not in events.values() and row is not rows[-1]:
                continue
            frames.append([float(row[k]) for k in fields])
        cases[key]=dict(name=config["name"],frames=frames,events=events,
                        maxStroke=config["material"]["max_stroke"])
    ref=[]
    if comparisons:
        for row in records(OUT/"reference/A2.csv"):
            ref.append([float(row[k]) for k in ("time_s","compression_n","stroke_m","pad_m","gap_m")])
    shapes=dict(base=robot_hull()+[cyl(-.146,.065,.012,"778fa3")],
                support=[cyl(-.041,.062,.008,"5c94be")],
                foot=contact_foot(),target=target_hull())
    payload=dict(cases=cases,ref=ref,comparison=comparisons,summary=summary,
                 shapes={k:[asdict(s) for s in ss] for k,ss in shapes.items()})
    text=(view/"buffer.html").read_text(encoding="utf8")
    text=text.replace("/*SHAPES*/",(view/"satellites.js").read_text(encoding="utf8"))
    text=text.replace("/*DATA*/",json.dumps(payload,ensure_ascii=False,allow_nan=False,separators=(",",":")))
    text=text.replace("/*THREE*/",(ROOT/"vendor/three.min.js").read_text(encoding="utf8"))
    (OUT/"index.html").write_text(text,encoding="utf8")
