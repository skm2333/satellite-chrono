"""Independent nearby yaw cases and free-rotation recontact control."""
from dataclasses import replace,asdict
from math import cos,sin,radians
from concurrent.futures import ProcessPoolExecutor
from .phase5 import scenarios,simulate,OUT,aim,json_file,csv_file

ANGLES=(-4.731,-4.732)


def probe(job):
    yaw,h=job
    _,case,m,f,L=next(item for item in scenarios() if item[0]=="B5")
    if yaw is None:
        # Only a kinematic point-plane control. The complete robot housing
        # has no collision geometry in the underlying model.
        robot=replace(case.robot,velocity=(.015,0.,0.),quaternion=(cos(.3),0.,0.,-sin(.3)),
                      omega=(0.,0.,5.))
        c=aim(replace(case,case_id="repeat",name="旋转再接触",robot=robot,step=h,duration=1.65),.006)
    else:
        a=radians(yaw)
        c=aim(replace(case,case_id="edge",name=f"偏航 {yaw}°",target_normal=(-cos(a),-sin(a),0.),
                      step=h,duration=.32),.05)
    rows,events,r=simulate(c,m,f,L)
    if yaw is None and h==.00005:
        csv_file(OUT/"repeat_events.csv",events)
    return dict(yaw_deg=yaw,case=asdict(c),metrics=r)


def controls():
    jobs=[(a,h) for a in ANGLES for h in (.00005,.000025)]
    jobs.extend([(None,.0001),(None,.00005)])
    with ProcessPoolExecutor(max_workers=3) as pool:
        results=list(pool.map(probe,jobs))
    json_file(OUT/"probes.json",results)


if __name__=="__main__":
    controls()
