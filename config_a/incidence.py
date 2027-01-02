"""Initial incidence angles and short PyChrono checks. Angles are derived, never imposed."""
from dataclasses import replace
from math import atan2, cos, sin, radians, degrees
import numpy as np

from .bodies import State
from .geometry import aim


def angles(case):
    """Initial incidence, approach deviation and guide tilt (degrees).

    The legacy beta_deg angle is distinct from the capture flag beta in (2-19).
    """
    def rotation(b):
        return State(b.position,b.velocity,b.quaternion,b.omega).rotation()
    R,T=rotation(case.robot),rotation(case.target)
    v=np.subtract(case.robot.velocity,case.target.velocity)
    inward=-(T@case.target_normal)
    axis=R[:,0]
    guide=R@case.guide_axis

    def angle(a,b):
        if np.linalg.norm(a)<1e-12 or np.linalg.norm(b)<1e-12:
            return None
        return round(degrees(atan2(np.linalg.norm(np.cross(a,b)),float(a@b))),9)
    return angle(v,inward),angle(v,axis),angle(guide,-inward)


def probes():
    from .phase4 import scenarios
    _,base,m,f,L=next(row for row in scenarios() if row[0]=="A5")
    a=radians(10)
    q=(cos(a/2),0.,0.,sin(a/2))
    speed=np.linalg.norm(base.robot.velocity)
    straight=replace(base,robot=replace(base.robot,velocity=(speed,0.,0.),quaternion=(1.,0.,0.,0.)))
    oblique=replace(straight.robot,velocity=(speed*cos(a),speed*sin(a),0.))
    yield "axial",replace(base,case_id="axial",duration=.45,step=.00005),m,f,L
    for name,c in [
        ("speed",replace(straight,robot=oblique)),
        ("robot",replace(straight,robot=replace(straight.robot,quaternion=q))),
        ("target",replace(straight,target=replace(base.target,quaternion=q))),
        ("elevation",replace(straight,target=replace(base.target,quaternion=(cos(a/2),0.,sin(a/2),0.))))]:
        T=State(c.target.position,c.target.velocity,c.target.quaternion,c.target.omega).rotation()
        n=T@c.target_normal
        v=np.array(c.robot.velocity)
        offset=.05*(v/(v@n)-n)
        yield name,aim(replace(c,case_id=name,duration=.45,step=.00005),.05,offset),m,f,L


if __name__=="__main__":
    from .phase4 import simulate
    for name,c,m,f,L in probes():
        _,events,_=simulate(c,m,f,L)
        print(name,angles(c),[(r["event"],round(r["time_s"],7)) for r in events
              if r["event"] in {"contact_start","normal_zero","capture","capture_rejected"}],flush=True)
