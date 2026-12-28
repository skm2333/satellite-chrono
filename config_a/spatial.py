"""Two free PyChrono rigid bodies. Trial states never commit friction or a bond."""
from dataclasses import dataclass
from typing import NamedTuple

import numpy as np

from .bodies import TwoBodies, Load, ch
from .events import travel, time_to_limit
from .friction import solve, cross, norm
from .geometry import Geometry
from .series import Buffer, rate, stroke_rate

class Pose(NamedTuple):

    p: np.ndarray
    v: np.ndarray
    R: np.ndarray
    omega: np.ndarray   # Omega_i in world axes; State.omega is body omega_i

    @classmethod
    def read(cls,state):
        R=state.rotation()
        return cls(np.asarray(state.position),np.asarray(state.velocity),R,R@state.omega)

    def predict(self,h,F,M,mass,J,inv):
        """Second-order small-angle orientation, first-order midpoint velocities."""
        a=F/mass
        alpha=self.R@(inv@(self.R.T@(M-cross(self.omega,self.R@(J@(self.R.T@self.omega))))))
        i,j,k=h*(self.omega+.5*h*alpha)
        K=np.array(((0,-k,j),(k,0,-i),(-j,i,0)))
        return Pose(self.p+h*(self.v+.5*h*a),self.v+h*a,self.R+(K+.5*K@K)@self.R,
                    self.omega+h*alpha)

def geometry(case,r,t,b):

    a=r.R@case.guide_axis
    n=t.R@case.target_normal
    r_P=r.p+r.R@case.robot.contact+(b.s+b.q)*a
    r_C=t.p+t.R@case.target.contact
    r_Ra=r.p+r.R@case.robot.anchor
    r_Ta=t.p+t.R@case.target.anchor
    def relative(x):
        return r.v-t.v+cross(r.omega,x-r.p)-cross(t.omega,x-t.p)
    V_P=relative(r_P)
    gap=float(n@(r_P-r_C))
    vn=float(n@V_P)
    return Geometry(r_P,r_C,a,n,gap,r_P-r_C-gap*n,vn,V_P-vn*n,r_Ra,r_Ta,t.R.T@(r_Ra-r_Ta),t.R.T@relative(r_Ra))

@dataclass

class Frame:
    time: float
    robot: Pose
    target: Pose
    b: Buffer
    xi: np.ndarray     # in rotating target coordinates
    g: Geometry
    f: tuple
    bonded: bool
    valve: float
    weight: float
    deformation: np.ndarray
    fa: np.ndarray  # F_Ra
    mr: np.ndarray  # M_R
    mt: np.ndarray  # M_T
    extra: np.ndarray

def moments(g,r,t,contact,fa):

    # Common application at the robot anchor already includes the target couple.
    F_Rc,F_Ra=contact,fa
    M_Rc,M_Ra=cross(g.point-r.p,F_Rc),cross(g.anchor_robot-r.p,F_Ra)
    M_Tc,M_Ta=cross(g.point-t.p,-F_Rc),cross(g.anchor_robot-t.p,-F_Ra)
    return M_Rc+M_Ra,M_Tc+M_Ta,cross(F_Ra,g.anchor_robot-g.anchor_target)

def advance_buffer(m,b,f,B,bond,h):

    # Integrate directional cube-root coordinates at midpoint drive/viscosity.
    s=stroke_rate(m,b.s,f.stroke.drive,B)
    q=rate(b.q,m.max_pad,f.pad.drive,f.pad.viscosity,b.locked)
    if b.s>=0 and (s.speed>0 or not bond):
        ns=travel(b.s,m.max_stroke,s,time_to_limit(b.s,m.max_stroke,s),h)
    else:
        ns=b.s+h*f.stroke.speed
    nq=travel(b.q,m.max_pad,q,time_to_limit(b.q,m.max_pad,q),h)
    return Buffer(ns,nq,b.locked or nq==m.max_pad)

class Spatial:

    def __init__(self,case,material,friction,link):
        self.case,self.m,self.friction,self.link=case,material,friction,link
        self.params=[(b.mass,b.tensor,np.linalg.inv(b.tensor)) for b in (case.robot,case.target)]
        self.engine=self.system()
        self.state=self.engine.snapshot()
        self.tc=self.rest=None
        self.deadlines={}
        self.x=self.current(self.state,Buffer(),np.zeros(3))
        self.contact=self.x.g.gap<=0

    def system(self,saved=None):
        engine=TwoBodies(self.case,saved)
        engine.system.SetTimestepperType(ch.ChTimestepper.Type_HEUN)
        return engine

    def frame(self,time,r,t,b,xi):
        g=geometry(self.case,r,t,b)
        B,link_weight=self.link.weights(time,self.tc)
        bond=self.tc is not None
        n=self.case.target_normal
        xi=xi-np.multiply(n,xi@n)
        f=solve(g,b,self.m,self.friction,t.R@xi,bond,B,link_weight)
        err=g.anchor_offset-self.rest if bond else np.zeros(3)
        fa=t.R@self.link.component(link_weight,err,g.anchor_rate)
        return Frame(time,r,t,b,xi,g,f,bond,B,link_weight,err,fa,*moments(g,r,t,f.contact,fa))

    def current(self,state,b,xi):
        return self.frame(state.time,Pose.read(state.robot),Pose.read(state.target),b,xi)

    def trial(self,h,restart=False):
        x=self.x
        if restart:
            self.engine=self.system(self.state)
        dt=h*.5
        force=x.f.contact+x.fa
        r=x.robot.predict(dt,force,x.mr,*self.params[0])
        t=x.target.predict(dt,-force,x.mt,*self.params[1])
        bm=advance_buffer(self.m,x.b,x.f,x.valve,x.bonded,dt)
        mid=self.frame(x.time+dt,r,t,bm,x.xi+dt*(x.target.R.T@x.f.elastic_rate))
        b=advance_buffer(self.m,x.b,mid.f,mid.valve,x.bonded,h)
        xi=x.xi+h*(mid.target.R.T@mid.f.elastic_rate)
        # Transfer each midpoint wrench to the COM at the beginning of the
        # Chrono step. The two target moments already contain the anchor couple.
        F=mid.f.contact+mid.fa
        loads=(Load("robot",x.robot.p,F,mid.mr), Load("target",x.target.p,-F,mid.mt))
        state=self.engine.step(h,loads)
        return state,self.current(state,b,xi),mid

    def signals(self,y):
        x=self.x
        if not x.b.locked and y.b.locked:
            yield "pad_locked"
        if x.b.s<self.m.max_stroke==y.b.s:
            yield "stroke_upper"
        if x.b.q>0==y.b.q:
            yield "pad_lower"
        if x.b.s*y.b.s<0:
            yield "stroke_zero"
        if not x.bonded:
            if not self.contact and y.g.gap<=0:
                yield "contact_start"
            if self.contact and y.g.gap>0:
                yield "contact_end"
            if self.contact and x.f.vn<0<=y.f.vn:
                yield "normal_zero"
        elif (x.g.gap>0)!=(y.g.gap>0):
            yield "extension_start" if y.g.gap>0 else "extension_end"
        if x.f.regime!=y.f.regime and "off" not in (x.f.regime,y.f.regime):
            yield "to_"+y.f.regime
        for k in ("pad","stroke"):
            if k=="pad" and x.b.locked:
                continue
            pre,post=getattr(x.f,k),getattr(y.f,k)
            # Do not cut repeatedly at equilibrium round-off.
            if abs(pre.drive)>1e-8 and pre.drive*post.drive<=0:
                yield k+("_reverse" if pre.speed else "_release")

    def advance(self,end):
        old=self.x
        limit=min([end,*self.deadlines.values()])
        h=limit-old.time
        state,y,mid=self.trial(h)
        events=list(self.signals(y))
        if events:
            lo,hi=0.,h
            while hi-lo>1e-11:
                dt=.5*(lo+hi)
                _,probe,_=self.trial(dt,True)
                if any(self.signals(probe)):
                    hi=dt
                else:
                    lo=dt
            h=hi
            state,y,mid=self.trial(h,True)
            events=list(self.signals(y))
            if "stroke_zero" in events:
                y=self.current(state,y.b._replace(s=0.),y.xi)
        if y.time<=old.time or not np.isfinite(y.f.axial):
            raise ArithmeticError(f"Invalid step at {old.time}")
        if "contact_start" in events:
            self.contact=True
        if "contact_end" in events:
            self.contact=False
        if "normal_zero" in events:
            if self.link.eligible(y.g.gap,norm(y.f.vt)):
                self.tc=y.time
                self.rest=y.g.anchor_offset.copy()
                self.deadlines={"valve_complete":self.tc+self.link.valve_time,
                                "attachment_complete":self.tc+self.link.attachment_time}
                y=self.current(state,y.b,y.xi)
                events.append("capture")
            else:
                events.append("capture_rejected")
        for name,when in list(self.deadlines.items()):
            if y.time>=when:
                events.append(name)
                del self.deadlines[name]
        self.x,self.state=y,state
        return old,mid,y,events
