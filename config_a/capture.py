"""Axial A3/A6. Chrono advances both bodies, with a massless series branch
and a separately ramped parallel link. All trial evaluations are reversible."""
from math import inf, isfinite
from typing import NamedTuple

from .advance import Sample, sample, validate_axis
from .bodies import TwoBodies, pair, ch
from .events import time_to_limit, travel
from .geometry import evaluate
from .interface import stored, dissipation
from .series import Buffer, rate, stroke_rate, solve, stored as elastic

TIME_TOL = 1e-11
TAIL_START = 1.5
TAIL_FACTOR = 4


class Link(NamedTuple):
    bonded: bool
    valve: float
    weight: float
    offset: float   # target-frame x, prior to subtracting capture zero
    error: float    # target-frame x
    rate: float
    force: float    # on robot, world x
    potential: float


class CaptureMotion:
    def __init__(self, case, mat, link, midpoint=True):
        validate_axis(case)
        if any(case.robot.anchor[1:]+case.target.anchor[1:]):
            raise ValueError("Only axial anchors in A3/A6")
        self.case, self.mat, self.link = case, mat, link
        self.midpoint = midpoint
        self.solver = self.system()
        self.state = self.solver.snapshot()
        self.tc = self.rest = self.stable_since = None
        self.x, self.a = self.evaluate(self.state, Buffer())
        self.events = []
        self.deadlines = {}
        self.contact = self.x.gap <= 0
        self.count = 0
        self.work = self.loss = self.link_loss = 0.
        self.impulse = self.contact_impulse = self.connection_impulse = 0.
        self.e0, self.p0 = self.energy(), self.momentum()
        self.balance = self.max_balance = self.dp = self.root = self.step_error = 0.
        self.geometry_error = self.force_error = self.constraint = 0.
        self.maxima = {}
        self.peak_rows = {}
        self.min_stroke = 0.
        self.zero = {}

    def system(self, saved=None):
        engine = TwoBodies(self.case, saved)
        if self.midpoint:
            engine.system.SetTimestepperType(ch.ChTimestepper.Type_HEUN)
        return engine

    def evaluate(self, state, b):
        v = sample(self.case, state, b)
        B, link_weight = self.link.weights(state.time, self.tc)
        bond = self.tc is not None
        f = solve(self.mat, b, v[-1], v[4]-v[3], bonded=bond, valve=B, secant=True)
        offset = (v[1]+self.case.robot.anchor[0])-(v[2]+self.case.target.anchor[0])
        error = offset-self.rest if bond else 0.
        rate = v[3]-v[4]
        a = Link(bond,B,link_weight,offset,error,rate,self.link.component(link_weight,error,rate),
                 .5*self.link.translation_stiffness*error**2)
        return Sample(*v,b,f), a

    def momentum(self):
        return self.case.robot.mass*self.x.vr+self.case.target.mass*self.x.vt

    def energy(self):
        x, a = self.x, self.a
        return (.5*(self.case.robot.mass*x.vr**2+self.case.target.mass*x.vt**2)
                +elastic(self.mat,x.b)+stored(x.gap,self.mat,a.bonded)+a.weight*a.potential)

    def row(self):
        x,a = self.x,self.a
        f = x.sol
        phase = ("H" if a.weight==1 else "E") if a.bonded else ("C" if self.contact else "A")
        return dict(time_s=x.time, phase=phase, bonded=int(a.bonded), locked=int(x.b.locked),
                    robot_x_m=x.rx,target_x_m=x.tx,robot_v_mps=x.vr,target_v_mps=x.vt,
                    gap_m=x.gap,normal_speed_mps=f.vn,rigid_vn_mps=x.vt-x.vr,
                    stroke_m=x.b.s,pad_m=x.b.q,ds_mps=f.stroke.speed,dq_mps=f.pad.speed,
                    B=a.valve,connection_weight=a.weight,normal_N=f.force,
                    extension_m=max(x.gap,0.) if a.bonded else 0.,
                    connection_x_N=a.force,total_x_N=a.force-f.force,stop_N=f.stroke.reaction,
                    normal_error_m=-a.error,anchor_rate_x_mps=a.rate,impulse_Ns=self.impulse,
                    dissipation_J=self.loss,connection_loss_J=self.link_loss,
                    switch_work_J=self.work,energy_error_J=self.balance)

    def advance(self, end):
        old, prev, saved, m = self.x,self.a,self.state,self.mat
        f = old.sol
        s, q = f.stroke, f.pad
        # A bonded return can traverse zero. Do not apply the pre-capture lower stop.
        chart = old.b.s >= 0 and (s.speed > 0 or not prev.bonded)
        hs = time_to_limit(old.b.s,m.max_stroke,s) if chart else inf
        hq = time_to_limit(old.b.q,m.max_pad,q)
        h = min(end-old.time,hs,hq)
        # For a trial of length dt, predict the midpoint in physical coordinates.
        # Evaluating the branch there avoids the O(h) lag of a start-of-step load.
        def trial(dt, reset=False, snap=False):
            if reset:
                self.solver = self.system(saved)
            mid,link,gap = f,prev,old.gap
            rs,rq = s,q
            if self.midpoint:
                half = dt/2
                sm = (travel(old.b.s,m.max_stroke,s,hs,half) if chart
                      else old.b.s+half*s.speed)
                qm = travel(old.b.q,m.max_pad,q,hq,half)
                B,link_weight = self.link.weights(old.time+half,self.tc)
                acc = (prev.force-f.force)*(1/self.case.robot.mass+1/self.case.target.mass)
                v = prev.rate+half*acc
                dx = half*(prev.rate+half*acc/2)
                err = prev.error+dx if prev.bonded else 0.
                gap = old.gap-dx+(sm-old.b.s)+(qm-old.b.q)
                mid = solve(m,Buffer(sm,qm,old.b.locked),gap,-v,
                            bonded=prev.bonded,valve=B,secant=True)
                link = Link(prev.bonded,B,link_weight,prev.offset+dx,err,v,self.link.component(link_weight,err,v),
                            .5*self.link.translation_stiffness*err**2)
                # Endpoint coordinates integrate drive/viscosity. Evaluate mobility
                # at the original coordinate only for the exact cube-root map.
                rs = stroke_rate(m,old.b.s,mid.stroke.drive,B)
                rq = rate(old.b.q,m.max_pad,mid.pad.drive,mid.pad.viscosity,old.b.locked)
            use_chart = old.b.s>=0 and (rs.speed>0 or not prev.bonded)
            ts = time_to_limit(old.b.s,m.max_stroke,rs) if use_chart else inf
            tq = time_to_limit(old.b.q,m.max_pad,rq)
            stroke = (travel(old.b.s,m.max_stroke,rs,ts,dt) if use_chart
                      else old.b.s+dt*mid.stroke.speed)
            pad = travel(old.b.q,m.max_pad,rq,tq,dt)
            if snap:
                stroke = 0.
            b = Buffer(stroke,pad,old.b.locked or pad==m.max_pad)
            loads = pair((old.point,0,0),(-mid.force,0,0)) if mid.force else ()
            if link.force:
                loads += pair((old.rx+self.case.robot.anchor[0],0,0),(link.force,0,0))
            state = self.solver.step(dt,loads)
            return state, *self.evaluate(state,b), mid, link, gap

        def detect(x):
            if x.b.locked and not old.b.locked:
                yield "pad_locked"
            if x.b.s==m.max_stroke and old.b.s<m.max_stroke:
                yield "stroke_upper"
            if not prev.bonded:
                if not self.contact and x.gap <= 0:
                    yield "contact_start"
                if self.contact and x.gap > 0:
                    yield "contact_end"
                if self.contact and f.vn < 0 <= x.sol.vn:
                    yield "normal_zero"
            else:
                if old.gap <= 0 < x.gap:
                    yield "extension_start"
                if old.gap > 0 >= x.gap:
                    yield "extension_end"
                if old.b.s and old.b.s*x.b.s <= 0:
                    yield "stroke_zero"
            for name,before,after in (("stroke",s,x.sol.stroke),("pad",q,x.sol.pad)):
                if name=="pad" and old.b.locked:
                    continue
                if abs(before.drive)>1e-10 and before.drive*after.drive<=0:
                    yield name+("_reverse" if before.speed else "_release")

        state,x,a,midpoint,link,midgap = trial(h)
        signals = list(detect(x))
        if signals:
            lo,hi = 0.,h
            while hi-lo > TIME_TOL:
                mid = (lo+hi)/2
                _, probe, *_ = trial(mid,True)
                if list(detect(probe)):
                    hi = mid
                else:
                    lo = mid
            h = h if h-hi <= 1e-9 and (h==hs or h==hq) else hi
            state,x,a,midpoint,link,midgap = trial(h,True)
            signals = list(detect(x))
            if "stroke_zero" in signals:
                state,x,a,midpoint,link,midgap = trial(h,True,True)
        if x.time<=old.time or not all(isfinite(z) for z in (x.gap,x.sol.force,x.sol.vn,a.force)):
            raise ArithmeticError("Invalid step")
        if "contact_start" in signals:
            self.contact = True
        if "contact_end" in signals:
            self.contact = False
        if "normal_zero" in signals:
            g = evaluate(self.case,state,x.b.s,x.b.q,x.sol.stroke.speed+x.sol.pad.speed)
            tangent = float(sum(g.vt*g.vt)**.5)
            if self.link.eligible(x.gap,tangent):
                self.tc,self.rest = x.time,float(g.anchor_offset[0])
                self.zero = dict(left_s=old.time,left_vn_mps=f.vn,right_vn_mps=x.sol.vn,
                                 tangent_mps=tangent,rigid_vn_mps=x.vt-x.vr,
                                 internal_mps=x.sol.stroke.speed+x.sol.pad.speed,
                                 anchor_zero_x_m=self.rest)
                self.deadlines = dict(valve_complete=x.time+self.link.valve_time,
                                      attachment_complete=x.time+self.link.attachment_time)
                x,a = self.evaluate(state,x.b)
                signals.append("capture")
            else:
                signals.append("capture_rejected")
        for name,when in list(self.deadlines.items()):
            if x.time >= when:
                signals.append(name)
                del self.deadlines[name]
        self.state,self.x,self.a = state,x,a
        self.count += 1
        if old.b.locked and (not x.b.locked or x.b.q!=m.max_pad or x.sol.pad.speed):
            raise ArithmeticError("Lock drift")
        if not 0 <= prev.weight <= a.weight <= 1 or not 0 <= prev.valve <= a.valve <= 1:
            raise ArithmeticError("Non-monotonic ramp")
        if self.count%200==1 or signals:
            g = evaluate(self.case,state,x.b.s,x.b.q,x.sol.stroke.speed+x.sol.pad.speed)
            self.geometry_error=max(self.geometry_error,abs(g.gap-x.gap),abs(g.vn-x.sol.vn))
            vector=self.link.world_force(a.weight,g,(self.rest or 0.,0.,0.),state.target.rotation())
            self.force_error=max(self.force_error,abs(vector[0]-a.force),abs(vector[1]),abs(vector[2]))
        # Link power from the changing weight is external work, not damping.
        self.work += (a.weight-prev.weight)*link.potential
        f,prev = midpoint,link
        s,q = f.stroke,f.pad
        heat = h*prev.weight*self.link.translation_damping*prev.rate**2
        self.link_loss += heat
        self.loss += heat+h*(dissipation(midgap,f.vn,m,prev.bonded)+s.loss+q.loss)
        self.constraint=max(self.constraint,abs(s.reaction*s.speed),abs(q.reaction*q.speed))
        self.balance = self.energy()+self.loss-self.work-self.e0
        self.max_balance=max(self.max_balance,abs(self.balance))
        self.contact_impulse+=h*f.force
        self.connection_impulse-=h*prev.force
        J=h*(f.force-prev.force)
        self.impulse+=J
        self.step_error=max(self.step_error,abs(self.case.robot.mass*(x.vr-old.vr)+J),
                            abs(self.case.target.mass*(x.vt-old.vt)-J))
        self.dp=max(self.dp,abs(self.momentum()-self.p0))
        self.root=max(self.root,abs(x.sol.residual))
        if self.link.qualifies(a.weight,a.error,0.,abs(a.rate),0.):
            if self.stable_since is None:
                self.stable_since=x.time
        else:
            self.stable_since=None
        if signals:
            self.events.extend(dict(event=name,**self.row()) for name in signals)
        return bool(signals)

    def run(self):
        rows=[self.row()]
        while self.x.time < self.case.duration-1e-12:
            step=self.case.step*(TAIL_FACTOR if self.x.time>=TAIL_START else 1)
            end=min(self.case.duration,self.x.time+step)
            for _ in range(24):
                if self.x.time>=end-1e-14:
                    break
                changed=self.advance(min([end,*self.deadlines.values()]))
                x,a=self.x,self.a
                self.min_stroke=min(self.min_stroke,x.b.s)
                interval=5e-5 if .166<x.time<.55 else .0005 if x.time<1.5 else .002
                if changed or x.time-rows[-1]["time_s"]>=interval-1e-12:
                    rows.append(self.row())
                for field,val in (("pressure_N",x.sol.force),("tension_N",-x.sol.force),
                                  ("stroke_m",x.b.s),("extension_m",x.gap if a.bonded else 0.),
                                  ("connection_N",abs(a.force)),("stop_N",x.sol.stroke.reaction),
                                  ("total_N",abs(a.force-x.sol.force))):
                    if field not in self.maxima or val>self.maxima[field]:
                        self.maxima[field]=max(0.,val)
                        self.peak_rows[field]=self.row()
            else:
                raise ArithmeticError("Excessive event splitting")
        final=self.row()
        rows=sorted({r["time_s"]:r for r in [*rows,*self.peak_rows.values(),final]}.values(),
                    key=lambda r:r["time_s"])
        times={}
        for e in self.events:
            times.setdefault(e["event"]+"_s",e["time_s"])
        cap=next(e for e in self.events if e["event"]=="capture")
        duration=0. if self.stable_since is None else self.x.time-self.stable_since
        stable=duration>=self.link.stable_duration
        metrics=dict(case=self.case.case_id,step_s=self.case.step,steps=self.count,
                     **times,**self.maxima,min_stroke_m=self.min_stroke,
                     peak_times={k:v["time_s"] for k,v in self.peak_rows.items()},
                     capture_gap_m=cap["gap_m"],capture_stroke_m=cap["stroke_m"],
                     capture_vn_mps=cap["normal_speed_mps"],zero=self.zero,
                     stable=stable,stable_time_s=self.stable_since if stable else None,
                     final_duration_s=duration,final_error_m=-self.a.error,final_rate_mps=abs(self.a.rate),
                     final_stroke_m=self.x.b.s,final_robot_v_mps=self.x.vr,final_target_v_mps=self.x.vt,
                     impulse_Ns=self.impulse,contact_impulse_Ns=self.contact_impulse,
                     connection_impulse_Ns=self.connection_impulse,energy_error_J=self.max_balance,
                     momentum_error_Ns=self.dp,step_error_Ns=self.step_error,root_error_mps=self.root,
                     constraint_W=self.constraint,geometry_error=self.geometry_error,
                     link_error_N=self.force_error,final=final)
        return rows,self.events,metrics
