"""Accepted-step diagnostics in SI. Contact/anchor moments use world coordinates."""
from math import atan2
import numpy as np

from .friction import cross, norm
from .interface import dissipation,stored
from .series import stored as series_energy


def angle(R):
    axis=np.array((R[2,1]-R[1,2],R[0,2]-R[2,0],R[1,0]-R[0,1]))
    return atan2(norm(axis),float(R.trace()-1))


class Monitor:
    def __init__(self,sim):
        self.sim=sim
        x=sim.x
        self.orientation=x.robot.R.T@x.target.R
        self.P,self.H,self.E=self.balance(x)
        self.loss=np.zeros(7)
        self.work=self.slip=self.path=self.pre_slip=0.
        self.impulse=np.zeros(3)
        self.events=[]
        self.maxima={}
        self.limits={}
        self.peak_times={}
        self.stable_since=None
        self.steps=0
        self.energy=self.dp=self.dh=0.
        self.pre_path=0.
        self.min_s=0.
        self.last=None
        self.rows=[self.row(x)]
        self.extrema={}

    def balance(self,x):
        p,h=np.zeros(3),np.zeros(3)
        energy=series_energy(self.sim.m,x.b)+stored(x.g.gap,self.sim.m,x.bonded)
        for body,(mass,J,_) in zip((x.robot,x.target),self.sim.params):
            linear=mass*body.v
            spin=body.R@(J@(body.R.T@body.omega))
            p+=linear
            h+=cross(body.p,linear)+spin
            energy+=.5*(linear@body.v+spin@body.omega)
        # (2-51): w V_t + lambda V_a. Keep the common factor outside.
        energy+=.5*((1-x.weight)*self.sim.friction.tangent_stiffness*(x.xi@x.xi)
                    +x.weight*self.sim.link.translation_stiffness*(x.deformation@x.deformation))
        return p,h,energy

    def errors(self,x):
        n=self.sim.case.target_normal
        en=float(x.deformation@n)
        return en,norm(x.deformation-np.multiply(n,en)),norm(x.g.anchor_rate),norm(x.robot.omega-x.target.omega)

    def row(self,x):
        g,f=x.g,x.f
        en,et,speed,spin=self.errors(x)
        row=dict(time_s=x.time,phase=("H" if x.weight==1 else "E") if x.bonded else
                 ("C" if self.sim.contact else "A"),locked=int(x.b.locked),regime=f.regime,
                 gap_m=g.gap,normal_speed_mps=f.vn,tangent_speed_mps=norm(f.vt),
                 stroke_m=x.b.s,pad_m=x.b.q,ds_mps=f.stroke.speed,dq_mps=f.pad.speed,
                 B=x.valve,connection_weight=x.weight,normal_N=f.normal,axial_N=f.axial,
                 friction_N=norm(f.friction),cap_N=(1-x.weight)*self.sim.friction.friction*f.pressure,
                 slip_mps=norm(f.slip),slip_m=self.slip,path_m=self.path,
                 connection_N=norm(x.fa),target_moment_Nm=norm(x.mt),robot_moment_Nm=norm(x.mr),
                 extra_moment_Nm=norm(x.extra),normal_error_m=en,tangent_error_m=et,
                 error_rate_mps=speed,relative_spin_radps=spin,
                 target_spin_radps=norm(x.target.omega),
                 angle_rad=angle(x.target.R.T@x.robot.R@self.orientation),
                 momentum_error_Ns=self.dp,angular_error_Nms=self.dh,energy_error_J=self.energy,
                 dissipation_J=sum(self.loss),switch_work_J=self.work,root_error_mps=f.residual)
        for name,body,v in (("robot",self.sim.state.robot,x.robot),("target",self.sim.state.target,x.target)):
            for suffix,data,axes in (("r",v.p,"xyz"),("q",body.quaternion,"wxyz"),
                                     ("v",v.v,"xyz"),("spin",v.omega,"xyz")):
                row.update({name+"_"+suffix+j:z for j,z in zip(axes,data)})
        for label,vector in (("friction_N",f.friction),("contact_N",f.contact),("link_N",x.fa),
                             ("extra_Nm",x.extra),("target_Nm",x.mt),("robot_Nm",x.mr),
                             ("slip_mps",f.slip),("xi_local_m",x.xi)):
            row.update({label+"_"+j:z for j,z in zip("xyz",vector)})
        return row

    def accept(self,old,mid,x,events):
        self.steps+=1
        h=x.time-old.time
        m=self.sim.m
        L=self.sim.link
        C=self.sim.friction
        a=mid.f
        # D_n, D_q, D_s, three parts of w D_t, lambda D_a (2-53, 2-56).
        self.loss+=h*np.array([dissipation(mid.g.gap,a.vn,m,mid.bonded),
            a.pad.loss,a.stroke.loss,a.tangent_loss,a.slip_loss,a.decay_loss,
            mid.weight*L.translation_damping*(mid.g.anchor_rate@mid.g.anchor_rate)])
        self.work+=.5*(x.weight-old.weight)*(L.translation_stiffness*(mid.deformation@mid.deformation)
                                            -C.tangent_stiffness*(mid.xi@mid.xi))
        self.slip+=h*norm(a.slip)
        if a.pressure>0:
            self.path+=h*norm(a.vt)
        if not old.bonded:
            self.pre_slip,self.pre_path=self.slip,self.path
        self.impulse+=h*(a.contact+mid.fa)
        p,H,E=self.balance(x)
        self.dp,self.dh=norm(p-self.P),norm(H-self.H)
        # (3-7): r_E = E - E(0) + E_d - W_lambda.
        self.energy=E+sum(self.loss)-self.work-self.E
        f,g=x.f,x.g
        en,et,speed,spin=self.errors(x)
        if L.qualifies(x.weight,en,et,speed,spin):
            if self.stable_since is None:
                self.stable_since=x.time
        else:
            self.stable_since=None
        self.min_s=min(self.min_s,x.b.s)
        if old.b.locked and (x.b.q!=m.max_pad or not x.b.locked):
            raise ArithmeticError("Lost irreversible pad compression")
        if not (old.weight<=x.weight<=1 and old.valve<=x.valve<=1):
            raise ArithmeticError("Invalid engagement")
        # Moments (2-42)–(2-44) and branch powers (2-52).
        explicit=cross(g.point-x.target.p,-f.contact)+cross(g.anchor_target-x.target.p,-x.fa)+x.extra
        rigid=(f.contact+x.fa)@(x.robot.v-x.target.v)+x.mr@x.robot.omega+x.mt@x.target.omega
        power=f.normal*f.vn+f.friction@f.vt-f.axial*f.u+x.fa@(x.target.R@g.anchor_rate)
        checks=dict(momentum_Ns=self.dp,angular_Nms=self.dh,energy_J=abs(self.energy),
                    root_mps=abs(f.residual),couple_Nm=norm(x.mt-explicit),power_W=abs(rigid-power),
                    cap_N=max(0.,norm(f.friction)-(1-x.weight)*C.friction*f.pressure),
                    normal_xi_m=abs(x.xi@self.sim.case.target_normal),
                    normal_ft_N=abs(g.normal@f.friction),off_N=norm(f.friction) if x.weight==1 else 0.,
                    constraint_W=abs(f.stroke.speed*f.stroke.reaction)+abs(f.pad.speed*f.pad.reaction))
        if not np.isfinite(list(checks.values())).all():
            raise ArithmeticError("Nonfinite balance")
        for name,v in checks.items():
            self.limits[name]=max(self.limits.get(name,0.),v)
        values=dict(pressure_N=f.pressure,tension_N=max(0.,-f.normal),stroke_m=x.b.s,
                    friction_N=norm(f.friction),target_moment_Nm=norm(x.mt),robot_moment_Nm=norm(x.mr),
                    extra_moment_Nm=norm(x.extra),connection_N=norm(x.fa),target_spin_radps=norm(x.target.omega),
                    angle_rad=angle(x.target.R.T@x.robot.R@self.orientation))
        if not old.bonded:
            values.update(pre_friction_N=values["friction_N"],pre_moment_Nm=values["target_moment_Nm"])
        peaks=[k for k,v in values.items() if v>self.maxima.get(k,-1)]
        interval=.00005 if .165<x.time<.21 else .00025 if x.time<.6 else .001 if x.time<1.5 else .002
        keep=events or x.time-self.rows[-1]["time_s"]>=interval-1e-12
        if peaks or keep:
            row=self.row(x)
            for k in peaks:
                self.maxima[k]=values[k]
                self.peak_times[k]=x.time
                self.extrema[k]=row
            if keep:
                self.rows.append(row)
            for event in events:
                self.events.append(dict(event=event,prior_vn_mps=old.f.vn,
                    gate_margin_mps=L.capture_tangent_speed-norm(f.vt),**row))

    def finish(self):
        x=self.sim.x
        rows=sorted({r["time_s"]:r for r in [*self.rows,*self.extrema.values(),self.row(x)]}.values(),
                    key=lambda r:r["time_s"])
        times={}
        for e in self.events:
            times.setdefault(e["event"]+"_s",e["time_s"])
        cap=next((e for e in self.events if e["event"]=="capture"),None)
        duration=0. if self.stable_since is None else x.time-self.stable_since
        en,et,speed,spin=self.errors(x)
        stable=duration>=self.sim.link.stable_duration
        metrics=dict(case=self.sim.case.case_id,step_s=self.sim.case.step,steps=self.steps,end_s=x.time,
                     **times,**self.maxima,peak_times=self.peak_times,checks=self.limits,
                     capture_vt_mps=cap["tangent_speed_mps"] if cap else None,
                     pre_slip_m=self.pre_slip,pre_path_m=self.pre_path,slip_m=self.slip,path_m=self.path,
                     slip_J=self.loss[4],tangent_J=self.loss[3],work_J=self.work,min_stroke_m=self.min_s,
                     losses_J=dict(zip(("normal","pad","stroke","tangent","slip","decay","link"),self.loss)),
                     impulse_Ns=norm(self.impulse),final_normal_m=en,final_tangent_m=et,
                     final_rate_mps=speed,final_spin_radps=spin,final_duration_s=duration,
                     stable=stable,stable_time_s=self.stable_since if stable else None)
        return rows,self.events,metrics
