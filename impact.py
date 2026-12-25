"""Two-body, central, frictionless impact. No external force is applied to Chrono."""
import math
from math import sqrt, log, pi, hypot
from contextlib import contextmanager
import pychrono as ch
from cases import ContactLog, K_HERTZ, RADIUS
from geometry import GAP, R_TIP, T_FACE, M_R, M_T, MU, R_X0, make_scene

C_REF = 2.0e5
SPEEDS = (0.10, 0.30, 0.50)
CAL_SPEED = 0.30
STEPS = (1e-4, 5e-5, 2.5e-5)
FINE = STEPS[-1]


@contextmanager
def contact_radius():
    previous = ch.ChCollisionInfo.GetDefaultEffectiveCurvatureRadius()
    ch.ChCollisionInfo.SetDefaultEffectiveCurvatureRadius(RADIUS)
    try:
        yield
    finally:
        ch.ChCollisionInfo.SetDefaultEffectiveCurvatureRadius(previous)


def restitution_reference(speed):
    """Exact rebound ratio for the isolated compression-only damping term of (2-19)."""
    a = C_REF/K_HERTZ
    return sqrt(2*(a*speed-math.log1p(a*speed)))/(a*speed)


def force_native(depth, closing, restitution):
    # ChContactSMC.cpp, Hertz, material-property mode, no adhesion.
    # This is a diagnostic, not an input to the simulation.
    q = log(restitution)
    sn = 1.5*K_HERTZ*sqrt(max(depth,0.))
    cn = -2*sqrt(5/6)*q/hypot(q,pi)*sqrt(sn*MU)
    return max(0., K_HERTZ*max(depth,0.)**1.5 + cn*closing)


def force_interface(depth, closing, _):
    return max(depth,0.)**1.5*(K_HERTZ + C_REF*max(0.,closing))


def scalar_solution(speed, e, law, dt=5e-6):
    """Independent reduced-mass RK4 integration, beginning at exact touch."""
    d, u, t, peak, max_depth = 0., speed, 0., 0., 0.
    trace = []

    def accel(x,v):
        return -law(x,v,e)/MU

    for i in range(int(.12/dt)):
        f = law(d,u,e)
        peak, max_depth = max(peak,f), max(max_depth,d)
        if i % 10 == 0:
            trace.append(dict(time_s=t, force_N=f, depth_m=d, closing_m_s=u))
        k1 = accel(d,u)
        u2 = u+dt*k1/2
        k2 = accel(d+dt*u/2,u2)
        u3 = u+dt*k2/2
        k3 = accel(d+dt*u2/2,u3)
        u4 = u+dt*k3
        k4 = accel(d+dt*u3,u4)
        dn = d+dt*(u+2*u2+2*u3+u4)/6
        un = u+dt*(k1+2*k2+2*k3+k4)/6
        if dn <= 0 and u < 0:
            frac = d/(d-dn)
            sep = t + dt*frac
            out = -(u+(un-u)*frac)
            trace.append(dict(time_s=sep,force_N=0.,depth_m=0.,closing_m_s=-out))
            return dict(rebound=out/speed, peak_N=peak, duration_s=sep,
                        max_depth_m=max_depth, impulse_Ns=MU*(speed+out),
                        loss_J=.5*MU*(speed**2-out**2)), trace
        t, d, u = t+dt, dn, un
    raise RuntimeError("Reference integration did not reach separation")


def calibrate():
    """One scalar target only. Refit neither the other velocities nor the peak force."""
    target = restitution_reference(CAL_SPEED)
    lo, hi = .90, 1.
    for _ in range(21):
        trial = (lo+hi)/2
        out = scalar_solution(CAL_SPEED,trial,force_native)[0]["rebound"]
        if out < target:
            lo = trial
        else:
            hi = trial
    return (lo+hi)/2


def pose(b):
    p, q = b.GetPos(), b.GetRot()
    return (p.x,p.y,p.z,q.e0,q.e1,q.e2,q.e3)


def run(speed, setting, h, keep=False):
    with contact_radius():
        return _run(speed,setting,h,keep)


def _run(speed, setting, h, keep):
    sim, r, t, mat = make_scene(speed,setting,visuals=keep)
    actual = mat.GetRestitution()
    logbook = ContactLog()
    container = sim.GetContactContainer()
    trace = []
    first = sep = max_at = peak_at = onset = None
    peak = depth_peak = impulse = loss_work = 0.
    momentum_err = residual = law_error = depth_error = force_pair = 0.
    free_v_error = free_x_error = radius_error = max_spin = max_lateral = 0.
    prev_gap = GAP
    prev_time = 0.
    contact_steps = 0
    # Chrono's default SMC force report after DoStepDynamics belongs to the
    # geometry/velocity at the start of that step. Verify this via impulse balance.
    for i in range(math.ceil((GAP/speed+.14)/h)+1):
        tm = sim.GetChTime()
        x1,x2 = r.GetPos().x,t.GetPos().x
        v1,v2 = r.GetPosDt().x,t.GetPosDt().x
        gap = (x2+T_FACE)-(x1+R_TIP)
        u = v1-v2
        if first is None and gap <= 0 < prev_gap:
            first = prev_time+h*prev_gap/(prev_gap-gap)
        if first is not None and sep is None and prev_gap <= 0 < gap and u < 0:
            sep = prev_time+h*(-prev_gap)/(gap-prev_gap)
        if first is None:
            free_x_error = max(free_x_error,abs(x1-(R_X0+speed*tm)),abs(x2))
            free_v_error = max(free_v_error,abs(v1-speed),abs(v2))
        prev_time,prev_gap = tm,gap
        momentum_err = max(momentum_err,abs(M_R*v1+M_T*v2-M_R*speed))
        sample = keep and (i % round(.001/h)==0 or abs(gap)<.0003 or
                           (first is not None and sep is None))
        if sample:
            pr,pt = pose(r),pose(t)
        sim.DoStepDynamics(h)
        f = -r.GetContactForce().x
        ft = t.GetContactForce().x
        force_pair = max(force_pair,abs(f-ft))
        if f < -1e-9:
            raise RuntimeError("Attraction in a nonadhesive normal collision")
        depth, formula = 0.,0.
        if sim.GetNumContacts():
            logbook.records.clear()
            container.ReportAllContacts(logbook)
            if len(logbook.records)!=1:
                raise RuntimeError("Expected one contact pair")
            depth, radius, fn, tangent = logbook.records[0]
            if onset is None and f > 0:
                onset = tm
            radius_error = max(radius_error,abs(radius-RADIUS))
            depth_error = max(depth_error,abs(depth+gap))
            formula = force_native(depth,u,actual)
            law_error = max(law_error,abs(f-formula),abs(f-fn),tangent)
            loss_work += (f-K_HERTZ*depth**1.5)*u*h
            contact_steps += 1
            max_spin = max(max_spin,r.GetAngVelParent().Length(),t.GetAngVelParent().Length())
            max_lateral = max(max_lateral,hypot(r.GetPosDt().y,r.GetPosDt().z),
                              hypot(t.GetPosDt().y,t.GetPosDt().z))
        if f > peak:
            peak,peak_at = f,tm
        if -gap > depth_peak:
            depth_peak,max_at = -gap,tm
        impulse += f*h
        residual = max(residual,abs(M_R*(r.GetPosDt().x-speed)+impulse),
                       abs(M_T*t.GetPosDt().x-impulse))
        if sample:
            row = dict(time_s=tm,gap_m=gap,depth_m=depth,closing_m_s=u,force_N=f,
                       force_pred_N=formula,robot_vx=v1,target_vx=v2,
                       kinetic_J=.5*(M_R*v1*v1+M_T*v2*v2),
                       elastic_J=0.4*K_HERTZ*depth**2.5,impulse_Ns=impulse-f*h)
            for prefix, p in (("r",pr),("t",pt)):
                row.update(zip([prefix+"_"+k for k in ("x","y","z","qw","qx","qy","qz")],p))
            trace.append(row)
        if sep is not None and tm >= sep+.065:
            break
    if None in (first,onset,sep,peak_at,max_at) or not contact_steps:
        raise RuntimeError("Missing contact or rebound")
    loss=.5*(M_R*speed**2-M_R*v1*v1-M_T*v2*v2)
    return dict(speed_m_s=speed,h_s=h,setting=actual,touch_s=first,onset_s=onset,
                peak_s=peak_at,max_depth_s=max_at,separation_s=sep,duration_s=sep-first,
                peak_N=peak,max_depth_m=depth_peak,impulse_Ns=impulse,
                robot_exit_m_s=v1,target_exit_m_s=v2,rebound=-u/speed,loss_J=loss,
                damping_work_J=loss_work,energy_residual_J=abs(loss-loss_work),
                law_max_error_N=law_error,geometry_max_error_m=depth_error,
                radius_error_m=radius_error,action_reaction_error_N=force_pair,
                momentum_error_Ns=momentum_err,impulse_error_Ns=residual,
                drift_m=free_x_error,drift_m_s=free_v_error,spin_rad_s=max_spin,
                lateral_m_s=max_lateral,contact_steps=contact_steps),trace
