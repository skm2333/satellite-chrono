"""Independent PyChrono benchmarks. SI units and world-frame vectors throughout."""
from math import cos, exp, hypot, pi, sin, sqrt

import pychrono as ch

V = ch.ChVector3d
ROBOT_INERTIA = (0.1, 0.15, 0.13)
TARGET_INERTIA = (390.0909, 490.9091, 422.7273)
RADIUS = 0.05
K_HERTZ = 2.0e6
POISSON = 0.30
# Equal isotropic materials: E_eff = E / (2*(1-nu**2)).
YOUNG = 2 * (1 - POISSON**2) * (3 * K_HERTZ / (4 * sqrt(RADIUS)))


def system():
    sim = ch.ChSystemSMC()
    sim.SetGravitationalAcceleration(V(0, 0, 0))
    sim.SetCollisionSystemType(ch.ChCollisionSystem.Type_BULLET)
    sim.SetNumThreads(1, 1, 1)
    sim.SetTimestepperType(ch.ChTimestepper.Type_EULER_IMPLICIT_LINEARIZED)
    sim.UseMaterialProperties(True)
    sim.SetContactForceModel(ch.ChSystemSMC.Hertz)
    return sim


def body(sim, x, mass, inertia, fixed=False, shape=None, offset=0.0):
    b = ch.ChBody()
    b.SetMass(mass)
    b.SetInertiaXX(V(*inertia))
    b.SetPos(V(x, 0, 0))
    b.SetFixed(fixed)
    if shape is not None:
        b.AddCollisionShape(shape, ch.ChFramed(V(offset, 0, 0), ch.QUNIT))
    b.EnableCollision(shape is not None)
    sim.AddBody(b)
    return b


def material():
    mat = ch.ChContactMaterialSMC()
    mat.SetYoungModulus(YOUNG)
    mat.SetPoissonRatio(POISSON)
    mat.SetFriction(0.0)
    mat.SetRestitution(1.0)
    mat.SetAdhesion(0.0)
    return mat


def free_motion():
    """A1, two unrestrained bodies, live collision detection, separating."""
    sim = system()
    mat = material()
    robot = body(sim, -1.9, 10, ROBOT_INERTIA,
                 shape=ch.ChCollisionShapeSphere(mat, RADIUS), offset=0.05 - RADIUS)
    target = body(sim, 0, 1000, TARGET_INERTIA,
                  shape=ch.ChCollisionShapeBox(mat, 0.1, 1, 1), offset=-1.75)
    robot.SetPosDt(V(-0.1, 0, 0))
    rows = []
    h = 0.002
    for i in range(5001):
        if i:
            sim.DoStepDynamics(h)
        t = sim.GetChTime()
        ref = -1.9 - 0.1*t
        rows.append(dict(t_s=t, x_m=robot.GetPos().x, ref_m=ref,
                         position_error_m=(robot.GetPos()-V(ref, 0, 0)).Length(),
                         velocity_error_m_s=(robot.GetPosDt()-V(-0.1, 0, 0)).Length(),
                         target_drift_m=target.GetPos().Length(),
                         contacts=sim.GetNumContacts(),
                         force_N=max(robot.GetContactForce().Length(),
                                     target.GetContactForce().Length())))
    return rows


def known_forces():
    """Single-step initial acceleration with and without a +Y moment arm."""
    rows = []
    for arm in (0.0, 0.05):
        sim = system()
        b = body(sim, -1.9, 10, ROBOT_INERTIA)
        idx = b.AddAccumulator()
        b.EmptyAccumulator(idx)
        b.AccumulateForce(idx, V(2.6, 0, 0), b.GetPos()+V(0, arm, 0), False)
        torque = b.GetAccumulatedTorque(idx)
        sim.DoStepDynamics(1e-5)
        a, alpha = b.GetPosDt2(), b.GetAngAccParent()
        expected_torque = -arm*2.6
        expected_alpha = expected_torque/ROBOT_INERTIA[2]
        rows.append(dict(arm_y_m=arm, force_x_N=2.6, ax_m_s2=a.x, ax_ref_m_s2=0.26,
                         torque_z_Nm=torque.z, torque_ref_Nm=expected_torque,
                         alpha_z_rad_s2=alpha.z, alpha_ref_rad_s2=expected_alpha,
                         a_error_m_s2=(a-V(0.26, 0, 0)).Length(),
                         torque_error_Nm=(torque-V(0, 0, expected_torque)).Length(),
                         alpha_error_rad_s2=(alpha-V(0, 0, expected_alpha)).Length()))
    return rows


MASS, K, C, REST, X0 = 2.0, 100.0, 20.0, 0.1, 0.01
STEPS = (0.002, 0.001, 0.0005)


def oscillator_solution(t):
    """Underdamped analytical response from rest."""
    a = C/(2*MASS)
    w = sqrt(K/MASS - a*a)
    g = X0*exp(-a*t)
    return g*(cos(w*t)+a/w*sin(w*t)), -g*K/(MASS*w)*sin(w*t)


def spring_damper(h):
    sim = system()
    support = body(sim, 0, 1, (1, 1, 1), fixed=True)
    slider = body(sim, REST+X0, MASS, (0.01, 0.01, 0.01))
    guide = ch.ChLinkLockPrismatic()
    # The local Z axis of the prismatic joint is the free axis.
    guide.Initialize(slider, support, ch.ChFramed(slider.GetPos(), ch.QuatFromAngleY(pi/2)))
    sim.AddLink(guide)
    spring = ch.ChLinkTSDA()
    spring.Initialize(slider, support, True, V(), V())
    spring.SetRestLength(REST)
    spring.SetSpringCoefficient(K)
    spring.SetDampingCoefficient(C)
    sim.AddLink(spring)
    rows = []
    for i in range(round(1.6/h)+1):
        if i:
            sim.DoStepDynamics(h)
        t = sim.GetChTime()
        x, v = slider.GetPos().x-REST, slider.GetPosDt().x
        xr, vr = oscillator_solution(t)
        rows.append(dict(h_s=h, t_s=t, x_m=x, x_ref_m=xr, v_m_s=v, v_ref_m_s=vr,
                         x_error_m=abs(x-xr), v_error_m_s=abs(v-vr),
                         transverse_m=hypot(slider.GetPos().y, slider.GetPos().z),
                         energy_J=0.5*(K*x*x+MASS*v*v), energy_ref_J=0.5*(K*xr*xr+MASS*vr*vr)))
    return rows


class ContactLog(ch.ReportContactCallback):
    def __init__(self):
        super().__init__()
        self.records = []

    def OnReportContact(self, pA, pB, plane, distance, radius, force, torque, a, b, offset):
        # Contact coordinates have X along the contact normal.
        self.records.append((-distance, radius, abs(force.x), hypot(force.y, force.z)))
        return True


def hertz():
    """Sample the unadvanced system at zero speed, without added normal loads."""
    rows = []
    previous_radius = ch.ChCollisionInfo.GetDefaultEffectiveCurvatureRadius()
    try:
        ch.ChCollisionInfo.SetDefaultEffectiveCurvatureRadius(RADIUS)
        for d in (0.0, 0.0001, 0.0005, 0.001):
            sim = system()
            mat = material()
            # Box right face at X=0. The non-contact control has a 1 mm gap.
            wall = body(sim, -0.05, 1, (1, 1, 1), fixed=True,
                        shape=ch.ChCollisionShapeBox(mat, 0.1, 1, 1))
            ball = body(sim, RADIUS-d if d else RADIUS+0.001, 1, (0.001,)*3,
                        shape=ch.ChCollisionShapeSphere(mat, RADIUS))
            sim.Setup()
            sim.GetCollisionSystem().Initialize()
            sim.ComputeCollisions()
            contacts = sim.GetContactContainer()
            log = ContactLog()
            contacts.ReportAllContacts(log)
            contacts.ComputeContactForces()
            if len(log.records) != int(d > 0):
                raise RuntimeError(f"Indentation {d} m: unexpected contacts {log.records}")
            detected, radius, normal, tangent = log.records[0] if d else (0., 0., 0., 0.)
            expected = K_HERTZ*d**1.5
            rows.append(dict(indent_m=d, gap_m=-d if d else 0.001, measured_m=detected,
                             radius_m=radius, contacts=len(log.records), force_N=normal,
                             force_x_N=ball.GetContactForce().x, tangent_N=tangent,
                             reaction_error_N=(ball.GetContactForce()+wall.GetContactForce()).Length(),
                             speed_m_s=ball.GetPosDt().Length(), force_ref_N=expected,
                             relative_error=abs(normal/expected-1) if expected else 0.,
                             law_error_N=abs(normal-K_HERTZ*detected**1.5)))
    finally:
        ch.ChCollisionInfo.SetDefaultEffectiveCurvatureRadius(previous_radius)
    return rows
