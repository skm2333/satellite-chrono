"""Independent checks of bodies, frame conventions, geometry and restart."""
import unittest
from dataclasses import replace
from math import cos, sin, sqrt
import numpy as np

from config_a.bodies import Load, TwoBodies, pair
from config_a.geometry import evaluate, aim
from config_a.scenarios import load_cases

CASES = load_cases()


def check(actual, expected, atol=1e-11):
    np.testing.assert_allclose(actual, expected, rtol=0, atol=atol)


class RigidTests(unittest.TestCase):
    def test_input_guards(self):
        c = CASES["A1"]
        for kw in (dict(mass=0), dict(inertia=(1, 1, 4, 0, 0, 0)),
                   dict(velocity=(0, 0, np.nan)), dict(quaternion=(0,)*4)):
            with self.assertRaises(ValueError):
                replace(c.robot, **kw)
        a = TwoBodies(c)
        for dt in [0, -1, np.nan]:
            with self.assertRaises(ValueError):
                a.step(dt)

    def test_force_replacement(self):
        a = TwoBodies(CASES["central"])
        p = a.case.robot.position
        positive = Load("robot", p, (2.6, 0., 0.))
        negative = replace(positive, force=(-2.6, 0., 0.))
        check(a.step(.01, [positive]).robot.velocity, (.0026, 0, 0))
        check(a.step(.01).robot.velocity, (.0026, 0, 0))
        check(a.step(.01, [negative]).robot.velocity, (0,0,0))
        check(a.step(.01, [positive, negative]).robot.velocity, (0,0,0))

    def test_pure_couple_all_axes(self):
        for axis in np.eye(3):
            a = TwoBodies(CASES["central"])
            moment = axis * .12
            load = Load("robot", (0,0,0), (0,0,0), moment)
            r = a.step(.001, [load]).robot
            check(r.velocity, (0,0,0))
            check(r.omega, .001*moment/np.array([.1,.15,.13]))

    def test_rotated_body_off_diagonal_inertia(self):
        c = CASES["central"]
        spec = replace(c.robot, quaternion=(sqrt(.5),0,0,sqrt(.5)),
                       inertia=(.1,.15,.13,.005,-.006,.003))
        a = TwoBodies(replace(c, robot=spec))
        f, arm = np.array([1., -2., .7]), np.array([.01, .03, -.05])
        load = Load("robot", spec.position+arm, f)
        dt = 1e-5
        state = a.step(dt, [load])
        mx, my, mz = np.cross(arm, f)
        expected = np.linalg.solve(spec.tensor, [my, -mx, mz])
        check(state.robot.omega, expected*dt)
        check(state.robot.velocity, f*dt/10.)

    def test_multiple_pairs(self):
        a = TwoBodies(CASES["central"])
        loads = pair((-1.85,.05,0), (-2.6,0,0)) + pair((-1.85,0,.05), (0,.6,0))
        sample = a.step(.0001, loads)
        check(np.array(sample.robot.velocity)*10+np.array(sample.target.velocity)*1000, 0)
        for label in ("robot", "target"):
            spec = getattr(a.case,label)
            torque = sum(np.cross(np.subtract(k.point,spec.position),k.force)
                         for k in loads if k.role==label)
            check(spec.tensor @ getattr(sample,label).omega, torque*.0001)

    def test_torque_free_principal_axes(self):
        # Body-to-world rotation, initial attitude is +90 degrees about world Z.
        c = CASES["central"]
        for axis in np.eye(3):
            q = (sqrt(.5),0,0,sqrt(.5))
            r = replace(c.robot, quaternion=q, omega=axis*.7)
            a = TwoBodies(replace(c, robot=r))
            for _ in range(200):
                last = a.step(.001)
            x,y,z = axis*sin(.07)
            w = cos(.07)
            expected = np.array((w-z, x-y, y+x, w+z))*sqrt(.5)
            check(last.robot.quaternion, expected, 1e-9)
            check(last.robot.omega, axis*.7)

    def test_free_euler_equation(self):
        c = CASES["spin"]
        a = TwoBodies(c)
        dt = .00001
        s = a.step(dt)
        for role in ("robot", "target"):
            spec = getattr(c, role)
            expected = np.linalg.solve(spec.tensor, -np.cross(spec.omega, spec.tensor @ spec.omega))
            check(np.subtract(getattr(s,role).omega, spec.omega)/dt, expected, 1e-8)

    def test_restart_and_replay(self):
        c = CASES["spin"]
        a = TwoBodies(c)
        loads = pair((-1.85, .05, .04), (.21, .15, -.07))
        for _ in range(60):
            a.step(.001, loads)
        saved = a.snapshot()
        b = TwoBodies(c, saved)
        for i in range(80):
            forces = loads if i % 3 else ()
            s, r = a.step(.001, forces), b.step(.001, forces)
        check(s.time, .14)
        check(r.time, s.time)
        for role in ("robot", "target"):
            for field in ("position","velocity","quaternion","omega"):
                check(getattr(getattr(s, role), field), getattr(getattr(r, role), field))

    def test_no_native_contact_across_plane(self):
        c = CASES["approach"]
        a = TwoBodies(c)
        s = a.step(.18)
        self.assertLess(evaluate(c,s).gap,0)
        check(s.robot.velocity, (.3,0,0))
        check(s.target.velocity, (0,0,0))
        self.assertEqual(a.system.GetNumContacts(), 0)


class GeometryTests(unittest.TestCase):
    def test_aim_and_offset(self):
        c = CASES["approach"]
        t = replace(c.target, contact=(-1.8,.5,0), anchor=(-1.8,.5,0))
        c = aim(replace(c, target=t), .05)
        check(c.robot.position, (-1.9,.5,0))
        check(evaluate(c, TwoBodies(c).snapshot()).anchor_offset, (-.05,0,0))
        with self.assertRaises(ValueError):
            aim(c, .05, (1,0,0))
        c = aim(c, .05, (0,.02,0), s=.004, q=.001)
        g = evaluate(c, TwoBodies(c).snapshot(), .004,.001,.24)
        check((g.gap,g.vn),(.05,-.06))
        check(g.offset,(0,.02,0))

    def test_common_rotation(self):
        c = CASES["central"]
        r = replace(c.robot, omega=(0,0,.2), velocity=(0,-.38,0))
        t = replace(c.target, omega=(0,0,.2))
        c = replace(c, robot=r, target=t)
        g = evaluate(c, TwoBodies(c).snapshot())
        check(g.anchor_rate, 0)
        check(g.vt, 0)
        check(g.vn, 0)

    def test_moving_plane_derivatives(self):
        c = CASES["approach"]
        c = replace(c, target_normal=(-.9,.3,.1))
        base = TwoBodies(c).snapshot()
        def moving(t):
            def turn(b, theta, rate):
                half = (theta + rate*t)/2
                return replace(b, quaternion=(cos(half),0,0,sin(half)),
                               omega=(0,0,rate),position=b.position+np.multiply(b.velocity,t))
            state = replace(base, robot=turn(base.robot,.2,.31), target=turn(base.target,-.1,-.09))
            return evaluate(c,state,.01+.15*t,.001+.02*t,.17)
        dt = 1e-5
        a,b,m = moving(-dt),moving(dt),moving(0)
        check((b.gap-a.gap)/(2*dt),m.vn,1e-9)
        check((b.anchor_offset-a.anchor_offset)/(2*dt),m.anchor_rate,1e-9)
        check(m.normal @ m.vt,0)
