"""No reference output or expected capture timestamp used here."""
from dataclasses import replace
import unittest
import numpy as np

from config_a.phase3 import scenarios
from config_a.capture import CaptureMotion
from config_a.interface import normal, stored, dissipation
from config_a.geometry import evaluate
from config_a.series import Buffer, stroke_rate, solve

_, C, M, L = next(scenarios())


class CaptureTests(unittest.TestCase):
    def test_threshold_is_strict(self):
        self.assertTrue(L.eligible(0.,.0099999))
        self.assertFalse(L.eligible(-.003,.01))
        self.assertFalse(L.eligible(1e-12,0.))

    def test_independent_ramps(self):
        self.assertEqual(L.weights(5,None),(0.,0.))
        self.assertEqual(L.weights(.3,.3),(0.,0.))
        self.assertAlmostEqual(L.weights(.305,.3)[0],.5)
        self.assertAlmostEqual(L.weights(.305,.3)[1],.005/3)
        self.assertEqual(L.weights(1.8,.3),(1.,.5))
        self.assertEqual(L.weights(3.3,.3),(1.,1.))

    def test_extension_power_sign(self):
        for vn in (-.2,.2):
            d=.0002
            self.assertEqual(normal(d,vn,M,False),0.)
            F=normal(d,vn,M,True)
            self.assertLess(F,0)
            grad=(stored(d+1e-9,M,True)-stored(d-1e-9,M,True))/2e-9
            self.assertAlmostEqual((F+grad)*vn+dissipation(d,vn,M,True),0.,places=8)

    def test_valve_only_changes_return(self):
        drive=-20.
        values=[stroke_rate(M,M.max_stroke/8,drive,w).speed for w in (0.,.5,1.)]
        np.testing.assert_allclose(values,[-.25,-.625,-1.])
        self.assertEqual(stroke_rate(M,.01,1.,1.),stroke_rate(M,.01,1.,0.))
        self.assertEqual(stroke_rate(M,-.01,drive,1.).speed,-1.)

    def test_negative_stroke_and_locked_pad(self):
        b=Buffer(-.002,M.max_pad,True)
        with self.assertRaises(ValueError):
            solve(M,b,.0002,.1)
        ans=solve(M,b,.0002,.1,bonded=True,valve=1.)
        self.assertEqual(ans.pad.speed,0.)
        self.assertAlmostEqual(ans.vn,.1+ans.stroke.speed,places=10)
        self.assertAlmostEqual(ans.stroke.speed,(ans.force+.2)/20)

    def test_rotated_anchor_force_and_torque(self):
        sim=CaptureMotion(C,M,L)
        g=evaluate(C,sim.state)
        R=np.array([[0,-1,0],[1,0,0],[0,0,1]])
        g=replace(g,anchor_offset=np.array([.001,.002,-.001]),
                  anchor_rate=np.array([.002,-.005,.004]))
        f=L.world_force(.5,g,(0.,0.,0.),R)
        np.testing.assert_allclose(f,[1.5,-3,0])
        ar,at=np.array([.1,-.3,.2]),np.array([.6,.2,.1])
        np.testing.assert_allclose(np.cross(ar,-f),np.cross(at,-f)+np.cross(f,ar-at))

    def test_stability_includes_equal_limits_only_after_full_engagement(self):
        values=(L.stable_normal_tol,L.stable_tangent_tol,L.stable_speed_tol,L.stable_spin_tol)
        self.assertTrue(L.qualifies(1.,*values))
        self.assertFalse(L.qualifies(.999,*values))
        for i in range(4):
            v=list(values)
            v[i]*=1.00001
            self.assertFalse(L.qualifies(1.,*v))

    def test_capture_split_and_rest_at_moving_anchor(self):
        # Already at upper stop and locked, so the normal zero follows a
        # change of sign of the relative rigid-body speed inside the step.
        sim=CaptureMotion(C,M,L)
        r=replace(sim.state.robot,position=(-1.85+.055+.0004,0,0),velocity=(.0001,0,0))
        from config_a.bodies import TwoBodies
        sim.state=replace(sim.state,robot=r)
        sim.solver=TwoBodies(C,sim.state)
        sim.x,sim.a=sim.evaluate(sim.state,Buffer(.05,.005,True))
        sim.contact=True
        self.assertTrue(sim.advance(.0002))
        self.assertLess(sim.tc,.0002)
        self.assertTrue(sim.a.bonded)
        self.assertAlmostEqual(sim.a.error,0.)
        self.assertAlmostEqual(sim.a.force,0.)
        self.assertLess(sim.zero["left_vn_mps"],0.)
        self.assertGreaterEqual(sim.zero["right_vn_mps"],0.)
        sim.advance(.0002)
        self.assertGreater(sim.a.weight,0.)
        self.assertEqual(sum(e["event"]=="capture" for e in sim.events),1)
