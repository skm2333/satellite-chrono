"""Regression tests use physical inputs and identities, never v3.5 trajectories."""
from dataclasses import replace
import unittest
from math import cbrt

from config_a.phase2 import scenarios
from config_a.interface import pressure, dissipation
from config_a.events import time_to_limit, travel
from config_a.series import Buffer, rate, solve
from config_a.advance import Motion


_, CASE, M = next(scenarios())


class Normal(unittest.TestCase):
    def test_one_sided(self):
        for vn in [-.3,0.,.3]:
            self.assertEqual(pressure(.001,vn,M),0.)
            self.assertEqual(pressure(0.,vn,M),0.)
        self.assertAlmostEqual(pressure(-.0001,-.3,M),2.06)
        self.assertAlmostEqual(pressure(-.0001,.3,M),2.)
        self.assertEqual(dissipation(-.0001,.3,M),0.)
        self.assertAlmostEqual(dissipation(-.0001,-.3,M),.018)

    def test_compression_closed_form(self):
        # Zero internal deflections, both dashpots on the compression branch.
        ans=solve(M, Buffer(), -.00004, -.3)
        d=.00004**1.5
        f=d*(2e6+2e5*.3)/(1+2e5*d*(1/5+1/20))
        self.assertAlmostEqual(ans.force,f,places=11)
        self.assertAlmostEqual(ans.pad.speed,f/5)
        self.assertAlmostEqual(ans.stroke.speed,f/20)
        self.assertAlmostEqual(ans.vn,-.30+f*.25)

    def test_projection_and_residual(self):
        for a_n in [0.,.8,1.]:
            for velocity in [-.3,.1]:
                a=solve(M, Buffer(.017,.002),-.0002,velocity,a_n)
                self.assertAlmostEqual(a.axial,a_n*a.force)
                self.assertAlmostEqual(a.vn,velocity+a_n*(a.pad.speed+a.stroke.speed),places=11)
                self.assertGreaterEqual(min(a.pad.loss,a.stroke.loss),0.)
                self.assertLess(abs(a.residual),1e-10)

    def test_locked_after_separation(self):
        a=solve(M,Buffer(.04,.005,True),.001,.02)
        self.assertEqual(a.force,0.)
        self.assertEqual(a.pad.speed,0.)
        self.assertLess(a.stroke.speed,0.)
        self.assertAlmostEqual(a.pad.reaction,-120*.005**1.35)

    def test_invalid_state(self):
        for b in [Buffer(-.01), Buffer(.051), Buffer(.01,.005,False), Buffer(.01,0,True)]:
            with self.assertRaises(ValueError):
                solve(M,b,0,0)
        with self.assertRaises(ValueError):
            replace(M,pad_base=0.)

    def test_directional_stops(self):
        for x,drive in [(0.,-1.),(.05,1.)]:
            held=rate(x,.05,drive,20)
            self.assertEqual((held.speed,held.reaction),(0.,drive))
            free=rate(x,.05,-drive,20)
            self.assertAlmostEqual(free.speed,-drive/20)
            self.assertEqual(free.reaction,0.)

    def test_cube_root_and_reversal(self):
        for d in (3.,-3.):
            a=rate(.02,.05,d,20)
            t=time_to_limit(.02,.05,a)
            target=.05 if d>0 else 0.
            self.assertAlmostEqual(t,3*.05*20*cbrt(abs(target-.02)/.05)/3)
            self.assertAlmostEqual(travel(.02,.05,a,t,t*.5),target+(.02-target)/8)
            self.assertEqual(travel(.02,.05,a,t,t),target)

    def test_split_discards_trial(self):
        sim=Motion(replace(CASE,step=.0001),M)
        sim.advance(.18)  # trial straddles first touch, commit only that event
        self.assertEqual([e["event"] for e in sim.events],["contact_start"])
        self.assertAlmostEqual(sim.x.time,1/6,places=9)
        self.assertFalse(sim.x.b.locked)
        self.assertEqual(sim.impulse,0.)
        self.assertEqual(sim.loss,[0.,0.,0.])

    def test_reject_unsupported_motion(self):
        with self.assertRaises(ValueError):
            Motion(replace(CASE,robot=replace(CASE.robot,velocity=(.3,.01,0))),M)
