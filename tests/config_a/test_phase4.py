"""Regression tests independent of all Python v3.5 outputs."""
from dataclasses import replace
import unittest
import numpy as np

from config_a.friction import solve,norm,cross
from config_a.geometry import aim,evaluate
from config_a.phase4 import scenarios,simulate
from config_a.series import Buffer
from config_a.spatial import Spatial,moments
from config_a.bodies import Snapshot,State


(_,A4,M,F,L),(_,A5,*_)=list(scenarios())


class SpatialTests(unittest.TestCase):
    def setUp(self):
        self.sim=Spatial(A4,M,F,L)
        self.g=replace(self.sim.x.g,gap=-.0001,vn=0.)

    def branch(self,speed,weight=0.,gap=-.0001,xi=(0.,0.,0.)):
        g=replace(self.g,gap=gap,vt=np.array([0.,speed,0.]))
        return solve(g,Buffer(),M,F,np.array(xi),True,.5,weight)

    def test_formal_aim(self):
        for c in (A4,A5):
            a=Spatial(c,M,F,L)
            self.assertAlmostEqual(a.x.g.gap,.05)
            self.assertLess(norm(a.x.g.offset-a.x.g.vt*.05/a.x.g.vn),1e-12)
            self.assertEqual(c.target.contact,c.target.anchor)
        self.assertAlmostEqual(A4.robot.position[1],.5)
        self.assertAlmostEqual(Spatial(A5,M,F,L).x.g.vn,-.3*np.cos(np.pi/18))

    def test_stick_fades_below_cap(self):
        b=self.branch(.0005,.4)
        self.assertEqual(b.regime,"stick")
        self.assertAlmostEqual(b.friction[1],-.6*450*.0005)
        self.assertEqual(norm(b.slip),0.)

    def test_slip_and_fade(self):
        for link_weight in (0.,.2,.7):
            b=self.branch(.015,link_weight)
            self.assertEqual(b.regime,"slip")
            self.assertAlmostEqual(norm(b.friction),.7*(1-link_weight))
            self.assertAlmostEqual(b.slip[1],.015-.7/450)
            self.assertAlmostEqual(b.slip_loss+b.tangent_loss,-b.friction@b.vt)

    def test_no_pressure_or_full_engagement(self):
        for link_weight,gap in ((1.,-.0001),(.3,.0001),(.3,0.)):
            b=self.branch(.05,link_weight,gap,(0.,.0003,0.))
            self.assertEqual(b.regime,"off")
            self.assertEqual(norm(b.friction),0.)
            self.assertAlmostEqual(b.elastic_rate[1],-.01)
            self.assertEqual(norm(b.slip),0.)

    def test_tension_does_not_create_coulomb_capacity(self):
        b=self.branch(.015,.4,.0001)
        self.assertLess(b.normal,0.)
        self.assertEqual(b.pressure,0.)
        self.assertEqual(norm(b.friction),0.)

    def test_friction_and_dissipation_weighted_once(self):
        full=self.branch(.015)
        partial=self.branch(.015,.4)
        np.testing.assert_allclose(partial.friction,.6*full.friction)
        self.assertAlmostEqual(partial.tangent_loss,.6*full.tangent_loss)
        self.assertAlmostEqual(partial.slip_loss,.6*full.slip_loss)

    def test_angular_velocity_frames(self):
        from config_a.spatial import Pose
        state=State((0.,)*3,(0.,)*3,(2**-.5,0.,0.,2**-.5),(1.,0.,0.))
        np.testing.assert_allclose(Pose.read(state).omega,[0.,1.,0.],atol=1e-14)
        self.assertEqual(state.omega,(1.,0.,0.))

    def test_oblique_load_closes_the_loop(self):
        g=replace(Spatial(A5,M,F,L).x.g,gap=-.00015)
        b=solve(g,Buffer(),M,F,np.zeros(3),False,0.,0.)
        self.assertAlmostEqual(b.axial,g.guide@b.contact,places=11)
        self.assertAlmostEqual(b.u,b.stroke.speed+b.pad.speed,places=10)
        self.assertAlmostEqual(b.vn,g.vn+g.normal@g.guide*b.u,places=11)
        self.assertAlmostEqual(b.friction@g.normal,0.,places=11)
        self.assertGreater(abs(b.axial-b.normal*(g.guide@g.normal)),1e-3)

    def test_full_moment_and_common_spin(self):
        r,t=self.sim.x.robot,self.sim.x.target
        g=replace(self.g,anchor_robot=np.array([.3,-.2,.6]),anchor_target=np.array([.2,.7,-.2]))
        F_Rc,F_Ra=np.array([1.,2.,3.]),np.array([3.,-.1,1.4])
        M_R,M_T,extra=moments(g,r,t,F_Rc,F_Ra)
        np.testing.assert_allclose(M_T,cross(g.point-t.p,-F_Rc)+cross(g.anchor_target-t.p,-F_Ra)+extra)
        np.testing.assert_allclose(M_R+M_T+cross(r.p-t.p,F_Rc+F_Ra),0.,atol=1e-14)
        Omega=np.array([.37,.11,-.4])
        def state(body):
            return State(body.position,tuple(np.cross(Omega,body.position)),body.quaternion,tuple(Omega))
        geom=evaluate(A4,Snapshot(0.,state(A4.robot),state(A4.target)))
        self.assertLess(norm(geom.anchor_rate),1e-13)
        self.assertLess(norm(L.world_force(1.,geom,geom.anchor_offset,np.eye(3))),1e-10)

    def test_both_tangent_directions(self):
        b=solve(replace(self.g,vt=np.array([0.,.003,.004])),Buffer(),M,F,np.zeros(3),False,0.,0.)
        np.testing.assert_allclose(b.friction,[0.,-.42,-.56],atol=1e-12)

    def test_three_axis_collision(self):
        target=replace(A4.target,contact=(-1.8,.35,.19),anchor=(-1.8,.35,.19))
        c=aim(replace(A4,target=target,target_normal=(-1.,-.15,.07),duration=.01,step=.00005),.0003)
        rows,events,r=simulate(c,M,F,L)
        self.assertEqual(events[0]["event"],"contact_start")
        self.assertTrue(all(abs(rows[-1]["target_spin"+axis])>1e-9 for axis in "xyz"))
        self.assertLess(r["checks"]["angular_Nms"],1e-7)
        self.assertLess(r["checks"]["couple_Nm"],1e-10)
