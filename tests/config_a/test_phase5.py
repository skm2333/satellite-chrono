"""Local tests use only the independent Chrono model and analytic invariants."""
from dataclasses import replace
from math import cos,sin,radians
import unittest

from config_a.phase5 import scenarios,simulate,Spatial,LimitMonitor
from config_a.geometry import aim, aim_axial

(_,B4,M,F,L),(_,B5,*_),(_,B6,*_)=list(scenarios())


class LimitsTests(unittest.TestCase):
    def test_aimed_high_speed_pair(self):
        for case,yaw in ((B5,0),(B6,10)):
            self.assertEqual(case.target.contact,case.target.anchor)
            self.assertAlmostEqual(case.target.contact[1],.5)
            g=Spatial(case,M,F,L).x.g
            self.assertAlmostEqual(g.gap,.05)
            self.assertAlmostEqual(g.vn,-.5*cos(radians(yaw)))
            self.assertAlmostEqual(g.offset[1]-g.vt[1]*g.gap/g.vn,0)
            self.assertAlmostEqual(case.robot.velocity[1],.5*sin(radians(yaw)))
        self.assertAlmostEqual(B4.robot.velocity[0],.3*cos(radians(10)))

    def test_b6_rejection(self):
        self.assertAlmostEqual(B6.robot.position[1], .48250124208123024)
        self.assertEqual(B6.target_normal,(-1.,0.,0.))
        _,events,r=simulate(replace(B6,duration=.32),M,F,L)
        self.assertEqual(r["outcome"],"separated")
        self.assertEqual(r["stroke_hits"],1)
        self.assertEqual(r["crossings"][0]["reason"],"tangent_speed")
        self.assertNotIn("capture_s",r)
        self.assertAlmostEqual(r["zero_vt_mps"],.023255,places=6)
        self.assertLess(r["normal_zero_s"],r["contact_end_s"])

    def test_historical_plus5_capture(self):
        _,_,r=simulate(aim_axial(replace(B6,duration=.32),.05,5),M,F,L)
        self.assertEqual(r["outcome"],"captured")
        self.assertAlmostEqual(r["zero_vt_mps"],.009535,places=6)

    def test_equal_gate_not_accepted(self):
        self.assertFalse(L.eligible(-.002,L.capture_tangent_speed))
        self.assertFalse(L.eligible(.00001,0.))
        self.assertTrue(L.eligible(-.002,.009999))

    def test_shortened_free_approach_rejection(self):
        # Shift only the free-flight portion, never an accepted contact state.
        case=aim_axial(replace(B6,step=.0001,duration=.20),.001,5.2)
        rows,ev,r=simulate(case,M,F,L)
        self.assertEqual(r["outcome"],"separated")
        self.assertLess(r["margin_mps"],0.)
        self.assertEqual(r["stroke_hits"],1)
        self.assertNotIn("capture_s",r)
        self.assertEqual(r["tension_N"],0.)
        self.assertTrue(all(row["connection_weight"]==row["connection_N"]==row["B"]==0 for row in rows))
        self.assertGreater(r["final_gap_m"],0.)

    def test_inactive_free_flight_has_no_events(self):
        c=replace(B4,duration=.001)
        _,ev,r=simulate(c,M,F,L)
        self.assertEqual(ev,[])
        self.assertEqual(r["outcome"],"free")
        self.assertIsNone(r["zero_vt_mps"])

    def test_checkpoint_is_reversible(self):
        sim=Spatial(B6,M,F,L)
        original=sim.x
        _,a,_=sim.trial(2e-5)
        _,b,_=sim.trial(2e-5,True)
        self.assertEqual(a.g.gap,b.g.gap)
        self.assertIs(sim.x,original)
        self.assertIsNone(sim.tc)
        self.assertEqual(sim.deadlines,{})

    def test_reencounter_fresh_gate(self):
        robot=replace(B5.robot,velocity=(.015,0.,0.),quaternion=(cos(.3),0.,0.,-sin(.3)),omega=(0.,0.,5.))
        c=aim(replace(B5,robot=robot,duration=1.45,step=.0002),.006)
        _,events,r=simulate(c,M,F,L)
        self.assertEqual([v["index"] for v in r["crossings"]],[1,2])
        self.assertEqual([v["decision"] for v in r["crossings"]],["reject","reject"])
        self.assertLess(r["episodes"][0]["end_s"],r["episodes"][1]["start_s"])
        self.assertEqual(sum(e["event"]=="contact_end" for e in events),2)
