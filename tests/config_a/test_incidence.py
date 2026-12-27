from dataclasses import replace
import unittest

from config_a.incidence import angles, probes


class IncidenceTests(unittest.TestCase):
    def test_initial_angles(self):
        self.assertEqual({name: angles(c) for name, c, *_ in probes()}, {
            "face": (10, 0, 10), "speed": (10, 10, 0), "robot": (0, 10, 10),
            "target": (10, 0, 10), "elevation": (10, 0, 10),
        })

    def test_relative_velocity_zero(self):
        _, c, *_ = next(probes())
        moving = replace(c.target, velocity=c.robot.velocity)
        self.assertEqual(angles(replace(c, target=moving)), (None, None, 10))

    def test_local_normal_and_attitude_are_distinct(self):
        cases = {name: c for name, c, *_ in probes()}
        face, target = cases["face"], cases["target"]
        self.assertNotEqual(tuple(face.target.quaternion), tuple(target.target.quaternion))
        self.assertNotEqual(tuple(face.target_normal), tuple(target.target_normal))
        self.assertEqual(angles(face), angles(target))
