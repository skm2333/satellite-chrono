"""Capture eligibility, independent ramps, and a parallel Kelvin-Voigt link."""
from dataclasses import dataclass, asdict
from math import isfinite
import numpy as np


@dataclass(frozen=True)
class Connection:
    capture_tangent_speed: float
    valve_time: float
    attachment_time: float
    translation_stiffness: float
    translation_damping: float
    stable_normal_tol: float
    stable_tangent_tol: float
    stable_speed_tol: float
    stable_spin_tol: float
    stable_duration: float

    # (2-36)–(2-41), (2-47)–(2-48). weights() returns B, lambda.
    def __post_init__(self):
        if not all(isfinite(x) and x > 0 for x in asdict(self).values()):
            raise ValueError("Invalid attachment settings")

    def eligible(self, gap, tangent_speed):
        # Called at an upward zero of the actual interface speed.
        return gap <= 0 and 0 <= tangent_speed < self.capture_tangent_speed

    def weights(self, time, tc):
        if tc is None:
            return 0., 0.
        def ramp(duration):
            return 1. if time >= tc + duration else max(0., (time-tc)/duration)
        return ramp(self.valve_time), ramp(self.attachment_time)

    def component(self, weight, displacement, speed):
        return -weight*(self.translation_stiffness*displacement+self.translation_damping*speed)

    def world_force(self, weight, geometry, rest, target_rotation):
        local = self.component(weight, geometry.anchor_offset-np.asarray(rest), geometry.anchor_rate)
        return target_rotation @ local

    def qualifies(self, weight, normal, tangent, speed, spin):
        return (weight == 1 and abs(normal) <= self.stable_normal_tol and
                tangent <= self.stable_tangent_tol and speed <= self.stable_speed_tol and
                spin <= self.stable_spin_tol)
