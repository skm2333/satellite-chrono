"""Two unconstrained ChBody objects. Every call to step replaces ALL applied loads."""
from dataclasses import dataclass
from math import isfinite

import numpy as np
import pychrono as ch

from .scenarios import vector

V = ch.ChVector3d


def xyz(v):
    return np.array([v.x, v.y, v.z])


@dataclass(frozen=True)
class State:
    position: tuple
    velocity: tuple
    quaternion: tuple
    omega: tuple  # omega_i in body axes (2-1), not inertial Omega_i

    @classmethod
    def read(cls, b):
        p, v, q, w = b.GetPos(), b.GetPosDt(), b.GetRot(), b.GetAngVelLocal()
        return cls((p.x, p.y, p.z), (v.x, v.y, v.z),
                   (q.e0, q.e1, q.e2, q.e3), (w.x, w.y, w.z))

    def rotation(self):
        w, x, y, z = self.quaternion
        return np.array([
            [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
            [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
            [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)],
        ])


@dataclass(frozen=True)
class Snapshot:
    time: float
    robot: State
    target: State


@dataclass(frozen=True)
class Load:
    """Force at a world point and optional free couple, all in world coordinates."""
    role: str
    point: tuple
    force: tuple
    torque: tuple = (0., 0., 0.)


def pair(point, force):
    p, f = tuple(vector(point)), vector(force)
    return Load("robot", p, tuple(f)), Load("target", p, tuple(-f))


class TwoBodies:
    def __init__(self, case, saved=None):
        self.case = case
        sim = self.system = ch.ChSystemSMC()
        sim.SetGravitationalAcceleration(V())
        sim.SetNumThreads(1, 1, 1)
        sim.SetTimestepperType(ch.ChTimestepper.Type_EULER_IMPLICIT_LINEARIZED)
        self.handles = {}
        for role in ("robot", "target"):
            spec = getattr(case, role)
            state = getattr(saved, role) if saved else spec
            body = ch.ChBody()
            body.SetName(role)
            body.SetFixed(False)
            body.EnableCollision(False)
            body.SetSleepingAllowed(False)
            body.SetUseGyroTorque(True)
            body.SetMass(spec.mass)
            body.SetInertiaXX(V(*spec.inertia[:3]))
            body.SetInertiaXY(V(*spec.inertia[3:]))
            body.SetPos(V(*state.position))
            body.SetRot(ch.ChQuaterniond(*state.quaternion))
            body.SetPosDt(V(*state.velocity))
            body.SetAngVelLocal(V(*state.omega))
            sim.AddBody(body)
            self.handles[role] = (body, body.AddAccumulator())
        self.robot, self.target = (self.handles[k][0] for k in ("robot", "target"))
        if saved:
            sim.SetChTime(saved.time)
        sim.Setup()

    def snapshot(self):
        return Snapshot(self.system.GetChTime(), State.read(self.robot), State.read(self.target))

    def step(self, dt, loads=()):
        if not isfinite(dt) or dt <= 0:
            raise ValueError("Step must be positive and finite")
        for b, idx in self.handles.values():
            b.EmptyAccumulator(idx)
        for load in loads:
            b, idx = self.handles[load.role]
            b.AccumulateForce(idx, V(*vector(load.force)), V(*vector(load.point)), False)
            b.AccumulateTorque(idx, V(*vector(load.torque)), False)
        self.system.ForceUpdate()
        self.system.DoStepDynamics(dt)
        if self.system.GetNumContacts() or any(b.GetContactForce().Length() != 0
                                                for b, _ in self.handles.values()):
            raise RuntimeError("Unexpected native contact in configuration A")
        return self.snapshot()
