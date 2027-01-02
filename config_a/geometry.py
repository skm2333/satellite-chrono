"""Point-plane and anchor kinematics. No contact response or state transitions."""
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Geometry:
    point: np.ndarray
    center: np.ndarray
    guide: np.ndarray
    normal: np.ndarray
    gap: float
    offset: np.ndarray
    vn: float
    vt: np.ndarray
    anchor_robot: np.ndarray
    anchor_target: np.ndarray
    anchor_offset: np.ndarray
    anchor_rate: np.ndarray


def evaluate(case, state, s=0., q=0., u=0.):
    """s and q are metres, u = ds/dt + dq/dt. Anchor positions are inertial; offset and rate use target axes."""
    r, t = state.robot, state.target
    R, T = r.rotation(), t.rotation()
    guide, n = R @ case.guide_axis, T @ case.target_normal
    r_P = r.position + R @ case.robot.contact + (s + q) * guide
    r_C = t.position + T @ case.target.contact
    gap = float(n @ (r_P - r_C))
    Omega_R, Omega_T = R @ r.omega, T @ t.omega

    def relative(point):
        return (np.subtract(r.velocity, t.velocity) + np.cross(Omega_R, point - r.position)
                - np.cross(Omega_T, point - t.position))

    v_r = relative(r_P) + u * guide
    vn = float(n @ v_r)
    r_Ra = r.position + R @ case.robot.anchor
    r_Ta = t.position + T @ case.target.anchor
    return Geometry(r_P, r_C, guide, n, gap, r_P - r_C - gap*n, vn, v_r - vn*n,
                    r_Ra, r_Ta, T.T @ (r_Ra - r_Ta), T.T @ relative(r_Ra))


def aim(case, gap, offset=(0., 0., 0.), s=0., q=0.):
    """Set robot position for a prescribed normal gap and world tangential offset."""
    from dataclasses import replace
    from .bodies import State, Snapshot
    from .scenarios import vector
    def initial(b):
        return State(b.position, b.velocity, b.quaternion, b.omega)
    g = evaluate(case, Snapshot(0., initial(case.robot), initial(case.target)), s, q)
    shift = vector(offset)
    if abs(shift @ g.normal) > 1e-12:
        raise ValueError("Offset must be tangential to target")
    pos = case.robot.position + (gap - g.gap)*g.normal + shift - g.offset
    return replace(case, robot=replace(case.robot, position=tuple(pos)))


def aim_axial(case, gap, yaw_deg, elevation_deg=0.):
    """Axial free flight to target.contact with a fixed rectangular target at rest."""
    from dataclasses import replace
    if (case.target_normal != (-1.,0.,0.) or case.target.quaternion != (1.,0.,0.,0.)
            or any(case.target.velocity) or any(case.target.omega) or any(case.robot.omega)):
        raise ValueError("Axial preset requires a stationary aligned target and no initial spin")
    a = np.deg2rad(yaw_deg)
    b = np.deg2rad(elevation_deg)
    speed = np.linalg.norm(case.robot.velocity)
    if not speed > 0 or not max(abs(yaw_deg),abs(elevation_deg)) < 90 or gap < 0:
        raise ValueError("Invalid approach")
    v = speed*np.array([np.cos(a)*np.cos(b),np.sin(a)*np.cos(b),np.sin(b)])
    # Rz(yaw) Ry(-elevation), scalar first.
    ca,sa,cb,sb = np.cos(a/2),np.sin(a/2),np.cos(b/2),np.sin(b/2)
    robot = replace(case.robot, velocity=v, quaternion=(ca*cb,sa*sb,-ca*sb,sa*cb))
    # Offset the tip at launch to cancel its lateral travel before first contact.
    return aim(replace(case,robot=robot),gap,(0.,-gap*v[1]/v[0],-gap*v[2]/v[0]))
