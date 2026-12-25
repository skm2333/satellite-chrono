"""Independent rigid-body balances about the inertial origin."""
import numpy as np


def invariants(case, sample):
    linear, angular = np.zeros(3), np.zeros(3)
    energy = 0.
    for spec, state in ((case.robot, sample.robot), (case.target, sample.target)):
        p = np.multiply(spec.mass, state.velocity)
        local_l = spec.tensor @ state.omega
        linear += p
        angular += np.cross(state.position, p) + state.rotation() @ local_l
        energy += 0.5 * (state.velocity @ p + state.omega @ local_l)
    return linear, angular, energy


def position_error(a, b):
    return np.linalg.norm(np.subtract(a, b))


def attitude_error(q, expected):
    """Principal angle in radians. Quaternions q and -q are equivalent."""
    if np.dot(q, expected) < 0:
        expected = np.negative(expected)
    return 4 * np.arctan2(position_error(q, expected), np.linalg.norm(np.add(q, expected)))


def row(sample, geo, dp, dl, kinetic, balance):
    record = dict(time_s=sample.time, gap_m=geo.gap, vn_mps=geo.vn,
                  vt_mps=np.linalg.norm(geo.vt), kinetic_J=kinetic,
                  momentum_error_Ns=dp, angular_error_Nms=dl, work_error_J=balance)
    for label, state in (("robot", sample.robot), ("target", sample.target)):
        for name, data, axes in (("r", state.position, "xyz"), ("v", state.velocity, "xyz"),
                                 ("q", state.quaternion, "wxyz"), ("w_body", state.omega, "xyz")):
            record.update({f"{label}_{name}{axis}": value for axis, value in zip(axes, data)})
    return record
