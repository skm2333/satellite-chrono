"""Pre-capture normal law, v3.5 (2-19). Positive speed means unloading."""


def pressure(gap, vn, material):
    if gap >= 0.:
        return 0.
    return (-gap)**1.5 * (material.normal_stiffness + material.normal_damping*max(-vn, 0.))


def stored(gap, material):
    return .4*material.normal_stiffness*max(-gap, 0.)**2.5


def dissipation(gap, vn, material):
    return material.normal_damping*max(-gap, 0.)**1.5 * min(vn, 0.)**2
