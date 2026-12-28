"""Normal law, v3.5 (2-19)–(2-21). Positive speed means unloading."""


def pressure(gap, vn, material):
    """N_plus, compressive term for the Coulomb limit."""
    if gap >= 0.:
        return 0.
    return (-gap)**1.5 * (material.normal_stiffness + material.normal_damping*max(-vn, 0.))


def normal(gap, vn, material, bonded):
    """Signed F_n (including F_ne); tension is negative."""
    if bonded and gap > 0:
        return -gap**1.5 * (material.normal_stiffness + material.normal_damping*vn)
    return pressure(gap, vn, material)


def stored(gap, material, bonded=False):
    """V_n, (2-50)."""
    depth = abs(gap) if bonded else max(-gap, 0.)
    return .4*material.normal_stiffness*depth**2.5


def dissipation(gap, vn, material, bonded=False):
    """D_n in watts, (2-53)."""
    if bonded and gap > 0:
        return material.normal_damping*gap**1.5*vn**2
    return material.normal_damping*max(-gap, 0.)**1.5 * min(vn, 0.)**2
