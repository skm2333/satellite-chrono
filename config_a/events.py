"""Directional remaining-stroke coordinate, equation (2-35)."""
from math import cbrt, inf, nextafter


def time_to_limit(x, upper, rate):
    if rate.speed == 0.:
        return inf
    rem = upper-x if rate.speed > 0 else x
    return 3*upper*rate.viscosity*cbrt(rem/upper)/abs(rate.drive)


def travel(x, upper, rate, hit, dt):
    if rate.speed == 0.:
        return x
    if dt >= hit:
        return upper if rate.speed > 0 else 0.
    # z(t+h)=z(t)*(1-h/hit); expand the cube before subtracting near-equal values.
    ratio = dt/hit
    y = x+dt*rate.speed*(1-ratio+ratio*ratio/3)
    if y >= upper:
        return nextafter(upper, 0.)
    if y <= 0:
        return x*(1-ratio)**3
    return y
