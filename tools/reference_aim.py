"""Independent direct construction in the Python v3.5 interpreter."""
from dataclasses import replace
from math import radians, cos, sin, hypot


def axial(c, yaw):
    a = radians(yaw)
    u, v = cos(a), sin(a)
    speed = hypot(*c.robot_velocity)
    x,y,z = c.target_contact
    length,dy,dz = c.robot_contact
    assert dy == dz == 0 and not any(c.target_position)
    distance = length + c.initial_gap/u
    return replace(c, target_normal=(-1.,0.,0.), robot_velocity=(speed*u,speed*v,0.),
                   robot_quaternion=(cos(a/2),0.,0.,sin(a/2)),
                   robot_position=(x-distance*u,y-distance*v,z))
