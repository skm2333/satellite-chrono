"""Rigid two-satellite stage. Visual geometry is schematic, contact geometry explicit."""
from dataclasses import dataclass, asdict, replace
from math import pi, cos, sin, tan
import pychrono as ch
from cases import V, ROBOT_INERTIA, TARGET_INERTIA, RADIUS, body, material, system

M_R, M_T = 10., 1000.
MU = M_R*M_T/(M_R+M_T)
GAP, R_TIP, T_FACE = 0.05, 0.05, -1.8
R_X0 = T_FACE-GAP-R_TIP
PLATE = (0.1, 1., 1.)


@dataclass(frozen=True)
class Part:
    kind: str
    center: tuple
    size: tuple
    color: str
    surface: str = "metal"
    roll: float = 0.0  # local rotation around the approach axis, in radians
    cover: bool = False  # removable outer shell in the mechanism view


def box(x, y, z, dx, dy, dz, color, texture="metal"):
    return Part("box", (x, y, z), (dx, dy, dz), color, texture)


def cyl(x, radius, length, color, y=0., z=0.):
    return Part("cylinder", (x, y, z), (radius, length), color)


def radial(x, radius, angle, dx, height, width, color):
    return Part("box", (x, radius*cos(angle), radius*sin(angle)),
                (dx, height, width), color, roll=angle)


def ring(x, outer, inner, length, color):
    return Part("ring", (x, 0., 0.), (outer, inner, length), color, cover=True)


def robot_hull(offset=0.):
    """Fig. 1-1 / 1-3 silhouette. Decorative panels are not inertial or collision data."""
    blue, sky, ink, navy = "235bb5", "79adf1", "0d203c", "123465"
    gold, alloy = "e4ac47", "c6d8ec"
    # The rear disk ends at the spring mount. The hollow front housing clears
    # the translating carriage and the contact foot even at both hard stops.
    rear = [
        cyl(-.172, .178, .039, blue), cyl(-.192, .172, .009, navy),
        cyl(-.198, .166, .009, sky), cyl(-.203, .113, .005, blue),
        cyl(-.207, .106, .005, sky), cyl(-.175, .181, .007, alloy),
        cyl(-.154, .179, .006, navy),
        box(-.215, 0, 0, .021, .191, .080, navy),
        box(-.228, 0, 0, .010, .174, .071, ink),
        box(-.234, 0, 0, .004, .050, .060, "273e5c"),
    ]
    for sign in (-1, 1):
        y = sign*.054
        rear.extend([cyl(-.235, .028, .006, "557bac", y),
                     cyl(-.239, .023, .006, "0a152c", y),
                     cyl(-.243, .016, .003, "254f83", y),
                     cyl(-.245, .011, .002, "06142a", y),
                     cyl(-.2465, .003, .001, "70d3ff", y+.005, .004)])
        rear.append(box(-.210, 0, sign*.120, .015, .062, .052, blue))
        for i in range(4):
            rear.append(box(-.219, (i-1.5)*.012, sign*.120, .004, .006, .033, ink))
    shell = [
        ring(-.099, .170, .073, .102, ink),
        ring(-.144, .182, .073, .012, sky),
        ring(-.132, .178, .074, .012, navy),
        ring(-.069, .180, .074, .008, blue),
        ring(-.058, .176, .074, .014, alloy),
        ring(-.045, .170, .073, .014, sky),
        ring(-.034, .156, .073, .008, blue),
        ring(-.026, .109, .073, .008, navy),
    ]
    for i in range(16):
        a = i*pi/8
        y, z = .153*cos(a), .153*sin(a)
        rear.append(cyl(-.204, .004, .004, alloy, y, z))
        shell.extend([radial(-.100, .170, a, .052, .014, .064, blue if i%2 else "3779cf"),
                      radial(-.112, .178, a, .009, .002, .050, navy)])
        if i%4 == 1:
            shell.extend([radial(-.108, .176, a, .116, .017, .034, ink),
                          radial(-.109, .186, a, .086, .008, .019, gold),
                          radial(-.133, .191, a, .014, .007, .026, alloy),
                          radial(-.080, .191, a, .014, .007, .026, alloy)])
            rear.append(radial(-.18, .177, a, .040, .018, .034, gold))
    return [replace(p, center=(p.center[0]-offset, *p.center[1:]))
            for p in rear + [replace(s, cover=True) for s in shell]]


# The displayed toe is a short, flat disk. Its leading plane coincides with the
# pole of the invisible collision sphere for the centre-on cases in this project.
FOOT_BACK = -.026


def contact_foot(tip=R_TIP):
    return [
        cyl(-.021, .048, .010, "a8bed5"),
        cyl(-.012, .044, .008, "213d61"),
        cyl(.009, .042, .034, "416a98"),
        cyl(.028, .050, .008, "172e50"),
        cyl(.036, .061, .010, "b1c8de"),
        cyl(.042, .059, .004, "284572"),
        cyl((tip+.044)/2, .056, tip-.044, "ebbb63"),
    ]


def target_hull():
    """Gold service module, two articulated solar wings and a local receiving face."""
    steel, light, dark, gold = "8195ab", "e1e7ee", "22354b", "c3923d"
    target = [
        box(T_FACE+PLATE[0]/2, 0, 0, *PLATE, "7b899c", "plate"),
        box(-1.675, 0, 0, .05, 1.08, 1.08, dark),
        box(-1.150, 0, 0, 1., 1.96, 1.48, gold, "foil"),
        box(-.648, 0, 0, .040, 2., 1.53, dark),
        box(-.089, 0, 0, 1.08, 1.9, 1.45, gold, "foil"),
        box(.48, 0, 0, .10, 1.96, 1.48, steel),
        cyl(.59, .51, .15, dark), cyl(.75, .39, .18, steel),
        cyl(.865, .30, .07, dark),
    ]
    for side in (-1, 1):
        target.extend([
            box(-1.66, side*.749, 0, .021, .250, .94, light),
            box(-.59, side*.965, 0, 2.22, .061, 1.52, gold),
            box(-.71, 0, side*.769, .09, 1.94, .13, dark),
            box(-.57, 0, side*.978, .14, .14, .48, steel),
            box(-.57, 0, side*1.137, .19, .23, .105, gold),
            box(-.57, 0, side*2.80, .045, .060, 3.35, steel),
        ])
        for j in (-1, 1):
            target.extend([
                cyl(T_FACE+.001, .015, .002, dark, .445*side, .445*j),
                box(-1.135, .916*side, .715*j, 1.085, .045, .065, light),
                box(-.6, .936*side, .738*j, 2.15, .055, .058, steel),
            ])
        for i in range(3):
            z = side*(1.754+1.118*i)
            target.extend([box(-.57, 0, z, .064, 1.84, 1.096, steel),
                           box(-.57, 0, z, .072, 1.78, 1.033, "1a417a", "solar")])
    return target


def visual_parts():
    # Stage 2 has a rigid mounting boss in place of the two movable stages.
    robot = robot_hull() + [cyl(-.088, .060, .124, "557bac")] + contact_foot()
    return {"robot": robot, "target": target_hull()}


def visual_spec():
    return {name:[asdict(p) for p in parts] for name,parts in visual_parts().items()}


def attach(b, parts):
    for p in parts:
        if p.kind == "ring":
            # Hollow shell. Approximate the annulus with radial strips in Chrono.
            ro, ri, length = p.size
            attach(b, [radial(p.center[0], (ro+ri)/2, i*pi/16, length,
                              ro-ri, 2*ro*tan(pi/32), p.color) for i in range(32)])
            continue
        rotation = ch.QuatFromAngleX(p.roll) if p.roll else ch.QUNIT
        if p.kind == "cylinder":
            shape = ch.ChVisualShapeCylinder(*p.size)
            rotation = ch.QuatFromAngleY(pi/2)
        elif p.kind == "sphere":
            shape = ch.ChVisualShapeSphere(*p.size)
        else:
            shape = ch.ChVisualShapeBox(*p.size)
        shape.SetColor(ch.ChColor(*(int(p.color[i:i+2],16)/255 for i in (0,2,4))))
        b.AddVisualShape(shape, ch.ChFramed(V(*p.center),rotation))


def make_scene(speed, restitution, visuals=True):
    """The two dynamic bodies each carry exactly one collision shape."""
    sim = system()
    mat = material()
    mat.SetRestitution(restitution)
    r = body(sim, R_X0, M_R, ROBOT_INERTIA,
             shape=ch.ChCollisionShapeSphere(mat, RADIUS), offset=R_TIP-RADIUS)
    t = body(sim, 0, M_T, TARGET_INERTIA,
             shape=ch.ChCollisionShapeBox(mat,*PLATE), offset=T_FACE+PLATE[0]/2)
    r.SetName("robot")
    t.SetName("target")
    r.SetPosDt(V(speed,0,0))
    if visuals:
        parts = visual_parts()
        attach(r,parts["robot"])
        attach(t,parts["target"])
    return sim, r, t, mat
