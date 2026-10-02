"""Section D choreography: pick, optionally flip upright, then place on a shelf.

Pure Python, no ROS imports, so every waypoint is checkable offline.

This is sections A and B combined. Which motion runs is decided at run time from
what perception reports:

    object already upright ->  approach - lift -               place - retreat
    object lying          ->  approach - lift - FLIP 90 deg -  place - retreat

GRASP TOPOLOGY, AND ITS ONE HARD CONSTRAINT
-------------------------------------------
Both hands grip the object's two ends, at +/-s along its long axis. That keeps
each arm on its own side of the centreline, which is what stops them colliding.

The constraint: the object's axis must have a LATERAL component relative to the
direction from the robot to it. If the axis points radially - straight at the
robot - the two grip points sit at different distances on the centreline and the
arms must cross. Rotating the base does NOT fix this: rotation about the base
centre changes the azimuth to the object but leaves the angle between its axis
and the radial direction unchanged. So a radially aligned object is not
graspable two-handed from a fixed base at all; it needs the base to move
sideways, which is section D. graspable_axis() below is where that is enforced,
and the task reports such objects instead of flailing at them.
"""
import math

from . import ik

HOVER_DZ = 0.10
LIFT_Z = 0.28            # object centre height while carried
FLIP_Z = 0.22            # object centre height during the rotation
FLIP_REACH = 0.26        # canonical flip station: the geometry proven by the
                         # 36-configuration sweep
PLACE_CLEAR_DZ = 0.06

# how far the object's axis may deviate from tangential and still be grippable
# by both hands without either arm crossing the centreline
MAX_AXIS_DEV = math.radians(35)

TRAVEL_LEFT = [-0.90, -1.65, 2.10, 0.0, 1.40, 0.0]
TRAVEL_RIGHT = [0.90, -1.65, 2.10, 0.0, 1.40, 0.0]


def graspable_axis(cx, cy, axis_angle, max_dev=MAX_AXIS_DEV):
    """True if the object's axis is close enough to tangential for a two-hand
    grip. `axis_angle` and the position are both in base_link."""
    radial = math.atan2(cy, cx)
    tangential = radial + math.pi / 2
    dev = math.remainder(axis_angle - tangential, math.pi)
    return abs(dev) <= max_dev, dev


def _ends(centre, axis_angle, s, theta=0.0):
    """The two hand poses gripping the object's ends, after rotating the object
    by `theta` about the horizontal axis perpendicular to its long axis.

    Returns (left, right) - the hand with the larger y is the left one.
    """
    R0 = ik.tool_down_fingers_along(axis_angle)
    n = [-math.sin(axis_angle), math.cos(axis_angle), 0.0]
    Rt = _rot_about(n, theta)
    ax = [math.cos(axis_angle), math.sin(axis_angle), 0.0]
    out = []
    for sign in (+1, -1):
        off = [sign * s * ax[i] for i in range(3)]
        p = [centre[i] + ik.mat_vec(Rt, off)[i] for i in range(3)]
        out.append((p, ik.mat_mul(Rt, R0)))
    a, b = out
    return (a, b) if a[0][1] >= b[0][1] else (b, a)


def _rot_about(axis, theta):
    x, y, z = axis
    c, s = math.cos(theta), math.sin(theta)
    t = 1.0 - c
    return [[t * x * x + c,     t * x * y - s * z, t * x * z + s * y],
            [t * x * y + s * z, t * y * y + c,     t * y * z - s * x],
            [t * x * z - s * y, t * y * z + s * x, t * z * z + c]]


# ---------------------------------------------------------------- phases
def approach_waypoints(cx, cy, cz, axis, s, hover_dz=HOVER_DZ):
    return [_ends([cx, cy, cz + hover_dz], axis, s),
            _ends([cx, cy, cz], axis, s)]


def lift_waypoints(cx, cy, cz, axis, s, lift_z=LIFT_Z):
    return [_ends([cx, cy, (cz + lift_z) / 2.0], axis, s),
            _ends([cx, cy, lift_z], axis, s)]


def flip_waypoints(cx, cy, axis, s, flip_z=FLIP_Z, n=13):
    """The collaborative 90 deg rotation, both hands holding throughout."""
    return [_ends([cx, cy, flip_z], axis, s, (math.pi / 2) * i / n)
            for i in range(1, n + 1)]


def carry_to_waypoints(from_xy, to_xy, z, axis, s, theta, n=5):
    """Translate the held object between two points IN FRONT of the robot, at
    constant height and orientation.

    Both points must be in front. The object is held by the arms, so a base
    rotation does not move it in the base frame - the robot turns to face the
    shelf and the held object stays in front of it the whole time. Trying to
    translate the object from the front to the back in the base frame instead
    would route it straight over the base, through the arms' dead zone.""" 
    seq = []
    for i in range(1, n + 1):
        f = i / n
        cx = from_xy[0] + f * (to_xy[0] - from_xy[0])
        cy = from_xy[1] + f * (to_xy[1] - from_xy[1])
        seq.append(_ends([cx, cy, z], axis, s, theta))
    return seq


def normalize_waypoints(from_xy, from_axis, to_xy, to_axis, z, s, n=6):
    """Move the HELD object to the canonical flip pose.

    The collaborative flip was proven feasible only at one geometry - object
    centred at FLIP_REACH on the base centreline with its axis lateral (that is
    the 36-configuration sweep). An object picked up off-centre or at an angle
    would fail part-way through the rotation. So once it is in the hands, the
    arms first translate and rotate it into that canonical pose, and the flip
    that follows is always the proven motion.
    """
    seq = []
    for i in range(1, n + 1):
        f = i / n
        cx = from_xy[0] + f * (to_xy[0] - from_xy[0])
        cy = from_xy[1] + f * (to_xy[1] - from_xy[1])
        # shortest angular path
        d = math.remainder(to_axis - from_axis, math.pi)
        seq.append(_ends([cx, cy, z], from_axis + f * d, s))
    return seq


def place_waypoints(cx, cy, place_z, axis, s, theta, lift_z=LIFT_Z):
    return [_ends([cx, cy, lift_z], axis, s, theta),
            _ends([cx, cy, place_z], axis, s, theta)]


def retreat_waypoints(cx, cy, place_z, axis, s, theta,
                      clear=PLACE_CLEAR_DZ):
    return [_ends([cx, cy, place_z + clear], axis, s, theta)]


def full_cycle(pick_xy, cz, place_xy, place_z, axis, s, needs_flip):
    """place_xy must also be in FRONT of the robot: the base rotates to face
    the shelf between picking and placing, so the held object never has to
    travel across the body."""
    """Every waypoint of one complete cycle, for offline validation."""
    assert place_xy[0] > 0.1, 'place target must be in front of the robot'
    seq = approach_waypoints(pick_xy[0], pick_xy[1], cz, axis, s)
    seq += lift_waypoints(pick_xy[0], pick_xy[1], cz, axis, s)
    theta = 0.0
    work_axis = axis
    if needs_flip:
        # bring it to the canonical flip pose first, then rotate there
        seq += normalize_waypoints(pick_xy, axis, (FLIP_REACH, 0.0),
                                   math.pi / 2, FLIP_Z, s)
        seq += flip_waypoints(FLIP_REACH, 0.0, math.pi / 2, s)
        theta = math.pi / 2
        work_axis = math.pi / 2
        seq += carry_to_waypoints((FLIP_REACH, 0.0), place_xy, LIFT_Z,
                                  work_axis, s, theta)
    else:
        seq += carry_to_waypoints(pick_xy, place_xy, LIFT_Z, work_axis, s,
                                  theta)
    seq += place_waypoints(place_xy[0], place_xy[1], place_z, work_axis, s,
                           theta)
    seq += retreat_waypoints(place_xy[0], place_xy[1], place_z, work_axis, s,
                             theta)
    return seq
