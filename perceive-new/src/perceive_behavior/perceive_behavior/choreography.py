"""Section C choreography — sense, decide, then either flip-and-place or just place.

Combines the two motions validated separately in sections A and B, and adds the one
case neither of them has: an object that is **already upright**.

THE UPRIGHT CASE, AND WHY IT NEEDS ITS OWN GRASP
------------------------------------------------
A lying object is gripped by its two ends, one arm each. An upright object's two ends
are its top and bottom — and the bottom one is resting on the floor, so no hand can
get under it. It is gripped instead by the LEFT hand alone, closing across the object
just below its top.

That is not a special case bolted on: it is exactly where the left hand ends up after
a flip. Both paths converge on the same state — *the left hand holds the object at
centre + s along its (now vertical) axis* — so carrying and placing are written once
and used by both. An already-upright object simply skips the flip.

Using one hand for the upright case is also the honest choice. Two hands exist for
the *reorientation*; an object that needs no reorientation needs no second hand, and
pretending otherwise would mean inventing a grip that has no mechanical purpose.

HEIGHTS
-------
The shelf pedestal top is 0.10 m, not the 0.17 m of section A. Placing a 0.24 m
object UPRIGHT means holding it near its top, so the hand must reach the pedestal
height plus almost the whole object, plus a clearance to descend through. At 0.17 m
that puts the wrist centre 0.376 m from the shoulder, well past the 0.32 m limit;
even 0.14 m only works if the object is lowered with no room above it. 0.10 m leaves
0.04 m of descent and keeps every object inside reach.

Section A can use a taller shelf because it places objects LYING, which needs only
the pedestal height plus 0.045 m.
"""
import math

from . import ik

HOVER_DZ = 0.10
FLIP_REACH = 0.28        # swept: the only radius where BOTH the flip
                         # and the sideways upright grasp are reachable
FLIP_Z = 0.30
CARRY_REACH = 0.20       # pulled in so a hanging object clears the shelf pedestals
CARRY_Z = 0.26
PLACE_REACH = 0.28
PEDESTAL_TOP = 0.10
PLACE_CLEAR_DZ = 0.07
CLEAR_OUT = 0.15
SAMPLES_PER_LEG = 4
FLIP_SAMPLES = 13
FLIP_DIR = -1.0          # takes the WELDED (left) hand up - see section B

# HOW FAR BOTH HANDS TURN IT BEFORE ONE LETS GO.
# THE FAULT THIS FIXES, which this section's own suite had been reporting all along as
# "arm_arm clearance -0.0053 m at waypoint 21": flip_waypoints rotated the full 90 deg
# with BOTH hands still attached. Standing the object fully upright puts both grasp
# points on ONE VERTICAL LINE, so the two wrists are driven into each other - no station
# reaches that pose while keeping the arms apart. Section B hit this and solved it with a
# handover: both hands turn it to FLIP_HANDOVER, the lower hand withdraws, and the upper
# hand alone finishes. 70 deg is also close to the angle where gravity's lever arm about
# a single grip passes through zero (73.6 deg), so the one-handed stretch is the cheapest
# part of the motion rather than the most expensive.
FLIP_HANDOVER = math.radians(70.0)
# GRASP OFFSET OFF THE OBJECT'S AXIS. The palm plate sits 0.027 m behind the grasp
# point, so gripping on the axis of a 90 mm object drove the palm 18 mm INSIDE it and
# the arm pressed a rigid body down until the reaction lifted the base. Sections A and
# B were fixed first; this section still grasped at the centre, which also put the
# now-longer fingertips underground. Expressed in the OBJECT's frame so it rotates with
# the object through the flip - at theta=0 it is +z, at theta=-90 it is -axis, and the
# palm clears by the same margin in both.
GRIP_DZ = 0.025

# An object's axis must be within this of tangential to be gripped by two hands.
# The angle between the axis and the radial direction is INVARIANT under base
# rotation, so turning on the spot cannot fix a badly aligned object; only moving
# the base sideways can, which is section D's job.
MAX_AXIS_DEV = math.radians(35)

# TRAVEL POSE - the arms' resting pose, and the one they pass through between objects.
#
# THIS POSE USED TO PUT THE TWO PALM PLATES 45.7 mm INSIDE EACH OTHER. The hands sat
# only 64 mm apart while each palm plate is 140 mm across, so the arms visibly
# interpenetrated from the moment the model loaded until they reached the first grasp.
# It survived because the old travel-pose test checked joint limits, base radius,
# height and which side of the centreline each hand was on - but never arm-to-arm
# clearance, and the cycle's collision check began at the first grasp waypoint, after
# this pose had already been left behind.
#
# The replacement holds the hands at (0.15, +/-0.07, 0.37) with the palms edge-on to
# each other: +92.8 mm of clearance standing still, and +46.0 mm at the worst point of
# the joint-space interpolation from here to the first grasp. Still inside the base
# circle (radius 0.166 m against 0.1775 m) and still with each hand on its own side.
TRAVEL_LEFT = [-0.6202, -1.9871, 1.6451, 0.0000, 1.9129, -2.1910]
TRAVEL_RIGHT = [0.6202, -1.9871, 1.6451, 0.0000, 1.9129, -0.9505]

# THE CANONICAL "HOLDING AN UPRIGHT OBJECT" HAND ORIENTATION.
#
# After the flip the left hand is not pointing down any more: rotating the object
# through 90 deg rotated the hand with it, so its approach axis is now horizontal and
# it grips the object's top end from the side. Everything downstream - carry, place,
# retreat - therefore has to use THAT orientation, and the already-upright grasp has
# to match it, or the two paths meet with a 90 deg orientation jump between waypoints.
# An earlier version assumed both paths held the object with the hand pointing down,
# which is true of neither.
_LATERAL = math.pi / 2
_N_LATERAL = [-math.sin(_LATERAL), math.cos(_LATERAL), 0.0]
HELD_R = None            # filled in below, once _rot_about is defined

# Where the right arm waits while the left works alone. Chosen by sweeping candidate
# poses against every left-arm carry and place pose: the travel pose puts the right
# hand only 32 mm off the centreline, which the carrying left arm passes straight
# through (measured -41 mm). This one keeps +92 mm.
RIGHT_STANDBY_XYZ = (0.12, -0.14, 0.30)
RIGHT_STANDBY = None     # filled in below


def graspable_axis(cx, cy, axis_angle, max_dev=MAX_AXIS_DEV):
    """Is this object's axis close enough to tangential for a two-handed grip?

    Returns ``(ok, deviation_radians)``.
    """
    radial = math.atan2(cy, cx)
    dev = math.remainder(axis_angle - (radial + math.pi / 2.0), math.pi)
    return abs(dev) <= max_dev, dev


# ------------------------------------------------------------------- helpers
def _rot_about(axis, theta):
    x, y, z = axis
    c, s = math.cos(theta), math.sin(theta)
    t = 1.0 - c
    return [[t * x * x + c,     t * x * y - s * z, t * x * z + s * y],
            [t * x * y + s * z, t * y * y + c,     t * y * z - s * x],
            [t * x * z - s * y, t * y * z + s * x, t * z * z + c]]


HELD_R = ik.mat_mul(_rot_about(_N_LATERAL, FLIP_DIR * math.pi / 2),
                    ik.tool_down_fingers_along(_LATERAL))
# The standby orientation must be HELD_R too, not tool-down: the right hand
# arrives there straight from the flip, and changing orientation and position in
# the same leg needs a wrist pitch of 154 deg against a 140 deg limit.
RIGHT_STANDBY = (list(RIGHT_STANDBY_XYZ), HELD_R)


def left_sign(axis_angle):
    """Which end the LEFT arm grips, decided once at theta = 0 and never re-sorted."""
    return 1.0 if math.sin(axis_angle) >= 0.0 else -1.0


def _ends(centre, axis_angle, s, theta=0.0, sign_left=None):
    """Both hand poses gripping an object's ends, rotated by ``theta``.

    The assignment is FIXED, not sorted by y. Sorting re-decides at every step, and
    at the top of a flip both ends lie on the same vertical line, so the comparison
    tips over and the two arms trade targets in a single waypoint.
    """
    if sign_left is None:
        sign_left = left_sign(axis_angle)
    R_tool = ik.tool_down_fingers_along(axis_angle)
    ax = [math.cos(axis_angle), math.sin(axis_angle), 0.0]
    n = [-math.sin(axis_angle), math.cos(axis_angle), 0.0]
    # the object's local "up" is ax x n, which is exactly +z while it lies down
    up = [0.0, 0.0, 1.0]
    Rt = _rot_about(n, theta)
    out = []
    for sign in (sign_left, -sign_left):
        off = [sign * s * ax[i] + GRIP_DZ * up[i] for i in range(3)]
        p = [centre[i] + ik.mat_vec(Rt, off)[i] for i in range(3)]
        out.append((p, ik.mat_mul(Rt, R_tool)))
    return (out[0], out[1])


def _leg(start, end, n=SAMPLES_PER_LEG):
    """Interpolate positions between two station pairs, excluding the start."""
    out = []
    for i in range(1, n + 1):
        f = i / n
        pair = []
        for (p0, _), (p1, R1) in zip(start, end):
            pair.append(([p0[k] + f * (p1[k] - p0[k]) for k in range(3)], R1))
        out.append((pair[0], pair[1]))
    return out


def _left_only(left_start, left_end, n=SAMPLES_PER_LEG, right=None):
    """Move the left hand while the right stays parked."""
    right = right or RIGHT_STANDBY
    out = []
    for i in range(1, n + 1):
        f = i / n
        p0, _ = left_start
        p1, R1 = left_end
        out.append((([p0[k] + f * (p1[k] - p0[k]) for k in range(3)], R1), right))
    return out


def _upright_hand(centre_xy, cz, s):
    """The left hand's pose holding an upright object at ``centre + s`` up its axis.

    Uses :data:`HELD_R`, the orientation the hand actually has after a flip.
    """
    return ([centre_xy[0], centre_xy[1], cz + s], HELD_R)


def parked_right(centre_xy, axis_angle, s, flip_z=FLIP_Z, out=CLEAR_OUT):
    """Where the lower hand waits after withdrawing. One definition, used everywhere."""
    _, right = _ends([centre_xy[0], centre_xy[1], flip_z], axis_angle, s,
                     FLIP_DIR * math.pi / 2)
    ax = [math.cos(axis_angle), math.sin(axis_angle), 0.0]
    return ([right[0][0] - out * ax[0], right[0][1] - out * ax[1],
             right[0][2]], right[1])


# ------------------------------------------------- path A: object lying, needs flip
def approach_lying(centre_xy, cz, axis_angle, s, hover_dz=HOVER_DZ):
    """Two hands hover above a lying object, then descend onto its two ends."""
    hover = _ends([centre_xy[0], centre_xy[1], cz + hover_dz], axis_angle, s)
    grasp = _ends([centre_xy[0], centre_xy[1], cz], axis_angle, s)
    return [hover] + _leg(hover, grasp)


def lift_lying(centre_xy, cz, axis_angle, s, flip_z=FLIP_Z):
    """Lift the still-horizontal object to the flip station, from the grasp pose."""
    grasp = _ends([centre_xy[0], centre_xy[1], cz], axis_angle, s)
    high = _ends([centre_xy[0], centre_xy[1], flip_z], axis_angle, s)
    return _leg(grasp, high)


def flip_waypoints(centre_xy, axis_angle, s, flip_z=FLIP_Z, n=FLIP_SAMPLES,
                   upto=None):
    """The collaborative flip: both hands rotate the object to the handover angle.

    Stops at FLIP_HANDOVER, NOT at 90 degrees - see the note on FLIP_HANDOVER. The last
    stretch is finish_flip_waypoints, with one hand.
    """
    if upto is None:
        upto = FLIP_HANDOVER
    centre = [centre_xy[0], centre_xy[1], flip_z]
    return [_ends(centre, axis_angle, s, FLIP_DIR * upto * i / n)
            for i in range(1, n + 1)]


def finish_flip_waypoints(centre_xy, axis_angle, s, flip_z=FLIP_Z, n=FLIP_SAMPLES,
                          frm=None):
    """The upper hand alone completes the rotation from the handover to upright.

    The right hand has already withdrawn, so only the left pose matters here; the right
    is held at its standby pose so the pair stays well defined for the validators.
    """
    if frm is None:
        frm = FLIP_HANDOVER
    centre = [centre_xy[0], centre_xy[1], flip_z]
    out = []
    for i in range(1, n + 1):
        th = frm + (math.pi / 2 - frm) * i / n
        left, _ = _ends(centre, axis_angle, s, FLIP_DIR * th)
        out.append((left, RIGHT_STANDBY))
    return out


def stow_lower_hand(centre_xy, axis_angle, s, flip_z=FLIP_Z, out=CLEAR_OUT):
    """Move the withdrawn lower hand on to its standby pose, left hand holding still.

    Without this the right hand teleports from its withdrawn pose to standby between
    phases - a 0.19 m jump.
    """
    left, _ = _ends([centre_xy[0], centre_xy[1], flip_z], axis_angle, s,
                    FLIP_DIR * FLIP_HANDOVER)
    away = parked_right(centre_xy, axis_angle, s, flip_z, out)
    out_seq = []
    for i in range(1, SAMPLES_PER_LEG + 1):
        f = i / SAMPLES_PER_LEG
        p0, _ = away
        p1 = RIGHT_STANDBY[0]
        out_seq.append((left, ([p0[k] + f * (p1[k] - p0[k]) for k in range(3)],
                               RIGHT_STANDBY[1])))
    return out_seq


def clear_lower_hand(centre_xy, axis_angle, s, flip_z=FLIP_Z, out=CLEAR_OUT):
    """Withdraw the lower hand sideways so the object can be carried and set down."""
    left, right = _ends([centre_xy[0], centre_xy[1], flip_z], axis_angle, s,
                        FLIP_DIR * FLIP_HANDOVER)
    away = parked_right(centre_xy, axis_angle, s, flip_z, out)
    out_seq = []
    for i in range(1, SAMPLES_PER_LEG + 1):
        f = i / SAMPLES_PER_LEG
        p0, _ = right
        p1, R1 = away
        out_seq.append((left, ([p0[k] + f * (p1[k] - p0[k]) for k in range(3)],
                               R1)))
    return out_seq


# -------------------------------------------- path B: object already upright
def approach_upright(centre_xy, cz, s, standoff=0.05):
    """The LEFT hand alone closes on an already-upright object, near its top.

    Its bottom end rests on the floor, so a two-handed end grip is impossible. The
    hand comes in SIDEWAYS rather than from above, because :data:`HELD_R` approaches
    along +y - and approaching along the object's own axis from above would drive the
    palm through its top. The standoff is only 0.05 m because the left arm is reaching
    across the centreline to grip from the -y side; at 0.08 m the wrist centre passes
    0.32 m from the shoulder. The fingers are perpendicular to the approach, so they
    slide around the object rather than needing room in front of it. The resulting hold is identical to the post-flip one, so
    carrying and placing are shared between the two paths.
    """
    grasp = _upright_hand(centre_xy, cz, s)
    stand = ([grasp[0][0], grasp[0][1] - standoff, grasp[0][2]], HELD_R)
    return [(stand, RIGHT_STANDBY)] + _left_only(stand, grasp)


# ------------------------------------------------------- shared: carry and place
def carry_waypoints(from_xy, from_cz, s, carry_reach=CARRY_REACH,
                    carry_z=CARRY_Z):
    """Bring the held object in to the carry pose before the base turns.

    Pulled in to a 0.20 m reach because the object hangs BELOW the hand: at the
    0.30 m grasp radius it would sweep straight through the shelf pedestals while the
    base rotated.
    """
    start = _upright_hand(from_xy, from_cz, s)
    carry = _upright_hand((carry_reach, 0.0), carry_z - s, s)
    return _left_only(start, carry)


def place_waypoints(place_xy, upright_cz, s, pedestal_top=PEDESTAL_TOP,
                    carry_reach=CARRY_REACH, carry_z=CARRY_Z):
    """Move out from the carry pose and lower the object onto the pedestal."""
    carry = _upright_hand((carry_reach, 0.0), carry_z - s, s)
    above = _upright_hand(place_xy, pedestal_top + upright_cz + 0.04, s)
    down = _upright_hand(place_xy, pedestal_top + upright_cz, s)
    return _left_only(carry, above) + _left_only(above, down)


def retreat_waypoints(place_xy, upright_cz, s, pedestal_top=PEDESTAL_TOP,
                      clear_dz=PLACE_CLEAR_DZ):
    """Lift the opened hand straight up off the placed object."""
    down = _upright_hand(place_xy, pedestal_top + upright_cz, s)
    up = _upright_hand(place_xy, pedestal_top + upright_cz + clear_dz, s)
    return _left_only(down, up)


# --------------------------------------------------------------------- cycles
def full_cycle(pick_xy, cz, upright_cz, place_xy, axis_angle, s, needs_flip):
    """Every waypoint of one section-C cycle, for offline validation."""
    if needs_flip:
        seq = (approach_lying(pick_xy, cz, axis_angle, s)
               + lift_lying(pick_xy, cz, axis_angle, s)
               + flip_waypoints(pick_xy, axis_angle, s)
               + clear_lower_hand(pick_xy, axis_angle, s)
               + stow_lower_hand(pick_xy, axis_angle, s)
               + finish_flip_waypoints(pick_xy, axis_angle, s))
        held_z = FLIP_Z
    else:
        seq = approach_upright(pick_xy, upright_cz, s)
        held_z = upright_cz
    seq += carry_waypoints(pick_xy, held_z, s)
    seq += place_waypoints(place_xy, upright_cz, s)
    seq += retreat_waypoints(place_xy, upright_cz, s)
    return seq


def is_continuous(pairs, max_step=0.09):
    """True if no waypoint-to-waypoint jump. A jump is a velocity step, i.e. a jerk."""
    for (a_l, a_r), (b_l, b_r) in zip(pairs, pairs[1:]):
        for (pa, _), (pb, _) in ((a_l, b_l), (a_r, b_r)):
            if math.sqrt(sum((pa[k] - pb[k]) ** 2 for k in range(3))) > max_step:
                return False
    return True
