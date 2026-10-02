"""Section B choreography — the collaborative flip, and how to put the object down.

THE PROBLEM THE FIRST VERSION HAD
---------------------------------
Standing an elongated object up brings its two ends into vertical alignment, so two
hands holding those ends finish one above the other. The first version then lowered
**both** hands to set the object down — which put the lower hand *between the object
and the floor*. Measured: the lower hand ended 15–30 mm above the ground, directly
underneath the thing it was holding. Lowering crushed it into the floor and
retracting dragged it up through the object, knocking it over. That is the "weird
motion just before it is set down" and the "arms knock the object over on retract".

It was invisible to the old tests because both hand *positions* were perfectly
reachable. Only a body-level check sees a hand inside the floor.

THE FIX, IN TWO PARTS
---------------------
**1. The welded hand ends up on top.** Only ``left_palm_link`` carries the
``DetachableJoint``, so the left hand is the one physically holding the object; the
right hand is a cooperating guide. The flip therefore rotates in the direction that
takes the LEFT hand UP (``FLIP_DIR = -1``). Getting this backwards is what trapped
the load-bearing hand underneath.

**2. The lower hand clears before the object is lowered.** Once upright, the right
hand opens, withdraws sideways on its own side, and parks. The left hand — still
holding — then lowers the object until its base rests on the floor, at which point
the left hand is ABOVE the object where there is nothing to collide with. Then it
releases and lifts away.

Both arms still perform the flip together, so the bimanual premise is intact: the
object is rotated by two cooperating hands. What changed is only how it is set down.
"""
import math

from . import ik

HOVER_DZ = 0.10          # above the object before descending
FLIP_REACH = 0.30        # base-frame x of the flip station (re-swept, see config)
FLIP_Z = 0.24            # object centre height during the rotation (re-swept)
GRIP_DZ = 0.025          # grasp this far off the object's AXIS, see _ends
PLACE_DROP = 0.010       # weld released this far above the floor, see settle_waypoints
LOWER_CLEAR = 0.08       # how far the released hand lifts clear
CLEAR_OUT = 0.15         # how far the lower hand withdraws sideways
SAMPLES_PER_LEG = 4
FLIP_SAMPLES = 13

# The rotation sense of the flip. -1 takes the LEFT hand (the welded one) UP.
FLIP_DIR = -1.0

# HOW FAR THE TWO HANDS ROTATE IT TOGETHER, before the lower hand lets go.
#
# Not 90 degrees, and the reason is a hard geometric conflict rather than a
# preference. Standing the object fully upright puts BOTH grasp points on one vertical
# line, so the two arms have to occupy nearly the same place, and the grasp offset that
# keeps the palm out of the object (see _ends) pushes both hands to the same side,
# which drives the far arm across the body. Sweeping the station showed the two
# requirements cannot both be met: every reach/height that stays reachable all the way
# to 90 degrees leaves under 5 mm between the arms, and every station with real arm-arm
# clearance cannot reach the last 30 degrees. Measured arm-arm clearance falls off
# steadily past 35 degrees and reach runs out around 55 to 60.
#
# The resolution is that the last 30 degrees do not NEED two hands. The lower hand has
# to come out from underneath before the object can be set down anyway - it is doing no
# useful work at the top of the rotation, only getting in the way. So it releases and
# withdraws here, and the welded hand finishes the rotation and the placement alone.
# Both arms still perform two thirds of the reorientation together, which is the
# collaboration the section exists to demonstrate; this is also how a person does it.
FLIP_HANDOVER = math.radians(70.0)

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


def _rot_about(axis, theta):
    """Rotation matrix about an arbitrary unit axis (Rodrigues)."""
    x, y, z = axis
    c, s = math.cos(theta), math.sin(theta)
    t = 1.0 - c
    return [[t * x * x + c,     t * x * y - s * z, t * x * z + s * y],
            [t * x * y + s * z, t * y * y + c,     t * y * z - s * x],
            [t * x * z - s * y, t * y * z + s * x, t * z * z + c]]


END_CLEAR = 0.035        # object left beyond each hand, along its axis


def grip_half_separation(length, end_clear=END_CLEAR):
    """Half the distance between the hands, derived from the object's length.

    ``end_clear`` must exceed the palm's 0.020 m half-extent along the axis or the palm
    hangs off the end; at 0.035 there is 15 mm of object beyond each palm, and the hands
    sit about 15% in from the ends - a long enough moment arm that the object cannot
    pivot in the grip.
    """
    return length / 2.0 - end_clear


def left_sign(axis_angle):
    """Which end of the object the LEFT arm grips, decided ONCE at theta = 0.

    ``+1`` means the end at ``centre + s * axis``. Chosen so that at the start of
    the motion the left arm takes the end with the larger y, i.e. each arm begins on
    its own side of the base centreline.
    """
    return 1.0 if math.sin(axis_angle) >= 0.0 else -1.0


def _ends(centre, axis_angle, s, R_tool, theta=0.0, sign_left=None,
          grip_dz=None):
    """The two hand poses gripping the object's ends, with the object rotated by
    ``theta`` about the horizontal axis perpendicular to its long axis.

    Returns ``((p_left, R_left), (p_right, R_right))``.

    THE ASSIGNMENT IS FIXED, NOT SORTED. An earlier version chose the left hand as
    whichever end had the larger y, re-deciding at every ``theta``. That works while
    the object is horizontal, but standing it up brings both ends onto the same
    vertical line, so at the end of the flip the two y values become equal and the
    comparison tipped the other way. The two arms then swapped targets in a single
    waypoint - a 170 mm instantaneous jump, which is precisely the violent motion
    seen just before the object was set down. Deciding once at ``theta = 0`` and
    holding it makes the swap impossible rather than unlikely.

    THE GRASP POINT IS OFF THE OBJECT'S AXIS BY ``grip_dz``, in the object's own
    frame, so the offset ROTATES WITH the object. This is the section A palm fault:
    the palm plate sits 0.027 m behind the grasp point, so gripping on the axis of a
    90 mm object put the palm 18 mm INSIDE it, and the arm pressed a rigid body until
    the base lifted. Offsetting along the object's local "up" fixes it in both
    orientations at once, because that direction rotates too:

        theta = 0    offset is +z          -> 25 mm above the lying object's axis
        theta = -90  offset is -axis       -> 25 mm to the side of the standing one

    and in both cases the palm ends up 63 mm from the axis of a 45 mm-radius body.
    The finger plate's span relative to the object's axis is likewise invariant
    (10 to 45 mm), which is why a single ``close`` value serves the whole cycle.
    """
    if sign_left is None:
        sign_left = left_sign(axis_angle)
    if grip_dz is None:
        grip_dz = GRIP_DZ      # resolved at CALL time, so sweeps can vary it
    ax = [math.cos(axis_angle), math.sin(axis_angle), 0.0]
    n = [-math.sin(axis_angle), math.cos(axis_angle), 0.0]
    # the object's local "up" is ax x n, which is exactly +z while it lies down
    up = [0.0, 0.0, 1.0]
    Rt = _rot_about(n, theta)

    # s MAY BE A PAIR (s_left, s_right). The left hand grips the object's CENTRE
    # (s_left = 0) and the right supports an END, so the two offsets differ. A scalar
    # still means the old symmetric +/- s, which the geometry tests rely on.
    s_pair = tuple(s) if isinstance(s, (tuple, list)) else (s, s)
    assert len(s_pair) == 2, 's must be a scalar or a (left, right) pair'

    out = []
    for hand, sign in enumerate((sign_left, -sign_left)):
        off = [sign * s_pair[hand] * ax[i] + grip_dz * up[i] for i in range(3)]
        p = [centre[i] + ik.mat_vec(Rt, off)[i] for i in range(3)]
        R = ik.mat_mul(Rt, R_tool)
        out.append((p, R))
    return (out[0], out[1])


def _leg(start, end, n=SAMPLES_PER_LEG):
    """Interpolate positions between two station pairs, excluding the start.

    Orientation is held at the END pair's value. Every leg in this section is a
    pure translation, so there is no rotation to interpolate.
    """
    out = []
    for i in range(1, n + 1):
        f = i / n
        pair = []
        for (p0, _), (p1, R1) in zip(start, end):
            pair.append(([p0[k] + f * (p1[k] - p0[k]) for k in range(3)], R1))
        out.append((pair[0], pair[1]))
    return out


def parked_right(centre_xy, axis_angle, s, flip_z=FLIP_Z, out=CLEAR_OUT):
    """The single definition of where the withdrawn lower hand waits.

    Always derived from the FLIP station height, never from the object's current
    centre. An earlier version recomputed it from the lowered centre, so the parked
    hand sank with the object and ended up inside the floor during the release - and
    because its pose differed between phases it also produced a 140 mm jump at a
    phase boundary. One definition, used everywhere, removes both faults.
    """
    R = ik.tool_down_fingers_along(axis_angle)
    # Derived from the HANDOVER angle, because that is where the lower hand actually
    # lets go now. Deriving it from 90 deg described a pose the hand never occupied.
    _, right = _ends([centre_xy[0], centre_xy[1], flip_z], axis_angle, s, R,
                     FLIP_DIR * FLIP_HANDOVER)
    # ORIENTATION IS LEVELLED, not inherited from the grasp. Passing right[1] through
    # kept the tool roll the hand needed for GRIPPING, so the withdrawn pose sat at
    # j6 = -149 deg - the largest joint angle anywhere in the cycle, at 90% of travel,
    # on a joint that saw 0.17 rad of tracking error during the flip. The fingers are
    # open by then, so the roll carries no function; levelling it looks relaxed instead
    # of wrenched and buys margin on the joint closest to its limit.
    return (_withdrawn(right[0], axis_angle, out), ik.tool_down_fingers_along(axis_angle))


def _withdrawn(right_p, axis_angle, out):
    """Where the lower hand retreats to once the object is upright.

    It moves along ``-axis`` - back towards the end of the object it originally
    gripped, which is its OWN side of the base centreline. Retreating along the
    rotation axis instead would send it radially outward, which for a 0.26 m flip
    station puts the wrist centre 0.35 m from the shoulder and out of reach; and
    the other direction drives it into the base. Its own side is the only one that
    is both reachable and clear of the other arm.
    """
    ax = [math.cos(axis_angle), math.sin(axis_angle), 0.0]
    return [right_p[0] - out * ax[0],
            right_p[1] - out * ax[1],
            right_p[2]]


def _hold_left_move_right(left_pose, right_start, right_end,
                          n=SAMPLES_PER_LEG):
    """Move only the right hand while the left holds the object perfectly still."""
    out = []
    for i in range(1, n + 1):
        f = i / n
        p0, _ = right_start
        p1, R1 = right_end
        rp = ([p0[k] + f * (p1[k] - p0[k]) for k in range(3)], R1)
        out.append((left_pose, rp))
    return out


def _hold_right_move_left(left_start, left_end, right_pose,
                          n=SAMPLES_PER_LEG):
    """Move only the left hand while the right stays parked out of the way."""
    out = []
    for i in range(1, n + 1):
        f = i / n
        p0, _ = left_start
        p1, R1 = left_end
        lp = ([p0[k] + f * (p1[k] - p0[k]) for k in range(3)], R1)
        out.append((lp, right_pose))
    return out


# --------------------------------------------------------------- the sequence
def approach_waypoints(centre_xy, cz, axis_angle, s, hover_dz=HOVER_DZ):
    """Hover above the lying object, then descend onto its two ends."""
    R = ik.tool_down_fingers_along(axis_angle)
    hover = _ends([centre_xy[0], centre_xy[1], cz + hover_dz], axis_angle, s, R)
    grasp = _ends([centre_xy[0], centre_xy[1], cz], axis_angle, s, R)
    return [hover] + _leg(hover, grasp)


def lift_waypoints(centre_xy, cz, axis_angle, s, flip_z=FLIP_Z):
    """Lift the still-horizontal object to the flip station, from the grasp pose."""
    R = ik.tool_down_fingers_along(axis_angle)
    grasp = _ends([centre_xy[0], centre_xy[1], cz], axis_angle, s, R)
    high = _ends([centre_xy[0], centre_xy[1], flip_z], axis_angle, s, R)
    return _leg(grasp, high)


def yaw_waypoints(centre_xy, psi_from, psi_to, s, flip_z=FLIP_Z,
                  step=math.radians(4.0)):
    """Rotate the held object about the VERTICAL, to a canonical axis for the flip.

    WHY THE FLIP CANNOT JUST TAKE AN ARBITRARY YAW. Sweeping it showed the flip envelope
    is ONE-SIDED: axis lines from about 65 to 90 degrees work and nothing above 90 does.
    At the top of the flip the welded hand's wrist is displaced from the object's centre
    by (LG + grip_dz) = 95 mm ALONG the object's axis, which pulls it toward the robot
    when cos(psi) > 0 and pushes it away when cos(psi) < 0 - 0.340 m against a 0.320 m
    limit. Choosing FLIP_DIR per object does not help: the grip offset and the tool
    approach reverse together, so both representatives of an axis line give the same
    sign. No station fixed it either (reach 0.26-0.32 x height 0.22-0.30, nothing
    reached even +/-10 degrees).

    The GRASP, by contrast, is symmetric over +/-20 degrees. So the variability is
    absorbed here: pick the object at whatever angle it lies, turn it to the canonical
    axis, and flip in the frame where the flip is already verified. Both hands orbit the
    object's centre to do this, which is a genuinely two-armed motion.
    """
    sl = left_sign(psi_from)
    n = max(2, int(math.ceil(abs(psi_to - psi_from) / step)))
    R_at = ik.tool_down_fingers_along
    out = []
    for i in range(1, n + 1):
        psi = psi_from + (psi_to - psi_from) * i / n
        out.append(_ends([centre_xy[0], centre_xy[1], flip_z], psi, s,
                         R_at(psi), 0.0, sl))
    return out


def flip_waypoints(centre_xy, axis_angle, s, flip_z=FLIP_Z, n=FLIP_SAMPLES,
                   upto=None, frm=0.0):
    """THE COLLABORATIVE FLIP: both hands rotate the object together.

    Rotates from ``frm`` to ``upto`` (default :data:`FLIP_HANDOVER`), not the full 90 -
    see the note on FLIP_HANDOVER for why the last stretch is handed to one arm.

    ``frm`` exists so the rotation can be commanded in SEGMENTS, with the object's ACTUAL
    tilt sampled part-way through. Without it the only instrument running during the
    rotation was the slip monitor, which measures the GRIP; nothing measured the TASK
    until the very end, so a failed flip reported "90 deg from vertical, NOT UPRIGHT" -
    true, and useless for working out when it stopped tracking.

    Sampled finely because this is the phase where both hands' full orientation has to
    track the object's rotation - the motion that needs six degrees of freedom per arm
    and would be impossible with four.
    """
    if upto is None:
        upto = FLIP_HANDOVER
    R = ik.tool_down_fingers_along(axis_angle)
    centre = [centre_xy[0], centre_xy[1], flip_z]
    seq = []
    for i in range(1, n + 1):
        theta = FLIP_DIR * (frm + (upto - frm) * i / n)
        seq.append(_ends(centre, axis_angle, s, R, theta))
    return seq


def finish_flip_waypoints(centre_xy, axis_angle, s, flip_z=FLIP_Z,
                          upto=None, n=6, out=CLEAR_OUT):
    """The WELDED hand alone completes the rotation to upright.

    Starts where :func:`clear_waypoints` left things - object at the handover angle,
    lower hand parked clear - and carries the object the rest of the way to vertical.
    Only one arm is loaded here, so the reach that was impossible for two hands is
    comfortable for one.
    """
    if upto is None:
        upto = FLIP_HANDOVER
    R = ik.tool_down_fingers_along(axis_angle)
    centre = [centre_xy[0], centre_xy[1], flip_z]
    parked = parked_right(centre_xy, axis_angle, s, flip_z, out)
    seq = []
    for i in range(1, n + 1):
        theta = FLIP_DIR * (upto + (math.pi / 2 - upto) * i / n)
        left, _ = _ends(centre, axis_angle, s, R, theta)
        seq.append((left, parked))
    return seq


def clear_waypoints(centre_xy, axis_angle, s, flip_z=FLIP_Z, out=CLEAR_OUT):
    """Withdraw the LOWER (right) hand sideways so the object can be set down.

    Without this the right hand is trapped between the object and the floor. It
    moves along its own side of the centreline, so it cannot swing through the left
    arm on the way out.
    """
    R = ik.tool_down_fingers_along(axis_angle)
    # at the HANDOVER angle - the lower hand leaves before the object is vertical,
    # which is what makes the last 30 degrees reachable at all
    theta = FLIP_DIR * FLIP_HANDOVER
    centre = [centre_xy[0], centre_xy[1], flip_z]
    left, right = _ends(centre, axis_angle, s, R, theta)
    away = parked_right(centre_xy, axis_angle, s, flip_z, out)
    return _hold_left_move_right(left, right, away)


def lower_waypoints(centre_xy, axis_angle, s, upright_cz, flip_z=FLIP_Z,
                    out=CLEAR_OUT):
    """Lower the upright object with the LEFT hand alone until its base touches.

    The left hand holds the object's TOP end, so at the end of this the hand is at
    ``upright_cz + s`` — above the object, clear of the floor. The right hand stays
    where :func:`clear_waypoints` left it.
    """
    R = ik.tool_down_fingers_along(axis_angle)
    theta = FLIP_DIR * math.pi / 2
    left_hi, right = _ends([centre_xy[0], centre_xy[1], flip_z], axis_angle, s,
                           R, theta)
    left_lo, _ = _ends([centre_xy[0], centre_xy[1], upright_cz], axis_angle, s,
                       R, theta)
    parked = parked_right(centre_xy, axis_angle, s, flip_z, out)
    return _hold_right_move_left(left_hi, left_lo, parked)


def settle_waypoints(centre_xy, axis_angle, s, upright_cz, drop=PLACE_DROP,
                     flip_z=FLIP_Z, out=CLEAR_OUT):
    """The last few millimetres onto the floor, AFTER the weld is released.

    WHY THIS PHASE EXISTS - the same reason as in section A. The arm is a position
    controller, so lowering a WELDED object until its base is exactly at floor level
    means driving a rigid body into a rigid floor: the controller keeps pushing and the
    reaction lifts the base. :func:`lower_waypoints` therefore stops ``drop`` above the
    floor, the weld is released there, and this phase closes the gap with the fingers
    still shut - the object is held by friction alone, so it can settle rather than be
    forced. The fingers only open once it is standing.

    Only the LEFT hand moves; the right is already parked by :func:`clear_waypoints`.
    """
    R = ik.tool_down_fingers_along(axis_angle)
    theta = FLIP_DIR * math.pi / 2
    high, _ = _ends([centre_xy[0], centre_xy[1], upright_cz + drop], axis_angle,
                    s, R, theta)
    low, _ = _ends([centre_xy[0], centre_xy[1], upright_cz], axis_angle, s, R,
                   theta)
    parked = parked_right(centre_xy, axis_angle, s, flip_z, out)
    return _hold_right_move_left(high, low, parked)


def release_waypoints(centre_xy, axis_angle, s, upright_cz,
                      clear=LOWER_CLEAR, flip_z=FLIP_Z, out=CLEAR_OUT):
    """After release, draw the left hand straight up off the standing object."""
    R = ik.tool_down_fingers_along(axis_angle)
    theta = FLIP_DIR * math.pi / 2
    left_lo, _ = _ends([centre_xy[0], centre_xy[1], upright_cz], axis_angle,
                       s, R, theta)
    left_up, _ = _ends([centre_xy[0], centre_xy[1], upright_cz + clear],
                       axis_angle, s, R, theta)
    parked = parked_right(centre_xy, axis_angle, s, flip_z, out)
    return _hold_right_move_left(left_lo, left_up, parked)


# HOW HIGH TO LIFT BEFORE GOING HOME. 0.140 above the object's top puts the wrist at
# 0.38 for the bottle and 0.36 for the box, where the measured fingertip clearance along
# the joint-space move home is +82 mm and +86 mm. RETREAT_Z_MAX caps it because a rise to
# 0.46 is not reachable at this radius.
RETREAT_UP = 0.140
RETREAT_Z_MAX = 0.40
RETREAT_RISE = 3          # samples for the lift, so no single step is large


def _tool_at(axis_angle, theta):
    """The tool rotation at flip angle ``theta``, position handled separately."""
    n = [-math.sin(axis_angle), math.cos(axis_angle), 0.0]
    return ik.mat_mul(_rot_about(n, theta), ik.tool_down_fingers_along(axis_angle))


def retreat_to_travel_waypoints(centre_xy, axis_angle, s, upright_cz,
                                clear=LOWER_CLEAR, flip_z=FLIP_Z, out=CLEAR_OUT):
    """Lift the left hand high enough that the trip home cannot sweep the object.

    THE FAULT THIS FIXES, and it is the "the arm goes around the box after it is
    standing" that was watched in Gazebo. release_waypoints lifts the hand 80 mm and
    stops, leaving it at about (0.300, -0.025, 0.285): across the base centreline,
    almost over the object it has just stood up, only 45 mm above its top, wrist still
    rolled 90 deg from the flip so the fingers point sideways. travel_pose() then moves
    home in ONE joint-space step - 75 deg at the shoulder for the bottle, 78 for the box.
    A straight line in joint angles knows nothing about the object, so that step arcs the
    hand right around it, and since the fingers were opened at release they rake past
    without gripping. In the log it is 7.7 to 9.3 seconds of motion with no line printed,
    which is why it looked like an unexplained extra step.

    THE FIX IS HEIGHT, NOT PATH. Sweeping the rise height and then measuring the
    FINGERTIP clearance along the joint-space interpolation home:

        rise to 0.30 -> +60 mm      rise to 0.38 -> +82 mm
        rise to 0.34 -> +77 mm      rise to 0.42 -> +77 mm   (0.46 unreachable)

    So a single vertical lift before going home is enough, and the move home stays the
    one joint-space step it always was. Two earlier attempts were worse: levelling the
    wrist while still above the object drove the 110 mm fingertips 10 mm INSIDE it, and
    crossing in Cartesian flipped the elbow branch, giving a 197 deg joint step.

    The wrist stays ROLLED through the lift, so the fingers travel sideways away from
    the object rather than pointing down into it.
    """
    theta0 = FLIP_DIR * math.pi / 2
    R_rolled = _tool_at(axis_angle, theta0)
    start, _ = _ends([centre_xy[0], centre_xy[1], upright_cz + clear],
                     axis_angle, s, ik.tool_down_fingers_along(axis_angle), theta0)
    p0 = list(start[0])
    parked = parked_right(centre_xy, axis_angle, s, flip_z, out)

    z_hi = min(RETREAT_Z_MAX, max(upright_cz * 2.0 + RETREAT_UP, p0[2] + 0.02))
    wp = []
    for i in range(1, RETREAT_RISE + 1):
        f = i / float(RETREAT_RISE)
        wp.append(([p0[0], p0[1], p0[2] + f * (z_hi - p0[2])], R_rolled))
    return [((p, R), parked) for p, R in wp]


def full_cycle(centre_xy, cz, upright_cz, axis_angle, s, flip_z=None,
               drop=None):
    """Every waypoint of one reorientation cycle, for offline validation.

    ``flip_z`` and ``drop`` are threaded through explicitly. They used to be left to
    each phase's own default, which meant this function silently ignored the station
    height it was asked about - so an offline sweep over flip_z evaluated the same
    height every time and reported that no station worked.
    """
    if flip_z is None:
        flip_z = FLIP_Z
    if drop is None:
        drop = PLACE_DROP
    return (approach_waypoints(centre_xy, cz, axis_angle, s)
            + lift_waypoints(centre_xy, cz, axis_angle, s, flip_z)
            + flip_waypoints(centre_xy, axis_angle, s, flip_z)
            + clear_waypoints(centre_xy, axis_angle, s, flip_z)
            + finish_flip_waypoints(centre_xy, axis_angle, s, flip_z)
            + lower_waypoints(centre_xy, axis_angle, s, upright_cz + drop, flip_z)
            + settle_waypoints(centre_xy, axis_angle, s, upright_cz, drop, flip_z)
            + release_waypoints(centre_xy, axis_angle, s, upright_cz,
                                flip_z=flip_z)
            # THE RETREAT IS PART OF THE CYCLE. This used to end at release_waypoints,
            # so the hop home was outside every offline check - which is exactly how a
            # 75 deg swing of the hand over the standing object went unnoticed.
            + retreat_to_travel_waypoints(centre_xy, axis_angle, s, upright_cz,
                                          flip_z=flip_z or FLIP_Z))


def left_ends_on_top(axis_angle, s, flip_z=FLIP_Z):
    """True if the flip leaves the WELDED (left) hand above the object.

    Asserted by the test suite: if this is ever false, the load-bearing hand is
    trapped under the object and the place phase cannot work.
    """
    R = ik.tool_down_fingers_along(axis_angle)
    left, right = _ends([FLIP_REACH, 0.0, flip_z], axis_angle, s, R,
                        FLIP_DIR * math.pi / 2)
    return left[0][2] > right[0][2] + 1e-6


def is_continuous(pairs, max_step=0.12):
    """True if no consecutive waypoints jump - a jump reads as a lurch in sim."""
    for (a_l, a_r), (b_l, b_r) in zip(pairs, pairs[1:]):
        for (pa, _), (pb, _) in ((a_l, b_l), (a_r, b_r)):
            if math.sqrt(sum((pa[k] - pb[k]) ** 2 for k in range(3))) > max_step:
                return False
    return True
