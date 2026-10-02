"""Waypoint generation for section A: pick an object lying at an ARBITRARY yaw and
place it on a shelf slot, yaw-aligned to that slot.

WHAT CHANGED AND WHY
--------------------
The old version could only grasp an object whose axis was exactly tangential, because
``face()`` rotated the base until it was. That made ``face()`` load-bearing for
correctness: every degree of heading error rotated the grasp line, so one hand met the
object and the other closed on air. It also meant a 6-DOF wrist was exercised at exactly
one orientation, which is a poor demonstration of why it needs six.

Now the object's axis angle is a PARAMETER. The task node measures the true heading off
the walls and computes the axis angle in the base frame as ``axis_yaw - heading``, so a
heading error cancels instead of corrupting the grasp. The shelf cradles still require
the object tangential, so the object is rotated about the vertical - by both arms
together, at carry height, over the slot - before it is lowered. That yaw alignment is
what the wrist is for.

THE GRASP IS NEAR THE ENDS. ``s = L/2 - end_clear`` puts each hand about 15% in from its
end, which gives the pair a long moment arm on the object so it cannot pivot in the grip.
``end_clear`` must exceed the palm's 0.020 m half-extent along the axis or the palm hangs
off the end; at 0.035 there is 15 mm of object beyond each palm.

WHAT MUST NOT BE BROKEN (see ERROR_CATALOGUE.txt)
  E19  left/right is PINNED once, never re-sorted. The old code ended _stations with
       ``return (a, b) if a[0][1] >= b[0][1] else (b, a)``, re-deciding by y at every
       call. With a fixed tangential axis that always gave the same answer. With
       arbitrary yaw and a yaw rotation it flips mid-motion and the arms trade ends -
       a 170 mm instantaneous jump. Section B already suffered exactly this.
  E6   the grasp sits grip_dz ABOVE the object's axis so the palm clears its top. In
       this section the object stays horizontal and only yaws, so "above" is always +z
       and palm clearance is yaw-independent. That is why grip_dz is a scalar here and
       had to be a rotating vector in section B.
  E7   phases are continuous and sampled by DISTANCE, not by a fixed count. A fixed
       4 samples put 67.5 mm between waypoints on the 0.27 m lift, which the controller
       renders as a lurch.
"""
import math

from . import ik

# ---------------------------------------------------------------- stations
HOVER_DZ = 0.10          # above the object before descending
LIFT_Z = 0.34            # object centre height while carried
PLACE_CLEAR_DZ = 0.06    # straight-up retreat after release
PLACE_DROP = 0.016       # released this far above resting height, see settle_waypoints
GRIP_DZ = 0.025          # grasp this far ABOVE the object's axis, see E6
END_CLEAR = 0.035        # object left beyond each hand, along the axis
MAX_STEP = 0.025         # m between consecutive waypoints, see E7
YAW_STEP = math.radians(4.0)   # rad between waypoints while yaw-rotating

# Travel pose: hands at (0.15, +/-0.07, 0.37). Searched for body clearance, not just
# joint limits - the previous pose had the palms 45.7 mm inside each other (E8).
TRAVEL_LEFT = [-0.6202, -1.9871, 1.6451, 0.0000, 1.9129, -2.1910]
TRAVEL_RIGHT = [0.6202, -1.9871, 1.6451, 0.0000, 1.9129, -0.9505]


def grip_half_separation(length, end_clear=END_CLEAR):
    """Half the distance between the two hands, for an object of this length."""
    return length / 2.0 - end_clear


def left_sign(psi):
    """Which end the LEFT arm takes, decided ONCE from the pick yaw. See E19.

    ``+1`` means the end at ``centre + s * axis``. Chosen so the left arm starts on the
    +y side of the base centreline. This value must then be carried through every
    phase of the cycle unchanged - including the yaw rotation, which is precisely where
    re-deciding would flip it.
    """
    return 1.0 if math.sin(psi) >= 0.0 else -1.0


def _stations(cx, cy, cz, psi, s, sign_left):
    """The two hand poses gripping the ends of an object at (cx, cy, cz), axis ``psi``.

    ``cz`` is the GRASP height, already grip_dz above the object's axis - the caller
    adds that, because only the caller knows the object's resting height.

    Returns ``(left, right)`` with the assignment fixed by ``sign_left``. There is no
    sorting here by design; see E19.
    """
    R = ik.tool_down_fingers_along(psi)
    ax = (math.cos(psi), math.sin(psi), 0.0)
    left = ([cx + sign_left * s * ax[0], cy + sign_left * s * ax[1], cz], R)
    right = ([cx - sign_left * s * ax[0], cy - sign_left * s * ax[1], cz], R)
    return (left, right)


def _n_for(start, end):
    """Sample count for a straight leg, from the larger of the two hands' travel."""
    d = max(math.dist(start[0][0], end[0][0]), math.dist(start[1][0], end[1][0]))
    return max(2, int(math.ceil(d / MAX_STEP)))


def _leg(start, end, n=None):
    """Interpolate between two station pairs, EXCLUDING the start.

    Excluding the start is what keeps consecutive phases continuous: each phase begins
    at the pose the arm is already holding, so there is no jump at a seam.
    """
    if n is None:
        n = _n_for(start, end)
    out = []
    for i in range(1, n + 1):
        f = i / n
        pair = []
        for (p0, _), (p1, r1) in zip(start, end):
            pair.append(([p0[k] + f * (p1[k] - p0[k]) for k in range(3)], r1))
        out.append((pair[0], pair[1]))
    return out


# ---------------------------------------------------------------- the phases
def approach_waypoints(cx, cy, gz, psi, s, sign_left, hover_dz=HOVER_DZ):
    """Hover above the lying object, then descend onto its two ends."""
    hover = _stations(cx, cy, gz + hover_dz, psi, s, sign_left)
    grasp = _stations(cx, cy, gz, psi, s, sign_left)
    return [hover] + _leg(hover, grasp)


def lift_waypoints(cx, cy, gz, psi, s, sign_left, lift_z=LIFT_Z):
    """Straight vertical lift to carry height, starting FROM the grasp pose."""
    grasp = _stations(cx, cy, gz, psi, s, sign_left)
    carry = _stations(cx, cy, lift_z + GRIP_DZ, psi, s, sign_left)
    return _leg(grasp, carry)


def yaw_waypoints(cx, cy, psi_from, psi_to, s, sign_left, lift_z=LIFT_Z):
    """THE YAW ALIGNMENT: both arms rotate the held object about the vertical.

    This is the phase the shelf makes necessary and the wrist makes possible. The
    cradle chamfers run tangentially, so an object picked up at any other angle has to
    be turned before it can be lowered in. Both hands orbit the object's centre while
    their tool frames rotate with it, which is a genuinely two-armed motion: neither
    arm can do it alone without the object slipping.

    Sampled by ANGLE so the step size is bounded however large the rotation is.
    """
    sweep = abs(psi_to - psi_from)
    n = max(2, int(math.ceil(sweep / YAW_STEP)))
    out = []
    for i in range(1, n + 1):
        psi = psi_from + (psi_to - psi_from) * i / n
        out.append(_stations(cx, cy, lift_z + GRIP_DZ, psi, s, sign_left))
    return out


def place_waypoints(cx, cy, pz, psi, s, sign_left, lift_z=LIFT_Z, drop=PLACE_DROP):
    """Lower from carry height to ``drop`` above the resting height.

    Stops short on purpose: the weld is released there, above the barrier crest, so the
    object is a free body before it can touch a chamfer (E12b).
    """
    carry = _stations(cx, cy, lift_z + GRIP_DZ, psi, s, sign_left)
    high = _stations(cx, cy, pz + drop, psi, s, sign_left)
    return _leg(carry, high)


def settle_waypoints(cx, cy, pz, psi, s, sign_left, drop=PLACE_DROP):
    """The last few millimetres, AFTER the weld is released, fingers still closed.

    A chamfer can only steer a body that is free to move. While the weld is active the
    object is rigidly part of the arm and a sideways push from the chamfer just fights
    the position controller - which is the tipping failure. Here the object is held by
    friction alone, so it can slide into the slot instead of being forced.
    """
    high = _stations(cx, cy, pz + drop, psi, s, sign_left)
    rest = _stations(cx, cy, pz, psi, s, sign_left)
    return _leg(high, rest)


def retreat_waypoints(cx, cy, pz, psi, s, sign_left, clear_dz=PLACE_CLEAR_DZ):
    """Lift the opened hands straight up off the placed object, FROM the release pose."""
    rest = _stations(cx, cy, pz, psi, s, sign_left)
    clear = _stations(cx, cy, pz + clear_dz, psi, s, sign_left)
    return _leg(rest, clear)


def full_cycle(reach, cz, place_z, psi_pick, psi_place, length,
               end_clear=END_CLEAR, lift_z=LIFT_Z, drop=PLACE_DROP):
    """Every waypoint of one cycle, for offline validation.

    Mirrors the task node exactly, including the single ``sign_left`` pinned from the
    pick yaw and reused by every later phase.
    """
    s = grip_half_separation(length, end_clear)
    sl = left_sign(psi_pick)
    gz = cz + GRIP_DZ
    pz = place_z + GRIP_DZ
    return (approach_waypoints(reach, 0.0, gz, psi_pick, s, sl)
            + lift_waypoints(reach, 0.0, gz, psi_pick, s, sl, lift_z)
            + yaw_waypoints(reach, 0.0, psi_pick, psi_place, s, sl, lift_z)
            + place_waypoints(reach, 0.0, pz, psi_place, s, sl, lift_z, drop)
            + settle_waypoints(reach, 0.0, pz, psi_place, s, sl, drop)
            + retreat_waypoints(reach, 0.0, pz, psi_place, s, sl))


def max_step(pairs):
    """Largest distance either hand moves between consecutive waypoints."""
    worst = 0.0
    for (a_l, a_r), (b_l, b_r) in zip(pairs, pairs[1:]):
        for (pa, _), (pb, _) in ((a_l, b_l), (a_r, b_r)):
            worst = max(worst, math.dist(pa, pb))
    return worst


def is_continuous(pairs, max_jump=1.5 * MAX_STEP):
    """True if no hand jumps more than ``max_jump`` between consecutive waypoints.

    This is NOT a test that consecutive poses are equal - the arm is moving, so of
    course they differ. It is a test that the motion is broken into steps the controller
    can follow. A jump is invisible to a reachability check, because both ends are
    perfectly reachable, and shows up in simulation as a lurch. Phase SEAMS are the
    usual offenders: every phase here begins at the pose the arm already holds, so a
    seam contributes no step at all.
    """
    return max_step(pairs) <= max_jump
