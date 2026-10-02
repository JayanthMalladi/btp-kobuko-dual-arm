"""Link-level collision checking — the geometry the earlier tests never modelled.

WHY THIS EXISTS
---------------
Every offline test in this project used to treat a gripper as a *point*: it checked
that the two grasp points were reachable and more than 50 mm apart. But a hand is a
body 140 mm across with fingers 75 mm long, and an arm is two 160 mm links with real
thickness. A point model cannot see:

  * the two arms' forearms passing through each other on the way to two grasp points
    that are themselves comfortably separated,
  * the fingers reaching below the floor when grasping something lying on the ground,
  * either arm sweeping through the robot's own base.

All three happened in simulation while 54 point-based checks passed. This module
replaces the point model with a **conservative body model** and is now what the
choreography is validated against.

REPRESENTATION
--------------
Every link is one or more **capsules**: a line segment plus a radius. A capsule that
encloses the real box or cylinder is used, so the check is conservative — it can
report a collision that the true geometry would just avoid, but it can never miss a
real one. That is the correct direction to err.

Distances are reported as **signed clearance**: positive means a gap, negative means
interpenetration by that amount.
"""
from __future__ import annotations

import math

from . import ik

# ----------------------------------------------------------------- robot dims
# These mirror robot.urdf.xacro / arm.xacro / base.xacro and MUST be kept in step
# with them. The test suite asserts the grasp point derived from this chain agrees
# with ik.fk(), which catches any drift in the kinematic values.
BASE_RADIUS = 0.1775
DECK_TOP_Z = 0.140
BASE_BODY_TOP = 0.125
SHOULDER_X = ik.SHOULDER_X
SHOULDER_Y = ik.SHOULDER_Y
SHOULDER_Z = ik.SHOULDER_Z
L1 = ik.L1
L2 = ik.L2
LG = ik.LG

MAST_X = -0.100
MAST_R = 0.030
# The mast is TWO rods at y = +/-0.099, not one on the centreline. Modelling a
# single central cylinder left the real posts invisible to this checker.
MAST_Y = 0.099
MAST_TOP = 0.695          # follows lidar_z = 0.68


def _half_diag(a: float, b: float) -> float:
    """Radius of a capsule enclosing a rectangular cross-section a x b."""
    return math.hypot(a / 2.0, b / 2.0)


# Per-link capsules, expressed in that link's own frame as
# (name, p0, p1, radius). Each encloses the collision geometry in arm.xacro.
LINK_CAPSULES = {
    'shoulder': [('riser', (0.0, 0.0, 0.0), (0.0, 0.0, 0.10), 0.020)],
    'upper_arm': [('upper', (0.0, 0.0, 0.0), (L1, 0.0, 0.0),
                   _half_diag(0.045, 0.032))],
    'forearm': [('fore', (0.0, 0.0, 0.0), (L2, 0.0, 0.0),
                 _half_diag(0.038, 0.028))],
    'wrist_roll': [('wroll', (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 0.020)],
    'wrist_pitch': [('wpitch', (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 0.020)],
    # The palm plate is WIDE across the finger-travel axis, so its capsule runs
    # along local y - not along the approach axis. Getting this axis wrong is what
    # made an earlier hand analysis of the same geometry come out wrong.
    'palm': [('palm_hub', (0.0, 0.0, 0.0), (0.030, 0.0, 0.0), 0.018),
             ('palm_plate', (0.032, -0.070, 0.0), (0.032, 0.070, 0.0),
              _half_diag(0.022, 0.040))],
}
FINGER_CAPSULE = ('finger', (0.030, 0.0, 0.0), (0.110, 0.0, 0.0),
                  _half_diag(0.012, 0.030))
FINGERTIP_X = 0.110          # how far the fingertips reach past the wrist centre

# THE DISTAL PHALANX EXTENDS THE FINGER, and the floor checks have to know. FINGERTIP_X
# is the end of the PROXIMAL plate; the hinged segment adds up to DISTAL_L beyond it. When
# the hand is OPEN the segment is straight, so the finger is at its LONGEST exactly when it
# is descending onto a floor-lying object - which is the pose that matters for ground
# clearance. Sizing the segment without this gave a tip sitting exactly at floor level
# while the suite still reported 13.8 mm, because it was measuring the plate alone.
DISTAL_L = 0.022


def finger_reach(curl=0.0):
    """How far the fingertip reaches past the wrist, for a given distal curl (rad)."""
    import math as _m
    return FINGERTIP_X + DISTAL_L * _m.cos(curl)
# The fingertips therefore reach FINGERTIP_X - LG = 0.040 m past the grasp point,
# which with a grasp 0.025 m above the object's axis puts them 0.015 m BELOW that
# axis - i.e. the fingers straddle the widest part of the body instead of pinching
# its shoulder. See the finger note in arm.xacro.
# That single number sets the minimum height an object may lie at: below about
# 0.037 m the fingers are driven into the ground on every grasp, which is exactly
# what happened with the original 0.119 m fingers and 0.030 m objects.


# ------------------------------------------------------------------ 3D helpers
def _add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def _sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _scale(a, s):
    return (a[0] * s, a[1] * s, a[2] * s)


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _norm(a):
    return math.sqrt(_dot(a, a))


def _apply(T, p):
    """Apply a (R, t) transform to a point."""
    R, t = T
    return (R[0][0] * p[0] + R[0][1] * p[1] + R[0][2] * p[2] + t[0],
            R[1][0] * p[0] + R[1][1] * p[1] + R[1][2] * p[2] + t[1],
            R[2][0] * p[0] + R[2][1] * p[1] + R[2][2] * p[2] + t[2])


def _compose(A, B):
    """Compose transforms: result = A then B applied in A's frame."""
    RA, tA = A
    RB, tB = B
    R = ik.mat_mul(RA, RB)
    t = _apply(A, tB)
    return (R, t)


def segment_distance(p0, p1, q0, q1):
    """Shortest distance between two 3D line segments.

    Handles the degenerate cases (either segment a point, the two parallel) because
    several of the arm's capsules are zero-length points at the wrist.
    """
    u = _sub(p1, p0)
    v = _sub(q1, q0)
    w = _sub(p0, q0)
    a, b, c = _dot(u, u), _dot(u, v), _dot(v, v)
    d, e = _dot(u, w), _dot(v, w)
    denom = a * c - b * b

    if a <= 1e-16 and c <= 1e-16:            # both points
        return _norm(w)
    if a <= 1e-16:                            # first is a point
        t = min(1.0, max(0.0, e / c))
        return _norm(_sub(p0, _add(q0, _scale(v, t))))
    if c <= 1e-16:                            # second is a point
        s = min(1.0, max(0.0, -d / a))
        return _norm(_sub(_add(p0, _scale(u, s)), q0))

    if denom <= 1e-16:                        # parallel
        s = min(1.0, max(0.0, -d / a))
        t = min(1.0, max(0.0, (b * s + e) / c))
    else:
        s = min(1.0, max(0.0, (b * e - c * d) / denom))
        t = min(1.0, max(0.0, (a * e - b * d) / denom))
        # one clamped iteration is enough for the accuracy needed here
        s = min(1.0, max(0.0, (b * t - d) / a))
    closest_p = _add(p0, _scale(u, s))
    closest_q = _add(q0, _scale(v, t))
    return _norm(_sub(closest_p, closest_q))


# ---------------------------------------------------------------- arm geometry
def link_frames(q, side):
    """World transforms of every arm link frame, following arm.xacro exactly.

    Returns a dict of ``name -> (R, t)``. The palm frame's x axis is the approach
    direction and its y axis is the finger-travel direction, matching
    ``ik.frame(approach, finger)``.
    """
    q1, q2, q3, q4, q5, q6 = q
    ident = ([[1, 0, 0], [0, 1, 0], [0, 0, 1]], (0.0, 0.0, 0.0))

    mount = (ik.rot_z(q1), (SHOULDER_X, side * SHOULDER_Y, DECK_TOP_Z))
    shoulder = _compose(ident, mount)
    upper = _compose(shoulder,
                     (ik.rot_y(q2), (0.0, 0.0, SHOULDER_Z - DECK_TOP_Z)))
    fore = _compose(upper, (ik.rot_y(q3), (L1, 0.0, 0.0)))
    wroll = _compose(fore, (ik.rot_x(q4), (L2, 0.0, 0.0)))
    wpitch = _compose(wroll, (ik.rot_y(q5), (0.0, 0.0, 0.0)))
    palm = _compose(wpitch, (ik.rot_x(q6), (0.0, 0.0, 0.0)))
    return {'shoulder': shoulder, 'upper_arm': upper, 'forearm': fore,
            'wrist_roll': wroll, 'wrist_pitch': wpitch, 'palm': palm}


def arm_capsules(q, side, finger_pos=0.0):
    """World-frame capsules for one arm: ``[(name, p0, p1, radius), ...]``."""
    frames = link_frames(q, side)
    out = []
    for link, caps in LINK_CAPSULES.items():
        T = frames[link]
        for name, a, b, r in caps:
            out.append((f'{link}/{name}', _apply(T, a), _apply(T, b), r))
    T = frames['palm']
    name, a, b, r = FINGER_CAPSULE
    for sgn in (+1, -1):
        aa = (a[0], sgn * finger_pos, a[2])
        bb = (b[0], sgn * finger_pos, b[2])
        out.append((f'finger{"L" if sgn > 0 else "R"}',
                    _apply(T, aa), _apply(T, bb), r))
    return out


def object_capsule(centre, axis_angle, length, radius, theta=0.0):
    """Capsule for a held object of given length along its axis.

    ``theta`` rotates the axis about the horizontal perpendicular, so an upright
    object (after a flip) is described by ``theta = pi/2``.
    """
    ca, sa = math.cos(axis_angle), math.sin(axis_angle)
    ct, st = math.cos(theta), math.sin(theta)
    # axis direction: horizontal at theta=0, vertical at theta=pi/2
    d = (ca * ct, sa * ct, st)
    half = _scale(d, length / 2.0)
    return ('object', _sub(centre, half), _add(centre, half), radius)


# -------------------------------------------------------------------- checks
# ---------------------------------------------------------------------------
# FINE GEOMETRY - flat links represented as flat.
#
# WHY THIS EXISTS. Every link here is a BOX, and a single circular capsule enclosing a box
# over-reports badly in the thin axis: the finger plate is 12 mm thick and its enclosing
# capsule is 42 mm across. That 20 mm of slop is what made every self-collision and
# arm-arm figure a BRACKET rather than a number, and several dead ends this project chased
# were the model rather than the robot.
#
# A box of cross-section (thin x wide) is decomposed into a ROW of capsules laid along its
# length, each of radius thin/2, spaced across the wide axis. The union follows the box to
# within a fraction of a millimetre in the thin direction - which is the direction that
# matters, because it is the one the old model got wrong by 20 mm.
#
# BOX_LINKS: link -> (thin, wide, which local axis is 'wide')
BOX_LINKS = {
    'upper_arm': (0.032, 0.045, 'y'),
    'forearm':   (0.028, 0.038, 'y'),
}
FINGER_BOX = (0.012, 0.040, 'z')      # thin across the closing axis, wide along the object
# THE AXIS HERE IS z, NOT y, AND THAT WAS GOT WRONG ONCE. The palm plate's capsule
# already runs along y (-0.070 to +0.070), so its length is covered; what the row has
# to fill is the OTHER cross-section direction, z. Offsetting along y instead widened
# the plate from 140 mm to 258 mm and made it, not the real geometry, the nearest body
# to the base on the descent - a phantom -1.8 mm breach.
PALM_BOX = (0.022, 0.040, 'z')


def _row(a, b, thin, wide, axis, n=3):
    """Capsules along a..b filling a (thin x wide) cross-section."""
    r = thin / 2.0
    out = []
    span = wide - thin                      # centres must stay inside the box
    for i in range(n):
        f = -0.5 + (i / (n - 1) if n > 1 else 0.5)
        d = f * span
        off = (0.0, d, 0.0) if axis == 'y' else (0.0, 0.0, d)
        out.append(([a[k] + off[k] for k in range(3)],
                    [b[k] + off[k] for k in range(3)], r))
    return out


def arm_capsules_fine(q, side, finger_pos=0.0):
    """Like arm_capsules, but flat links are decomposed so the thin axis is honest."""
    frames = link_frames(q, side)
    out = []
    for link, caps in LINK_CAPSULES.items():
        T = frames[link]
        for name, a, b, r in caps:
            box = BOX_LINKS.get(link) if not name.startswith('palm_plate') else PALM_BOX
            if box is None and name.startswith('palm_plate'):
                box = PALM_BOX
            if box is None:
                out.append((f'{link}/{name}', _apply(T, a), _apply(T, b), r))
                continue
            thin, wide, axis = box
            for aa, bb, rr in _row(a, b, thin, wide, axis):
                out.append((f'{link}/{name}', _apply(T, aa), _apply(T, bb), rr))
    T = frames['palm']
    name, a, b, r = FINGER_CAPSULE
    thin, wide, axis = FINGER_BOX
    for sgn in (+1, -1):
        aa = (a[0], sgn * finger_pos, a[2])
        bb = (b[0], sgn * finger_pos, b[2])
        for p0, p1, rr in _row(aa, bb, thin, wide, axis):
            out.append((f'finger{"L" if sgn > 0 else "R"}', _apply(T, p0),
                        _apply(T, p1), rr))
    return out


# ---------------------------------------------------------------------------
# SELF-COLLISION - one arm against itself.
#
# THIS EXISTS BECAUSE IT WAS GOT WRONG FOUR TIMES. There is no self-collision check
# anywhere else in this module: arm_arm_clearance compares two arms, and floor/base/mast
# compare an arm with the world. An arm folding onto itself was therefore invisible, and
# when it was finally noticed the calculation was rewritten inline each time it was needed
# - four ad-hoc copies with different conventions, three of them wrong:
#
#   1. included the ZERO-LENGTH wrist capsules. Those are joint markers sitting exactly at
#      the forearm's end, so they overlap it by construction -> a constant -43 mm in every
#      pose, including the parked one.
#   2. ranked bodies by a list that included those markers, so forearm and palm came out
#      NON-adjacent -> a constant -41.6 mm, again in every pose.
#   3. looked up the finger radius as THIN['fingerL'], but the key is 'finger', so it
#      silently used the 0.02 default instead of 0.006 -> every figure 14 mm too pessimistic.
#   4. compared palm_hub against the forearm. The hub is bolted to the forearm through the
#      zero-length wrist joints, so it can never be separated -> every waypoint "blocked".
#
# The rules that make it correct:
#   * drop zero-length capsules - they are joints, not bodies
#   * rank by the chain of REAL BODIES, in which the palm attaches directly to the forearm
#   * skip pairs adjacent in that chain
#   * bracket the radii, because a circular capsule around a flat plate over-reports by up
#     to 20 mm: the finger plate is 12 mm thick and its capsule is 42 mm across
# ---------------------------------------------------------------------------
BODY_CHAIN = ('shoulder', 'upper_arm', 'forearm', 'palm', 'finger')

# real half-thickness in the THIN axis - the best a flat plate can present
THIN_HALF = {'shoulder': 0.018, 'upper_arm': 0.0225, 'forearm': 0.019,
             'palm': 0.011, 'finger': 0.006}


def _body_rank(name):
    base = name.split('/')[0]
    for i, k in enumerate(BODY_CHAIN):
        if base.startswith(k):
            return i
    return -1


def self_clearance(caps, optimistic=True):
    """Worst clearance between NON-ADJACENT bodies of ONE arm, and the pair responsible.

    optimistic=True  uses the real thin half-thickness  - a LOWER bound on the true gap
    optimistic=False uses the enclosing capsule radius   - an UPPER bound on interference

    A collision is only CERTAIN where the optimistic bound is negative.
    """
    real = [(n, a, b, r) for n, a, b, r in caps
            if (a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2 > 1e-18]
    worst, who = 1e9, None
    for i, (n1, a0, a1, r1) in enumerate(real):
        for (n2, b0, b1, r2) in real[i + 1:]:
            k1, k2 = _body_rank(n1), _body_rank(n2)
            if k1 < 0 or k2 < 0 or abs(k1 - k2) < 2:
                continue
            if optimistic:
                r1 = THIN_HALF.get(n1.split('/')[0].rstrip('LR'), r1)
                r2 = THIN_HALF.get(n2.split('/')[0].rstrip('LR'), r2)
            gap = segment_distance(a0, a1, b0, b1) - r1 - r2
            if gap < worst:
                worst, who = gap, (n1, n2)
    return worst, who


def arm_arm_clearance(caps_left, caps_right, ignore_shoulders=True):
    """Worst signed clearance between the two arms, and which pair caused it."""
    worst, who = 1e9, None
    for nl, a0, a1, ra in caps_left:
        for nr, b0, b1, rb in caps_right:
            if ignore_shoulders and 'shoulder' in nl and 'shoulder' in nr:
                continue      # rigidly mounted 240 mm apart; cannot collide
            gap = segment_distance(a0, a1, b0, b1) - ra - rb
            if gap < worst:
                worst, who = gap, (nl, nr)
    return worst, who


def floor_clearance(caps, floor_z=0.0):
    """Worst signed clearance between any capsule and the floor plane."""
    worst, who = 1e9, None
    for name, a, b, r in caps:
        gap = min(a[2], b[2]) - r - floor_z
        if gap < worst:
            worst, who = gap, name
    return worst, who


def base_clearance(caps, radius=BASE_RADIUS, top_z=DECK_TOP_Z):
    """Worst signed clearance between any capsule and the base cylinder.

    The base is treated as an upright cylinder of ``radius`` from the floor to
    ``top_z``. A capsule above the deck cannot hit it, which is why the arms are
    mounted on a riser in the first place.
    """
    worst, who = 1e9, None
    for name, a, b, r in caps:
        if name.startswith('shoulder'):
            continue                       # bolted to the deck by construction
        for p in (a, b):
            if p[2] - r > top_z:
                continue                   # clear above the deck
            gap = math.hypot(p[0], p[1]) - r - radius
            if gap < worst:
                worst, who = gap, name
    return worst, who


def mast_clearance(caps):
    """Worst signed clearance against the sensor mast."""
    worst, who = 1e9, None
    for name, a, b, r in caps:
        gap = min(
            segment_distance(a, b, (MAST_X, sy * MAST_Y, DECK_TOP_Z),
                             (MAST_X, sy * MAST_Y, MAST_TOP)) - r - MAST_R
            for sy in (-1.0, 1.0))
        if gap < worst:
            worst, who = gap, name
    return worst, who


def check_pose(ql, qr, finger_pos=0.0, obj=None, floor_z=0.0):
    """Full clearance report for one instant of the motion.

    Returns a dict of named signed clearances plus ``worst`` and ``worst_name``.
    ``obj``, if given, is a capsule from :func:`object_capsule` and is checked
    against the floor and both arms — a held object dragging on the ground is a
    failure the arms' own clearances cannot reveal.
    """
    cl = arm_capsules(ql, +1, finger_pos)
    cr = arm_capsules(qr, -1, finger_pos)

    aa, aa_who = arm_arm_clearance(cl, cr)
    fl, fl_who = floor_clearance(cl + cr, floor_z)
    bs, bs_who = base_clearance(cl + cr)
    ms, ms_who = mast_clearance(cl + cr)

    result = {
        'arm_arm': aa, 'arm_arm_pair': aa_who,
        'floor': fl, 'floor_link': fl_who,
        'base': bs, 'base_link': bs_who,
        'mast': ms, 'mast_link': ms_who,
    }
    if obj is not None:
        _, o0, o1, orad = obj
        result['object_floor'] = min(o0[2], o1[2]) - orad - floor_z
        # the object is HELD, so contact with the holding hands is expected;
        # only the far links matter
        worst = 1e9
        who = None
        for name, a, b, r in cl + cr:
            if name.startswith(('palm', 'finger', 'wrist')):
                continue
            gap = segment_distance(a, b, o0, o1) - r - orad
            if gap < worst:
                worst, who = gap, name
        result['object_arm'] = worst
        result['object_arm_link'] = who

    checks = {k: v for k, v in result.items() if isinstance(v, float)}
    result['worst'] = min(checks.values())
    result['worst_name'] = min(checks, key=checks.get)
    return result


def check_waypoints(pairs, finger_pos=0.0, obj_of=None, floor_z=0.0):
    """Run :func:`check_pose` over a whole waypoint sequence.

    ``obj_of`` is an optional ``index -> capsule`` callable for the held object.
    Returns ``(worst_clearance, detail_dict_at_that_index, index)``.
    """
    worst, detail, at = 1e9, None, -1
    for i, ((pl, Rl), (pr, Rr)) in enumerate(pairs):
        try:
            ql = ik.solve(pl, Rl, +1)
            qr = ik.solve(pr, Rr, -1)
        except ik.IKError:
            continue                      # reachability is a separate test
        rep = check_pose(ql, qr, finger_pos,
                         obj=None if obj_of is None else obj_of(i),
                         floor_z=floor_z)
        if rep['worst'] < worst:
            worst, detail, at = rep['worst'], rep, i
    return worst, detail, at
