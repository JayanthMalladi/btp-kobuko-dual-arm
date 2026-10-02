"""Analytic FK/IK for the 6-DOF arms (3-DOF positioning + spherical wrist).

Pure Python + math. No ROS, no Gazebo - so the entire motion plan can be proven
feasible offline. See HOW_CONFIG_SOLVING_WORKS.txt.

    J1 yaw (z)   J2 pitch (y)   J3 elbow pitch (y)
    J4 roll (x)  J5 pitch (y)   J6 roll (x)        <- axes meet at the wrist centre

WHY SIX AXES
------------
A 4-DOF arm (yaw + 3 coplanar pitches) can place the hand anywhere in its
workspace but can only orient it within ONE vertical plane - the plane is fixed
by where the hand has to be. A 5-DOF arm adds roll about the approach axis,
which frees the gripper's spin but still leaves the approach direction trapped
in that plane.

Holding an object rigidly with two hands through a 90 deg flip requires each
hand's FULL orientation to follow the object. That needs three wrist axes. With
five it fails: the wrist pitch would have to reach 128 deg at the 70 deg point
of the flip while the approach direction is simultaneously constrained. With six
- and a wrist pitch range of +/-140 deg - all 36 tested configurations solve
through the entire rotation.

BECAUSE THE LAST THREE AXES INTERSECT, IK STAYS CLOSED FORM
-----------------------------------------------------------
    1. wrist centre = grasp point - LG * approach direction
    2. J1..J3 from that position   (yaw + cosine rule on a two-link chain)
    3. J4..J6 from the residual rotation, as X-Y-X Euler angles
No iteration, no solver, no tolerances: a failure is a true geometric
impossibility.

FRAMES
------
base_link: origin on the ground under the base centre, x forward, y left, z up.
Every z therefore reads as height above ground.
Tool frame columns are (approach, finger-closing, third) axes. "Approach" is the
direction the hand points; the fingers close along the second axis.
"""
import math

# ---------------------------------------------------------------- geometry
# MUST match the robot description xacro.
SHOULDER_X = 0.080
SHOULDER_Y = 0.120     # separation 0.24 m; mount radius 0.144 m, inside the deck
SHOULDER_Z = 0.240
L1 = 0.180          # see the note in robot.urdf.xacro
L2 = 0.180
LG = 0.070             # wrist centre -> grasp point

# ---------------------------------------------------------------- limits
YAW_LIM = math.radians(150)
PITCH2_LIM = math.radians(115)     # shoulder
PITCH3_LIM = math.radians(145)     # elbow: raised to shrink the dead zone
W_ROLL_LIM = math.radians(180)     # J4 and J6
W_PITCH_LIM = math.radians(140)    # J5: 120 was too small - see module docstring

# Closest the elbow can fold. 0.096 m at a 145 deg elbow limit, versus 0.174 m
# at 115 deg - the dead sphere in front of each shoulder is roughly halved.
D_MIN = math.sqrt(2 * L1 * L1 * (1 - math.cos(math.pi - PITCH3_LIM)))

DOWN = -math.pi / 2


class IKError(Exception):
    pass


# ---------------------------------------------------------------- 3x3 helpers
def mat_mul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)]
            for i in range(3)]


def mat_vec(A, v):
    return [sum(A[i][k] * v[k] for k in range(3)) for i in range(3)]


def transpose(A):
    return [[A[j][i] for j in range(3)] for i in range(3)]


def rot_x(t):
    c, s = math.cos(t), math.sin(t)
    return [[1, 0, 0], [0, c, -s], [0, s, c]]


def rot_y(t):
    c, s = math.cos(t), math.sin(t)
    return [[c, 0, s], [0, 1, 0], [-s, 0, c]]


def rot_z(t):
    c, s = math.cos(t), math.sin(t)
    return [[c, -s, 0], [s, c, 0], [0, 0, 1]]


def cross(a, b):
    return [a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0]]


def frame(approach, finger):
    """Build a tool rotation matrix from an approach axis and a finger axis.
    The finger axis is orthogonalised against the approach axis."""
    ax = _unit(approach)
    fy = [finger[i] - sum(finger[k] * ax[k] for k in range(3)) * ax[i]
          for i in range(3)]
    fy = _unit(fy)
    return [[ax[i], fy[i], cross(ax, fy)[i]] for i in range(3)]


def _unit(v):
    n = math.sqrt(sum(c * c for c in v))
    if n < 1e-12:
        raise IKError('degenerate axis')
    return [c / n for c in v]


def tool_down_fingers_along(axis_angle):
    """Hand pointing straight down, fingers closing across a horizontal object
    whose long axis lies at `axis_angle`. The finger axis is perpendicular to
    the object axis, which is what makes the gripper straddle it."""
    perp = [-math.sin(axis_angle), math.cos(axis_angle), 0.0]
    return frame([0.0, 0.0, -1.0], perp)


# ---------------------------------------------------------------- kinematics
def shoulder(side):
    """side: +1 left arm, -1 right arm."""
    return (SHOULDER_X, side * SHOULDER_Y, SHOULDER_Z)


def solve(p, R, side, prefer_elbow_up=True):
    """Inverse kinematics.

    p: grasp point (x, y, z) in base_link
    R: desired TOOL rotation matrix (columns: approach, finger, third)
    Returns [q1..q6]. Raises IKError if impossible within the joint limits.
    """
    S = shoulder(side)
    approach = [R[0][0], R[1][0], R[2][0]]
    W = [p[i] - LG * approach[i] for i in range(3)]      # wrist centre

    dx, dy = W[0] - S[0], W[1] - S[1]
    q1 = math.atan2(dy, dx)
    if abs(q1) > YAW_LIM:
        raise IKError(f'yaw {math.degrees(q1):.0f} deg beyond limit')

    r = math.hypot(dx, dy)
    dz = W[2] - S[2]
    d = math.hypot(r, dz)
    if d > L1 + L2 - 1e-9:
        raise IKError(f'wrist centre {d:.3f} m beyond reach {L1 + L2:.3f}')
    if d < D_MIN:
        raise IKError(f'wrist centre {d:.3f} m inside the elbow dead zone '
                      f'{D_MIN:.3f}')

    gamma = math.atan2(dz, r)
    ca = max(-1.0, min(1.0, (L1 * L1 + d * d - L2 * L2) / (2 * L1 * d)))
    cb = max(-1.0, min(1.0, (L1 * L1 + L2 * L2 - d * d) / (2 * L1 * L2)))
    alpha, beta = math.acos(ca), math.acos(cb)

    signs = (+1, -1) if prefer_elbow_up else (-1, +1)
    last = 'no solution'
    for sgn in signs:
        e2 = gamma + sgn * alpha
        e3 = e2 - sgn * (math.pi - beta)
        q2, q3 = -e2, e2 - e3
        if abs(q2) > PITCH2_LIM or abs(q3) > PITCH3_LIM:
            last = 'shoulder/elbow limit'
            continue

        # orientation of the forearm frame at the wrist centre
        xa = mat_vec(rot_z(q1), [math.cos(e3), 0.0, math.sin(e3)])
        ya = mat_vec(rot_z(q1), [0.0, 1.0, 0.0])
        Ra = [[xa[i], ya[i], cross(xa, ya)[i]] for i in range(3)]

        Rw = mat_mul(transpose(Ra), R)          # residual wrist rotation
        q5 = math.acos(max(-1.0, min(1.0, Rw[0][0])))     # X-Y-X extraction
        if abs(math.sin(q5)) < 1e-6:
            cands = [(0.0, q5, math.atan2(Rw[2][1], Rw[1][1]))]
        else:
            q6 = math.atan2(Rw[0][1], Rw[0][2])
            q4 = math.atan2(Rw[1][0], -Rw[2][0])
            cands = [(q4, q5, q6),
                     (q4 + math.pi, -q5, q6 + math.pi)]    # equivalent branch
        for c in cands:
            a4, a5, a6 = [math.remainder(v, 2 * math.pi) for v in c]
            if (abs(a4) <= W_ROLL_LIM and abs(a5) <= W_PITCH_LIM
                    and abs(a6) <= W_ROLL_LIM):
                return [q1, q2, q3, a4, a5, a6]
        last = f'wrist limit (pitch needs {math.degrees(q5):.0f} deg)'
    raise IKError(f'{last} at ({p[0]:.3f},{p[1]:.3f},{p[2]:.3f}) side {side}')


def fk(q, side):
    """Forward kinematics. Returns (grasp point, tool rotation)."""
    q1, q2, q3, q4, q5, q6 = q
    S = shoulder(side)
    e2 = -q2
    e3 = -(q2 + q3)
    r = L1 * math.cos(e2) + L2 * math.cos(e3)
    dz = L1 * math.sin(e2) + L2 * math.sin(e3)
    W = [S[0] + r * math.cos(q1), S[1] + r * math.sin(q1), S[2] + dz]

    xa = mat_vec(rot_z(q1), [math.cos(e3), 0.0, math.sin(e3)])
    ya = mat_vec(rot_z(q1), [0.0, 1.0, 0.0])
    Ra = [[xa[i], ya[i], cross(xa, ya)[i]] for i in range(3)]
    R = mat_mul(Ra, mat_mul(rot_x(q4), mat_mul(rot_y(q5), rot_x(q6))))
    approach = [R[0][0], R[1][0], R[2][0]]
    p = [W[i] + LG * approach[i] for i in range(3)]
    return p, R


def reachable(p, R, side):
    try:
        solve(p, R, side)
        return True
    except IKError:
        return False
