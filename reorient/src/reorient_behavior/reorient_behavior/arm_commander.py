"""Turn (position, rotation) waypoint pairs into JointTrajectory messages.

WHY VELOCITIES ARE SET HERE
---------------------------
``joint_trajectory_controller`` chooses its interpolation from what a point
carries. Positions only, and it interpolates **linearly** between waypoints: speed
is constant within a segment and changes instantaneously at every waypoint, then
drops to zero at the end. That is a velocity step at every point, and a whole
trajectory's worth of them is the jerking seen at pickup and while placing.

Give each point a velocity as well and the controller fits a **cubic spline**,
which is continuous in velocity through the interior and comes to rest smoothly at
the ends. So every trajectory here carries:

  * zero velocity at the first and last point (start and finish at rest), and
  * a central-difference estimate in between.

The estimate is deliberately simple. It is exact for a constant-speed straight leg,
which is what most of these paths are, and any small mismatch is absorbed by the
controller's own tracking rather than fed forward as a discontinuity.
"""
from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from . import ik

LEFT_JOINTS = ['left_j%d' % i for i in range(1, 7)]
RIGHT_JOINTS = ['right_j%d' % i for i in range(1, 7)]
FINGER_JOINTS = ['left_finger_l_joint', 'left_finger_r_joint',
                 'right_finger_l_joint', 'right_finger_r_joint']


def _duration(t):
    sec = int(t)
    return Duration(sec=sec, nanosec=int((t - sec) * 1e9))


def _velocities(q_list, dt):
    """Central-difference joint velocities, zero at both ends.

    Zero endpoints matter: a trajectory that ends with non-zero velocity leaves the
    controller ramping into whatever comes next, which is how a smooth-looking path
    still produces a lurch at a phase boundary.
    """
    n = len(q_list)
    if n == 1:
        return [[0.0] * len(q_list[0])]
    out = []
    for i, q in enumerate(q_list):
        if i == 0 or i == n - 1:
            out.append([0.0] * len(q))
        else:
            prev, nxt = q_list[i - 1], q_list[i + 1]
            out.append([(nxt[k] - prev[k]) / (2.0 * dt) for k in range(len(q))])
    return out


def joint_traj(names, q_list, dt, t0=1.0, with_velocities=True):
    """Build a JointTrajectory, splining through the waypoints by default."""
    msg = JointTrajectory()
    msg.joint_names = list(names)
    vels = _velocities(q_list, dt) if with_velocities else None
    t = t0
    for i, q in enumerate(q_list):
        pt = JointTrajectoryPoint()
        pt.positions = [float(v) for v in q]
        if vels is not None:
            pt.velocities = [float(v) for v in vels[i]]
        pt.time_from_start = _duration(t)
        msg.points.append(pt)
        t += dt
    return msg


def pair_trajs(waypoint_pairs, dt, t0=1.0):
    """waypoint_pairs: [((p_left, R_left), (p_right, R_right)), ...]

    Solves both arms and returns time-matched trajectories. Raises ik.IKError if
    ANY waypoint is unreachable, so a partially valid motion is never sent - a
    half-executed flip would drop the object.
    """
    ql = [ik.solve(p, R, +1) for (p, R), _ in waypoint_pairs]
    qr = [ik.solve(p, R, -1) for _, (p, R) in waypoint_pairs]
    return (joint_traj(LEFT_JOINTS, ql, dt, t0),
            joint_traj(RIGHT_JOINTS, qr, dt, t0))


def solve_pairs(waypoint_pairs):
    """Just the joint solutions, for offline checking without building messages."""
    return ([ik.solve(p, R, +1) for (p, R), _ in waypoint_pairs],
            [ik.solve(p, R, -1) for _, (p, R) in waypoint_pairs])


def final_positions(traj):
    return dict(zip(traj.joint_names, traj.points[-1].positions))


def total_time(traj):
    tf = traj.points[-1].time_from_start
    return tf.sec + tf.nanosec * 1e-9

def hold(joints, current, dt=0.25):
    """A one-point trajectory commanding the joints to stay exactly where they are.

    Used by the protective stop. Simply ceasing to publish does NOT stop the arm - the
    controller keeps driving toward the last goal it was given, which is the goal that
    was pressing on something. This replaces that goal with the present position, so the
    arm holds instead of continuing to push.
    """
    return joint_traj(joints, [[float(current.get(j, 0.0)) for j in joints]],
                      dt, t0=0.0)
