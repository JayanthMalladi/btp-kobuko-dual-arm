"""Turn (position, rotation) waypoint pairs into JointTrajectory messages."""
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


def joint_traj(names, q_list, dt, t0=1.0):
    msg = JointTrajectory()
    msg.joint_names = list(names)
    t = t0
    for q in q_list:
        pt = JointTrajectoryPoint()
        pt.positions = [float(v) for v in q]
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
