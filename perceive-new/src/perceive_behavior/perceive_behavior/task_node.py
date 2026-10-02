"""SECTION C - the integrated fixed-base system: sense, decide, act, verify.

This is sections A and B combined, with perception replacing the config file that
previously told the robot where things were.

Per object:
    face its rough bearing -> SENSE its pose from the workspace camera
    -> decide:  already upright ->  pick,        place on the shelf
                lying           ->  pick, FLIP,  place on the shelf
    -> face the shelf slot -> place -> retreat

What is NEW here versus A and B:
  * the object's position and axis angle are MEASURED, not configured
  * the robot DECIDES which motion to run from what it sees
  * objects may lie at any angle within the graspable window
  * an object whose axis points radially is correctly REPORTED as ungraspable
    rather than attempted: rotating a fixed base cannot change the angle between
    an object's axis and the radial direction, so that case needs the base to
    translate, which is section D

What is deliberately still absent: any base translation. The base only rotates.

Load-bearing orderings, unchanged from A and B because they were paid for in
debugging:
  1. the weld is created BEFORE the fingers close - a weld freezes whatever
     relative pose exists when made, so closing first nudges the object and the
     error is locked in;
  2. fingers close to a CLEARANCE, not into contact - the weld holds the object
     and pressing into a body welded to the same palm makes the solver fight
     itself.
"""
import json
import math
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Float64MultiArray, String
from trajectory_msgs.msg import JointTrajectory

from . import arm_commander as ac
from . import choreography as ch
from . import ik

ALL_JOINTS = ac.LEFT_JOINTS + ac.RIGHT_JOINTS + ac.FINGER_JOINTS


def norm_ang(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


class TaskNode(Node):

    def __init__(self):
        super().__init__('task_node',
                         automatically_declare_parameters_from_overrides=True)

        def p(name, default):
            try:
                v = self.get_parameter(name).value
                return default if v is None else v
            except Exception:  # noqa: BLE001
                return default

        self.pick_reach = float(p('pick_reach', 0.28))
        self.place_reach = float(p('place_reach', 0.28))
        self.pedestal_top = float(p('pedestal_top', 0.10))
        self.open_pos = float(p('open_pos', 0.065))
        self.rot_speed = float(p('rotate_speed', 0.45))
        self.tol = float(p('settle_tol', 0.08))
        self.dt_free = float(p('dt_grasp', 2.0))
        # WAS NEVER ASSIGNED, though the grasp phases read it. Fourth instance
        # of E22's class: a value used but never set, invisible to the offline
        # suite because it never executes this node.
        self.dt_grasp = float(p('dt_grasp', 2.0))
        self.dt_load = float(p('dt_load', 2.5))
        self.order = list(p('order', ['bottle', 'can', 'box']))

        self.obj = {}
        for n in self.order:
            self.obj[n] = {
                'look_azimuth': math.radians(
                    float(p(f'{n}.look_azimuth', 0.0))),
                'place_azimuth': math.radians(
                    float(p(f'{n}.place_azimuth', 180.0))),
                'lying_cz': float(p(f'{n}.lying_cz', 0.045)),
                'upright_cz': float(p(f'{n}.upright_cz', 0.10)),
                's': float(p(f'{n}.s', 0.06)),
                'close': float(p(f'{n}.close', 0.04)),
            }

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.left_pub = self.create_publisher(
            JointTrajectory, '/left_arm_controller/joint_trajectory', 10)
        self.right_pub = self.create_publisher(
            JointTrajectory, '/right_arm_controller/joint_trajectory', 10)
        self.grip_pub = self.create_publisher(
            Float64MultiArray, '/gripper_controller/commands', 10)
        self.verify_pub = self.create_publisher(Empty, '/verify/run', 10)
        self.attach_pub, self.detach_pub = {}, {}
        for n in self.order:
            self.attach_pub[n] = self.create_publisher(
                Empty, f'/grasp/{n}/attach', 10)
            self.detach_pub[n] = self.create_publisher(
                Empty, f'/grasp/{n}/detach', 10)

        self.targets, self.t_stamp = {}, 0.0
        self.odom, self.joints, self.grasp_state = None, {}, {}
        self.create_subscription(String, '/targets', self._on_targets, 10)
        self.create_subscription(Odometry, '/odom', self._on_odom, 20)
        self.create_subscription(JointState, '/joint_states', self._on_js, 20)
        for n in self.order:
            self.create_subscription(
                String, f'/grasp/{n}/state',
                lambda m, k=n: self.grasp_state.__setitem__(
                    k, m.data.strip().lower()), 10)

        if bool(p('autostart', True)):
            threading.Thread(target=self._safe_run, daemon=True).start()
        else:
            self.get_logger().info('autostart=false: task idle')

    # ------------- callbacks -------------
    def _on_targets(self, msg):
        try:
            self.targets = json.loads(msg.data)
            self.t_stamp = time.time()
        except json.JSONDecodeError:
            pass

    def _on_odom(self, msg):
        q = msg.pose.pose.orientation
        self.odom = (msg.pose.pose.position.x, msg.pose.pose.position.y,
                     math.atan2(2 * (q.w * q.z + q.x * q.y),
                                1 - 2 * (q.y * q.y + q.z * q.z)))

    def _on_js(self, msg):
        for n, v in zip(msg.name, msg.position):
            self.joints[n] = v

    # ------------- primitives -------------
    def log(self, s):
        self.get_logger().info(s)

    def sense(self, name, tries=20):
        """Read a FRESH measurement of one object. Returns the target dict or
        None. Stale data is refused - acting on a stale pose is how a robot
        grasps where an object used to be."""
        for _ in range(tries):
            if time.time() - self.t_stamp < 0.6:
                d = self.targets.get(name)
                if d and d.get('found'):
                    return d
            time.sleep(0.1)
        return None

    def grippers_side(self, side, val, settle=0.8):
        """Command ONE hand's fingers, holding the other where it is.

        The two hands no longer release together: after a flip the lower hand lets go
        and withdraws while the upper hand is still carrying the object.
        """
        cur = [self.joints.get(j, self.open_pos) for j in ac.FINGER_JOINTS]
        for i in ((0, 1) if side == 'left' else (2, 3)):
            cur[i] = float(val)
        self.grip_pub.publish(Float64MultiArray(data=[float(v) for v in cur]))
        time.sleep(settle)

    def grippers(self, val, settle=1.0):
        self.grip_pub.publish(Float64MultiArray(data=[float(val)] * 4))
        time.sleep(settle)

    def set_grasp(self, name, attach, tries=6):
        pub = self.attach_pub[name] if attach else self.detach_pub[name]
        want = 'attached' if attach else 'detached'
        for _ in range(tries):
            pub.publish(Empty())
            t0 = time.time()
            while time.time() - t0 < 0.6:
                if self.grasp_state.get(name) == want:
                    return True
                time.sleep(0.05)
        self.log(f'WARN [{name}] grasp "{want}" not confirmed')
        return False

    def send_pair(self, tl, tr, extra_wait=5.0):
        self.left_pub.publish(tl)
        self.right_pub.publish(tr)
        target = {}
        target.update(ac.final_positions(tl))
        target.update(ac.final_positions(tr))
        deadline = time.time() + max(ac.total_time(tl),
                                     ac.total_time(tr)) + extra_wait
        while time.time() < deadline:
            if all(abs(self.joints.get(j, 99.0) - v) < self.tol
                   for j, v in target.items()):
                return True
            time.sleep(0.05)
        errs = sorted(((abs(self.joints.get(j, 99.0) - v), j)
                       for j, v in target.items()), reverse=True)
        self.log('WARN arms did not converge - '
                 + ', '.join(f'{j} off {e:.3f}' for e, j in errs[:3]))
        return False

    def move(self, pairs, dt):
        return self.send_pair(*ac.pair_trajs(pairs, dt, t0=1.5))

    def travel_pose(self):
        return self.send_pair(
            ac.joint_traj(ac.LEFT_JOINTS, [ch.TRAVEL_LEFT], 2.0, t0=2.0),
            ac.joint_traj(ac.RIGHT_JOINTS, [ch.TRAVEL_RIGHT], 2.0, t0=2.0))

    def face(self, azimuth, tol=0.005):
        while self.odom is None:
            time.sleep(0.1)
        while True:
            err = norm_ang(azimuth - self.odom[2])
            if abs(err) < tol:
                break
            t = Twist()
            t.angular.z = max(-self.rot_speed, min(self.rot_speed, 1.5 * err))
            # Graded floor: a flat 0.10 rad/s cannot settle inside 0.005 rad, it
            # hunts. Creep for the last fraction of a degree.
            floor = 0.10 if abs(err) > 0.05 else 0.035
            if abs(t.angular.z) < floor:
                t.angular.z = floor if err > 0 else -floor
            self.cmd_pub.publish(t)
            time.sleep(0.02)
        self.cmd_pub.publish(Twist())
        time.sleep(0.4)

    # ------------- one sense-decide-act cycle -------------
    def cycle(self, name):
        o = self.obj[name]
        s = o['s']

        self.log(f'[{name}] 1/7 turning to look')
        self.travel_pose()
        self.face(o['look_azimuth'])

        self.log(f'[{name}] 2/7 sensing')
        d = self.sense(name)
        if d is None:
            self.log(f'[{name}] NOT SEEN by the workspace camera; skipping')
            return 'not_seen'
        px, py, axis = d['x'], d['y'], d['axis']
        upright = bool(d['upright'])
        self.log(f'[{name}]   measured at ({px:+.3f}, {py:+.3f}), axis '
                 f'{math.degrees(axis):+.0f} deg, '
                 f'{"UPRIGHT" if upright else "LYING"} '
                 f'(extent {d["measured_len"]:.3f} m vs model '
                 f'{d["model_len"]:.3f}/{d["model_width"]:.3f})')

        ok, dev = ch.graspable_axis(px, py, axis)
        if not ok:
            self.log(f'[{name}] AXIS {math.degrees(dev):+.0f} deg FROM '
                     'TANGENTIAL - not graspable with two hands from a fixed '
                     'base. Rotating the base cannot change this angle; it '
                     'needs the base to move sideways (section D). Skipping.')
            return 'bad_axis'

        pick_xy = (px, py)
        if upright:
            # An upright object's two ends are its top and bottom, and the bottom is
            # on the floor - no hand can get under it. One hand grips it near the
            # top, coming in SIDEWAYS, which lands in exactly the pose the left hand
            # holds after a flip. So everything after this is shared.
            self.log(f'[{name}] 3/7 already UPRIGHT - left hand closes on its top')
            self.grippers(self.open_pos, settle=0.8)
            if not self.move(ch.approach_upright(pick_xy, o['upright_cz'], s),
                             self.dt_free):
                self.log(f'[{name}] approach did not converge; continuing')
        else:
            self.log(f'[{name}] 3/7 LYING - both hands descend onto its two ends')
            self.grippers(self.open_pos, settle=0.8)
            if not self.move(ch.approach_lying(pick_xy, o['lying_cz'], axis, s),
                             self.dt_free):
                self.log(f'[{name}] descend did not converge; continuing')

        # Close onto the object FIRST, then weld. Welding first left an 8 mm air gap
        # and a grasp that only looked like one - see section A's task node.
        self.log(f'[{name}] 4/7 close the fingers onto it, then weld')
        self.grippers(o['close'], settle=1.0)
        if not self.set_grasp(name, True):
            self.log(f'[{name}] ABORT: grasp not confirmed')
            self.grippers(self.open_pos, settle=0.5)
            self.travel_pose()
            return 'no_grasp'

        if upright:
            self.log(f'[{name}] 5/7 no flip needed')
            held_z = o['upright_cz']
        else:
            self.move(ch.lift_lying(pick_xy, o['lying_cz'], axis, s),
                      self.dt_load)
            self.log(f'[{name}] 5/7 COLLABORATIVE FLIP - both hands rotate it '
                     '90 deg to upright')
            if not self.move(ch.flip_waypoints(pick_xy, axis, s), self.dt_load):
                self.log(f'[{name}] WARNING: flip did not fully converge')
            # The lower hand is now between the object and the floor. It must let go
            # and get clear before anything is carried or set down.
            self.log(f'[{name}]   lower hand opens and withdraws')
            self.grippers_side('right', self.open_pos, settle=0.6)
            self.move(ch.clear_lower_hand(pick_xy, axis, s), self.dt_grasp)
            self.move(ch.stow_lower_hand(pick_xy, axis, s), self.dt_grasp)
            held_z = ch.FLIP_Z

        self.log(f'[{name}] 6/7 carrying in, turning to the slot, placing')
        self.move(ch.carry_waypoints(pick_xy, held_z, s), self.dt_load)
        self.face(o['place_azimuth'])
        self.move(ch.place_waypoints((self.place_reach, 0.0), o['upright_cz'],
                                     s, self.pedestal_top), self.dt_load)

        self.log(f'[{name}] 7/7 release and retreat')
        self.set_grasp(name, False)
        self.grippers(self.open_pos, settle=0.8)
        self.move(ch.retreat_waypoints((self.place_reach, 0.0), o['upright_cz'],
                                       s, self.pedestal_top), self.dt_free)
        self.travel_pose()
        return 'ok'

    # ------------- top level -------------
    def _safe_run(self):
        try:
            self.run()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'task aborted: {exc!r}')
            self.cmd_pub.publish(Twist())

    def run(self):
        self.log('waiting for simulation interfaces...')
        while self.odom is None:
            time.sleep(0.1)
        while not all(j in self.joints for j in ALL_JOINTS):
            time.sleep(0.2)
        self.log(f'all {len(ALL_JOINTS)} joints reporting; controllers ready')
        time.sleep(2.0)

        for n in self.order:
            self.set_grasp(n, False)
        self.grippers(self.open_pos, settle=0.5)
        self.travel_pose()

        results = {}
        for n in self.order:
            try:
                results[n] = self.cycle(n)
            except ik.IKError as exc:
                self.log(f'[{n}] IK failure: {exc}')
                results[n] = 'ik_error'
            except Exception as exc:  # noqa: BLE001
                self.log(f'[{n}] FAILED: {exc!r}')
                results[n] = 'error'
            finally:
                self.cmd_pub.publish(Twist())

        self.log('TASK COMPLETE: '
                 + ', '.join(f'{k}={v}' for k, v in results.items()))
        time.sleep(2.0)
        self.verify_pub.publish(Empty())


def main(args=None):
    rclpy.init(args=args)
    node = TaskNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
