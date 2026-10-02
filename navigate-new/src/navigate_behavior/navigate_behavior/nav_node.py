"""SECTION D - navigation only. The arms never leave the travel pose.

Scope, deliberately narrow so a failure can only be mobility:
  * NO manipulation. Both arms stay folded the whole run.
  * the goal is to PARK correctly: for each object, reach a base pose from which
    section C's grasp would succeed, then dock at the shelf.
  * success is measured from the base pose alone, so a test cycle is seconds
    rather than the ten minutes a full manipulation run costs.

THE GOAL IS INHERITED, NOT INVENTED
-----------------------------------
Section C established exactly what a graspable pose is: object 0.24-0.28 m ahead,
within 40 mm of the centreline, axis within 35 deg of tangential. approach_geometry
turns that into a base pose, and its offline test proves reaching that pose implies
the object is graspable. The parking accuracy needed is +/-22 mm forward,
+/-40 mm lateral, +/-9 deg heading - measured, not guessed.

WHY THE FINAL APPROACH IS SENSOR-CLOSED
---------------------------------------
Driving on odometry alone is what wrecked the previous build: wheel slip put the
robot a metre from where it believed it was, and it then placed objects on open
floor with complete confidence. So this node drives COARSELY on odometry and then
CORRECTS from a fresh measurement at the destination:

    mast camera at range     -> position only, enough to drive toward
    drive to a nominal standoff (odometry, drift-tolerant)
    workspace camera close in -> precise position AND axis
    reposition along the approach arc, re-measure, repeat

Odometry error therefore never enters the final pose. The same discipline applies
at the shelf, where the LiDAR board detector closes the loop.
"""
import json
import math
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import Empty, String
from trajectory_msgs.msg import JointTrajectory

from . import approach_geometry as ag
from . import arm_commander as ac
from . import board_detect as bd
from . import choreography as ch


def norm_pi(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


class NavNode(Node):

    def __init__(self):
        super().__init__('nav_node',
                         automatically_declare_parameters_from_overrides=True)

        def p(name, default):
            try:
                v = self.get_parameter(name).value
                return default if v is None else v
            except Exception:  # noqa: BLE001
                return default

        self.v_lin = float(p('v_lin', 0.18))
        self.w_rot = float(p('w_rot', 0.45))
        self.standoff = float(p('standoff', ag.STANDOFF))
        self.shelf_standoff = float(p('shelf_standoff', 0.30))
        self.shelf_xy = [float(v) for v in p('shelf_xy', [-1.6, 0.0])]
        self.shelf_face = math.radians(float(p('shelf_face_deg', 0.0)))
        self.bumper_clear = float(p('bumper_clear', 0.12))
        self.order = list(p('order', ['bottle', 'bowl', 'box']))
        self.walls = [(1, 0, float(p('room_half', 2.0))),
                      (-1, 0, float(p('room_half', 2.0))),
                      (0, 1, float(p('room_half', 2.0))),
                      (0, -1, float(p('room_half', 2.0)))]

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.left_pub = self.create_publisher(
            JointTrajectory, '/left_arm_controller/joint_trajectory', 10)
        self.right_pub = self.create_publisher(
            JointTrajectory, '/right_arm_controller/joint_trajectory', 10)
        self.report_pub = self.create_publisher(String, '/nav/parked', 10)
        self.shelf_pub = self.create_publisher(String, '/nav/shelf', 10)
        self.verify_pub = self.create_publisher(Empty, '/verify/run', 10)

        self.odom = None
        self.joints = {}
        self.scan = None
        self.far, self.far_t = {}, 0.0
        self.near, self.near_t = {}, 0.0
        self.create_subscription(Odometry, '/odom', self._on_odom, 20)
        self.create_subscription(JointState, '/joint_states', self._on_js, 20)
        self.create_subscription(LaserScan, '/scan', self._on_scan, 5)
        self.create_subscription(String, '/targets_far', self._on_far, 10)
        self.create_subscription(String, '/targets', self._on_near, 10)

        if bool(p('autostart', True)):
            threading.Thread(target=self._safe_run, daemon=True).start()
        else:
            self.get_logger().info('autostart=false: navigation idle')

    # ------------- callbacks -------------
    def _on_odom(self, msg):
        q = msg.pose.pose.orientation
        self.odom = (msg.pose.pose.position.x, msg.pose.pose.position.y,
                     math.atan2(2 * (q.w * q.z + q.x * q.y),
                                1 - 2 * (q.y * q.y + q.z * q.z)))

    def _on_js(self, msg):
        for n, v in zip(msg.name, msg.position):
            self.joints[n] = v

    def _on_scan(self, msg):
        self.scan = msg

    def _on_far(self, msg):
        try:
            self.far, self.far_t = json.loads(msg.data), time.time()
        except json.JSONDecodeError:
            pass

    def _on_near(self, msg):
        try:
            self.near, self.near_t = json.loads(msg.data), time.time()
        except json.JSONDecodeError:
            pass

    # ------------- helpers -------------
    def log(self, s):
        self.get_logger().info(s)

    def stop(self):
        self.cmd_pub.publish(Twist())

    def front_min(self):
        """Closest return in the FORWARD sector.

        The scan spans angle_min = -pi to +pi, so index 0 is directly BEHIND the
        robot and forward is the MIDDLE index. Sampling the ends - as an earlier
        version did - watched the rear, and the collision guard never fired.
        """
        s = self.scan
        if s is None:
            return 99.0
        n = len(s.ranges)
        k = max(1, n // 24)
        mid = n // 2
        vals = [r for r in s.ranges[mid - k:mid + k + 1]
                if s.range_min < r < s.range_max]
        return min(vals) if vals else 99.0

    def park_arms(self):
        self.left_pub.publish(
            ac.joint_traj(ac.LEFT_JOINTS, [ch.TRAVEL_LEFT], 2.0, t0=2.0))
        self.right_pub.publish(
            ac.joint_traj(ac.RIGHT_JOINTS, [ch.TRAVEL_RIGHT], 2.0, t0=2.0))
        time.sleep(4.5)

    def wait_odom(self):
        while self.odom is None:
            time.sleep(0.1)

    def rotate_to(self, heading, tol=0.02):
        self.wait_odom()
        while True:
            e = norm_pi(heading - self.odom[2])
            if abs(e) < tol:
                break
            t = Twist()
            t.angular.z = max(-self.w_rot, min(self.w_rot, 1.5 * e))
            if abs(t.angular.z) < 0.10:
                t.angular.z = 0.10 if e > 0 else -0.10
            self.cmd_pub.publish(t)
            time.sleep(0.02)
        self.stop()
        time.sleep(0.3)

    def drive(self, dist, guard=True):
        """Straight drive by odometry. Coarse by design; the pose is corrected
        from sensing afterwards."""
        self.wait_odom()
        x0, y0, _ = self.odom
        sgn = 1.0 if dist >= 0 else -1.0
        limit = self.bumper_clear + 0.2775      # LiDAR sits behind the bumper
        while True:
            x, y, _ = self.odom
            if math.hypot(x - x0, y - y0) >= abs(dist) - 0.004:
                break
            if guard and sgn > 0 and self.front_min() < limit:
                self.stop()
                self.log(f'  collision guard: obstacle at '
                         f'{self.front_min():.2f} m')
                return False
            t = Twist()
            t.linear.x = sgn * min(self.v_lin, 0.10 + abs(dist))
            self.cmd_pub.publish(t)
            time.sleep(0.03)
        self.stop()
        time.sleep(0.25)
        return True

    def goto_pose(self, gx, gy, gyaw, guard=True):
        """Turn-drive-turn. Coarse: gets us close enough to SEE the target."""
        self.wait_odom()
        x, y, _ = self.odom
        d = math.hypot(gx - x, gy - y)
        if d > 0.03:
            self.rotate_to(math.atan2(gy - y, gx - x))
            if not self.drive(d, guard=guard):
                return False
        self.rotate_to(gyaw)
        return True

    def sense(self, topic, name, timeout=4.0):
        """A FRESH reading only. Acting on stale data is how a robot drives to
        where something used to be."""
        t0 = time.time()
        while time.time() - t0 < timeout:
            store, stamp = ((self.far, self.far_t) if topic == 'far'
                            else (self.near, self.near_t))
            if time.time() - stamp < 0.6:
                d = store.get(name)
                if d and d.get('found'):
                    return d
            time.sleep(0.1)
        return None

    # ------------- the approach -------------
    def approach_object(self, name, search_headings):
        """Find the object, drive to a graspable pose, then refine from sensing.
        Returns a status string."""
        # ---- 1. find it at range with the mast camera -------------------
        seen = None
        for h in search_headings:
            self.rotate_to(h)
            time.sleep(0.6)
            seen = self.sense('far', name)
            if seen:
                break
        if seen is None:
            self.log(f'[{name}] not found by the mast camera')
            return 'not_found'
        self.wait_odom()
        bx, by, byaw = self.odom
        # far detection gives BEARING and RANGE only - position is enough to drive
        wx = bx + seen['range_base'] * math.cos(byaw + seen['bearing'])
        wy = by + seen['range_base'] * math.sin(byaw + seen['bearing'])
        self.log(f'[{name}] seen at range {seen["range_base"]:.2f} m -> '
                 f'world ~({wx:+.2f}, {wy:+.2f})')

        # ---- 2. coarse drive to a nominal standoff ----------------------
        # We do not know the axis yet, so aim straight at it and stop short.
        head = math.atan2(wy - by, wx - bx)
        stage_x = wx - 0.45 * math.cos(head)
        stage_y = wy - 0.45 * math.sin(head)
        if not self.goto_pose(stage_x, stage_y, head):
            return 'blocked'

        # ---- 3. refine from the workspace camera ------------------------
        for attempt in range(4):
            d = self.sense('near', name)
            if d is None:
                # not in the close camera's view yet - creep in a little
                if not self.drive(0.10):
                    return 'blocked'
                continue
            self.wait_odom()
            bx, by, byaw = self.odom
            ox = bx + d['x'] * math.cos(byaw) - d['y'] * math.sin(byaw)
            oy = by + d['x'] * math.sin(byaw) + d['y'] * math.cos(byaw)
            world_axis = norm_pi(d['axis'] + byaw)

            ok, m = ag.evaluate((bx, by, byaw), (ox, oy), world_axis)
            self.log(f'[{name}] attempt {attempt}: standoff {m["forward"]:.3f} '
                     f'lateral {m["lateral"]:+.3f} axis dev '
                     f'{m["axis_dev_deg"]:+.0f} deg -> '
                     f'{"GRASPABLE" if ok else "not yet"}')
            if ok:
                self.report(name, (bx, by, byaw), (ox, oy), world_axis, m)
                return 'parked'

            goal, why = ag.best_goal((ox, oy), world_axis, (bx, by),
                                     walls=self.walls, standoff=self.standoff)
            if goal is None:
                self.log(f'[{name}] {why}')
                return 'no_approach'
            if not self.goto_pose(*goal):
                return 'blocked'
        self.log(f'[{name}] could not refine into the grasp window')
        return 'not_refined'

    def report(self, name, base, obj, axis, m):
        self.report_pub.publish(String(data=json.dumps({
            'object': name, 'base': list(base), 'obj': list(obj),
            'axis': axis, 'measured': m})))

    # ------------- shelf -------------
    def dock_shelf(self, label='shelf'):
        """Drive to the shelf, then close the loop on the LiDAR board.

        Called once after EVERY object, not once per run. The historical failure
        was the robot believing it had reached the shelf while standing a metre
        away, and believing it differently for each object - so what matters is
        not one successful dock but the SPREAD across repeats. Reporting each one
        lets the verification measure that spread.

        Note the placement slots are separated by ROTATING in place (section C
        turns to 160/180/200 deg), not by parking somewhere different. So the
        docked pose should be identical every time; repeatability is the only
        property this has to deliver.
        """
        goal = ag.shelf_goal(self.shelf_xy, self.shelf_face,
                             self.shelf_standoff)
        self.log(f'shelf: driving to ({goal[0]:+.2f}, {goal[1]:+.2f})')
        self.goto_pose(*goal)
        for attempt in range(3):
            hit, rejects = (None, [])
            if self.scan is not None:
                hit, rejects = bd.find_board(
                    self.scan.ranges, self.scan.angle_min,
                    self.scan.angle_increment, self.scan.range_min,
                    self.scan.range_max, max_range=2.5, half_fov=1.0)
            if hit is None:
                self.log('shelf: board not seen' + (
                    '; rejected: ' + '; '.join(rejects[:3]) if rejects else ''))
                self.rotate_to(norm_pi(self.odom[2] + math.radians(20)))
                continue
            bearing, rng = hit
            self.log(f'shelf: board at {rng:.3f} m, bearing '
                     f'{math.degrees(bearing):+.0f} deg')
            if abs(bearing) > 0.05:
                self.rotate_to(norm_pi(self.odom[2] + bearing))
                continue
            err = rng - self.shelf_standoff
            if abs(err) < 0.02:
                self.wait_odom()
                self.log(f'shelf: DOCKED on the sensed board (attempt '
                         f'{attempt}), board {rng:.3f} m')
                self.shelf_pub.publish(String(data=json.dumps({
                    'label': label, 'base': list(self.odom),
                    'board_range': rng, 'board_bearing': bearing})))
                return True
            if not self.drive(err, guard=False):
                return False
        self.log('shelf: docking failed')
        self.shelf_pub.publish(String(data=json.dumps({
            'label': label, 'base': list(self.odom) if self.odom else None,
            'board_range': None, 'board_bearing': None})))
        return False

    # ------------- top level -------------
    def _safe_run(self):
        try:
            self.run()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'navigation aborted: {exc!r}')
            self.stop()

    def run(self):
        self.log('waiting for interfaces...')
        self.wait_odom()
        while not self.joints:
            time.sleep(0.2)
        time.sleep(2.0)
        self.log('arms parked in the travel pose - they do not move again')
        self.park_arms()

        results = {}
        headings = [0.0, math.radians(60), math.radians(-60),
                    math.radians(120), math.radians(-120), math.pi]
        for name in self.order:
            try:
                results[name] = self.approach_object(name, headings)
            except Exception as exc:  # noqa: BLE001
                self.log(f'[{name}] FAILED: {exc!r}')
                results[name] = 'error'
            finally:
                self.stop()
            # return to the shelf after EVERY object: three docks per run, so
            # repeatability is measurable rather than assumed
            try:
                ok = self.dock_shelf(label=f'after_{name}')
                results[f'shelf_after_{name}'] = 'docked' if ok else 'failed'
            except Exception as exc:  # noqa: BLE001
                self.log(f'shelf dock after {name} FAILED: {exc!r}')
                results[f'shelf_after_{name}'] = 'error'
            finally:
                self.stop()
        self.stop()
        self.log('NAVIGATION COMPLETE: '
                 + ', '.join(f'{k}={v}' for k, v in results.items()))
        time.sleep(1.5)
        self.verify_pub.publish(Empty())


def main(args=None):
    rclpy.init(args=args)
    node = NavNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
