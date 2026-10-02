"""Machine-checkable success criterion for section D - no arm ever moves.

Section D succeeds when the robot PARKS correctly. For each object the node takes
the base pose the robot reported reaching, together with the object's true pose
from Gazebo, and applies the exact grasp requirement inherited from section C:

    standoff 0.24-0.28 m,  lateral offset <= 40 mm,  axis within 35 deg of
    tangential

Because it needs no manipulation, a test cycle is seconds. And because the
criterion is the same one section C's grasp depends on, a PASS here means the
grasp really would work - that link is proven offline in test_approach.py.

The reported pose is compared against GROUND TRUTH, so odometry drift shows up as
a failure rather than hiding inside the robot's own estimate. That is the whole
point: the previous build reported arriving at the shelf while standing a metre
away.
"""
import json
import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty, String
from tf2_msgs.msg import TFMessage

from . import approach_geometry as ag


def long_axis(x, y, z, w):
    """World direction of an object's long axis (models are authored with it
    along their local Z)."""
    return (2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y))


class VerifyNode(Node):

    def __init__(self):
        super().__init__('verify_node',
                         automatically_declare_parameters_from_overrides=True)

        def p(name, default):
            try:
                v = self.get_parameter(name).value
                return default if v is None else v
            except Exception:  # noqa: BLE001
                return default

        self.names = list(p('objects', ['bottle', 'bowl', 'box']))
        self.shelf_xy = [float(v) for v in p('shelf_xy', [-1.60, 0.0])]
        self.shelf_face = math.radians(float(p('shelf_face_deg', 0.0)))
        self.shelf_standoff = float(p('shelf_standoff', 0.30))
        self.shelf_spread_tol = float(p('shelf_spread_tol', 0.05))
        self.truth = {}          # object -> (x, y, axis_angle)
        self.reported = {}       # object -> the pose the robot said it reached
        self.shelf_docks = []    # one entry per dock attempt

        self.create_subscription(TFMessage, '/model_poses', self._on_poses, 20)
        self.create_subscription(String, '/nav/parked', self._on_parked, 10)
        self.create_subscription(String, '/nav/shelf', self._on_shelf, 10)
        self.create_subscription(Empty, '/verify/run',
                                 lambda m: self.report(), 10)
        self.get_logger().info('navigation verification armed for: '
                               + ', '.join(self.names))

    def _on_poses(self, msg):
        for tr in msg.transforms:
            f = tr.child_frame_id
            t, r = tr.transform.translation, tr.transform.rotation
            for n in self.names:
                if f == n or f.startswith(n + '/'):
                    ax, ay, _ = long_axis(r.x, r.y, r.z, r.w)
                    self.truth[n] = (t.x, t.y, math.atan2(ay, ax))

    def _on_parked(self, msg):
        try:
            d = json.loads(msg.data)
            self.reported[d['object']] = d
        except (json.JSONDecodeError, KeyError):
            pass

    def _on_shelf(self, msg):
        try:
            self.shelf_docks.append(json.loads(msg.data))
        except json.JSONDecodeError:
            pass

    def report_shelf(self):
        """The historical failure: the robot believed it had reached the shelf
        while standing a metre away, and believed it DIFFERENTLY for each object.
        So what matters is not one dock but the SPREAD across repeats - the slots
        are separated by rotating in place, so the docked pose should be
        identical every time."""
        log = self.get_logger().info
        ideal = ag.shelf_goal(self.shelf_xy, self.shelf_face,
                             self.shelf_standoff)
        log('-' * 78)
        log('SHELF DOCK REPEATABILITY  (ideal pose %.3f, %.3f, yaw %.2f)'
            % ideal)
        good = [d for d in self.shelf_docks if d.get('board_range')]
        if not good:
            log('  no successful docks recorded')
            return 0, 0
        for d in self.shelf_docks:
            if not d.get('board_range'):
                log(f'  {d["label"]:<16} FAILED to dock')
                continue
            bx, by, byaw = d['base']
            err = math.hypot(bx - ideal[0], by - ideal[1])
            log(f'  {d["label"]:<16} at ({bx:+.3f}, {by:+.3f}, yaw {byaw:+.2f})'
                f'  board {d["board_range"]:.3f} m  '
                f'bearing {math.degrees(d["board_bearing"]):+.1f} deg  '
                f'| {err:.3f} m from ideal')
        xs = [d['base'][0] for d in good]
        ys = [d['base'][1] for d in good]
        spread = max(math.hypot(a - b, c - e)
                     for a, c in zip(xs, ys) for b, e in zip(xs, ys))
        ok = spread <= self.shelf_spread_tol
        log(f'  SPREAD across {len(good)} docks: {spread:.3f} m  '
            f'(tolerance {self.shelf_spread_tol:.2f}) -> '
            f'{"REPEATABLE" if ok else "NOT REPEATABLE"}')
        return len(good), spread

    def report(self):
        log = self.get_logger().info
        log('=' * 78)
        log('SECTION D VERIFICATION - did the base park where a grasp would work?')
        log('  window: standoff %.2f-%.2f m | lateral <= %.0f mm | axis <= %.0f deg'
            % (ag.STANDOFF_MIN, ag.STANDOFF_MAX, ag.LATERAL_TOL * 1000,
               math.degrees(ag.AXIS_TOL)))
        log('=' * 78)
        n_pass = 0
        for n in self.names:
            if n not in self.reported:
                log(f'  {n:<8} NOT ATTEMPTED or never reported parked')
                continue
            if n not in self.truth:
                log(f'  {n:<8} NO GROUND TRUTH - is /model_poses bridged?')
                continue
            base = tuple(self.reported[n]['base'])
            tx, ty, taxis = self.truth[n]
            ok, m = ag.evaluate(base, (tx, ty), taxis)
            n_pass += 1 if ok else 0
            # what the robot BELIEVED, for comparison - the gap is drift
            rm = self.reported[n].get('measured', {})
            log(f'  {n:<8} {"PASS" if ok else "FAIL"}  '
                f'true: standoff {m["forward"]:.3f} lateral {m["lateral"]:+.3f} '
                f'axis {m["axis_dev_deg"]:+5.1f} deg   '
                f'(robot believed {rm.get("forward", float("nan")):.3f} / '
                f'{rm.get("lateral", float("nan")):+.3f} / '
                f'{rm.get("axis_dev_deg", float("nan")):+.1f})')
        log('-' * 78)
        log(f'  RESULT: {n_pass}/{len(self.names)} objects approached correctly')
        self.report_shelf()
        log('=' * 78)


def main(args=None):
    rclpy.init(args=args)
    node = VerifyNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.report()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
