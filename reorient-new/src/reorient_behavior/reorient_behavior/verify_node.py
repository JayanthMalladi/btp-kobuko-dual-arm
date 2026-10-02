"""Machine-checkable success criterion for section B.

Section A asked "is the object on the shelf?" - a position question. Section B
asks "is the object UPRIGHT?" - an orientation question. So this node reads each
object's actual quaternion out of Gazebo, computes the angle between its long
axis and vertical, and prints PASS/FAIL.

It also checks the object has not been flung across the floor, since standing an
object up by throwing it would technically satisfy an orientation-only test.

Listens on /model_poses (bridged from the Gazebo pose stream) and evaluates when
the task node publishes /verify/run, and on shutdown so an interrupted run still
reports.
"""
import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Empty
from tf2_msgs.msg import TFMessage


def axis_from_quat(x, y, z, w):
    """The object's long axis in world coordinates.

    Every object model is authored with its long axis along its own local Z, so
    the world direction of that axis is the third column of the rotation matrix.
    """
    return (2 * (x * z + w * y),
            2 * (y * z - w * x),
            1 - 2 * (x * x + y * y))


def _matches(frame, name):
    """Does this TF frame belong to the model called ``name``?

    Gazebo scopes entity names, so the same model can arrive as ``bottle``,
    ``bottle::link`` or ``bottle/link`` depending on version and on whether the
    pose is a model or a link pose. Matching only the bare name silently drops all
    of them and reports "NO POSE RECEIVED", which is indistinguishable from the
    bridge being broken. Accept any of the forms instead.
    """
    return (frame == name
            or frame.startswith(name + '/')
            or frame.startswith(name + '::'))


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

        self.tilt_tol = math.radians(float(p('tilt_tol_deg', 20.0)))
        self.move_tol = float(p('move_tol', 0.10))
        self.reach = float(p('reach', 0.26))
        self.names = list(p('objects', ['bottle', 'can', 'box']))

        self.expect = {}
        for n in self.names:
            az = math.radians(float(p(f'{n}.azimuth', 0.0)))
            self.expect[n] = {
                'x': self.reach * math.cos(az),
                'y': self.reach * math.sin(az),
                'z': float(p(f'{n}.upright_cz', 0.10)),
            }

        self.seen_frames = set()
        # TWO INDEPENDENT SOURCES, merged only at report time.
        #
        #   1. /model/<name>/pose (primary) - a PosePublisher on each object model,
        #      one topic per object, published unconditionally at 20 Hz.
        #   2. pose_topic, default /world/<world>/pose/info (fallback) - the
        #      scene-broadcaster stream, bridged as a TFMessage.
        #
        # There are two because source 2 delivered ZERO messages on every run so far
        # even with a well-formed bridge spec, and the cause was not findable by
        # inspection. This node used to listen on /model_poses, which NOTHING ever
        # published: the launch file remapped the bridge output to that name and the
        # remap silently had no effect, because ros_gz_bridge names its ROS side after
        # the Gazebo topic. So every section reported "NO POSE RECEIVED" and every
        # "TASK COMPLETE: ok" was unverified.
        #
        # They are kept in separate dicts on purpose. An earlier attempt merged them
        # with a priority rule, which can freeze a stale value: once the fallback has
        # filled a slot a "do not overwrite" rule stops it updating, and if the primary
        # never arrives the reported pose is seconds old. Two dicts cannot do that.
        self.seen_primary = {}
        self.seen_fallback = {}
        topic = p('pose_topic', '/world/reorient/pose/info')
        self.create_subscription(TFMessage, topic, self._on_poses, 20)
        for n in self.names:
            self.create_subscription(
                PoseStamped, f'/model/{n}/pose',
                lambda msg, name=n: self._on_model_pose(name, msg), 20)
        self.create_subscription(Empty, '/verify/run', lambda m: self.report(),
                                 10)
        self._probe = self.create_timer(12.0, self._first_check)
        self.get_logger().info(f'ground truth: /model/<name>/pose (primary), '
                               f'{topic} (fallback)')
        self.get_logger().info('verification armed for: '
                               + ', '.join(self.names))

    def _on_model_pose(self, name, msg):
        """Primary source. Unambiguous: the topic name identifies the object."""
        q = msg.pose.orientation
        pos = msg.pose.position
        self.seen_primary[name] = ((pos.x, pos.y, pos.z), (q.x, q.y, q.z, q.w))

    def pose_of(self, name):
        """Best available pose, and where it came from. Primary wins."""
        if name in self.seen_primary:
            return self.seen_primary[name], f'/model/{name}/pose'
        if name in self.seen_fallback:
            return self.seen_fallback[name], 'world pose/info'
        return None, None

    def _first_check(self):
        """Say early whether ground truth is flowing, rather than at the end.

        A silent bridge used to be discovered only in the final report, after a whole
        run had already been spent on it.
        """
        self._probe.cancel()
        n_p, n_f = len(self.seen_primary), len(self.seen_fallback)
        if n_p or n_f:
            self.get_logger().info(
                f'ground truth OK: {n_p}/{len(self.names)} objects via '
                f'/model/<name>/pose, {n_f} via world pose/info')
        else:
            self.get_logger().error(
                'NO GROUND TRUTH ARRIVING on either source. Verification will be '
                'blind. Check "ros2 topic list | grep -e model -e pose/info" and the '
                'Gazebo console for PosePublisher plugin load errors.')

    def _on_poses(self, msg):
        for tr in msg.transforms:
            f = tr.child_frame_id
            self.seen_frames.add(f)
            for n in self.names:
                if _matches(f, n):
                    t = tr.transform.translation
                    r = tr.transform.rotation
                    self.seen_fallback[n] = ((t.x, t.y, t.z),
                                            (r.x, r.y, r.z, r.w))

    def report(self):
        log = self.get_logger().info
        log('=' * 70)
        log('SECTION B VERIFICATION - is each object UPRIGHT where it started?')
        log('=' * 70)
        n_pass = 0
        for n in self.names:
            e = self.expect[n]
            got, src = self.pose_of(n)
            if got is None:
                log(f'  {n:<10} NO POSE RECEIVED'
                f'   [via {src}]')
                continue
            (x, y, z), q = got
            ax, ay, az_ = axis_from_quat(*q)
            # angle between the object's long axis and vertical, folded to 0-90
            tilt = math.acos(max(-1.0, min(1.0, abs(az_))))
            drift = math.hypot(x - e['x'], y - e['y'])
            upright = tilt <= self.tilt_tol
            in_place = drift <= self.move_tol
            ok = upright and in_place
            n_pass += 1 if ok else 0
            why = ''
            if not upright:
                why += f' tilt {math.degrees(tilt):.0f} deg > ' \
                       f'{math.degrees(self.tilt_tol):.0f}'
            if not in_place:
                why += f' drifted {drift:.3f} m > {self.move_tol:.2f}'
            log(f'  {n:<10} {"PASS" if ok else "FAIL"}  '
                f'tilt {math.degrees(tilt):5.1f} deg from vertical, '
                f'drift {drift:.3f} m, height {z:.3f} m{why}')
        if any(self.pose_of(n)[0] is None for n in self.names):
            seen = sorted(self.seen_frames)
            log('  frames actually received on /model_poses (%d): %s'
                % (len(seen), ', '.join(seen[:12]) or 'NONE AT ALL'))
            log('  if that list is empty the bridge is not running; if it is'
                ' non-empty the name match is wrong')
        log('-' * 70)
        log(f'  RESULT: {n_pass}/{len(self.names)} objects standing upright')
        log('=' * 70)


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
