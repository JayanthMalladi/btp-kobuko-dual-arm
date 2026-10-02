"""Machine-checkable success criterion for section C.

Section C combines both earlier goals, so success is both tests at once:
    ON THE SHELF   - the position test from section A
    UPRIGHT        - the orientation test from section B

Reads each object's actual pose out of Gazebo via the bridged pose stream and
prints PASS/FAIL per object with the miss distances. Fires when the task node
publishes /verify/run, and on shutdown so an interrupted run still reports.
"""
import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty
from tf2_msgs.msg import TFMessage


def long_axis(x, y, z, w):
    """World direction of the object's long axis. Every object model is authored
    with its long axis along its own local Z, so this is the rotation matrix's
    third column."""
    return (2 * (x * z + w * y),
            2 * (y * z - w * x),
            1 - 2 * (x * x + y * y))


def _matches(frame, name):
    """Does this TF frame belong to the model called ``name``?

    Gazebo scopes entity names, so the same model arrives as ``can``, ``can::link`` or
    ``can/link`` depending on version and on whether the pose is a model or a link
    pose. Matching only the bare name drops all of them and reports "NO POSE
    RECEIVED", which is indistinguishable from a broken bridge.
    """
    return (frame == name or frame.startswith(name + '/')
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

        self.reach = float(p('place_reach', 0.28))
        self.pedestal_top = float(p('pedestal_top', 0.10))
        self.tol_xy = float(p('tol_xy', 0.07))
        self.tol_z = float(p('tol_z', 0.05))
        self.tilt_tol = math.radians(float(p('tilt_tol_deg', 25.0)))
        self.names = list(p('objects', ['bottle', 'can', 'box']))

        self.expect = {}
        for n in self.names:
            az = math.radians(float(p(f'{n}.place_azimuth', 180.0)))
            # The object ends UPRIGHT on a pedestal, so its centre sits at the
            # pedestal top plus half its length. Section C's success criterion is
            # both earlier criteria at once: on the shelf AND standing.
            self.expect[n] = {
                'x': self.reach * math.cos(az),
                'y': self.reach * math.sin(az),
                'z': self.pedestal_top + float(p(f'{n}.upright_cz', 0.10))}

        self.seen_frames = set()

        self.seen = {}
        self.create_subscription(TFMessage, '/model_poses', self._on_poses, 20)
        self.create_subscription(Empty, '/verify/run',
                                 lambda m: self.report(), 10)
        self.get_logger().info('verification armed for: '
                               + ', '.join(self.names))

    def _on_poses(self, msg):
        for tr in msg.transforms:
            f = tr.child_frame_id
            self.seen_frames.add(f)
            for n in self.names:
                if _matches(f, n):
                    t, r = tr.transform.translation, tr.transform.rotation
                    self.seen[n] = ((t.x, t.y, t.z), (r.x, r.y, r.z, r.w))

    def report(self):
        log = self.get_logger().info
        log('=' * 74)
        log('SECTION C VERIFICATION - on the shelf AND upright?')
        log('=' * 74)
        n_pass = 0
        for n in self.names:
            e = self.expect[n]
            if n not in self.seen:
                log(f'  {n:<8} NO POSE RECEIVED')
                continue
            (x, y, z), q = self.seen[n]
            _, _, az = long_axis(*q)
            tilt = math.acos(max(-1.0, min(1.0, abs(az))))
            dxy = math.hypot(x - e['x'], y - e['y'])
            dz = abs(z - e['z'])
            placed = dxy <= self.tol_xy and dz <= self.tol_z
            upright = tilt <= self.tilt_tol
            ok = placed and upright
            n_pass += 1 if ok else 0
            note = ''
            if not placed:
                note += f'  [off shelf by {dxy:.3f} m / {dz:.3f} m]'
            if not upright:
                note += f'  [tilted {math.degrees(tilt):.0f} deg]'
            log(f'  {n:<8} {"PASS" if ok else "FAIL"}  '
                f'pos ({x:+.3f},{y:+.3f},{z:.3f})  '
                f'placed={"y" if placed else "n"} '
                f'upright={"y" if upright else "n"} '
                f'tilt {math.degrees(tilt):4.1f} deg{note}')
        log('-' * 74)
        log(f'  RESULT: {n_pass}/{len(self.names)} objects on the shelf '
            'and standing')
        log('=' * 74)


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
