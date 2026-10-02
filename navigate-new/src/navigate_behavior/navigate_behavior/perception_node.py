"""SECTION D perception: two cameras, two jobs.

    MAST camera   (0.42 m, 15 deg down)  ->  /targets_far
        bearing and range only, out to a few metres. Enough to drive toward.
        Publishing an ANGLE from here would be a mistake: at 1.5 m the view is
        shallow and an axis estimate is poor, so we deliberately do not.

    WORKSPACE camera (0.62 m, 71 deg down) -> /targets
        precise position AND axis, close in. This is what the final approach
        closes the loop on.

Splitting them this way keeps the hard measurement in the easy place. The old
build's single forward camera had to do both and did neither well.

THE FAILURE MODE THIS AVOIDS
----------------------------
The mast camera estimates range by back-projecting the BOTTOM PIXEL ROW of a
colour blob onto the floor. That is fine at range but degenerate up close: once
the blob clips the bottom of the frame, the reported distance SATURATES at the
camera's near limit and stops decreasing however close the object gets. The old
build believed such a reading and drove onto objects. Here:
  * readings are flagged `clipped` and the navigation node ignores them,
  * ranges beyond the room are rejected outright,
  * and the close-range job belongs to the workspace camera, which looks down and
    has no such degeneracy.
"""
import json
import math

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String


class Cam:
    """Intrinsics plus pose for one camera."""

    def __init__(self, x, z, pitch):
        self.x, self.z, self.pitch = x, z, pitch
        self.fx = self.fy = 640.0 / (2.0 * math.tan(1.204 / 2.0))
        self.cu, self.cv = 320.0, 240.0

    def update_info(self, msg):
        if msg.k[0] > 1.0:
            self.fx, self.fy = msg.k[0], msg.k[4]
            self.cu, self.cv = msg.k[2], msg.k[5]


class PerceptionNode(Node):

    def __init__(self):
        super().__init__('perception_node',
                         automatically_declare_parameters_from_overrides=True)

        def p(name, default):
            try:
                v = self.get_parameter(name).value
                return default if v is None else v
            except Exception:  # noqa: BLE001
                return default

        self.mast = Cam(float(p('mast_cam_x', -0.075)),
                        float(p('mast_cam_z', 0.42)),
                        float(p('mast_cam_pitch', 0.2618)))
        self.work = Cam(float(p('work_cam_x', 0.05)),
                        float(p('work_cam_z', 0.62)),
                        float(p('work_cam_pitch', 1.244)))
        self.min_area_far = int(p('min_area_far', 60))
        self.min_area_near = int(p('min_area_near', 200))
        self.max_range = float(p('max_range', 5.0))
        self.names = list(p('objects', ['bottle', 'bowl', 'box']))

        self.hsv, self.dims = {}, {}
        for n in self.names:
            lo, hi = p(f'{n}.hsv_lo', None), p(f'{n}.hsv_hi', None)
            if lo and hi:
                self.hsv[n] = (np.array([int(v) for v in lo], np.uint8),
                               np.array([int(v) for v in hi], np.uint8))
            self.dims[n] = {'length': float(p(f'{n}.length', 0.20)),
                            'width': float(p(f'{n}.width', 0.06))}

        self.kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
        self.pub_far = self.create_publisher(String, '/targets_far', 10)
        self.pub_near = self.create_publisher(String, '/targets', 10)
        self.create_subscription(Image, '/camera',
                                 lambda m: self.on_image(m, far=True), 5)
        self.create_subscription(CameraInfo, '/camera_info',
                                 self.mast.update_info, 5)
        self.create_subscription(Image, '/workspace_cam',
                                 lambda m: self.on_image(m, far=False), 5)
        self.create_subscription(CameraInfo, '/workspace_cam_info',
                                 self.work.update_info, 5)
        self.get_logger().info('perception up: mast -> /targets_far, '
                               'workspace -> /targets')

    # ------------------------------------------------------------- geometry
    def ground_range(self, cam, v_bottom):
        """Forward-looking range by back-projecting an image row onto the floor.
        Returns None if the row is too near the horizon or the answer is absurd -
        rejecting a bad reading beats amplifying it."""
        dep = cam.pitch + math.atan2(v_bottom - cam.cv, cam.fy)
        if dep <= 0.05:
            return None
        rng = cam.z / math.tan(dep)
        return None if rng > self.max_range else rng

    def to_plane(self, cam, u, v, plane_z):
        """Ray through a pixel intersected with a horizontal plane. Used by the
        downward camera, where there is no near-limit degeneracy.

        Gazebo camera frame: +x along the optical axis, +y left, +z up, so the
        image u axis runs along -y and v along -z.
        """
        d_cam = (1.0, -(u - cam.cu) / cam.fx, -(v - cam.cv) / cam.fy)
        c, s = math.cos(cam.pitch), math.sin(cam.pitch)
        d = (c * d_cam[0] + s * d_cam[2], d_cam[1],
             -s * d_cam[0] + c * d_cam[2])
        if d[2] > -1e-6:
            return None
        t = (plane_z - cam.z) / d[2]
        return (cam.x + t * d[0], t * d[1])

    # ------------------------------------------------------------- callback
    def on_image(self, msg, far):
        if msg.encoding not in ('rgb8', 'bgr8'):
            return
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        hsv = cv2.cvtColor(img, cv2.COLOR_RGB2HSV if msg.encoding == 'rgb8'
                           else cv2.COLOR_BGR2HSV)
        cam = self.mast if far else self.work
        min_area = self.min_area_far if far else self.min_area_near

        out = {}
        for name, (lo, hi) in self.hsv.items():
            det = {'found': False}
            mask = cv2.morphologyEx(cv2.inRange(hsv, lo, hi), cv2.MORPH_CLOSE,
                                    self.kernel, iterations=2)
            cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                       cv2.CHAIN_APPROX_SIMPLE)
            if cnts:
                c = max(cnts, key=cv2.contourArea)
                if cv2.contourArea(c) >= min_area:
                    det = (self.measure_far(name, c, cam, msg)
                           if far else self.measure_near(name, c, cam))
            out[name] = det
        (self.pub_far if far else self.pub_near).publish(
            String(data=json.dumps(out)))

    def measure_far(self, name, contour, cam, msg):
        """Bearing and range only - no angle. See the module docstring."""
        x, y, w, h = cv2.boundingRect(contour)
        v_bot = float(y + h)
        clipped = v_bot >= (msg.height - 2)
        rng = self.ground_range(cam, v_bot)
        if rng is None:
            return {'found': False}
        return {'found': True,
                'bearing': round(-math.atan2((x + w / 2.0) - cam.cu, cam.fx), 4),
                'range_base': round(rng + cam.x, 4),
                'clipped': bool(clipped),
                'area': int(cv2.contourArea(contour))}

    def measure_near(self, name, contour, cam):
        """Precise centre and axis from the downward view."""
        (ucen, vcen), (w_px, h_px), ang_px = cv2.minAreaRect(contour)
        L, W = self.dims[name]['length'], self.dims[name]['width']
        long_px, short_px = max(w_px, h_px), min(w_px, h_px)
        lying = (long_px / max(short_px, 1.0)) > 1.35
        # project onto the object's MID-HEIGHT, not the floor: an object has
        # height, and using z=0 would push the estimate outward by ~2 cm
        plane_z = (W / 2.0) if lying else (L / 2.0)

        centre = self.to_plane(cam, ucen, vcen, plane_z)
        if centre is None:
            return {'found': False}
        th = math.radians(ang_px) + (math.pi / 2 if h_px > w_px else 0.0)
        half = long_px / 2.0
        p1 = self.to_plane(cam, ucen + half * math.cos(th),
                           vcen + half * math.sin(th), plane_z)
        p2 = self.to_plane(cam, ucen - half * math.cos(th),
                           vcen - half * math.sin(th), plane_z)
        if p1 is None or p2 is None:
            return {'found': False}
        axis = math.atan2(p1[1] - p2[1], p1[0] - p2[0])
        measured = math.hypot(p1[0] - p2[0], p1[1] - p2[1])
        return {'found': True, 'x': round(centre[0], 4), 'y': round(centre[1], 4),
                'axis': round(axis, 4),
                'upright': bool(abs(measured - W) < abs(measured - L)),
                'measured_len': round(measured, 4),
                'model_len': L, 'model_width': W}


def main(args=None):
    rclpy.init(args=args)
    node = PerceptionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
