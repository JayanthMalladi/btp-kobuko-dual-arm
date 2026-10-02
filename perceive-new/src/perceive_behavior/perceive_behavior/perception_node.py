"""SECTION C perception: estimate each object's pose from the workspace camera.

This node fills the GRASP TARGET CONTRACT that sections A and B were handed from
a config file:

    centre (x, y) in base_link   ...  where the object is
    axis angle                   ...  which way its long axis points
    upright / lying              ...  whether it needs reorienting
    length, width                ...  measured, cross-checked against the model

Published as JSON on /targets.

WHY A DOWNWARD CAMERA CHANGES THE MATHS
---------------------------------------
The previous forward-looking estimator took the BOTTOM PIXEL ROW of a colour
blob and back-projected it onto the floor. That has a degeneracy: as an object
approaches, its blob clips the bottom of the frame and the reported distance
SATURATES at the camera's near limit - it stops decreasing however close the
object gets. That single failure sent the base driving onto objects.

Looking down, position comes from a ray-plane intersection with no such
degeneracy, and orientation comes straight out of the blob's minimum-area
rectangle. Accuracy at the workspace is about 1.4 mm/px against a grasp
requirement of 12 mm.

PARALLAX
--------
An object has height, so its top surface is not on the floor. Projecting the
blob centroid onto z = 0 would push it outward by roughly
(object height / camera height) x horizontal distance - about 2 cm for a lying
bottle, which eats most of the 12 mm budget. Because the colour identifies the
object, its dimensions are known, so we intersect the ray with the plane through
the object's MID-HEIGHT instead. That removes the parallax rather than tolerating
it.
"""
import json
import math

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image

from . import vision as vz
from std_msgs.msg import String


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

        # camera pose in base_link; must match the xacro
        self.cam = (float(p('cam_x', 0.05)), 0.0, float(p('cam_z', 0.62)))
        self.cam_pitch = float(p('cam_pitch', 1.244))
        self.min_area = int(p('min_area', 200))
        self.names = list(p('objects', ['bottle', 'can', 'box']))

        self.hsv, self.dims = {}, {}
        for n in self.names:
            lo, hi = p(f'{n}.hsv_lo', None), p(f'{n}.hsv_hi', None)
            if lo and hi:
                self.hsv[n] = (np.array([int(v) for v in lo], np.uint8),
                               np.array([int(v) for v in hi], np.uint8))
            self.dims[n] = {
                'length': float(p(f'{n}.length', 0.20)),
                'width': float(p(f'{n}.width', 0.06)),
            }

        # default intrinsics from the modelled 640x480 / 69 deg FOV
        self.camera = vz.CameraModel.from_fov(
            (p('cam_x', 0.05), 0.0, p('cam_z', 0.62)),
            p('cam_pitch', 1.244), p('horizontal_fov', 1.204),
            p('image_width', 640), p('image_height', 480))
        self.kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))

        self.pub = self.create_publisher(String, '/targets', 10)
        self.create_subscription(Image, '/workspace_cam', self.on_image, 5)
        self.create_subscription(CameraInfo, '/workspace_cam_info',
                                 self.on_info, 5)
        self.get_logger().info('perception up (workspace camera), objects: '
                               + ', '.join(self.hsv.keys()))

    def on_info(self, msg):
        if msg.k[0] > 1.0:
            self.camera.fx, self.camera.fy = msg.k[0], msg.k[4]
            self.camera.cu, self.camera.cv = msg.k[2], msg.k[5]

    # ---------------------------------------------------------------- geometry
    # ---------------------------------------------------------------- callback
    def on_image(self, msg):
        if msg.encoding not in ('rgb8', 'bgr8'):
            self.get_logger().warn(f'unsupported encoding {msg.encoding}',
                                   throttle_duration_sec=10.0)
            return
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        hsv = cv2.cvtColor(img, cv2.COLOR_RGB2HSV if msg.encoding == 'rgb8'
                           else cv2.COLOR_BGR2HSV)

        out = {}
        for name, (lo, hi) in self.hsv.items():
            det = {'found': False}
            mask = cv2.inRange(hsv, lo, hi)
            # close gaps: shading can split a blob, and the largest fragment
            # would then misreport both the centre and the axis
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.kernel,
                                    iterations=2)
            cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                       cv2.CHAIN_APPROX_SIMPLE)
            if cnts:
                c = max(cnts, key=cv2.contourArea)
                if cv2.contourArea(c) >= self.min_area:
                    det = self.measure(name, c)
            out[name] = det
        self.pub.publish(String(data=json.dumps(out)))

    def measure(self, name, contour):
        """Turn a blob into the grasp-target contract.

        All the geometry lives in :mod:`vision`, which is ROS-free and round-tripped
        by the test suite: a known pose is projected to pixels and fed back through
        this same call to check it is recovered. The first version did the arithmetic
        inline here, where nothing could test it, and it reported every object as
        upright while measuring lying ones at half their true length.
        """
        d = self.dims[name]
        return vz.measure(cv2.minAreaRect(contour), d['length'], d['width'],
                          self.camera, d['lying_cz'], d['upright_cz'])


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
