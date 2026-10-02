"""Camera geometry and object measurement — ROS-free so it can be tested offline.

WHY THIS IS A SEPARATE MODULE
-----------------------------
Section C's first simulation run reported every object as UPRIGHT when two of the
three were lying down, and measured lying objects at roughly **half** their true
length. None of that was visible offline, because the measurement lived inside the
ROS node and could only be exercised by running Gazebo and looking at the numbers.

The geometry is pure arithmetic, so it belongs here where a test can drive it: take a
known object pose, project its footprint to pixels with :meth:`CameraModel.to_pixel`,
feed the resulting rectangle to :func:`measure`, and check the pose comes back. That
round trip is what ``test/test_perceive.py`` now does, and it is what catches a scale
or convention error without a simulator.

CONVENTIONS
-----------
Gazebo's camera frame is **+x along the optical axis, +y to the left, +z up**. Image
``u`` therefore increases to the right (along -y) and ``v`` increases downward
(along -z). The camera link is the base frame pitched about +y, so a positive pitch
tips the optical axis down.
"""
from __future__ import annotations

import math


class CameraModel:
    """A pinhole camera rigidly mounted on the base, pitched down about +y.

    Parameters
    ----------
    position:
        ``(x, y, z)`` of the camera in ``base_link``.
    pitch:
        Downward tilt in radians (positive tips the optical axis towards the floor).
    fx, fy, cu, cv:
        Intrinsics. If only a horizontal field of view is known, use
        :meth:`from_fov`.
    """

    def __init__(self, position, pitch, fx, fy, cu, cv):
        self.position = tuple(float(v) for v in position)
        self.pitch = float(pitch)
        self.fx, self.fy = float(fx), float(fy)
        self.cu, self.cv = float(cu), float(cv)

    @classmethod
    def from_fov(cls, position, pitch, horizontal_fov, width, height):
        """Build from the SDF's ``<horizontal_fov>`` and image size.

        Gazebo derives both focal lengths from the horizontal field of view, so
        ``fy == fx``; using ``height`` to compute ``fy`` separately would give a
        different camera from the one being simulated.
        """
        fx = width / (2.0 * math.tan(horizontal_fov / 2.0))
        return cls(position, pitch, fx, fx, width / 2.0, height / 2.0)

    # ------------------------------------------------------------ projections
    def ray(self, u, v):
        """Unit-ish direction in BASE coordinates for the ray through pixel (u, v)."""
        d_cam = (1.0, -(u - self.cu) / self.fx, -(v - self.cv) / self.fy)
        c, s = math.cos(self.pitch), math.sin(self.pitch)
        # rotate camera -> base about +y
        return (c * d_cam[0] + s * d_cam[2],
                d_cam[1],
                -s * d_cam[0] + c * d_cam[2])

    def to_plane(self, u, v, plane_z):
        """Intersect the ray through (u, v) with the horizontal plane z = plane_z."""
        d = self.ray(u, v)
        if d[2] > -1e-9:
            return None
        t = (plane_z - self.position[2]) / d[2]
        return (self.position[0] + t * d[0], self.position[1] + t * d[1])

    def to_pixel(self, point):
        """Project a base-frame point to pixels. Inverse of :meth:`to_plane`.

        Present so a test can drive the measurement forwards and check it inverts.
        Returns ``None`` for anything at or behind the image plane.
        """
        px, py, pz = point
        dx = px - self.position[0]
        dy = py - self.position[1]
        dz = pz - self.position[2]
        c, s = math.cos(self.pitch), math.sin(self.pitch)
        # rotate base -> camera about +y (transpose of the above)
        xc = c * dx - s * dz
        yc = dy
        zc = s * dx + c * dz
        if xc <= 1e-9:
            return None
        return (self.cu - self.fx * (yc / xc), self.cv - self.fy * (zc / xc))

    def metres_per_pixel(self, plane_z):
        """Approximate scale at the plane, for sanity checks and error budgets."""
        a = self.to_plane(self.cu, self.cv, plane_z)
        b = self.to_plane(self.cu + 10.0, self.cv, plane_z)
        if a is None or b is None:
            return float('nan')
        return math.dist(a, b) / 10.0


def rect_long_axis_pixels(w_px, h_px, angle_deg):
    """Direction (radians, image coords) and length of a rotated rect's LONG side.

    ``cv2.minAreaRect`` reports ``angle`` as the rotation of the side it calls
    ``width``. When ``height`` is the longer side the long axis is perpendicular to
    that, so the angle needs a quarter turn. Getting this wrong swaps length for
    width and makes a lying object look upright.
    """
    th = math.radians(angle_deg)
    if h_px > w_px:
        th += math.pi / 2.0
    return th, max(w_px, h_px), min(w_px, h_px)


def measure(rect, length, width, camera, lying_cz, upright_cz):
    """Turn a pixel rectangle into the grasp-target contract.

    Parameters
    ----------
    rect:
        ``((u, v), (w_px, h_px), angle_deg)`` exactly as ``cv2.minAreaRect`` returns.
    length, width:
        The object's model dimensions, metres.
    camera:
        A :class:`CameraModel`.
    lying_cz, upright_cz:
        The object's centre height in each resting state. These are what the ray is
        intersected against, and using the wrong one biases both the position and the
        measured size — the plane has to be at the object's mid-height, not the floor,
        or parallax adds around 20 mm.

    Returns
    -------
    dict
        ``found``, ``x``, ``y``, ``axis``, ``upright``, ``measured_len`` and the model
        dimensions it was compared against.

    Notes
    -----
    The resting state is decided by **measuring at both candidate planes** and taking
    whichever is self-consistent, rather than by guessing from pixel aspect ratio
    first. The original code guessed from aspect, projected onto the plane implied by
    the guess, and then re-decided from the result - so a wrong guess produced a wrong
    plane and a wrong length, and the two errors reinforced each other. A 0.10 x 0.08
    object seen from above has an aspect of only 1.25, below the 1.35 threshold it
    used, so every squat object was declared upright.
    """
    (ucen, vcen), (w_px, h_px), angle = rect
    th, long_px, short_px = rect_long_axis_pixels(w_px, h_px, angle)

    def at_plane(plane_z):
        centre = camera.to_plane(ucen, vcen, plane_z)
        half = long_px / 2.0
        p1 = camera.to_plane(ucen + half * math.cos(th),
                             vcen + half * math.sin(th), plane_z)
        p2 = camera.to_plane(ucen - half * math.cos(th),
                             vcen - half * math.sin(th), plane_z)
        if centre is None or p1 is None or p2 is None:
            return None
        axis = math.atan2(p1[1] - p2[1], p1[0] - p2[0])
        return centre, axis, math.hypot(p1[0] - p2[0], p1[1] - p2[1])

    lying = at_plane(lying_cz)
    upright_m = at_plane(upright_cz)
    if lying is None and upright_m is None:
        return {'found': False}

    # Score each hypothesis by how well the length it implies matches the dimension
    # that hypothesis PREDICTS we should see from above: the full length when lying,
    # only the width when upright.
    candidates = []
    if lying is not None:
        candidates.append((abs(lying[2] - length), False, lying))
    if upright_m is not None:
        candidates.append((abs(upright_m[2] - width), True, upright_m))
    err, upright, (centre, axis, measured_len) = min(candidates,
                                                     key=lambda c: c[0])

    return {
        'found': True,
        'x': round(centre[0], 4),
        'y': round(centre[1], 4),
        'axis': round(axis, 4),
        'upright': bool(upright),
        'measured_len': round(measured_len, 4),
        'fit_error': round(err, 4),
        'model_len': length,
        'model_width': width,
    }


def footprint_corners(centre_xy, cz, axis_angle, length, width, upright):
    """The four corners of what the camera sees looking down at an object.

    Lying: a ``length x width`` rectangle along ``axis_angle``. Upright: a
    ``width x width`` square, since only the cross-section is visible. Used by the
    test suite to generate a synthetic observation of a known pose.
    """
    along = length if not upright else width
    across = width
    ca, sa = math.cos(axis_angle), math.sin(axis_angle)
    out = []
    for sl in (+1, -1):
        for sc in (+1, -1):
            out.append((centre_xy[0] + sl * along / 2.0 * ca
                        - sc * across / 2.0 * sa,
                        centre_xy[1] + sl * along / 2.0 * sa
                        + sc * across / 2.0 * ca,
                        cz))
    return out


def min_area_rect_from_points(points):
    """A pure-Python ``cv2.minAreaRect`` for pixel points, for offline testing.

    Rotating-calipers over the convex hull would be the textbook approach; a search
    over candidate orientations is simpler and precise enough here, and avoids making
    the test suite depend on OpenCV.
    """
    best = None
    for i in range(180):
        th = math.radians(i * 0.5)
        c, s = math.cos(th), math.sin(th)
        us = [p[0] * c + p[1] * s for p in points]
        vs = [-p[0] * s + p[1] * c for p in points]
        w, h = max(us) - min(us), max(vs) - min(vs)
        area = w * h
        if best is None or area < best[0]:
            cu_ = (max(us) + min(us)) / 2.0
            cv_ = (max(vs) + min(vs)) / 2.0
            centre = (cu_ * c - cv_ * s, cu_ * s + cv_ * c)
            best = (area, centre, (w, h), i * 0.5)
    _, centre, size, angle = best
    return centre, size, angle
