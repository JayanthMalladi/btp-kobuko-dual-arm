"""Where must the base park so an object becomes graspable?

Pure Python, no ROS. This is the whole of section D's reasoning, kept separate so
it can be proven offline.

THE REQUIREMENT, INHERITED FROM SECTION D
-----------------------------------------
Two hands grip the object's two ends, so for the arms not to cross, the object's
long axis must be roughly TANGENTIAL - perpendicular to the line from the base to
the object. Section D measured the window as +/-35 deg. It also needs the object
at 0.24-0.28 m from the base centre and within ~0.04 m of the centreline.

Crucially, a fixed base cannot fix a bad axis: rotating about the base centre
changes the azimuth to the object but leaves the angle between the object's axis
and the radial direction UNCHANGED. That angle is invariant under base rotation.
Only moving the base sideways changes it - which is exactly why section D exists.

THE SOLUTION SET
----------------
If the base faces heading `theta` with the object straight ahead at standoff R,
the base sits at

    base = object - R * (cos theta, sin theta)

and the radial direction is theta, so tangential is theta + 90 deg. The axis
condition |axis - (theta + 90 deg)| <= tol (mod 180 deg) gives

    theta in [axis - 90 - tol, axis - 90 + tol]   ... and the same + 180 deg

So the valid base positions form TWO ARCS of 2*tol width, one on each side of the
object, at radius R from it. The ideal pose in each arc is perpendicular to the
object's axis: stand square to the object's side. Two arcs, because you can
approach an object's side from either side.
"""
import math

# inherited from section D
STANDOFF = 0.26
STANDOFF_MIN = 0.24
STANDOFF_MAX = 0.28
LATERAL_TOL = 0.04
AXIS_TOL = math.radians(35)

BASE_RADIUS = 0.1775
BODY_CLEAR = 0.06          # keep this much between the bumper and any obstacle


def norm_pi(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


def goal_poses(obj_xy, axis, standoff=STANDOFF):
    """The two ideal base poses for grasping this object.

    Returns [(x, y, yaw), (x, y, yaw)] - square to the object's axis on either
    side. yaw points at the object, which is what puts it on the centreline.
    """
    out = []
    for sign in (+1, -1):
        theta = axis + sign * math.pi / 2      # heading that makes axis tangential
        bx = obj_xy[0] - standoff * math.cos(theta)
        by = obj_xy[1] - standoff * math.sin(theta)
        out.append((bx, by, norm_pi(theta)))
    return out


def best_goal(obj_xy, axis, from_xy, obstacles=(), walls=(),
              standoff=STANDOFF):
    """Pick the reachable goal pose nearest the robot's current position.

    obstacles: iterable of (x, y, radius) the base must not overlap. Returns
    (pose, reason) where pose is None if neither side is usable.
    """
    cands = goal_poses(obj_xy, axis, standoff)
    scored = sorted(cands, key=lambda g: math.hypot(g[0] - from_xy[0],
                                                    g[1] - from_xy[1]))
    for g in scored:
        if base_pose_clear(g, obstacles, walls):
            return g, 'ok'
    return None, 'both approach sides blocked'


def base_pose_clear(pose, obstacles=(), walls=()):
    """Does the base body fit at this pose?

    obstacles: (x, y, radius) circles the base must not overlap.
    walls:     (nx, ny, c) half-planes; the free region is nx*x + ny*y <= c.
               A wall is a LINE, not a big circle - modelling a room's walls as
               circles wrongly rules out most of the floor.
    """
    for ox, oy, orad in obstacles:
        if math.hypot(pose[0] - ox, pose[1] - oy) < BASE_RADIUS + orad + BODY_CLEAR:
            return False
    for nx, ny, c in walls:
        if nx * pose[0] + ny * pose[1] + BASE_RADIUS + BODY_CLEAR > c:
            return False
    return True


def evaluate(base_pose, obj_xy, axis):
    """Score an ACHIEVED base pose against the grasp requirement.

    This is the section D success criterion, and it needs no arm motion:
    returns (ok, dict of measurements).
    """
    bx, by, byaw = base_pose
    dx, dy = obj_xy[0] - bx, obj_xy[1] - by
    dist = math.hypot(dx, dy)
    bearing = norm_pi(math.atan2(dy, dx) - byaw)      # object's bearing in base frame
    lateral = dist * math.sin(bearing)                # signed offset from centreline
    forward = dist * math.cos(bearing)
    # axis relative to the base frame, then against tangential (90 deg)
    axis_base = norm_pi(axis - byaw)
    dev = math.remainder(axis_base - math.pi / 2, math.pi)

    m = {'standoff': dist, 'forward': forward, 'lateral': lateral,
         'axis_dev_deg': math.degrees(dev), 'bearing_deg': math.degrees(bearing)}
    ok = (STANDOFF_MIN <= forward <= STANDOFF_MAX
          and abs(lateral) <= LATERAL_TOL
          and abs(dev) <= AXIS_TOL)
    m['ok'] = ok
    return ok, m


def shelf_goal(shelf_xy, shelf_face, standoff):
    """Base pose for placing at the shelf.

    shelf_face is the direction the shelf's FRONT faces. The robot stands out
    along that direction and looks back at it.
    """
    bx = shelf_xy[0] + standoff * math.cos(shelf_face)
    by = shelf_xy[1] + standoff * math.sin(shelf_face)
    return (bx, by, norm_pi(shelf_face + math.pi))
