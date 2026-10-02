"""Offline validation of section D's navigation geometry. No ROS, no Gazebo.

    python3 test/test_approach.py

Proves, before anything drives:
  * the computed goal pose actually satisfies the grasp requirement inherited
    from section D - so if the robot reaches the goal, the object IS graspable
  * two approach sides exist, and a blocked one is correctly rejected
  * the criterion rejects poses that are too near, too far, off-centre, or at a
    bad axis - i.e. it can actually fail, which a criterion must be able to do
  * how much driving error the requirement tolerates, which sets what the final
    sensor-closed approach has to achieve
"""
import math
import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from navigate_behavior import approach_geometry as ag


def test_goal_pose_satisfies_the_grasp_requirement():
    """The core claim: reach the computed goal and the object is graspable."""
    rng = random.Random(20260917)
    for _ in range(300):
        obj = (rng.uniform(-1.5, 1.5), rng.uniform(-1.5, 1.5))
        axis = rng.uniform(-math.pi, math.pi)
        for g in ag.goal_poses(obj, axis):
            ok, m = ag.evaluate(g, obj, axis)
            assert ok, f'goal pose fails its own criterion: {m}'
            assert abs(m['axis_dev_deg']) < 1e-6, \
                f'ideal pose should be exactly tangential, got {m}'


def test_two_sides_and_blocked_side_rejected():
    obj, axis = (1.0, 0.0), math.pi / 2          # axis along +y
    a, b = ag.goal_poses(obj, axis)
    assert math.hypot(a[0] - b[0], a[1] - b[1]) > 0.4, \
        'the two approach poses should be on opposite sides'
    # block the nearer side with a wall-like obstacle
    near = min((a, b), key=lambda g: math.hypot(g[0], g[1]))
    blocked = [(near[0], near[1], 0.10)]
    g, why = ag.best_goal(obj, axis, (0.0, 0.0), obstacles=blocked)
    assert g is not None and why == 'ok', 'should fall back to the other side'
    assert math.hypot(g[0] - near[0], g[1] - near[1]) > 0.3, \
        'it picked the blocked side'
    # block both
    g, why = ag.best_goal(obj, axis, (0.0, 0.0),
                          obstacles=[(a[0], a[1], 0.10), (b[0], b[1], 0.10)])
    assert g is None and 'blocked' in why


def test_criterion_can_fail():
    """A success criterion that cannot fail is worthless."""
    obj, axis = (1.0, 0.0), math.pi / 2
    good = ag.goal_poses(obj, axis)[0]
    bad_cases = {
        'too far': (good[0] - 0.10, good[1], good[2]),
        'too near': (good[0] + 0.08, good[1], good[2]),
        'off centreline': (good[0], good[1] + 0.12, good[2]),
        'bad axis': (good[0], good[1], good[2] + math.radians(50)),
    }
    for label, pose in bad_cases.items():
        ok, m = ag.evaluate(pose, obj, axis)
        assert not ok, f'criterion wrongly accepted "{label}": {m}'


def test_driving_error_tolerance():
    """How much error may the final approach leave? This is what the
    sensor-closed refinement has to achieve - so it must not be absurdly tight."""
    obj, axis = (1.0, 0.0), math.pi / 2
    g = ag.goal_poses(obj, axis)[0]
    # position error along the approach direction
    fwd = 0.0
    while ag.evaluate((g[0] + fwd * math.cos(g[2]), g[1] + fwd * math.sin(g[2]),
                       g[2]), obj, axis)[0]:
        fwd += 0.002
    # sideways error
    side = 0.0
    while ag.evaluate((g[0] - side * math.sin(g[2]),
                       g[1] + side * math.cos(g[2]), g[2]), obj, axis)[0]:
        side += 0.002
    # heading error
    yaw = 0.0
    while ag.evaluate((g[0], g[1], g[2] + yaw), obj, axis)[0]:
        yaw += math.radians(0.5)
    assert fwd >= 0.018, f'forward tolerance only {fwd*1000:.0f} mm'
    assert side >= 0.035, f'lateral tolerance only {side*1000:.0f} mm'
    assert yaw >= math.radians(8), f'heading tolerance only {math.degrees(yaw):.0f} deg'
    globals()['_TOL'] = (fwd, side, yaw)


def test_shelf_goal_faces_the_shelf():
    """Shelf at (-1, 0) with its front facing +x: the robot must stand on the
    +x side of it and look back."""
    shelf, face = (-1.0, 0.0), 0.0
    g = ag.shelf_goal(shelf, face, 0.30)
    assert g[0] > shelf[0], 'robot should be in FRONT of the shelf'
    assert abs(math.hypot(g[0] - shelf[0], g[1] - shelf[1]) - 0.30) < 1e-9
    facing_err = abs(ag.norm_pi(
        math.atan2(shelf[1] - g[1], shelf[0] - g[0]) - g[2]))
    assert facing_err < 1e-9, f'not facing the shelf: {facing_err:.3f} rad'


def test_randomized_scene_always_has_an_approach():
    """With objects kept clear of walls, at least one approach side should be
    usable - otherwise the world design needs changing, not the code."""
    rng = random.Random(7)
    blocked = 0
    # a 4 x 4 m room as four half-planes: |x| <= 2, |y| <= 2
    walls = [(1, 0, 2.0), (-1, 0, 2.0), (0, 1, 2.0), (0, -1, 2.0)]
    for _ in range(200):
        obj = (rng.uniform(-1.2, 1.2), rng.uniform(-1.2, 1.2))
        axis = rng.uniform(-math.pi, math.pi)
        g, _ = ag.best_goal(obj, axis, (0.0, 0.0), walls=walls)
        if g is None:
            blocked += 1
    assert blocked == 0, f'{blocked}/200 randomized objects had no approach'


if __name__ == '__main__':
    fails = 0
    for nm, fn in sorted(globals().items()):
        if nm.startswith('test_') and callable(fn):
            try:
                fn()
                print('PASS', nm)
            except Exception as exc:  # noqa: BLE001
                fails += 1
                print('FAIL', nm + ':', exc)
    print()
    print('grasp window inherited from section D:')
    print('   standoff %.2f-%.2f m, lateral +/-%.0f mm, axis +/-%.0f deg'
          % (ag.STANDOFF_MIN, ag.STANDOFF_MAX, ag.LATERAL_TOL * 1000,
             math.degrees(ag.AXIS_TOL)))
    if '_TOL' in globals():
        f, s, y = globals()['_TOL']
        print('parking accuracy the final approach must achieve:')
        print('   forward +/-%.0f mm, lateral +/-%.0f mm, heading +/-%.0f deg'
              % (f * 1000, s * 1000, math.degrees(y)))
    sys.exit(1 if fails else 0)
