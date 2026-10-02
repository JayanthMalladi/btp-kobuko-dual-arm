"""Offline validation for section C. No ROS, no Gazebo.

    python3 test/test_perceive.py

WHAT THE FIRST RUN EXPOSED
--------------------------
Section C failed in a way none of its offline checks could see, because the two things
that broke were both untestable as the code was written:

1. **Perception lived inside the ROS node.** It reported all three objects as UPRIGHT
   when two were lying, and measured lying objects at roughly half their true length.
   The geometry is pure arithmetic, so it now lives in ``vision.py`` and is verified
   here by a **round trip**: project a known pose to pixels, feed the rectangle back
   through the same measurement, and require the pose to come back.

2. **The gripper was modelled as a point.** Same as sections A and B - the clearance
   checks now run against ``collision.py``, which models links as bodies.

The specific perception bug is worth stating because it was silent: the resting state
was guessed from pixel aspect ratio with a 1.35 threshold, and a 0.10 x 0.08 object
seen from above has an aspect of 1.25. So every squat object was declared upright, and
that wrong guess selected the wrong projection plane, which then corrupted the
measured length - the two errors reinforcing each other.
"""
import math
import os
import re
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from perceive_behavior import choreography as ch
from perceive_behavior import collision as col
from perceive_behavior import ik
from perceive_behavior import vision as vz

CFG = os.path.join(os.path.dirname(__file__), '..', 'config', 'task.yaml')

PICK = 0.28
LATERAL = math.pi / 2
MIN_CLEARANCE = 0.004
OBJECTS = {
    'bottle': dict(length=0.240, width=0.090, lying_cz=0.045, upright_cz=0.120,
                   s=0.086, close=0.051, starts_upright=True),
    'can': dict(length=0.200, width=0.090, lying_cz=0.045, upright_cz=0.100,
                s=0.072, close=0.051, starts_upright=False),
    'box': dict(length=0.220, width=0.090, lying_cz=0.045, upright_cz=0.110,
                s=0.079, close=0.051, starts_upright=False),
}
CAMERA = vz.CameraModel.from_fov((0.05, 0.0, 0.62), 1.244, 1.204, 640, 480)


# ------------------------------------------------------------- PERCEPTION
def test_camera_projection_inverts():
    """``to_pixel`` and ``to_plane`` must be inverses, or every measurement is wrong."""
    for x in (0.20, 0.28, 0.36):
        for y in (-0.15, 0.0, 0.15):
            for z in (0.045, 0.120):
                px = CAMERA.to_pixel((x, y, z))
                assert px is not None, f'({x},{y},{z}) not visible'
                back = CAMERA.to_plane(px[0], px[1], z)
                assert back is not None
                assert math.dist(back, (x, y)) < 1e-9, f'round trip failed at {x},{y}'


def test_measurement_recovers_a_known_pose():
    """The round trip that the first version had no way to perform.

    A synthetic observation of a known object is generated, measured, and compared.
    This is what catches a scale error or a lying/upright misclassification without
    a simulator.
    """
    for name, o in OBJECTS.items():
        for upright in (False, True):
            cz = o['upright_cz'] if upright else o['lying_cz']
            for axis in (math.pi / 2, 1.2, -0.6):
                for centre in ((0.28, 0.0), (0.24, 0.10), (0.30, -0.08)):
                    corners = vz.footprint_corners(centre, cz, axis, o['length'],
                                                   o['width'], upright)
                    px = [CAMERA.to_pixel(c) for c in corners]
                    assert all(p is not None for p in px), f'{name} off camera'
                    rect = vz.min_area_rect_from_points(px)
                    m = vz.measure(rect, o['length'], o['width'], CAMERA,
                                   o['lying_cz'], o['upright_cz'])
                    assert m['found'], f'{name}: not measured'
                    assert m['upright'] == upright, (
                        f'{name}: {"upright" if upright else "lying"} object '
                        f'reported as {"upright" if m["upright"] else "lying"} '
                        f'(extent {m["measured_len"]:.3f} vs L={o["length"]} '
                        f'W={o["width"]})')
                    err = math.dist((m['x'], m['y']), centre)
                    assert err < 0.010, (
                        f'{name}: position out by {err * 1000:.1f} mm')
                    if not upright:
                        aerr = abs(math.remainder(m['axis'] - axis, math.pi))
                        assert aerr < math.radians(6), (
                            f'{name}: axis out by {math.degrees(aerr):.1f} deg')


def test_squat_objects_are_not_misread_as_upright():
    """The exact case the old aspect-ratio threshold got wrong.

    A 0.20 x 0.09 object lying down has a pixel aspect of only 2.2, and the old code
    demanded > 1.35 *and* then re-derived the answer from a plane chosen by that same
    guess. This checks the shortest object in the set, lying, at several angles.
    """
    o = OBJECTS['can']
    for axis in (0.0, 0.4, math.pi / 2, 2.5):
        corners = vz.footprint_corners((0.28, 0.0), o['lying_cz'], axis,
                                       o['length'], o['width'], False)
        rect = vz.min_area_rect_from_points([CAMERA.to_pixel(c) for c in corners])
        m = vz.measure(rect, o['length'], o['width'], CAMERA, o['lying_cz'],
                       o['upright_cz'])
        assert not m['upright'], (
            f'lying can at {math.degrees(axis):.0f} deg read as upright '
            f'(extent {m["measured_len"]:.3f})')


def test_perception_accuracy_meets_the_grasp_budget():
    """Position error must stay inside the finger clearance it has to feed.

    The fingers close to 2 mm inside a 45 mm half-width surface and open to 59 mm, so
    there is roughly 14 mm of lateral slack. Perception is required to be well inside
    that.
    """
    worst = 0.0
    for name, o in OBJECTS.items():
        for axis in (0.2, math.pi / 2, -1.0):
            corners = vz.footprint_corners((0.28, 0.02), o['lying_cz'], axis,
                                           o['length'], o['width'], False)
            rect = vz.min_area_rect_from_points(
                [CAMERA.to_pixel(c) for c in corners])
            m = vz.measure(rect, o['length'], o['width'], CAMERA,
                           o['lying_cz'], o['upright_cz'])
            worst = max(worst, math.dist((m['x'], m['y']), (0.28, 0.02)))
    assert worst < 0.009, f'worst position error {worst * 1000:.1f} mm'


def test_camera_resolution_is_enough():
    scale = CAMERA.metres_per_pixel(0.045)
    assert scale < 0.003, f'{scale * 1000:.2f} mm/px is too coarse'


# --------------------------------------------------------------- DECISION
def test_axis_gate_accepts_tangential_and_rejects_radial():
    """The constraint that defines section D.

    An object's axis angle relative to the radial direction is INVARIANT under base
    rotation, so a radially aligned object can never be gripped two-handed from a
    fixed base however the robot turns.
    """
    for az in (0.0, 0.9, -2.0):
        cx, cy = PICK * math.cos(az), PICK * math.sin(az)
        ok, _ = ch.graspable_axis(cx, cy, az + math.pi / 2)
        assert ok, 'a tangential object should be graspable'
        ok, dev = ch.graspable_axis(cx, cy, az)
        assert not ok, 'a radial object should be rejected'
        assert abs(math.degrees(dev)) > 80


def test_rotating_the_base_cannot_fix_a_bad_axis():
    """Stated as a claim in the code; asserted here."""
    cx, cy = PICK, 0.0
    _, dev0 = ch.graspable_axis(cx, cy, 0.3)
    for turn in (0.5, 1.5, -2.0):
        x2 = PICK * math.cos(turn)
        y2 = PICK * math.sin(turn)
        _, dev = ch.graspable_axis(x2, y2, 0.3 + turn)
        assert abs(dev - dev0) < 1e-9, 'base rotation changed the axis deviation'


# --------------------------------------------------------------- GEOMETRY
def test_collision_model_agrees_with_the_ik():
    import random
    rng = random.Random(2718)
    for _ in range(200):
        q = [rng.uniform(-1.2, 1.2) for _ in range(6)]
        for side in (+1, -1):
            p_ik, _ = ik.fk(q, side)
            R, t = col.link_frames(q, side)['palm']
            appr = [R[0][0], R[1][0], R[2][0]]
            p_col = [t[i] + col.LG * appr[i] for i in range(3)]
            assert max(abs(p_ik[i] - p_col[i]) for i in range(3)) < 1e-9


def _cycle(o, needs_flip):
    return ch.full_cycle((PICK, 0.0), o['lying_cz'], o['upright_cz'],
                         (ch.PLACE_REACH, 0.0), LATERAL, o['s'], needs_flip)


def test_both_paths_are_reachable():
    for name, o in OBJECTS.items():
        for needs_flip in (True, False):
            for (pl, Rl), (pr, Rr) in _cycle(o, needs_flip):
                ik.solve(pl, Rl, +1)
                ik.solve(pr, Rr, -1)


def test_no_body_collides_in_either_path():
    for name, o in OBJECTS.items():
        for needs_flip in (True, False):
            worst, d, at = col.check_waypoints(_cycle(o, needs_flip),
                                              finger_pos=o['close'])
            assert d is not None, f'{name}: nothing solved'
            assert worst > MIN_CLEARANCE, (
                f'{name} (flip={needs_flip}): {d["worst_name"]} clearance '
                f'{worst:+.4f} m at waypoint {at}')


def test_both_paths_are_continuous():
    for name, o in OBJECTS.items():
        for needs_flip in (True, False):
            seq = _cycle(o, needs_flip)
            step = max(max(math.dist(seq[i][h][0], seq[i + 1][h][0])
                           for h in (0, 1)) for i in range(len(seq) - 1))
            assert step < 0.09, (
                f'{name} (flip={needs_flip}): biggest step {step:.3f} m')


def test_the_two_paths_converge_on_the_same_hold():
    """After a flip and after an upright grasp the hand must hold identically.

    That is what lets carrying and placing be written once. If the orientations
    differ the two paths meet with a 90 deg jump between waypoints.
    """
    for name, o in OBJECTS.items():
        # THE END OF THE FLIP PATH IS finish_flip_waypoints, not clear_lower_hand.
        # The two-handed rotation now stops at FLIP_HANDOVER because carrying it all the
        # way to upright with both hands drove the wrists together (-5.3 mm). The lower
        # hand withdraws there and the upper hand finishes alone, so the pose that has to
        # match the upright grasp is the last one of the FINISH, not of the withdrawal.
        after_flip = ch.finish_flip_waypoints((PICK, 0.0), LATERAL, o['s'])[-1][0]
        after_grasp = ch.approach_upright((PICK, 0.0), o['upright_cz'],
                                          o['s'])[-1][0]
        for r in range(3):
            for c in range(3):
                assert abs(after_flip[1][r][c] - after_grasp[1][r][c]) < 1e-9, (
                    f'{name}: the two paths hold the object differently')


def test_fingertips_stay_above_the_floor():
    """From the GRASP HEIGHT, which is GRIP_DZ above the object's axis.

    The fingers reach well past the grasp point on purpose - that is what makes them
    straddle the widest part of the body instead of pinching its shoulder. The
    invariant is that the TIPS stay above the floor.
    """
    overhang = col.FINGERTIP_X - col.LG
    for name, o in OBJECTS.items():
        tip = o['lying_cz'] + ch.GRIP_DZ - overhang
        assert tip > 0.015, f'{name}: fingertips at {tip:+.4f} m - underground'

def test_fingers_actually_reach_the_object():
    for name, o in OBJECTS.items():
        # 0.006 of flat plate plus RIDGE_H = 0.006 of trapezoidal ridge, ported from
        # section B along with the jaw. Every close rose by the same 0.006, so the pad
        # FACE position is unchanged and this check is comparing the same geometry.
        face = o['close'] - 0.012
        assert face < o['width'] / 2.0, f'{name}: no contact'
        over = o['width'] / 2.0 - face
        assert 0.004 <= over <= 0.010, (
            f'{name}: commanded over-travel {over * 1000:.1f} mm - too little to '
            f'self-centre against a few mm of pose error, or too much')


def test_placed_objects_do_not_overlap():
    """Placed UPRIGHT, so each occupies only its width - but they still must clear."""
    txt = open(CFG).read()
    slots = {n: float(re.search(rf'{n}: \{{place_azimuth: ([-0-9.]+)', txt).group(1))
             for n in OBJECTS}
    names = list(OBJECTS)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            aa, ab = math.radians(slots[a]), math.radians(slots[b])
            ca = (ch.PLACE_REACH * math.cos(aa), ch.PLACE_REACH * math.sin(aa))
            cb = (ch.PLACE_REACH * math.cos(ab), ch.PLACE_REACH * math.sin(ab))
            gap = math.dist(ca, cb)
            need = (OBJECTS[a]['width'] + OBJECTS[b]['width']) / 2.0 + 0.02
            assert gap > need, f'{a} and {b} only {gap:.3f} m apart, need {need:.3f}'


# ----------------------------------------------------------------- CONFIG
def test_config_matches_this_file():
    txt = open(CFG).read()
    assert re.search(r'^\s*pick_reach:\s*0\.28', txt, re.M), 'pick_reach differs'
    assert re.search(r'^\s*pedestal_top:\s*0\.1', txt, re.M), 'pedestal_top differs'
    for name, o in OBJECTS.items():
        line = re.search(rf'^    {name}: \{{look_azimuth.*$', txt, re.M)
        assert line, f'{name} task block missing'
        for key in ('lying_cz', 'upright_cz', 's', 'close'):
            m = re.search(rf'{key}: ([-0-9.]+)', line.group(0))
            assert m, f'{name}.{key} missing'
            assert abs(float(m.group(1)) - o[key]) < 1e-9, (
                f'{name}.{key}: config {m.group(1)} vs test {o[key]}')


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
    print('camera: %.2f mm/px at the workspace' % (CAMERA.metres_per_pixel(0.045) * 1000))
    for name, o in OBJECTS.items():
        for nf in (True, False):
            w, d, _ = col.check_waypoints(_cycle(o, nf), finger_pos=o['close'])
            print('%-7s flip=%-5s worst %+.4f m (%s)' % (name, nf, w,
                                                        d['worst_name']))
    sys.exit(1 if fails else 0)
