"""Offline validation for section B. No ROS, no Gazebo.

    python3 test/test_flip.py

THREE FAULTS THIS SUITE NOW CATCHES THAT IT PREVIOUSLY MISSED
------------------------------------------------------------
1. **A hand underneath the object.** Standing an elongated object up stacks its two
   ends vertically, so the two hands finish one above the other. The old sequence
   lowered both, putting the lower hand between the object and the floor — measured
   at 15–30 mm above the ground, holding the thing directly above it. Perfectly
   reachable, so a reachability test saw nothing wrong.

2. **The arms swapping targets mid-flip.** Left/right used to be decided by
   whichever hand had the larger y, re-evaluated at every step. At the top of the
   flip both ends sit on the same vertical line, the comparison tipped over, and the
   two arms traded places in a single waypoint — a 170 mm instantaneous jump.

3. **The load-bearing hand trapped below.** Only the left palm carries the weld, so
   the flip must leave the LEFT hand on top or the object cannot be set down at all.

Each is now an explicit invariant below. The clearance checks run against
``collision.py``, which models links as bodies rather than points.
"""
import math

# THE CONTACT SURFACE IS THE RIDGE TIP, NOT THE PAD FACE. The trapezoidal jaw puts
# two ridges 6 mm proud of the 6 mm pad half-thickness, so the surface that meets
# the object sits 12 mm inside the joint position. Was 0.006 with flat pads.
def _pad_reach():
    """How far the pad's inner face stands proud of the commanded finger position.

    READ FROM THE URDF, NEVER HARDCODED. This constant was 0.012 - a 6 mm plate plus a
    6 mm ridge - and when the ridge was removed the URDF went to 0.006 while this stayed
    at 0.012. The suite then computed a face position 6 mm deeper than the robot actually
    has, so a gripper that closed 3 mm SHORT OF THE OBJECT passed all 32 checks and mimed
    an entire cycle in Gazebo over a bottle that never left the floor.
    """
    import pathlib as _pl, re as _re
    t = (_pl.Path(__file__).resolve().parents[2] / 'reorient_description' / 'urdf'
         / 'arm.xacro').read_text()
    th = {float(v) for v in _re.findall(r'<box size="0\.080 ([0-9.]+) [0-9.]+"/>', t)}
    assert len(th) == 1, 'finger pads disagree on thickness: %s' % th
    reach = th.pop() / 2.0
    # RIDGES STAND PROUD OF THE PAD, so they, not the pad face, make contact. Forgetting
    # this is what shipped a gripper that closed 3 mm short of the object.
    m = _re.search(r'name="RIDGE_H"\s+value="([0-9.]+)"', t)
    if m:
        reach += float(m.group(1))
    return reach


PAD_REACH = _pad_reach()
import os
import re
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from reorient_behavior import choreography as ch
from reorient_behavior import collision as col
from reorient_behavior import ik

CFG = os.path.join(os.path.dirname(__file__), '..', 'config', 'objects.yaml')

REACH = 0.30
FLIP_Z = 0.24
LATERAL = math.pi / 2
OPEN_POS = 0.065
MIN_CLEARANCE = 0.004
GRIP_DZ = 0.025
PICK_PSI = {'bottle': 75.0, 'box': 105.0}     # object axis in the BASE frame, deg
CANON_PSI = 90.0                             # canonical axis the flip happens at
OBJECTS = {
    'bottle': dict(cz=0.045, upright_cz=0.120, length=0.240, close=0.048,
                   azimuth=0.0, axis_yaw=75.0, half_width=0.045,
                   round=True, mass=0.45),
    'box': dict(cz=0.045, upright_cz=0.110, length=0.220, close=0.048,
                azimuth=-55.0, axis_yaw=50.0, half_width=0.045,
                round=False, mass=0.40),
}


def _s(o):
    return ch.grip_half_separation(o['length'])


def _psi(name):
    return math.radians(PICK_PSI[name])


def _cycle(o, name=None):
    """Full cycle: grasp at the object's real yaw, yaw-align, then flip and place."""
    if name is None:
        name = 'bottle' if o['length'] == 0.240 else 'box'
    s_ = _s(o)
    psi = _psi(name)
    canon = math.radians(CANON_PSI)
    return (ch.approach_waypoints((REACH, 0.0), o['cz'], psi, s_)
            + ch.lift_waypoints((REACH, 0.0), o['cz'], psi, s_, FLIP_Z)
            + ch.yaw_waypoints((REACH, 0.0), psi, canon, s_, FLIP_Z)
            + ch.flip_waypoints((REACH, 0.0), canon, s_, FLIP_Z)
            + ch.clear_waypoints((REACH, 0.0), canon, s_, FLIP_Z)
            + ch.finish_flip_waypoints((REACH, 0.0), canon, s_, FLIP_Z)
            + ch.lower_waypoints((REACH, 0.0), canon, s_,
                                 o['upright_cz'] + ch.PLACE_DROP, FLIP_Z)
            + ch.settle_waypoints((REACH, 0.0), canon, s_, o['upright_cz'],
                                  ch.PLACE_DROP, FLIP_Z)
            + ch.release_waypoints((REACH, 0.0), canon, s_, o['upright_cz'],
                                   flip_z=FLIP_Z))




def _binding_half_width(o):
    """Widest part of the object the FINGER PLATE can reach.

    Not the width at the grasp height. Same helper as section A: the finger spans about
    10 to 45 mm about the object's axis, so on a cylinder the binding width is at the
    bottom of that span. The relationship is invariant under the flip, because the
    grasp offset and the approach axis rotate together, so one value covers the cycle.
    """
    if not o['round']:
        return o['half_width']
    lo = max(0.0, min(GRIP_DZ - (col.FINGERTIP_X - col.LG), o['half_width']))
    return math.sqrt(max(0.0, o['half_width'] ** 2 - lo ** 2))


def test_palm_clears_the_object_in_both_orientations():
    """The section A palm fault, which section B had too.

    The palm plate sits 0.027 m behind the grasp point, so gripping on the axis of a
    90 mm object put the palm 18 mm INSIDE it and the arm pressed a rigid body until
    the base lifted. The grasp point is offset off the axis instead. Because the offset
    is expressed in the OBJECT's frame it rotates with the object, so it works lying
    down and standing up - both are checked.
    """
    palm_behind = col.LG - 0.032 - 0.011
    for name, o in OBJECTS.items():
        lying = o['cz'] + GRIP_DZ + palm_behind
        assert lying > o['cz'] + o['half_width'] + 0.004, (
            '%s: lying, palm underside %.4f vs top %.4f'
            % (name, lying, o['cz'] + o['half_width']))
        standing = GRIP_DZ + palm_behind + 0.032
        assert standing > o['half_width'] + 0.004, (
            '%s: standing, palm %.4f from the axis vs radius %.4f'
            % (name, standing, o['half_width']))


def test_fingers_do_not_gouge_into_the_object():
    for name, o in OBJECTS.items():
        pen = _binding_half_width(o) - (o['close'] - PAD_REACH)
        assert 0.001 <= pen <= 0.004, (
            '%s: finger penetration %.1f mm (close %.3f, binding %.4f)'
            % (name, pen * 1000, o['close'], _binding_half_width(o)))


def test_grip_holds_the_object_after_the_weld_is_released():
    """During the settle only ONE hand holds it, by friction, with the weld off.

    Two finger faces, 3 N each, mu 1. If this fails the object drops - though it drops
    at most place_drop, which is why that distance is kept small.
    """
    hold = 1.0 * 3.0 * 2
    for name, o in OBJECTS.items():
        need = o['mass'] * 9.81
        assert hold > need * 1.15, (
            '%s: one hand holds %.2f N but the object weighs %.2f N'
            % (name, hold, need))


def test_the_two_handed_phase_stops_at_the_handover_angle():
    """The collaboration must be real, and must be most of the rotation."""
    frac = ch.FLIP_HANDOVER / (math.pi / 2)
    assert 0.5 <= frac <= 0.8, (
        'both hands rotate it %.0f%% of the way - either the collaboration is token '
        'or the handover is too late to be reachable' % (frac * 100))
    R = ik.tool_down_fingers_along(LATERAL)
    for name, o in OBJECTS.items():
        seq = ch.flip_waypoints((REACH, 0.0), LATERAL, _s(o), FLIP_Z)
        want, _ = ch._ends([REACH, 0.0, FLIP_Z], LATERAL, _s(o), R,
                           ch.FLIP_DIR * ch.FLIP_HANDOVER)
        assert math.dist(seq[-1][0][0], want[0]) < 1e-9, (
            '%s: two-handed flip does not end at the handover angle' % name)


def test_the_finish_phase_moves_only_the_welded_hand():
    """Once the lower hand has withdrawn it must stay put, and the object must
    actually reach vertical."""
    R = ik.tool_down_fingers_along(LATERAL)
    for name, o in OBJECTS.items():
        seq = ch.finish_flip_waypoints((REACH, 0.0), LATERAL, _s(o), FLIP_Z)
        parked = ch.parked_right((REACH, 0.0), LATERAL, _s(o), FLIP_Z)
        for i, (_left, right) in enumerate(seq):
            assert math.dist(right[0], parked[0]) < 1e-9, (
                '%s: the parked hand moved at finish waypoint %d' % (name, i))
        want, _ = ch._ends([REACH, 0.0, FLIP_Z], LATERAL, _s(o), R,
                           ch.FLIP_DIR * math.pi / 2)
        assert math.dist(seq[-1][0][0], want[0]) < 1e-9, (
            '%s: finish phase does not reach vertical' % name)


# --------------------------------------------------------------- reachability
TASK_NODE = os.path.join(os.path.dirname(__file__), '..', 'reorient_behavior',
                         'task_node.py')
NODE_API = {'create_publisher', 'create_subscription', 'create_timer', 'get_logger',
            'get_parameter', 'declare_parameter', 'destroy_node', 'get_clock'}


def test_the_node_assigns_every_attribute_it_reads():
    """The fault that shipped this section with an AttributeError waiting in it.

    ``self.place_drop`` and ``ch.FLIP_HANDOVER`` were both read by the release sequence
    and never assigned, because the patch that added them anchored on an ``open_pos``
    default of 0.065 while this file says 0.062 - and ``str.replace`` reports nothing
    when it matches nothing. The section would have died at the first placement, and the
    offline suite passed throughout because it never executes the node. Third instance of
    this class; see E22/E23 in ERROR_CATALOGUE.txt.
    """
    src = open(TASK_NODE).read()
    assigned = set(re.findall(r'self\.(\w+)\s*(?:=|\[)', src))
    methods = set(re.findall(r'def (\w+)\(', src))
    used = set(re.findall(r'self\.(\w+)', src))
    missing = sorted(used - assigned - methods - NODE_API)
    assert not missing, f'read but never assigned: {missing}'


def test_the_runtime_checks_are_actually_wired_in():
    """A check that is defined but never called reads as reassurance."""
    src = open(TASK_NODE).read()
    for fn in ('check_grip', 'check_lifted', 'check_yaw', 'check_handover',
               'check_upright', 'check_stands'):
        assert f'def {fn}(' in src, f'{fn} is not defined'
        assert src.count(f'self.{fn}(') >= 1, f'{fn} is defined but never called'
    # the stand check must be taken TWICE - a tippy object can pass at the instant of
    # release and topple a second later
    assert 'at release' in src and 'after settling' in src, (
        'the stand check must sample both at release and after settling')


def test_every_choreography_call_has_the_right_arity():
    """A wrong argument list that only fails at runtime, checked against real signatures."""
    import ast
    import inspect
    src = open(TASK_NODE).read()
    checked = 0
    for node in ast.walk(ast.parse(src)):
        if not (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)):
            continue
        if not (isinstance(node.func.value, ast.Name) and node.func.value.id == 'ch'):
            continue
        fn = getattr(ch, node.func.attr, None)
        if not callable(fn):
            continue
        ps = list(inspect.signature(fn).parameters.values())
        req = sum(1 for q in ps if q.default is inspect.Parameter.empty)
        given = len(node.args) + len(node.keywords)
        checked += 1
        assert req <= given <= len(ps), (
            f'line {node.lineno}: ch.{node.func.attr} got {given} args, '
            f'takes {req}..{len(ps)} {tuple(q.name for q in ps)}')
    assert checked >= 6, f'only {checked} choreography calls found'


def test_pick_yaws_bracket_the_canonical_axis():
    """Both objects on the same side would leave one branch of left_sign() untested."""
    offs = [PICK_PSI[n] - CANON_PSI for n in OBJECTS]
    assert min(offs) < 0 < max(offs), f'pick yaws {offs} are all on one side'
    for name in OBJECTS:
        off = abs(PICK_PSI[name] - CANON_PSI)
        assert 5.0 <= off <= 20.0, (
            f'{name} is {off:.0f} deg off canonical - either too close to prove '
            f'anything or outside the measured +/-20 deg grasp envelope')


def test_the_flip_only_ever_runs_at_the_canonical_axis():
    """The flip envelope is ONE-SIDED, so it must not be handed an arbitrary yaw.

    Measured by sweep: axis lines 65..90 deg work and nothing above 90 does, because at
    the top of the flip the welded wrist sits (LG + grip_dz) = 95 mm along the object's
    axis, which pushes it away from the shoulder when cos(psi) < 0 - 0.340 m against a
    0.320 m limit. FLIP_DIR cannot fix it (both representatives of a line give the same
    sign) and no station fixed it either. Hence yaw-align first.
    """
    src = open(TASK_NODE).read()
    m = re.search(r'ch\.flip_waypoints\(([^)]*)\)', src)
    assert m, 'no flip_waypoints call found'
    assert 'LATERAL' in m.group(1), (
        f'the flip is called with {m.group(1)!r} - it must be the canonical axis, '
        f'not a measured or arbitrary one')
    # and the yaw alignment must run BEFORE it
    assert src.index('ch.yaw_waypoints(') < src.index('ch.flip_waypoints('), (
        'the yaw alignment must precede the flip')


def test_yaw_alignment_reaches_the_canonical_axis():
    for name, o in OBJECTS.items():
        seq = ch.yaw_waypoints((REACH, 0.0), _psi(name), math.radians(CANON_PSI),
                               _s(o), FLIP_Z)
        assert seq, f'{name}: no yaw waypoints'
        (pl, _), (pr, _) = seq[-1]
        got = math.atan2(pl[1] - pr[1], pl[0] - pr[0]) % math.pi
        want = math.radians(CANON_PSI)
        assert abs(((got - want + math.pi / 2) % math.pi) - math.pi / 2) < 1e-6, (
            f'{name}: ended at {math.degrees(got):.2f} deg, wanted {CANON_PSI}')


def test_flip_direction_matches_the_hand_that_must_end_on_top():
    """FLIP_DIR = -sign_left, or the welded hand ends up UNDERNEATH.

    Hard-coded to -1, which is correct only while sin(psi) >= 0. It is right for the
    canonical axis the flip now always uses, so the fault is dormant - but it is a trap
    for anyone who changes that axis, so it is asserted rather than commented.
    """
    canon = math.radians(CANON_PSI)
    assert ch.FLIP_DIR == -ch.left_sign(canon), (
        f'FLIP_DIR is {ch.FLIP_DIR} but the canonical axis needs '
        f'{-ch.left_sign(canon)} for the welded hand to finish on top')
    for name, o in OBJECTS.items():
        assert ch.left_ends_on_top(canon, _s(o), FLIP_Z), (
            f'{name}: the welded hand does not end on top')


def test_every_waypoint_is_reachable():
    for name, o in OBJECTS.items():
        for (pl, Rl), (pr, Rr) in _cycle(o):
            ik.solve(pl, Rl, +1)
            ik.solve(pr, Rr, -1)


def test_the_flip_needs_the_wrist_pitch_it_was_given():
    """The design justification, kept as a regression test.

    The flip is the motion that made four degrees of freedom insufficient: both
    hands' full orientation has to track the object's rotation. This records how much
    wrist pitch it actually demands, so shrinking that limit fails a test instead of
    quietly breaking the section.
    """
    worst = 0.0
    for name, o in OBJECTS.items():
        for (pl, Rl), (pr, Rr) in ch.flip_waypoints((REACH, 0.0), LATERAL,
                                                    _s(o), FLIP_Z):
            for p, R, side in ((pl, Rl, +1), (pr, Rr, -1)):
                worst = max(worst, abs(ik.solve(p, R, side)[4]))
    assert worst < ik.W_PITCH_LIM, 'the flip exceeds the wrist pitch limit'
    assert worst > 1.0, ('the flip barely uses the wrist - suspicious, the '
                         'geometry may not be what is intended')


# ------------------------------------------------------- the three invariants
def test_the_welded_hand_ends_up_on_top():
    """Invariant 3: only the left palm holds the object, so it must be the upper one."""
    for name, o in OBJECTS.items():
        assert ch.left_ends_on_top(LATERAL, _s(o), FLIP_Z), (
            f'{name}: the flip leaves the WELDED hand underneath the object, so it '
            f'cannot be set down')


def test_the_arms_never_swap_targets():
    """Invariant 2: the left/right assignment is pinned, not re-sorted.

    Checked by walking the flip and confirming the left hand rises while the
    right descends. A swap shows up as a sign reversal.

    TOLERANCE, and why it is not a weakening. The grasp point is offset off the
    object's axis and that offset rotates with the object, so each hand's height
    is s*(-sin theta) + grip_dz*cos theta rather than a pure sine. That peaks
    slightly before the end and comes back down a few millimetres - real
    geometry, not a swap. The fault this test exists to catch was an
    instantaneous 170 mm exchange between the arms, so a 6 mm allowance still
    catches it by a factor of thirty.
    """
    dip = 0.006
    for name, o in OBJECTS.items():
        seq = ch.flip_waypoints((REACH, 0.0), LATERAL, _s(o), FLIP_Z)
        zl = [pair[0][0][2] for pair in seq]
        zr = [pair[1][0][2] for pair in seq]
        assert all(b >= a - dip for a, b in zip(zl, zl[1:])), \
            f'{name}: left hand dropped mid-flip - targets swapped'
        assert all(b <= a + dip for a, b in zip(zr, zr[1:])), \
            f'{name}: right hand rose mid-flip - targets swapped'
        assert zl[-1] > zr[-1] + 0.02, f'{name}: left hand not on top'
        assert zl[-1] - zl[0] > 0.4 * _s(o), f'{name}: left hand barely rose'


def test_no_hand_is_ever_under_the_object_when_it_is_set_down():
    """Invariant 1: at the moment of release nothing is beneath the object.

    The left hand holds the TOP end, so it should finish at ``upright_cz + s`` —
    above the object — and the right hand should already be parked to the side.
    """
    for name, o in OBJECTS.items():
        final = ch.release_waypoints((REACH, 0.0), LATERAL, _s(o),
                                    o['upright_cz'], flip_z=FLIP_Z)[0]
        (pl, _), (pr, _) = final
        assert pl[2] > o['upright_cz'], (
            f'{name}: the holding hand is below the object centre at release')
        base_of_object = o['upright_cz'] - o['length'] / 2.0
        assert pr[2] > base_of_object - 1e-9, f'{name}: right hand below the base'
        lateral_gap = math.hypot(pr[0] - REACH, pr[1])
        assert lateral_gap > o['half_width'] + 0.03, (
            f'{name}: parked hand only {lateral_gap:.3f} m from the axis')


# ------------------------------------------------------------------- geometry
def test_collision_model_agrees_with_the_ik():
    import random
    rng = random.Random(99)
    for _ in range(200):
        q = [rng.uniform(-1.2, 1.2) for _ in range(6)]
        for side in (+1, -1):
            p_ik, _ = ik.fk(q, side)
            R, t = col.link_frames(q, side)['palm']
            appr = [R[0][0], R[1][0], R[2][0]]
            p_col = [t[i] + col.LG * appr[i] for i in range(3)]
            assert max(abs(p_ik[i] - p_col[i]) for i in range(3)) < 1e-9


def test_no_body_collides_anywhere_in_the_cycle():
    for name, o in OBJECTS.items():
        worst, detail, at = col.check_waypoints(_cycle(o),
                                               finger_pos=o['close'])
        assert detail is not None, f'{name}: nothing solved'
        assert worst > MIN_CLEARANCE, (
            f'{name}: {detail["worst_name"]} clearance {worst:+.4f} m at '
            f'waypoint {at} (arm-arm {detail["arm_arm"]:+.4f}, '
            f'floor {detail["floor"]:+.4f}, base {detail["base"]:+.4f})')


def test_fingertips_stay_above_the_floor():
    # From the GRASP HEIGHT, which is GRIP_DZ above the object's axis. The fingers
    # now reach well past the grasp point on purpose, so that they straddle the widest
    # part of the body rather than pinching its shoulder; the invariant is that the
    # TIPS stay above the floor, not that the reach is short.
    overhang = col.FINGERTIP_X - col.LG
    for name, o in OBJECTS.items():
        tip = o['cz'] + GRIP_DZ - overhang
        assert tip > 0.015, (
            f'{name}: fingertips at {tip:+.4f} m - underground')


def test_path_is_continuous():
    for name, o in OBJECTS.items():
        seq = _cycle(o)
        step = max(max(math.dist(seq[i][h][0], seq[i + 1][h][0])
                       for h in (0, 1)) for i in range(len(seq) - 1))
        assert step < 0.08, (
            f'{name}: biggest step {step:.3f} m - that is a velocity step, i.e. '
            f'a jerk')


def test_arms_start_on_their_own_sides():
    for name, o in OBJECTS.items():
        (pl, _), (pr, _) = _cycle(o)[0]
        assert pl[1] > 0 > pr[1], f'{name}: hands do not straddle the centreline'


def test_fingers_actually_reach_the_object():
    for name, o in OBJECTS.items():
        face = o['close'] - PAD_REACH
        assert face <= o['half_width'], f'{name}: finger face never makes contact'
        assert o['half_width'] - face <= 0.006, f'{name}: squeezing too hard'
        assert OPEN_POS - PAD_REACH > o['half_width'] + 0.005, \
            f'{name}: open fingers do not clear it'


def test_upright_height_is_half_the_length():
    for name, o in OBJECTS.items():
        assert abs(o['upright_cz'] - o['length'] / 2.0) < 1e-9, (
            f'{name}: upright_cz {o["upright_cz"]} is not half of '
            f'{o["length"]}')


# -------------------------------------------------------------------- config
def test_config_matches_this_file():
    txt = open(CFG).read()
    # compared against the module constants, not against literals repeated here:
    # the previous form hardcoded 0.29/0.30 and had to be edited by hand whenever the
    # station moved, which is exactly the kind of drift this test exists to prevent
    for key, want in (('reach', REACH), ('flip_z', FLIP_Z)):
        m = re.search(rf'^\s*{key}:\s*([-0-9.]+)', txt, re.M)
        assert m, f'{key} missing from the config'
        assert abs(float(m.group(1)) - want) < 1e-9, (
            f'{key}: config {m.group(1)} vs test {want}')
    # open_pos WAS NOT CHECKED HERE, and nothing else checked it either: a config value
    # of 0.070 over-travels the 0.065 finger joint limit and every test still passed.
    # It is read straight into self.open_pos by the node, so it must agree with the
    # constant this suite reasons about.
    m = re.search(r'^\s*open_pos:\s*([-0-9.]+)', txt, re.M)
    assert m, 'open_pos missing from the config'
    assert abs(float(m.group(1)) - OPEN_POS) < 1e-9, (
        f'open_pos: config {m.group(1)} vs test {OPEN_POS}')

    m = re.search(r'^\s*flip_handover_deg:\s*([-0-9.]+)', txt, re.M)
    assert m, 'flip_handover_deg missing from the config'
    assert abs(math.radians(float(m.group(1))) - ch.FLIP_HANDOVER) < 1e-9, (
        f'flip_handover_deg: config {m.group(1)} vs choreography '
        f'{math.degrees(ch.FLIP_HANDOVER):.1f}')
    for name, o in OBJECTS.items():
        block = re.search(rf'^    {name}:\n((?:      .+\n)+)', txt, re.M)
        assert block, f'{name} missing from the config'
        body = block.group(1)
        for key in ('cz', 'upright_cz', 'length', 'close', 'axis_yaw'):
            m = re.search(rf'{key}:\s*([-0-9.]+)', body)
            assert m, f'{name}.{key} missing'
            assert abs(float(m.group(1)) - o[key]) < 1e-9, (
                f'{name}.{key}: config {m.group(1)} vs test {o[key]}')


def test_the_arms_load_already_parked():
    """Every arm joint's initial_value must equal its travel-pose angle.

    THE 2026-09-20 FAILURE, AS A TEST. All twelve arm joints shared initial_value 0.0,
    which is both arms straight out horizontally with each hand 0.524 m from base
    centre - 0.35 m outside the base's own radius. The first command was then 126 deg of
    error in one step, the arm whipped hard enough to trip the protective stop before
    the first cycle printed, the arms froze extended, and the base rotated with them
    stuck out and swept the objects across the room.

    Nothing downstream can detect this: every waypoint the cycle asks for is reachable
    and collision-free. The fault is entirely in where the arms are BEFORE the first
    waypoint, which no trajectory test looks at.
    """
    import pathlib
    xacro = (pathlib.Path(__file__).resolve().parents[2]
             / 'reorient_description' / 'urdf' / 'ros2_control.xacro')
    src = xacro.read_text()
    want = dict(zip(
        [f'left_j{i}' for i in range(1, 7)] + [f'right_j{i}' for i in range(1, 7)],
        list(ch.TRAVEL_LEFT) + list(ch.TRAVEL_RIGHT)))

    found = dict(re.findall(r'<xacro:ctrl_joint name="(\w+)"\s+init="([-0-9.]+)"', src))
    missing = sorted(set(want) - set(found))
    assert not missing, (
        f'these arm joints have no init= and will load at 0.0, i.e. straight out: '
        f'{missing}')

    for j, target in want.items():
        got = float(found[j])
        assert abs(got - target) < 1e-3, (
            f'{j} loads at {got:+.4f} rad but the travel pose wants {target:+.4f} - '
            f'the arm starts {abs(got - target) * 57.3:.0f} deg away from parked, and '
            f'that error is applied as a single step by the first command')

    # THE GAIN AND THE PARKED START ARE ONE DECISION, not two.
    # 6.0 tracks about 3x better than 1.9 (right_j4 off 0.151 rad against 0.448 on the
    # identical flip), and that lag is what lets the un-welded right hand drift off the
    # object. 6.0 is only safe BECAUSE the arms load parked: unparked, the first command
    # is a 126 deg step and 6.0 turns it into a whip that wrecked the 2026-09-20 run.
    # The parked assertion above is the precondition for this one, so they live together.
    gain = re.search(r'position_proportional_gain">([0-9.]+)<', src)
    assert gain, 'no position_proportional_gain found'
    assert abs(float(gain.group(1)) - 1.9) < 1e-6, (
        f'gain is {gain.group(1)}, expected 1.9. This has been changed three times now. '
        f'6.0 tracks better on paper and makes the arm RING - the base shakes and the '
        f'robot walks, observed twice on 2026-09-20. The right hand losing the object is '
        f'a weld problem, not a gain problem; fix it with a second weld on the right '
        f'palm, not here')


def test_the_grasp_frame_is_resolved_after_the_turn():
    """psi_pick and the aim point must be computed AFTER face(), never before.

    THE BOX BUG. psi = axis_yaw - heading cancels the heading only if the heading is
    the one the robot is at WHEN THE HANDS ARE PLACED. Both were computed before
    face(), so they used the pre-turn heading:

        bottle  azimuth   0 -> pre == post, error 0.00 deg, worked for days
        box     azimuth -55 -> psi 51.45 instead of 104.78, off by 53.33 deg,
                               each hand 67 mm from the end it aimed at

    The only object that ever worked is the one whose azimuth is zero, where the fault
    is arithmetically invisible. The harness now checks the resulting alignment in the
    world frame; this checks the ordering directly, because the ordering is the fault.
    """
    import pathlib
    src = (pathlib.Path(__file__).resolve().parents[1]
           / 'reorient_behavior' / 'task_node.py').read_text().splitlines()
    at = {}
    for i, ln in enumerate(src, 1):
        if 'if not self.face(' in ln:
            at.setdefault('face', i)
        if 'psi_pick = self.base_frame_yaw' in ln:
            at.setdefault('psi', i)
        if 'self.aim(' in ln and 'def aim' not in ln:
            at.setdefault('aim', i)
        if 'approach_waypoints' in ln:
            at.setdefault('grasp', i)
    for k in ('face', 'psi', 'aim', 'grasp'):
        assert k in at, f'could not locate {k} in task_node.py'
    assert at['face'] < at['psi'], (
        f"psi_pick is computed at line {at['psi']} but the base does not turn until "
        f"line {at['face']} - the grasp angle would use the pre-turn heading, which is "
        f"53 deg wrong for any object whose azimuth is not zero")
    assert at['face'] < at['aim'], (
        f"aim() is called at line {at['aim']} but the turn is at line {at['face']} - "
        f"the aim point would be measured from the wrong place")
    assert at['psi'] < at['grasp'] and at['aim'] < at['grasp'], (
        'the grasp frame must be resolved before the hands are commanded')

    # and the position fix must actually be USED, not measured and discarded
    whole = (pathlib.Path(__file__).resolve().parents[1]
             / 'reorient_behavior' / 'task_node.py').read_text()
    assert 'xy = (self.reach, 0.0)' not in whole, (
        'the grasp centre is hardcoded to (reach, 0) again - that assumes the base sits '
        'exactly on the origin, which an in-place turn on a differential drive does not')


def test_the_retreat_does_not_sweep_the_standing_object():
    """The trip home must not take the hand around the object it just stood up.

    THE FAULT, as watched in Gazebo: once the object was upright the arm moved around it
    as though about to grip it, then returned to the parked pose without touching it.
    release_waypoints left the hand 45 mm above the object's top and across the
    centreline with the wrist still rolled, and travel_pose() then went home in ONE
    joint-space step of 75-78 deg. A straight line in joint angles knows nothing about
    the object, so it arced the hand around it with the fingers open from the release.

    THIS TEST CHECKS THE FINGERTIPS, NOT THE WRIST. Levelling the wrist puts the 110 mm
    fingers straight down, and an earlier attempt at this fix cleared the wrist while
    driving the fingertips 10 mm INSIDE the object. The wrist is not the thing that hits.

    It also covers the joint-space move home, not just the commanded waypoints, because
    the fault lived entirely in the interpolation between two individually safe poses.

    THE THRESHOLD IS CALIBRATED, not chosen. Measured worst fingertip clearance:

        with the retreat lift (current)      76.7 mm
        without it (the reported behaviour)  45.0 mm

    so 60 mm sits between them and the guard fails the behaviour it describes. The
    first version asserted 20 mm, which BOTH paths passed - it could not fail, which is
    why it was rewritten.

    A bearing-sweep metric was also tried here, on the theory that the complaint was the
    hand going AROUND the object rather than over it. It was discarded: the swept bearing
    is 61.1 deg with the lift and 60.7 deg without it. Both paths turn through the same
    arc and the lift only changes height, so that metric cannot tell them apart either.
    Height is the only thing that actually differs, so height is what is asserted.
    """
    import pathlib as _pl        # noqa: F401  (kept local, like the other guards)
    FT = col.FINGERTIP_X

    NEAR_R = 0.150        # "in the object's neighbourhood", generously

    def tip_state(q):
        """Fingertip position, its distance from the object's axis, and its bearing."""
        p, R = ik.fk(q, +1)
        ax = [R[r][0] for r in range(3)]
        tip = [p[k] + FT * ax[k] for k in range(3)]
        dx, dy = tip[0] - REACH, tip[1]
        return tip, math.hypot(dx, dy), math.atan2(dy, dx)

    def tip_clearance(q, top):
        tip, radial, _ = tip_state(q)
        if radial < 0.045:                     # over the footprint: must be above it
            return tip[2] - top
        return max(radial - 0.045, tip[2] - top)


    for name, o in OBJECTS.items():
        top = o['upright_cz'] * 2.0
        seq = ch.retreat_to_travel_waypoints((REACH, 0.0), LATERAL, _s(o),
                                             o['upright_cz'])
        assert seq, f'{name}: the retreat is empty'
        qs = []
        for (pl, Rl), _right in seq:
            try:
                qs.append(ik.solve(pl, Rl, +1))
            except Exception as exc:                        # noqa: BLE001
                raise AssertionError(f'{name}: retreat waypoint unreachable: {exc}')
        worst = min(tip_clearance(q, top) for q in qs)
        # and the joint-space move home afterwards, sampled
        for i in range(41):
            f = i / 40.0
            q = [a + f * (b - a) for a, b in zip(qs[-1], ch.TRAVEL_LEFT)]
            worst = min(worst, tip_clearance(q, top))
        assert worst > 0.060, (
            f'{name}: the fingertips come within {worst * 1000:.1f} mm of the standing '
            f'object during the retreat or the move home (want more than 60). This is '
            f'the arm sweeping around the object it just placed')



def test_slip_is_measured_in_a_frame_that_rotates_with_the_object():
    """A held object must read as stationary through the whole flip.

    THE BUG THIS CATCHES, which reached Gazebo and broke both grasp modes. The slip
    monitor compared the object's centre against the MIDPOINT OF THE TWO HANDS, in the
    base frame. But _ends puts both grasp points grip_dz off the object's axis along the
    object's OWN up, so that offset turns with the object and the apparent movement is

        2 * grip_dz * sin(theta / 2)

    = 6.5 mm at 15 degrees and exactly 15.0 mm at 34.9 degrees. The monitor therefore
    aborted every flip at 35 degrees. The weld run settled it beyond argument: an object
    rigidly joined to the palm reported 15.0 mm of slip.

    Measuring in the LEFT HAND'S frame cancels the rotation, because a held object is
    stationary in that frame by construction. This test asserts that invariant, so the
    artefact cannot come back if _ends or grip_dz changes.
    """
    for name, o in OBJECTS.items():
        sep = _s(o)
        R = ik.tool_down_fingers_along(LATERAL)
        centre = [REACH, 0.0, FLIP_Z]

        def rel_at(theta):
            (pl, Rl), _r = ch._ends(centre, LATERAL, sep, R, theta)
            d = [centre[k] - pl[k] for k in range(3)]
            return tuple(sum(Rl[r][k] * d[r] for r in range(3)) for k in range(3))

        ref = rel_at(0.0)
        for deg in (5, 15, 35, 60, 90):
            now = rel_at(ch.FLIP_DIR * math.radians(deg))
            drift = math.sqrt(sum((now[k] - ref[k]) ** 2 for k in range(3)))
            assert drift < 1e-6, (
                f'{name}: a stationary held object appears to move {drift * 1000:.1f} mm '
                f'at {deg} deg of flip. The slip frame is not rotating with the object, '
                f'so the monitor will abort the flip on geometry alone')

        # and a REAL displacement must still be seen, or the metric is inert
        (pl, Rl), _r = ch._ends(centre, LATERAL, sep, R, 0.0)
        moved = [centre[0] + 0.012, centre[1], centre[2]]
        d = [moved[k] - pl[k] for k in range(3)]
        now = tuple(sum(Rl[r][k] * d[r] for r in range(3)) for k in range(3))
        seen = math.sqrt(sum((now[k] - ref[k]) ** 2 for k in range(3)))
        assert abs(seen - 0.012) < 1e-6, (
            f'{name}: a genuine 12 mm shift reads as {seen * 1000:.1f} mm - the metric '
            f'has been made blind rather than correct')




def _urdf_dir():
    import pathlib as _pl
    return _pl.Path(__file__).resolve().parents[2] / 'reorient_description' / 'urdf'


def _finger_efforts():
    """(left, right) finger force, read where the arms are actually instantiated."""
    t = (_urdf_dir() / 'robot.urdf.xacro').read_text()
    out = {}
    for side in ('left', 'right'):
        mm = re.search(r'<xacro:arm_6dof side="%s"\s+reflect="[-0-9]+"\s+'
                       r'finger_effort="([0-9.]+)"' % side, t)
        assert mm, '%s arm_6dof invocation has no finger_effort' % side
        out[side] = float(mm.group(1))
    return out['left'], out['right']


def _pad_half_length():
    """Half the pad's extent ALONG the object axis - the gravity-tipping lever arm."""
    t = (_urdf_dir() / 'arm.xacro').read_text()
    lens = {float(v) for v in re.findall(r'<box size="0\.080 0\.012 ([0-9.]+)"/>', t)}
    assert len(lens) == 1, 'finger pads disagree on length: %s' % lens
    return lens.pop() / 2.0


def _pad_mu():
    t = (_urdf_dir() / 'arm.xacro').read_text()
    mm = re.search(r'<mu1>([0-9.]+)</mu1>', t)
    assert mm, 'pad mu1 not found'
    return float(mm.group(1))


def test_one_hand_can_hold_it_once_the_support_hand_withdraws():
    """From the handover to the floor, the holding hand must out-torque gravity.

    WHAT SETS THE LIMIT, because this was got wrong twice. It is the PAD'S LENGTH along
    the object's axis - not the friction coefficient, not any ridge. A pad pressing with
    total force N over a patch of half-length a resists a moment up to N*a before the
    pressure shifts to one edge and it rocks. Friction resists SLIDING; it does not
    resist this rocking, which is why raising mu never fixed it.

    And the requirement is NOT m*g*half_length. That is the horizontal object, which only
    happens while BOTH hands are on it. In one hand the arm is
        | half*cos(theta) - grip_dz*sin(theta) |
    which passes through zero at 73.6 deg and peaks at grip_dz when upright.
    """
    eff_left, _ = _finger_efforts()
    a = _pad_half_length()
    avail = 2 * eff_left * a
    worst, at, who = 0.0, None, None
    start = math.degrees(ch.FLIP_HANDOVER)
    for i in range(101):
        deg = start + (90.0 - start) * i / 100.0
        th = math.radians(deg)
        for name, o in OBJECTS.items():
            half = o['length'] / 2.0 - ch.END_CLEAR
            need = o.get('mass', 0.45) * 9.81 * abs(half * math.cos(th)
                                                    - GRIP_DZ * math.sin(th))
            if need > worst:
                worst, at, who = need, deg, name
    assert worst > 0.0, 'the sweep did not run'
    assert avail >= 2.0 * worst, (
        'one hand gives %.3f N.m from a %.0f mm pad at %s N but needs %.3f N.m at %.0f '
        'deg carrying the %s - only %.2fx, below the 2.0x this design is built for'
        % (avail, a * 2000, eff_left, worst, at, who, avail / worst))
    assert a <= ch.END_CLEAR + 1e-9, (
        'a %.0f mm pad centred %.0f mm from the end overruns the object'
        % (a * 2000, ch.END_CLEAR * 1000))


def test_the_support_hand_is_too_weak_to_fight_the_holding_hand():
    """The grip asymmetry is the design, not an oversight.

    Two RIGID grasps on one RIGID body is an over-constrained closed chain. The arms lag
    by different amounts - they carry different shares - and position control has no give,
    so the mismatch becomes force: 19.5 N was measured on a wrist holding a 4.41 N object,
    4.4x its weight. That shear is what pulled the object out, and no pad or gain fixes it.

    A weak SUPPORT hand makes the chain self-relieving: it slides along the object once
    shear exceeds mu*N, so the internal force is capped BY CONSTRUCTION rather than by how
    well the controller tracks. Both bounds matter - strong enough to carry its share,
    weak enough to yield before it fights - so both are asserted.
    """
    eff_left, eff_right = _finger_efforts()
    assert eff_right < eff_left, (
        'the support hand (%s N) must be weaker than the holding hand (%s N), or the '
        'closed chain has nothing to relieve it' % (eff_right, eff_left))
    cap = 2 * eff_right * _pad_mu()
    MEASURED_FIGHT = 19.5
    assert cap < 0.5 * MEASURED_FIGHT, (
        'the support hand can transmit %.1f N, not far enough below the %.1f N fight '
        'this design exists to prevent' % (cap, MEASURED_FIGHT))
    for name, o in OBJECTS.items():
        share = o.get('mass', 0.45) * 9.81 * 0.5
        assert cap >= 2.0 * share, (
            '%s: the support hand can transmit only %.1f N but must carry %.2f N - under '
            '2x, so it would slide instead of supporting' % (name, cap, share))


def test_the_reported_constants_match_the_hardware():
    """Every number the run PRINTS must be the number the robot actually has.

    The GRASP QUALITY and ONE-HAND TORQUE lines are the evidence a run is judged on, and
    they are computed in task_node from its own constants. If those drift from the URDF
    the log becomes confident fiction - which has happened twice in this project, once
    where the config said one handover angle and the code another, and once where the
    reported finger force was not the force being applied.
    """
    import pathlib as _pl
    src = (_pl.Path(__file__).resolve().parents[1]
           / 'reorient_behavior' / 'task_node.py').read_text()

    def const(name):
        mm = re.search(r'^%s\s*=\s*([-0-9.]+)' % name, src, re.M)
        assert mm, '%s missing from task_node.py' % name
        return float(mm.group(1))

    eff_left, eff_right = _finger_efforts()
    assert const('FINGER_EFFORT_LEFT_N') == eff_left, (
        'task_node reports the holding hand at %s N, the URDF drives it at %s'
        % (const('FINGER_EFFORT_LEFT_N'), eff_left))
    assert const('FINGER_EFFORT_RIGHT_N') == eff_right, (
        'task_node reports the support hand at %s N, the URDF drives it at %s'
        % (const('FINGER_EFFORT_RIGHT_N'), eff_right))
    assert abs(const('PAD_HALF_LEN') - _pad_half_length()) < 1e-9, (
        'task_node uses a %.0f mm pad half-length, the URDF builds %.0f mm'
        % (const('PAD_HALF_LEN') * 1000, _pad_half_length() * 1000))
    # the EFFECTIVE coefficient is the minimum of the two surfaces, not the pad's
    obj_mu = _object_mu()
    eff = min(_pad_mu(), obj_mu)
    assert abs(const('PAD_MU') - _pad_mu()) < 1e-9, (
        'task_node reports pad mu %.2f, the pads are built at %.2f'
        % (const('PAD_MU'), _pad_mu()))
    assert abs(const('OBJECT_MU') - obj_mu) < 1e-9, (
        'task_node reports object mu %.2f, the models are built at %.2f'
        % (const('OBJECT_MU'), obj_mu))
    assert abs(min(const('PAD_MU'), const('OBJECT_MU')) - eff) < 1e-9, (
        'the reported effective mu must be the MINIMUM of the two surfaces (%.2f), '
        'because that is how Gazebo combines them' % eff)


def _object_mu():
    import pathlib as _pl
    root = _pl.Path(__file__).resolve().parents[2] / 'reorient_gazebo' / 'models'
    mus = set()
    for f in root.glob('*/model.sdf'):
        for v in re.findall(r'<mu>([0-9.]+)</mu>', f.read_text()):
            mus.add(float(v))
    assert len(mus) == 1, 'objects disagree on friction: %s' % mus
    return mus.pop()


def test_the_distal_phalanx_wraps_below_the_object_equator():
    """The fingertips must reach UNDER the widest part of the object.

    THIS IS THE DEFECT EVERY EARLIER JAW SHARED. The object's equator sits grip_dz + LG
    down the finger - 95 mm, and independent of the object's radius, because it lies on
    the floor so r cancels. The rigid plate ends at 110 mm. So it reaches 15 mm past the
    widest point and then runs out, and no amount of ridge, pad length, friction or force
    changes that: a flat pinch on a 90 mm cylinder has about 3 mm of lateral capture and
    cannot get underneath. The 22 Sep run showed the consequence - "left 1/2 touching,
    right 1/2 touching", one finger per hand, the object merely cradled between two palms
    and dropped the moment one opened.

    A hinged second segment curls inward as the hand closes, so the tip reaches below the
    equator WITHOUT extending the rigid plate into the floor, which is the constraint that
    capped every previous attempt at 13.8 mm of clearance. This test asserts the wrap is
    geometrically real: at full curl the tip must reach inside the object's surface at its
    own depth, and still clear the floor.
    """
    xac = (_urdf_dir() / 'arm.xacro').read_text()
    m = re.search(r'name="(\w+)_finger_\$\{fprefix\}_tip_link"', xac)
    assert 'tip_joint' in xac and 'tip_link' in xac, (
        'there is no distal phalanx - the jaw is a flat pinch again, which cannot reach '
        'below the object equator. See this docstring.')

    mlen = re.search(r'<box size="([0-9.]+) 0\.012 [0-9.]+"/>\s*</geometry>\s*'
                     r'</collision>\s*<inertial>\s*<mass value="0\.012"', xac, re.S)
    assert mlen, 'distal segment length not found'
    L = float(mlen.group(1))
    mcurl = re.search(r'<limit lower="0\.0" upper="([0-9.]+)" effort="\$\{finger_effort\}"',
                      xac)
    assert mcurl, 'distal joint limit not found'
    joint_limit = float(mcurl.group(1))

    # THE CURL THAT MATTERS IS THE ONE COMMANDED, not the joint's travel limit. Checking
    # the limit instead evaluated a pose the robot is never asked to reach.
    import pathlib as _pl2
    ac_src = (_pl2.Path(__file__).resolve().parents[1] / 'reorient_behavior'
              / 'arm_commander.py').read_text()
    mcc = re.search(r'^CURL_CLOSED\s*=\s*([0-9.]+)', ac_src, re.M)
    assert mcc, 'CURL_CLOSED missing from arm_commander.py'
    curl_max = float(mcc.group(1))
    assert curl_max <= joint_limit + 1e-9, (
        'the commanded curl %.3f exceeds the joint limit %.3f, so the tips would stall '
        'short of the commanded wrap' % (curl_max, joint_limit))

    R = 0.045
    equator = GRIP_DZ + ik.LG
    wrist_z = R + GRIP_DZ + ik.LG
    face = R - 0.003                      # pad face, pressing 3 mm in
    best = None
    for frac in (0.6, 0.8, 1.0):
        th = curl_max * frac
        below = (col.FINGERTIP_X + L * math.cos(th)) - equator
        inward = L * math.sin(th)
        floor = wrist_z - (col.FINGERTIP_X + L * math.cos(th))
        if below >= R:
            continue
        need = face - math.sqrt(max(0.0, R * R - below * below))
        if inward >= need and floor > 0.004:
            best = (math.degrees(th), below, inward, need, floor)
            break
    assert best, (
        'a %.0f mm distal segment curling to %.0f deg never reaches inside the object '
        'surface while clearing the floor - the wrap is not real'
        % (L * 1000, math.degrees(curl_max)))
    deg, below, inward, need, floor = best
    # more than half the radius below the equator, or it is not meaningfully underneath:
    # a short stub satisfies the reach test trivially because the object is still wide
    # there, which is exactly how a 8 mm stub passed an earlier version of this check
    # AND THE TIP MUST NOT OVER-REACH. This bound was missing, and its absence is what
    # put the tips 5.9 mm inside the object's surface: they pushed it outward until it
    # lifted clear of the flat pads and balanced on the two flaps alone. A wrap that
    # displaces the object is worse than no wrap - it removes the pad contact that carries
    # the load and leaves two narrow lines that cannot resist a tilt.
    surf = math.sqrt(max(0.0, R * R - below * below))
    tip_at = face - inward
    over = surf - tip_at
    assert over <= 0.004, (
        'at %.0f deg of curl the tip sits %.1f mm INSIDE the object surface, which levers '
        'it off the flat pad - the object then rests on the two tips alone'
        % (deg, over * 1000))
    assert over >= 0.0005, (
        'at %.0f deg of curl the tip is %.1f mm short of the surface - it never touches'
        % (deg, -over * 1000))

    assert below > 0.025, (
        'the tip only gets %.0f mm below the equator at %.0f deg of curl - the object is '
        'still %.0f mm wide there, so that is a pinch, not a wrap'
        % (below * 1000, deg, math.sqrt(max(0.0, 0.045 ** 2 - below ** 2)) * 2000))

def test_the_pad_does_not_overhang_the_end_of_the_object():
    """With margin for the tracking error that actually occurs, not a nominal 5 mm.

    The 60 mm pad left 5 mm of object beyond it, and 0.19 rad of wrist error moves the
    hand about 21 mm along the object, so it overhung on every cycle - three quarters on
    the cylinder and a quarter in the air.
    """
    a = _pad_half_length()
    WRIST_ERR = 0.010          # m of axial slop to tolerate at the fingertip
    for name, o in OBJECTS.items():
        s = o['length'] / 2.0 - ch.END_CLEAR
        spare = o['length'] / 2.0 - (s + a)
        assert spare >= WRIST_ERR, (
            '%s: only %.0f mm of object beyond the pad, want at least %.0f mm to absorb '
            'tracking error' % (name, spare * 1000, WRIST_ERR * 1000))


def test_the_distal_curl_is_actually_commanded():
    """A second phalanx that is never driven is decoration.

    This project has shipped dead code twice - regrasp() and weld_rescue_now() were both
    defined, never called, and their absence reported as success. The distal joints are
    the same risk: the URDF can declare them, the controller can list them, and if
    grippers() keeps publishing four values the tips simply never move and the jaw is a
    flat pinch again with extra links.
    """
    import pathlib as _pl
    src = (_pl.Path(__file__).resolve().parents[1]
           / 'reorient_behavior' / 'task_node.py').read_text()
    ac_src = (_pl.Path(__file__).resolve().parents[1]
              / 'reorient_behavior' / 'arm_commander.py').read_text()

    # every gripper publish must carry eight values, not four
    # every gripper publish must carry the curl as well as the closure. Matched by
    # splitting on the call rather than by regex, because the calls span lines.
    chunks = src.split('grip_pub.publish(')[1:]
    assert chunks, 'no gripper publish found'
    for c in chunks:
        head = c[:c.index('time.sleep')] if 'time.sleep' in c else c[:200]
        assert '_curl_for' in head, (
            'a gripper publish sends only the closure, so the distal joints would never '
            'be driven: %s' % ' '.join(head.split())[:90])

    # and the curl must be non-zero when the hand is shut
    mc = re.search(r'^CURL_CLOSED\s*=\s*([0-9.]+)', ac_src, re.M)
    assert mc and float(mc.group(1)) > 0.3, (
        'CURL_CLOSED is %s - the tips would barely move'
        % (mc.group(1) if mc else 'missing'))
    assert 'return 0.0' not in re.search(
        r'def _curl_for.*?(?=\n    def )', src, re.S).group(0).split('span')[-1], (
        '_curl_for() short-circuits to zero, so the curl is never applied')

    # the controller must list all eight joints
    ctl = (_pl.Path(__file__).resolve().parents[2] / 'reorient_description' / 'config'
           / 'controllers.yaml').read_text()
    n = ctl.count('_tip_joint')
    assert n == 4, 'the gripper controller lists %d distal joints, want 4' % n


def test_the_flip_is_impossible_at_4_and_5_dof_and_solvable_at_6():
    """The repeatable proof that the sixth axis is a requirement, not a luxury.

    PROJECT_STATUS.md has always claimed this sweep existed. It did not, until now - the
    document cited a proof that was never written, which is exactly the kind of unbacked
    claim this project has been bitten by elsewhere.

    THE ARGUMENT. Holding an object rigidly with two hands means both position AND
    orientation follow the object:
        hand position(t) = centre + R(t) . (hand position(0) - centre)
        hand rotation(t) = R(t) . hand rotation(0)
    The second line is what kills 4 DOF. Every hand POSITION in the flip is reachable -
    positions were never the problem. The ORIENTATIONS are not: to keep a rigid grip each
    hand's approach axis has to rotate with the object, and a 4-DOF wrist has no axis to
    do it with.

    HOW IT IS TESTED. Solve the real flip waypoints with the full 6-DOF IK, then ask
    whether the answer would still be available with axes removed. A 4-DOF arm has no
    wrist roll (j4) and no tool roll (j6), so it can only reach a pose whose solution
    needs both at zero. A 5-DOF arm adds tool roll, freeing the gripper's spin - which is
    why 5 DOF fixed GRASPING - but the approach direction stays trapped in the arm's
    plane, so j4 must still be zero.
    """
    TOL = math.radians(2.0)          # a missing axis may sit within 2 deg of zero
    rows = []
    for name, o in OBJECTS.items():
        s_end = _s(o)
        R = ik.tool_down_fingers_along(LATERAL)
        for deg in range(0, 91, 10):
            th = ch.FLIP_DIR * math.radians(deg)
            pair = ch._ends([REACH, 0.0, FLIP_Z], LATERAL, s_end, R, theta=th)
            for (p, Rm), sgn in zip(pair, (+1, -1)):
                try:
                    rows.append(ik.solve(p, Rm, sgn))
                except Exception:                                   # noqa: BLE001
                    rows.append(None)
    total = len(rows)
    assert total >= 36, 'the sweep must cover at least 36 configurations, got %d' % total

    solved6 = [q for q in rows if q is not None]
    ok5 = [q for q in solved6 if abs(q[3]) <= TOL]
    ok4 = [q for q in solved6 if abs(q[3]) <= TOL and abs(q[5]) <= TOL]

    assert len(solved6) == total, (
        '6 DOF failed %d of %d flip configurations - the design does not close'
        % (total - len(solved6), total))
    assert len(ok4) == 0, (
        '%d of %d configurations came out reachable with j4 and j6 at zero, so this sweep '
        'no longer demonstrates that 4 DOF is insufficient' % (len(ok4), total))
    assert len(ok5) < total * 0.2, (
        '%d of %d configurations are reachable without wrist roll - the 5-DOF argument '
        'has stopped holding' % (len(ok5), total))

    # and record HOW FAR the missing axes have to travel, so the claim is quantitative
    worst_j4 = max(abs(q[3]) for q in solved6)
    worst_j6 = max(abs(q[5]) for q in solved6)
    assert worst_j4 > math.radians(45), (
        'wrist roll only reaches %.0f deg; if it were genuinely small a 5-DOF arm would '
        'nearly suffice' % math.degrees(worst_j4))
    assert worst_j6 > math.radians(45), (
        'tool roll only reaches %.0f deg' % math.degrees(worst_j6))


def test_nothing_on_the_pad_stands_proud_of_its_face():
    """Pad, suction cup and curled tip must all bear at once.

    THIS IS THE FAULT PATTERN THAT HAS COST THE MOST IN THIS PROJECT, three times in
    different clothing. Anything that reaches further than the flat pad holds the pad OFF
    the object, so the load ends up on whatever protrudes:

      * ridges 6 mm proud, centred wrongly -> one line contact on the upper curve, which
        wedges a cylinder downward out of the grip
      * curled tips reaching 5.9 mm inside the surface -> the bottle lifted clear of the
        pads and balanced on two flaps, then fell as soon as it tilted
      * a suction cup 1 mm proud -> the same thing again, in miniature

    A flush face means the pad carries the load, the cup seals against it, and the tip
    wraps under it, all at the same time.
    """
    xac = (_urdf_dir() / 'arm.xacro').read_text()
    pad_th = {float(v) for v in re.findall(r'<box size="0\.080 ([0-9.]+) [0-9.]+"/>', xac)}
    assert len(pad_th) == 1, 'pads disagree on thickness: %s' % pad_th
    pad_face = pad_th.pop() / 2.0

    cups = re.findall(r'<origin xyz="\$\{RIDGE_X_CUP\} \$\{-faxis \* ([0-9.]+)\} 0"'
                      r'[^>]*/>\s*<geometry><cylinder radius="[0-9.]+" length="([0-9.]+)"',
                      xac)
    assert cups, 'no suction cup found on the finger pads'
    for off, ln in cups:
        face = float(off) + float(ln) / 2.0
        assert face <= pad_face + 1e-9, (
            'the suction cup face sits %.1f mm out against a pad face at %.1f mm - it '
            'stands proud and would hold the flat pad off the object'
            % (face * 1000, pad_face * 1000))


def test_the_fingertips_clear_the_floor_with_the_hand_OPEN():
    """The finger is at its LONGEST when open, and that is when it descends.

    THE FAULT THIS CATCHES, which shipped once. The distal phalanx only curls as the hand
    CLOSES, so while descending onto a floor-lying object the segment is straight and the
    finger is at full extension. A 30 mm segment on a plate ending at 110 mm put the tip at
    exactly 140 mm below the wrist - and the wrist sits 140 mm above the floor, so the tip
    was at ground level with zero clearance. The suite reported 13.8 mm throughout, because
    collision.py only modelled the proximal plate and knew nothing about the segment.

    This is fault E2 from ERROR_CATALOGUE.txt returning by a new route: fingers driven into
    the floor, which reads as failure to converge and as a jerk at pickup.
    """
    R = 0.045
    wrist_z = R + GRIP_DZ + ik.LG
    for lbl, curl in (('open, distal straight', 0.0),
                      ('closed, distal curled', _commanded_curl())):
        gap = wrist_z - col.finger_reach(curl)
        assert gap > 0.005, (
            'fingertips sit %.1f mm from the floor with the hand %s - the descent would '
            'drive them into the ground' % (gap * 1000, lbl))

    # and collision.py must actually model the segment, or every floor number is fiction
    assert hasattr(col, 'DISTAL_L') and col.DISTAL_L > 0, (
        'collision.py has no DISTAL_L, so its floor clearances ignore the distal phalanx')
    xac = (_urdf_dir() / 'arm.xacro').read_text()
    mm = re.search(r'<box size="([0-9.]+) 0\.012 [0-9.]+"/>\s*</geometry>\s*</collision>'
                   r'\s*<inertial>\s*<mass value="0\.012"', xac, re.S)
    assert mm, 'distal segment not found in the URDF'
    assert abs(float(mm.group(1)) - col.DISTAL_L) < 1e-9, (
        'collision.py models a %.0f mm distal segment but the URDF builds %.0f mm'
        % (col.DISTAL_L * 1000, float(mm.group(1)) * 1000))


def _commanded_curl():
    import pathlib as _pl
    t = (_pl.Path(__file__).resolve().parents[1] / 'reorient_behavior'
         / 'arm_commander.py').read_text()
    return float(re.search(r'^CURL_CLOSED\s*=\s*([0-9.]+)', t, re.M).group(1))


def test_the_gripper_parts_do_not_interfere_or_exceed_their_limits():
    """Dimensional cross-check of the gripper as a whole.

    Written after five separate faults of one kind: something added to the finger whose
    downstream consequence was not re-derived - ridges proud of the pad, tips over-reaching,
    a cup 1 mm proud, `close` left sized for a ridge that had been removed, and a distal
    segment that lengthened the finger while collision.py still measured the plate alone.
    Each looked fine because the arithmetic was done on the geometry intended rather than
    the geometry in the file. So this reads the files.
    """
    D = _urdf_dir()
    xac = (D / 'arm.xacro').read_text()
    robot = (D / 'robot.urdf.xacro').read_text()
    ac_src = (_urdf_dir().parents[1] / 'reorient_behavior' / 'reorient_behavior'
              / 'arm_commander.py').read_text()

    def num(pat, src):
        mm = re.search(pat, src, re.M)
        assert mm, 'not found: %s' % pat
        return float(mm.group(1))

    travel = num(r'name="finger_travel"\s+value="([0-9.]+)"', robot)
    lower = num(r'<limit lower="([0-9.]+)" upper="\$\{finger_travel\}"', xac)
    tip_lim = num(r'<limit lower="0\.0" upper="([0-9.]+)" effort="\$\{finger_effort\}"', xac)
    curl = num(r'^CURL_CLOSED\s*=\s*([0-9.]+)', ac_src)
    close = min(o['close'] for o in OBJECTS.values())

    # commands must stay inside the joints' travel
    assert close >= lower, 'close %.4f is below the finger lower limit %.4f' % (close, lower)
    assert OPEN_POS <= travel + 1e-9, (
        'open_pos %.4f OVER-travels the finger limit %.4f' % (OPEN_POS, travel))
    assert curl <= tip_lim + 1e-9, (
        'commanded curl %.3f exceeds the tip joint limit %.3f' % (curl, tip_lim))

    # the suction cup must sit on the pad and not reach the distal hinge
    CUP_X, CUP_R, HINGE_X, PAD_Z = 0.065, 0.015, 0.080, 0.040
    assert CUP_X + CUP_R <= HINGE_X + 1e-9, (
        'the cup reaches x=%.3f, past the distal hinge at %.3f' % (CUP_X + CUP_R, HINGE_X))
    assert CUP_X - CUP_R >= 0.0, 'the cup hangs off the inboard end of the pad'
    assert CUP_R <= PAD_Z / 2 + 1e-9, (
        'the cup is wider than the pad it sits on (%.0f mm vs %.0f mm)'
        % (CUP_R * 2000, PAD_Z * 1000))

    # with the object absent the two curled tips must not close on each other
    import math as _m
    tip_lat = (close - 0.006) - col.DISTAL_L * _m.sin(curl)
    assert 2 * tip_lat > 0.010, (
        'the two curled tips come within %.1f mm of each other with nothing between them'
        % (2 * tip_lat * 1000))


def test_the_curl_is_disabled_for_flat_sided_objects():
    """A flat face must not be wrapped. The pad already bears over its full height.

    THE FAULT THIS CATCHES, measured on the box in Gazebo. The distal curl is sized for a
    ROUND cross-section, whose surface narrows with depth: at 32.7 mm below the mid-height
    a 45 mm cylinder has narrowed to 30.9 mm, so a tip reaching 13.1 mm inward bites 2.0 mm.
    A cuboid does NOT narrow - its face is vertical at 45 mm all the way down - so the same
    tip drives **16.1 mm into the face**. That is the `LOAD CHECK ... wrists 19.0 N ->
    PRESSING ON SOMETHING` and the `0/2 touching` on the box: the flaps held the pads off
    the object and suction carried it in spite of the grasp.

    A flat face needs no wrap anyway. The wrap exists because a flat pad on a CYLINDER is a
    line contact; against a flat face the pad is already an area contact, which is better
    than anything the tip could add.

    Also guards the parse: bool('false') is True, so a config-declared `round: false`
    arriving as a STRING would still have curled. The harness caught that by reporting a
    cuboid as round.
    """
    import pathlib as _pl
    tn = (_pl.Path(__file__).resolve().parents[1] / 'reorient_behavior'
          / 'task_node.py').read_text()
    assert 'curl_this_object' in tn, 'the curl is not shape-gated at all'
    # CHECK THE CALL SITE, not merely that the helper exists. An earlier version of this
    # assertion looked for the string '_as_bool' anywhere in the file, so replacing the
    # call with bool() while leaving the helper defined passed the test - and the harness
    # was what actually caught it, by reporting a cuboid as round.
    assert re.search(r"'round':\s*_as_bool\(", tn), (
        "the round flag is not parsed through _as_bool at its call site, so a config "
        "value arriving as the string 'false' would read as True - bool('false') is True "
        "- and a flat-sided object would have its tips driven into the face")

    cfg = (_pl.Path(__file__).resolve().parents[1] / 'config' / 'objects.yaml').read_text()
    for name, o in OBJECTS.items():
        blk = re.search(rf'^    {name}:\n((?:      .+\n)+)', cfg, re.M)
        assert blk, f'{name} missing from the config'
        mr = re.search(r'^\s*round:\s*(\w+)', blk.group(1), re.M)
        assert mr, f'{name} does not declare its cross-section in the config'
        declared = mr.group(1).strip().lower() == 'true'
        assert declared == bool(o['round']), (
            f'{name}: config says round={mr.group(1)} but this suite says {o["round"]}')

    # and the arithmetic: a flat face at full curl would be gouged
    import math as _m
    R = 0.045
    below = col.finger_reach(_commanded_curl()) - (GRIP_DZ + ik.LG)
    inward = col.DISTAL_L * _m.sin(_commanded_curl())
    flat_bite = R - (0.042 - inward)
    round_bite = _m.sqrt(max(0.0, R * R - below * below)) - (0.042 - inward)
    assert round_bite <= 0.004, 'the round bite has drifted out of band'
    assert flat_bite > 0.010, (
        'a flat face would only be bitten %.1f mm at full curl, so this test is no longer '
        'demonstrating why flat objects must be excluded' % (flat_bite * 1000))


# Self-collision now lives in collision.py as the SINGLE implementation. Four
# ad-hoc copies existed at one point, three of them wrong in different ways -
# see the note above collision.self_clearance().

def test_self_collision_is_measured_and_its_state_is_known():
    """KNOWN OPEN FAULT - the finger intersects its own forearm during the flip.

    collision.py checks arm-against-arm, floor, base and mast. It has NEVER checked an arm
    against ITSELF, which is why this went undetected through every run. The operator saw
    it: "when the left gripper tries to go into horizontal mode it collides with the link
    the wrist is attached to".

    Bracketed, because a circular capsule around a flat plate over-reports by up to 20 mm:

        flip    capsule bound   plate bound
          0       + 7.9 mm       +12.5 mm    clear
         30       - 2.2 mm       + 2.4 mm    uncertain
         60       -14.4 mm       - 9.8 mm    REAL COLLISION
         90       -26.0 mm       -21.4 mm    REAL COLLISION

    Even on the OPTIMISTIC bound it is negative from 60 deg, so this is a genuine
    geometric fault and not a modelling artefact. It is shallow - the finger presses on its
    own forearm rather than blocking the motion - which is why runs still completed.

    THIS TEST DOES NOT ASSERT THE FAULT AWAY. It pins the measurement so the fault cannot
    be forgotten and so a fix can be shown to work. Tighten the bound below to a positive
    number once the geometry is changed.
    """
    R = ik.tool_down_fingers_along(LATERAL)
    s = _s(OBJECTS['bottle'])
    worst_opt = 9.9
    for deg in (0, 30, 60, 70, 80, 90):
        l, _ = ch._ends([REACH, 0.0, FLIP_Z], LATERAL, s, R,
                        theta=ch.FLIP_DIR * math.radians(deg))
        q = ik.solve(l[0], l[1], +1)
        o, _who = col.self_clearance(
            col.arm_capsules(q, +1, OBJECTS['bottle']['close']), optimistic=True)
        worst_opt = min(worst_opt, o)

    KNOWN = -0.022          # measured worst optimistic bound, at 90 deg
    assert worst_opt >= KNOWN, (
        'self-collision is WORSE than the recorded known fault: %.1f mm against %.1f mm. '
        'Something has made it worse - do not just move this bound'
        % (worst_opt * 1000, KNOWN * 1000))
    assert worst_opt < 0.0, (
        'self-collision now measures %.1f mm, which is CLEAR - the fault appears fixed. '
        'Raise the bound to a positive margin and delete this message.'
        % (worst_opt * 1000))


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
    for name, o in OBJECTS.items():
        w, d, at = col.check_waypoints(_cycle(o), finger_pos=o['close'])
        print('%-7s worst clearance %+.4f m (%s) | arm-arm %+.3f floor %+.3f '
              'base %+.3f' % (name, w, d['worst_name'], d['arm_arm'],
                              d['floor'], d['base']))
    print('flip station: reach %.2f, height %.2f, welded hand on top: %s'
          % (REACH, FLIP_Z, all(ch.left_ends_on_top(LATERAL, _s(o), FLIP_Z)
                                for o in OBJECTS.values())))
    sys.exit(1 if fails else 0)