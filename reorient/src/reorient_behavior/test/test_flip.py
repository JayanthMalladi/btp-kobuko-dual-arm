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
PAD_REACH = 0.012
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
    'bottle': dict(cz=0.045, upright_cz=0.120, length=0.240, close=0.054,
                   azimuth=0.0, axis_yaw=75.0, half_width=0.045,
                   round=True, mass=0.45),
    'box': dict(cz=0.045, upright_cz=0.110, length=0.220, close=0.054,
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



def test_one_hand_can_hold_it_from_the_handover_to_the_floor():
    """After the lower hand lets go, the remaining hand must out-torque gravity.

    THE MISDIAGNOSIS THIS PREVENTS, which cost most of a session. The requirement was
    computed for a HORIZONTAL object - m*g*half_length = 0.375 N.m - found to be 4.2x
    beyond a flat pad, and a jaw redesign, a doubled finger effort and a planned
    centre-regrasp refactor were all aimed at closing that gap. But the object is never
    horizontal in one hand. The gravity lever arm is

        | half_length * cos(theta) - grip_dz * sin(theta) |

    which COLLAPSES as the object comes upright: 85 mm at 0 deg, 20.8 mm at the 60 deg
    handover, and exactly zero at 73.6 deg where the centre of mass hangs directly under
    the grip. The real requirement at the handover was 0.092 N.m, not 0.375.

    What actually dropped the object was the margin being 0.98x - a flat pad at 3 N gives
    0.090 N.m against that 0.092 - dead even. Not a 4.2x deficit. This guard therefore
    evaluates the WHOLE single-handed phase, from the handover angle to upright, so the
    requirement can never again be quoted from the one pose that does not occur.
    """
    import pathlib as _pl
    here = _pl.Path(__file__).resolve()
    xac = (here.parents[2] / 'reorient_description' / 'urdf'
           / 'arm.xacro').read_text()
    # read the behaviour constants as TEXT: importing task_node needs rclpy, which only
    # the harness stubs, and a guard must not depend on the stub to run
    tnsrc = (here.parents[1] / 'reorient_behavior' / 'task_node.py').read_text()

    def const(name):
        m = re.search(r'^%s\s*=\s*([-0-9.]+)' % name, tnsrc, re.M)
        assert m, f'{name} missing from task_node.py'
        return float(m.group(1))

    finger_effort_n, friction_mu = const('FINGER_EFFORT_N'), const('FRICTION_MU')
    ridge_w_tn = const('RIDGE_W')

    def prop(name):
        m = re.search(r'name="%s"\s+value="([-0-9.]+)"' % name, xac)
        assert m, f'{name} missing from arm.xacro'
        return float(m.group(1))

    ridge_w, ridge_x = prop('RIDGE_W'), prop('RIDGE_X')
    eff = re.findall(r'<limit lower="0.008"[^>]*effort="([0-9.]+)"', xac)
    assert eff, 'finger joint effort limit not found in arm.xacro'
    effort = float(eff[0])
    assert abs(effort - finger_effort_n) < 1e-9, (
        f'arm.xacro drives the fingers at {effort} N but task_node reports '
        f'FINGER_EFFORT_N = {finger_effort_n}. The GRASP QUALITY line would lie.')

    # The ridges must straddle the object's equator, which sits grip_dz + LG down the
    # finger for ANY object radius - r cancels, because the object lies on the floor.
    equator = GRIP_DZ + ik.LG
    assert abs(ridge_x + 0.030 - equator) < 0.011, (
        f'the ridges are centred {(ridge_x + 0.030)*1000:.0f} mm down the finger but the '
        f'object equator is at {equator*1000:.0f} mm. Contact would sit off the widest '
        f'point, on the upper curve, which wedges the object DOWNWARD out of the grip')
    assert ridge_x + ridge_w + 0.030 <= col.FINGERTIP_X + 1e-9, (
        f'the lower ridge at {(ridge_x+ridge_w+0.030)*1000:.0f} mm hangs off a plate that '
        f'ends at {col.FINGERTIP_X*1000:.0f} mm - it would contact nothing')

    assert abs(ridge_w_tn - ridge_w) < 1e-9, (
        f'arm.xacro builds the ridges at RIDGE_W = {ridge_w} but task_node reports '
        f'{ridge_w_tn}. The ONE-HAND TORQUE line would report a margin the hardware '
        f'does not have.')

    avail = friction_mu * 2 * effort * ridge_w       # two ridge lines per finger pair
    worst, worst_at = 0.0, None
    start = math.degrees(ch.FLIP_HANDOVER)
    for i in range(0, 101):
        deg = start + (90.0 - start) * i / 100.0
        th = math.radians(deg)
        for name, o in OBJECTS.items():
            half = o['length'] / 2.0 - ch.END_CLEAR
            need = o.get('mass', 0.45) * 9.81 * abs(half * math.cos(th)
                                                    - GRIP_DZ * math.sin(th))
            if need > worst:
                worst, worst_at = need, (name, deg)
    assert worst > 0.0, 'the requirement computed as zero - the sweep did not run'
    assert avail >= 1.5 * worst, (
        f'one hand provides {avail:.3f} N.m but needs {worst:.3f} N.m at {worst_at[1]:.0f} '
        f'deg carrying the {worst_at[0]} - margin {avail/worst:.2f}x, below the 1.5x '
        f'minimum. A flat pad at 3 N gives 0.090 N.m, which is what dropped it before')


def test_the_arm_xacro_divergence_from_the_other_sections_is_deliberate():
    """reorient's gripper is intentionally not the one the other five sections use.

    THE DECISION THIS RECORDS. reorient needs a jaw that resists rotation about the
    object's own axis, because one hand carries the object alone from the handover to the
    floor. The other five sections never do that, so they keep the flat pad at 3 N. The
    two geometries are therefore allowed to differ - but the difference must be
    DELIBERATE and visible, not drift, which is what it looked like when the only thing
    tracking it was a manual md5 sweep in somebody's shell history.

    The jaw is NOT yet confirmed in Gazebo. Until it is, porting it into pick-place would
    put the one section known to work at risk for an unproven change, so the divergence
    stands. When a Gazebo run confirms it, port it and delete this test.
    """
    import pathlib as _pl
    mine = (_pl.Path(__file__).resolve().parents[2]
            / 'reorient_description' / 'urdf' / 'arm.xacro').read_text()

    # reorient must have the ridged jaw at 6 N
    # match the DECLARATIONS, not the substring: the ${RIDGE_X - RIDGE_W} references
    # keep the bare names present even after a property is renamed away, which made an
    # earlier version of this assertion pass with the jaw effectively deleted
    for prop in ('RIDGE_W', 'RIDGE_X'):
        assert re.search(r'<xacro:property\s+name="%s"\s+value=' % prop, mine), (
            f"reorient's arm.xacro no longer declares {prop} - the single-handed phase "
            f"relies on the ridged jaw")
    assert re.search(r'<limit lower="0.008"[^>]*effort="6.0"', mine), (
        "reorient's fingers are no longer driven at 6 N")

    # if the sibling sections are present (they are absent from the shipped zip),
    # they must agree with each other and differ from this one
    root = _pl.Path(__file__).resolve().parents[4]
    siblings = {}
    for sec in ('pick-place', 'faster-pick-place', 'perceive', 'navigate', 'final'):
        for cand in (root / sec).glob('src/*_description/urdf/arm.xacro'):
            siblings[sec] = cand.read_text()
    if not siblings:
        return                      # shipped in isolation; nothing to compare against

    assert len(set(siblings.values())) == 1, (
        'the other sections no longer share one arm.xacro: ' +
        ', '.join(sorted(siblings)) + ' differ among themselves, which is real drift')
    other = next(iter(siblings.values()))
    assert other != mine, (
        'reorient and the other sections now match. If the jaw was deliberately ported, '
        'that is the goal - delete this test. If they converged by accident, reorient '
        'has lost its jaw')
    assert 'RIDGE_W' not in other, (
        'the other sections have gained the ridge geometry. If that was a deliberate '
        'port, re-verify pick-place (60 checks, harness 9/9) and delete this test')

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