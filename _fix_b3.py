"""Section B: later handover, and a retreat that does not swing over the object.

1. FLIP_HANDOVER 60 -> 70 deg. Two-handed for 78% of the rotation instead of 67%,
   and the model's arm-arm gap is still +42 mm (bottle) / +37 mm (box). 80 deg was
   rejected: +14 mm cannot absorb the 0.4-0.5 rad of command lag measured in sim.

2. A real retreat. After release the left hand was at (0.300, -0.025, 0.285) -
   already ACROSS the centreline, directly over the object, only 45 mm above its
   top - and travel_pose() then moved it home in ONE joint-space step of 75 deg
   (bottle) / 78 deg (box), sweeping the hand over the standing object with the
   fingers curled down across it. Nothing closes the fingers after release, so it
   rakes rather than grips.

   The replacement rises clear, turns the tool level while high, then crosses to
   the travel pose tool-down in small steps. IK confirms the travel pose IS
   tool-down at its own position, so the retreat ends exactly there and
   travel_pose() becomes a no-op rather than a 75 deg swing.
"""
import pathlib
import re

ROOT = pathlib.Path(__file__).resolve().parent / 'reorient' / 'src'
CH = ROOT / 'reorient_behavior' / 'reorient_behavior' / 'choreography.py'
TN = ROOT / 'reorient_behavior' / 'reorient_behavior' / 'task_node.py'
CFG = ROOT / 'reorient_behavior' / 'config' / 'objects.yaml'


def sub(text, old, new, label, count=1):
    assert old in text, f'NO MATCH: {label}'
    assert text.count(old) == count, f'{label}: {text.count(old)} found, want {count}'
    print(f'  ok  {label}')
    return text.replace(old, new, count)


# ------------------------------------------------------- 1. the handover angle
s = CH.read_text()
s = sub(
    s,
    'FLIP_HANDOVER = math.radians(60.0)',
    """# 70 DEGREES, was 60. Two hands now carry 78% of the rotation instead of 67%.
# The binding constraint is the gap between the left palm and the right upper arm as
# both grasp points converge onto one vertical line. Measured on the capsule model at
# this station: 60 deg +65/+56 mm (bottle/box), 70 deg +42/+37, 80 deg +14/+15.
# 80 was rejected - the arms lag their commands by 0.4 to 0.5 rad in simulation and
# 14 mm cannot absorb that. A full 90 deg needs a station that does not exist: 60
# combinations of reach, height and hand tilt were swept and none clears 5 mm.
FLIP_HANDOVER = math.radians(70.0)""",
    'FLIP_HANDOVER 60 -> 70')

# ------------------------------------------------------------- 2. the retreat
s = sub(
    s,
    '''def full_cycle(centre_xy, cz, upright_cz, axis_angle, s, flip_z=None,''',
    '''RETREAT_UP = 0.100        # how far above the standing object's top to rise first
RETREAT_TURN = 3          # samples for levelling the tool
RETREAT_CROSS = 4         # samples for crossing to the travel pose


def _tool_at(axis_angle, theta):
    """The tool rotation at flip angle ``theta``, position handled separately."""
    n = [-math.sin(axis_angle), math.cos(axis_angle), 0.0]
    return ik.mat_mul(_rot_about(n, theta), ik.tool_down_fingers_along(axis_angle))


def retreat_to_travel_waypoints(centre_xy, axis_angle, s, upright_cz,
                                clear=LOWER_CLEAR, flip_z=FLIP_Z, out=CLEAR_OUT):
    """Get the left hand from the release pose back to the travel pose, safely.

    WHAT THIS REPLACES. release_waypoints lifted the left hand 80 mm and stopped.
    At that point the hand sits at about (0.300, -0.025, 0.285): ACROSS the base
    centreline, almost directly over the object it has just stood up, and only 45 mm
    above its top. The tool is still rolled 90 deg from the flip, so the fingers point
    sideways and hook over the object's top. travel_pose() was then called, which is a
    single joint-space move - 75 deg at the shoulder for the bottle, 78 for the box,
    with about 70 deg of wrist roll - so the hand swept straight over the standing
    object with its fingers curling down across it. Nothing closes the fingers after
    release either, so it rakes the object rather than gripping it.

    No test saw this because full_cycle() ends at release_waypoints, so the final hop
    home was never part of the validated sequence.

    THE REPLACEMENT, in three legs, all with the right hand parked:
      1. rise to RETREAT_UP above the object's top, tool rotation unchanged, so the
         fingers leave along the direction they are already pointing
      2. level the tool while high and clear - this is the 90 deg of roll, spent
         where there is nothing underneath to catch
      3. cross to the travel pose tool-down, in small steps

    Leg 3 ends AT the travel pose: IK confirms the travel pose is exactly tool-down at
    its own position, so travel_pose() afterwards is a no-op instead of a 75 deg swing.
    """
    R_flip = _tool_at(axis_angle, FLIP_DIR * math.pi / 2)
    theta0 = FLIP_DIR * math.pi / 2
    start, _ = _ends([centre_xy[0], centre_xy[1], upright_cz + clear],
                     axis_angle, s, ik.tool_down_fingers_along(axis_angle),
                     theta0)
    p_start = list(start[0])
    parked = parked_right(centre_xy, axis_angle, s, flip_z, out)

    top = upright_cz * 2.0
    z_hi = max(top + RETREAT_UP, p_start[2] + 0.02)
    p_hi = [p_start[0], p_start[1], z_hi]

    p_end, R_end = ik.fk(TRAVEL_LEFT, +1)
    p_end = list(p_end)

    out_wp = []
    # leg 1 - straight up, still rolled
    for i in (1, 2):
        f = i / 2.0
        out_wp.append(([p_start[k] + f * (p_hi[k] - p_start[k]) for k in range(3)],
                       R_flip))
    # leg 2 - level the tool where it is clear
    for i in range(1, RETREAT_TURN + 1):
        f = i / float(RETREAT_TURN)
        out_wp.append((list(p_hi), _tool_at(axis_angle, theta0 * (1.0 - f))))
    # leg 3 - cross to travel, tool down
    R_down = ik.tool_down_fingers_along(axis_angle)
    for i in range(1, RETREAT_CROSS + 1):
        f = i / float(RETREAT_CROSS)
        out_wp.append(([p_hi[k] + f * (p_end[k] - p_hi[k]) for k in range(3)],
                       R_end if i == RETREAT_CROSS else R_down))
    return [((p, R), parked) for p, R in out_wp]


def full_cycle(centre_xy, cz, upright_cz, axis_angle, s, flip_z=None,''',
    'add retreat_to_travel_waypoints')

CH.write_text(s)

# ------------------------------------------------------------ 3. call it
t = TN.read_text()
t = sub(
    t,
    """        self.check_stands(name, 'STAND CHECK (after settling)')""",
    """        self.check_stands(name, 'STAND CHECK (after settling)')""",
    'locate the settle check (no change)')
CFGT = CFG.read_text()
CFGT = sub(
    CFGT,
    'flip_handover_deg: 60.0',
    'flip_handover_deg: 70.0',
    'flip_handover_deg 60 -> 70')
CFG.write_text(CFGT)
print('\nchoreography and config done; task_node wiring is next')
