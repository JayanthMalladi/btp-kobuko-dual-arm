"""The numbers behind MASS_BUDGET_7DOF.md, Part 4 - reproducible, every assumption stated.

    python3 mass_budget_7dof.py

The earlier parts of the budget quote tipping margins whose calculation was never kept, so
they could not be checked or updated. This script is the calculation: a mass model of the real
(option B) robot, placed at the joint positions of the ACTUAL poses the code commands - parked,
the look pose, and every waypoint of a planned stand-up, from the shared planner itself - and
the static and driving tipping margins, joint torques and payload that follow.

It imports the robot's own kinematics and planner from reorient-7dof, so if the geometry
changes, the numbers change with it.
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, 'reorient-7dof', 'src', 'reorient_behavior'))

from reorient_behavior import choreography as ch       # noqa: E402
from reorient_behavior import collision as col         # noqa: E402
from reorient_behavior import ik                       # noqa: E402

sys.path.insert(0, os.path.join(HERE, 'navigate-7dof', 'src', 'navigate_behavior'))
from navigate_behavior.looking import LOOK_LEFT, LOOK_RIGHT   # noqa: E402

G = 9.81

# ---------------------------------------------------------------- the mass model
# ONE ARM, option B of section 4 (7 DOF): 1.53 kg. Where each part sits on the arm.
ARM_PARTS = [
    # (name, kg, where)  where: 'mount' riser foot on the deck, 'shoulder', 'upper' (mid L1),
    # 'elbow', 'fore' (mid L2), 'wrist', 'hand' (the grasp point)
    ('j1 yaw actuator, XM540', 0.165, 'mount'),
    ('riser', 0.050, 'mount'),
    ('j2 pitch actuator, XM540', 0.165, 'shoulder'),
    ('j2b roll actuator XM540 + yoke', 0.205, 'shoulder'),
    ('upper arm, 180 mm', 0.100, 'upper'),
    ('j3 elbow actuator, XM540', 0.165, 'elbow'),
    ('cabling', 0.064, 'elbow'),
    ('forearm, 180 mm metal', 0.080, 'fore'),
    ('j4-j6 wrist actuators, 3 x XM430', 0.246, 'wrist'),
    ('hand: palm, fingers, pads, 2 cups', 0.290, 'hand'),
]
ARM_KG = sum(m for _n, m, _w in ARM_PARTS)

# EVERYTHING ELSE ON THE DECK. The first two lines are what section 7 counted; the rest it
# did not, and they sit on the same 5 kg rating.
DECK = [
    # (name, kg, x, z, counted in section 7)
    ('mount plate', 0.45, 0.0, 0.140, True),
    ('electronics and wiring', 0.30, 0.0, 0.100, True),
    ('sensor mast: 2 rods, crossbar, camera boom', 0.30, -0.10, 0.420, False),
    ('2D LiDAR (RPLIDAR A1 class)', 0.17, -0.10, 0.680, False),
    ('mast camera + workspace camera', 0.12, -0.02, 0.520, False),
    ('suction: pump, 2 valves, tubing', 0.15, -0.05, 0.100, False),
]
KOBUKI = ('Kobuki base, battery included', 2.35, 0.0, 0.055)   # its own, not payload
RATED_PAYLOAD = 5.0

# THE SUPPORT POLYGON: drive wheels on the axle (x = 0), casters at x = +/-0.150, 19 mm radius.
# The contact is under the caster's centre, so the limits are +/-0.150 - kept at the 140 mm
# section 11 used, for 10 mm of margin against the caster's play.
FRONT, REAR = 0.140, -0.140

OBJECTS = {'bottle': 0.45, 'can': 0.35, 'box': 0.50}   # the task's objects, as configured


def arm_points(q, side):
    """Where each mass location of one arm is, in the base frame, at joint angles q."""
    fr = col.link_frames(q, side)

    def origin(link):
        return fr[link][1]
    sh = origin('upper_arm')
    el = origin('forearm')
    wr = origin('wrist_roll')
    hand, _R = ik.fk(q, side)
    mount = origin('shoulder')
    return {'mount': (mount[0], mount[1], mount[2] + 0.05), 'shoulder': sh,
            'upper': tuple((a + b) / 2 for a, b in zip(sh, el)), 'elbow': el,
            'fore': tuple((a + b) / 2 for a, b in zip(el, wr)), 'wrist': wr, 'hand': hand}


def com(ql, qr, held=None, deck=DECK, kobuki=True):
    """The whole robot's centre of mass (x, z) and its mass; ``held`` = (kg, (x, y, z))."""
    m = sx = sz = 0.0
    items = [(kg, x, z) for _n, kg, x, z, _c in deck]
    if kobuki:
        items.append((KOBUKI[1], KOBUKI[2], KOBUKI[3]))
    for q, side in ((ql, +1), (qr, -1)):
        pts = arm_points(q, side)
        for _n, kg, where in ARM_PARTS:
            p = pts[where]
            items.append((kg, p[0], p[2]))
    if held:
        kg, p = held
        items.append((kg, p[0], p[2]))
    for kg, x, z in items:
        m += kg
        sx += kg * x
        sz += kg * z
    return sx / m, sz / m, m


def tip_accel(x, z):
    """Braking deceleration (forward tip) and acceleration (backward tip) that lift a wheel."""
    return G * (FRONT - x) / z, G * (x - REAR) / z


def stand_up_poses(name='box'):
    """Every waypoint of the stand-up the node plans, with where the held object is."""
    L = {'bottle': 0.24, 'can': 0.20, 'box': 0.22}[name]
    ucz = L / 2
    s = ch.grip_half_separation(L)
    legs = ch.cycle_legs((0.30, 0.0), 0.045, ucz, math.pi / 2, s, ch.FLIP_Z, ch.HOVER_DZ,
                         ch.PLACE_DROP, 0.045, 0.0)
    flat = [w for _, leg in legs for w in leg]
    fp, obs, wide = ch.plan_inputs(legs, 0.048, 0.065, [], [], [], [])
    QL, QR = col.solve_path(flat, finger_pos=fp, seed_l=ch.TRAVEL_LEFT, seed_r=ch.TRAVEL_RIGHT,
                            obstacles=obs, pin_start=True,
                            pin_end=(ch.TRAVEL_LEFT, ch.TRAVEL_RIGHT), wide=wide)
    names = [n for n, leg in legs for _ in leg]
    out = []
    for i, ((pl, _Rl), (pr, _Rr)) in enumerate(flat):
        held = names[i] in ch.CARRY_LEGS
        centre = tuple((a + b) / 2 for a, b in zip(pl, pr))
        out.append((names[i], QL[i], QR[i], centre if held else None))
    return out


def full_extension():
    """Both arms straight out ahead at shoulder height - the pose section 11 worried about."""
    q = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]              # all zero: straight out, horizontal
    ql, qr = list(q), list(q)
    return ql, qr


def main():
    print('=' * 78)
    print('MASS INVENTORY (option B, 7 DOF)')
    print('=' * 78)
    print(f'  one arm {ARM_KG:.3f} kg, the pair {2 * ARM_KG:.3f} kg')
    counted = 2 * ARM_KG + sum(kg for _n, kg, _x, _z, c in DECK if c)
    extra = sum(kg for _n, kg, _x, _z, c in DECK if not c)
    for n, kg, _x, _z, c in DECK:
        print(f'  {n:44s} {kg:5.2f} kg' + ('' if c else '   <- NOT in section 7'))
    print(f'  section 7 mechanism x1        {counted:.2f} kg -> payload left '
          f'{RATED_PAYLOAD - counted:.2f} kg')
    print(f'  with the mast, sensors, suction {counted + extra:.2f} kg -> payload left '
          f'{RATED_PAYLOAD - counted - extra:.2f} kg')
    for o, kg in OBJECTS.items():
        print(f'    holding the {o:6s} ({kg:.2f} kg): on the deck {counted + extra + kg:.2f} kg '
              f'of {RATED_PAYLOAD:.1f}')

    print()
    print('=' * 78)
    print('CENTRE OF MASS AND TIPPING, the whole robot (Kobuki included)')
    print('=' * 78)
    rows = []
    x, z, m = com(ch.TRAVEL_LEFT, ch.TRAVEL_RIGHT)
    rows.append(('parked, arms folded (driving)', x, z))
    x, z, m = com(LOOK_LEFT, LOOK_RIGHT)
    rows.append(('look pose (arms out of the cameras)', x, z))
    worst = None
    for leg, ql, qr, held in stand_up_poses('box'):
        x, z, _m = com(ql, qr, (OBJECTS['box'], held) if held else None)
        if worst is None or x > worst[1]:
            worst = (f'stand-up, worst waypoint ({leg} leg, box held)', x, z)
    rows.append(worst)
    ql, qr = full_extension()
    hand = ik.fk(ql, +1)[0]
    x, z, _m = com(ql, qr, (OBJECTS['box'], (hand[0], 0.0, hand[2])))
    rows.append((f'full extension, box held (hands at x {hand[0]:.2f})', x, z))
    x, z, _m = com(ql, qr)
    rows.append(('full extension, empty', x, z))
    print(f'  total mass {m:.2f} kg; support polygon x {REAR:+.3f} .. {FRONT:+.3f} m')
    for label, x, z in rows:
        brake, accel = tip_accel(x, z)
        print(f'  {label:52s} CoM x {x * 1000:+6.1f} mm z {z * 1000:5.0f} mm | '
              f'static margin {(FRONT - x) * 1000:+6.1f} mm | tips braking at '
              f'{brake:5.2f} m/s^2, accelerating at {accel:5.2f}')

    print()
    print('=' * 78)
    print('JOINT TORQUE, one arm holding the WHOLE object at full extension (worst case)')
    print('=' * 78)
    for o, kg in OBJECTS.items():
        # moment arms as section 3: shoulder 0.430, elbow 0.250, roll 0.250, wrist 0.070
        hand = 0.290
        sh = G * (hand + kg) * 0.430 + G * 0.246 * 0.360 + G * 0.080 * 0.270 \
            + G * (0.165 + 0.064) * 0.180 + G * 0.100 * 0.090
        el = G * (hand + kg) * 0.250 + G * 0.246 * 0.180 + G * 0.080 * 0.090
        roll = G * (0.25 * 0.090 + (hand + kg) * 0.250)
        wr = G * (hand + kg) * 0.070
        print(f'  {o:6s} {kg:.2f} kg: shoulder {sh:4.2f}  elbow {el:4.2f}  roll {roll:4.2f}  '
              f'wrist {wr:4.2f} N.m  (XM540 continuous 3.53, XM430 1.37)')


if __name__ == '__main__':
    main()
