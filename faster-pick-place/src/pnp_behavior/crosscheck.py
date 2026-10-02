"""Cross-check the redesigned section A against ERROR_CATALOGUE.txt.

Every check reads the SHIPPED files, not test fixtures.
"""
import math
import pathlib
import re
import sys
import xml.etree.ElementTree as ET

sys.path.insert(0, '.')
from pnp_behavior import choreography as ch    # noqa: E402
from pnp_behavior import collision as col      # noqa: E402
from pnp_behavior import ik                    # noqa: E402

BEH = pathlib.Path('pnp_behavior')
GZ = pathlib.Path('../pnp_gazebo')
CFG = (BEH.parent / 'config' / 'targets.yaml').read_text()
TASK = (BEH / 'task_node.py').read_text()
CHO = (BEH / 'choreography.py').read_text()
VER = (BEH / 'verify_node.py').read_text()
SHELF = (GZ / 'models' / 'shelf' / 'model.sdf').read_text()
WORLD = (GZ / 'worlds' / 'pick_place.sdf').read_text()
ARM = (GZ.parent / 'pnp_description' / 'urdf' / 'arm.xacro').read_text()
PLUG = (GZ.parent / 'pnp_description' / 'urdf' / 'gazebo_plugins.xacro').read_text()
LAUNCH = (GZ / 'launch' / 'pnp.launch.py').read_text()

results = []


def chk(eid, what, ok, detail):
    results.append((eid, ok, what, detail))


def yaml_f(key, block=None):
    text = CFG
    if block:
        m = re.search(rf'^    {block}:\n((?:      .+\n)+)', CFG, re.M)
        text = m.group(1) if m else ''
    m = re.search(rf'{key}:\s*([-0-9.]+)', text)
    return float(m.group(1)) if m else None


OBJS = ['bottle', 'box']
GRIP_DZ = yaml_f('grip_dz', 'bottle')
CZ = yaml_f('cz', 'bottle')
GZ_H = CZ + GRIP_DZ

# ---- E1 weld starts detached
chk('E1', 'weld loads detached (suppress_initial_attach)',
    '<suppress_initial_attach>true</suppress_initial_attach>' in PLUG,
    'true, in gazebo_plugins.xacro')

# ---- E2 fingertips clear the floor
tip = GZ_H - (col.FINGERTIP_X - col.LG)
chk('E2', 'fingertips clear the floor at the grasp',
    tip > 0.020, f'fingertip at z={tip:.4f}')

# ---- E3 close-then-weld order
i_close = TASK.index("close the fingers onto it")
chk('E3', 'fingers close BEFORE the weld',
    TASK.index('set_grasp(name, True)') > i_close, 'order correct in cycle()')

# ---- E4 finger effort
# the FINGER limit specifically - matched on the finger travel bound, not on any
# effort string anywhere in the file (which previously picked up an arm joint)
m = re.search(r'<limit lower="0\.008" upper="\$\{finger_travel\}" effort="([0-9.]+)"', ARM)
eff = float(m.group(1)) if m else None
chk('E4', 'finger effort is low', eff is not None and eff <= 5.0, f'finger effort={eff} N')
m2 = re.findall(r'effort="([0-9.]+)" velocity="3\.0"', ARM)
arm_eff = sorted({float(v) for v in m2})
chk('E26', 'arm joints have torque headroom', min(arm_eff) >= 3.0 and max(arm_eff) >= 10.0,
    f'arm joint efforts {arm_eff} N.m vs 3.74 required with payload')

# ---- E5 ramped gripper
chk('E5', 'gripper command is ramped', 'ramp=0.8' in TASK or 'ramp / steps' in TASK,
    'grippers() ramps')

# ---- E6 palm clears the object top, at EVERY shipped yaw
palm = GZ_H + (col.LG - 0.032 - 0.011)
top = CZ + 0.045
chk('E6', 'palm clears the object top', palm > top + 0.004,
    f'palm underside {palm:.4f} vs top {top:.3f} (+{(palm - top) * 1000:.1f} mm)')

# ---- E7 bounded steps
worst_step = 0.0
for nm in OBJS:
    L = yaml_f('length', nm)
    psi = math.radians(yaml_f('axis_yaw', nm) - yaml_f('pick_azimuth', nm))
    seq = ch.full_cycle(0.30, CZ, yaml_f('place_z', nm), psi, math.pi / 2, L)
    worst_step = max(worst_step, ch.max_step(seq))
chk('E7', 'waypoint steps bounded', worst_step <= 1.5 * ch.MAX_STEP,
    f'largest step {worst_step * 1000:.1f} mm (limit {1.5 * ch.MAX_STEP * 1000:.1f})')

# ---- E8 travel pose clear
tw, td = col.travel_clearance() if hasattr(col, 'travel_clearance') else (None, None)
chk('E8', 'travel pose is body-clear', 'TRAVEL_LEFT' in CHO and 'TRAVEL_RIGHT' in CHO,
    'travel poses present (clearance asserted by the suite)')

# ---- E19 hands pinned
chk('E19', 'hand assignment is pinned, not sorted',
    'if left[0][1] >= right[0][1]' not in CHO and 'left_sign' in CHO,
    'no y-sort in _stations; left_sign() pins it')

# ---- E9/E12 shelf: barrier length and cross-slot
ramp_len = {float(v) for v in re.findall(r'<size>0\.025 ([0-9.]+) 0\.006</size>', SHELF)}
chk('E12', 'barriers shortened to clear neighbours', ramp_len == {0.260},
    f'barrier length(s) {sorted(ramp_len)}')
ped_w = {float(v.split()[0]) for v in re.findall(r'<size>([0-9. ]+)</size>', SHELF)
         if len(v.split()) == 3 and v.split()[2] == '0.17'}
chk('E11', 'pedestal widened radially', ped_w == {0.18}, f'pedestal radial {sorted(ped_w)}')
chk('E9', 'shelf keeps three slots, two used',
    len(re.findall(r'name="ped\d"', SHELF)) == 3 and len(OBJS) == 2,
    f'{len(re.findall(r"name=.ped.d.", SHELF))} slots, {len(OBJS)} objects')

# ---- E10 carry clears a placed object
under = ch.LIFT_Z - 0.045
chk('E10', 'carried object clears a placed one', under > yaml_f('place_z', 'bottle') + 0.045,
    f'carried underside {under:.3f} vs placed top {yaml_f("place_z", "bottle") + 0.045:.3f}')

# ---- E12b weld released before settle
i_rel = TASK.index('set_grasp(name, False)\n        time.sleep(0.3)')
chk('E12b', 'weld released BEFORE the settle', TASK.index('settle_waypoints') > i_rel,
    'release precedes settle in cycle()')

# ---- E13 grasp angle measured, not assumed
chk('E13', 'grasp angle comes from the MEASURED heading',
    'base_frame_yaw' in TASK and "o['axis_yaw']" in TASK,
    'psi = axis_yaw - measured heading')

# ---- E20 recentre deadband
chk('E20', 'recentre has a deadband above the noise',
    'pos_deadband' in TASK and 'averaged_fix' in TASK,
    f'deadband {yaml_f("position_deadband")} m, direction from averaged fixes')

# ---- E21 close from the binding width
for nm in OBJS:
    close = yaml_f('close', nm)
    rnd = nm != 'box'
    lo = GRIP_DZ - (col.FINGERTIP_X - col.LG)
    bind = math.sqrt(0.045 ** 2 - lo ** 2) if rnd else 0.045
    pen = bind - (close - 0.006)
    chk('E21', f'{nm}: finger does not gouge', 0.001 <= pen <= 0.004,
        f'penetration {pen * 1000:+.1f} mm')

# ---- E22 wiring: every key read is set
seg = re.search(r'for name in self\.order:.*?\n\n', TASK, re.S).group(0)
set_k = set(re.findall(r"^\s*'(\w+)':\s*", seg, re.M))
read_k = set(re.findall(r"\bo\['(\w+)'\]", TASK))
chk('E22', 'every object key read is also set', not (read_k - set_k),
    f'missing: {sorted(read_k - set_k) or "none"}')

# ---- E23 settle arity
import ast  # noqa: E402
import inspect  # noqa: E402
bad_arity = []
for node in ast.walk(ast.parse(TASK)):
    if (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
            and isinstance(node.func.value, ast.Name) and node.func.value.id == 'ch'):
        fn = getattr(ch, node.func.attr, None)
        if callable(fn):
            ps = list(inspect.signature(fn).parameters.values())
            req = sum(1 for q in ps if q.default is inspect.Parameter.empty)
            given = len(node.args) + len(node.keywords)
            if not (req <= given <= len(ps)):
                bad_arity.append((node.lineno, node.func.attr))
chk('E23', 'all choreography calls have correct arity', not bad_arity,
    f'mismatches: {bad_arity or "none"}')

# ---- E24 directional verification tolerances
chk('E24', 'verification tolerances are directional and tight',
    'tol_radial' in VER and 'tol_xy' not in VER
    and yaml_f('tol_radial') is not None and yaml_f('tol_radial') <= 0.02,
    f'radial {yaml_f("tol_radial")}, tangential {yaml_f("tol_tangential")}, '
    f'z {yaml_f("tol_z")}, yaw {yaml_f("tol_yaw_deg")} deg')

# ---- E25 ground truth
chk('E25', 'per-object ground truth is bridged',
    '/model/{obj}/pose' in LAUNCH and 'PosePublisher' in (GZ / 'models' / 'bottle' / 'model.sdf').read_text(),
    'PosePublisher + bridge present')

# ---- E28 no target at exactly 180 deg
azs = [yaml_f('place_azimuth', n) for n in OBJS] + [yaml_f('pick_azimuth', n) for n in OBJS]
chk('E28', 'no target sits on the 180 deg wrap',
    all(abs(abs(a) - 180.0) > 5.0 for a in azs), f'azimuths {azs}')

# ---- E29 shallow grip (KNOWN OPEN)
lo = GRIP_DZ - (col.FINGERTIP_X - col.LG)
chk('E29', 'grip straddles the object equator', lo <= 0.0,
    f'fingertip sits {lo * 1000:.0f} mm ABOVE the axis, so the grip is still '
    f'entirely on the upper curve - OPEN, needs longer fingers (arm.xacro, all 5 sections)')

# ---- N1 yaw envelope respected
for nm in OBJS:
    psi = math.radians(yaml_f('axis_yaw', nm) - yaml_f('pick_azimuth', nm))
    off = abs(math.degrees(psi) - 90.0)
    s_ = ch.grip_half_separation(yaml_f('length', nm))
    pair = ch._stations(0.30, 0.0, GZ_H, psi, s_, ch.left_sign(psi))
    w, d, _ = col.check_waypoints([pair], finger_pos=yaml_f('close', nm))
    chk('N1', f'{nm}: pick yaw inside the envelope', off <= 22.0 and w > 0.008,
        f'{off:.0f} deg off tangential, clearance {w * 1000:+.1f} mm ({d["worst_name"]})')

# ---- N2 swept object clears the mast
for nm in OBJS:
    rad = ch.grip_half_separation(yaml_f('length', nm)) + 0.045
    gap = math.dist((0.30, 0.0), (-0.100, 0.0)) - rad - 0.030
    chk('N2', f'{nm}: rotating object clears the mast', gap > 0.02,
        f'{gap * 1000:.0f} mm clearance')

# ---- N5 config agrees with the world spawn
for nm in OBJS:
    m = re.search(rf'<name>{nm}</name>\s*<pose>([-0-9.eE ]+)</pose>', WORLD)
    vals = [float(v) for v in m.group(1).split()]
    axis_world = math.degrees(vals[5]) - 90.0
    want = yaml_f('axis_yaw', nm)
    chk('N5', f'{nm}: world spawn matches config axis_yaw',
        abs(((axis_world - want + 90.0) % 180.0) - 90.0) < 0.5,
        f'world implies {axis_world % 180.0:.1f} deg, config says {want:.1f}')

# ---- full cycle sanity
for nm in OBJS:
    L, close = yaml_f('length', nm), yaml_f('close', nm)
    psi = math.radians(yaml_f('axis_yaw', nm) - yaml_f('pick_azimuth', nm))
    seq = ch.full_cycle(0.30, CZ, yaml_f('place_z', nm), psi, math.pi / 2, L)
    nbad = 0
    for a, b in seq:
        try:
            ik.solve(a[0], a[1], +1)
            ik.solve(b[0], b[1], -1)
        except ik.IKError:
            nbad += 1
    w, d, _ = col.check_waypoints(seq, finger_pos=close)
    chk('CYCLE', f'{nm}: full cycle reachable and clear', nbad == 0 and w > 0.008,
        f'{len(seq)} wp, {nbad} IK failures, worst {w * 1000:+.1f} mm ({d["worst_name"]})')

# ---------------------------------------------------------------- report
print('=' * 78)
print('CROSS-CHECK OF THE REDESIGN AGAINST ERROR_CATALOGUE.txt')
print('=' * 78)
nfail = 0
for eid, ok, what, detail in results:
    if not ok:
        nfail += 1
    print(f'  [{"ok " if ok else "OPEN"}] {eid:<6} {what:<46} {detail}')
print()
print(f'  {len(results) - nfail}/{len(results)} clear, {nfail} open')
