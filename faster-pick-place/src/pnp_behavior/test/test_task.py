"""Offline validation for section A. No ROS, no Gazebo.

    python3 test/test_task.py

WHAT CHANGED, AND WHY IT MATTERS
--------------------------------
The first version of this suite passed every check and the section still failed in
simulation, because it modelled each gripper as a POINT. It verified that the two
grasp points were reachable and more than 50 mm apart, while the real hand is a body
140 mm across with fingers reaching 49 mm past the grasp point. It could not see
that those fingers were being driven 25–35 mm into the floor on every grasp.

Every check below that says "clearance" therefore runs against ``collision.py``,
which models each link as a capsule and tests it against the other arm, the floor,
the base and the sensor mast. Reachability alone is no longer accepted as proof.

The values here mirror ``config/targets.yaml``; ``test_config_matches_this_file``
fails if the two drift apart.
"""
import math
import ast
import os
import xml.etree.ElementTree as ET
import re
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from pnp_behavior import choreography as ch
from pnp_behavior import collision as col
from pnp_behavior import ik
from pnp_behavior import wall_ref as wr

CFG = os.path.join(os.path.dirname(__file__), '..', 'config', 'targets.yaml')

REACH = 0.30
LATERAL = math.pi / 2
OPEN_POS = 0.065
MIN_CLEARANCE = 0.004        # 4 mm on a conservative capsule model
HALF_WIDTH = 0.045      # every object is 90 mm across
PICK_PSI = {'bottle': 72.0, 'can': 96.0, 'box': 108.0}     # object axis in the BASE frame, deg
PLACE_PSI = 90.0                             # tangential to the slot, always
OBJECTS = {
    'bottle': dict(cz=0.045, place_z=0.215, length=0.240, close=0.047,
                   grip_dz=0.025, half_width=0.045, place_azimuth=130.0,
                   pick_azimuth=0.0, axis_yaw=72.0, round=True, mass=0.45),
    'can': dict(cz=0.045, place_z=0.215, length=0.200, close=0.048,
                grip_dz=0.025, half_width=0.045, place_azimuth=180.0,
                pick_azimuth=55.0, axis_yaw=151.0, round=True, mass=0.38),
    'box': dict(cz=0.045, place_z=0.215, length=0.220, close=0.048,
                grip_dz=0.025, half_width=0.045, place_azimuth=230.0,
                pick_azimuth=-55.0, axis_yaw=53.0, round=False, mass=0.40),
}
BASE_RADIUS = 0.1775


def _binding_half_width(o):
    """The widest part of the object that the FINGER PLATE can reach.

    Not the width at the grasp height. The finger is a plate spanning roughly 10 to
    45 mm above the object's axis, so on a cylinder it straddles the shoulder and the
    binding constraint is the widest point inside that span - which is at the BOTTOM of
    it. Sizing the close position from the width at the grasp height instead gave
    close = 0.040 and drove the finger's lower edge 9.9 mm into the object.

    This is the same mistake as the original point model of the gripper, in a smaller
    place: a body with extent was treated as a single coordinate.
    """
    if not o['round']:
        return o['half_width']              # flat sides: same width at every height
    lo = o['grip_dz'] - (col.FINGERTIP_X - col.LG)
    lo = max(0.0, min(lo, o['half_width']))
    return math.sqrt(max(0.0, o['half_width'] ** 2 - lo ** 2))


def test_fingers_do_not_gouge_into_the_object():
    """The finger's lower edge must not be driven into a curved shoulder."""
    for name, o in OBJECTS.items():
        face = o['close'] - 0.006
        bind = _binding_half_width(o)
        pen = bind - face
        assert pen <= 0.004, (
            f'{name}: finger face at {face:.4f} against a binding half-width of '
            f'{bind:.4f} - {pen * 1000:.1f} mm of penetration')
        assert pen >= 0.001, (
            f'{name}: finger face at {face:.4f} never reaches {bind:.4f}, no grip')


def test_grip_holds_the_object_once_the_weld_is_released():
    """During the settle the weld is off, so friction alone carries the object.

    Gripping above a cylinder's centre means the finger meets a sloped surface, so the
    squeeze pushes DOWN as well as in. That wedging force adds to the object's weight,
    and with the wrong close position it exceeded what the fingers could hold.
    """
    n_faces, force, mu = 4, 3.0, 1.0        # two fingers per hand, two hands
    hold = mu * force * n_faces
    for name, o in OBJECTS.items():
        face = o['close'] - 0.006
        if o['round']:
            h = math.sqrt(max(0.0, o['half_width'] ** 2 - face ** 2))
            phi = math.asin(min(1.0, h / o['half_width']))
        else:
            phi = 0.0                        # flat sides wedge not at all
        wedge = force * n_faces * math.sin(phi)
        need = o['mass'] * 9.81 + wedge
        assert hold > need * 1.15, (
            f'{name}: needs {need:.2f} N (weight {o["mass"] * 9.81:.2f} + wedge '
            f'{wedge:.2f}) but the fingers hold only {hold:.2f} N')


def test_palm_clears_the_top_of_the_object():
    """The pickup lift: the palm was being driven into the object.

    The palm plate sits ``LG - 0.032 - 0.011 = 0.027`` m above the grasp point. Aiming
    at a 0.045 m object centre put its underside at 0.072 while the object's top was at
    0.090 - 18 mm of interpenetration on every single grasp. The arm pushed a rigid body
    down against the floor and the reaction tipped the base onto its casters.

    Note there is NO object height that fixes this while grasping at the centre: the
    fingertips need cz > 0.031 to clear the floor and the palm needs cz < 0.022 to clear
    the top. The grasp point itself had to move up.
    """
    palm_above_grasp = col.LG - 0.032 - 0.011
    for name, o in OBJECTS.items():
        top = o['cz'] + o['half_width']
        grasp = o['cz'] + o['grip_dz']
        assert grasp + palm_above_grasp > top + 0.004, (
            f'{name}: palm underside {grasp + palm_above_grasp:.3f} m against an '
            f'object top of {top:.3f} m')
        # and the fingers must still reach far enough down to actually hold it
        fingertip = grasp - (col.FINGERTIP_X - col.LG)
        assert fingertip < top - 0.015, (
            f'{name}: fingers only reach {fingertip:.3f} m, object top {top:.3f}')
        assert fingertip > 0.010, f'{name}: fingertip {fingertip:.3f} m near the floor'


SHELF_SDF = os.path.join(os.path.dirname(__file__), '..', '..', 'pnp_gazebo',
                         'models', 'shelf', 'model.sdf')
PED_TOP = 0.170
PED_HALF_RADIAL = 0.090   # pedestal is 0.18 radial; see the shelf SDF


def _yaml_float(key):
    """Read a scalar out of the real config, so tests cannot drift from the run."""
    cfg = os.path.join(os.path.dirname(__file__), '..', 'config', 'targets.yaml')
    with open(cfg) as fh:
        for line in fh:
            m = re.match(rf'\s*{re.escape(key)}:\s*([-0-9.]+)', line)
            if m:
                return float(m.group(1))
    raise AssertionError(f'{key} not found in targets.yaml')


def _shelf_ramps():
    """Reconstruct every barrier's top surface from the SDF, in (radial, z).

    Reads the real file rather than repeating the design constants, so if the SDF and
    the intent ever diverge the test fails instead of agreeing with itself.

    A pose of ``0 pitch yaw`` gives R = Rz(yaw)*Ry(pitch), and the pedestals are laid
    out with yaw = slot azimuth, so the plate's local +x maps to the outward radial
    direction and its local +z to the surface normal. A local point (a, 0, c) therefore
    sits at radial ``a*cos(p) + c*sin(p)`` and height ``-a*sin(p) + c*cos(p)``
    relative to the plate centre.
    """
    tree = ET.parse(SHELF_SDF)
    link = tree.getroot().find('model').find('link')
    out = []
    for col in link.findall('collision'):
        name = col.get('name')
        if not name.startswith('ramp'):
            continue
        px, py, pz, roll, pitch, yaw = [float(v) for v in
                                        col.find('pose').text.split()]
        ls, _ly, t = [float(v) for v in
                      col.find('geometry').find('box').find('size').text.split()]
        assert abs(roll) < 1e-9, f'{name}: unexpected roll'
        slot_r = 0.30
        cxs, cys = slot_r * math.cos(yaw), slot_r * math.sin(yaw)
        # radial offset of the plate centre from its slot centre
        c_rad = ((px - cxs) * math.cos(yaw) + (py - cys) * math.sin(yaw))
        corners = []
        for a in (-ls / 2, ls / 2):                    # top face only: c = +t/2
            c = t / 2
            corners.append((c_rad + a * math.cos(pitch) + c * math.sin(pitch),
                            pz - a * math.sin(pitch) + c * math.cos(pitch)))
        mu = float(col.find('surface').find('friction').find('ode').find('mu').text)
        # foot = the end nearer the slot centre in |radial|; crest = the other
        corners.sort(key=lambda rc: abs(rc[0]))
        out.append({'name': name, 'foot': corners[0], 'crest': corners[1],
                    'pitch': pitch, 'mu': mu, 'thick': t})
    return out


def test_shelf_barriers_exist_on_every_slot():
    """Cylinders roll. Removing the barriers is not an acceptable fix."""
    ramps = _shelf_ramps()
    assert len(ramps) == 6, f'expected 2 barriers per slot, found {len(ramps)}'
    for i in (1, 2, 3):
        pair = [r for r in ramps if r['name'].startswith(f'ramp{i}')]
        assert len(pair) == 2, f'slot {i} has {len(pair)} barriers, needs 2'


def test_shelf_barriers_are_properly_chamfered():
    """No barrier may present a horizontal face or a square edge to the object.

    This is the regression test for the worst self-inflicted failure in the project.
    The first barriers were plain rectangular rails: they put a flat top face with a
    square edge inside the region the object is lowered into, the object landed on that
    face instead of the pedestal, and the arm went on pressing a rigid body against a
    rigid obstruction until the robot tipped onto its casters. The barrier is now a
    ramp, so the only surface reachable from above is inclined and converts the arm's
    downward motion into a sideways push that seats the object.
    """
    for r in _shelf_ramps():
        n = r['name']
        foot_r, foot_z = r['foot']
        crest_r, crest_z = r['crest']
        # 1. It must actually be inclined - a level plate is the old failure.
        assert abs(r['pitch']) > math.radians(20), (
            f'{n}: pitch {math.degrees(r["pitch"]):.1f} deg is nearly flat')
        # 2. It must rise going AWAY from the slot centre, or it funnels outward.
        assert abs(crest_r) > abs(foot_r) and crest_z > foot_z, (
            f'{n}: surface does not rise outward '
            f'(foot {foot_r:+.4f}/{foot_z:.4f}, crest {crest_r:+.4f}/{crest_z:.4f})')
        # 3. The foot must meet the pedestal surface with no step to catch on.
        assert foot_z <= PED_TOP + 0.001, (
            f'{n}: foot sits {(foot_z - PED_TOP) * 1000:.1f} mm above the surface, '
            f'which is a new square edge')
        # 4. A correctly placed object must touch nothing.
        assert abs(foot_r) - HALF_WIDTH >= 0.008, (
            f'{n}: only {(abs(foot_r) - HALF_WIDTH) * 1000:.1f} mm clearance at the foot')
        # 5. The mouth must absorb far more error than we actually have (2.7 mm).
        assert abs(crest_r) - HALF_WIDTH >= 0.025, (
            f'{n}: captures only {(abs(crest_r) - HALF_WIDTH) * 1000:.1f} mm of error')
        # 6. It must stay on the pedestal.
        assert abs(crest_r) < PED_HALF_RADIAL - 0.002, (
            f'{n}: crest at {abs(crest_r):.4f} overhangs the pedestal edge')
        # 7. The object must slide back DOWN the chamfer, not stick on it.
        assert r['mu'] < math.tan(abs(r['pitch'])) - 0.15, (
            f'{n}: mu {r["mu"]} too high to slide on a '
            f'{math.degrees(abs(r["pitch"])):.0f} deg slope')


TASK_NODE = os.path.join(os.path.dirname(__file__), '..', 'pnp_behavior',
                         'task_node.py')


def _object_dict_keys():
    """The keys task_node actually puts into each object's dict, read from source."""
    src = open(TASK_NODE).read()
    seg = re.search(r'for name in self\.order:.*?\n\n', src, re.S)
    assert seg, 'could not find the object-dict construction in task_node.py'
    return set(re.findall(r"^\s*'(\w+)':\s*", seg.group(0), re.M)), src


LAUNCH = os.path.join(os.path.dirname(__file__), '..', '..', 'pnp_gazebo',
                      'launch', 'pnp.launch.py')


def test_contact_topics_use_the_name_gazebo_actually_publishes():
    """Gazebo IGNORES <topic> for contact sensors and names them itself.

    The first attempt bridged /contact/<finger>, which nothing ever published, so every
    finger reported "0/2 touching" while the joint stall said +4.3 mm. The sensor was
    wrong and the older, indirect check was right. Gazebo prints the real name at
    startup:

        world/<world>/model/<model>/link/<link>/sensor/<sensor>/contact

    This asserts the bridge uses that shape, and that it is remapped to the short name
    the task node subscribes to. A harness cannot catch this - Gazebo is not running -
    so it is checked structurally instead.
    """
    launch = open(LAUNCH).read()
    world, model = 'pick_place', 'pnp_bimanual'
    fingers = ['left_finger_l', 'left_finger_r', 'right_finger_l', 'right_finger_r']
    for f in fingers:
        gz = (f'world/{world}/model/{model}/link/{f}_link'
              f'/sensor/{f}_contact/contact')
        assert gz in launch, (
            f'{f}: the bridge does not use the name Gazebo generates.\n'
            f'  expected to find: {gz}')
        assert f"'/contact/{f}'" in launch, (
            f'{f}: bridged but never remapped to /contact/{f}, which is what the task '
            f'node subscribes to')
    # and the task node must subscribe to the short names
    src = open(TASK_NODE).read()
    assert "f'/contact/{f}'" in src or '/contact/' in src, (
        'the task node does not subscribe to any contact topic')


def test_sensor_topics_and_subscriptions_agree():
    """Every topic the node subscribes to must be bridged, and vice versa.

    A subscription to a topic nothing publishes is silent: the value simply stays at
    its default, which is how "0/2 touching" looked like a real measurement.
    """
    launch = open(LAUNCH).read()
    src = open(TASK_NODE).read()
    # topics are sometimes built with an f-string (f'/ft/{side}'), so match the stem
    for topic, stem in (('/imu', '/imu'), ('/ft/left', '/ft/'),
                        ('/ft/right', '/ft/'), ('/odom', '/odom'),
                        ('/scan', '/scan')):
        assert stem in src, f'the node does not subscribe to anything matching {stem}'
        assert topic.lstrip('/') in launch, (
            f'{topic} is not bridged in the launch file - a subscription to an '
            f'unbridged topic is silent, the value just stays at its default')


def test_the_headless_harness_passes():
    """Runs the REAL task_node cycle against a fake robot, in this process.

    This is the check that was missing for four days. Every geometry test in this file
    works on its own fixtures and never imports task_node, so four bugs reached the
    user's laptop that could only surface by running the node: a label string passed
    where a float belonged, a missing sign_left, three attributes read but never
    assigned, and a yaw alignment that commanded 148 degrees. All four are caught by
    this in seconds.

    It is not a physics test. It answers one question - does the code do what it thinks
    it does - and says nothing about contact dynamics.
    """
    import subprocess
    import sys
    r = subprocess.run([sys.executable,
                        os.path.join(os.path.dirname(__file__), 'harness.py')],
                       capture_output=True, text=True)
    bad = [ln.strip() for ln in r.stdout.splitlines() if '[FAIL]' in ln]
    assert r.returncode == 0 and not bad, (
        'the headless harness failed:\n  ' + '\n  '.join(bad[:6])
        + (('\n  stderr: ' + r.stderr.strip()[-300:]) if r.stderr.strip() else ''))


def test_the_robot_cannot_see_its_own_arms():
    """The fault that made "rotate to an angle" fail for four days.

    The LiDAR sat at z=0.460 and the robot's own wrists sit at z=0.440, 0.26 m away -
    inside the 0.15..1.60 m band the wall fit accepts. So the scan contained the hands as
    if they were wall, the line fit reported rms 105 mm and was rejected, face() gave up
    after one open-loop turn, and the robot landed 23 degrees off. Because the arms are
    fixed in the BASE frame, which wall's sector they polluted changed with heading -
    which is why wall A failed at some headings and wall B at others, and why it looked
    random.

    The sensor is now above everything the arms can reach. This asserts that, for the
    travel pose AND for the worst case of both arms fully extended upward.
    """
    import re as _re
    urdf = open(os.path.join(os.path.dirname(__file__), '..', '..',
                             'pnp_description', 'urdf', 'robot.urdf.xacro')).read()
    m = _re.search(r'name="lidar_z"\s+value="([0-9.]+)"', urdf)
    assert m, 'lidar_z not found'
    lidar_z = float(m.group(1))

    # highest point either arm reaches at the travel pose
    worst = 0.0
    for q, side in ((ch.TRAVEL_LEFT, +1), (ch.TRAVEL_RIGHT, -1)):
        for _n, a, b, r in col.arm_capsules(q, side):
            worst = max(worst, a[2] + r, b[2] + r)
    assert lidar_z > worst + 0.05, (
        f'the LiDAR at {lidar_z:.3f} is only {(lidar_z - worst) * 1000:.0f} mm above the '
        f'highest arm point at the travel pose ({worst:.3f}) - it will scan its own hands')

    # and the absolute worst case: shoulder height plus full extension plus the hand
    reach_up = 0.240 + ik.L1 + ik.L2 + 0.05
    assert lidar_z > reach_up, (
        f'the LiDAR at {lidar_z:.3f} is below the {reach_up:.3f} the arms can reach, so '
        f'some arm pose will put a link in the scan plane')

    # the walls must be TALLER than the sensor or it sees nothing at all
    shelf = open(SHELF_SDF).read()
    for m2 in _re.finditer(r'name="(?:backwall|sidewall)"><pose>[-0-9. ]+</pose>\s*'
                           r'<geometry><box><size>([0-9. ]+)</size>', shelf):
        h = float(m2.group(1).split()[2])
        assert h > lidar_z + 0.05, (
            f'a wall is only {h:.2f} tall against a LiDAR at {lidar_z:.2f} - the beam '
            f'passes over it and there is nothing to fit')


def test_the_lift_has_margin_for_the_aim_correction():
    """The regression that cost a run: the lift had FOUR mm of margin.

    The lift is the phase that binds reach. At a nominal 0.300 the bottle's wrist hit
    exactly 0.320 against a 0.320 limit - r=0.302 worked and r=0.305 failed. But the aim
    correction deliberately moves the target by up to +/-10 mm to absorb base drift, so a
    4 mm margin against a 10 mm correction is a coin flip: one run the bottle lost it and
    the box won, which looked like a rotation fault and was not.

    This requires the lift to survive the whole correction range, so the nominal reach can
    never again be set where a legitimate correction breaks it.
    """
    # With L=0.180 the reach limit is 0.360, so the lift has real headroom now.
    # Verified against 15 mm, which is more than the aim correction can apply.
    drift = 0.015
    for name, o in OBJECTS.items():
        s_ = _s(o)
        for r in (REACH - drift, REACH, REACH + drift):
            for psi in (_psi(name), math.radians(PLACE_PSI)):
                seq = ch.lift_waypoints(r, 0.0, o['cz'] + o['grip_dz'], psi, s_,
                                        ch.left_sign(psi))
                for (pl, rl), (pr, rr) in seq:
                    try:
                        ik.solve(pl, rl, +1)
                        ik.solve(pr, rr, -1)
                    except ik.IKError as exc:
                        raise AssertionError(
                            f'{name}: the lift fails at aim radius {r:.3f} '
                            f'(nominal {REACH:.3f} +/- {drift * 1000:.0f} mm), '
                            f'psi {math.degrees(psi):.0f} deg: {exc}')
    # and the clamp must sit inside the range that actually works
    m = re.search(r'^\s*reach_max:\s*([0-9.]+)', open(
        os.path.join(os.path.dirname(__file__), '..', 'config',
                     'targets.yaml')).read(), re.M)
    assert m, 'reach_max missing from the config'
    assert float(m.group(1)) <= REACH + drift, (
        f'reach_max {m.group(1)} is outside the verified range')


def test_the_object_list_agrees_everywhere():
    """Four files name the object set, and a mismatch is silent and expensive.

    The can was removed from the world and the config but the robot's
    gazebo_plugins.xacro still declared a DetachableJoint for it. The plugin then logged
    "child model could not be found" on every update - hundreds of lines - and a weld
    system that is erroring is not one the real grasps should depend on. Nothing caught
    it because each file was individually valid.
    """
    here = os.path.dirname(__file__)
    cfg = open(os.path.join(here, '..', 'config', 'targets.yaml')).read()
    world = open(os.path.join(here, '..', '..', 'pnp_gazebo', 'worlds',
                              'pick_place.sdf')).read()
    launch = open(os.path.join(here, '..', '..', 'pnp_gazebo', 'launch',
                               'pnp.launch.py')).read()
    plug = open(os.path.join(here, '..', '..', 'pnp_description', 'urdf',
                             'gazebo_plugins.xacro')).read()

    m = re.search(r'^    order:\s*\[([^\]]+)\]', cfg, re.M)
    assert m, 'order not found in targets.yaml'
    want = sorted(x.strip() for x in m.group(1).split(','))

    spawned = sorted(set(re.findall(r'<uri>model://(\w+)</uri>', world)) - {'shelf'})
    bridged = sorted(re.findall(r"'(\w+)'",
                                re.search(r'for obj in \(([^)]*)\)', launch).group(1)))
    welded = sorted(re.findall(r'grasp_joint obj="(\w+)"', plug))
    verify = sorted(x.strip() for x in
                    re.search(r'^    objects:\s*\[([^\]]+)\]', cfg, re.M)
                    .group(1).split(','))

    assert spawned == want, f'world spawns {spawned}, config order is {want}'
    assert bridged == want, f'launch bridges {bridged}, config order is {want}'
    assert welded == want, (
        f'gazebo_plugins declares welds for {welded} but the object set is {want} - '
        f'a weld for a model that does not exist logs "child model could not be found" '
        f'on every update')
    assert verify == want, f'verify_node checks {verify}, config order is {want}'


def test_task_node_sets_every_object_key_it_reads():
    """Guards the failure that killed section A outright.

    A patch added the line that READS ``o['grip_dz']`` but the companion line that
    PUTS grip_dz into the dict silently failed to apply - it searched for ``{n}`` where
    the loop variable is ``name``, and str.replace reports no error when it matches
    nothing. Result: KeyError on the first cycle, before any motion was commanded, and
    all three objects failed instantly.

    Nothing else caught it. A missing dict key is a runtime error, so py_compile and
    ast.parse pass. And this suite defines its own OBJECTS dict, so every geometry test
    kept passing against test data while the node itself could not start a cycle - the
    tests were testing the tests. This check reads task_node.py's real source instead.
    """
    set_keys, src = _object_dict_keys()
    read_keys = set(re.findall(r"\bo\['(\w+)'\]", src))
    missing = read_keys - set_keys
    assert not missing, (
        f'task_node reads {sorted(missing)} off each object but never sets them; '
        f'it sets {sorted(set_keys)}')


def test_every_config_key_is_loaded_and_every_loaded_key_is_configured():
    """The config and the node must agree in BOTH directions.

    A key in the YAML that the node never loads is dead config that looks live - you
    change it, nothing happens, and you spend a run wondering why. A key the node loads
    that the YAML lacks is only as safe as its hardcoded default, which then silently
    disagrees with everything documented here.
    """
    set_keys, src = _object_dict_keys()
    cfg = open(os.path.join(os.path.dirname(__file__), '..', 'config',
                            'targets.yaml')).read()
    # per-object keys are indented six spaces under each object name
    cfg_keys = set(re.findall(r'^      (\w+):', cfg, re.M))
    assert not (cfg_keys - set_keys), (
        f'in targets.yaml but never loaded by task_node: '
        f'{sorted(cfg_keys - set_keys)}')
    assert not (set_keys - cfg_keys), (
        f'loaded by task_node but absent from targets.yaml (running on defaults): '
        f'{sorted(set_keys - cfg_keys)}')


def test_the_test_objects_match_the_shipped_config():
    """This file's OBJECTS dict must mirror targets.yaml.

    Every geometry test in here runs against OBJECTS, not against the config the robot
    actually loads. If the two drift, the suite certifies a machine that does not exist.
    """
    cfg = open(os.path.join(os.path.dirname(__file__), '..', 'config',
                            'targets.yaml')).read()
    for name, o in OBJECTS.items():
        block = re.search(rf'^    {name}:\n((?:      .+\n)+)', cfg, re.M)
        assert block, f'{name} missing from targets.yaml'
        body = block.group(1)
        for key in ('cz', 'place_z', 'length', 'close', 'grip_dz',
                    'axis_yaw', 'pick_azimuth', 'place_azimuth'):
            m = re.search(rf'{key}:\s*([-0-9.]+)', body)
            assert m, f'{name}.{key} missing from targets.yaml'
            assert abs(float(m.group(1)) - o[key]) < 1e-9, (
                f'{name}.{key}: config {m.group(1)} vs this file {o[key]}')


def _world_corners(pose, size):
    """All eight world corners of an SDF box whose pose is ``0 pitch yaw``."""
    px, py, pz, roll, pitch, yaw = pose
    sx, sy, sz = size
    assert abs(roll) < 1e-9, 'roll is assumed zero in this shelf'
    cy, sy_, cp, sp = (math.cos(yaw), math.sin(yaw),
                       math.cos(pitch), math.sin(pitch))
    m = [[cy * cp, -sy_, cy * sp],
         [sy_ * cp, cy, sy_ * sp],
         [-sp, 0.0, cp]]
    out = []
    for a in (-sx / 2, sx / 2):
        for b in (-sy / 2, sy / 2):
            for c in (-sz / 2, sz / 2):
                out.append(tuple(
                    (px, py, pz)[k] + m[k][0] * a + m[k][1] * b + m[k][2] * c
                    for k in range(3)))
    return out


def _shelf_boxes():
    tree = ET.parse(SHELF_SDF)
    link = tree.getroot().find('model').find('link')
    out = {}
    for col in link.findall('collision'):
        pose = [float(v) for v in col.find('pose').text.split()]
        size = [float(v) for v in
                col.find('geometry').find('box').find('size').text.split()]
        out[col.get('name')] = (pose, size)
    return out


def test_barriers_do_not_reach_into_another_slot():
    """A barrier must not stand above the surface inside a NEIGHBOUR's landing zone.

    This is the fault the per-slot chamfer test is structurally unable to see. Every
    quantity that test examines is expressed relative to the barrier's own slot, using
    that barrier's own yaw, so it would agree with itself even if the barrier were
    pointing the wrong way entirely. The fault lives BETWEEN slots and only shows up in
    world coordinates.

    What was wrong: adjacent slot centres are 0.2536 m apart (50 deg at a 0.30 m
    radius) while the barriers were 0.300 m long, so each one reached 3.6 mm into the
    next slot's footprint, standing 9.4 mm proud of the surface. An object lowered into
    slot 2 would land on slot 1's barrier - and that is worse than landing on its own,
    because slot 1's chamfer is oriented for slot 1 and pushes the object AWAY from the
    slot it is entering. The arm then presses a rigid object against a rigid
    obstruction, which is the lift-off during placement.

    Margin at the chosen 0.260 length is +11.7 mm; intrusion starts at 0.290.
    """
    boxes = _shelf_boxes()
    slots = {i: boxes[f'ped{i}'][0] for i in (1, 2, 3)}
    obj_r, obj_t = HALF_WIDTH, 0.120        # object half-footprint on the shelf
    worst = 9.9
    for i in (1, 2, 3):
        for side in ('o', 'i'):
            pose, size = boxes[f'ramp{i}{side}']
            # the barrier must share its slot's yaw, or it is not on its slot at all
            assert abs(pose[5] - slots[i][5]) < 1e-6, (
                f'ramp{i}{side}: yaw {math.degrees(pose[5]):.1f} deg does not match '
                f'pedestal {i} at {math.degrees(slots[i][5]):.1f} deg')
            for j in (1, 2, 3):
                if j == i:
                    continue
                pcx, pcy, _, _, _, yaw = slots[j]
                for (x, y, z) in _world_corners(pose, size):
                    if z <= PED_TOP + 1e-9:
                        continue            # buried in shelf material, harmless
                    dx, dy = x - pcx, y - pcy
                    u = dx * math.cos(yaw) + dy * math.sin(yaw)
                    v = -dx * math.sin(yaw) + dy * math.cos(yaw)
                    outside = max(abs(u) - obj_r, abs(v) - obj_t)
                    worst = min(worst, outside)
                    assert outside > 0.0, (
                        f'ramp{i}{side} stands {(z - PED_TOP) * 1000:.1f} mm above the '
                        f'surface inside slot {j}: radial {u:+.4f}, tangential {v:+.4f}')
    assert worst > 0.005, (
        f'barriers clear neighbouring slots by only {worst * 1000:.1f} mm')


def test_barriers_are_long_enough_to_cradle_their_object():
    """Shortening them to clear the neighbour must not leave them shorter than the
    object they exist to hold."""
    boxes = _shelf_boxes()
    longest = max(o['length'] for o in OBJECTS.values())
    for i in (1, 2, 3):
        for side in ('o', 'i'):
            length = boxes[f'ramp{i}{side}'][1][1]
            assert length >= longest, (
                f'ramp{i}{side} is {length:.3f} long but the longest object is '
                f'{longest:.3f}')


def test_barrier_is_tall_enough_to_stop_a_roll():
    """Escaping the slot means lifting the object's centre of mass by the crest height."""
    ramps = _shelf_ramps()
    crest_h = min(r['crest'][1] for r in ramps) - PED_TOP
    for name, mass in (('bottle', 0.45), ('can', 0.38)):
        escape = mass * 9.81 * crest_h
        roll = 0.75 * mass * 0.15 ** 2      # a solid cylinder rolling at 0.15 m/s
        assert escape > 4 * roll, (
            f'{name}: crest {crest_h * 1000:.1f} mm needs {escape * 1000:.1f} mJ to '
            f'clear but a 0.15 m/s roll carries {roll * 1000:.1f} mJ')


def test_hands_never_reach_barrier_height():
    """The fingers must not be able to touch a barrier - in EITHER axis.

    The previous form demanded 20 mm of vertical clearance, which was an arbitrary
    number that happened to hold when the fingers were short. Now that they reach
    further down, the honest question is geometric: does the volume the finger occupies
    at the lowest point of a placement overlap the volume a barrier occupies? Two boxes
    fail to intersect if they are separated in ANY axis, so clearance in one is enough -
    and reporting both makes it obvious which one is carrying the guarantee.
    """
    ramps = _shelf_ramps()
    crest_z = max(r['crest'][1] for r in ramps)
    foot_r = min(abs(r['foot'][0]) for r in ramps)
    for name, o in OBJECTS.items():
        lowest_grasp = o['place_z'] + o['grip_dz']
        tip_z = lowest_grasp - (col.FINGERTIP_X - col.LG)
        finger_out = o['close'] + 0.006          # outer face of the finger, radial
        v_gap = tip_z - crest_z                  # positive: finger is above the crest
        r_gap = foot_r - finger_out              # positive: finger is inboard of the foot
        assert v_gap > 0.005 or r_gap > 0.005, (
            f'{name}: finger reaches z={tip_z:.4f} against a crest at {crest_z:.4f} '
            f'(vertical {v_gap * 1000:+.1f} mm) AND radial {finger_out:.4f} against a '
            f'foot at {foot_r:.4f} ({r_gap * 1000:+.1f} mm) - it can touch the barrier')
        # both should in fact be positive here; if one goes negative the design is
        # relying on a single axis and that is worth knowing about explicitly
        assert v_gap > 0.0 and r_gap > 0.0, (
            f'{name}: separated in only one axis - vertical {v_gap * 1000:+.1f} mm, '
            f'radial {r_gap * 1000:+.1f} mm')


def test_weld_is_released_before_the_object_can_touch_a_barrier():
    """A chamfer can only move an object that is free to move.

    While the DetachableJoint weld is active the object is rigidly part of the arm, so
    a sideways force from the chamfer fights the position controller instead of seating
    the object - which is the tipping failure all over again. So the welded descent has
    to stop above the crest, and the last few millimetres happen after release.
    """
    crest_z = max(r['crest'][1] for r in _shelf_ramps())
    drop = _yaml_float('place_drop')
    for name, o in OBJECTS.items():
        release_underside = o['place_z'] + drop - o['half_width']
        assert release_underside > crest_z, (
            f'{name}: weld released with the underside at {release_underside:.4f}, '
            f'already {(crest_z - release_underside) * 1000:.1f} mm below the '
            f'{crest_z:.4f} crest')
        assert drop <= 0.030, f'place_drop {drop} is too far to settle gently'
    # and the settle leg must actually close that gap, continuously
    for name, o in OBJECTS.items():
        pz = o['place_z'] + o['grip_dz']
        seq = (ch.place_waypoints(REACH, 0.0, pz + drop, LATERAL, _s(o), ch.left_sign(LATERAL))
               + ch.settle_waypoints(REACH, 0.0, pz, LATERAL, _s(o), ch.left_sign(LATERAL), drop)
               + ch.retreat_waypoints(REACH, 0.0, pz, LATERAL, _s(o), ch.left_sign(LATERAL)))
        assert ch.is_continuous(seq), (
            f'{name}: place -> settle -> retreat is not continuous')


def _placed(name):
    """Centre and the two end points of an object once it is on the shelf."""
    o = OBJECTS[name]
    az = math.radians(o['place_azimuth'])
    c = (REACH * math.cos(az), REACH * math.sin(az))
    d = (math.cos(az + math.pi / 2), math.sin(az + math.pi / 2))
    half = o['length'] / 2.0
    return c, [(c[0] + sgn * half * d[0], c[1] + sgn * half * d[1])
               for sgn in (+1, -1)]


def _s(o):
    return ch.grip_half_separation(o['length'])


def _psi(name):
    return math.radians(PICK_PSI[name])


def _cycle(o, name=None):
    """Full cycle at this object's real pick yaw, placed tangential to its slot."""
    if name is None:
        name = 'bottle' if o['length'] == 0.240 else 'box'
    return ch.full_cycle(REACH, o['cz'], o['place_z'], _psi(name),
                         math.radians(PLACE_PSI), o['length'])




# --------------------------------------------------------------- reachability
def test_every_waypoint_is_reachable():
    for name, o in OBJECTS.items():
        for (pl, Rl), (pr, Rr) in _cycle(o):
            ik.solve(pl, Rl, +1)
            ik.solve(pr, Rr, -1)


def test_travel_pose_is_collision_free():
    """The check whose absence let the arms overlap from the moment the model loaded.

    The old travel-pose test verified joint limits, base radius, height and which side
    of the centreline each hand was on - all of which the broken pose satisfied while
    the two palm plates sat 45.7 mm inside each other. Clearance is a body property; it
    needs the body model.
    """
    rep = col.check_pose(ch.TRAVEL_LEFT, ch.TRAVEL_RIGHT, finger_pos=OPEN_POS)
    assert rep['worst'] > 0.010, (
        f'travel pose: {rep["worst_name"]} clearance {rep["worst"]:+.4f} m '
        f'({rep["arm_arm_pair"]})')


def test_transition_from_travel_to_grasp_is_collision_free():
    """The controller interpolates in JOINT space between poses.

    Both endpoints can be clear while the straight line between them is not, and
    nothing checked that line - the cycle's collision check started at the first grasp
    waypoint, by which time the arms had already swept through each other.
    """
    for name, o in OBJECTS.items():
        first = ch.approach_waypoints(REACH, 0.0, o['cz'], LATERAL, _s(o), ch.left_sign(LATERAL))[0]
        gl = ik.solve(first[0][0], first[0][1], +1)
        gr = ik.solve(first[1][0], first[1][1], -1)
        worst, at = 1e9, None
        for i in range(21):
            f = i / 20.0
            il = [ch.TRAVEL_LEFT[k] + f * (gl[k] - ch.TRAVEL_LEFT[k])
                  for k in range(6)]
            ir = [ch.TRAVEL_RIGHT[k] + f * (gr[k] - ch.TRAVEL_RIGHT[k])
                  for k in range(6)]
            rep = col.check_pose(il, ir, finger_pos=OPEN_POS)
            if rep['worst'] < worst:
                worst, at, why = rep['worst'], f, rep['worst_name']
        assert worst > MIN_CLEARANCE, (
            f'{name}: travel -> grasp passes through a collision, {worst:+.4f} m '
            f'({why}) at {at * 100:.0f}% along the move')


def test_grasp_tolerates_a_few_mm_of_pose_error():
    """The grip must survive the base settling a fraction of a degree off.

    A 0.29 deg heading error is 1.5 mm of lateral offset at a 0.30 m reach. The fingers
    are commanded 6 mm past contact against an 8 N effort limit, so both make contact
    and the object is self-centred rather than pinched on one side and gapped on the
    other.
    """
    for name, o in OBJECTS.items():
        overtravel = o['half_width'] - (o['close'] - 0.006)
        assert overtravel >= 0.002, (
            f'{name}: only {overtravel * 1000:.1f} mm of over-travel - not enough to '
            f'absorb a few mm of pose error')
        # and it must not be so much that the fingers would cross the object's centre
        assert o['close'] - 0.006 > 0.0, f'{name}: fingers would cross the centreline'


def test_travel_pose_is_compact_and_on_side():
    lims = (ik.YAW_LIM, ik.PITCH2_LIM, ik.PITCH3_LIM, ik.W_ROLL_LIM,
            ik.W_PITCH_LIM, ik.W_ROLL_LIM)
    for q, side, ysign in ((ch.TRAVEL_LEFT, +1, +1), (ch.TRAVEL_RIGHT, -1, -1)):
        for v, lim in zip(q, lims):
            assert abs(v) <= lim, f'travel pose violates a joint limit: {v}'
        p, _ = ik.fk(q, side)
        assert math.hypot(p[0], p[1]) < col.BASE_RADIUS, 'travel pose sticks out'
        assert p[2] > 0.20, 'travel pose too low'
        assert p[1] * ysign > 0, 'travel pose crosses the centreline'


# ------------------------------------------------------------------- geometry
def test_collision_model_agrees_with_the_ik():
    """The capsule model's kinematics must match ``ik.fk`` exactly.

    If it drifts, every clearance number below is measuring the wrong robot.
    """
    import random
    rng = random.Random(4242)
    for _ in range(200):
        q = [rng.uniform(-1.2, 1.2) for _ in range(6)]
        for side in (+1, -1):
            p_ik, R_ik = ik.fk(q, side)
            R, t = col.link_frames(q, side)['palm']
            appr = [R[0][0], R[1][0], R[2][0]]
            p_col = [t[i] + col.LG * appr[i] for i in range(3)]
            assert max(abs(p_ik[i] - p_col[i]) for i in range(3)) < 1e-9


def test_no_body_collides_anywhere_in_the_cycle():
    """The check the old suite did not have."""
    for name, o in OBJECTS.items():
        worst, detail, at = col.check_waypoints(_cycle(o),
                                               finger_pos=o['close'])
        assert detail is not None, f'{name}: nothing solved'
        assert worst > MIN_CLEARANCE, (
            f'{name}: {detail["worst_name"]} clearance {worst:+.4f} m at '
            f'waypoint {at} (arm-arm {detail["arm_arm"]:+.4f}, '
            f'floor {detail["floor"]:+.4f}, base {detail["base"]:+.4f})')


def test_fingertips_stay_above_the_floor():
    """The specific failure that broke the first run, as its own check.

    The fingers reach ``FINGERTIP_X - LG`` past the grasp point. With the grasp
    point at a floor-lying object's centre, anything shallower than that plus the
    finger's own half-thickness puts the tips underground.
    """
    # Measured from the GRASP HEIGHT, which is grip_dz ABOVE the object's axis - not
    # from the axis itself. The fingers deliberately reach well past the grasp point
    # now, so that they straddle the widest part of the body instead of pinching its
    # shoulder; what must never happen is the TIPS going underground.
    overhang = col.FINGERTIP_X - col.LG
    for name, o in OBJECTS.items():
        tip_z = o['cz'] + o.get('grip_dz', 0.0) - overhang
        assert tip_z > 0.015, (
            f'{name}: lying centre {o["cz"]:.3f} m puts the fingertips at '
            f'{tip_z:+.3f} m')


def test_arms_start_on_their_own_sides():
    for name, o in OBJECTS.items():
        (pl, _), (pr, _) = _cycle(o)[0]
        assert pl[1] > 0 > pr[1], f'{name}: hands do not straddle the centreline'


def test_path_is_continuous():
    """No waypoint-to-waypoint jump. A jump is a velocity step, i.e. a jerk."""
    for name, o in OBJECTS.items():
        seq = _cycle(o)
        assert ch.is_continuous(seq), f'{name}: path has a discontinuity'
        step = max(max(math.dist(seq[i][h][0], seq[i + 1][h][0])
                       for h in (0, 1)) for i in range(len(seq) - 1))
        assert step < 0.08, f'{name}: biggest step {step:.3f} m is too coarse'


# --------------------------------------------------------------------- grasp
def test_fingers_actually_reach_the_object():
    """``close`` must put the finger face INSIDE the surface, not short of it.

    The first version closed to ``half_width + 0.008``, an 8 mm air gap per side, so
    the gripper never touched the object and the weld did all the work.
    """
    for name, o in OBJECTS.items():
        face = o['close'] - 0.006           # finger half-thickness
        hw = _binding_half_width(o)
        assert face < hw, (
            f'{name}: finger face at {face:.3f} m never reaches the '
            f'{hw:.3f} m binding surface')
        squeeze = hw - face
        assert 0.002 <= squeeze <= 0.010, (
            f'{name}: commanded over-travel {squeeze * 1000:.1f} mm - too little to '
            f'self-centre, or so much the fingers would pass the object centre')


def test_fingers_clear_the_object_while_descending():
    for name, o in OBJECTS.items():
        assert OPEN_POS - 0.006 > o['half_width'] + 0.005, (
            f'{name}: open fingers do not clear it on the way down')


def test_grip_points_lie_within_the_object():
    for name, o in OBJECTS.items():
        assert _s(o) < o['length'] / 2.0, f'{name}: grip is past the end'
        assert _s(o) > o['length'] * 0.30, f'{name}: grip too close to the middle'


# ------------------------------------------------------- LIDAR HEADING FIX
WALL_X, WALL_HALF = 0.46, 0.45


def test_wall_gives_the_true_heading_from_any_orientation():
    """The measurement that replaces drifting odometry.

    Section A's base turns roughly 530 deg over a run, and wheel slip makes the
    odometry heading drift over that - which is what left later grasps millimetres off
    and objects overhanging their slot. This must recover the heading from ANY
    orientation, since the LiDAR is a full 360 deg scan and the wall is always in view.
    """
    worst = 0.0
    for deg in range(-180, 180, 11):
        h = math.radians(deg)
        ranges, amin, ainc = wr.synth_scan(h, WALL_X, WALL_HALF)
        got, info = wr.heading_from_scan(ranges, amin, ainc, 0.12, 8.0,
                                        band=(0.20, 1.20))
        assert got is not None, f'no fix at {deg} deg: {info.get("reject")}'
        err = abs(math.remainder(got - h, 2 * math.pi))
        worst = max(worst, err)
    assert worst < math.radians(0.01), (
        f'worst heading error {math.degrees(worst):.4f} deg on a clean scan')


def test_wall_fix_survives_range_noise():
    """It has to beat the tolerance it is servoing to, or it buys nothing."""
    for sigma, limit_deg in ((0.002, 0.15), (0.005, 0.30)):
        worst = 0.0
        for deg in range(-180, 180, 23):
            h = math.radians(deg)
            ranges, amin, ainc = wr.synth_scan(h, WALL_X, WALL_HALF,
                                              noise=sigma, seed=deg)
            got, _ = wr.heading_from_scan(ranges, amin, ainc, 0.12, 8.0,
                                         band=(0.20, 1.20))
            assert got is not None, f'no fix at {deg} deg with {sigma} m noise'
            worst = max(worst, abs(math.remainder(got - h, 2 * math.pi)))
        assert math.degrees(worst) < limit_deg, (
            f'{sigma * 1000:.0f} mm noise -> {math.degrees(worst):.2f} deg, '
            f'worse than the {limit_deg} deg budget')


def test_wall_fix_rejects_rubbish_rather_than_guessing():
    """A bad fix must fail loudly. Silently returning a wrong heading is worse than
    keeping the previous one."""
    got, info = wr.heading_from_scan([float('inf')] * 360, -math.pi,
                                    2 * math.pi / 360, 0.12, 8.0)
    assert got is None and 'reject' in info, 'an empty scan should be rejected'
    # a full circular wall is not a flat wall and must not fit a line
    got, info = wr.heading_from_scan([0.5] * 360, -math.pi, 2 * math.pi / 360,
                                    0.12, 8.0, band=(0.20, 1.20))
    assert got is None and 'reject' in info, (
        f'a circular scan fitted a line anyway: {info}')


def test_corner_gives_the_full_pose_not_just_heading():
    """Heading alone was not enough.

    A single flat wall leaves the coordinate PARALLEL to it unobservable - sliding
    along a wall changes nothing about how it looks. The run that motivated this
    corrected heading perfectly (every turn landed within 0.2 deg) and still misplaced
    every object, because the base had also translated: 29 deg of accumulated odometry
    heading error means badly slipping wheels, and wheels that slip shift the base.
    Two perpendicular walls make x, y and heading all observable.
    """
    worst_p = worst_h = 0.0
    for bx, by, deg in ((0, 0, 0), (0.03, -0.04, 30), (-0.05, 0.06, 130),
                        (0.08, 0.05, -100), (-0.02, -0.07, 180),
                        (0.06, -0.03, -55), (0.04, 0.09, -130)):
        h = math.radians(deg)
        ranges, amin, ainc = wr.synth_scan(h, wr.WALL_A_X, 0.45, base_xy=(bx, by),
                                          wall_b_y=wr.WALL_B_Y,
                                          wall_b_span=(-0.46, 0.10))
        pose, info = wr.pose_from_scan(ranges, amin, ainc, 0.12, 8.0,
                                      band=(0.15, 1.60), expect_heading=h)
        assert pose is not None, f'no fix at ({bx},{by},{deg}): {info.get("reject")}'
        worst_p = max(worst_p, math.hypot(pose[0] - bx, pose[1] - by))
        worst_h = max(worst_h, abs(math.remainder(pose[2] - h, 2 * math.pi)))
    assert worst_p < 0.001, f'position error {worst_p * 1000:.1f} mm'
    assert worst_h < math.radians(0.01), f'heading error {math.degrees(worst_h):.3f} deg'


def test_corner_fix_survives_noise():
    worst_p = worst_h = 0.0
    for deg in range(-180, 180, 29):
        h = math.radians(deg)
        ranges, amin, ainc = wr.synth_scan(h, wr.WALL_A_X, 0.45,
                                          base_xy=(0.04, -0.05),
                                          wall_b_y=wr.WALL_B_Y,
                                          wall_b_span=(-0.46, 0.10),
                                          noise=0.005, seed=deg)
        pose, _ = wr.pose_from_scan(ranges, amin, ainc, 0.12, 8.0,
                                   band=(0.15, 1.60), max_rms=0.03,
                                   expect_heading=h)
        assert pose is not None, f'no fix at {deg} deg with 5 mm noise'
        worst_p = max(worst_p, math.hypot(pose[0] - 0.04, pose[1] + 0.05))
        worst_h = max(worst_h, abs(math.remainder(pose[2] - h, 2 * math.pi)))
    assert worst_p < 0.005, f'position error {worst_p * 1000:.1f} mm with noise'
    assert worst_h < math.radians(0.5), f'heading {math.degrees(worst_h):.2f} deg'


def test_aim_correction_absorbs_the_residual_drift():
    """After recentring, the arm must cope with whatever drift is left.

    The base is recentred to within ``position_tol`` (10 mm), so the aim correction
    only has to absorb that much. It cannot absorb much more: at a 0.30 m reach the
    wrist centre is already near its 0.32 m limit, so a target pushed 40 mm further out
    is unreachable. That is exactly why the base is driven back rather than the arm
    stretched.
    """
    for drift in (0.005, 0.010, 0.015, 0.020):
        for dx, dy in ((drift, 0), (-drift, 0), (0, drift), (0, -drift)):
            for az_deg in (0.0, 130.0, 230.0):
                az = math.radians(az_deg)
                pose = (dx, dy, az)
                world = (REACH * math.cos(az), REACH * math.sin(az))
                tx, ty = wr.world_to_base(world, pose)
                axis = math.remainder(az + math.pi / 2 - pose[2], 2 * math.pi)
                for name, o in OBJECTS.items():
                    seq = (ch.approach_waypoints(tx, ty, o['cz'] + o['grip_dz'],
                                                axis, _s(o), ch.left_sign(axis))
                           + ch.place_waypoints(tx, ty, o['place_z'] + 0.010, axis, _s(o), ch.left_sign(axis)))
                    for (pl, Rl), (pr, Rr) in seq:
                        ik.solve(pl, Rl, +1)
                        ik.solve(pr, Rr, -1)
                    w, d, _ = col.check_waypoints(seq, finger_pos=o['close'])
                    assert w > MIN_CLEARANCE, (
                        f'{name} at {drift * 1000:.0f} mm drift, azimuth '
                        f'{az_deg}: {d["worst_name"]} {w:+.4f} m')


def test_release_happens_above_the_resting_height():
    """The arm must not press the object into the shelf.

    The weld freezes whatever vertical offset the grasp happened to have, so lowering
    to the exact resting height often means pressing - and the reaction lifted the
    whole robot off its wheels. Releasing a few mm high lets it drop instead.
    """
    import re as _re
    cfg = open(CFG).read()
    m = _re.search(r'^\s*place_drop:\s*([-0-9.]+)', cfg, _re.M)
    assert m, 'place_drop missing from the config'
    drop = float(m.group(1))
    assert 0.005 <= drop <= 0.020, f'place_drop {drop} m is outside a sane range'


def test_pose_fix_is_never_partially_valid():
    """A pose fix must be a COMPLETE pose or absent - never a tuple holding None.

    This is the bug that crashed the whole task before it touched an object: an earlier
    version returned ``(x, None, heading)`` when only one wall was found, and the first
    caller did arithmetic on the None. Two runtime failures in this section have now
    come from the pose-handling logic rather than from geometry, so it is checked
    directly.
    """
    cases = []
    # good scans, bad scans, and degenerate ones
    for hd in (0, 45, 130, -100, 180):
        h = math.radians(hd)
        cases.append(wr.synth_scan(h, WALL_X, WALL_HALF, base_xy=(0.03, -0.02),
                                  wall_b_y=wr.WALL_B_Y,
                                  wall_b_span=(-0.46, 0.10)))
        cases.append(wr.synth_scan(h, WALL_X, WALL_HALF))        # wall A only
    cases.append(([float('inf')] * 360, -math.pi, 2 * math.pi / 360))
    cases.append(([0.5] * 360, -math.pi, 2 * math.pi / 360))     # circular
    for ranges, amin, ainc in cases:
        pose, info = wr.pose_from_scan(ranges, amin, ainc, 0.12, 8.0,
                                      band=(0.15, 1.60))
        assert pose is None or (len(pose) == 3
                               and all(v is not None for v in pose)), (
            f'pose_from_scan returned a partially valid pose: {pose}')
        if pose is None:
            assert 'reject' in info, 'a rejection must say why'


def test_aim_target_handles_a_missing_fix_without_crashing():
    """The decision that both runtime bugs lived in, tested directly."""
    # no fix at all -> nominal aim, flagged as uncorrected
    tx, ty, axis, corrected = wr.aim_target(None, math.radians(130.0), REACH,
                                           REACH, LATERAL)
    assert (tx, ty) == (REACH, 0.0) and not corrected
    assert abs(axis - LATERAL) < 1e-12

    # a good fix -> corrected aim close to nominal when drift is small
    pose = (0.005, -0.004, math.radians(130.0))
    tx, ty, axis, corrected = wr.aim_target(pose, math.radians(130.0), REACH,
                                           REACH, LATERAL)
    assert corrected
    assert math.hypot(tx - REACH, ty) < 0.02, (tx, ty)

    # a malformed fix must RAISE, not silently misbehave
    for bad in ((0.0, None, 0.0), (0.0, 0.0), (None, None, None)):
        try:
            wr.aim_target(bad, 0.0, REACH, REACH, LATERAL)
        except ValueError:
            pass
        else:
            raise AssertionError(f'aim_target accepted a malformed fix: {bad}')


def test_a_stale_pose_fix_is_worse_than_none():
    """Regression: a pose measured at one heading must never be reused after turning.

    The guard used to be "if pose_fix is None", which is never true again once a single
    fix has succeeded. So when a later fix failed, the arm was aimed using a pose
    measured 60 degrees earlier: the can was aimed at (+0.152, -0.271) and the box
    behind the robot, and both failed IK. This checks the magnitude of that error, so
    the reasoning is recorded even though the guard itself lives in the ROS node.
    """
    stale = (0.0, 0.0, math.radians(115.29))     # measured while facing the shelf
    actual_azimuth = math.radians(55.0)          # but now facing the next object
    world = (REACH * math.cos(actual_azimuth), REACH * math.sin(actual_azimuth))
    tx, ty = wr.world_to_base(world, stale)
    nominal = (REACH, 0.0)
    err = math.hypot(tx - nominal[0], ty - nominal[1])
    assert err > 0.15, (
        'the stale-pose error should be large enough to be obviously fatal, '
        f'got {err * 1000:.0f} mm')
    # and it must be unreachable, i.e. it really does break rather than degrade
    unreachable = False
    try:
        psi = math.remainder(actual_azimuth + math.pi / 2 - stale[2], 2 * math.pi)
        for (pl, Rl), (pr, Rr) in ch.approach_waypoints(
                tx, ty, 0.045, psi, 0.086, ch.left_sign(psi)):
            ik.solve(pl, Rl, +1)
            ik.solve(pr, Rr, -1)
    except ik.IKError:
        unreachable = True
    assert unreachable, 'expected the stale aim to be unreachable'


# ================================================================= REDESIGN GUARDS
def test_the_arms_never_swap_ends():
    """E19, tested as a MECHANISM rather than at the shipped angles.

    The old ``_stations`` ended with
        return (a, b) if a[0][1] >= b[0][1] else (b, a)
    re-deciding which arm takes which end by comparing y at every call. Section B
    suffered this as a 170 mm instantaneous jump when the two ends passed through equal
    y at the top of its flip.

    At the yaws this section actually ships - 72 and 108 degrees sweeping to 90 - sin(psi)
    never changes sign, so a y-sort would coincidentally agree and the fault stays
    dormant. That is luck, not design: widening the envelope, or picking an object whose
    axis is near radial, brings it straight back. So this drives the rotation THROUGH the
    crossing on purpose and requires the hand assignment to survive it.
    """
    s_ = 0.085
    # sweep across 0 deg, where a y-comparison flips sign
    psi0, psi1 = math.radians(-40.0), math.radians(40.0)
    sl = ch.left_sign(psi0)
    seq = ch.yaw_waypoints(REACH, 0.0, psi0, psi1, s_, sl)
    # 1. the left hand's path must be continuous. A swap teleports it by 2*s.
    step = ch.max_step(seq)
    assert step < 2 * s_ * 0.5, (
        f'a hand jumped {step * 1000:.1f} mm through the crossing - that is a swap, '
        f'not a motion (2s would be {2 * s_ * 1000:.0f} mm)')
    # 2. the left hand must stay on the SAME end throughout. Identify the end by the
    #    sign of the projection onto the axis the caller asked for.
    for i, ((pl, _), (pr, _)) in enumerate(seq):
        psi = psi0 + (psi1 - psi0) * (i + 1) / len(seq)
        ax = (math.cos(psi), math.sin(psi))
        mid = [(pl[k] + pr[k]) / 2 for k in range(3)]
        proj = (pl[0] - mid[0]) * ax[0] + (pl[1] - mid[1]) * ax[1]
        assert proj * sl > 0, (
            f'waypoint {i}: the left hand is on the {"negative" if proj > 0 else "positive"}'
            f' end but was pinned to the other one')
    # 3. and the assignment must be a pure function of the PICK yaw, not of anything
    #    that changes during the motion
    assert ch.left_sign(psi0) == sl
    for extra in (psi1, math.radians(0.0), math.radians(89.0)):
        pair = ch._stations(REACH, 0.0, 0.34, extra, s_, sl)
        mid = [(pair[0][0][k] + pair[1][0][k]) / 2 for k in range(3)]
        ax = (math.cos(extra), math.sin(extra))
        proj = ((pair[0][0][0] - mid[0]) * ax[0] + (pair[0][0][1] - mid[1]) * ax[1])
        assert proj * sl > 0, (
            f'_stations re-decided the hand assignment at psi={math.degrees(extra):.0f}')


GRIP_CONTACT_THRESHOLD = 0.001      # must match check_grip() in task_node.py


def test_grasp_detection_has_margin():
    """The runtime grip check infers contact from how far short the finger stalls.

    A finger is commanded inward past the object's surface, so when the object is
    there it stalls and the joint rests ABOVE the command; on air it reaches the
    command exactly. The gap between those two outcomes is the over-travel, and the
    detection threshold has to sit well inside it - otherwise a real grasp reads as
    air, which is worse than no check at all because it would abort a good cycle.
    """
    for name, o in OBJECTS.items():
        bind = _binding_half_width(o)
        stall = bind + 0.006                      # finger half-thickness
        over_travel = stall - o['close']
        assert over_travel > 0, (
            f'{name}: close {o["close"]} is not past the surface at {bind:.4f}, so '
            f'the finger never stalls and contact can never be detected')
        assert over_travel > 2.0 * GRIP_CONTACT_THRESHOLD, (
            f'{name}: over-travel {over_travel * 1000:.1f} mm is less than twice the '
            f'{GRIP_CONTACT_THRESHOLD * 1000:.1f} mm detection threshold - a real '
            f'grasp could be reported as closing on air')


def test_the_runtime_checks_are_actually_wired_in():
    """A check that is never called is worse than none - it reads as reassurance.

    Verified against the real source, the same way the object-dict wiring is, because
    nothing else would notice if a call were dropped by an edit.
    """
    src = open(TASK_NODE).read()
    for fn in ('check_grip', 'check_lifted', 'check_yaw', 'check_placed'):
        assert f'def {fn}(' in src, f'{fn} is not defined'
        calls = src.count(f'self.{fn}(')
        assert calls >= 1, f'{fn} is defined but never called'
    # and the threshold used at runtime must be the one this file reasons about
    m = re.search(r'worst > ([0-9.]+)\s*#', src) or re.search(r'worst > ([0-9.]+)', src)
    assert m, 'could not find the contact threshold in check_grip'
    assert abs(float(m.group(1)) - GRIP_CONTACT_THRESHOLD) < 1e-9, (
        f'task_node uses {m.group(1)} but this file assumes '
        f'{GRIP_CONTACT_THRESHOLD}')


def test_yaw_alignment_actually_reaches_the_slot_angle():
    """The object must finish tangential, or the cradle chamfers cannot hold it."""
    for name, o in OBJECTS.items():
        s_ = _s(o)
        psi0, psi1 = _psi(name), math.radians(PLACE_PSI)
        sl = ch.left_sign(psi0)
        seq = ch.yaw_waypoints(REACH, 0.0, psi0, psi1, s_, sl)
        assert seq, f'{name}: yaw alignment produced no waypoints'
        (pl, _), (pr, _) = seq[-1]
        got = math.atan2(pl[1] - pr[1], pl[0] - pr[0]) % math.pi
        assert abs(((got - psi1 + math.pi / 2) % math.pi) - math.pi / 2) < 1e-6, (
            f'{name}: yaw alignment ended at {math.degrees(got):.2f} deg, '
            f'wanted {PLACE_PSI:.1f}')
        # and it must get there in steps the controller can follow
        assert ch.max_step(seq) <= 1.5 * ch.MAX_STEP, (
            f'{name}: yaw alignment steps {ch.max_step(seq) * 1000:.1f} mm')


def test_pick_yaws_are_inside_the_measured_envelope():
    """Rotating the axis away from tangential swings one end towards the robot.

    Past about 22 degrees a hand strikes the base cylinder. This is measured, not
    assumed: the sweep that produced it is in the session notes, and the check below
    re-derives the clearance rather than trusting the number.
    """
    for name, o in OBJECTS.items():
        off = abs(PICK_PSI[name] - 90.0)
        assert off >= 5.0, (
            f'{name} is only {off:.1f} deg off tangential - too close to the old '
            f'single-orientation case to prove anything')
        assert off <= 22.0, (
            f'{name} is {off:.1f} deg off tangential, outside the measured envelope')
        # re-derive: the grasp itself must clear every body
        s_, psi = _s(o), _psi(name)
        pair = ch._stations(REACH, 0.0, o['cz'] + o['grip_dz'], psi, s_,
                            ch.left_sign(psi))
        w, d, _ = col.check_waypoints([pair], finger_pos=o['close'])
        assert w > 0.008, (
            f'{name} at {PICK_PSI[name]:.0f} deg: clearance {w * 1000:+.1f} mm '
            f'({d["worst_name"]})')


def test_the_two_objects_bracket_tangential():
    """Both objects off the SAME side would only half-test the general path."""
    offs = [PICK_PSI[n] - 90.0 for n in OBJECTS]
    assert min(offs) < 0 < max(offs), (
        f'pick yaws {offs} are all on one side of tangential')


def test_config_axis_yaw_agrees_with_the_world_spawn_pose():
    """N5: if the config and the SDF disagree, every grasp is offset by the difference.

    A body is laid down by a 90 degree roll, which puts its long axis along -y, so the
    axis angle in the world is (spawn yaw - 90) folded into [0, 180). Nothing else in
    the system can detect a mismatch here - the robot would simply grasp at the wrong
    angle and the run would look like a localisation fault.
    """
    world = open(os.path.join(os.path.dirname(__file__), '..', '..', 'pnp_gazebo',
                              'worlds', 'pick_place.sdf')).read()
    for name, o in OBJECTS.items():
        m = re.search(rf'<name>{name}</name>\s*<pose>([-0-9.eE ]+)</pose>', world)
        if m is None:
            m = re.search(rf'<uri>model://{name}</uri>\s*<name>{name}</name>\s*'
                          rf'<pose>([-0-9.eE ]+)</pose>', world)
        assert m, f'{name}: no spawn pose found in the world file'
        vals = [float(v) for v in m.group(1).split()]
        x, y, z, roll, _pitch, spawn_yaw = vals
        assert abs(roll - math.pi / 2) < 1e-3, (
            f'{name}: roll {roll:.4f} is not the 90 deg that lays the body down')
        axis_world = math.degrees(spawn_yaw) - 90.0
        want = o['axis_yaw']
        assert abs(((axis_world - want + 90.0) % 180.0) - 90.0) < 0.5, (
            f'{name}: world spawn yaw {math.degrees(spawn_yaw):.1f} deg implies an '
            f'axis of {axis_world % 180.0:.1f}, but the config says {want:.1f}')
        # and it must spawn where the robot is told to look for it
        az = math.radians(o['pick_azimuth'])
        assert math.dist((x, y), (REACH * math.cos(az), REACH * math.sin(az))) < 0.01, (
            f'{name}: spawned at ({x:+.3f},{y:+.3f}) but the robot aims at azimuth '
            f'{o["pick_azimuth"]:.0f} and radius {REACH}')
        assert abs(z - o['cz']) < 1e-6, f'{name}: spawn z {z} vs cz {o["cz"]}'


def test_config_grip_dz_matches_the_choreography_constant():
    """The choreography converts carry height to grasp height with its OWN constant.

    If the config disagrees, the lift and the place would use different offsets and the
    object would be released at the wrong height.
    """
    for name, o in OBJECTS.items():
        assert abs(o['grip_dz'] - ch.GRIP_DZ) < 1e-9, (
            f'{name}.grip_dz {o["grip_dz"]} vs choreography.GRIP_DZ {ch.GRIP_DZ}')


def test_every_choreography_call_in_the_node_has_the_right_arity():
    """E23's class: a wrong argument list that only fails at runtime.

    The settle call shipped with the label string where dt belonged, so every placement
    died AFTER the weld was released - the object was dropped rather than set down. A
    later edit then omitted sign_left, which would silently have put a float into the
    hand-assignment. Neither is a syntax error and neither is reachable from a geometry
    test, so it is checked here against the real signatures.
    """
    import inspect
    src = open(TASK_NODE).read()
    tree = ast.parse(src)
    checked = 0
    for node in ast.walk(tree):
        if not (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)):
            continue
        if not (isinstance(node.func.value, ast.Name) and node.func.value.id == 'ch'):
            continue
        fn = getattr(ch, node.func.attr, None)
        if not callable(fn):
            continue
        params = list(inspect.signature(fn).parameters.values())
        required = sum(1 for q in params if q.default is inspect.Parameter.empty)
        given = len(node.args) + len(node.keywords)
        checked += 1
        assert required <= given <= len(params), (
            f'line {node.lineno}: ch.{node.func.attr} called with {given} args, '
            f'signature takes {required}..{len(params)} {tuple(p.name for p in params)}')
    assert checked >= 6, f'only found {checked} choreography calls - parser broken?'


def test_waypoint_steps_are_bounded():
    """E7: a fixed sample count put 67.5 mm between waypoints on the 0.27 m lift.

    The controller renders a large step as a lurch. Sampling is now by distance.
    """
    for name, o in OBJECTS.items():
        seq = _cycle(o, name)
        step = ch.max_step(seq)
        assert step <= 1.5 * ch.MAX_STEP, (
            f'{name}: largest step {step * 1000:.1f} mm, limit '
            f'{1.5 * ch.MAX_STEP * 1000:.1f}')
        assert ch.is_continuous(seq), f'{name}: cycle is not continuous'


def test_hands_stay_on_the_object_along_its_axis():
    """The palm is 0.040 long along the object's axis, so it must not hang off the end."""
    for name, o in OBJECTS.items():
        inboard = o['length'] / 2 - _s(o)
        assert inboard >= 0.020 + 0.005, (
            f'{name}: hand centre is only {inboard * 1000:.1f} mm from the end, '
            f'and the palm needs 20 mm plus margin')
        frac = inboard / o['length']
        assert 0.08 <= frac <= 0.25, (
            f'{name}: gripping {frac * 100:.0f}% in from each end - too close to the '
            f'end to be safe, or too close to the middle to control rotation')


def test_the_rotating_object_clears_the_robot_and_placed_objects():
    """N2: yaw-rotating a held object sweeps a disc, not a point.

    collision.py models the arms, not the payload, so the swept object has to be
    checked separately - against the mast it turns beside, and against anything already
    standing on the shelf.
    """
    mast_xy, mast_r = (-0.100, 0.0), 0.030
    for name, o in OBJECTS.items():
        radius = _s(o) + o['half_width']        # object's own swept radius
        centre = (REACH, 0.0)                   # it rotates over the slot
        gap = math.dist(centre, mast_xy) - radius - mast_r
        assert gap > 0.02, (
            f'{name}: swept object passes within {gap * 1000:.1f} mm of the mast')
        # the carried object's underside must clear a placed object's top
        under = ch.LIFT_Z - o['half_width']
        placed_top = o['place_z'] + o['half_width']
        assert under > placed_top, (
            f'{name}: carried underside {under:.3f} vs placed top {placed_top:.3f}')


# ----------------------------------------------------------- CARRY CLEARANCE
def test_carried_object_clears_an_already_placed_one():
    """The robot rotates with the object at the SAME radius the slots are on.

    So a carried object sweeps directly over whatever is already on the shelf. At the
    old 0.30 m carry height the underside sat at 0.255 against a placed object's top of
    0.260 - it struck the bottle it had just put down.
    """
    placed_top = max(o['place_z'] + o['half_width'] for o in OBJECTS.values())
    for name, o in OBJECTS.items():
        underside = ch.LIFT_Z - o['half_width']
        assert underside > placed_top + 0.020, (
            f'{name}: carried underside {underside:.3f} m against a placed top of '
            f'{placed_top:.3f} m - only {(underside - placed_top) * 1000:.0f} mm')


def test_placed_object_has_real_margin_on_its_pedestal():
    """A pedestal barely wider than the object dangles it off the edge.

    The first version gave the 0.240 m bottle a 0.26 m pedestal - 10 mm a side, so two
    degrees of heading error left it overhanging.
    """
    import re as _re
    sdf = open(os.path.join(os.path.dirname(__file__), '..', '..', 'pnp_gazebo',
                            'models', 'shelf', 'model.sdf')).read()
    sizes = _re.findall(r'name="ped\d"[^>]*>.*?<size>([0-9.]+) ([0-9.]+)',
                        sdf, _re.S)
    assert sizes, 'no pedestals found'
    tangential = float(sizes[0][1])
    longest = max(o['length'] for o in OBJECTS.values())
    margin = (tangential - longest) / 2.0
    assert margin > 0.030, (
        f'only {margin * 1000:.0f} mm of margin either side of the longest object')


# ----------------------------------------------------------------- placement
def test_placed_objects_do_not_overlap():
    """Three objects on an arc need real separation.

    They are placed LYING with the long axis tangential, so the gap between two slot
    centres must exceed the mean of their lengths. The first version used slots 20 deg
    apart, giving 0.104 m where 0.220 m was needed - the objects were being stacked on
    top of one another, and each placement knocked over the previous one.
    """
    names = list(OBJECTS)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            ca, _ = _placed(a)
            cb, _ = _placed(b)
            gap = math.dist(ca, cb)
            need = (OBJECTS[a]['length'] + OBJECTS[b]['length']) / 2.0
            assert gap > need, (f'{a} and {b} only {gap:.3f} m apart, '
                               f'need {need:.3f} m')


def test_placed_objects_clear_the_robot_base():
    """A long object on an arc swings its ends inward; they must miss the base."""
    for name in OBJECTS:
        _, ends = _placed(name)
        for p in ends:
            r = math.hypot(*p)
            assert r > BASE_RADIUS + 0.015, (
                f'{name}: an end lands {r:.3f} m from the base axis')


def test_placed_objects_sit_on_a_pedestal():
    """Every slot must actually have shelf under it."""
    import re as _re
    sdf = open(os.path.join(os.path.dirname(__file__), '..', '..',
                            'pnp_gazebo', 'models', 'shelf',
                            'model.sdf')).read()
    peds = [tuple(float(v) for v in m.split()[:2])
            for m in _re.findall(r'<collision name="ped\d+"><pose>([^<]+)</pose>',
                                 sdf)]
    # At LEAST one pedestal per object. The shelf deliberately keeps three slots while
    # only two are used, so the can can be added back once two objects work end to end.
    assert len(peds) >= len(OBJECTS), (
        f'{len(peds)} pedestals for {len(OBJECTS)} objects - need one each')
    for name in OBJECTS:
        c, _ = _placed(name)
        assert min(math.dist(c, p) for p in peds) < 0.02, (
            f'{name} is not placed over any pedestal')


# -------------------------------------------------------------------- config
def test_config_matches_this_file():
    """Guard against the config and the test drifting apart."""
    txt = open(CFG).read()
    assert re.search(r'^\s*reach:\s*%.2f' % REACH, txt, re.M), 'reach differs'
    assert re.search(r'^\s*open_pos:\s*0\.065', txt, re.M), 'open_pos differs'
    for name, o in OBJECTS.items():
        block = re.search(rf'^    {name}:\n((?:      .+\n)+)', txt, re.M)
        assert block, f'{name} missing from the config'
        body = block.group(1)
        for key in ('cz', 'place_z', 'length', 'close'):
            m = re.search(rf'{key}:\s*([-0-9.]+)', body)
            assert m, f'{name}.{key} missing'
            assert abs(float(m.group(1)) - o[key]) < 1e-9, (
                f'{name}.{key}: config {m.group(1)} vs test {o[key]}')


def test_the_arms_load_already_parked():
    """Every arm joint's initial_value must equal its travel-pose angle, and the gain
    must stay at 1.9.

    This variant shipped with gain 6.0 while all twelve arm joints still loaded at 0.0 -
    both arms straight out, each hand 0.524 m from base centre, 126 deg from parked. In
    section B that exact combination whipped the arms hard enough to trip the protective
    stop before the first cycle printed; the arms froze extended and the rotating base
    swept the objects across the room. The faster timings are fine, the unparked start
    was not.
    """
    import pathlib
    xacro = (pathlib.Path(__file__).resolve().parents[2]
             / 'pnp_description' / 'urdf' / 'ros2_control.xacro')
    src = xacro.read_text()
    want = dict(zip(
        [f'left_j{i}' for i in range(1, 7)] + [f'right_j{i}' for i in range(1, 7)],
        list(ch.TRAVEL_LEFT) + list(ch.TRAVEL_RIGHT)))
    found = dict(re.findall(r'<xacro:ctrl_joint name="(\w+)"\s+init="([-0-9.]+)"', src))
    missing = sorted(set(want) - set(found))
    assert not missing, (f'no init= on {missing}; those joints load at 0.0, straight out')
    for j, target in want.items():
        got = float(found[j])
        assert abs(got - target) < 1e-3, (
            f'{j} loads at {got:+.4f} but parked is {target:+.4f} - '
            f'{abs(got - target) * 57.3:.0f} deg of error applied as one step')
    gain = re.search(r'position_proportional_gain">([0-9.]+)<', src)
    assert gain and abs(float(gain.group(1)) - 1.9) < 1e-6, (
        f'gain is {gain.group(1) if gain else "missing"}, expected 1.9')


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
    print('fingertips reach %.3f m past the grasp point'
          % (col.FINGERTIP_X - col.LG))
    sys.exit(1 if fails else 0)
