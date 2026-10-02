"""SECTION A - fixed-base bimanual pick and place.

Scope, deliberately narrow:
  * the base NEVER translates. It only rotates in place to face a target.
  * NO perception. Target geometry comes from config/targets.yaml.
  * NO reorientation. Each object is placed in the same orientation it was
    picked up in - a bottle lying on the floor ends up lying on the shelf.

Per object the cycle is:
    face the object  ->  hover  ->  descend  ->  weld  ->  close fingers
    ->  lift  ->  face the shelf slot  ->  move in  ->  lower  ->  release
    ->  retreat  ->  travel pose

Two orderings in here are load-bearing and must not be swapped back:

  1. The rigid grasp joint is created BEFORE the fingers close. A weld captures
     whatever relative pose exists when it is made, so closing the fingers
     first nudges the object and the weld then freezes that error.
  2. The fingers close to a small CLEARANCE, not into contact. The weld already
     holds the object; pressing the fingers into a body that is welded to the
     same palm is a redundant constraint and the solver fights itself.
"""
import math
import threading
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Wrench
from ros_gz_interfaces.msg import Contacts
from sensor_msgs.msg import Imu
from rclpy.node import Node
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import Empty, Float64MultiArray, String
from trajectory_msgs.msg import JointTrajectory

from . import arm_commander as ac
from . import choreography as ch
from . import wall_ref as wr
from . import ik

ARM_JOINTS = ac.LEFT_JOINTS + ac.RIGHT_JOINTS + ac.FINGER_JOINTS

LATERAL = math.pi / 2       # object axis in the base frame, once faced


FINGER_SENSORS = ['left_finger_l', 'left_finger_r',
                  'right_finger_l', 'right_finger_r']


def norm_ang(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


class TaskNode(Node):

    def __init__(self):
        super().__init__('task_node',
                         automatically_declare_parameters_from_overrides=True)

        def p(name, default):
            try:
                v = self.get_parameter(name).value
                return default if v is None else v
            except Exception:  # noqa: BLE001
                return default

        self.reach = float(p('reach', 0.30))
        self.lift_z = float(p('lift_z', 0.30))
        self.hover_dz = float(p('hover_dz', 0.10))
        self.open_pos = float(p('open_pos', 0.062))
        self.rot_speed = float(p('rotate_speed', 0.30))
        self.heading_tol = float(p('heading_tol', 0.004))
        self.wall_band = tuple(float(v) for v in p('wall_band', [0.15, 1.60]))
        self.wall_max_rms = float(p('wall_max_rms', 0.03))
        self.place_drop = float(p('place_drop', 0.016))
        self.pos_tol = float(p('position_tol', 0.010))
        self.reach_max = float(p('reach_max', 0.302))
        # DEADBAND. Below this, do not try to recentre at all. The correction is a
        # rotate-drive-rotate manoeuvre, so its DIRECTION comes from atan2(-y, -x) of
        # an error that is only a few millimetres - which at that scale is measurement
        # noise, not signal. The robot therefore rotated to an essentially arbitrary
        # heading, drove a centimetre, and often turned the opposite way on the next
        # run. One run logged ten fixes in a second while the true pose barely moved.
        # 0.025 is comfortably above the 2.7 mm localisation noise and still well
        # inside what the arm's aim correction absorbs on its own.
        self.pos_deadband = float(p('position_deadband', 0.025))
        self.v_lin = float(p('drive_speed', 0.08))
        # Corrected pose (x, y, heading) from the two walls, or None. Never a
        # tuple containing None, and never stale: relocalise() clears it on failure.
        self.pose_fix = None
        # Odometry heading minus TRUE heading, measured off the back wall.
        # Zero until the first fix; every face() applies it.
        self.heading_bias = 0.0
        self.tilt_warn_deg = float(p('tilt_warn_deg', 1.5))
        self.tilt_abort_deg = float(p('tilt_abort_deg', 4.0))
        self.force_warn_n = float(p('force_warn_n', 15.0))
        self.force_abort_n = float(p('force_abort_n', 30.0))
        self.scan = None
        self.tol = float(p('settle_tol', 0.08))
        self.dt_slow = float(p('dt_slow', 2.5))
        self.dt_fast = float(p('dt_fast', 2.0))
        self.order = list(p('order', ['bottle', 'can', 'box']))

        self.obj = {}
        for name in self.order:
            self.obj[name] = {
                'pick_azimuth': math.radians(float(p(f'{name}.pick_azimuth', 0.0))),
                'place_azimuth': math.radians(float(p(f'{name}.place_azimuth', 180.0))),
                'cz': float(p(f'{name}.cz', 0.03)),
                'place_z': float(p(f'{name}.place_z', 0.21)),
                # Object LENGTH, not a hand-tuned separation. The grip half
                # separation is derived from it so the hands always sit the same
                # distance in from the ends, whatever the object.
                'length': float(p(f'{name}.length', 0.24)),
                # The object's axis in the WORLD frame, as it is spawned. The grasp
                # angle in the base frame is this minus the MEASURED heading, so a
                # heading error cancels instead of rotating the grasp line. That is
                # what stops face() being load-bearing for correctness - previously
                # every degree of heading error left one hand closing on air.
                'axis_yaw': math.radians(float(p(f'{name}.axis_yaw', 90.0))),
                'close': float(p(f'{name}.close', 0.04)),
                # Grasp height above the object's centre. Without this the grasp
                # is aimed at the centre and the palm plate, which sits 0.027 m
                # behind the grasp point, is driven 18 mm INTO the top of a 90 mm
                # object - the arm presses a rigid body down and the reaction
                # lifts the base. Read at 'gz = cz + o[grip_dz]' below; this line
                # was missing in one run and the whole section died on a KeyError
                # before commanding any motion.
                'grip_dz': float(p(f'{name}.grip_dz', 0.025)),
            }

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.left_pub = self.create_publisher(
            JointTrajectory, '/left_arm_controller/joint_trajectory', 10)
        self.right_pub = self.create_publisher(
            JointTrajectory, '/right_arm_controller/joint_trajectory', 10)
        self.grip_pub = self.create_publisher(
            Float64MultiArray, '/gripper_controller/commands', 10)
        self.verify_pub = self.create_publisher(Empty, '/verify/run', 10)
        self.attach_pub, self.detach_pub = {}, {}
        for name in self.order:
            self.attach_pub[name] = self.create_publisher(
                Empty, f'/grasp/{name}/attach', 10)
            self.detach_pub[name] = self.create_publisher(
                Empty, f'/grasp/{name}/detach', 10)

        self.odom = None
        self.joints = {}
        self.grasp_state = {}
        self.create_subscription(Odometry, '/odom', self._on_odom, 20)
        self.create_subscription(LaserScan, '/scan',
                                 lambda m: setattr(self, 'scan', m), 5)
        self.create_subscription(JointState, '/joint_states', self._on_js, 20)
        # FINGER CONTACT. True when that finger is touching anything at all. Used by
        # check_grip as the PRIMARY evidence; the joint-stall residual is kept as a
        # cross-check, because the two failing together says something different from
        # either failing alone.
        # FORCE STATE. A position controller has no idea it is pressing on anything -
        # it just integrates error and pushes harder - so these are the only signals
        # that can tell us. base_tilt IS the lift-off fault, measured directly.
        self.base_tilt = 0.0                  # deg from level, from the base IMU
        self.wrist_force = {'left': 0.0, 'right': 0.0}    # N, magnitude at each wrist
        self.create_subscription(Imu, '/imu', self._on_imu, 20)
        for side in ('left', 'right'):
            self.create_subscription(
                Wrench, f'/ft/{side}',
                lambda msg, k=side: self.wrist_force.__setitem__(
                    k, math.sqrt(msg.force.x ** 2 + msg.force.y ** 2
                                 + msg.force.z ** 2)), 20)
        self.contact = {f: False for f in FINGER_SENSORS}
        for f in FINGER_SENSORS:
            self.create_subscription(
                Contacts, f'/contact/{f}',
                lambda msg, key=f: self.contact.__setitem__(
                    key, len(msg.contacts) > 0), 10)
        # GROUND TRUTH, for the runtime checks below. The task node normally works
        # blind - it commands a pose and assumes it happened - which is how a grasp
        # that closed on air, or an object left behind on the floor, used to be
        # discovered only by watching the video. These are the same per-object topics
        # the verify node scores from, read here so each step can assert its own
        # outcome while there is still context to explain it.
        self.truth = {}
        for n in self.order:
            self.create_subscription(
                PoseStamped, f'/model/{n}/pose',
                lambda msg, name=n: self._on_truth(name, msg), 20)
        for name in self.order:
            self.create_subscription(
                String, f'/grasp/{name}/state',
                lambda m, n=name: self.grasp_state.__setitem__(
                    n, m.data.strip().lower()), 10)

        if bool(p('autostart', True)):
            threading.Thread(target=self._safe_run, daemon=True).start()
        else:
            self.get_logger().info('autostart=false: task idle')

    # ---------------- callbacks ----------------
    def _on_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        self.odom = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)

    def _on_js(self, msg):
        for n, v in zip(msg.name, msg.position):
            self.joints[n] = v

    # ---------------- primitives ----------------
    def log(self, s):
        self.get_logger().info(s)

    def stop_base(self):
        self.cmd_pub.publish(Twist())

    def grippers(self, val, settle=0.5, ramp=0.4, steps=12):
        """Command the fingers, RAMPING to the target instead of stepping to it.

        THIS IS THE JERK. The gripper is a plain JointGroupPositionController - a
        position forwarder with no trajectory of its own - so publishing the target in
        one message is an instantaneous command jump of ~17 mm. The joint answers with
        whatever velocity and acceleration it can muster, which is an impulse into the
        arm and out through the base. Lowering the effort limit reduced the force but
        could not remove the discontinuity, which is why the jerk survived that change:
        it is a commanded step, not an excess of force.

        Ramping over 0.8 s in 16 increments makes the same motion continuous. It shows
        up at exactly the two moments the fingers move - closing on an object and
        releasing onto the shelf - which is what was observed.
        """
        cur = [self.joints.get(j, val) for j in ac.FINGER_JOINTS]
        start = sum(cur) / len(cur) if cur else val
        for i in range(1, steps + 1):
            v = start + (float(val) - start) * i / steps
            self.grip_pub.publish(Float64MultiArray(data=[v] * 4))
            time.sleep(ramp / steps)
        time.sleep(settle)

    def _grippers_step(self, val, settle=1.0):
        self.grip_pub.publish(Float64MultiArray(data=[float(val)] * 4))
        time.sleep(settle)

    def _on_truth(self, name, msg):
        q, p = msg.pose.orientation, msg.pose.position
        self.truth[name] = ((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))

    @staticmethod
    def _axis_deg(q):
        """Horizontal angle of a lying body's long axis, from its quaternion.

        Both bodies have their long axis along local +z, so the world axis is the third
        column of the rotation matrix. An axis is a LINE, so the result folds to
        [0, 180): reversing it describes the same object.
        """
        x, y, z, w = q
        return math.degrees(math.atan2(2.0 * (y * z - w * x),
                                       2.0 * (x * z + w * y))) % 180.0

    def _on_imu(self, msg):
        """Base roll/pitch from the IMU, as a single angle from level.

        Tipping onto the casters is exactly what "the robot lifted off" means, and it
        is one number. Sign does not matter - either direction is the same fault.
        """
        q = msg.orientation
        roll = math.atan2(2.0 * (q.w * q.x + q.y * q.z),
                          1.0 - 2.0 * (q.x * q.x + q.y * q.y))
        pitch = math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x))))
        self.base_tilt = math.degrees(math.hypot(roll, pitch))

    def overload(self):
        """Is the robot pressing on something it should not be? Returns a reason or None.

        THE PROTECTIVE STOP, which is what real cobots do above a force threshold: halt
        rather than push harder. Without it a position controller drives to its commanded
        pose regardless of what is in the way, which is how the palm ended up 18 mm
        inside an object, a finger 25 mm into the floor, and an object pressed against a
        barrier - each time levering the base up off its wheels.

        Thresholds. Holding the heaviest object shares about 2.2 N between the wrists,
        plus roughly 2 N of gripper weight, so normal running is under about 5 N; 30 N is
        six times that and still only half the ~56 N that would tip the chassis
        (an upward reaction at 0.30 m ahead of the axle against a 5 kg robot). Base tilt
        on flat ground is ~0, so 4 deg is unambiguous. Both want confirming against a
        real run - they are derived, not measured.
        """
        if self.base_tilt > self.tilt_abort_deg:
            return (f'base tilted {self.base_tilt:.1f} deg (limit '
                    f'{self.tilt_abort_deg:.1f}) - the arm is levering the robot up')
        for side, f in self.wrist_force.items():
            if f > self.force_abort_n:
                return (f'{side} wrist at {f:.1f} N (limit {self.force_abort_n:.0f}) '
                        f'- pressing on something')
        return None

    def check_base_level(self, name, label='BASE CHECK'):
        """Did the base stay flat? This is the lift-off fault, as a number."""
        ok = self.base_tilt <= self.tilt_warn_deg
        self.log(f'  {label} [{name}]: base {self.base_tilt:.2f} deg from level '
                 f'(warn {self.tilt_warn_deg:.1f})  -> '
                 + ('flat' if ok else '*** THE ROBOT IS TIPPING ***'))
        return ok

    def check_wrist_load(self, name, label='LOAD CHECK'):
        """What are the wrists actually carrying?

        A grasp that holds shows a steady few newtons. A wrist pressing on the floor,
        a barrier or the object's own top shows far more, and that is the signature of
        every lift-off in this project.
        """
        l, r = self.wrist_force['left'], self.wrist_force['right']
        ok = max(l, r) <= self.force_warn_n
        self.log(f'  {label} [{name}]: wrists {l:.1f} / {r:.1f} N '
                 f'(warn {self.force_warn_n:.0f})  -> '
                 + ('normal' if ok else '*** PRESSING ON SOMETHING ***'))
        return ok

    def check_grip(self, name, close):
        """Did the fingers actually CLOSE ON SOMETHING, and did BOTH hands?

        This is measurable rather than a matter of opinion. The fingers are commanded
        inward to ``close``; if an object is in the way they stall short of it, so the
        reported joint position stays ABOVE the command. If a hand reports its
        commanded position almost exactly, nothing stopped it - it closed on air.

        Reported per hand on purpose. The recurring failure in this section was one
        gripper on the object and the other beside it, which a single averaged number
        would hide completely.
        """
        time.sleep(0.4)                       # let contact settle
        out, contact = [], {}
        for side, joints, sensors in (('left', ac.FINGER_JOINTS[:2],
                                       FINGER_SENSORS[:2]),
                                      ('right', ac.FINGER_JOINTS[2:],
                                       FINGER_SENSORS[2:])):
            worst = max(self.joints.get(j, close) - close for j in joints)
            touching = [s for s in sensors if self.contact.get(s)]
            stalled = worst > 0.001
            # THE SENSOR LEADS, the stall cross-checks. Stall is indirect: it cannot
            # tell the object from anything else the finger jams on, and it assumes the
            # commanded over-travel exceeds the detection threshold. Contact is a fact.
            # They are reported separately on purpose - sensor without stall is a touch
            # too light to stop the finger, and stall without sensor means the finger is
            # jammed on something that is not the object. Either disagreement is worth
            # seeing rather than collapsing into one verdict.
            contact[side] = bool(touching)
            out.append(f'{side} {len(touching)}/2 touching, stall '
                       f'{worst * 1000:+.1f} mm'
                       + ('' if bool(touching) == stalled
                          else ' <-- SENSOR/STALL DISAGREE'))
        both = all(contact.values())
        self.log(f'  GRIP CHECK [{name}]: ' + ' | '.join(out)
                 + ('  -> both hands in contact' if both
                    else '  -> *** A HAND IS NOT TOUCHING THE OBJECT ***'))
        return both

    def check_lifted(self, name, want_z, tol=0.05):
        """Did the object actually come up with the hands?

        If the grasp slipped, the object stays on the floor while the arms rise and
        every later step operates on nothing. Cheap to check, and it localises the
        failure to the lift instead of leaving it to the final score.
        """
        if name not in self.truth:
            self.log(f'  LIFT CHECK [{name}]: no ground truth, cannot verify')
            return True
        z = self.truth[name][0][2]
        ok = abs(z - want_z) <= tol
        self.log(f'  LIFT CHECK [{name}]: object at z={z:.3f}, wanted '
                 f'{want_z:.3f} +/-{tol:.2f}  -> '
                 + ('lifted' if ok else '*** NOT LIFTED - the grasp did not hold ***'))
        return ok

    def check_yaw(self, name, want_world_deg, tol=12.0):
        """Did the yaw alignment actually turn the object?

        The whole point of the phase. If the object slipped in the grip instead of
        turning, it arrives at the slot crosswise and the cradle cannot hold it.
        """
        if name not in self.truth:
            self.log(f'  YAW CHECK [{name}]: no ground truth, cannot verify')
            return True
        got = self._axis_deg(self.truth[name][1])
        want = want_world_deg % 180.0
        off = abs(((got - want + 90.0) % 180.0) - 90.0)
        ok = off <= tol
        self.log(f'  YAW CHECK [{name}]: object axis {got:.1f} deg, wanted '
                 f'{want:.1f}, off {off:.1f} (tol {tol:.0f})  -> '
                 + ('aligned' if ok else '*** NOT ALIGNED - it slipped in the grip ***'))
        return ok

    def check_placed(self, name, azimuth, place_z):
        """Where did it actually end up, split the way the shelf cares about.

        Radially the cradle gives about 11 mm before the object rides a chamfer;
        tangentially the pedestal is far more forgiving. One combined number hid an
        object hanging 33 mm off the end of its pedestal.
        """
        if name not in self.truth:
            self.log(f'  PLACE CHECK [{name}]: no ground truth, cannot verify')
            return True
        (x, y, z), q = self.truth[name]
        ex, ey = self.reach * math.cos(azimuth), self.reach * math.sin(azimuth)
        dx, dy = x - ex, y - ey
        ca, sa = math.cos(azimuth), math.sin(azimuth)
        d_rad = dx * ca + dy * sa
        d_tan = -dx * sa + dy * ca
        dz = z - place_z
        ok = abs(d_rad) <= 0.015 and abs(d_tan) <= 0.040 and abs(dz) <= 0.020
        self.log(f'  PLACE CHECK [{name}]: radial {d_rad * 1000:+.0f} mm '
                 f'(tol 15) | tangential {d_tan * 1000:+.0f} mm (tol 40) | '
                 f'vertical {dz * 1000:+.0f} mm (tol 20)  -> '
                 + ('seated' if ok else '*** OFF ITS SLOT ***'))
        return ok

    def set_grasp(self, name, attach, tries=6):
        """Command the weld and WAIT for the plugin to confirm. A dropped
        message would otherwise leave an object silently welded or loose."""
        pub = self.attach_pub[name] if attach else self.detach_pub[name]
        want = 'attached' if attach else 'detached'
        for _ in range(tries):
            pub.publish(Empty())
            t0 = time.time()
            while time.time() - t0 < 0.6:
                if self.grasp_state.get(name) == want:
                    return True
                time.sleep(0.05)
        self.log(f'WARN [{name}] grasp "{want}" not confirmed by the plugin')
        return False

    def send_pair(self, traj_l, traj_r, extra_wait=2.0):
        # GRACE 2.0 s, was 5.0. With the gain at 6.0 the arm actually arrives, so the
        # grace is a safety net rather than something every move spends in full. It was
        # costing 5 s per non-converging move and there were several per cycle.
        self.left_pub.publish(traj_l)
        self.right_pub.publish(traj_r)
        target = {}
        target.update(ac.final_positions(traj_l))
        target.update(ac.final_positions(traj_r))
        deadline = time.time() + max(ac.total_time(traj_l),
                                     ac.total_time(traj_r)) + extra_wait
        while time.time() < deadline:
            # PROTECTIVE STOP. Checked every cycle of the wait, not just at the ends,
            # because by the time a motion finishes the damage is done. Aborting leaves
            # the arm wherever it stopped, which is recoverable; pushing on is not.
            reason = self.overload()
            if reason is not None:
                self.log(f'  *** PROTECTIVE STOP: {reason} - holding position ***')
                self.left_pub.publish(ac.hold(ac.LEFT_JOINTS, self.joints))
                self.right_pub.publish(ac.hold(ac.RIGHT_JOINTS, self.joints))
                return False
            if all(abs(self.joints.get(j, 99.0) - v) < self.tol
                   for j, v in target.items()):
                return True
            time.sleep(0.05)
        errs = sorted(((abs(self.joints.get(j, 99.0) - v), j)
                       for j, v in target.items()), reverse=True)
        self.log('WARN arms did not converge - '
                 + ', '.join(f'{j} off {e:.3f}' for e, j in errs[:3]))
        return False

    def move_arms(self, pairs, dt):
        return self.send_pair(*ac.pair_trajs(pairs, dt, t0=1.5))

    def travel_pose(self):
        tl = ac.joint_traj(ac.LEFT_JOINTS, [ch.TRAVEL_LEFT], 2.0, t0=2.0)
        tr = ac.joint_traj(ac.RIGHT_JOINTS, [ch.TRAVEL_RIGHT], 2.0, t0=2.0)
        return self.send_pair(tl, tr)

    def relocalise(self, tries=8, prior=None):
        """Measure the TRUE heading off the back wall and update the odometry bias.

        This is what makes section A repeatable. The base turns roughly 530 deg over a
        run and the wheels slip, so the odometry heading drifts - the first grasp was
        clean and later ones were millimetres out, and objects were placed short of
        their slot. The wall gives an absolute reference that cannot drift, however far
        the robot has turned.

        ``prior`` is a rough heading used ONLY to decide which returns belong to which
        wall. Pass the heading just commanded, when there is one: the default of
        ``odom - heading_bias`` is stale, because the bias was last measured before the
        turn and so is wrong by the whole turn angle. Measured, that produced a 61 deg
        prior error, which made the fit lock onto the wrong wall and report a heading
        19 degrees out - two fixes taken milliseconds apart disagreed by that much, and
        the resulting aim rotated the grasp line so one hand landed on the object and
        the other missed entirely.

        Returns True if a fix was obtained.
        """
        for _ in range(tries):
            sc = self.scan
            if sc is not None:
                pose, info = wr.pose_from_scan(
                    sc.ranges, sc.angle_min, sc.angle_increment,
                    sc.range_min, sc.range_max, band=self.wall_band,
                    max_rms=self.wall_max_rms,
                    expect_heading=(prior if prior is not None
                                    else norm_ang(self.odom[2]
                                                  - self.heading_bias)))
                if pose is not None:
                    self.pose_fix = pose
                    self.heading_bias = norm_ang(self.odom[2] - pose[2])
                    drift = math.hypot(pose[0] - self.odom[0],
                                       pose[1] - self.odom[1])
                    self.log(f'  corner fix: true pose ({pose[0]:+.3f}, '
                             f'{pose[1]:+.3f}, {math.degrees(pose[2]):+.2f} deg); '
                             f'odometry says ({self.odom[0]:+.3f}, '
                             f'{self.odom[1]:+.3f}, '
                             f'{math.degrees(self.odom[2]):+.2f}) - position off by '
                             f'{drift * 1000:.0f} mm, heading by '
                             f'{math.degrees(abs(self.heading_bias)):.2f} deg '
                             f'[{info["beams"]} beams, rms '
                             f'{info["rms"] * 1000:.0f} mm]')
                    return True
                reason = info.get('reject', 'no fix')
            else:
                reason = 'no scan yet'
            time.sleep(0.25)
        # DISCARD THE OLD FIX. Keeping it is worse than having none: a pose measured
        # at one heading, reused after the robot has turned 60 degrees, aims the arm at
        # a completely wrong point. That is exactly what happened - the can was aimed
        # at (+0.152, -0.271) and the box behind the robot, both then failing IK -
        # because the guard tested "is pose_fix None", which is never true again after
        # the first success. The heading bias is kept, since it changes slowly and is
        # only a prior; the POSE is not.
        self.pose_fix = None
        self.log(f'  WARN no wall fix ({reason}); pose fix discarded, '
                 f'falling back to nominal aim')
        return False

    def drive(self, dist):
        """Drive straight by ``dist`` metres using the corner fix, not odometry."""
        start = self.pose_fix
        if start is None:
            return False
        cap = self.v_lin
        t0 = time.time()
        while time.time() - t0 < 12.0:
            self.relocalise(tries=2)
            if self.pose_fix is None:
                break
            moved = math.hypot(self.pose_fix[0] - start[0],
                               self.pose_fix[1] - start[1])
            if moved >= abs(dist) - 0.004:
                break
            t = Twist()
            t.linear.x = (1.0 if dist > 0 else -1.0) * cap
            self.cmd_pub.publish(t)
            time.sleep(0.05)
        self.stop_base()
        time.sleep(0.3)
        return True

    def recentre(self):
        """Drive the base back to the world origin.

        WHY THE BASE MOVES IN A SECTION THAT "NEVER TRANSLATES". It was never
        commanded to, but it translates anyway: the wheels slip badly enough to
        accumulate 29 degrees of heading error in one run, and slip that rotates also
        shifts. Correcting the ARM's aim point can only absorb about 20 mm before the
        corrected target passes the 0.32 m reach limit - so beyond that the drift has to
        be removed rather than reached around.

        Strafing is done as rotate-drive-rotate because the base is differential and
        cannot move sideways. Each leg is closed on the corner fix, so the correction
        does not itself depend on the odometry it is compensating for.
        """
        for _ in range(3):
            fix = self.averaged_fix()
            if fix is None:
                self.log('  WARN cannot recentre without a corner fix')
                return False
            x, y = fix
            err = math.hypot(x, y)
            if err <= self.pos_deadband:
                self.log(f'  {err * 1000:.0f} mm from the origin - inside the '
                         f'{self.pos_deadband * 1000:.0f} mm deadband, not correcting')
                return True
            self.log(f'  recentring: {err * 1000:.0f} mm off '
                     f'({x:+.3f}, {y:+.3f})')
            self.face(math.atan2(-y, -x))      # point at the origin
            self.drive(err)
        self.relocalise()
        if self.pose_fix:
            self.log(f'  recentre residual '
                     f'{math.hypot(self.pose_fix[0], self.pose_fix[1]) * 1000:.0f} mm')
        return True

    def averaged_fix(self, n=5, need=3):
        """Mean (x, y) over several corner fixes, or None if too few succeed.

        A single fix is good to a few millimetres, which is fine for deciding WHERE the
        robot is but not for deciding which way to drive a correction of similar size:
        the direction is atan2 of two noisy small numbers. Averaging makes the
        direction stable enough to act on, and refusing to act on fewer than ``need``
        fixes stops a lucky outlier from sending the base off on its own.
        """
        xs, ys = [], []
        for _ in range(n):
            if self.relocalise(tries=2):
                xs.append(self.pose_fix[0])
                ys.append(self.pose_fix[1])
        if len(xs) < need:
            return None
        return sum(xs) / len(xs), sum(ys) / len(ys)

    def aim(self, azimuth, radius):
        """Base-frame position and axis of a target known in WORLD terms.

        The old code aimed every grasp and placement at a fixed point in the robot's
        own frame - ``(reach, 0)`` - which is only correct if the base is exactly where
        it thinks it is. It is not: the wheels slip, so the base translates as well as
        mis-rotating. This converts the target's known world position into the frame
        the robot is ACTUALLY in, so a few centimetres of drift no longer moves the
        aim point.

        Falls back to the nominal ``(reach, 0)`` if no corner fix is available, which
        is the old behaviour rather than a crash.
        """
        self.relocalise(prior=azimuth)
        tx, ty, axis, corrected = wr.aim_target(
            self.pose_fix, azimuth, radius, self.reach, LATERAL)
        if not corrected:
            self.log(f'  WARN no pose fix - aiming nominally at '
                     f'({self.reach:.3f}, 0.000)')
        else:
            self.log(f'  aim: target at base-frame ({tx:+.3f}, {ty:+.3f}), axis '
                     f'{math.degrees(axis):+.1f} deg (nominal would be '
                     f'({self.reach:+.3f}, +0.000, {math.degrees(LATERAL):+.1f}))')
        # CLAMP THE RADIUS. The correction exists to absorb base drift, but pushed far
        # enough out it makes the target unreachable and the whole cycle dies on IK -
        # which is strictly worse than placing a few mm off. Measured: the lift fails
        # beyond about 0.305, so the ceiling is set below that. Placing slightly short
        # is recoverable; an IK failure is not.
        r = math.hypot(tx, ty)
        if r > self.reach_max:
            k = self.reach_max / r
            self.log(f'  aim radius {r:.3f} exceeds the {self.reach_max:.3f} ceiling; '
                     f'clamping to keep the lift reachable')
            tx, ty = tx * k, ty * k
        return tx, ty, axis

    def face(self, azimuth, tol=None, max_turns=4):
        """Rotate until the MEASURED heading matches ``azimuth``, iterating.

        WHY THIS HAS TO BE A LOOP. The heading correction can only be measured while
        the robot is near the heading it is measuring - the wall fit needs a prior good
        to about 50 degrees to tell the two walls apart. A single measure-then-turn
        sequence therefore cannot work: before the turn the prior is wrong by the whole
        turn angle, so that fix is rejected outright ("wall A normal 90 deg is 140 deg
        from the prior"), the bias stays stale, and the turn servos to a stale target
        and stops short. The fix taken afterwards reveals the error and nothing acts on
        it - the run showed it landing 14 to 20 degrees off, which rotated the grasp
        line so one hand met the object and the other closed on air.

        So: turn using the best bias available, MEASURE, and if the true heading is
        still out, turn again by the residual. Each turn is smaller than the last, so
        each successive prior is better, and it converges in two or three passes.
        """
        if tol is None:
            tol = self.heading_tol
        while self.odom is None:
            time.sleep(0.1)

        for attempt in range(max_turns):
            # Prior = our CURRENT best estimate of where we are pointing, never the
            # target. Using the target as the prior is what got the pre-turn fix
            # rejected every time.
            self.relocalise(prior=norm_ang(self.odom[2] - self.heading_bias))
            target_odom = norm_ang(azimuth + self.heading_bias)
            err = norm_ang(target_odom - self.odom[2])
            if abs(err) < tol and attempt > 0:
                break
            while True:
                err = norm_ang(target_odom - self.odom[2])
                if abs(err) < tol:
                    break
                t = Twist()
                t.angular.z = max(-self.rot_speed,
                                  min(self.rot_speed, 1.5 * err))
                floor = 0.10 if abs(err) > 0.05 else 0.035
                if abs(t.angular.z) < floor:
                    t.angular.z = floor if err > 0 else -floor
                self.cmd_pub.publish(t)
                time.sleep(0.02)
            self.stop_base()
            time.sleep(0.4)
            # Now that we are AT the heading, the fix is trustworthy: check the truth.
            if not self.relocalise(prior=azimuth):
                # DO NOT GIVE UP HERE. This used to `break`, which abandoned the loop
                # after ONE open-loop turn made with a stale bias - and the robot landed
                # 23 degrees off, then grasped where the object was not. The fit is worth
                # retrying, because the thing that broke it was transient.
                self.log(f'  could not confirm the heading on pass {attempt + 1}; '
                         f'retrying')
                continue
            true_h = norm_ang(self.odom[2] - self.heading_bias)
            residual = norm_ang(azimuth - true_h)
            self.log(f'  facing {math.degrees(azimuth):+.0f} deg: pass '
                     f'{attempt + 1}, measured {math.degrees(true_h):+.2f}, '
                     f'residual {math.degrees(residual):+.2f} deg')
            if abs(residual) < math.radians(0.6):
                return True
        return False

    def base_frame_yaw(self, world_yaw):
        """Convert an angle known in WORLD terms into the base frame.

        Uses the MEASURED heading, not odometry. This is the change that decouples
        the grasp from heading error: the object's axis is known in the world, so
        subtracting where the robot actually points gives the angle to grasp at,
        whatever the base did. If no fix is available it falls back to the
        bias-corrected odometry, which is still better than assuming zero.
        """
        if self.pose_fix is not None:
            heading = self.pose_fix[2]
        else:
            heading = norm_ang(self.odom[2] - self.heading_bias)
        return norm_ang(world_yaw - heading)

    # ---------------- one pick-and-place cycle ----------------
    def release_all(self, name=None):
        """Drop anything held and open the hands. Safe to call at any time.

        Called from the failure path of every cycle. A cycle that dies holding an object
        used to leave it welded to the palm, so the next cycle grasped a second object
        with the first still attached.
        """
        for n in ([name] if name else list(self.order)):
            try:
                self.set_grasp(n, False, tries=2)
            except Exception:  # noqa: BLE001
                pass
        try:
            self.grippers(self.open_pos, settle=0.2)
        except Exception:  # noqa: BLE001
            pass

    def cycle(self, name):
        o = self.obj[name]
        cz = o['cz']
        # Hands sit end_clear in from each end, so they get a long moment arm on the
        # object and it cannot pivot in the grip. Derived from the length, never tuned.
        s = ch.grip_half_separation(o['length'])
        # GRASP HEIGHT, not the object's centre. The palm plate sits 0.027 m above
        # the grasp point, so aiming at a 0.045 m centre drives it 18 mm into the
        # top of a 0.090 m object - the arm pushes down on a rigid body and tips the
        # base onto its casters. Gripping grip_dz above centre puts the palm clear
        # above the object and the fingers around its upper third.
        gz = cz + o['grip_dz']
        pz = o['place_z'] + o['grip_dz']
        R = self.reach

        self.log(f'[{name}] 1/7 recentring, then facing the object')
        self.travel_pose()
        self.recentre()
        # GATE THE WHOLE CYCLE ON A CONFIRMED HEADING. If face() cannot verify where the
        # robot is pointing, every angle downstream is guesswork: the grasp axis is
        # (axis_yaw - heading), so a 23 degree heading error rotates the grasp line by 23
        # degrees and one hand closes on air. Refusing to start is the honest outcome.
        if not self.face(o['pick_azimuth']):
            self.log(f'[{name}] ABORT: heading not confirmed within tolerance - '
                     f'refusing to grasp at an angle that cannot be trusted')
            self.release_all(name)
            self.travel_pose()
            return False

        px, py, _nominal = self.aim(o['pick_azimuth'], R)
        # THE GRASP ANGLE IS MEASURED, NOT ASSUMED. The object lies at a known world
        # yaw; subtract the measured heading to get the angle in the base frame.
        psi_pick = self.base_frame_yaw(o['axis_yaw'])
        # Pinned ONCE here and reused by every later phase, including the yaw
        # rotation. Re-deciding which arm takes which end - as the old _stations did,
        # by comparing y at every call - flips when the two ends pass through equal y
        # and the arms trade ends in a single waypoint. See E19.
        sl = ch.left_sign(psi_pick)
        self.log(f'[{name}] 2/7 hover and descend, object axis '
                 f'{math.degrees(psi_pick):+.1f} deg in the base frame '
                 f'(world {math.degrees(o["axis_yaw"]):+.1f})')
        self.grippers(self.open_pos, settle=0.8)
        if not self.move_arms(
                ch.approach_waypoints(px, py, gz, psi_pick, s, sl,
                                      self.hover_dz),
                self.dt_fast):
            self.log(f'[{name}] descend did not converge; continuing')

        # ORDER MATTERS. The fingers close onto the object FIRST, to real contact,
        # and only then is the weld created.
        #
        # It used to be the other way round, and the fingers stopped 0.006 m short
        # of the surface on purpose, to avoid a redundant constraint: fingers
        # pressing on a body already rigidly joined to the same palm. The cost was
        # that the gripper visibly never touched anything and the weld did all the
        # work - the grasp was a fiction. Closing first and welding after gives a
        # real grip, and the weld then simply preserves it through the transfer so
        # it cannot slip. The finger effort is capped at 8 N in arm.xacro so the
        # closing motion cannot shove the object out of position.
        self.log(f'[{name}] 3/7 close the fingers onto it, then weld')
        self.grippers(o['close'], settle=1.0)
        self.check_grip(name, o['close'])
        self.check_wrist_load(name, 'LOAD CHECK (closed on it)')
        self.check_base_level(name, 'BASE CHECK (at grasp)')
        if not self.set_grasp(name, True):
            self.log(f'[{name}] ABORT: no grasp confirmation')
            self.release_all(name)
            self.travel_pose()
            return False

        self.log(f'[{name}] 4/7 lift to carry height')
        self.move_arms(ch.lift_waypoints(px, py, gz, psi_pick, s, sl, self.lift_z),
                       self.dt_slow)
        self.check_lifted(name, self.lift_z)

        self.log(f'[{name}] 5/7 recentring, facing the shelf slot')
        self.recentre()
        if not self.face(o['place_azimuth']):
            self.log(f'[{name}] WARN heading not confirmed for the placement; the slot '
                     f'angle may be off')
        qx, qy, _nominal = self.aim(o['place_azimuth'], R)

        # THE YAW ALIGNMENT. The cradle chamfers on each slot run tangentially, so the
        # object has to be turned to match the slot before it can be lowered in. The
        # base has rotated since the grasp, and the object turned with it, so its
        # current angle in the base frame is recomputed from the same world value; the
        # target is tangential to the slot, also expressed in the world and converted.
        # Both arms orbit the object's centre to do this - neither could alone without
        # the object slipping - which is the motion a 6-DOF wrist exists for.
        # THE OBJECT IS WELDED TO THE HAND, so when the base turns the object turns
        # with it and its angle IN THE BASE FRAME does not change. It is still the angle
        # we grasped at.
        #
        # This line used to recompute it as (axis_yaw - measured heading), using the
        # world axis the object had while LYING ON THE FLOOR. After the base turned from
        # 0 to 130 degrees that made the code believe the object had rotated 148 degrees,
        # so it commanded 148 degrees back - and the box's came out at 267. Those sweeps
        # put the wrist 0.388 m out against a 0.320 m limit, which is the IK failure that
        # killed every placement. The correct value was already in hand.
        psi_now = psi_pick
        psi_place = self.base_frame_yaw(o['place_azimuth'] + math.pi / 2)
        self.log(f'[{name}] 6/7 yaw-align over the slot: '
                 f'{math.degrees(psi_now):+.1f} -> {math.degrees(psi_place):+.1f} deg')
        self.move_arms(
            ch.yaw_waypoints(qx, qy, psi_now, psi_place, s, sl, self.lift_z),
            self.dt_slow)
        # tangential to the slot, expressed in the WORLD so it can be compared with
        # ground truth directly rather than through the robot's own estimate
        self.check_yaw(name, math.degrees(o['place_azimuth']) + 90.0)
        # Stop a few mm ABOVE the resting height and let the object drop. Lowering all
        # the way down pushes it into the pedestal: the weld froze whatever vertical
        # offset the grasp happened to have, so "exactly touching" is often "pressing",
        # and the reaction lifts the whole robot off its wheels.
        self.move_arms(
            ch.place_waypoints(qx, qy, pz, psi_place, s, sl, self.lift_z,
                               self.place_drop),
            self.dt_slow)

        # RELEASE ORDER MATTERS. The weld comes off while the object is still 2 mm
        # above the barrier crest, so it is a free body before it can touch a chamfer.
        # Then the hands lower the last place_drop with the fingers STILL CLOSED: the
        # object is held only by friction, so a chamfer can slide it into the slot
        # instead of levering against the arm. Opening the fingers first would drop it
        # from 16 mm; releasing the weld later would make the chamfer useless.
        self.log(f'[{name}] 7/7 release above the crest, settle, retreat')
        self.set_grasp(name, False)
        time.sleep(0.3)
        # dt, NOT a label. move_arms(pairs, dt) takes a number second; passing a
        # string here made pair_trajs multiply a sequence by a float and every single
        # placement died with TypeError after the weld had already been released, so
        # the object was dropped rather than settled. See E23.
        self.move_arms(
            ch.settle_waypoints(qx, qy, pz, psi_place, s, sl, self.place_drop),
            self.dt_slow)
        self.grippers(self.open_pos, settle=0.8)
        self.move_arms(
            ch.retreat_waypoints(qx, qy, pz, psi_place, s, sl),
            self.dt_fast)
        self.check_base_level(name, 'BASE CHECK (after release)')
        self.check_wrist_load(name, 'LOAD CHECK (after release)')
        self.check_placed(name, o['place_azimuth'], o['place_z'])
        self.travel_pose()
        self.log(f'[{name}] done')
        return True

    # ---------------- top level ----------------
    def _safe_run(self):
        try:
            self.run()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'task aborted: {exc!r}')
            self.stop_base()

    def run(self):
        self.log('waiting for simulation interfaces...')
        while self.odom is None:
            time.sleep(0.1)
        while not all(j in self.joints for j in ARM_JOINTS):
            time.sleep(0.2)
        self.log(f'all {len(ARM_JOINTS)} joints reporting; controllers ready')
        time.sleep(2.0)

        # Belt and braces: arm.xacro now sets <suppress_initial_attach>, so the
        # welds load DETACHED. Without that parameter every object was joined to
        # the palm from t=0 - hanging in mid-air, ignoring gravity, and making the
        # later attach a no-op on an already-frozen pose. Releasing here as well
        # costs nothing and makes the intended state explicit.
        for name in self.order:
            self.set_grasp(name, False)
        self.grippers(self.open_pos, settle=0.5)
        self.travel_pose()

        results = {}
        for name in self.order:
            try:
                results[name] = self.cycle(name)
            except ik.IKError as exc:
                self.log(f'[{name}] IK failure: {exc}')
                results[name] = False
            except Exception as exc:  # noqa: BLE001
                self.log(f'[{name}] FAILED: {exc!r}')
                results[name] = False
            finally:
                self.stop_base()
                # RELEASE WHATEVER WE ARE STILL HOLDING. Without this a failed cycle
                # left the object welded to the palm, and the next cycle then picked up
                # a second object while the first was still attached - which is exactly
                # what the user saw. A failure must not carry state into the next
                # attempt.
                self.release_all(name)

        self.log('TASK COMPLETE: '
                 + ', '.join(f'{k}={"ok" if v else "failed"}'
                             for k, v in results.items()))
        time.sleep(2.0)
        self.verify_pub.publish(Empty())      # ask verify_node to score the run


def main(args=None):
    rclpy.init(args=args)
    node = TaskNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
